'''
Hyundai/Kia SIM2K-141 (Genesis Coupe 2.0T, BK1) over CAN - shared by the CLI and the GUI.

The stock firmware has no ReadMemoryByAddress and its downloads go to fixed addresses, so this ECU
uses an explicit `flash_layout` (ecu_definitions.py) instead of the SIMK region logic:
  write: [31 06 / pre-program block / 31 02 / reset / login again] / 31 00 program / 31 01 calibration / 31 02 / reset
  read : 31 06 / reader block -> 0x060000 / 11 01 / 81 / 10 85 / 23 aaaaaa FE ... / 11 90
See docs/SIM2K141.md and docs/SIM2K141_reader.md.

Every function takes `log` (a callable taking one string) and `progress_callback` (a Qt signal
with .emit(), as the GUI passes, or None for a terminal progress bar).
'''
import os, struct, time, types
from datetime import datetime

from gkbus.exceptions import TimeoutException
from gkbus.protocol import kwp2000

from .memory import write_memory
from .progress import Progress, transfer_summary
from .ecu import KWP_RESPONSE_TIMEOUT
from ecu_definitions import AccessLevel

READER_MAGIC = bytes.fromhex('5AA556C9')
READER_ADDRESS = 0x060000
DEFAULT_READER = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
	'tools', 'sim2k141_reader', 'sim2k141_open_reader.bin')
READ_BLOCK = 0xFE
NORMAL_PROGRAM_ID = b'KR772852'      # ReadEcuIdentification 0x8C of the stock bootloader/program


def _describe (e: BaseException) -> str:
	return str(e) or type(e).__name__     # gkbus timeouts carry no message

class FlashInterrupted (RuntimeError):
	'''Raised when a write stops after something on the ECU was erased.'''

class ReaderNotResponding (RuntimeError):
	'''Raised when the ECU doesn't answer after the reset into the reader block.'''

RECOVERY = ('Do NOT start the engine and do NOT turn the key off. Keep the battery charger on and flash '
	'again right away (a full flash of your stock read if unsure). The bootloader stays in charge '
	'while the program is incomplete, so a new flash - GKFlasher or PCMflash - recovers it.')


def is_sim2k141 (ecu) -> bool:
	return getattr(ecu, 'flash_layout', None) is not None


# ---------------------------------------------------------------------------------------------
# Calibration checksum: forward CRC-32 (poly 0x04C11DB7, init 0, no reflection, no xorout) over
# the regions listed in the calibration header: CRC at +0x1C4 (big-endian), region count at
# +0x1C8, then (start, end) inclusive ECU-address pairs. The calibration starts at file 0x40000
# in a full 2 MB image, or at 0 in a calibration-only file.
# ---------------------------------------------------------------------------------------------
_CRC_TABLE = []
for _byte in range(256):
	_c = _byte << 24
	for _ in range(8):
		_c = ((_c << 1) ^ 0x04C11DB7) & 0xFFFFFFFF if _c & 0x80000000 else (_c << 1) & 0xFFFFFFFF
	_CRC_TABLE.append(_c)

def crc32 (data, crc: int = 0) -> int:
	table = _CRC_TABLE
	for byte in data:
		crc = ((crc << 8) & 0xFFFFFFFF) ^ table[((crc >> 24) ^ byte) & 0xFF]
	return crc

CAL_ADDRESS = 0x840000        # ECU address of the calibration = file 0x40000 in a full image
CAL_SIZE = 0x1CC00
IMAGE_SIZE = 0x200000

def _regions_at (payload, offset):
	if offset + 4 > len(payload):
		return None
	count = struct.unpack_from('>I', payload, offset)[0]
	if not 1 <= count <= 16 or offset + 4 + count * 8 > len(payload):
		return None
	regions = []
	for index in range(count):
		start, end = struct.unpack_from('>II', payload, offset + 4 + index * 8)
		# every region must lie inside the calibration, in order, without overlapping
		if not (CAL_ADDRESS <= start <= end < CAL_ADDRESS + CAL_SIZE):
			return None
		if regions and start <= regions[-1][1]:
			return None
		regions.append((start, end))
	return regions

def calibration_checksum (payload):
	'''
	Returns {'address', 'stored', 'computed', 'regions'} for a SIM2K-141 image, or None when the
	payload isn't one (so other checksum types can be tried). Only two shapes are accepted: a full
	2 MiB image (calibration at 0x40000) or a calibration-only file of exactly 0x1CC00 bytes.
	'''
	part = {IMAGE_SIZE: 0x40000, CAL_SIZE: 0x0}.get(len(payload))
	if part is None:
		return None
	regions = _regions_at(payload, part + 0x1C8)
	if not regions or regions[0][0] != CAL_ADDRESS:
		return None
	crc = 0
	file_regions = []
	for start, end in regions:
		file_start, file_end = part + start - CAL_ADDRESS, part + end - CAL_ADDRESS + 1
		crc = crc32(payload[file_start:file_end], crc)
		file_regions.append((file_start, file_end))
	return {'address': part + 0x1C4, 'stored': struct.unpack_from('>I', payload, part + 0x1C4)[0],
		'computed': crc, 'regions': file_regions}


# ---------------------------------------------------------------------------------------------
# Writing
# ---------------------------------------------------------------------------------------------
def relogin (ecu, log, timeout: float = 20.0) -> None:
	'''
	After an ECUReset: back into the programming session and through security again. The ECU
	refuses seeds for a few seconds after a reset (7F 27 37), so keep asking like PCMflash does.
	'''
	deadline = time.monotonic() + timeout
	time.sleep(2.0)
	while True:
		try:
			ecu.bus.execute(kwp2000.commands.StartDiagnosticSession(kwp2000.enums.DiagnosticSession.FLASH_REPROGRAMMING))
			ecu.security_access(AccessLevel.HYUNDAI_0x1)
			log('[*] Logged in again')
			return
		except (kwp2000.Kwp2000NegativeResponseException, TimeoutException) as e:
			if time.monotonic() > deadline:
				raise
			log('[*] Waiting for the ECU ({})'.format(e))
			time.sleep(1.5)

def _download (ecu, payload, address, progress_callback, label):
	progress = Progress(progress_callback, len(payload), label, incremental=True)
	try:
		write_memory(ecu, payload, address, len(payload), progress_callback=progress)
	finally:
		progress.finish()

def flash (ecu, payloads: dict, log, progress_callback=None) -> bool:
	'''
	Write with the ECU's explicit download layout, in the order and form PCMflash uses.
	`payloads` comes from prepare_flash_payloads(). The caller has already called
	prepare_write_memory(), stopped the keepalive and raised the timeout. Returns True when the
	ECU verified the blocks.
	'''
	try:
		return _flash(ecu, payloads, log, progress_callback)
	except FlashInterrupted:
		raise
	except Exception as e:
		# anything after the first erase routine may leave the ECU without a complete program
		log('[!] Flashing stopped part-way: {}'.format(_describe(e)))
		log('[!] ' + RECOVERY)
		raise FlashInterrupted('Flashing stopped part-way ({}). {}'.format(_describe(e), RECOVERY)) from e

def _flash (ecu, payloads: dict, log, progress_callback=None) -> bool:
	layout = ecu.flash_layout
	started_at = time.monotonic()
	written = 0
	pre = layout.get('pre_program')
	if pre and 'pre_program' in payloads:
		payload = payloads['pre_program']
		log('[*] Start routine {} (prepare programming block)'.format(hex(pre['erase_routine'])))
		ecu.bus.execute(kwp2000.commands.StartRoutineByLocalIdentifier(pre['erase_routine']))
		log('[*] Loading {} bytes to {}'.format(len(payload), hex(pre['download_address'])))
		_download(ecu, payload, pre['download_address'], progress_callback, 'pre-program')
		written += len(payload)
		log('[*] Start routine {} (verify)'.format(hex(layout['verify_routine'])))
		try:
			ecu.bus.execute(kwp2000.commands.StartRoutineByLocalIdentifier(layout['verify_routine']))
		except kwp2000.Kwp2000NegativeResponseException as e:
			# PCMflash saw both 71 02 and 7F 31 22 here and carried on in both cases
			log('[*] Verify answered {} - continuing, as the factory tool does'.format(e))
		log('[*] ECU reset, then log in again')
		try:
			ecu.bus.execute(kwp2000.commands.ECUReset(kwp2000.enums.ResetMode.POWER_ON_RESET))
		except TimeoutException:
			pass  # the ECU may reset before it answers; relogin() waits for it either way
		relogin(ecu, log)

	for name in ('program', 'calibration'):
		if name not in payloads:
			continue
		block = layout[name]
		payload = payloads[name]
		log('[*] Start routine {} (erase {} section)'.format(hex(block['erase_routine']), name))
		if progress_callback:
			progress_callback.emit((0, 0, 1, 'erase'))
		try:
			ecu.bus.execute(kwp2000.commands.StartRoutineByLocalIdentifier(block['erase_routine']))
		finally:
			if progress_callback:
				progress_callback.emit((0, 0, 0))
		log('[*] Writing {} bytes of {} to {}'.format(len(payload), name, hex(block['download_address'])))
		_download(ecu, payload, block['download_address'], progress_callback, name)
		written += len(payload)

	summary = transfer_summary('Flashed', written, started_at)
	ecu.bus.transport.set_timeout(300)
	log('[*] Start routine {} (verify blocks)'.format(hex(layout['verify_routine'])))
	log('[*] Waiting for ECU...')
	if progress_callback:
		progress_callback.emit((0, 0, 1))
	try:
		ecu.bus.execute(kwp2000.commands.StartRoutineByLocalIdentifier(layout['verify_routine']))
	except kwp2000.Kwp2000NegativeResponseException as e:
		log('[!] Verify failed: {}'.format(e))
		log('[!] Was the calibration CRC corrected before flashing?')
		log('[!] Do NOT start the engine. Flash again (or flash your stock read) before turning the key off.')
		return False
	finally:
		if progress_callback:
			progress_callback.emit((0, 0, 0))
	log('[*] Verify OK')
	log(summary)
	if layout.get('reset_after_verify'):
		log('[*] ECU reset')
		ecu.bus.transport.set_timeout(2)
		try:
			ecu.bus.execute(kwp2000.commands.ECUReset(kwp2000.enums.ResetMode.POWER_ON_RESET))
		except TimeoutException:
			pass
	log('[*] Done! Key off for 10 seconds before starting.')
	return True


# ---------------------------------------------------------------------------------------------
# Reading
# ---------------------------------------------------------------------------------------------
def load_reader (filename: str | None = None) -> bytes:
	filename = filename or DEFAULT_READER
	with open(filename, 'rb') as file:
		reader = file.read()
	if reader[0x3C:0x40] != READER_MAGIC or len(reader) > 0x1FFC0 or len(reader) % 4:
		raise ValueError('{} is not a SIM2K-141 reader block (needs 5A A5 56 C9 at 0x3C, code at 0x40)'.format(filename))
	return reader

def default_filename (ecu) -> str:
	try:
		cal_id = bytes(ecu.bus.execute(kwp2000.commands.ReadEcuIdentification(0x8E)).get_data())[1:]
		cal_id = ''.join(c for c in cal_id.decode('ascii', 'replace') if c.isalnum() or c in '-_') or 'SIM2K141'
	except (kwp2000.Kwp2000Exception, TimeoutException):
		cal_id = 'SIM2K141'
	return '{}_{}.bin'.format(cal_id, datetime.now().strftime('%Y-%m-%d_%H%M'))

def read (ecu, log, progress_callback=None, reader_filename: str | None = None,
          address_start: int = 0, address_stop: int | None = None) -> bytes | None:
	'''
	Load a reader block into the ECU, reset into it, read address_start..address_stop and leave
	it again (11 90). Returns the bytes, or None after logging why it stopped. The reader erases
	its own staging copy as it starts, so the next reset always runs the normal program.
	'''
	reader = load_reader(reader_filename)
	address_stop = ecu.get_eeprom_size_bytes() if address_stop is None else address_stop
	log('[*] Reader: {} ({} bytes)'.format(os.path.basename(reader_filename or DEFAULT_READER), len(reader)))

	ecu.bus._stop_keepalive()
	ecu.bus.transport.set_timeout(12)
	log('[*] Start routine 0x06 (prepare reader download)')
	ecu.bus.execute(kwp2000.commands.StartRoutineByLocalIdentifier(0x06))
	log('[*] Loading the reader')
	write_memory(ecu, reader, READER_ADDRESS, len(reader))
	log('[*] ECU reset into the reader')
	try:
		ecu.bus.execute(kwp2000.commands.ECUReset(kwp2000.enums.ResetMode.POWER_ON_RESET))
	except TimeoutException:
		pass  # the ECU may reset before it answers
	_connect_reader(ecu, log)
	ecu.bus.transport.set_timeout(KWP_RESPONSE_TIMEOUT)

	log('[*] Reading from {} to {}'.format(hex(address_start), hex(address_stop)))
	image = bytearray()
	progress = Progress(progress_callback, address_stop - address_start, 'read', incremental=True)
	try:
		for address in range(address_start, address_stop, READ_BLOCK):
			chunk = min(READ_BLOCK, address_stop - address)
			try:
				image += ecu.read_memory_by_address(offset=address, size=chunk)
			except (kwp2000.Kwp2000Exception, TimeoutException) as e:
				log('[!] Read failed at {}: {}. Nothing saved. Key off for 10 seconds and try again.'.format(hex(address), e))
				return None
			progress(chunk)
	finally:
		progress.finish()
	log(transfer_summary('Read', len(image), progress.started_at))
	log('[*] Leaving the reader (11 90)')
	try:
		ecu.bus.execute(kwp2000.commands.ECUReset(types.SimpleNamespace(value=0x90)))
	except (kwp2000.Kwp2000Exception, TimeoutException):
		pass
	ecu.sim2k141_back_to_normal = back_to_normal_program(ecu, log)
	return bytes(image)

def _connect_reader (ecu, log, timeout: float = 8.0) -> None:
	'''81 / 10 85 to the freshly started reader, retried while it boots.'''
	ecu.bus.transport.set_timeout(1.5)
	deadline = time.monotonic() + timeout
	time.sleep(1.0)
	while True:
		try:
			ecu.bus.execute(kwp2000.commands.StartCommunication())
			ecu.bus.execute(kwp2000.commands.StartDiagnosticSession(kwp2000.enums.DiagnosticSession.FLASH_REPROGRAMMING))
			return
		except (kwp2000.Kwp2000Exception, TimeoutException) as e:
			if time.monotonic() > deadline:
				message = ('The ECU did not answer after the reset into the reader ({}). Turn the key off for 10 '
					'seconds, then on, and run Identify ECU. If the ECU still doesn\'t answer, it is stuck in '
					'the reader and needs a bench recovery.').format(_describe(e))
				log('[!] ' + message)
				raise ReaderNotResponding(message) from e
			time.sleep(0.5)

def back_to_normal_program (ecu, log, timeout: float = 10.0) -> bool:
	'''
	After 11 90: make sure the ECU restarted into its own program and not into the reader again
	(which happens if the reader couldn't erase its staging copy). The stock firmware answers
	ReadEcuIdentification 0x8C; a reader doesn't know that service.
	'''
	ecu.bus.transport.set_timeout(1.5)
	deadline = time.monotonic() + timeout
	time.sleep(1.5)
	last = None
	while time.monotonic() < deadline:
		try:
			data = bytes(ecu.bus.execute(kwp2000.commands.ReadEcuIdentification(0x8C)).get_data())[1:]
			if data.startswith(NORMAL_PROGRAM_ID):
				log('[*] The ECU is back in its normal program')
				return True
			last = 'unexpected identification {}'.format(data[:16])
		except (kwp2000.Kwp2000Exception, TimeoutException) as e:
			last = _describe(e)
		time.sleep(1.0)
	log('[!] The ECU did not come back to its normal program after the read ({}).'.format(last))
	log('[!] Turn the key off for 10 seconds, then on, and run Identify ECU. If it still doesn\'t identify, '
		'the reader could not erase its staging copy and the ECU keeps starting it.')
	return False
