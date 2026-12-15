"""Bench-free test: run GKFlasher against a simulated SIM2K-141 that behaves like the real ECU did
in lossless captures of PCMflash writes. Usage: IMG=file.bin python tools/sim2k141_sim.py --flash-calibration file.bin
The ECU-side log and a byte-for-byte check of what was received go to sim2k141_sim_report.txt."""
import sys, os, threading, time, runpy, io
import can, isotp
REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LOG = []
STATE = {'cal': bytearray(), 'prog': bytearray(), 'reader': bytearray(), 'dl': None, 'sec': False, 'session': 0x81, 'in_reader': False, 'pre': bytearray(), 'lock_until': 0, 'resets': 0}
IMAGE = open(os.environ['IMG'], 'rb').read()
# failure modes for testing GKFlasher's error handling:
#   SIM_STUCK=1        the reader can't erase its staging copy: after 11 90 the ECU starts the reader again
#   SIM_NO_READER=1    the reader never answers after the reset into it
#   SIM_DROP_AFTER=N   the ECU stops answering after N TransferData blocks of the program download
FAIL = {k: int(os.environ.get(k, '0')) for k in ('SIM_STUCK', 'SIM_NO_READER', 'SIM_DROP_AFTER')}

def key(seed):
    k = 0x9360
    for _ in range(36): k = ((k << 1) ^ seed) & 0xFFFF
    return k

def ecu():
    bus = can.Bus(interface='virtual', channel='bk1sim', receive_own_messages=False)
    addr = isotp.Address(isotp.AddressingMode.Normal_11bits, rxid=0x7E0, txid=0x7E8)
    st = isotp.CanStack(bus, address=addr, params={'tx_padding': 0x00, 'blocksize': 0, 'stmin': 0,
                                                    'max_frame_size': 4095})
    st.start()
    def tx(b): st.send(bytes(b))
    while True:
        m = st.recv(block=True, timeout=0.5)
        if m is None: continue
        LOG.append(m[:8].hex(' ') + (' ...(%d)' % len(m) if len(m) > 8 else ''))
        sid = m[0]
        if STATE.get('dead'): continue
        if STATE['in_reader'] and sid not in (0x81, 0x10, 0x3E, 0x23, 0x11):
            tx([0x7F, sid, 0x11]); continue                                   # a reader knows only these
        if sid == 0x81: tx([0xC1, 0x43, 0x4C])
        elif sid == 0x10: STATE['session'] = m[1]; tx([0x50, m[1]])
        elif sid == 0x3E: tx([0x7E]) if len(m) < 2 or m[1] != 0x80 else None
        elif sid == 0x1A and m[1] == 0x8C: tx([0x5A, 0x8C] + list(b'KR772852_C02'))
        elif sid == 0x1A: tx([0x7F, 0x1A, 0x12])
        elif sid == 0x27 and m[1] == 1:
            if time.time() < STATE['lock_until']: tx([0x7F, 0x27, 0x37]); continue   # post-reset lockout
            tx([0x67, 1, 0x44, 0x08])
        elif sid == 0x27 and m[1] == 2:
            ok = int.from_bytes(m[2:4], 'big') == key(0x4408); STATE['sec'] = ok
            tx([0x67, 2, 0x34] if ok else [0x7F, 0x27, 0x35])
        elif sid == 0x23:
            if not STATE['in_reader']: tx([0x7F, 0x23, 0x33]); continue      # stock fw refuses reads
            a = int.from_bytes(m[1:4], 'big'); n = m[4]; tx([0x63] + list(IMAGE[a:a + n]))
        elif sid == 0x83: tx([0x7F, 0x83, 0x11])
        elif sid == 0x31:
            if not STATE['sec']: tx([0x7F, 0x31, 0x33]); continue
            tx([0x7F, 0x31, 0x78]); time.sleep(0.3)
            if m[1] == 1: STATE['cal'] = bytearray()
            if m[1] == 0: STATE['prog'] = bytearray()
            if m[1] == 6: STATE['reader'] = bytearray(); STATE['pre'] = bytearray()
            if m[1] == 2 and STATE['dl'] == 'pre':                       # seen live: 7F 31 22 after the pre block
                tx([0x7F, 0x31, 0x22]); continue
            tx([0x71, m[1]])
        elif sid == 0x34:
            a = int.from_bytes(m[1:4], 'big'); n = int.from_bytes(m[5:8], 'big')
            STATE['dl'] = 'cal' if a == 0x840000 else 'prog' if a == 0x280000 else (('pre' if n == 0x1FFC0 else 'reader') if a == 0x060000 else None)
            STATE['dlsize'] = n; LOG[-1] += f'   <- addr {a:#x} fmt {m[4]:#x} size {n:#x}'
            tx([0x74, 0xFF] if STATE['dl'] else [0x7F, 0x34, 0x31])
        elif sid == 0x36:
            STATE[STATE['dl']] += m[1:]
            if FAIL['SIM_DROP_AFTER'] and STATE['dl'] == 'prog' and len(STATE['prog']) >= 254 * FAIL['SIM_DROP_AFTER']:
                STATE['dead'] = True; continue
            tx([0x76])
        elif sid == 0x37: tx([0x77])
        elif sid == 0x11:
            if len(m) > 1 and m[1] == 0x90: STATE['in_reader'] = bool(FAIL['SIM_STUCK']); tx([0x51, 0x90])
            else:
                STATE['in_reader'] = STATE['dl'] == 'reader' and STATE['reader'][0x3C:0x40] == bytes.fromhex('5AA556C9')
                STATE['sec'] = False; STATE['resets'] += 1; STATE['lock_until'] = time.time() + 4; tx([0x51])
                if STATE['in_reader'] and FAIL['SIM_NO_READER']: STATE['dead'] = True
        else: tx([0x7F, sid, 0x11])

def report():
    out = []
    n36 = 0
    for l in LOG:
        if l.startswith('36'): n36 += 1; continue
        if n36: out.append(f'   ... {n36} x 36'); n36 = 0
        out.append('   ' + l)
    if n36: out.append(f'   ... {n36} x 36')
    img = open(os.environ['IMG'], 'rb').read()
    out.append(f"cal received {len(STATE['cal'])} identical to image[0x40000:0x5CC00]: {bytes(STATE['cal']) == img[0x40000:0x5CC00]}")
    if STATE['pre']: out.append(f"pre block received {len(STATE['pre'])} identical to image[0x20000:0x3FFC0]: {bytes(STATE['pre']) == img[0x20000:0x3FFC0]}")
    if STATE['prog']: out.append(f"prog received {len(STATE['prog'])} identical: {bytes(STATE['prog']) == img[0x80000:0x1CFFC0]}")
    open(os.path.join(REPO, 'sim2k141_sim_report.txt'), 'w').write('\n'.join(out) + '\n')
_real_exit = os._exit
os._exit = lambda c=0: (report(), _real_exit(c))
threading.Thread(target=ecu, daemon=True).start()
time.sleep(0.3)
os.chdir(REPO); sys.path.insert(0, REPO)
sys.argv = ['gkflasher.py', '-c', 'gkflasher_bk1.yml', '-p', 'canbus', '-i', 'virtual:bk1sim'] + sys.argv[1:]
sys.stdin = io.StringIO('y\n' * 5)
try:
    runpy.run_path(REPO + '/gkflasher.py', run_name='__main__')
except SystemExit as e:
    print('exit', e.code)
time.sleep(0.5)
print('\n--- ECU saw (non-TransferData) ---')
prev = None; n36 = 0
for l in LOG:
    if l.startswith('36'): n36 += 1; continue
    if n36: print(f'   ... {n36} x 36'); n36 = 0
    print('  ', l)
if n36: print(f'   ... {n36} x 36')
img = open(os.environ['IMG'], 'rb').read()
print('cal received', len(STATE['cal']), 'identical to image[0x40000:0x5CC00]:', bytes(STATE['cal']) == img[0x40000:0x5CC00])
if STATE['prog']: print('prog received', len(STATE['prog']), 'identical:', bytes(STATE['prog']) == img[0x80000:0x1CFFC0])
