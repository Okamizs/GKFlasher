'''Transmit pacing for serial-line CAN adapters (CANable/slcan and similar).'''
import isotp
import gkbus.channel.isotp_link as isotp_link

def pace_isotp_tx (stmin_ms, log=print) -> None:
	'''
	Keep at least stmin_ms between the consecutive frames WE send, whatever the ECU's flow
	control allows. Serial-line adapters take frames faster over USB than 500 kbit/s CAN drains
	them; pacing keeps their transmit queue from overflowing in the middle of a flash.
	'''
	if not stmin_ms:
		return
	base = isotp.TransportLayer
	class PacedTransportLayer(base):
		def __init__ (self, *args, params=None, **kwargs):
			params = dict(params or {})
			params['override_receiver_stmin'] = stmin_ms / 1000
			super().__init__(*args, params=params, **kwargs)
	isotp_link.isotp.TransportLayer = PacedTransportLayer
	log('[*] ISO-TP transmit pacing: {} ms between frames'.format(stmin_ms))
