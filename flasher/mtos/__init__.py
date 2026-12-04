# `from flasher.mtos import mtos_handler` (older GKFlasher layout, used by GK Tuner's bridge)
def __getattr__ (name):
	if name == 'mtos_handler':
		from .handler import mtos_handler
		return mtos_handler
	raise AttributeError(name)
