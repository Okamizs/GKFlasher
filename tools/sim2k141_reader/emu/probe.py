"""Black-box probe: send requests to a reader in the emulator and print its replies."""
import sys, emu, toucan
reader = open(sys.argv[1], 'rb').read(); image = open(sys.argv[2], 'rb').read()
can = toucan.TouCAN(); m = emu.Machine(reader, image, can=can, log=lambda *a: None)
t = toucan.Tester(m, can, max_slices=60)
for _ in range(5): t.pump()
for h in sys.argv[3:]:
    r = t.request(bytes.fromhex(h))
    print(f'{h:16s} -> {r.hex(" ").upper()[:50] if r is not None else "(no reply)"}' + (f'  [{len(r)} B]' if r else ''))
