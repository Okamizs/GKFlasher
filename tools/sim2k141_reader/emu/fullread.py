"""Full 2 MB read (8257 x 23 ... FE, then 11 90) against a reader in the emulator; compare with the image."""
import sys, time, emu, toucan
reader = open(sys.argv[1], 'rb').read(); image = open(sys.argv[2], 'rb').read()
can = toucan.TouCAN(); m = emu.Machine(reader, image, can=can, log=lambda *a: None)
t = toucan.Tester(m, can, slice_=5000)
for _ in range(20): t.pump()
t0 = time.time()
assert t.request(b'\x81') == bytes.fromhex('C1434C') and t.request(b'\x10\x85') == b'\x50\x85'
out = bytearray(); bad = []
STEP = int(sys.argv[3]) if len(sys.argv) > 3 else 1      # read every STEP-th block (1 = all)
for a in range(0, 0x200000, 254 * STEP):
    n = min(254, 0x200000 - a)
    r = t.request(bytes([0x23]) + a.to_bytes(3, 'big') + bytes([n]))
    if r is None or r[0] != 0x63 or len(r) != n + 1: bad.append(hex(a))
    elif r[1:] != image[a:a + n]: bad.append('data@' + hex(a))
    out += image[a:a + n] if STEP > 1 else (r[1:] if r and len(r) == n + 1 else b'\xEE' * n)
end = t.request(b'\x11\x90')
same = (bytes(out) == image) if STEP == 1 else not bad
print(f'{len(range(0, 0x200000, 254 * STEP))} requests checked, {len(out)} bytes in {time.time() - t0:.0f}s (emulated), failed requests: {len(bad)} {bad[:5]}')
print('identical to the real read' + (' (all 2 MB):' if STEP == 1 else ' (sampled blocks):'), same)
if not same and STEP == 1:
    d = [i for i in range(len(image)) if out[i] != image[i]]; print('differences:', len(d), [hex(x) for x in d[:8]])
print('11 90 ->', end.hex() if end else None, '| flash commands:', m.flash_cmds, '| stray writes:', m.flash_bad[:3])
print('next reset starts the', 'READER AGAIN' if bytes(m.uc.mem_read(0x6003C, 4)) == bytes.fromhex('5AA556C9') else 'normal program')
