"""Replay the tester side of a real read against a reader running in the emulator and compare
every reply with what the real ECU sent in the capture.

usage: python3 replay.py READER IMAGE [n_reads]
"""
import sys, collections
from unicorn import UC_HOOK_MEM_READ
import emu, toucan

reader = open(sys.argv[1], 'rb').read(); image = open(sys.argv[2], 'rb').read()
N = int(sys.argv[3]) if len(sys.argv) > 3 else 40
can = toucan.TouCAN()
m = emu.Machine(reader, image, can=can, log=lambda *a: None)
tester = toucan.Tester(m, can)

touched = collections.Counter()
def flash_read(uc, acc, addr, size, value, _):
    touched[addr & ~0xFFFF] += 1
m.uc.hook_add(UC_HOOK_MEM_READ, flash_read, begin=0x000000, end=0x1FFFFF)

# let it boot and reach its receive loop
for _ in range(5): tester.pump()

ok = bad = 0
def check(req, expect, label):
    global ok, bad
    got = tester.request(req)
    good = got == expect
    ok += good; bad += not good
    if not good or label:
        print(f'{"OK " if good else "BAD"} {req.hex(" ").upper():18s} -> {(got or b"").hex(" ").upper()[:60]}'
              + ('' if good else f'\n      expected {expect.hex(" ").upper()[:60]}'))

check(bytes([0x81]), bytes.fromhex('C1434C'), 'start communication')
check(bytes([0x10, 0x85]), bytes.fromhex('5085'), 'session')
addrs = list(range(0, 254 * N, 254)) + [0x40000, 0x401C4 - 4, 0x5FFB0, 0x60000, 0x80000, 0x1CFF00, 0x1FFF02]
for a in addrs:
    n = min(0xFE, 0x200000 - a)
    check(bytes([0x23]) + a.to_bytes(3, 'big') + bytes([n]), bytes([0x63]) + image[a:a + n],
          a in (0, 0x40000, 0x60000, 0x80000, 0x1FFF02))
check(bytes([0x3E]), bytes([0x7E]), 'tester present')
check(bytes([0x11, 0x90]), bytes.fromhex('5190'), 'leave reader')
print(f'\n{ok} replies match the real ECU, {bad} differ')
print('flash pages the reader actually read (64 KiB granularity):', [hex(a) for a in sorted(touched)][:12])
print('unmapped accesses:', m.unmapped[:5], ' watchdog services:', m.wd)
print('flash commands issued:', m.flash_cmds, ' stray flash writes:', m.flash_bad[:5])
print('staging marker at 0x06003C after the session:', bytes(m.uc.mem_read(0x6003C, 4)).hex(),
      '-> next reset starts the', 'READER AGAIN' if bytes(m.uc.mem_read(0x6003C, 4)) == bytes.fromhex('5AA556C9') else 'normal program')
