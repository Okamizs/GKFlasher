"""Run a SIM2K-141 reader block in a PowerPC emulator (Unicorn, PPC32 big-endian).

Memory model (from the reader's own code):
  0x000000-0x1FFFFF  flash image (the 2 MB read)          - what 23 requests should return
  0x060000           where the bootloader stages the block  (34 06 target)
  0x7F0000-0x80FFFF  internal RAM (reader relocates to 0x7FA000, SDA base r13=0x804000)
  0x6F0000-0x70FFFF  on-chip peripherals (IMMR shifted by 0x400000): watchdog 0x6FC00E,
                     TouCAN A registers 0x707080, message buffers 0x707100
"""
import struct, sys, collections
from unicorn import Uc, UC_ARCH_PPC, UC_MODE_PPC32, UC_MODE_BIG_ENDIAN, UC_HOOK_MEM_READ, UC_HOOK_MEM_WRITE, \
    UC_HOOK_MEM_UNMAPPED, UC_HOOK_CODE, UcError, UC_MEM_WRITE
from unicorn.ppc_const import *

READER = sys.argv[1] if len(sys.argv) > 1 else 'pcmflash_reader.bin'
IMAGE = sys.argv[2] if len(sys.argv) > 2 else None


class Machine:
    def __init__(self, reader: bytes, image: bytes | None, can=None, log=print):
        self.log = log
        self.can = can                       # TouCAN model (set up later), or None
        self.uc = uc = Uc(UC_ARCH_PPC, UC_MODE_PPC32 | UC_MODE_BIG_ENDIAN)
        uc.mem_map(0x000000, 0x200000)                       # flash
        if image: uc.mem_write(0, image)
        uc.mem_write(0x060000, reader)                       # staged block (overlays flash, like the boot RAM window)
        uc.mem_map(0x7F0000, 0x20000)                        # RAM 0x7F0000-0x80FFFF
        uc.mem_map(0x6F0000, 0x20000)                        # peripherals
        self.mmio = collections.Counter(); self.unmapped = []
        self.wd = 0
        uc.hook_add(UC_HOOK_MEM_READ | UC_HOOK_MEM_WRITE, self._mmio, begin=0x6F0000, end=0x70FFFF)
        uc.hook_add(UC_HOOK_MEM_UNMAPPED, self._unmapped)
        uc.reg_write(UC_PPC_REG_1, 0x7F8300)                 # stack as the bootloader leaves it
        # external flash 0x000000-0x1FFFFF, JEDEC/AMD command set (unlock 0x1554/0xAA8 on a 32-bit bus)
        self.flash_cmds = []          # (command, address) the block issued
        self.flash_bad = []           # writes that weren't part of a valid command
        self._seq = []
        self._restore = {}
        self._fetch_in_flash = 0      # instructions executed from flash after a flash command
        uc.hook_add(UC_HOOK_MEM_WRITE, self._flash_write, begin=0x000000, end=0x1FFFFF)
        # the erase takes effect before the next read of the flash (the block's status polling)
        uc.hook_add(UC_HOOK_MEM_READ, lambda uc, acc, a, sz, v, u: self.settle_flash(), begin=0x000000, end=0x1FFFFF)
        self.pc = 0x060040                                   # code after the 16 magic words

    SECTOR = 0x10000

    def _flash_write(self, uc, access, addr, size, value, _):
        v = value & 0xFF
        # flash never stores a bus write as data (commands/stray writes alike); Unicorn applies the
        # write after this hook, so put the old bytes back before the next flash read
        self._restore.setdefault((addr, size), bytes(uc.mem_read(addr, size)))   # first (true) contents only
        self._seq.append((addr, v))
        seq = self._seq
        unlock = [(0x1554, 0xAA), (0xAA8, 0x55)]
        if seq[:2] != unlock[:len(seq[:2])]:
            self.flash_bad.append((hex(addr), hex(value))); self._seq = []
            return
        if len(seq) == 3 and seq[2] not in ((0x1554, 0x80), (0x1554, 0xA0)):
            self.flash_bad.append(('bad command', hex(addr), hex(value))); self._seq = []
            return
        if len(seq) == 6 and seq[2] == (0x1554, 0x80):
            if seq[3:5] == unlock and v == 0x30:
                base = addr & ~(self.SECTOR - 1)
                self.flash_cmds.append(('sector erase', hex(base)))
                # erase completes when the write lands; restore the bytes after the hook's write
                self._erase = base
            elif seq[3:5] == unlock and v == 0x10 and addr == 0x1554:
                self.flash_cmds.append(('CHIP ERASE', hex(addr)))
                self._erase = 'chip'
            self._seq = []

    def settle_flash(self):
        for (a, _), old in self._restore.items(): self.uc.mem_write(a, old)
        self._restore.clear()
        e = getattr(self, '_erase', None)
        if e is None: return
        self._erase = None
        if e == 'chip': self.uc.mem_write(0, b'\xFF' * 0x200000)
        else: self.uc.mem_write(e, b'\xFF' * self.SECTOR)

    def _mmio(self, uc, access, addr, size, value, _):
        w = access == UC_MEM_WRITE
        self.mmio[(addr, 'W' if w else 'R', size)] += 1
        if addr == 0x6FC00E and w: self.wd += 1
        if self.can: self.can.access(uc, w, addr, size, value)

    def _unmapped(self, uc, access, addr, size, value, _):
        self.unmapped.append((hex(uc.reg_read(UC_PPC_REG_PC)), access, hex(addr), size))
        return False

    def run(self, count: int):
        try:
            self.uc.emu_start(self.pc, 0xFFFFFFFF, count=count)
        except UcError as e:
            self.log(f'stopped: {e} at pc={self.uc.reg_read(UC_PPC_REG_PC):#x}')
        self.pc = self.uc.reg_read(UC_PPC_REG_PC)
        return self.pc


if __name__ == '__main__':
    m = Machine(open(READER, 'rb').read(), open(IMAGE, 'rb').read() if IMAGE else None)
    pcs = collections.Counter()
    m.uc.hook_add(UC_HOOK_CODE, lambda uc, a, s, u: pcs.update([a]))
    m.run(300_000)
    print(f'pc after 300k instructions: {m.pc:#x}   watchdog services: {m.wd}')
    print('hot loop pcs:', [hex(a) for a, _ in pcs.most_common(12)])
    print('unmapped:', m.unmapped[:5])
    print('MMIO accesses (addr, R/W, size): count')
    for (a, rw, s), n in sorted(m.mmio.items()): print(f'  {a:#08x} {rw} {s}  x{n}')
