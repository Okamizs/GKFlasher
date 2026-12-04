"""Minimal MPC5xx TouCAN model + tester-side ISO-TP, enough to talk to a reader in the emulator.

TouCAN A (as the reader sets it up): registers at 0x707080, 16 message buffers of 16 bytes at
0x707100. Buffer layout: +0 timestamp, +1 CODE<<4|LEN, +2 ID_HIGH (std id << 5), +4 ID_LOW,
+6..+13 data. RX buffer empty = code 0x4, full = 0x2; TX inactive = 0x8, transmit = 0xC.
IFLAG (0x7070A4) bit n = buffer n done; cleared by writing 0 to the bit.
"""
from unicorn import UC_MEM_WRITE

BASE, MB, IFLAG, SCI_SR = 0x707080, 0x707100, 0x7070A4, 0x70500C   # SCI1 (K-line) status


class TouCAN:
    def __init__(self, log=None):
        self.tx = []                 # frames the reader sent: (id, bytes)
        self.rxq = []                # frames waiting to be delivered to the reader: (id, bytes)
        self.iflag = 0               # shadow of IFLAG: the emulator can't veto a write, so reads come from here
        self.log = log

    def mb(self, n): return MB + 16 * n

    def access(self, uc, write, addr, size, value):
        if not write and addr == SCI_SR:                      # QSMCM SCI1 status: idle line, nothing received
            uc.mem_write(SCI_SR, (0x0180).to_bytes(2, 'big'))  # TDRE | TC
            return
        if addr == IFLAG:
            if write: self.iflag &= value & 0xFFFF            # flags written as 0 are cleared
            else: uc.mem_write(IFLAG, self.iflag.to_bytes(2, 'big'))
            return
        if write and size == 1 and (addr - MB) % 16 == 1 and MB <= addr < MB + 256:
            n = (addr - MB) // 16; code = (value >> 4) & 0xF; length = value & 0xF
            if code == 0xC:                                   # transmit request
                idh = int.from_bytes(uc.mem_read(self.mb(n) + 2, 2), 'big')
                data = bytes(uc.mem_read(self.mb(n) + 6, length))
                self.tx.append((idh >> 5, data))
                # transmission completes at once: buffer back to TX-inactive, flag set
                self.done_tx = (n, length)
                if self.log: self.log(f'  ECU  -> {idh >> 5:03X} {data.hex(" ").upper()}')

    def settle(self, uc):
        """Called between emulation slices: finish transmissions, deliver one queued frame."""
        if getattr(self, 'done_tx', None):
            n, length = self.done_tx; self.done_tx = None
            uc.mem_write(self.mb(n) + 1, bytes([0x80 | length]))
            self.iflag |= 1 << n
        if self.rxq:
            code = uc.mem_read(self.mb(0) + 1, 1)[0] >> 4
            if code == 0x4 and not self.iflag & 1:            # RX buffer 0 empty and acknowledged
                cid, data = self.rxq.pop(0)
                uc.mem_write(self.mb(0) + 2, (cid << 5).to_bytes(2, 'big') + b'\0\0')
                uc.mem_write(self.mb(0) + 6, data.ljust(8, b'\0'))
                uc.mem_write(self.mb(0) + 1, bytes([0x20 | len(data)]))
                self.iflag |= 1
                if self.log: self.log(f'  TST  -> {cid:03X} {data.hex(" ").upper()}')


class Tester:
    """Tester side of ISO-TP on 7E0/7E8: send a request, collect the (possibly multi-frame) reply."""
    def __init__(self, machine, can, slice_=20000, max_slices=400):
        self.m, self.can, self.slice, self.max = machine, can, slice_, max_slices

    def pump(self):
        self.m.run(self.slice); self.can.settle(self.m.uc)

    def request(self, payload: bytes) -> bytes | None:
        if len(payload) <= 7:
            self.can.rxq.append((0x7E0, bytes([len(payload)]) + payload + bytes(7 - len(payload))))
        else:
            raise NotImplementedError('multi-frame requests')
        start = len(self.can.tx); msg = None; need = 0
        for _ in range(self.max):
            self.pump()
            while start < len(self.can.tx):
                cid, d = self.can.tx[start]; start += 1
                if cid != 0x7E8 or not d: continue
                t = d[0] >> 4
                if t == 0:
                    return d[1:1 + (d[0] & 0xF)]
                if t == 1:
                    need = ((d[0] & 0xF) << 8) | d[1]; msg = bytearray(d[2:])
                    self.can.rxq.append((0x7E0, bytes([0x30, 0, 0, 0, 0, 0, 0, 0])))   # flow control
                elif t == 2 and msg is not None:
                    msg += d[1:]
                    if len(msg) >= need: return bytes(msg[:need])
        return None
