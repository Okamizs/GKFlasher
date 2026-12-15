# SIM2K-141 reader block - interface spec

What any reader block for the Genesis Coupe 2.0T (BK1) SIM2K-141 must do to work with the stock
bootloader and with GKFlasher's `--sim2k-reader`. Facts here come from (a) lossless CAN captures of a
factory-tool read and (b) running that tool's reader as a black box in a PowerPC emulator
(`tools/reader_emu`) and observing its bus traffic and hardware accesses. No code from it is used.

## Loading and starting
1. Tester: `27` login, `31 06`, `34 06 00 00 00 <size24>`, `36` blocks, `37`, `11 01`.
   The block is stored at CPU address **0x060000** and survives the reset.
2. Bootloader at reset (vector 0x100 -> 0x9DA0): sets r1 = 0x7F8300, r13 = 0x7FFFF0, r2 = 0x17FF0,
   then reads the word at **0x06003C**. If it is **0x5AA556C9** it calls **0x060040** (`bl`) before
   any other initialisation - PLL, TouCAN and pins are still at reset defaults.
3. The factory block fills 0x060000-0x06003F with 0x5AA556C9 (16 words); code starts at 0x060040.
   Whether the bootloader's download step checks more than that (other header words, a trailer,
   a checksum) is unknown - first hardware test answers it.

## Hardware the block must bring up itself (MPC5xx, internal registers at 0x400000)
| What | Address | Value / action |
|---|---|---|
| Interrupts | SPR 81 (EID) | write any value: interrupts off, everything is polled |
| PLL | 0x6FC384 key, 0x6FC284 PLPRCR | key 0x55CCAA33, then 0x00D040C0 (the clock the CAN timing below assumes) |
| Watchdog | 0x6FC00E SWSR | write 0x556C then 0xAA39 regularly (the factory block services it every loop) |
| TouCAN A | 0x707080 MCR | write 0x0200 (soft reset), configure, then 0x0000 (run) |
| | 0x707086/87/88/89 | CTRL0 0x02, CTRL1 0x05, PRESDIV 0x03, CTRL2 0xD3 -> 500 kbit/s |
| | 0x707090-0x70709A | acceptance masks 0xFFFF (exact match) |
| | 0x7070A0/A2/A4 | ESTAT 0, IMASK 0 (polled), IFLAG cleared |
| | 16 message buffers at 0x707100 (16 B each) | +1 CODE<<4\|LEN, +2 ID_HIGH = std id << 5, +6.. data |
| | MB0 | receive, id **0x7E0** (ID_HIGH 0xFC00), code 0x4 (empty) |
| | MB1 | transmit, id **0x7E8** (ID_HIGH 0xFD00), code 0x8 (inactive), send = 0xC\|len |
| | MB2-15 | code 0 (off) |
| | IFLAG 0x7070A4 | bit n = MB n done; clear by writing 0 to the bit. Read TIMER (0x70708A) after reading a receive buffer to release its lock |
| SCI1 (K-line) | 0x705008-0x70500E | the factory block also opens SCI1 (0x54 / 0x0C) and polls it; not needed for CAN-only |

## Protocol (ISO-TP on 7E0 -> 7E8, ECU flow control 30 00 00)
Requests are single frames. Replies longer than 7 bytes are sent as FF + CFs after the tester's flow control.

| Request | Reply (factory block, observed) |
|---|---|
| `81` | `C1 43 4C` |
| `10 85` | `50 85`; any other `10 xx` -> `7F 10 12` |
| `3E [xx]` | `7E` |
| `23 a2 a1 a0 n`, 1 <= n <= 0xFE | `63` + n bytes read directly from CPU address a2a1a0 (flash is at 0x000000-0x1FFFFF) |
| `23` with n = 0, n > 0xFE or wrong length | `7F 23 12` |
| `23` beyond 0x200000 | factory block faults (no reply) - a new block should answer `7F 23 31` |
| `11 90` | `51 90`, then jump to 0x100 (the ECU restarts into the normal program) |
| any other `11 xx` | `7F 11 12` |
| anything else | `7F <sid> 11` |

A full read is 8257 x `23 aaaaaa FE` from 0x000000 to 0x200000, then `11 90`.

## Bundled build
`tools/sim2k141_reader/sim2k141_open_reader.bin`, 3172 bytes, SHA-256 `8e7b99b30c9afdb8b820ce7b8a78fd48b026be1c11a6453e915f7ef956b977d8`
(gcc-powerpc-linux-gnu 13, `build.sh`). If its staging erase fails it puts the flash back in read
mode (`F0`) and retries, up to 3 times. GKFlasher's check after `11 90` catches a persistent failure.
