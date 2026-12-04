#!/bin/sh
# Builds sim2k141_open_reader.bin (raw image for 0x060000). Needs a powerpc gcc (e.g. gcc-powerpc-linux-gnu).
set -e
cd "$(dirname "$0")"
CC=${CC:-powerpc-linux-gnu-gcc}
OBJCOPY=${OBJCOPY:-powerpc-linux-gnu-objcopy}
$CC -mcpu=powerpc -mbig-endian -msoft-float -mstrict-align -mno-sdata -G 0 -fno-pic -O2 \
    -ffreestanding -fno-builtin -fno-delete-null-pointer-checks -Wno-array-bounds -nostdlib -nostartfiles -fno-asynchronous-unwind-tables \
    -Wall -Wextra -T link.ld -o reader.elf start.S reader.c
$OBJCOPY -O binary -j .header -j .boot -j .text reader.elf sim2k141_open_reader.bin
ls -l sim2k141_open_reader.bin
