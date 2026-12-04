/* SIM2K-141 open reader - entry (see docs/SIM2K141_reader.md).
   The bootloader stores this block in flash at 0x060000 and calls 0x060040 at reset when
   0x06003C holds 0x5AA556C9. We copy ourselves to RAM first, because the reader erases its own
   flash copy (so the next reset starts the normal program) and can't run from flash while it does. */
	.section .header, "a"
	.rept 16
	.long 0x5AA556C9
	.endr

	.section .boot, "ax"
	.globl _start
_start:
	mtspr	81, 0			/* EID: interrupts off, everything is polled */
	lis	3, _ram_lma@ha		/* copy [_ram_lma, +_ram_size) from flash to _ram_vma */
	addi	3, 3, _ram_lma@l
	lis	4, _ram_vma@ha
	addi	4, 4, _ram_vma@l
	lis	5, _ram_size@ha
	addi	5, 5, _ram_size@l
	srwi.	5, 5, 2
	beq	2f
	mtctr	5
	subi	3, 3, 4
	subi	4, 4, 4
1:	lwzu	0, 4(3)
	stwu	0, 4(4)
	bdnz	1b
2:	lis	1, 0x7F			/* stack top 0x7FF000 */
	ori	1, 1, 0xF000
	li	0, 0
	stwu	0, -16(1)
	lis	3, reader_main@ha
	addi	3, 3, reader_main@l
	mtctr	3
	bctr				/* continue in RAM */

	.section .note.GNU-stack,"",@progbits
