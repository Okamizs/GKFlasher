/* Stored by the bootloader at 0x060000 (flash), started at 0x060040, runs from RAM at 0x7FA000. */
ENTRY(_start)
SECTIONS
{
	. = 0x060000;
	.header : { KEEP(*(.header)) }
	. = 0x060040;
	.boot : { KEEP(*(.boot)) }
	_ram_lma = ALIGN(4);
	.text 0x7FA000 : AT(_ram_lma) { *(.text*) *(.rodata*) . = ALIGN(4); }
	_ram_vma = ADDR(.text);
	_ram_size = SIZEOF(.text);
	.bss 0x7FD000 (NOLOAD) : { *(.bss*) *(COMMON) }
	/DISCARD/ : { *(.comment) *(.eh_frame*) *(.note*) *(.data*) *(.sdata*) *(.sbss*) *(.got*) }
}
