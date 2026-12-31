/* TOPS offload core: code (and its literals) in ITCM from the reset vector; no data sections allowed */
ENTRY(_start)
SECTIONS
{
	.text 0x40020000 : { *(.text.start) start.o(.text) *(.literal .text .literal.* .text.*) }
	/* the exception vectors of a core that runs with the memory map (map.S), VECBASE = 0x40027000 */
	.vec 0x40027000 : { KEEP(*(.vec)) }
	/DISCARD/ : { *(.comment) *(.xtensa.info) *(.xt.*) }
	.check : { *(.rodata* .data* .bss* COMMON) }
	ASSERT(SIZEOF(.check) == 0, "tops-aqm must not use data sections")
	ASSERT(SIZEOF(.text) <= 0x7000, "the code must end below the vectors")
	ASSERT(SIZEOF(.vec) <= 0x1000, "ITCM is 32 KiB")
}
