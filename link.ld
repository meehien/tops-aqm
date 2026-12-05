/* TOPS offload core: code (and its literals) in ITCM from the reset vector; no data sections allowed */
ENTRY(_start)
SECTIONS
{
	.text 0x40020000 : { *(.text.start) start.o(.text) *(.literal .text .literal.* .text.*) }
	/DISCARD/ : { *(.comment) *(.xtensa.info) *(.xt.*) }
	.check : { *(.rodata* .data* .bss* COMMON) }
	ASSERT(SIZEOF(.check) == 0, "tops-aqm must not use data sections")
	ASSERT(SIZEOF(.text) <= 0x8000, "ITCM is 32 KiB")
}
