/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * The memory map (MPU), the cache ways and the exception vectors of a TOPS core, for an RX core that reads the
 * heads of its frames where they lie in DRAM (tops.c, command 0x1f). The toolchain is built for another core
 * (dc233c), which has no MPU: WPTLB has the encoding of WDTLB there, and the special registers it does not know are
 * written as bytes. Special registers: 90 MPUENB, 97 MEMCTL, 98 CACHEADRDIS.
 *
 * Measured on an R4 Pro with the test image mp2 (29.12.2026): with this map a line of 128 bytes from DRAM takes
 * about 160 cycles, every further word of it none, and the addresses the program uses today cost what they did.
 */
#define EXC		0x400001c0	/* OUTW[112]: cause, pc, address, count */
#define E_CAUSE		0
#define E_PC		4
#define E_ADDR		8
#define E_COUNT		12

	.macro	wsr_n reg, sr
	.byte	(\reg << 4), \sr, 0x13
	.endm

/*
 * The vectors, relative to VECBASE: kernel 0x21c, user 0x23c, double exception 0x25c (as in the vendor's image).
 * There is nothing to go back to: the core notes the exception and parks. It stops reloading its watchdog that way,
 * and the host restarts the program.
 */
	.section .vec, "ax"
	.literal_position
	.literal .Lexc, EXC
	.org	0x21c
	j	exc
	.org	0x23c
	j	exc
	.org	0x25c
park:	j	park
	.org	0x280
exc:	l32r	a0, .Lexc
	rsr.exccause a2
	s32i	a2, a0, E_CAUSE
	rsr.epc1 a2
	s32i	a2, a0, E_PC
	rsr.excvaddr a2
	s32i	a2, a0, E_ADDR
	l32i	a2, a0, E_COUNT
	addi	a2, a2, 1
	s32i	a2, a0, E_COUNT
	j	park

	.text
	.literal_position
	.literal .Ltab, mpu_tab
	.literal .Ltab_end, mpu_tab_end
	.literal .Lmemctl, 0xffffff08	/* all cache ways, as the vendor's start code sets it */

/*
 * void map_on(void): the cache ways on, all 16 entries of the map off, then the table from its last entry down into
 * entries 15, 14, ... (the start addresses must rise with the entry number at any time).
 */
	.align	4
	.global	map_on
map_on:
	l32r	a2, .Lmemctl
	wsr_n	2, 97
	isync
	movi	a2, 0
	wsr_n	2, 98
	movi	a3, 0
1:	memw
	wdtlb	a3, a2		/* WPTLB at = entry number, as = 0: off */
	addi	a3, a3, 1
	bltui	a3, 16, 1b
	l32r	a4, .Ltab_end
	l32r	a5, .Ltab
	movi	a6, 15
2:	addi	a4, a4, -8
	l32i	a7, a4, 4
	l32i	a8, a4, 0
	or	a7, a7, a6
	memw
	wdtlb	a7, a8		/* WPTLB at = type | access | entry number, as = start address | 1 */
	addi	a6, a6, -1
	bne	a4, a5, 2b
	isync
	ret

/* u32 map_rsr(u32 which): 0 MEMCTL, 1 CACHEADRDIS, 2 MPUENB */
	.macro	rsr_n reg, sr
	.byte	(\reg << 4), \sr, 0x03
	.endm
	.align	4
	.global	map_rsr
map_rsr:
	beqz	a2, 1f
	addi	a2, a2, -1
	beqz	a2, 2f
	rsr_n	2, 90
	ret
1:	rsr_n	2, 97
	ret
2:	rsr_n	2, 98
	ret

/* void map_off(u32 memctl, u32 cacheadrdis): the map off, both registers as they were */
	.align	4
	.global	map_off
map_off:
	movi	a4, 0
	movi	a5, 0
1:	memw
	wdtlb	a5, a4
	addi	a5, a5, 1
	bltui	a5, 16, 1b
	isync
	wsr_n	2, 97
	wsr_n	3, 98
	isync
	ret

/*
 * The map: start address | 1, type (20:12) | access (11:8). Types and access as in the vendor's table: 0x007 device
 * with buffered writes, 0x018 not cached, 0x0f7 cached with write back, 0x0c4 cached with write through; access 0
 * none, 0xe read and write, 0xf also execute. The addresses the program uses today (0x09..., 0x15...) stay
 * uncached. DRAM is cached at its own address from 0x40050000, except where the core sees the packet SRAM
 * (0x4e000000) and the cluster L2 (0x4e100000) instead: chunks there are not read in place (map_ok() in tops.c).
 */
	.align	4
mpu_tab:
	.word	0x00000001, 0x00006000
	.word	0x09100001, 0x00007e00
	.word	0x20000001, 0x00006000
	.word	0x40000001, 0x00018e00
	.word	0x40008001, 0x00006000
	.word	0x40020001, 0x00018f00
	.word	0x40028001, 0x00006000
	.word	0x40050001, 0x000f7e00
	.word	0x4e000001, 0x000f7e00
	.word	0x4e100001, 0x000f7e00
	.word	0x4e128001, 0x000c4e00
	.word	0x4e140001, 0x000f7e00
mpu_tab_end:
