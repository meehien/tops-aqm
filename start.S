/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Reset entry for C code on a TOPS core (call0 ABI, so no register windows, no window vectors). PS is set to
 * INTLEVEL 15 to keep interrupts masked. EXCM is cleared because LOOP does not loop back while EXCM is set.
 * Stack: top of the 32 KiB DTCM. tops_main() does not return.
 */
	.text
	.global	_start
_start:
	j	1f
	.literal_position
	.literal .Lstack, 0x40008000
	.literal .Lmain, tops_main
	.align	4
1:	movi	a0, 0x0f		/* PS: INTLEVEL 15 (interrupts masked), EXCM 0: with EXCM set, as after reset, */
	wsr.ps	a0			/* zero-overhead loops (LOOP) run their body only once */
	rsync
	l32r	a1, .Lstack
	l32r	a0, .Lmain
	callx0	a0
2:	j	2b
