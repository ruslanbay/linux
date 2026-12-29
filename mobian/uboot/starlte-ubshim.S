/* SPDX-License-Identifier: GPL-2.0 */
/*
 * starlte-ubshim: what S-Boot jumps to in BOOT's kernel slot on the
 * Galaxy S9 (SM-G960F, Exynos 9810), in front of U-Boot. After the S20 FE's
 * r8s-ubshim.S. Before any U-Boot code runs:
 *  - an arm64 Image header with text_offset 0x80000: the S9's S-Boot wants
 *    it (the S9+ mainline port and uniLoader's starlte board); U-Boot's own
 *    header says 0;
 *  - DECON-F HW_SW_TRIG_CONTROL (0x16030070 = 0x1281), so the framebuffer
 *    S-Boot set up at 0xcc000000 reaches the panel;
 *  - PMU INFORM2 = 0x12345678, so S-Boot doesn't pick LPM charging on the
 *    next reset (downstream sec_reboot.c, "LPM mode prevention");
 *  - PMU INFORM3 = 0x12345674 (recovery): bring-up, as the S9+ port does,
 *    so a panic, a hang the board resets from, or a forced restart lands in
 *    TWRP (RECOVERY), where ramoops and /proc/last_kmsg can be read. A clean
 *    reboot from Linux or a U-Boot menu entry writes its own reason first;
 *  - both cluster watchdogs stopped (WTCON 0x10050000, 0x10060000): S-Boot
 *    and TWRP's kernel may leave them armed (S9+ port notes). No 9810
 *    watchdog is armed in stage 1.
 *  - the FIT 4 MiB into the slot (make-boot.sh puts it there): S-Boot runs
 *    the kernel slot where it read the boot image, which moves from image to
 *    image (TWRP 0x80114000, stage 3a 0x8014c000, stage 3b 0x80170000; not
 *    0x80080000), so the shim looks at its own address + 4 MiB for the FDT
 *    magic and leaves a record at STLT_REC for U-Boot (starlte_pick):
 *      +0x00 "STLT"  +0x08 the shim's address  +0x10 the FIT's (0: none)
 *      +0x18 the FIT's totalsize (0: none)
 * Then U-Boot, 4 KiB further on, with S-Boot's x0-x3 (x0 = its FDT).
 */
#define STLT_REC		0x91fff000	/* RAM: past S-Boot's logs (0x9179c000), below the kernel (0xa0000000) */
#define STLT_MAGIC		0x544c5453	/* "STLT" */
#define FIT_OFFSET		0x400000
#define FDT_MAGIC_LE		0xedfe0dd0	/* d0 0d fe ed */
#define PMU_BASE		0x14060000
#define PMU_INFORM2		0x808
#define PMU_INFORM3		0x80c
#define INFORM2_NOT_LPM		0x12345678
#define INFORM3_RECOVERY	0x12345674
#define WDT0_BASE		0x10050000
#define WDT1_BASE		0x10060000
#define DECON_TRIG		0x16030070
#define DECON_TRIG_VAL		0x1281

	.text
	.globl _start
_start:
	b	code			/* code0 */
	.word	0			/* code1 */
	.quad	0x80000			/* text_offset */
	.quad	_end - _start		/* image_size */
	.quad	0xa			/* flags: LE, 4 KiB pages, anywhere */
	.quad	0, 0, 0			/* res2-res4 */
	.ascii	"ARM\x64"		/* magic */
	.word	0			/* res5 */

code:
	mov	x19, x0
	mov	x20, x1
	mov	x21, x2
	mov	x22, x3

	ldr	x9, =DECON_TRIG
	ldr	w10, =DECON_TRIG_VAL
	str	w10, [x9]

	ldr	x8, =PMU_BASE
	ldr	w10, =INFORM2_NOT_LPM
	str	w10, [x8, #PMU_INFORM2]
	ldr	w10, =INFORM3_RECOVERY
	str	w10, [x8, #PMU_INFORM3]

	ldr	x9, =WDT0_BASE
	str	wzr, [x9]
	ldr	x9, =WDT1_BASE
	str	wzr, [x9]

	adr	x9, _start
	ldr	x10, =FIT_OFFSET
	add	x10, x9, x10
	ldr	w11, [x10]
	ldr	w12, =FDT_MAGIC_LE
	ldr	w13, [x10, #4]
	rev	w13, w13
	cmp	w11, w12
	csel	x14, x10, xzr, eq
	csel	x13, x13, xzr, eq
	ldr	x8, =STLT_REC
	ldr	w10, =STLT_MAGIC
	str	w10, [x8]
	str	wzr, [x8, #4]
	str	x9, [x8, #8]
	str	x14, [x8, #16]
	str	x13, [x8, #24]

	dsb	sy
	isb
	mov	x0, x19
	mov	x1, x20
	mov	x2, x21
	mov	x3, x22
	b	payload

	.ltorg
	.ascii	"starlte-ubshim2"

	.balign	4096
payload:
	.incbin	UBOOT_BIN
	.balign	8
_end:
