// SPDX-License-Identifier: GPL-2.0-only
/*
 * Suspend-to-RAM ("deep") on the Samsung Exynos 9810, as Samsung's kernel
 * for the Galaxy S9 does it: its system power mode SYS_SLEEP (index 8 of
 * enum sys_powerdown, PSCI index 0x85, PSCI_SYSTEM_SLEEP).
 *
 * Stock (exynos-pm.c, exynos-powermode.c, cal-if's pmucal_system.c and
 * pmucal_rae.c, the tables of flexpmu_cal_system_exynos9810.h):
 *
 *   syscore suspend, on CPU0 with the other cores off (exynos_pm_syscore_
 *   suspend -> exynos_prepare_sys_powerdown(SYS_SLEEP)):
 *     the PMU's IDLE_IP_MASK0-3 for the mode (all ones: no IP is watched),
 *     EINT_WAKEUP_MASK from the external interrupts set to wake the system,
 *     the mode's WAKEUP_MASKs (stock DT, exynos-powermode/wakeup-masks),
 *     then cal_pm_enter(SYS_SLEEP): the power-mode hint SLEEP (4) in the
 *     core's CPU_INFORM, save_sleep saved, enter_sleep run
 *   enter: CPU_SUSPEND with PSCI_SYSTEM_SLEEP (stock's psci_suspend_
 *     customized_finisher: id 0, type 0, affinity level 3), resuming at
 *     cpu_resume; a return from the call is an early wake-up
 *   syscore resume: exit_sleep run, or earlywkup_sleep after an early
 *     wake-up, then save_sleep restored, then the reason logged from the
 *     PMU's WAKEUP_STAT
 *
 * The rows are stock's, converted by scripts/exynos9810-pm-tables.py into
 * exynos9810-pm-tables.h, and applied here as pmucal_rae applies them. A
 * conditional row's register is never read or written unless its condition
 * holds. Stock's pmucal_lpm_init, which it runs once at boot, is in the tables
 * too, but is only run, once at the first suspend, if the lpm_init parameter
 * asks for it, or at once when lpm_init_now is written; even then the rows
 * that touch the G3D, audio, shortstop, PS_HOLD and DCF registers are left
 * out unless lpm_init_stock (all of them but PS_HOLD's, as the phone's power
 * hold is not this driver's) or lpm_init_all is set, and rows in a block of
 * a power domain are left out while that domain is off.
 *
 * Nothing is read or written before the first suspend: the probe only maps
 * the blocks. Bound, it makes "deep" available in /sys/power/mem_sleep (the
 * firmware's PSCI 0.1 has no SYSTEM_SUSPEND, so it is otherwise missing).
 *
 * Some of what is done here was found by comparing notes with ztOS's own
 * SYS_SLEEP backend for this phone (its credit is at the pin table below):
 * that the SoC RTC alarm's wake bit must be open, that the MIF hold is
 * written again after the firmware call, EINT_WAKEUP_MASK2 all ones, and that
 * the TOP pins and WDT0 lose their registers. Facts only: none of its code.
 *
 * The cores and the M3 cluster are taken down by exynos9810-cpupm.c, through
 * CPU hotplug, before the syscore step; CPU0 is the only core left here.
 */

#define pr_fmt(fmt) "exynos9810-pm: " fmt

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/irq.h>
#include <linux/irqdomain.h>
#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/printk.h>
#include <linux/arm-smccc.h>
#include <linux/cpumask.h>
#include <linux/psci.h>
#include <uapi/linux/psci.h>
#include <linux/suspend.h>
#include <linux/syscore_ops.h>
#include <linux/soc/samsung/s9p-clkgate.h>
#include <asm/arch_timer.h>
#include <clocksource/arm_arch_timer.h>
#include <asm/barrier.h>
#include <asm/smp_plat.h>
#include <asm/cputype.h>
#include <asm/suspend.h>

/* stock's enum pmucal_seq_acctype (pmucal_common.h) */
enum exynos9810_pm_access {
	PMUCAL_READ,
	PMUCAL_WRITE,
	PMUCAL_COND_READ,
	PMUCAL_COND_WRITE,
	PMUCAL_SAVE_RESTORE,
	PMUCAL_COND_SAVE_RESTORE,
	PMUCAL_WAIT,
	PMUCAL_CHECK_SKIP,
	PMUCAL_COND_CHECK_SKIP,
	PMUCAL_WRITE_WAIT,
	PMUCAL_WRITE_RETURN,
	PMUCAL_DELAY,
};

/* a row the lpm_init parameter alone does not run */
#define EXYNOS9810_PM_SKIP	BIT(0)

struct exynos9810_pm_base {
	u32 phys;
	u32 size;
};

/* stock's struct pmucal_seq, without the run-time fields */
struct exynos9810_pm_seq {
	u8 type;
	u32 base;
	u32 offset;
	u32 mask;
	u32 value;
	u32 cond_base;
	u32 cond_offset;
	u32 cond_mask;
	u32 cond_value;
	const char *name;
	u8 flags;
	u16 pd_status;	/* PMU offset of the STATUS of the row's domain */
};

#include "exynos9810-pm-tables.h"

#define EXYNOS9810_PMU_BASE		0x14060000
#define PMU_IDLE_IP_MASK(n)		(0x03f0 + 4 * (n))
#define PMU_NUM_IDLE_IP			4
#define PMU_WAKEUP_STAT			0x0600
#define PMU_EINT_WAKEUP_MASK		0x060c
#define PMU_EINT_WAKEUP_MASK2		0x061c	/* EINT 32 on: none wakes here */
#define PMU_EXTRA_WAKEUP_STAT		0x0640
#define PMU_CPU_INFORM(n)		(0x0860 + 4 * (n))
#define PMU_FLEXPMU_INFORM		0x0880
#define PMU_PD_ON			0xf

/* flexpmu_cal_define_exynos9810.h */
#define CPU_INFORM_CLEAR		0
#define CPU_INFORM_SLEEP		4

/* psci_power_state_pack(0, 0, 3), stock's PSCI_SYSTEM_SLEEP */
#define EXYNOS9810_PSCI_SYSTEM_SLEEP	0x03000000

#define WAKEUP_STAT_EINT		BIT(0)
#define WAKEUP_STAT_RTC_ALARM		BIT(1)

/*
 * The APM's MIF sequencing switch: stock's exynos-flexpmu-dbg "mif_always_on"
 * debugfs file, data-base 0x204f800 (stock DT exynos_flexpmu_dbg) + data line
 * DID_MIF_ALWAYS_ON (21) * 16 + 0xc. 1 (its boot value): the APM may take
 * MIF and the DRAM down in SYS_SLEEP; 0: it keeps them up. Held at 0 from
 * .begin to .end while mif_hold is set, and written again after the PSCI
 * call returns; its own value goes back at .end, whatever happened between.
 */
#define EXYNOS9810_APM_MIF_ALWAYS_ON	0x0204f95c

/*
 * The TOP domain's pin controllers (the four below; their banks are
 * pinctrl-exynos-arm64.c's exynos9810_pin_banks4-7, all EXYNOS850 "off"
 * banks, 0x20 apart) come out of SYS_SLEEP with every register at its reset
 * value. exit_sleep lets go of the pads' retention straight away, and
 * pinctrl-samsung writes the banks back only in its noirq resume, so for that
 * stretch each output would sit at its reset state. Stock avoids it by
 * restoring pinctrl in syscore resume, before PMUCAL releases the pads; here
 * CON, DAT, PUD and DRV are saved at suspend and written back before
 * exit_sleep, and the power-down CON_PDN and PUD_PDN with them (the pads'
 * state in the next sleep; pinctrl's noirq resume writes them again later).
 *
 * Credit: ztOS found this on the Galaxy S9 (the PCAL6524 expander's reset,
 * gpg3-6, dropped in the sleep, and Bluetooth's BT_EN with it), and its table
 * of these controllers and their bank counts is the one used here: Zerone
 * Laboratories' ztos-device-samsung-starlte, power/suspend/platform.c
 * (gpio_banks[], as of commit c5387d1),
 * https://github.com/Zerone-Laboratories/ztos-device-samsung-starlte.
 * Taken as facts about the hardware; the code here is this driver's own.
 */
static const struct {
	u32 base;
	u8 banks;
} exynos9810_pm_pin_ctrl[] = {
	{ 0x10430000, 7 },	/* PERIC0, 7 banks: gpp0..gpp3, gpg0..gpg2 */
	{ 0x10830000, 7 },	/* PERIC1, 7 banks: gpp4..gpp6, gpc0, gpc1, gpd0, gpg3 */
	{ 0x11050000, 1 },	/* FSYS0, 1 bank: gpf0 */
	{ 0x11430000, 2 },	/* FSYS1, 2 banks: gpf1, gpf2 */
};

#define EXYNOS9810_PM_PIN_CTRLS		ARRAY_SIZE(exynos9810_pm_pin_ctrl)
#define EXYNOS9810_PM_PIN_BANKS		7	/* the most in one controller */
#define EXYNOS9810_PM_PIN_REGS		6	/* CON, DAT, PUD, DRV, CON_PDN, PUD_PDN */
#define EXYNOS9810_PM_PIN_STRIDE	0x20

/*
 * The cluster-0 watchdog, which no driver binds but with s3c2410_wdt's
 * sleep_guard: SYS_SLEEP resets it, so its control, data and count go back
 * after exit_sleep, the control off first. A guard that counts through the
 * sleep counts on, from where it was at the syscore step.
 */
#define EXYNOS9810_WDT0			0x10050000
#define WDT_WTCON			0x0
#define WDT_WTCON_ENABLE		BIT(5)
#define WDT_WTDAT			0x4
#define WDT_WTCNT			0x8

/* pmucal_rae_wait(): 1000 polls, 1 us apart */
#define EXYNOS9810_PM_WAIT_US		1000

/* GPIO_ALIVE EINT_PEND (stock exynos-pm reg 0 + 0xa00), one per 8 EINTs */
#define EXYNOS9810_EINT_PEND		0x14050a00
/* GICD_ISPENDRn (stock exynos-pm reg 1, num-gic) */
#define EXYNOS9810_GICD_ISPENDR		0x10101200
#define EXYNOS9810_GICD			0x10101000
#define EXYNOS9810_GICC			0x10102000
#define EXYNOS9810_APM_DBG		0x0204f800
#define EXYNOS9810_APM_MBOX_APM2AP	0x14100010
/* entry_dbg: DECON0 and the fetch channel s9p-decon drives (IDMA G0, DPP0),
 * the registers s9p-decon reads itself; the DPU domain is up (the bootloader
 * left the pipeline running and nothing powers it off) */
#define EXYNOS9810_DECON0		0x16030000
#define EXYNOS9810_IDMA0		0x16071000
#define EXYNOS9810_DPP0			0x16021000
#define EXYNOS9810_GICD_NUM_ISPENDR	16

/* EINT_WAKEUP_MASK is 32 bits, 8 per bank (stock: bit 2 * eint_offset + pin) */
#define EXYNOS9810_PM_EINT_BANKS	4
#define EXYNOS9810_PM_EINT_PINS		8

/*
 * stock DT, exynos-powermode/wakeup-masks: entry 8 (SYS_SLEEP) of each,
 * but for WAKEUP_MASK's bit 1, the SoC RTC's alarm (SPI 31): stock masks it,
 * as its alarms come from the PMIC's RTC (s2mps18, IRQ 277), while this port
 * keeps time and alarms in the SoC's RTC (rtc@141e0000). With stock's
 * 0xd00f7e7e an alarm could not wake the system.
 */
static const struct {
	u32 offset;
	u32 value;
} exynos9810_pm_wakeup_masks[] = {
	{ 0x0610, 0xd00f7e7e & ~WAKEUP_STAT_RTC_ALARM },
	{ 0x0614, 0xffff00ff },
	{ 0x0618, 0xffff00ff },
	{ 0x0644, 0x00000000 },
};

/* stock DT, exynos-pm wakeup_stat_irqno: the SPI behind each WAKEUP_STAT bit */
static const u16 exynos9810_pm_wakeup_stat_spi[32] = {
	0x000, 0x01f, 0x020, 0x021, 0x022, 0x0fd, 0x0fe, 0x000,
	0x000, 0x000, 0x000, 0x0f9, 0x000, 0x000, 0x1d2, 0x000,
	0x05e, 0x05f, 0x000, 0x044, 0x1b8, 0x1b9, 0x1ba, 0x04b,
	0x045, 0x04a, 0x047, 0x000, 0x000, 0x046, 0x000, 0x000,
};

/* and extra_wakeup_stat_irqno/wakeup_stat4, for PMU 0x640 */
static const u16 exynos9810_pm_extra_wakeup_stat_spi[32] = {
	0x064, 0x062, 0x023, 0x1a6, 0x1a6, 0x06c,
};

static bool lpm_init;
module_param(lpm_init, bool, 0644);
MODULE_PARM_DESC(lpm_init,
		 "run stock's pmucal_lpm_init once, at the next suspend (default: no)");

static bool lpm_init_all;
module_param(lpm_init_all, bool, 0644);
MODULE_PARM_DESC(lpm_init_all,
		 "with lpm_init, also its G3D, AUD, shortstop, PS_HOLD and DCF rows (default: no)");

static bool lpm_init_stock;
module_param(lpm_init_stock, bool, 0644);
MODULE_PARM_DESC(lpm_init_stock,
		 "with lpm_init or lpm_init_now, also its G3D, AUD, shortstop and DCF rows, as stock: all but PS_HOLD (default: no)");

static char *lpm_init_match;
module_param(lpm_init_match, charp, 0644);
MODULE_PARM_DESC(lpm_init_match,
		 "with lpm_init or lpm_init_now, only the rows whose name holds this (default: every row)");

static bool mif_hold = true;
module_param(mif_hold, bool, 0644);
MODULE_PARM_DESC(mif_hold,
		 "keep MIF and the DRAM up in the sleep (the APM's MIF sequencing off; default: yes)");

/*
 * The PERIC0 and PERIC1 dividers. Stock's save_sleep leaves them to its
 * clock driver, which sets every rate again after a sleep; this kernel has
 * none, and its fixed clocks are the rates S-Boot set. SYS_SLEEP puts them
 * back to /1 (measured 12-26 with peric1_dbg: DIV_CLK_PERIC1_SPI_CAM0, USI06,
 * USI07, USI08 and USI10 went from /4 to /1, so USI08's and USI10's HSI2C ran
 * from 200 MHz where the device tree says 50), so they are saved after
 * save_sleep and put back after its restore, before the clock-gates replay.
 * The registers are stock's cal-if (exynos9810/cmucal-sfr.c):
 * CLK_CON_DIV_DIV_CLK_PERIC0_UART_DBG to _USI_I2C, PERIC1_I2C_CAM0 to _USI_I2C.
 */
static const struct {
	u32 base;
	u16 first, last;
} exynos9810_pm_divs[] = {
	{ 0x10400000, 0x1800, 0x1828 },	/* PERIC0 */
	{ 0x10800000, 0x1800, 0x1830 },	/* PERIC1 */
};

#define EXYNOS9810_PM_NUM_DIVS	(11 + 13)
#define EXYNOS9810_PM_DIV_BUSY	BIT(16)

/*
 * peric1_dbg: what a sleep leaves of PERIC1's UART_BT and USI10_I2C, the
 * Bluetooth UART and the GPIO expander's bus, neither of which works after
 * one (the expander's first transfer times out, and opening BT's port again
 * hangs CPU0 in request_irq). Read at the syscore suspend, after the replay
 * at the syscore resume and at .end, after the devices' resume, and logged
 * at .end: CMU_TOP's rows of PERIC1's clocks and their PLLs, every PERIC1
 * CMU register of stock's cal-if (exynos9810/cmucal-sfr.c), and of the two
 * blocks only the registers their drivers read themselves (and the USI
 * wrapper's, which the replay and mainline's exynos-usi read), none a FIFO.
 * A block is read only while the gate of its bus clock is not shut by hand.
 * Not the PERIC1 SYSREG: a read of its USI06 SW_CONF (0x1081101c) is a
 * synchronous external abort (measured 12-26), so its modes stay unread.
 * Off unless set.
 */
static bool peric1_dbg;
module_param(peric1_dbg, bool, 0644);

/*
 * 4i12i-dbg (12-26, main's go): what is pending, enabled or held at the
 * moment of the SYS_SLEEP call, logged from .enter right before it. Reads
 * only: the GIC distributor's CTLR, IGROUPR, ISENABLER, ISPENDR, ISACTIVER
 * (all 16 banks), the CPU interface's CTLR, PMR, RPR and HPPIR (never IAR or
 * AIAR: reading them acknowledges an interrupt), the PMU words the rescue
 * script peeks, MAILBOX_APM2AP and the APM SRAM's flexpmu-dbg lines (10 SW_FLAG,
 * 16/17 SOC/MIF counts, 21 MIF_ALWAYS_ON, 22/23 AP/MIF sleep counts), and when
 * each secondary core made its power-down request (exynos9810-cpupm.c).
 */
static bool entry_dbg = true;
module_param(entry_dbg, bool, 0644);
MODULE_PARM_DESC(entry_dbg, "log the GIC, PMU and APM state right before the SYS_SLEEP call (debug)");

/*
 * PSCI AFFINITY_INFO for every core: the firmware is bound as PSCI 0.1 (its
 * DT names only CPU_SUSPEND, CPU_OFF and CPU_ON), so it is first asked once
 * awake (affinity_probe); at the entry only once that answered sanely.
 */
static bool entry_affinity;
module_param(entry_affinity, bool, 0644);
MODULE_PARM_DESC(entry_affinity, "also ask PSCI AFFINITY_INFO for each core at the SYS_SLEEP entry (debug)");
MODULE_PARM_DESC(peric1_dbg,
		 "log PERIC1's UART_BT and USI10_I2C registers around a sleep (default: no)");

#define DBG_CMU_TOP		0x1a240000
#define DBG_PERIC1		0x10800000
#define DBG_GATE_MANUAL		BIT(20)
#define DBG_GATE_CG_VAL		BIT(21)

/* PLL_SHARED0/2 CON0, MUX/DIV_CLKCMU_PERIC1_BUS/IP, the PLLs' DIVs, the gates */
static const u16 exynos9810_pm_dbg_cmu_top[] = {
	0x0120, 0x0220, 0x10b4, 0x10b8, 0x18b8, 0x18bc, 0x18dc, 0x18ec,
	0x20c0, 0x20c4,
};

/*
 * PERIC1's user muxes, UART_BT's and USI_I2C's DIVs, gates, RSTNSYNCs and
 * ports, USI10's, SYSREG's PCLK and the UART_BT, USI10_I2C and SYSREG QCHs
 */
static const u16 exynos9810_pm_dbg_peric1_key[] = {
	0x0100, 0x0108, 0x0120, 0x0128, 0x1814, 0x1828, 0x1830, 0x201c,
	0x2034, 0x2050, 0x20a8, 0x20c0, 0x20c4, 0x20c8, 0x210c, 0x2110,
	0x2114, 0x2118, 0x3024, 0x3028, 0x304c,
};

/* the rest of stock's PERIC1 CMU registers, logged only when changed */
static const u16 exynos9810_pm_dbg_peric1_rest[] = {
	0x0800, 0x0810, 0x0814, 0x1800, 0x1804, 0x1808, 0x180c, 0x1810,
	0x1818, 0x181c, 0x1820, 0x1824, 0x182c, 0x2000, 0x2004, 0x2008,
	0x200c, 0x2010, 0x2018, 0x2020, 0x2024, 0x2028, 0x202c, 0x2030,
	0x2038, 0x203c, 0x2040, 0x2044, 0x2048, 0x204c, 0x2054, 0x2058,
	0x205c, 0x2060, 0x2064, 0x2068, 0x206c, 0x2070, 0x2074, 0x2078,
	0x207c, 0x2080, 0x2084, 0x2088, 0x208c, 0x2090, 0x2094, 0x2098,
	0x209c, 0x20a0, 0x20a4, 0x20ac, 0x20b0, 0x20b4, 0x20b8, 0x20bc,
	0x20cc, 0x20d0, 0x20d4, 0x20d8, 0x20dc, 0x20e0, 0x20e4, 0x20e8,
	0x20ec, 0x20f0, 0x20f4, 0x20f8, 0x20fc, 0x2100, 0x2104, 0x2108,
	0x211c, 0x2120, 0x2124, 0x2128, 0x212c, 0x3004, 0x3008, 0x300c,
	0x3010, 0x3014, 0x3018, 0x301c, 0x3020, 0x302c, 0x3030, 0x3034,
	0x3038, 0x303c, 0x3040, 0x3044, 0x3048, 0x3050, 0x3054, 0x3058,
};

/* ULCON UCON UFCON UMCON UTRSTAT UFSTAT UBRDIV UINTP UINTM, USI_CON USI_OPTION */
static const u16 exynos9810_pm_dbg_uart_bt[] = {
	0x00, 0x04, 0x08, 0x0c, 0x10, 0x18, 0x28, 0x30,
	0x38, 0xc4, 0xc8,
};

/* HSI2C CTL INT_ENABLE INT_STATUS FIFO_STATUS CONF TIMEOUT TRANS_STATUS, USI */
static const u16 exynos9810_pm_dbg_usi10_i2c[] = {
	0x00, 0x20, 0x24, 0x30, 0x40, 0x48, 0x50, 0xc4,
	0xc8,
};

/* USI10 (the S2MPB02's bus), for comparison: USI_CON, USI_OPTION */
static const u16 exynos9810_pm_dbg_usi10[] = { 0xc4, 0xc8 };

struct exynos9810_pm_dbg_blk {
	const char *name;
	u32 base;
	u32 size;		/* mapped */
	u32 gate;		/* its bus clock's gate, in a block before; 0: none */
	const u16 *off;
	unsigned int n;
	bool all;		/* every register logged, not only changed ones */
};

#define DBG_BLK(_name, _base, _size, _gate, _list, _all) \
	{ _name, _base, _size, _gate, _list, ARRAY_SIZE(_list), _all }

static const struct exynos9810_pm_dbg_blk exynos9810_pm_dbg_blks[] = {
	DBG_BLK("cmu_top", DBG_CMU_TOP, 0x3000, 0,
		exynos9810_pm_dbg_cmu_top, true),
	DBG_BLK("peric1", DBG_PERIC1, 0x4000, DBG_CMU_TOP + 0x20c0,
		exynos9810_pm_dbg_peric1_key, true),
	DBG_BLK("peric1", DBG_PERIC1, 0x4000, DBG_CMU_TOP + 0x20c0,
		exynos9810_pm_dbg_peric1_rest, false),
	DBG_BLK("uart_bt", 0x10840000, 0x100, DBG_PERIC1 + 0x20c8,
		exynos9810_pm_dbg_uart_bt, true),
	DBG_BLK("usi10_i2c", 0x10930000, 0x1000, DBG_PERIC1 + 0x2110,
		exynos9810_pm_dbg_usi10_i2c, true),
	DBG_BLK("usi10", 0x10920000, 0x1000, DBG_PERIC1 + 0x2118,
		exynos9810_pm_dbg_usi10, true),
};

#define DBG_NUM_BLKS	ARRAY_SIZE(exynos9810_pm_dbg_blks)
#define DBG_NUM_REGS	(ARRAY_SIZE(exynos9810_pm_dbg_cmu_top) + \
			 ARRAY_SIZE(exynos9810_pm_dbg_peric1_key) + \
			 ARRAY_SIZE(exynos9810_pm_dbg_peric1_rest) + \
			 ARRAY_SIZE(exynos9810_pm_dbg_uart_bt) + \
			 ARRAY_SIZE(exynos9810_pm_dbg_usi10_i2c) + \
			 ARRAY_SIZE(exynos9810_pm_dbg_usi10))

/* before the sleep, after the replay, at .end */
enum { DBG_PRE, DBG_POST, DBG_END, DBG_POINTS };

struct exynos9810_pm_dbg {
	void __iomem *va[DBG_NUM_BLKS];
	u32 val[DBG_POINTS][DBG_NUM_REGS];
	bool read[DBG_POINTS][DBG_NUM_BLKS];
	bool taken[DBG_POINTS];
	unsigned int replayed;
};

struct exynos9810_pm_saved {
	u32 value;
	bool need_restore;
	bool need_skip;
};

struct exynos9810_pm {
	void __iomem *va[ARRAY_SIZE(exynos9810_pm_bases)];
	void __iomem *pmu;
	void __iomem *eint_pend;
	void __iomem *gicd_ispendr;
	void __iomem *gicd;		/* entry_dbg: 0x000-0x33f */
	void __iomem *gicc;		/* entry_dbg: CTLR, PMR, RPR, HPPIR */
	void __iomem *apm_dbg;		/* entry_dbg: flexpmu-dbg lines */
	void __iomem *apm2ap;
	void __iomem *decon0, *idma0, *dpp0;	/* entry_dbg */
	struct device_node *eint_bank[EXYNOS9810_PM_EINT_BANKS];
	struct irq_domain *eint_domain[EXYNOS9810_PM_EINT_BANKS];
	unsigned int num_eint_banks;
	struct exynos9810_pm_saved saved[ARRAY_SIZE(exynos9810_pm_save_sleep)];
	struct syscore syscore;
	u32 eint_mask;
	u32 eint_mask2;		/* EINT_WAKEUP_MASK2 before the sleep */
	void __iomem *mif_word;	/* EXYNOS9810_APM_MIF_ALWAYS_ON */
	u32 mif_saved;		/* its value at .begin */
	bool mif_held;		/* written 0 at .begin, to be put back */
	void __iomem *pins[EXYNOS9810_PM_PIN_CTRLS];
	u32 pin_saved[EXYNOS9810_PM_PIN_CTRLS][EXYNOS9810_PM_PIN_BANKS]
		     [EXYNOS9810_PM_PIN_REGS];
	void __iomem *wdt0;
	u32 wdt0_saved[3];	/* WTCON, WTDAT, WTCNT */
	unsigned int phycpu;
	bool active;		/* in a suspend to "deep" (.begin to .end) */
	bool entered;		/* the SYS_SLEEP entry is done, to be undone */
	bool early_wakeup;	/* the PSCI call returned, or was not made */
	bool lpm_init_done;
	u32 div_saved[EXYNOS9810_PM_NUM_DIVS];
	struct exynos9810_pm_dbg dbg;
};

static struct exynos9810_pm *exynos9810_pm;

static int exynos9810_pm_base_index(u32 phys)
{
	unsigned int lo = 0, hi = ARRAY_SIZE(exynos9810_pm_bases);

	while (lo < hi) {
		unsigned int mid = lo + (hi - lo) / 2;

		if (exynos9810_pm_bases[mid].phys == phys)
			return mid;
		if (exynos9810_pm_bases[mid].phys < phys)
			lo = mid + 1;
		else
			hi = mid;
	}
	return -1;
}

/* every row was checked at probe to be inside a mapped block */
static void __iomem *exynos9810_pm_reg(struct exynos9810_pm *pm, u32 base,
				       u32 offset)
{
	return pm->va[exynos9810_pm_base_index(base)] + offset;
}

/* pmucal_rae_check_condition() */
static bool exynos9810_pm_cond(struct exynos9810_pm *pm,
			       const struct exynos9810_pm_seq *s)
{
	u32 reg = readl_relaxed(exynos9810_pm_reg(pm, s->cond_base,
						  s->cond_offset));

	return (reg & s->cond_mask) == s->cond_value;
}

/* pmucal_rae_check_value(): WRITE_WAIT polls the register after the one written */
static bool exynos9810_pm_check(struct exynos9810_pm *pm,
				const struct exynos9810_pm_seq *s)
{
	u32 offset = s->offset + (s->type == PMUCAL_WRITE_WAIT ? 4 : 0);
	u32 reg = readl_relaxed(exynos9810_pm_reg(pm, s->base, offset));

	return (reg & s->mask) == s->value;
}

/* pmucal_rae_write(): the value is not masked, as in stock */
static void exynos9810_pm_write(void __iomem *reg, u32 mask, u32 value)
{
	if (mask == U32_MAX)
		writel_relaxed(value, reg);
	else
		writel_relaxed((readl_relaxed(reg) & ~mask) | value, reg);
}

/* pmucal_rae_wait() */
static int exynos9810_pm_wait(struct exynos9810_pm *pm,
			      const struct exynos9810_pm_seq *s)
{
	unsigned int timeout = 0;

	while (!exynos9810_pm_check(pm, s)) {
		if (++timeout > EXYNOS9810_PM_WAIT_US) {
			pr_err("%s: timed out, 0x%08x\n", s->name,
			       readl_relaxed(exynos9810_pm_reg(pm, s->base,
							       s->offset)));
			return -ETIMEDOUT;
		}
		udelay(1);
	}
	return 0;
}

static bool exynos9810_pm_pd_on(struct exynos9810_pm *pm, u16 status)
{
	return (readl_relaxed(pm->pmu + status) & PMU_PD_ON) == PMU_PD_ON;
}

/*
 * The flagged rows' blocks that sit in a power domain but carry no STATUS of
 * their own in the tables (stock's boot finds them on): AUD's CMU and SYSREG
 * (AUD_STATUS, as save_sleep's own AUD rows), G3D's SYSREG
 * (EMBEDDED_G3D_STATUS) and DCF's SYSREG (DCF_STATUS). CMU_G3D is not here:
 * stock's save_sleep reads and writes it with the G3D domain off.
 */
static u16 exynos9810_pm_flagged_pd(u32 base)
{
	switch (base) {
	case 0x17c00000:
	case 0x17c10000:
		return 0x4004;
	case 0x17410000:
		return 0x4044;
	case 0x16a10000:
		return 0x400c;
	}
	return 0;
}

enum {
	EXYNOS9810_PM_ROWS_DEFAULT,	/* the flagged rows left out */
	EXYNOS9810_PM_ROWS_STOCK,	/* all but PS_HOLD */
	EXYNOS9810_PM_ROWS_ALL,
};

/* pmucal_rae_handle_seq() */
static int exynos9810_pm_handle(struct exynos9810_pm *pm, const char *list,
				const struct exynos9810_pm_seq *seq,
				unsigned int n, int rows, const char *match,
				unsigned int *done)
{
	unsigned int i;
	int ret = 0;

	for (i = 0; i < n; i++) {
		const struct exynos9810_pm_seq *s = &seq[i];
		void __iomem *reg;
		u16 pd;

		if (s->flags & EXYNOS9810_PM_SKIP) {
			if (rows == EXYNOS9810_PM_ROWS_DEFAULT)
				continue;
			if (rows == EXYNOS9810_PM_ROWS_STOCK &&
			    !strncmp(s->name, "PS_HOLD", 7))
				continue;
			pd = exynos9810_pm_flagged_pd(s->base);
			if (pd && !exynos9810_pm_pd_on(pm, pd)) {
				pr_info("%s[%u] %s: its domain is off, left out\n",
					list, i, s->name);
				continue;
			}
		}
		if (match && *match && !strstr(s->name, match))
			continue;
		if (s->pd_status && !exynos9810_pm_pd_on(pm, s->pd_status))
			continue;
		if (done)
			(*done)++;

		reg = exynos9810_pm_reg(pm, s->base, s->offset);
		switch (s->type) {
		case PMUCAL_READ:
			readl_relaxed(reg);
			break;
		case PMUCAL_WRITE:
			exynos9810_pm_write(reg, s->mask, s->value);
			break;
		case PMUCAL_COND_READ:
			if (exynos9810_pm_cond(pm, s))
				readl_relaxed(reg);
			break;
		case PMUCAL_COND_WRITE:
			if (exynos9810_pm_cond(pm, s))
				exynos9810_pm_write(reg, s->mask, s->value);
			break;
		case PMUCAL_WAIT:
			ret = exynos9810_pm_wait(pm, s);
			break;
		case PMUCAL_WRITE_WAIT:
			exynos9810_pm_write(reg, s->mask, s->value);
			ret = exynos9810_pm_wait(pm, s);
			break;
		case PMUCAL_WRITE_RETURN:
			exynos9810_pm_write(reg, s->mask, s->value);
			return 0;
		case PMUCAL_DELAY:
			udelay(s->value);
			break;
		default:
			ret = -EINVAL;
			break;
		}
		if (ret) {
			pr_err("%s[%u] %s: %d, the rest not done\n", list, i,
			       s->name, ret);
			return ret;
		}
	}
	return 0;
}

/*
 * pmucal_rae_save_seq() over save_sleep. One change: a conditional row whose
 * condition fails at the save drops a value left from an earlier suspend,
 * which stock would still restore if the condition held at the restore.
 */
static void exynos9810_pm_save(struct exynos9810_pm *pm)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(exynos9810_pm_save_sleep); i++) {
		const struct exynos9810_pm_seq *s = &exynos9810_pm_save_sleep[i];
		struct exynos9810_pm_saved *st = &pm->saved[i];
		void __iomem *reg = exynos9810_pm_reg(pm, s->base, s->offset);

		switch (s->type) {
		case PMUCAL_COND_SAVE_RESTORE:
			if (!exynos9810_pm_cond(pm, s)) {
				st->need_restore = false;
				break;
			}
			fallthrough;
		case PMUCAL_SAVE_RESTORE:
			st->value = readl_relaxed(reg) & s->mask;
			st->need_restore = true;
			break;
		case PMUCAL_READ:
			st->value = readl_relaxed(reg) & s->mask;
			st->need_restore = false;
			break;
		case PMUCAL_COND_READ:
			if (exynos9810_pm_cond(pm, s))
				st->value = readl_relaxed(reg) & s->mask;
			break;
		default:
			break;
		}
	}
}

/* pmucal_rae_restore_seq() over save_sleep */
static int exynos9810_pm_restore(struct exynos9810_pm *pm)
{
	unsigned int i, n = ARRAY_SIZE(exynos9810_pm_save_sleep);
	int ret;

	for (i = 0; i < n; i++) {
		const struct exynos9810_pm_seq *s = &exynos9810_pm_save_sleep[i];
		struct exynos9810_pm_saved *st = &pm->saved[i];
		void __iomem *reg = exynos9810_pm_reg(pm, s->base, s->offset);
		bool skip;

		if (st->need_skip) {
			st->need_skip = false;
			continue;
		}

		switch (s->type) {
		case PMUCAL_COND_SAVE_RESTORE:
			if (!exynos9810_pm_cond(pm, s))
				break;
			fallthrough;
		case PMUCAL_SAVE_RESTORE:
			if (st->need_restore) {
				st->need_restore = false;
				exynos9810_pm_write(reg, s->mask, st->value);
			}
			break;
		case PMUCAL_CHECK_SKIP:
			skip = exynos9810_pm_check(pm, s);
			if (i + 1 < n)
				pm->saved[i + 1].need_skip = skip;
			break;
		case PMUCAL_COND_CHECK_SKIP:
			/* the register itself only once the condition holds */
			skip = true;
			if (exynos9810_pm_cond(pm, s))
				skip = exynos9810_pm_check(pm, s);
			if (i + 1 < n)
				pm->saved[i + 1].need_skip = skip;
			break;
		case PMUCAL_WAIT:
			ret = exynos9810_pm_wait(pm, s);
			if (ret) {
				pr_err("save_sleep[%u] %s: %d, the rest not restored\n",
				       i, s->name, ret);
				return ret;
			}
			break;
		case PMUCAL_WRITE:
			exynos9810_pm_write(reg, s->mask, s->value);
			break;
		default:
			break;
		}
	}
	return 0;
}

/* stock's linear_phycpu() of the core this runs on */
static unsigned int exynos9810_pm_phycpu(void)
{
	u64 mpidr = read_cpuid_mpidr();
	unsigned int core = (mpidr & MPIDR_MT_BITMASK) ? 1 : 0;
	unsigned int cluster = core + 1;

	return (MPIDR_AFFINITY_LEVEL(mpidr, cluster) << 2) |
	       MPIDR_AFFINITY_LEVEL(mpidr, core);
}

/* stock's exynos_get_eint_wake_mask(): a cleared bit wakes */
static u32 exynos9810_pm_eint_wake_mask(struct exynos9810_pm *pm)
{
	u32 mask = U32_MAX;
	unsigned int b, pin;

	for (b = 0; b < pm->num_eint_banks; b++) {
		for (pin = 0; pin < EXYNOS9810_PM_EINT_PINS; pin++) {
			unsigned int virq = irq_find_mapping(pm->eint_domain[b], pin);
			struct irq_data *d = virq ? irq_get_irq_data(virq) : NULL;

			if (d && irqd_is_wakeup_set(d))
				mask &= ~BIT(b * EXYNOS9810_PM_EINT_PINS + pin);
		}
	}
	return mask;
}

static void exynos9810_pm_pins(struct exynos9810_pm *pm, bool save)
{
	unsigned int c, b, r;

	for (c = 0; c < EXYNOS9810_PM_PIN_CTRLS; c++)
		for (b = 0; b < exynos9810_pm_pin_ctrl[c].banks; b++)
			for (r = 0; r < EXYNOS9810_PM_PIN_REGS; r++) {
				void __iomem *reg = pm->pins[c] +
					b * EXYNOS9810_PM_PIN_STRIDE + 4 * r;

				if (save)
					pm->pin_saved[c][b][r] = readl_relaxed(reg);
				else
					writel_relaxed(pm->pin_saved[c][b][r], reg);
			}
}

static void exynos9810_pm_wdt0_save(struct exynos9810_pm *pm)
{
	pm->wdt0_saved[0] = readl_relaxed(pm->wdt0 + WDT_WTCON);
	pm->wdt0_saved[1] = readl_relaxed(pm->wdt0 + WDT_WTDAT);
	pm->wdt0_saved[2] = readl_relaxed(pm->wdt0 + WDT_WTCNT);
}

static void exynos9810_pm_wdt0_restore(struct exynos9810_pm *pm)
{
	/* running (s3c2410_wdt's sleep guard): what the sleep left of it */
	if (pm->wdt0_saved[0] & WDT_WTCON_ENABLE)
		pr_info("WDT0 after the sleep: WTCON %#x WTCNT %#x; put back: %#x %#x\n",
			readl_relaxed(pm->wdt0 + WDT_WTCON),
			readl_relaxed(pm->wdt0 + WDT_WTCNT),
			pm->wdt0_saved[0], pm->wdt0_saved[2]);
	writel_relaxed(0, pm->wdt0 + WDT_WTCON);
	writel_relaxed(pm->wdt0_saved[1], pm->wdt0 + WDT_WTDAT);
	writel_relaxed(pm->wdt0_saved[2], pm->wdt0 + WDT_WTCNT);
	writel_relaxed(pm->wdt0_saved[0], pm->wdt0 + WDT_WTCON);
}

static void exynos9810_pm_divs_save(struct exynos9810_pm *pm, bool save)
{
	unsigned int b, n = 0;

	for (b = 0; b < ARRAY_SIZE(exynos9810_pm_divs); b++) {
		u32 off;

		for (off = exynos9810_pm_divs[b].first;
		     off <= exynos9810_pm_divs[b].last; off += 4, n++) {
			void __iomem *reg = exynos9810_pm_reg(pm,
					exynos9810_pm_divs[b].base, off);
			int t;

			if (save) {
				pm->div_saved[n] = readl_relaxed(reg);
				continue;
			}
			if (readl_relaxed(reg) == pm->div_saved[n])
				continue;
			writel_relaxed(pm->div_saved[n] & ~EXYNOS9810_PM_DIV_BUSY, reg);
			for (t = 0; t < 100 &&
			     (readl_relaxed(reg) & EXYNOS9810_PM_DIV_BUSY); t++)
				udelay(1);
		}
	}
}

/* the mapped register at phys, in a debug block before index before */
static void __iomem *exynos9810_pm_dbg_reg(struct exynos9810_pm *pm, u32 phys,
					   unsigned int before, unsigned int *blk)
{
	unsigned int b;

	for (b = 0; b < before; b++) {
		const struct exynos9810_pm_dbg_blk *d = &exynos9810_pm_dbg_blks[b];

		if (phys >= d->base && phys + 4 <= d->base + d->size) {
			*blk = b;
			return pm->dbg.va[b] + (phys - d->base);
		}
	}
	return NULL;
}

static void exynos9810_pm_dbg_snap(struct exynos9810_pm *pm, unsigned int p)
{
	struct exynos9810_pm_dbg *dbg = &pm->dbg;
	unsigned int b, i, r = 0;

	for (b = 0; b < DBG_NUM_BLKS; b++) {
		const struct exynos9810_pm_dbg_blk *d = &exynos9810_pm_dbg_blks[b];
		bool ok = true;

		if (d->gate) {
			unsigned int gb;
			void __iomem *g = exynos9810_pm_dbg_reg(pm, d->gate, b, &gb);
			u32 v;

			ok = g && dbg->read[p][gb];
			if (ok) {
				v = readl_relaxed(g);
				ok = !(v & DBG_GATE_MANUAL) || (v & DBG_GATE_CG_VAL);
			}
		}
		dbg->read[p][b] = ok;
		for (i = 0; i < d->n; i++, r++)
			dbg->val[p][r] = ok ? readl_relaxed(dbg->va[b] + d->off[i]) : 0;
	}
	dbg->taken[p] = true;
}

static void exynos9810_pm_dbg_log(struct exynos9810_pm *pm)
{
	struct exynos9810_pm_dbg *dbg = &pm->dbg;
	unsigned int b, i, r = 0, lost = 0, back = 0;

	if (!dbg->taken[DBG_PRE] || !dbg->taken[DBG_POST])
		return;
	exynos9810_pm_dbg_snap(pm, DBG_END);
	pr_info("peric1_dbg: the replay wrote %u registers\n", dbg->replayed);
	for (b = 0; b < DBG_NUM_BLKS; b++) {
		const struct exynos9810_pm_dbg_blk *d = &exynos9810_pm_dbg_blks[b];

		if (!dbg->read[DBG_PRE][b] || !dbg->read[DBG_POST][b] ||
		    !dbg->read[DBG_END][b])
			pr_info("peric1_dbg: %s not read (gate shut): before %d, after the replay %d, at .end %d\n",
				d->name, dbg->read[DBG_PRE][b],
				dbg->read[DBG_POST][b], dbg->read[DBG_END][b]);
		for (i = 0; i < d->n; i++, r++) {
			u32 pre = dbg->val[DBG_PRE][r];
			u32 post = dbg->val[DBG_POST][r];
			u32 end = dbg->val[DBG_END][r];

			if (pre != post)
				lost++;
			if (pre != end)
				back++;
			if (!d->all && pre == post && pre == end)
				continue;
			pr_info("peric1_dbg: %s %08x: %08x, after the replay %08x%s, at .end %08x%s\n",
				d->name, d->base + d->off[i], pre, post,
				pre != post ? " (changed)" : "", end,
				pre != end ? " (changed)" : "");
		}
	}
	pr_info("peric1_dbg: %u of %zu registers changed after the replay, %u at .end\n",
		lost, DBG_NUM_REGS, back);
	memset(dbg->taken, 0, sizeof(dbg->taken));
}

/* stock's pmucal_system_earlywakeup(), or pmucal_system_exit() */
static void exynos9810_pm_undo(struct exynos9810_pm *pm)
{
	int ret;

	if (pm->early_wakeup) {
		ret = exynos9810_pm_handle(pm, "earlywkup_sleep",
					   exynos9810_pm_earlywkup_sleep,
					   ARRAY_SIZE(exynos9810_pm_earlywkup_sleep),
					   EXYNOS9810_PM_ROWS_DEFAULT, NULL, NULL);
	} else {
		/* the pins first: exit_sleep releases their pads */
		exynos9810_pm_pins(pm, false);
		ret = exynos9810_pm_handle(pm, "exit_sleep",
					   exynos9810_pm_exit_sleep,
					   ARRAY_SIZE(exynos9810_pm_exit_sleep),
					   EXYNOS9810_PM_ROWS_DEFAULT, NULL, NULL);
	}
	if (!ret)
		exynos9810_pm_restore(pm);
	if (!pm->early_wakeup) {
		/* after the CMU's own restore: the dividers, the watchdog, then the boot's writes */
		exynos9810_pm_divs_save(pm, false);
		exynos9810_pm_wdt0_restore(pm);
		pm->dbg.replayed = s9p_clkgate_replay();
		if (pm->dbg.taken[DBG_PRE])
			exynos9810_pm_dbg_snap(pm, DBG_POST);
	}
	/* stock clears the hint after an early wake-up only */
	writel_relaxed(CPU_INFORM_CLEAR, pm->pmu + PMU_CPU_INFORM(pm->phycpu));
	writel_relaxed(pm->eint_mask2, pm->pmu + PMU_EINT_WAKEUP_MASK2);
	pm->entered = false;
}

static int exynos9810_pm_lpm_init(struct exynos9810_pm *pm, const char *when)
{
	int rows = lpm_init_all ? EXYNOS9810_PM_ROWS_ALL :
		   lpm_init_stock ? EXYNOS9810_PM_ROWS_STOCK :
		   EXYNOS9810_PM_ROWS_DEFAULT;
	unsigned int done = 0;
	int ret;

	ret = exynos9810_pm_handle(pm, "pmucal_lpm_init",
				   exynos9810_pm_pmucal_lpm_init,
				   ARRAY_SIZE(exynos9810_pm_pmucal_lpm_init),
				   rows, lpm_init_match, &done);
	pm->lpm_init_done = true;
	pr_info("pmucal_lpm_init %s: %u rows%s%s%s%s (%d)\n", when, done,
		rows == EXYNOS9810_PM_ROWS_ALL ? ", all rows" :
		rows == EXYNOS9810_PM_ROWS_STOCK ? ", stock's (all but PS_HOLD)" :
		", the flagged left out",
		lpm_init_match && *lpm_init_match ? ", only \"" : "",
		lpm_init_match && *lpm_init_match ? lpm_init_match : "",
		lpm_init_match && *lpm_init_match ? "\"" : "", ret);
	return ret;
}

/*
 * Stock runs pmucal_lpm_init at boot, long before any load; this runs it at
 * once, from the writer's context, as the parameters choose. Once only.
 */
static int lpm_init_now_set(const char *val, const struct kernel_param *kp)
{
	struct exynos9810_pm *pm = READ_ONCE(exynos9810_pm);
	unsigned int flags;
	int ret;

	if (!pm)
		return -ENODEV;
	if (pm->lpm_init_done)
		return -EALREADY;
	flags = lock_system_sleep();
	ret = exynos9810_pm_lpm_init(pm, "now");
	unlock_system_sleep(flags);
	return ret;
}

static const struct kernel_param_ops lpm_init_now_ops = {
	.set = lpm_init_now_set,
};
module_param_cb(lpm_init_now, &lpm_init_now_ops, NULL, 0200);
MODULE_PARM_DESC(lpm_init_now, "write anything: run stock's pmucal_lpm_init now, once, as lpm_init_stock/lpm_init_all/lpm_init_match choose");

static int exynos9810_pm_syscore_suspend(void *data)
{
	struct exynos9810_pm *pm = data;
	unsigned int i;
	int ret;

	if (!pm->active)
		return 0;

	pm->early_wakeup = true;
	pm->phycpu = exynos9810_pm_phycpu();
	if (WARN_ON(pm->phycpu > 7))
		return -EINVAL;

	if (lpm_init && !pm->lpm_init_done) {
		ret = exynos9810_pm_lpm_init(pm, "at the suspend");
		if (ret)
			return ret;
	}

	/* exynos_set_idle_ip_mask(SYS_SLEEP): no idle_ip_mask node for it */
	for (i = 0; i < PMU_NUM_IDLE_IP; i++)
		writel_relaxed(U32_MAX, pm->pmu + PMU_IDLE_IP_MASK(i));

	/* exynos_set_wakeupmask(SYS_SLEEP) */
	pm->eint_mask = exynos9810_pm_eint_wake_mask(pm);
	writel_relaxed(pm->eint_mask, pm->pmu + PMU_EINT_WAKEUP_MASK);
	/* EINT 32 and up (the wake-up EINT banks here are gpa0-3: 0-31) */
	pm->eint_mask2 = readl_relaxed(pm->pmu + PMU_EINT_WAKEUP_MASK2);
	writel_relaxed(U32_MAX, pm->pmu + PMU_EINT_WAKEUP_MASK2);
	for (i = 0; i < ARRAY_SIZE(exynos9810_pm_wakeup_masks); i++)
		writel_relaxed(exynos9810_pm_wakeup_masks[i].value,
			       pm->pmu + exynos9810_pm_wakeup_masks[i].offset);

	/* pmucal_system_enter(SYS_SLEEP) */
	writel_relaxed(CPU_INFORM_SLEEP, pm->pmu + PMU_CPU_INFORM(pm->phycpu));
	memset(pm->dbg.taken, 0, sizeof(pm->dbg.taken));
	if (peric1_dbg)
		exynos9810_pm_dbg_snap(pm, DBG_PRE);
	exynos9810_pm_save(pm);
	exynos9810_pm_divs_save(pm, true);
	exynos9810_pm_pins(pm, true);
	exynos9810_pm_wdt0_save(pm);
	pm->entered = true;
	ret = exynos9810_pm_handle(pm, "enter_sleep", exynos9810_pm_enter_sleep,
				   ARRAY_SIZE(exynos9810_pm_enter_sleep),
				   EXYNOS9810_PM_ROWS_DEFAULT, NULL, NULL);
	if (ret) {
		exynos9810_pm_undo(pm);
		return ret;
	}
	dsb(sy);
	return 0;
}

static void exynos9810_pm_show_eint(struct exynos9810_pm *pm)
{
	unsigned int b, pin;
	bool found = false;

	for (b = 0; b < pm->num_eint_banks; b++) {
		u32 pend = readl_relaxed(pm->eint_pend + 4 * b);

		for (pin = 0; pin < EXYNOS9810_PM_EINT_PINS; pin++) {
			unsigned int bit = b * EXYNOS9810_PM_EINT_PINS + pin;

			if (!(pend & BIT(pin)) || (pm->eint_mask & BIT(bit)))
				continue;
			pr_info("woken by EINT %pOFn-%u (irq %u)\n",
				pm->eint_bank[b], pin,
				irq_find_mapping(pm->eint_domain[b], pin));
			found = true;
		}
	}
	if (!found)
		pr_info("woken by an EINT, not one set to wake\n");
}

/* stock's exynos_show_wakeup_reason() */
static void exynos9810_pm_show_wakeup(struct exynos9810_pm *pm)
{
	unsigned long stat, extra;
	unsigned int i, bit;

	if (pm->early_wakeup) {
		for (i = 0; i < pm->num_eint_banks; i++)
			pr_info("early wake-up: EINT_PEND%u 0x%02x\n", i,
				readl_relaxed(pm->eint_pend + 4 * i));
		for (i = 0; i < EXYNOS9810_GICD_NUM_ISPENDR; i++) {
			u32 pend = readl_relaxed(pm->gicd_ispendr + 4 * i);

			if (pend)
				pr_info("early wake-up: GICD_ISPENDR%u 0x%08x\n",
					i, pend);
		}
		return;
	}

	stat = readl_relaxed(pm->pmu + PMU_WAKEUP_STAT);
	extra = readl_relaxed(pm->pmu + PMU_EXTRA_WAKEUP_STAT);
	pr_info("WAKEUP_STAT 0x%08lx, 0x640 0x%08lx, FLEXPMU_INFORM 0x%08x\n",
		stat, extra, readl_relaxed(pm->pmu + PMU_FLEXPMU_INFORM));
	if (stat & WAKEUP_STAT_RTC_ALARM)
		pr_info("woken by the RTC alarm\n");
	if (stat & WAKEUP_STAT_EINT)
		exynos9810_pm_show_eint(pm);
	for_each_set_bit(bit, &stat, 32)
		if (exynos9810_pm_wakeup_stat_spi[bit])
			pr_info("WAKEUP_STAT bit %u: SPI %u\n", bit,
				exynos9810_pm_wakeup_stat_spi[bit]);
	for_each_set_bit(bit, &extra, 32)
		if (exynos9810_pm_extra_wakeup_stat_spi[bit])
			pr_info("0x640 bit %u: SPI %u\n", bit,
				exynos9810_pm_extra_wakeup_stat_spi[bit]);
}

static void exynos9810_pm_syscore_resume(void *data)
{
	struct exynos9810_pm *pm = data;

	if (!pm->active || !pm->entered)
		return;
	exynos9810_pm_undo(pm);
	exynos9810_pm_show_wakeup(pm);
	if (pm->dbg.taken[DBG_POST]) {
		unsigned int r, n = 0;

		for (r = 0; r < DBG_NUM_REGS; r++)
			n += pm->dbg.val[DBG_PRE][r] != pm->dbg.val[DBG_POST][r];
		pr_info("peric1_dbg: the replay wrote %u registers, %u of %zu read differ from before the sleep\n",
			pm->dbg.replayed, n, DBG_NUM_REGS);
	}
}

static const struct syscore_ops exynos9810_pm_syscore_ops = {
	.suspend = exynos9810_pm_syscore_suspend,
	.resume = exynos9810_pm_syscore_resume,
};

/* stock's psci_suspend_customized_finisher() for PSCI_SYSTEM_SLEEP */
static noinstr int exynos9810_pm_finisher(unsigned long entry)
{
	return psci_ops.cpu_suspend(EXYNOS9810_PSCI_SYSTEM_SLEEP, entry);
}

static void exynos9810_pm_mif_hold(struct exynos9810_pm *pm)
{
	writel(0, pm->mif_word);
	dsb(sy);
}

static void exynos9810_pm_mif_release(struct exynos9810_pm *pm)
{
	if (!pm->mif_held)
		return;
	writel(pm->mif_saved, pm->mif_word);
	dsb(sy);
	pm->mif_held = false;
	pr_info("MIF sequencing switch back to %u\n", pm->mif_saved);
}

static int exynos9810_pm_begin(suspend_state_t state)
{
	struct exynos9810_pm *pm = exynos9810_pm;

	if (state != PM_SUSPEND_MEM)
		return -EINVAL;
	if (mif_hold) {
		pm->mif_saved = readl(pm->mif_word);
		if (pm->mif_saved > 1) {
			pr_err("MIF sequencing switch reads %#x: no sleep\n",
			       pm->mif_saved);
			return -EIO;
		}
		pm->mif_held = true;
		exynos9810_pm_mif_hold(pm);
		pr_info("MIF sequencing switch %u -> %u\n", pm->mif_saved,
			readl(pm->mif_word));
	}
	pm->active = true;
	pm_set_suspend_via_firmware();
	return 0;
}

extern u64 exynos9810_cpupm_down_cnt[NR_CPUS];
extern u64 exynos9810_cpupm_up_cnt[NR_CPUS];

static long exynos9810_pm_affinity(u64 mpidr)
{
	struct arm_smccc_res res;

	arm_smccc_smc(PSCI_0_2_FN64_AFFINITY_INFO, mpidr, 0, 0, 0, 0, 0, 0, &res);
	return (long)res.a0;
}

static void exynos9810_pm_affinity_log(const char *when)
{
	char buf[160];
	int n = 0;
	unsigned int cpu;

	for_each_possible_cpu(cpu)
		n += scnprintf(buf + n, sizeof(buf) - n, " %llx:%ld",
			       cpu_logical_map(cpu),
			       exynos9810_pm_affinity(cpu_logical_map(cpu)));
	pr_emerg("%s AFFINITY_INFO (0 on, 1 off, 2 on pending):%s\n", when, buf);
}

static int affinity_probe_set(const char *val, const struct kernel_param *kp)
{
	exynos9810_pm_affinity_log("probe:");
	return 0;
}

static const struct kernel_param_ops affinity_probe_ops = {
	.set = affinity_probe_set,
};
module_param_cb(affinity_probe, &affinity_probe_ops, NULL, 0200);
MODULE_PARM_DESC(affinity_probe, "write anything: ask PSCI AFFINITY_INFO for each core now, awake (debug)");

static void exynos9810_pm_entry_log(struct exynos9810_pm *pm)
{
	u64 now = __arch_counter_get_cntvct();
	u32 khz = max(arch_timer_get_rate() / 1000, 1U);
	char buf[200];
	unsigned int i, cpu;
	int n;

	if (!entry_dbg || !pm->gicd || !pm->gicc || !pm->apm_dbg || !pm->apm2ap)
		return;
	pr_emerg("entry: online %*pbl, GICD_CTLR %08x, GICC CTLR %08x PMR %08x RPR %08x HPPIR %08x\n",
		 cpumask_pr_args(cpu_online_mask), readl_relaxed(pm->gicd),
		 readl_relaxed(pm->gicc + 0x00), readl_relaxed(pm->gicc + 0x04),
		 readl_relaxed(pm->gicc + 0x14), readl_relaxed(pm->gicc + 0x18));
	for (i = 0; i < 16; i++) {
		u32 grp = readl_relaxed(pm->gicd + 0x080 + 4 * i);
		u32 en = readl_relaxed(pm->gicd + 0x100 + 4 * i);
		u32 pend = readl_relaxed(pm->gicd + 0x200 + 4 * i);
		u32 act = readl_relaxed(pm->gicd + 0x300 + 4 * i);

		if (en || pend || act)
			pr_emerg("entry: GICD bank %u (irq %u-%u) en %08x pend %08x act %08x grp %08x\n",
				 i, 32 * i, 32 * i + 31, en, pend, act, grp);
	}
	n = 0;
	for (i = 0; i < 7; i++) {
		static const u16 off[] = { 0x500, 0x600, 0x60c, 0x610, 0x614, 0x618, 0x644 };

		n += scnprintf(buf + n, sizeof(buf) - n, " %03x=%08x", off[i],
			       readl_relaxed(pm->pmu + off[i]));
	}
	pr_emerg("entry: PMU%s apm2ap=%08x\n", buf, readl_relaxed(pm->apm2ap));
	n = 0;
	for (i = 0; i < 6; i++) {
		static const u8 line[] = { 10, 16, 17, 21, 22, 23 };
		void __iomem *a = pm->apm_dbg + line[i] * 16 + 8;

		n += scnprintf(buf + n, sizeof(buf) - n, " L%u=%08x/%08x", line[i],
			       readl_relaxed(a), readl_relaxed(a + 4));
	}
	pr_emerg("entry: APM%s\n", buf);
	if (pm->decon0 && pm->idma0 && pm->dpp0)
		pr_emerg("entry: DECON GLOBAL_CONTROL %08x INT_EN %08x PEND %08x EXTRA_PEND %08x TRIG %08x SHADOW_REQ %08x; IDMA0 ENABLE %08x IRQ %08x IN_CON %08x BASE %08x/%08x; DPP0 ENABLE %08x IRQ %08x\n",
			 readl_relaxed(pm->decon0 + 0x00), readl_relaxed(pm->decon0 + 0x40),
			 readl_relaxed(pm->decon0 + 0x4c), readl_relaxed(pm->decon0 + 0x50),
			 readl_relaxed(pm->decon0 + 0x70), readl_relaxed(pm->decon0 + 0x60),
			 readl_relaxed(pm->idma0 + 0x00), readl_relaxed(pm->idma0 + 0x04),
			 readl_relaxed(pm->idma0 + 0x08), readl_relaxed(pm->idma0 + 0x40),
			 readl_relaxed(pm->idma0 + 0x840),
			 readl_relaxed(pm->dpp0 + 0x00), readl_relaxed(pm->dpp0 + 0x04));
	n = 0;
	for_each_possible_cpu(cpu) {
		if (!cpu)
			continue;
		n += scnprintf(buf + n, sizeof(buf) - n, " cpu%u -%lluus/+%lluus", cpu,
			       exynos9810_cpupm_down_cnt[cpu] ?
			       div_u64((now - exynos9810_cpupm_down_cnt[cpu]) * 1000, khz) : 0ULL,
			       exynos9810_cpupm_up_cnt[cpu] ?
			       div_u64((now - exynos9810_cpupm_up_cnt[cpu]) * 1000, khz) : 0ULL);
	}
	pr_emerg("entry: power-down request (ago) / last up (ago):%s\n", buf);
	if (entry_affinity)
		exynos9810_pm_affinity_log("entry:");
	pr_emerg("entry: the SYS_SLEEP call now\n");
}

static int exynos9810_pm_enter(suspend_state_t state)
{
	struct exynos9810_pm *pm = exynos9810_pm;
	int ret;

	if (WARN_ON(!pm->entered))
		return -EINVAL;

	pm_set_resume_via_firmware();
	exynos9810_pm_entry_log(pm);
	ret = cpu_suspend(__pa_symbol(cpu_resume), exynos9810_pm_finisher);
	if (pm->mif_held)
		exynos9810_pm_mif_hold(pm);
	pr_info("back from SYS_SLEEP: %d, WAKEUP_STAT 0x%08x 0x%08x 0x%08x\n",
		ret, readl_relaxed(pm->pmu + PMU_WAKEUP_STAT),
		readl_relaxed(pm->pmu + PMU_WAKEUP_STAT + 4),
		readl_relaxed(pm->pmu + PMU_WAKEUP_STAT + 8));
	if (ret) {
		pr_info("early wake-up: the PSCI call returned (%d)\n", ret);
		return -EBUSY;
	}
	pm->early_wakeup = false;
	return 0;
}

/* also after a failed .begin, and after any abort between: the core calls it */
static void exynos9810_pm_end(void)
{
	exynos9810_pm_dbg_log(exynos9810_pm);
	exynos9810_pm_mif_release(exynos9810_pm);
	exynos9810_pm->active = false;
}

static const struct platform_suspend_ops exynos9810_pm_suspend_ops = {
	.valid = suspend_valid_only_mem,
	.begin = exynos9810_pm_begin,
	.enter = exynos9810_pm_enter,
	.end = exynos9810_pm_end,
};

/* every row inside a mapped block (no register is touched here) */
static int exynos9810_pm_check_list(struct device *dev, const char *list,
				    const struct exynos9810_pm_seq *seq,
				    unsigned int n)
{
	int pmu = exynos9810_pm_base_index(EXYNOS9810_PMU_BASE);
	unsigned int i;

	for (i = 0; i < n; i++) {
		const struct exynos9810_pm_seq *s = &seq[i];
		u32 end = s->offset + (s->type == PMUCAL_WRITE_WAIT ? 8 : 4);
		int b = exynos9810_pm_base_index(s->base);
		bool ok = b >= 0 && end <= exynos9810_pm_bases[b].size;

		switch (s->type) {
		case PMUCAL_COND_READ:
		case PMUCAL_COND_WRITE:
		case PMUCAL_COND_SAVE_RESTORE:
		case PMUCAL_COND_CHECK_SKIP:
			b = exynos9810_pm_base_index(s->cond_base);
			ok = ok && b >= 0 &&
			     s->cond_offset + 4 <= exynos9810_pm_bases[b].size;
			break;
		default:
			break;
		}
		if (s->pd_status)
			ok = ok && s->pd_status + 4 <= exynos9810_pm_bases[pmu].size;
		if (!ok) {
			dev_err(dev, "%s[%u] %s: outside the blocks mapped\n",
				list, i, s->name);
			return -EINVAL;
		}
	}
	return 0;
}

#define EXYNOS9810_PM_CHECK(dev, list) \
	exynos9810_pm_check_list(dev, #list, exynos9810_pm_##list, \
				 ARRAY_SIZE(exynos9810_pm_##list))

static int exynos9810_pm_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	struct exynos9810_pm *pm;
	int i, n, ret, pmu;

	if (exynos9810_pm)
		return -EBUSY;
	if (!psci_ops.cpu_suspend)
		return dev_err_probe(dev, -ENODEV, "no PSCI CPU_SUSPEND\n");

	pmu = exynos9810_pm_base_index(EXYNOS9810_PMU_BASE);
	if (pmu < 0 || exynos9810_pm_bases[pmu].size < PMU_FLEXPMU_INFORM + 4)
		return -EINVAL;
	ret = EXYNOS9810_PM_CHECK(dev, pmucal_lpm_init) ?:
	      EXYNOS9810_PM_CHECK(dev, enter_sleep) ?:
	      EXYNOS9810_PM_CHECK(dev, save_sleep) ?:
	      EXYNOS9810_PM_CHECK(dev, exit_sleep) ?:
	      EXYNOS9810_PM_CHECK(dev, earlywkup_sleep);
	if (ret)
		return ret;

	for (i = 0, n = 0; i < ARRAY_SIZE(exynos9810_pm_divs); i++) {
		int b = exynos9810_pm_base_index(exynos9810_pm_divs[i].base);

		if (b < 0 || exynos9810_pm_divs[i].last + 4 > exynos9810_pm_bases[b].size)
			return -EINVAL;
		n += (exynos9810_pm_divs[i].last - exynos9810_pm_divs[i].first) / 4 + 1;
	}
	if (n != EXYNOS9810_PM_NUM_DIVS)
		return -EINVAL;

	pm = devm_kzalloc(dev, sizeof(*pm), GFP_KERNEL);
	if (!pm)
		return -ENOMEM;

	n = of_count_phandle_with_args(np, "samsung,wakeup-eint-banks", NULL);
	if (n < 0 || n > EXYNOS9810_PM_EINT_BANKS)
		return dev_err_probe(dev, -EINVAL,
				     "samsung,wakeup-eint-banks: %d\n", n);
	for (i = 0; i < n; i++) {
		pm->eint_bank[i] = of_parse_phandle(np, "samsung,wakeup-eint-banks", i);
		if (!pm->eint_bank[i]) {
			ret = -EINVAL;
			goto put;
		}
		pm->num_eint_banks = i + 1;
		pm->eint_domain[i] = irq_find_host(pm->eint_bank[i]);
		if (!pm->eint_domain[i]) {
			ret = -EPROBE_DEFER;
			goto put;
		}
	}

	ret = -ENOMEM;
	for (i = 0; i < ARRAY_SIZE(exynos9810_pm_bases); i++) {
		pm->va[i] = devm_ioremap(dev, exynos9810_pm_bases[i].phys,
					 exynos9810_pm_bases[i].size);
		if (!pm->va[i])
			goto put;
	}
	pm->pmu = pm->va[pmu];
	pm->eint_pend = devm_ioremap(dev, EXYNOS9810_EINT_PEND,
				     4 * EXYNOS9810_PM_EINT_BANKS);
	pm->gicd_ispendr = devm_ioremap(dev, EXYNOS9810_GICD_ISPENDR,
					4 * EXYNOS9810_GICD_NUM_ISPENDR);
	pm->mif_word = devm_ioremap(dev, EXYNOS9810_APM_MIF_ALWAYS_ON, 4);
	/* entry_dbg's, mapped only; GICC up to HPPIR (0x18), not IAR's neighbours past it */
	pm->gicd = devm_ioremap(dev, EXYNOS9810_GICD, 0x340);
	pm->gicc = devm_ioremap(dev, EXYNOS9810_GICC, 0x1c);
	pm->apm_dbg = devm_ioremap(dev, EXYNOS9810_APM_DBG, 0x180);
	pm->apm2ap = devm_ioremap(dev, EXYNOS9810_APM_MBOX_APM2AP, 4);
	pm->decon0 = devm_ioremap(dev, EXYNOS9810_DECON0, 0x80);
	pm->idma0 = devm_ioremap(dev, EXYNOS9810_IDMA0, 0x844);
	pm->dpp0 = devm_ioremap(dev, EXYNOS9810_DPP0, 0x8);
	pm->wdt0 = devm_ioremap(dev, EXYNOS9810_WDT0, 0xc);
	if (!pm->eint_pend || !pm->gicd_ispendr || !pm->mif_word || !pm->wdt0)
		goto put;
	/* mapped only: nothing is read unless peric1_dbg is set */
	for (i = 0; i < DBG_NUM_BLKS; i++) {
		pm->dbg.va[i] = devm_ioremap(dev, exynos9810_pm_dbg_blks[i].base,
					     exynos9810_pm_dbg_blks[i].size);
		if (!pm->dbg.va[i])
			goto put;
	}
	for (i = 0; i < EXYNOS9810_PM_PIN_CTRLS; i++) {
		pm->pins[i] = devm_ioremap(dev, exynos9810_pm_pin_ctrl[i].base,
					   exynos9810_pm_pin_ctrl[i].banks *
					   EXYNOS9810_PM_PIN_STRIDE);
		if (!pm->pins[i])
			goto put;
	}

	exynos9810_pm = pm;
	pm->syscore.ops = &exynos9810_pm_syscore_ops;
	pm->syscore.data = pm;
	register_syscore(&pm->syscore);
	suspend_set_ops(&exynos9810_pm_suspend_ops);

	dev_info(dev, "deep sleep through SYS_SLEEP: %zu blocks, %zu rows saved, %u wake-up EINT banks\n",
		 ARRAY_SIZE(exynos9810_pm_bases),
		 ARRAY_SIZE(exynos9810_pm_save_sleep), pm->num_eint_banks);
	return 0;

put:
	for (i = 0; i < pm->num_eint_banks; i++)
		of_node_put(pm->eint_bank[i]);
	return ret;
}

static const struct of_device_id exynos9810_pm_of_match[] = {
	{ .compatible = "samsung,exynos9810-pm" },
	{ }
};

static struct platform_driver exynos9810_pm_driver = {
	.probe = exynos9810_pm_probe,
	.driver = {
		.name = "exynos9810-pm",
		.of_match_table = exynos9810_pm_of_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(exynos9810_pm_driver);
