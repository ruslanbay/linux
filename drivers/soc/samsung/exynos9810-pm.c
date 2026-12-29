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
 * asks for it; even then the rows that touch the G3D, audio, shortstop,
 * PS_HOLD and DCF registers are left out unless lpm_init_all is set, and
 * rows in a block of a power domain are left out while that domain is off.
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
#include <linux/psci.h>
#include <linux/suspend.h>
#include <linux/syscore_ops.h>
#include <linux/soc/samsung/s9p-clkgate.h>
#include <asm/barrier.h>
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
 * exit_sleep.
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
#define EXYNOS9810_PM_PIN_REGS		4	/* CON, DAT, PUD, DRV */
#define EXYNOS9810_PM_PIN_STRIDE	0x20

/*
 * The cluster-0 watchdog, which no driver binds: SYS_SLEEP resets it, so its
 * control, data and count go back after exit_sleep, the control off first.
 */
#define EXYNOS9810_WDT0			0x10050000
#define WDT_WTCON			0x0
#define WDT_WTDAT			0x4
#define WDT_WTCNT			0x8

/* pmucal_rae_wait(): 1000 polls, 1 us apart */
#define EXYNOS9810_PM_WAIT_US		1000

/* GPIO_ALIVE EINT_PEND (stock exynos-pm reg 0 + 0xa00), one per 8 EINTs */
#define EXYNOS9810_EINT_PEND		0x14050a00
/* GICD_ISPENDRn (stock exynos-pm reg 1, num-gic) */
#define EXYNOS9810_GICD_ISPENDR		0x10101200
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

static bool mif_hold = true;
module_param(mif_hold, bool, 0644);
MODULE_PARM_DESC(mif_hold,
		 "keep MIF and the DRAM up in the sleep (the APM's MIF sequencing off; default: yes)");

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

/* pmucal_rae_handle_seq() */
static int exynos9810_pm_handle(struct exynos9810_pm *pm, const char *list,
				const struct exynos9810_pm_seq *seq,
				unsigned int n, bool all)
{
	unsigned int i;
	int ret = 0;

	for (i = 0; i < n; i++) {
		const struct exynos9810_pm_seq *s = &seq[i];
		void __iomem *reg;

		if ((s->flags & EXYNOS9810_PM_SKIP) && !all)
			continue;
		if (s->pd_status && !exynos9810_pm_pd_on(pm, s->pd_status))
			continue;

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
	writel_relaxed(0, pm->wdt0 + WDT_WTCON);
	writel_relaxed(pm->wdt0_saved[1], pm->wdt0 + WDT_WTDAT);
	writel_relaxed(pm->wdt0_saved[2], pm->wdt0 + WDT_WTCNT);
	writel_relaxed(pm->wdt0_saved[0], pm->wdt0 + WDT_WTCON);
}

/* stock's pmucal_system_earlywakeup(), or pmucal_system_exit() */
static void exynos9810_pm_undo(struct exynos9810_pm *pm)
{
	int ret;

	if (pm->early_wakeup) {
		ret = exynos9810_pm_handle(pm, "earlywkup_sleep",
					   exynos9810_pm_earlywkup_sleep,
					   ARRAY_SIZE(exynos9810_pm_earlywkup_sleep),
					   false);
	} else {
		/* the pins first: exit_sleep releases their pads */
		exynos9810_pm_pins(pm, false);
		ret = exynos9810_pm_handle(pm, "exit_sleep",
					   exynos9810_pm_exit_sleep,
					   ARRAY_SIZE(exynos9810_pm_exit_sleep),
					   false);
	}
	if (!ret)
		exynos9810_pm_restore(pm);
	if (!pm->early_wakeup) {
		/* after the CMU's own restore: the watchdog, then the boot's writes */
		exynos9810_pm_wdt0_restore(pm);
		s9p_clkgate_replay();
	}
	/* stock clears the hint after an early wake-up only */
	writel_relaxed(CPU_INFORM_CLEAR, pm->pmu + PMU_CPU_INFORM(pm->phycpu));
	writel_relaxed(pm->eint_mask2, pm->pmu + PMU_EINT_WAKEUP_MASK2);
	pm->entered = false;
}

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
		ret = exynos9810_pm_handle(pm, "pmucal_lpm_init",
					   exynos9810_pm_pmucal_lpm_init,
					   ARRAY_SIZE(exynos9810_pm_pmucal_lpm_init),
					   lpm_init_all);
		if (ret)
			return ret;
		pm->lpm_init_done = true;
		pr_info("pmucal_lpm_init done%s\n",
			lpm_init_all ? ", all rows" : "");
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
	exynos9810_pm_save(pm);
	exynos9810_pm_pins(pm, true);
	exynos9810_pm_wdt0_save(pm);
	pm->entered = true;
	ret = exynos9810_pm_handle(pm, "enter_sleep", exynos9810_pm_enter_sleep,
				   ARRAY_SIZE(exynos9810_pm_enter_sleep), false);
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

static int exynos9810_pm_enter(suspend_state_t state)
{
	struct exynos9810_pm *pm = exynos9810_pm;
	int ret;

	if (WARN_ON(!pm->entered))
		return -EINVAL;

	pm_set_resume_via_firmware();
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
	pm->wdt0 = devm_ioremap(dev, EXYNOS9810_WDT0, 0xc);
	if (!pm->eint_pend || !pm->gicd_ispendr || !pm->mif_word || !pm->wdt0)
		goto put;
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
