// SPDX-License-Identifier: GPL-2.0
/*
 * From SheroAbi's galaxy-s9plus-mainline-linux (src/soc/s9p-g3d.c, commit
 * bcee601, GPL-2.0): the Galaxy S9 (starlte) has the S9+'s Mali-G72 MP18 on the
 * same S2MPS18 BUCK6 and PLL_G3D. Changed for the S9: each step's voltage is
 * this chip's own, from the APM firmware's frequency-voltage map (below).
 *
 * Mali-G72 (G3D) clock for the Exynos 9810: the stock maximum by default,
 * lower stock points for the thermal cap in s9p-cpufreq.
 *
 * The stock GPU DVFS tops out at 572 MHz (M=286, P=13, S=0 on the 26 MHz
 * OSC) at 950 mV on S2MPS18 BUCK6 -- the table in the stock device tree ends
 * there. sboot leaves the GPU at 260 MHz on 644 mV, a combination on which
 * Panfrost throws DATA_INVALID_FAULTs every few seconds.
 *
 * This moves the validated s9p-cpuclk/s9p-touch-power sequence into the
 * kernel: BUCK6 to 950 mV through the APM firmware, then the PLL_G3D relock
 * with the vendor quirk that PLL_CON2 must hold 0x30000003 while it locks
 * (sboot's 0x10000001 keeps the PLL from ever reaching STABLE). 950 mV is
 * where the rail starts and what it falls back to; each step then runs on
 * its fvmap voltage (step_volt, below).
 *
 * The APM can take time to answer after boot. Probe briefly retries the
 * BUCK6 operation and defers the clock provider until 950 mV is confirmed.
 *
 * The block is also a clock provider, which is what lets Panfrost run its own
 * devfreq on the GPU: without it the DT could only describe a fixed 26 MHz
 * clock, Panfrost found no operating points and the PLL stayed at its maximum
 * for the whole uptime -- 572 MHz on 950 mV while the desktop is idle.
 *
 * Three independent numbers decide the rate, and the lowest wins:
 *
 *   g3d_req_khz      what the clock consumer (devfreq) asks for
 *   g3d_thermal_khz  the cap s9p-cpufreq's TMU poll puts on
 *   g3d_max_khz      the user's ceiling (the power-saving profiles)
 */
#include <linux/clk-provider.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/thermal.h>
#include <linux/workqueue.h>

#include <linux/soc/samsung/s9p-acpm.h>

/* CMU_G3D */
#define PLL_LOCKTIME_PLL_G3D	0x17400000
#define PLL_CON0_PLL_G3D	0x17400140
#define PLL_CON2_PLL_G3D	0x17400148

#define PLL_CON0_ENABLE		BIT(31)
#define PLL_CON0_STABLE		BIT(29)
#define PLL_CON0_PMS_MASK	((0x3ffu << 16) | (0x3fu << 8) | 0x7u)
#define PLL_CON0_MUX_SEL	BIT(4)
#define PLL_CON0_MUX_BUSY	BIT(7) /* Samsung CAL ra.h; bit 16 is MDIV[0] */

/* BUCK6 (vdd_g3d): 300 mV + sel * 6.25 mV -> 0x68 = 950 mV */
#define G3D_BUCK6_REG		0x2b
#define G3D_VSEL_950MV		0x68

struct s9p_g3d_step {
	unsigned int khz;
	u16 m;
	u8 p, s;
	u8 vsel;	/* the fvmap's voltage for the step (950 mV until read) */
};

/*
 * Stock clock points, validated on this device by the userspace governor,
 * each with its own rail voltage.
 *
 * The voltages are this chip's: the APM firmware's DVFS plugin keeps, in its
 * SRAM, the frequency-voltage map (fvmap) stock's cal-if reads, each level's
 * voltage for this chip's ASV group, and exynos9810-cpufreq takes the CPU
 * clusters' voltages from it the same way. On the Galaxy S9 its dvfs_g3d
 * domain has 598/731.25, 572/725, 546/712.5, 455/687.5, 385/668.75, 338/650,
 * 299/637.5, 260/618.75 (MHz/mV). Stock adds nothing to them on this phone:
 * cal-if passes the APM only boot margins (g3d=, volt_offset_percent=, the
 * factory VST result), S-Boot gives no g3d=, and the VST result names no
 * domain.
 *
 * On 950 mV at every step, which this driver held before, 60 s of the
 * shell's charging light (its captured shader, 60 frames a second) left the
 * next system sleep hung: at 572 MHz 8 times in 8, at 455 MHz once in 2, the
 * GPU's TMU peaking at 57-59 C. On the fvmap's voltage the same runs passed
 * 4 of 4 (2 at each rate), peaking 10 C cooler (2026-12-27).
 *
 * 260 MHz is the exception until it is proven: SheroAbi saw DATA_INVALID
 * faults at sboot's 260 MHz / 644 mV, before the PLL mux fix below, and the
 * fvmap's 618.75 mV is lower. Until low260 is set it runs on 455's voltage.
 *
 * The rail is raised before the clock goes up and lowered only after it has
 * come down; every write is read back.
 */
static struct s9p_g3d_step s9p_g3d_steps[] = {
	{ 572000, 286, 13, 0, 0x68 },	/* stock maximum; fvmap 725 mV */
	{ 455000, 455, 26, 0, 0x68 },	/*               fvmap 687.5 mV */
	{ 260000, 160,  4, 2, 0x68 },	/* sboot's clock; fvmap 618.75 mV */
};

#define G3D_KHZ_MID		455000
#define G3D_KHZ_LOW		260000

static void __iomem *g3d_con0;
static void __iomem *g3d_con2;
static void __iomem *g3d_locktime;
static DEFINE_MUTEX(g3d_lock);
static bool g3d_rail_set;
static bool g3d_domain_powered = true;
static unsigned int g3d_cur_khz;
/* the three requests; the applied rate is the lowest of them */
static unsigned int g3d_req_khz = 572000;
static unsigned int g3d_thermal_khz = 572000;
static unsigned int g3d_max_khz = 572000;

module_param_named(cur_khz, g3d_cur_khz, uint, 0444);
MODULE_PARM_DESC(cur_khz, "current G3D clock (kHz), read-only");

/*
 * Per-step rail voltage (step_volt): on by default on the S9, off with
 * s9p_g3d.step_volt=0 on the kernel command line or at runtime; off, every
 * step runs on 950 mV. Runtime changes adjust the live rail under the clock
 * mutex.
 *
 * SheroAbi turned their step_volt (950/900/850 mV, above the fvmap at every
 * step) off on 2026-09-23 together with s9p_cpufreq.idle_floor, which held
 * the M3 cluster at 400 MHz / 700 mV, below stock's lowest level: with both
 * on, their S9+ froze about once a day. exynos9810-cpufreq has no idle floor
 * (only fvmap levels), and here each BUCK6 write is read back: a write that
 * fails, or reads back other than written, puts BUCK6 on 950 mV and keeps it
 * there until reboot (volt_broken).
 *
 * Cold: below 20 C on gpu-thermal (until above 25 C) every step gets 37.5 mV
 * more: stock's gpu-cold trip and its GPU driver's gpu_voltage_offset_margin.
 * The zone is read from a work, never from the clock path (the zone's own
 * cooling calls into it). Until it is read, the margin applies.
 */
static bool g3d_step_volt = true;
static bool g3d_low260;		/* 260 MHz on the fvmap's voltage, not 455's */
static bool g3d_fv_ok;		/* the fvmap was read and checked */
static bool g3d_volt_broken;	/* a BUCK6 write failed: 950 mV until reboot */
static bool g3d_cold = true;
static u8 g3d_cur_vsel;		/* BUCK6 as last written and read back; 0: not known */

#define G3D_COLD_ON_MC		20000
#define G3D_COLD_OFF_MC		25000
#define G3D_COLD_VSEL		6	/* 37.5 mV */

static struct s9p_g3d_step *s9p_g3d_find(unsigned int khz)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(s9p_g3d_steps); i++)
		if (s9p_g3d_steps[i].khz == khz)
			return &s9p_g3d_steps[i];
	return NULL;
}

/* caller holds g3d_lock: the BUCK6 setting the step wants now */
static u8 s9p_g3d_want(const struct s9p_g3d_step *st)
{
	u8 v;

	if (!st || !g3d_step_volt || !g3d_fv_ok || g3d_volt_broken)
		return G3D_VSEL_950MV;
	v = st->vsel;
	if (st->khz == G3D_KHZ_LOW && !g3d_low260)
		v = max(v, s9p_g3d_find(G3D_KHZ_MID)->vsel);
	if (g3d_cold)
		v += G3D_COLD_VSEL;
	return min_t(u8, v, G3D_VSEL_950MV);
}

/*
 * caller holds g3d_lock: BUCK6 to vsel through the APM, read back. A raise
 * waits 200 us (stock's ramp is 6 mV/us). Any failure: 950 mV, and the table
 * off until reboot.
 */
static int s9p_g3d_rail(u8 vsel)
{
	u8 back = 0;
	int ret;
	bool safe_fallback = false;

	ret = s9p_acpm_pmic_write(G3D_BUCK6_REG, vsel) ?:
	      s9p_acpm_pmic_read(G3D_BUCK6_REG, &back);
	if (!ret && back == vsel) {
		if (vsel > g3d_cur_vsel)
			udelay(200);
		g3d_cur_vsel = vsel;
		return 0;
	}
	if (!ret)
		ret = -EIO;
	g3d_volt_broken = true;
	g3d_cur_vsel = 0;
	if (!s9p_acpm_pmic_write(G3D_BUCK6_REG, G3D_VSEL_950MV) &&
	    !s9p_acpm_pmic_read(G3D_BUCK6_REG, &back) && back == G3D_VSEL_950MV) {
		udelay(200);
		g3d_cur_vsel = G3D_VSEL_950MV;
		safe_fallback = true;
	}
	pr_err("s9p-g3d: BUCK6 not set to %#x (%d): 950 mV on every step until reboot (%s)\n",
	       vsel, ret, safe_fallback ? "BUCK6 on 950 mV" : "BUCK6 NOT CONFIRMED");
	return safe_fallback ? 0 : ret;
}

/* caller holds g3d_lock: the rail to what the current step wants, the clock staying */
static int s9p_g3d_rail_sync(void)
{
	u8 want = s9p_g3d_want(s9p_g3d_find(g3d_cur_khz));

	if (!g3d_rail_set || want == g3d_cur_vsel)
		return 0;
	return s9p_g3d_rail(want);
}

static int s9p_g3d_bool_set(const char *val, const struct kernel_param *kp)
{
	bool enable;
	int ret;

	ret = kstrtobool(val, &enable);
	if (ret)
		return ret;
	mutex_lock(&g3d_lock);
	*(bool *)kp->arg = enable;
	ret = s9p_g3d_rail_sync();
	mutex_unlock(&g3d_lock);
	return ret;
}

static const struct kernel_param_ops s9p_g3d_bool_ops = {
	.set = s9p_g3d_bool_set,
	.get = param_get_bool,
};
module_param_cb(step_volt, &s9p_g3d_bool_ops, &g3d_step_volt, 0644);
MODULE_PARM_DESC(step_volt, "each G3D clock step on its fvmap voltage (default); off: 950 mV on every step");
module_param_cb(low260, &s9p_g3d_bool_ops, &g3d_low260, 0644);
MODULE_PARM_DESC(low260, "260 MHz on the fvmap's voltage; off (default): on 455 MHz's");
module_param_named(volt_broken, g3d_volt_broken, bool, 0444);
MODULE_PARM_DESC(volt_broken, "a BUCK6 write failed or read back wrong: 950 mV until reboot");
module_param_named(cold, g3d_cold, bool, 0444);
MODULE_PARM_DESC(cold, "gpu-thermal below 20 C (or not read yet): 37.5 mV more on every step");

/* "572000:725000 455000:687500 260000:687500 fvmap": what each step runs on now */
static int s9p_g3d_steps_get(char *buffer, const struct kernel_param *kp)
{
	unsigned int i;
	int n = 0;

	mutex_lock(&g3d_lock);
	for (i = 0; i < ARRAY_SIZE(s9p_g3d_steps); i++)
		n += scnprintf(buffer + n, PAGE_SIZE - n, "%u:%u ", s9p_g3d_steps[i].khz,
			       300000u + s9p_g3d_want(&s9p_g3d_steps[i]) * 6250u);
	n += scnprintf(buffer + n, PAGE_SIZE - n, "%s%s%s\n",
		       g3d_volt_broken ? "950 (a BUCK6 write failed)" :
		       !g3d_fv_ok ? "950 (no fvmap)" :
		       !g3d_step_volt ? "950 (step_volt off)" : "fvmap",
		       g3d_fv_ok && g3d_step_volt && !g3d_volt_broken && !g3d_low260 ? ", 260 on 455's" : "",
		       g3d_fv_ok && g3d_step_volt && !g3d_volt_broken && g3d_cold ? ", cold +37.5 mV" : "");
	mutex_unlock(&g3d_lock);
	return n;
}

static const struct kernel_param_ops s9p_g3d_steps_ops = {
	.get = s9p_g3d_steps_get,
};
module_param_cb(steps, &s9p_g3d_steps_ops, NULL, 0444);
MODULE_PARM_DESC(steps, "each step's kHz:uV now, and where the voltages come from");

/* Read the actual PMIC setting through the serialized ACPM driver. This is
 * a programmed rail value, not a voltage measurement at the silicon. */
static int s9p_g3d_rail_uv_get(char *buffer, const struct kernel_param *kp)
{
	u8 value;
	int ret;

	mutex_lock(&g3d_lock);
	ret = s9p_acpm_pmic_read(G3D_BUCK6_REG, &value);
	mutex_unlock(&g3d_lock);
	if (ret)
		return ret;
	return scnprintf(buffer, 32, "%u\n", 300000u + value * 6250u);
}

static const struct kernel_param_ops s9p_g3d_rail_uv_ops = {
	.get = s9p_g3d_rail_uv_get,
};
module_param_cb(rail_uv, &s9p_g3d_rail_uv_ops, NULL, 0444);
MODULE_PARM_DESC(rail_uv, "BUCK6 programmed voltage in microvolts (PMIC readback)");

static bool s9p_g3d_pll_is(const struct s9p_g3d_step *st)
{
	u32 v = readl_relaxed(g3d_con0);

	return ((v >> 16) & 0x3ff) == st->m && ((v >> 8) & 0x3f) == st->p &&
	       (v & 0x7) == st->s && (v & PLL_CON0_MUX_SEL);
}

/* caller holds g3d_lock */
static int s9p_g3d_set_pll(const struct s9p_g3d_step *st)
{
	u32 v, old_con0 = readl(g3d_con0), old_locktime = readl(g3d_locktime);
	int ret, rollback;
	u8 want = s9p_g3d_want(st);

	/* up: the rail leads the clock; a rail that does not go up stops it */
	if (g3d_rail_set && want > g3d_cur_vsel) {
		ret = s9p_g3d_rail(want);
		if (ret)
			return ret;
	}

	writel_relaxed(0x30000003, g3d_con2);
	writel_relaxed((u32)st->p * 150, g3d_locktime);

	/*
	 * Hand the block to the oscillator BEFORE the PLL stops, as a step of
	 * its own.
	 *
	 * Clearing MUX_SEL and PLL_CON0_ENABLE in one write, which is what
	 * this did, leaves a window in which the mux has not finished moving
	 * and the PLL is already down -- the G3D block briefly has no clock at
	 * all. A GPU job in flight across that window comes back as
	 * JOB_BUS_FAULT or DATA_INVALID_FAULT, and once Panfrost's devfreq
	 * started changing the rate by itself those faults landed within
	 * milliseconds of every single rate change (measured in dmesg: each
	 * fault sits between two "G72 at ... MHz" lines). The cluster PLLs in
	 * s9p-cpufreq have always done it in two steps with a busy poll; this
	 * is the same sequence.
	 */
	v = readl_relaxed(g3d_con0) & ~PLL_CON0_MUX_SEL;
	writel_relaxed(v, g3d_con0);
	ret = readl_poll_timeout_atomic(g3d_con0, v, !(v & PLL_CON0_MUX_BUSY),
				  1, 1000);
	if (ret)
		goto restore;

	/* only now may the PLL go down and be reprogrammed */
	v = readl_relaxed(g3d_con0) & ~(PLL_CON0_ENABLE | PLL_CON0_PMS_MASK);
	writel_relaxed(v, g3d_con0);
	writel_relaxed(v | ((u32)st->m << 16) | ((u32)st->p << 8) | st->s,
		       g3d_con0);
	writel_relaxed(v | PLL_CON0_ENABLE | ((u32)st->m << 16) |
		       ((u32)st->p << 8) | st->s, g3d_con0);

	ret = readl_poll_timeout(g3d_con0, v, v & PLL_CON0_STABLE, 10, 20000);
	if (ret) {
		pr_err("s9p-g3d: PLL_G3D did not lock for %u kHz (con0=%08x)\n",
		       st->khz, v);
		goto restore;
	}

	/* back onto the PLL, again waiting for the mux to settle */
	writel_relaxed(readl_relaxed(g3d_con0) | PLL_CON0_MUX_SEL, g3d_con0);
	ret = readl_poll_timeout_atomic(g3d_con0, v, !(v & PLL_CON0_MUX_BUSY),
				  1, 1000);
	if (ret || !s9p_g3d_pll_is(st)) {
		ret = ret ?: -EIO;
		goto restore;
	}
	g3d_cur_khz = st->khz;

	/* down: the rail follows the clock, never leads it */
	if (g3d_rail_set && want < g3d_cur_vsel) {
		ret = s9p_g3d_rail(want);
		if (ret)
			return ret;
	}
	return 0;

restore:
	writel(readl(g3d_con0) & ~PLL_CON0_MUX_SEL, g3d_con0);
	rollback = readl_poll_timeout_atomic(g3d_con0, v,
					    !(v & PLL_CON0_MUX_BUSY), 1, 1000);
	if (!rollback) {
		writel(v & ~PLL_CON0_ENABLE, g3d_con0);
		writel(old_locktime, g3d_locktime);
		writel(old_con0 & ~PLL_CON0_MUX_SEL, g3d_con0);
		rollback = readl_poll_timeout(g3d_con0, v,
					    v & PLL_CON0_STABLE, 10, 20000);
	}
	if (!rollback) {
		writel(old_con0, g3d_con0);
		rollback = readl_poll_timeout_atomic(g3d_con0, v,
					!(v & PLL_CON0_MUX_BUSY), 1, 1000);
	}
	if (rollback) {
		g3d_cur_khz = 26000;
		pr_crit("s9p-g3d: PLL rollback failed (%d), con0=%08x\n", rollback, v);
	}
	return ret;
}

/* highest stock step at or below khz */
static const struct s9p_g3d_step *s9p_g3d_step_below(unsigned int khz)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(s9p_g3d_steps); i++)
		if (s9p_g3d_steps[i].khz <= khz)
			return &s9p_g3d_steps[i];
	return &s9p_g3d_steps[ARRAY_SIZE(s9p_g3d_steps) - 1];
}

/* caller holds g3d_lock; applies min(thermal request, user ceiling) */
static int s9p_g3d_apply(void)
{
	const struct s9p_g3d_step *st =
		s9p_g3d_step_below(min3(g3d_req_khz, g3d_thermal_khz,
					g3d_max_khz));
	int ret = 0;

	/* Keep requests while the consumer is suspended. The power-domain
	 * callback applies them before Panfrost can access the GPU again. */
	if (!g3d_domain_powered)
		return 0;

	if (s9p_g3d_pll_is(st)) {
		g3d_cur_khz = st->khz;
		ret = s9p_g3d_rail_sync();
	} else {
		ret = s9p_g3d_set_pll(st);
	}
	if (!ret)
		pr_debug("s9p-g3d: G72 at %u MHz\n", st->khz / 1000);
	return ret;
}

void s9p_g3d_domain_lock(void)
{
	mutex_lock(&g3d_lock);
}
EXPORT_SYMBOL_GPL(s9p_g3d_domain_lock);

int s9p_g3d_domain_unlock(bool powered)
{
	int ret = 0, apply_ret;

	g3d_domain_powered = powered;
	if (powered && g3d_con0 && g3d_rail_set) {
		apply_ret = s9p_g3d_apply();
		if (apply_ret)
			pr_err_ratelimited("s9p-g3d: deferred clock request failed after power-on (%d)\n",
					   apply_ret);

		/*
		 * A failed rate change with a successful PLL rollback leaves the
		 * previous operating point intact. Do not fail genpd for that
		 * recoverable case. An unknown rail or failed PLL rollback is
		 * different: Panfrost must not access the GPU in that state.
		 */
		if (!g3d_cur_vsel || !s9p_g3d_find(g3d_cur_khz))
			ret = -EIO;
	}
	mutex_unlock(&g3d_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(s9p_g3d_domain_unlock);

/* the thermal cap from s9p-cpufreq's TMU poll */
int s9p_g3d_set_khz(unsigned int khz)
{
	int ret;

	mutex_lock(&g3d_lock);
	if (!g3d_con0 || !g3d_rail_set)
		ret = -EAGAIN;
	else if (!s9p_g3d_find(khz))
		ret = -EINVAL;
	else {
		g3d_thermal_khz = khz;
		ret = s9p_g3d_apply();
	}
	mutex_unlock(&g3d_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(s9p_g3d_set_khz);

/*
 * /sys/module/s9p_g3d/parameters/max_khz: a ceiling the power-saving mode
 * puts on top of the thermal cap. Any value is accepted and rounded down to
 * the next stock step; the lowest step is the floor.
 */
static int s9p_g3d_max_set(const char *val, const struct kernel_param *kp)
{
	unsigned int khz;
	int ret = 0;

	ret = kstrtouint(val, 0, &khz);
	if (ret)
		return ret;

	mutex_lock(&g3d_lock);
	g3d_max_khz = s9p_g3d_step_below(khz)->khz;
	if (g3d_con0 && g3d_rail_set)
		ret = s9p_g3d_apply();
	mutex_unlock(&g3d_lock);
	return ret;
}

static const struct kernel_param_ops s9p_g3d_max_ops = {
	.set = s9p_g3d_max_set,
	.get = param_get_uint,
};
module_param_cb(max_khz, &s9p_g3d_max_ops, &g3d_max_khz, 0644);
MODULE_PARM_DESC(max_khz, "user ceiling on the G3D clock (kHz), rounded down to a stock step");

unsigned int s9p_g3d_get_khz(void)
{
	return READ_ONCE(g3d_cur_khz);
}
EXPORT_SYMBOL_GPL(s9p_g3d_get_khz);

/* ------------------------------------------------------- clock provider */

/*
 * Panfrost's devfreq drives the GPU through the clock framework, so the PLL
 * is published as a clock. Only the stock steps exist; round_rate reports
 * the one that will actually be used, so the OPP layer never believes it got
 * a rate the hardware cannot produce.
 *
 * enable/disable are deliberately absent: the PLL feeds the whole G3D block
 * and the power domain driver owns whether that block is alive at all.
 */
static unsigned long s9p_g3d_clk_recalc(struct clk_hw *hw, unsigned long parent)
{
	return (unsigned long)READ_ONCE(g3d_cur_khz) * 1000;
}

static int s9p_g3d_clk_determine(struct clk_hw *hw,
				 struct clk_rate_request *req)
{
	req->rate = (unsigned long)s9p_g3d_step_below(req->rate / 1000)->khz *
		    1000;
	return 0;
}

static int s9p_g3d_clk_set(struct clk_hw *hw, unsigned long rate,
			   unsigned long parent)
{
	int ret;

	/*
	 * Until the APM has put BUCK6 on 950 mV the GPU may not leave the
	 * clock sboot left it on. -EAGAIN makes devfreq keep the old rate
	 * and come back, which is exactly right during the first seconds.
	 */
	mutex_lock(&g3d_lock);
	if (!g3d_con0 || !g3d_rail_set) {
		ret = -EAGAIN;
		goto out;
	}
	g3d_req_khz = s9p_g3d_step_below(rate / 1000)->khz;
	ret = s9p_g3d_apply();
out:
	mutex_unlock(&g3d_lock);
	return ret;
}

static const struct clk_ops s9p_g3d_clk_ops = {
	.recalc_rate = s9p_g3d_clk_recalc,
	.determine_rate = s9p_g3d_clk_determine,
	.set_rate = s9p_g3d_clk_set,
};

static struct clk_hw s9p_g3d_clk_hw = {
	.init = &(struct clk_init_data){
		.name = "g3d",
		.ops = &s9p_g3d_clk_ops,
		.num_parents = 0,
		/*
		 * The thermal cap and the user's ceiling move this PLL without
		 * going through the clock framework, so a cached rate goes
		 * stale. Without this, Panfrost read the rate once at probe
		 * (sboot's 260 MHz), believed it for the rest of the uptime,
		 * and devfreq never asked for the step it was already on --
		 * the GPU stayed at 572 MHz on an idle desktop.
		 */
		.flags = CLK_GET_RATE_NOCACHE,
	},
};

/*
 * A platform driver on the clock node, not an initcall, and the order inside
 * probe is the whole point: the rail goes to 950 mV BEFORE the clock is
 * published.
 *
 * Panfrost cannot probe until this clock exists, so publishing it last is
 * what keeps Panfrost away from a GPU that is still on sboot's 260 MHz at
 * 644 mV. Two builds that published the clock early and raised the rail from
 * a delayed work a second later hung the boot outright: Panfrost probed at
 * 0.9 s, reset and read the GPU on that combination, and the SoC never came
 * back. The same builds with a late clock booted fine.
 *
 * ACPM is initialized by an early initcall rather than a supplier device.
 * If firmware is not answering yet, the short in-probe retry is followed by
 * -EPROBE_DEFER; the generic deferred-probe machinery retries this provider
 * when probing is triggered again.
 */
#define G3D_RAIL_POLL_MS	20
#define G3D_RAIL_POLLS		25	/* half a second inside one probe */
#define G3D_RAIL_ATTEMPTS	40	/* then fail instead of publishing an unsafe clock */

static int s9p_g3d_rail_up(struct device *dev)
{
	static unsigned int attempts;
	unsigned int i;
	u8 back = 0;
	int ret = -ETIMEDOUT;

	for (i = 0; i < G3D_RAIL_POLLS; i++) {
		ret = s9p_acpm_pmic_write(G3D_BUCK6_REG, G3D_VSEL_950MV);
		if (!ret) {
			ret = s9p_acpm_pmic_read(G3D_BUCK6_REG, &back);
			if (!ret && back == G3D_VSEL_950MV)
				break;
			if (!ret)
				ret = -EIO;
		}
		msleep(G3D_RAIL_POLL_MS);
	}
	if (ret) {
		if (++attempts < G3D_RAIL_ATTEMPTS)
			return dev_err_probe(dev, -EPROBE_DEFER,
					     "APM has not confirmed BUCK6 at 950 mV yet\n");
		dev_err(dev, "BUCK6 cannot be confirmed at 950 mV (%d), GPU clock not published\n",
			ret);
		return ret;
	}

	udelay(200);
	mutex_lock(&g3d_lock);
	g3d_cur_vsel = G3D_VSEL_950MV;
	g3d_rail_set = true;
	ret = s9p_g3d_apply();
	mutex_unlock(&g3d_lock);
	if (!ret)
		dev_info(dev, "G72 at %u MHz on 950 mV\n", g3d_cur_khz / 1000);
	return ret;
}

/* ------------------------------------------------------- the fvmap */

/*
 * The APM SRAM, as exynos9810-cpufreq maps it (0x0203c000, 0x1d000; s9p-acpm
 * maps it too, so it is not claimed), read 32 bits at a time, the only way it
 * can be: the DVFS plugin from the plugin list at INITDATA, its fvmap at
 * +0x6700, the dvfs_g3d domain's 24-byte header, its { kHz, uV } levels.
 * Read once, at probe, and only read.
 */
#define APM_SRAM_BASE		0x02039000
#define APM_SRAM_MAP		0x3000
#define APM_SRAM_MAP_SIZE	0x1d000
#define APM_INITDATA		0x7f00
#define APM_PLUGIN_SIZE		48
#define APM_FVMAP_OFFSET	0x6700
#define FV_HEADER_SIZE		24
#define FV_G3D_DOMAIN		4	/* dvfs_g3d */
#define FV_G3D_LEVELS		8
#define FV_MIN_UV		600000
#define FV_MAX_UV		950000

static void __iomem *fv_sram;

static int fv_u32(u32 off, u32 *val)
{
	if (off & 3 || off < APM_SRAM_MAP || off - APM_SRAM_MAP + 4 > APM_SRAM_MAP_SIZE)
		return -ERANGE;
	*val = readl(fv_sram + off - APM_SRAM_MAP);
	return 0;
}

static int fv_u8(u32 off, u8 *val)
{
	u32 w = 0;
	int ret = fv_u32(off & ~3u, &w);

	*val = w >> ((off & 3) * 8);
	return ret;
}

static int fv_u16(u32 off, u16 *val)
{
	u32 w = 0;
	int ret;

	if (off & 1)
		return -ERANGE;
	ret = fv_u32(off & ~3u, &w);
	*val = w >> ((off & 2) * 8);
	return ret;
}

static int fv_find_dvfs(u32 *base)
{
	u32 plugins, n, i;
	int ret;

	ret = fv_u32(APM_INITDATA, &plugins) ?: fv_u32(APM_INITDATA + 4, &n);
	if (ret)
		return ret;
	if (n > 16)
		return -EINVAL;
	for (i = 0; i < n; i++) {
		u32 p = plugins + i * APM_PLUGIN_SIZE, b, name;
		char fw[24];
		unsigned int k;

		ret = fv_u32(p + 4, &b) ?: fv_u32(p + 44, &name);
		if (ret)
			return ret;
		if (!name)
			continue;
		for (k = 0; k < sizeof(fw) - 1; k++) {
			u8 ch;

			if (fv_u8(name + k, &ch) || !ch)
				break;
			fw[k] = ch;
		}
		fw[k] = 0;
		if (strstr(fw, "DVFS")) {
			*base = b & ~1u;
			return 0;
		}
	}
	return -ENOENT;
}

/*
 * Each step's vsel from the dvfs_g3d levels. They must be what the S9's are
 * shaped like: 8 levels, the rate going down and the voltage never up from
 * one to the next, every voltage 600-950 mV, and the three rates of the
 * steps among them. Anything else: every step stays on 950 mV.
 */
static int s9p_g3d_read_fvmap(struct device *dev)
{
	u32 dvfs, fvmap, h, rate, uv, prev_rate = 0, prev_uv = 0;
	unsigned int i, k, found = 0;
	u8 type, nlv;
	u16 orv;
	char lv[FV_G3D_LEVELS * 16 + 1];
	int ret, n = 0;

	fv_sram = ioremap(APM_SRAM_BASE + APM_SRAM_MAP, APM_SRAM_MAP_SIZE);
	if (!fv_sram)
		return -ENOMEM;
	ret = fv_find_dvfs(&dvfs);
	if (ret)
		goto out;
	fvmap = dvfs + APM_FVMAP_OFFSET;
	h = fvmap + FV_G3D_DOMAIN * FV_HEADER_SIZE;
	ret = fv_u8(h, &type) ?: fv_u8(h + 1, &nlv) ?: fv_u16(h + 20, &orv);
	if (ret)
		goto out;
	if (type != FV_G3D_DOMAIN || nlv != FV_G3D_LEVELS) {
		dev_err(dev, "fvmap domain %u: type %u, %u levels: not dvfs_g3d as known\n",
			FV_G3D_DOMAIN, type, nlv);
		ret = -EINVAL;
		goto out;
	}
	lv[0] = 0;
	for (i = 0; i < nlv; i++) {
		ret = fv_u32(fvmap + orv + 8 * i, &rate) ?:
		      fv_u32(fvmap + orv + 8 * i + 4, &uv);
		if (ret)
			goto out;
		n += scnprintf(lv + n, sizeof(lv) - n, " %u/%u", rate / 1000, uv);
		if (uv < FV_MIN_UV || uv > FV_MAX_UV ||
		    (i && (rate >= prev_rate || uv > prev_uv))) {
			dev_err(dev, "fvmap dvfs_g3d:%s: level %u not as expected\n", lv, i);
			ret = -EINVAL;
			goto out;
		}
		for (k = 0; k < ARRAY_SIZE(s9p_g3d_steps); k++)
			if (s9p_g3d_steps[k].khz == rate) {
				s9p_g3d_steps[k].vsel = DIV_ROUND_UP(uv - 300000, 6250);
				found |= BIT(k);
			}
		prev_rate = rate;
		prev_uv = uv;
	}
	if (found != BIT(ARRAY_SIZE(s9p_g3d_steps)) - 1) {
		dev_err(dev, "fvmap dvfs_g3d:%s: a step's rate is missing\n", lv);
		ret = -ENOENT;
		goto out;
	}
	dev_info(dev, "fvmap dvfs_g3d (MHz/uV):%s\n", lv);
out:
	if (ret)
		for (k = 0; k < ARRAY_SIZE(s9p_g3d_steps); k++)
			s9p_g3d_steps[k].vsel = G3D_VSEL_950MV;
	iounmap(fv_sram);
	fv_sram = NULL;
	return ret;
}

/* ------------------------------------------------------- cold */

static struct thermal_zone_device *g3d_tz;
static void s9p_g3d_cold_fn(struct work_struct *work);
static DECLARE_DEFERRABLE_WORK(g3d_cold_work, s9p_g3d_cold_fn);

static void s9p_g3d_cleanup(void *data)
{
	cancel_delayed_work_sync(&g3d_cold_work);

	mutex_lock(&g3d_lock);
	g3d_con0 = NULL;
	g3d_con2 = NULL;
	g3d_locktime = NULL;
	g3d_rail_set = false;
	g3d_cur_vsel = 0;
	g3d_tz = NULL;
	mutex_unlock(&g3d_lock);
}

/* gpu-thermal every 4 s (freezable: not while the system sleeps) */
static void s9p_g3d_cold_fn(struct work_struct *work)
{
	int mc = 0, ret = -ENODEV;
	bool cold;

	if (IS_ERR_OR_NULL(g3d_tz))
		g3d_tz = thermal_zone_get_zone_by_name("gpu-thermal");
	if (!IS_ERR_OR_NULL(g3d_tz))
		ret = thermal_zone_get_temp(g3d_tz, &mc);

	mutex_lock(&g3d_lock);
	cold = ret || mc < G3D_COLD_ON_MC || (g3d_cold && mc <= G3D_COLD_OFF_MC);
	if (cold != g3d_cold) {
		g3d_cold = cold;
		pr_info("s9p-g3d: gpu-thermal %d mC%s: %s\n", mc, ret ? " (not read)" : "",
			cold ? "cold, 37.5 mV more on every step" : "not cold");
		if (g3d_domain_powered)
			s9p_g3d_rail_sync();
	}
	mutex_unlock(&g3d_lock);
	queue_delayed_work(system_freezable_power_efficient_wq, &g3d_cold_work, 4 * HZ);
}

/* ------------------------------------------------------- probe, resume */

static int s9p_g3d_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	static bool fv_read;
	int ret;

	if (!g3d_con0) {
		void __iomem *con0, *con2, *locktime;

		con0 = devm_ioremap(dev, PLL_CON0_PLL_G3D, 0x20);
		con2 = devm_ioremap(dev, PLL_CON2_PLL_G3D, 0x10);
		locktime = devm_ioremap(dev, PLL_LOCKTIME_PLL_G3D, 0x10);
		if (!con0 || !con2 || !locktime)
			return -ENOMEM;

		ret = devm_add_action_or_reset(dev, s9p_g3d_cleanup, NULL);
		if (ret)
			return ret;

		/* Publish the mappings under the lock used by genpd and DVFS. */
		mutex_lock(&g3d_lock);
		g3d_con0 = con0;
		g3d_con2 = con2;
		g3d_locktime = locktime;

		/* whatever sboot left, reported truthfully so the OPP table
		 * has something to match against */
		g3d_cur_khz = s9p_g3d_pll_is(&s9p_g3d_steps[0]) ?
			      s9p_g3d_steps[0].khz : s9p_g3d_steps[2].khz;
		mutex_unlock(&g3d_lock);
	}

	ret = s9p_g3d_rail_up(dev);
	if (ret)
		return ret;

	/* the APM answers (950 mV is set): the steps' own voltages */
	if (!fv_read) {
		fv_read = true;
		mutex_lock(&g3d_lock);
		ret = s9p_g3d_read_fvmap(dev);
		g3d_fv_ok = !ret;
		ret = s9p_g3d_rail_sync();
		mutex_unlock(&g3d_lock);
		if (!g3d_fv_ok)
			dev_warn(dev, "no fvmap voltages: 950 mV on every step\n");
		else if (ret)
			return dev_err_probe(dev, ret,
					     "could not confirm a safe BUCK6 voltage\n");
		else
			dev_info(dev, "steps (kHz:uV) 572000:%u 455000:%u 260000:%u%s%s, now %u uV\n",
				 300000u + s9p_g3d_steps[0].vsel * 6250u,
				 300000u + s9p_g3d_steps[1].vsel * 6250u,
				 300000u + s9p_g3d_steps[2].vsel * 6250u,
				 g3d_low260 ? "" : " (260 MHz on 455's until low260)",
				 g3d_step_volt ? "" : "; step_volt off: 950 mV on every step",
				 300000u + g3d_cur_vsel * 6250u);
	}

	ret = devm_clk_hw_register(dev, &s9p_g3d_clk_hw);
	if (ret)
		return dev_err_probe(dev, ret, "clk_hw_register\n");

	ret = devm_of_clk_add_hw_provider(dev, of_clk_hw_simple_get,
					    &s9p_g3d_clk_hw);
	if (ret)
		return ret;

	queue_delayed_work(system_freezable_power_efficient_wq, &g3d_cold_work, 0);
	return 0;
}

/*
 * BUCK6 is always on (stock's DT), so the G3D domain's power-off keeps it;
 * after a system sleep it is read back, and set again if it is not what
 * was set (before Panfrost, which needs this clock, resumes).
 */
static int s9p_g3d_resume(struct device *dev)
{
	u8 v = 0, was;
	int ret;

	mutex_lock(&g3d_lock);
	if (!g3d_rail_set) {
		mutex_unlock(&g3d_lock);
		return 0;
	}
	ret = s9p_acpm_pmic_read(G3D_BUCK6_REG, &v);
	if (ret || v != g3d_cur_vsel) {
		was = g3d_cur_vsel ? g3d_cur_vsel : G3D_VSEL_950MV;
		dev_warn(dev, "BUCK6 reads %#x (%d) after the sleep, not %#x: set again\n",
			 v, ret, g3d_cur_vsel);
		g3d_cur_vsel = 0;
		ret = s9p_g3d_rail(was);
	}
	mutex_unlock(&g3d_lock);
	return ret;
}

static DEFINE_SIMPLE_DEV_PM_OPS(s9p_g3d_pm, NULL, s9p_g3d_resume);

static const struct of_device_id s9p_g3d_of_match[] = {
	{ .compatible = "samsung,exynos9810-g3d-clock" },
	{ }
};
MODULE_DEVICE_TABLE(of, s9p_g3d_of_match);

static struct platform_driver s9p_g3d_driver = {
	.driver = {
		.name = "s9p-g3d",
		.of_match_table = s9p_g3d_of_match,
		.pm = pm_sleep_ptr(&s9p_g3d_pm),
	},
	.probe = s9p_g3d_probe,
};
module_platform_driver(s9p_g3d_driver);

MODULE_DESCRIPTION("Exynos 9810 G3D stock clock steps");
MODULE_LICENSE("GPL v2");
