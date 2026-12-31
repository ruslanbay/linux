// SPDX-License-Identifier: GPL-2.0-only
/*
 * cpufreq for the Exynos 9810's two CPU clusters (Galaxy S9 bring-up)
 *
 * There is no CMU driver for this SoC, and the vendor kernel's DVFS goes
 * through an APM firmware plugin that refused the Galaxy S9+ mainline
 * port's requests (SheroAbi, GPL-2.0). As in that port, the cluster's rail
 * is set on the S2MPS18 through the APM firmware (s9p-acpm); going up, the
 * rail first, going down, the clock.
 *
 * The cluster's PLL is relocked as stock's cal-if does it (ra_set_pll): the
 * PLL block first passes its 26 MHz input on (PLL_CON0.MUX_SEL off), then
 * the PLL is turned off, given its new PMS, and turned on again with
 * MUX_SEL; the block passes the PLL's clock on once it is STABLE. The PLL
 * only runs while its output is selected (it is clock-gated otherwise), so
 * the cluster is never moved to its switch clock for this: a PLL with no
 * user does not lock.
 *
 * What is set comes from this chip itself: the APM firmware's DVFS plugin
 * keeps, in its SRAM, the frequency-voltage map stock's cal-if reads
 * (fvmap): for each level of each domain the rate, the voltage for this
 * chip's ASV group, and the clock settings (the PLL's PMS, and on the A55
 * cluster its bus dividers, /2 from 1248 MHz up). Only levels within
 * stock's policy are offered: the A55s from 455 to 1794 MHz, the M3s from
 * 650 to 1794 MHz, stock's maximum for them without its over-current
 * protection driver (exynos-ocp, max-freq-wo-ocp).
 *
 * A PLL that does not report STABLE within 20 ms is put back to its old
 * setting and the change fails; should that not lock either, the cluster
 * stays on the 26 MHz bypass. It never runs from an unlocked PLL.
 *
 * Each cluster's policy is a cooling device for the thermal zones.
 */

#include <linux/cpu.h>
#include <linux/cpufreq.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/energy_model.h>
#include <linux/pm_qos.h>
#include <linux/sched.h>
#include <linux/workqueue.h>

#include <linux/soc/samsung/s9p-acpm.h>

#define PLL_CON0_ENABLE		BIT(31)
#define PLL_CON0_STABLE		BIT(29)
#define PLL_CON0_MUX_SEL	BIT(4)
#define PLL_CON0_MUX_BUSY	BIT(7)
#define PLL_CON0_PMS_MASK	((0x3ffu << 16) | (0x3fu << 8) | 0x7u)
#define MUX_BUSY		BIT(16)
#define DIV_BUSY		BIT(16)
#define DIV_RATIO_MASK		0xfu
#define OSC_KHZ			26000
#define PLL_LOCK_US		20000	/* real time */
#define PLL_SLOW_US		200	/* they lock in 10-40 us */

/* The APM SRAM, as stock's DT describes it (acpm_ipc initdata, acpm) */
#define APM_SRAM_BASE		0x02039000
#define APM_INITDATA		0x7f00
#define APM_PLUGIN_SIZE		48
#define APM_FVMAP_OFFSET	0x6700
#define FV_HEADER_SIZE		24
#define FV_MAX_LEVELS		32
#define FV_MAX_DIVS		2

/* S2MPS18 BUCKx: 300 mV + sel * 6.25 mV */
#define BUCK_UV(sel)		(300000 + (sel) * 6250)
#define BUCK_SEL(uv)		DIV_ROUND_UP((uv) - 300000, 6250)

struct e9810_level {
	unsigned int khz;
	unsigned int uv;
	u32 pms;
	u8 vsel;
	u8 div[FV_MAX_DIVS];
};

struct e9810_cluster {
	const char *name;
	const char *compatible;		/* of the cluster's cpu nodes */
	unsigned int fv_domain;		/* dvfs_cpucl0, dvfs_cpucl1 */
	u8 buck_reg;			/* S2MPS18 BxOUT1 */
	u32 pll_con0, mux;		/* offsets in the cluster's CMU */
	unsigned int min_khz, max_khz;	/* stock's policy */
	unsigned int ndiv;
	u32 div_off[FV_MAX_DIVS];	/* the dividers the fvmap sets */

	void __iomem *cmu;
	struct e9810_level levels[FV_MAX_LEVELS];
	unsigned int nlevels;
	int cur;			/* index in levels, -1 unknown */
	struct cpufreq_frequency_table *table;
	struct cpumask cpus;
};

static struct e9810_cluster e9810_clusters[] = {
	{
		.name = "little", .compatible = "arm,cortex-a55",
		.fv_domain = 2, .buck_reg = 0x23,
		.pll_con0 = 0x140, .mux = 0x100c,
		.min_khz = 455000, .max_khz = 1794000,
		/* DIV_CLK_CLUSTER0_ACLK, DIV_CLK_CLUSTER0_ACLKP */
		.ndiv = 2, .div_off = { 0x1800, 0x1804 },
	}, {
		.name = "big", .compatible = "samsung,mongoose-m3",
		.fv_domain = 3, .buck_reg = 0x20,
		.pll_con0 = 0x120, .mux = 0x1000,
		/* to 2704 MHz under the multi-core limit below; above it the
		 * chip's own table has 2860 and 2886, which stock never runs */
		.min_khz = 650000, .max_khz = 2704000,
	},
};

static DEFINE_MUTEX(e9810_clk_lock);
static unsigned int e9810_pll_locks;
static unsigned int e9810_pll_slow;	/* STABLE only after 200 us */
static unsigned int e9810_pll_failed;	/* not STABLE in 20 ms: put back */
static unsigned int e9810_pll_max_us;	/* of the locks that worked */
module_param_named(pll_locks, e9810_pll_locks, uint, 0444);
module_param_named(pll_slow_locks, e9810_pll_slow, uint, 0444);
module_param_named(pll_failed_locks, e9810_pll_failed, uint, 0444);
module_param_named(pll_max_lock_us, e9810_pll_max_us, uint, 0444);

/*
 * The M3 cluster's multi-core limit (owner 12-24: "Samsung's limits, no
 * guard"), after stock's hotplug governor (exynos-hotplug_governor.c and its
 * DT: dual_freq 2314 MHz, triple and quad 1794 MHz, big_heavy_thr 600,
 * big_idle_thr 106, lit_heavy_thr 180, cl_busy_ratio 65 %, 30 ms before a
 * mode with a higher limit). Stock takes the other M3 cores offline to run
 * one or two of them above 1794 MHz; here all stay online and the cluster's
 * maximum follows how many are busy: one busy core may run to 2704 MHz, two
 * to 2314, three or four to 1794. It is the cluster rail's stability limit,
 * not a comfort cap, and stock's other guard, its OCP throttle, cannot be had
 * here (its registers are not reachable from this kernel). Stock's counting
 * is kept as it is (m3_count(), m3_mode_now()): no heavy M3 core is quad mode,
 * so the limit is above 1794 MHz only while a heavy core asks for it. As the
 * other cores stay online, the limit drops at once when more of them get
 * busy (stock waits 15 ms, with the cores still offline) and rises only
 * after the lower count has held for 30 ms, stock's single_change_ms and
 * dual_change_ms; while it is above 1794 MHz it is checked every 2 ms, and a
 * step above the limit the busy cores allow is refused and checks it at once.
 */
enum { M3_QUAD, M3_DUAL, M3_SINGLE };
static const unsigned int m3_mode_khz[] = { 1794000, 2314000, 2704000 };
#define M3_BIG_HEAVY	600
#define M3_BIG_IDLE	106
#define M3_LIT_HEAVY	180
#define M3_BUSY_PCT	65
#define M3_UP_MS	30
#define M3_FAST_MS	2
#define M3_SLOW_MS	20

static struct workqueue_struct *m3_wq;
static struct delayed_work m3_fast, m3_slow;	/* the second one deferrable */
static struct freq_qos_request m3_qos;
static DEFINE_MUTEX(m3_lifecycle_lock);
static bool m3_qos_added;
static bool m3_stopping;
static struct e9810_cluster *m3_big, *m3_little;
static int m3_mode = M3_QUAD, m3_pending = M3_QUAD;
static unsigned long m3_pending_since;
static unsigned int m3_changes, m3_refused;
module_param_named(m3_limit_changes, m3_changes, uint, 0444);
module_param_named(m3_refused_steps, m3_refused, uint, 0444);
static unsigned int m3_limit_khz = 1794000;
module_param_named(m3_limit_khz, m3_limit_khz, uint, 0444);

/*
 * stock's exynos_hpgov_get_imbal_cpus(): the cores at or above the heavy
 * threshold, and on the M3s the ones between the idle and the heavy
 * thresholds as well, but none at all without a heavy one. Out of quad
 * mode the thresholds widen (heavy * 0.9, idle * 1.1), as stock's
 * clamp_thr() does, so a mode does not flap on its own boundary.
 */
static unsigned int m3_count(struct e9810_cluster *c, bool big, int mode,
			     unsigned long *sum, unsigned long *cap)
{
	unsigned long heavy_thr = big ? M3_BIG_HEAVY : M3_LIT_HEAVY;
	unsigned long idle_thr = M3_BIG_IDLE, u;
	unsigned int cpu, heavy = 0, active = 0;

	if (mode != M3_QUAD) {
		heavy_thr = heavy_thr * 9 / 10;
		idle_thr = idle_thr * 11 / 10;
	}
	*sum = *cap = 0;
	for_each_cpu_and(cpu, &c->cpus, cpu_online_mask) {
		u = sched_cpu_util(cpu);
		*sum += u;
		*cap += arch_scale_cpu_capacity(cpu);
		if (u >= heavy_thr)
			heavy++;
		else if (big && u >= idle_thr)
			active++;
	}
	return heavy ? heavy + active : 0;
}

/* stock's exynos_hpgov_get_mode(), from the mode the limit is in now */
static int m3_mode_now(void)
{
	int mode = READ_ONCE(m3_mode);
	unsigned long lsum, lcap, bsum, bcap;
	unsigned int lit, big;
	bool busy, quad, dual, single;

	lit = m3_count(m3_little, false, mode, &lsum, &lcap);
	big = m3_count(m3_big, true, mode, &bsum, &bcap);
	/* both clusters busy: quad, whatever the counts */
	busy = bsum * 100 > bcap * M3_BUSY_PCT && lsum * 100 > lcap * M3_BUSY_PCT;
	if (busy)
		return M3_QUAD;
	quad = lit + big > 2 || !(lit + big);
	dual = (big == 2 && !lit) || (big == 1 && lit == 1);
	single = big == 1 && !lit;

	switch (mode) {
	case M3_SINGLE:
		return quad ? M3_QUAD : dual ? M3_DUAL : M3_SINGLE;
	case M3_DUAL:
		return quad ? M3_QUAD : single ? M3_SINGLE : M3_DUAL;
	default:
		return dual ? M3_DUAL : single ? M3_SINGLE : M3_QUAD;
	}
}

static void m3_limit_work(struct work_struct *work)
{
	int want;

	if (READ_ONCE(m3_stopping) || !READ_ONCE(m3_wq))
		return;

	want = m3_mode_now();

	if (want < m3_mode) {
		WRITE_ONCE(m3_mode, want);		/* down: at once */
		m3_pending = want;
	} else if (want > m3_mode) {
		if (want != m3_pending) {
			m3_pending = want;
			m3_pending_since = jiffies;
		} else if (time_after_eq(jiffies, m3_pending_since +
					 msecs_to_jiffies(M3_UP_MS))) {
			WRITE_ONCE(m3_mode, want);
		}
	} else {
		m3_pending = want;
	}
	if (m3_mode_khz[m3_mode] != m3_limit_khz) {
		bool down = m3_mode_khz[m3_mode] < m3_limit_khz;

		WRITE_ONCE(m3_limit_khz, m3_mode_khz[m3_mode]);
		m3_changes++;
		freq_qos_update_request(&m3_qos, m3_limit_khz);
		/*
		 * The QoS notifier leaves the new limit to the policy's own
		 * work on the system workqueue; going down, apply it here and
		 * now instead (the same refresh, under the same lock).
		 */
		if (down) {
			struct cpufreq_policy *p =
				cpufreq_cpu_get(cpumask_first(&m3_big->cpus));

			if (p) {
				down_write(&p->rwsem);
				refresh_frequency_limits(p);
				up_write(&p->rwsem);
				cpufreq_cpu_put(p);
			}
		}
	}
	/*
	 * Keep the workqueue pointer stable while queuing. The remove path
	 * first closes this gate, then drains both works before destroying it.
	 */
	mutex_lock(&m3_lifecycle_lock);
	if (!m3_stopping && m3_wq) {
		if (m3_mode != M3_QUAD || m3_pending != M3_QUAD) {
			cancel_delayed_work(&m3_slow);
			mod_delayed_work(m3_wq, &m3_fast,
					 msecs_to_jiffies(M3_FAST_MS));
		} else {
			cancel_delayed_work(&m3_fast);
			mod_delayed_work(m3_wq, &m3_slow,
					 msecs_to_jiffies(M3_SLOW_MS));
		}
	}
	mutex_unlock(&m3_lifecycle_lock);
}

static void m3_limit_start(struct cpufreq_policy *policy)
{
	struct workqueue_struct *wq;
	int ret;

	mutex_lock(&m3_lifecycle_lock);
	if (m3_stopping || m3_wq) {
		mutex_unlock(&m3_lifecycle_lock);
		return;
	}

	/*
	 * Install the conservative four-core cap before starting the monitor.
	 * If workqueue allocation fails, the cap remains in force.
	 */
	if (!m3_qos_added) {
		ret = freq_qos_add_request(&policy->constraints, &m3_qos,
					   FREQ_QOS_MAX, m3_mode_khz[M3_QUAD]);
		if (ret < 0) {
			mutex_unlock(&m3_lifecycle_lock);
			pr_err("exynos9810-cpufreq: cannot install M3 safety cap: %d\n",
			       ret);
			return;
		}
		m3_qos_added = true;
	}

	wq = alloc_ordered_workqueue("e9810-m3-limit", WQ_HIGHPRI);
	if (!wq) {
		mutex_unlock(&m3_lifecycle_lock);
		pr_err("exynos9810-cpufreq: M3 monitor unavailable; keeping 1794 MHz cap\n");
		return;
	}

	INIT_DELAYED_WORK(&m3_fast, m3_limit_work);
	INIT_DEFERRABLE_WORK(&m3_slow, m3_limit_work);
	m3_wq = wq;
	queue_delayed_work(wq, &m3_slow, msecs_to_jiffies(M3_SLOW_MS));
	mutex_unlock(&m3_lifecycle_lock);

	pr_info("exynos9810-cpufreq: M3 multi-core limit on: 2704/2314/1794 MHz for 1/2/3+ busy cores\n");
}

static void m3_limit_stop(void)
{
	struct workqueue_struct *wq;

	/* Prevent new target/work callbacks from queueing onto the workqueue. */
	mutex_lock(&m3_lifecycle_lock);
	WRITE_ONCE(m3_stopping, true);
	wq = m3_wq;
	mutex_unlock(&m3_lifecycle_lock);

	if (wq) {
		cancel_delayed_work_sync(&m3_fast);
		cancel_delayed_work_sync(&m3_slow);
	}

	mutex_lock(&m3_lifecycle_lock);
	m3_wq = NULL;
	if (m3_qos_added) {
		freq_qos_remove_request(&m3_qos);
		m3_qos_added = false;
	}
	m3_big = NULL;
	m3_little = NULL;
	m3_mode = M3_QUAD;
	m3_pending = M3_QUAD;
	m3_limit_khz = m3_mode_khz[M3_QUAD];
	WRITE_ONCE(m3_stopping, false);
	mutex_unlock(&m3_lifecycle_lock);

	if (wq)
		destroy_workqueue(wq);
}

static struct e9810_cluster *e9810_cluster_of(unsigned int cpu)
{
	struct device_node *np = of_cpu_device_node_get(cpu);
	struct e9810_cluster *c = NULL;
	unsigned int i;

	if (!np)
		return NULL;
	for (i = 0; i < ARRAY_SIZE(e9810_clusters); i++)
		if (of_device_is_compatible(np, e9810_clusters[i].compatible))
			c = &e9810_clusters[i];
	of_node_put(np);
	return c;
}

static unsigned int e9810_pms_khz(u32 pms)
{
	u32 m = (pms >> 16) & 0x3ff, p = (pms >> 8) & 0x3f, s = pms & 0x7;

	if (!p)
		return 0;
	return (u32)((u64)OSC_KHZ * m / p >> s);
}

static unsigned int e9810_current_khz(struct e9810_cluster *c)
{
	u32 con0 = readl_relaxed(c->cmu + c->pll_con0);

	if (readl_relaxed(c->cmu + c->mux) & 0x1)
		return OSC_KHZ;		/* on its switch clock (not by this driver) */
	if (!(con0 & PLL_CON0_MUX_SEL))
		return OSC_KHZ;		/* on the PLL block's bypass */
	return e9810_pms_khz(con0 & PLL_CON0_PMS_MASK);
}

/* (reg & mask) == want within us microseconds of real time */
static bool e9810_wait(void __iomem *reg, u32 mask, u32 want, unsigned int us,
		       unsigned int *took)
{
	ktime_t start = ktime_get();
	s64 t;

	for (;;) {
		u32 v = readl_relaxed(reg);

		t = ktime_us_delta(ktime_get(), start);
		if ((v & mask) == want) {
			if (took)
				*took = t;
			return true;
		}
		if (t > us)
			return false;
		udelay(1);
	}
}

static int e9810_set_divs(struct e9810_cluster *c, const u8 *div)
{
	unsigned int i;

	for (i = 0; i < c->ndiv; i++) {
		void __iomem *reg = c->cmu + c->div_off[i];
		u32 v = readl_relaxed(reg);

		if (v & DIV_BUSY) {
			if (!e9810_wait(reg, DIV_BUSY, 0, 1000, NULL)) {
				pr_err_ratelimited("exynos9810-cpufreq: %s divider %#x remained busy\n",
						   c->name, c->div_off[i]);
				return -ETIMEDOUT;
			}
			v = readl_relaxed(reg);
		}
		if ((v & DIV_RATIO_MASK) == div[i])
			continue;
		writel_relaxed((v & ~DIV_RATIO_MASK) | div[i], reg);
		if (!e9810_wait(reg, DIV_BUSY, 0, 1000, NULL)) {
			pr_err_ratelimited("exynos9810-cpufreq: %s divider %#x did not settle\n",
					   c->name, c->div_off[i]);
			return -ETIMEDOUT;
		}
	}

	return 0;
}

/* The PLL block passes its 26 MHz input to the cluster */
static bool e9810_bypass(struct e9810_cluster *c)
{
	void __iomem *con0 = c->cmu + c->pll_con0;

	writel_relaxed(readl_relaxed(con0) & ~PLL_CON0_MUX_SEL, con0);
	return e9810_wait(con0, PLL_CON0_MUX_BUSY, 0, 1000, NULL);
}

/*
 * With the cluster on the bypass: the PLL off, its new PMS, then on with
 * MUX_SEL, and STABLE awaited. True once the cluster runs from the locked
 * PLL; otherwise it is left on the bypass.
 */
static bool e9810_relock(struct e9810_cluster *c, u32 pms)
{
	void __iomem *con0 = c->cmu + c->pll_con0;
	u32 v = readl_relaxed(con0) &
		~(PLL_CON0_ENABLE | PLL_CON0_MUX_SEL | PLL_CON0_PMS_MASK);
	unsigned int us = 0;

	/* PLL_LOCKTIME, at the block's base: 150 cycles per P (cal-if's) */
	writel_relaxed(150u * ((pms >> 8) & 0x3f), c->cmu);
	writel_relaxed(v | pms, con0);
	writel_relaxed(v | pms | PLL_CON0_ENABLE | PLL_CON0_MUX_SEL, con0);
	if (!e9810_wait(con0, PLL_CON0_STABLE, PLL_CON0_STABLE, PLL_LOCK_US, &us) ||
	    !e9810_wait(con0, PLL_CON0_MUX_BUSY, 0, 1000, NULL)) {
		e9810_bypass(c);
		return false;
	}
	e9810_pll_locks++;
	if (us > e9810_pll_max_us)
		e9810_pll_max_us = us;
	if (us > PLL_SLOW_US)
		e9810_pll_slow++;
	return true;
}

static int e9810_set_level(struct e9810_cluster *c, unsigned int idx)
{
	const struct e9810_level *new = &c->levels[idx];
	u8 old_div[FV_MAX_DIVS] = { };
	unsigned int i;
	u8 cur_vsel = 0xff;		/* unknown: as if at the top */
	u32 old_pms;
	bool up, back;
	int ret = 0;

	mutex_lock(&e9810_clk_lock);
	old_pms = readl_relaxed(c->cmu + c->pll_con0) & PLL_CON0_PMS_MASK;
	for (i = 0; i < c->ndiv; i++)
		old_div[i] = readl_relaxed(c->cmu + c->div_off[i]) & DIV_RATIO_MASK;
	if (c->cur >= 0) {
		cur_vsel = c->levels[c->cur].vsel;
	} else {
		ret = s9p_acpm_pmic_read(c->buck_reg, &cur_vsel);
		if (ret) {
			pr_err_ratelimited("exynos9810-cpufreq: %s cannot read rail selector: %d; refusing transition\n",
					   c->name, ret);
			goto out;
		}
	}
	/* the rail first when it has to rise, after the clock when it falls */
	up = new->vsel > cur_vsel;

	if (up) {
		ret = s9p_acpm_pmic_write(c->buck_reg, new->vsel);
		if (ret) {
			pr_err_ratelimited("exynos9810-cpufreq: %s rail for %u kHz: %d\n",
					   c->name, new->khz, ret);
			goto out;
		}
		udelay(200);
	}

	/* the cluster at 26 MHz for some 20-40 us: not preempted meanwhile */
	preempt_disable();
	if (!e9810_bypass(c)) {
		preempt_enable();
		pr_err_ratelimited("exynos9810-cpufreq: %s PLL mux busy (con0 %08x)\n",
				   c->name, readl_relaxed(c->cmu + c->pll_con0));
		ret = -EIO;
		goto out;
	}
	ret = e9810_set_divs(c, new->div);
	if (ret) {
		int restore_ret = e9810_set_divs(c, old_div);

		back = !restore_ret && e9810_relock(c, old_pms);
		preempt_enable();
		if (!back)
			c->cur = -1;
		pr_err_ratelimited("exynos9810-cpufreq: %s divider update failed; %s\n",
				   c->name, back ? "old clock restored" :
				   "cluster left on 26 MHz bypass");
		ret = -ETIMEDOUT;
		goto out;
	}
	if (e9810_relock(c, new->pms)) {
		preempt_enable();
		c->cur = idx;
		/* down: the rail after the clock; a failure leaves the safe one */
		if (!up && s9p_acpm_pmic_write(c->buck_reg, new->vsel))
			pr_err_ratelimited("exynos9810-cpufreq: %s rail for %u kHz failed\n",
					   c->name, new->khz);
		goto out;
	}

	e9810_pll_failed++;
	ret = e9810_set_divs(c, old_div);
	back = !ret && e9810_relock(c, old_pms);
	preempt_enable();
	pr_err_ratelimited("exynos9810-cpufreq: %s PLL did not lock at %u kHz (con0 %08x); %s\n",
			   c->name, new->khz, readl_relaxed(c->cmu + c->pll_con0),
			   back ? "back on the old setting" :
				  "rollback failed; cluster stays on 26 MHz bypass");
	if (!back)
		c->cur = -1;
	ret = -ETIMEDOUT;	/* a raised rail stays: higher is safe */
out:
	mutex_unlock(&e9810_clk_lock);
	return ret;
}

static struct e9810_cluster *e9810_little(void)
{
	return &e9810_clusters[0];
}

static int e9810_target_index(struct cpufreq_policy *policy, unsigned int i)
{
	struct e9810_cluster *c = policy->driver_data;
	struct cpufreq_freqs freqs = {
		.old = policy->cur,
		.new = policy->freq_table[i].frequency,
	};
	bool m3_locked = false;
	int ret;

	/*
	 * A step above 1794 MHz with more busy cores than the limit was set
	 * for: refuse it and have the limit follow now rather than in 2 ms.
	 * The cluster stays where it is; schedutil asks again under the new
	 * limit. Without the limit (before ready(), or if it could not start)
	 * every such step is refused. Hold the lifecycle lock through an
	 * allowed high-frequency transition so driver removal cannot tear
	 * down the limit monitor midway through the decision or transition.
	 */
	if (c != e9810_little() &&
	    policy->freq_table[i].frequency > m3_mode_khz[M3_QUAD]) {
		mutex_lock(&m3_lifecycle_lock);
		if (m3_stopping || !m3_wq) {
			mutex_unlock(&m3_lifecycle_lock);
			m3_refused++;
			return 0;
		}
		if (policy->freq_table[i].frequency >
		    m3_mode_khz[m3_mode_now()]) {
			m3_refused++;
			mod_delayed_work(m3_wq, &m3_fast, 0);
			mutex_unlock(&m3_lifecycle_lock);
			return 0;
		}
		m3_locked = true;
	}

	cpufreq_freq_transition_begin(policy, &freqs);
	ret = e9810_set_level(c, policy->freq_table[i].driver_data);
	cpufreq_freq_transition_end(policy, &freqs, ret);

	if (m3_locked)
		mutex_unlock(&m3_lifecycle_lock);
	return ret;
}

static void e9810_ready(struct cpufreq_policy *policy)
{
	struct e9810_cluster *c = policy->driver_data;
	struct cpufreq_policy *big;

	if (c == e9810_little())
		m3_little = c;
	else
		m3_big = c;
	if (!m3_big || !m3_little || m3_wq)
		return;
	/* whichever cluster comes second starts it, on the M3s' policy */
	big = c == m3_big ? policy :
	      cpufreq_cpu_get_raw(cpumask_first(&m3_big->cpus));
	if (big)
		m3_limit_start(big);
}

static unsigned int e9810_get(unsigned int cpu)
{
	struct e9810_cluster *c = e9810_cluster_of(cpu);

	return c && c->cmu ? e9810_current_khz(c) : 0;
}

static int e9810_init(struct cpufreq_policy *policy)
{
	struct e9810_cluster *c = e9810_cluster_of(policy->cpu);
	unsigned int cpu;

	if (!c || !c->table)
		return -ENODEV;

	for_each_possible_cpu(cpu)
		if (e9810_cluster_of(cpu) == c)
			cpumask_set_cpu(cpu, policy->cpus);
	policy->driver_data = c;
	policy->freq_table = c->table;
	cpumask_copy(&c->cpus, policy->cpus);
	policy->cpuinfo.transition_latency = 500 * NSEC_PER_USEC;
	/* every change parks the cluster on 26 MHz for the relock */
	policy->transition_delay_us = 10000;
	policy->cur = e9810_current_khz(c);
	return 0;
}

/*
 * The energy model for power_allocator: stock's cpufreq cooling device
 * (cpu_cooling.c, build_dyn_power_table) gives each level C * MHz * mV^2 / 1e9
 * mW per core, C being the ECT's DTM_PWR_Coeff for the zone (800 for the M3s,
 * none for the A55s), which is the dynamic-power-coefficient binding's
 * formula. Stock adds a leakage term from the ECT's DTM_BIG_VOLT_TEMP and
 * DTM_BIG_ASV tables, by temperature, that the energy model cannot hold.
 */
static int e9810_em_power(struct device *dev, unsigned long *uw,
			  unsigned long *khz)
{
	struct e9810_cluster *c = e9810_cluster_of(dev->id);
	const struct e9810_level *best = NULL;
	u32 coeff;
	unsigned int i;
	u64 p;

	if (!c || of_property_read_u32(dev->of_node, "dynamic-power-coefficient",
				       &coeff))
		return -EINVAL;
	for (i = 0; i < c->nlevels; i++)
		if (c->levels[i].khz >= *khz &&
		    (!best || c->levels[i].khz < best->khz))
			best = &c->levels[i];
	if (!best)
		return -EINVAL;
	p = (u64)coeff * (best->khz / 1000) * (best->uv / 1000) *
	    (best->uv / 1000);
	*uw = div_u64(p, 1000000);
	*khz = best->khz;
	return 0;
}

static void e9810_register_em(struct cpufreq_policy *policy)
{
	struct e9810_cluster *c = policy->driver_data;
	struct device *dev = get_cpu_device(policy->cpu);
	struct em_data_callback cb = EM_DATA_CB(e9810_em_power);
	u32 coeff;

	if (!c || !dev || of_property_read_u32(dev->of_node,
					       "dynamic-power-coefficient", &coeff))
		return;
	if (em_dev_register_perf_domain(dev, c->nlevels, &cb,
					policy->related_cpus, true))
		pr_warn("exynos9810-cpufreq: no energy model for the %s cluster\n",
			c->name);
}

static struct cpufreq_driver e9810_cpufreq_driver = {
	.name = "exynos9810",
	.flags = CPUFREQ_NEED_INITIAL_FREQ_CHECK | CPUFREQ_IS_COOLING_DEV |
		  CPUFREQ_ASYNC_NOTIFICATION,
	.verify = cpufreq_generic_frequency_table_verify,
	.target_index = e9810_target_index,
	.get = e9810_get,
	.init = e9810_init,
	.ready = e9810_ready,
	.register_em = e9810_register_em,
};

/* The APM SRAM, read 32 bits at a time (all it allows) */
struct e9810_sram {
	void __iomem *base;		/* maps APM_SRAM_BASE + start */
	u32 start, size;
};

static int sram_u32(struct e9810_sram *s, u32 off, u32 *val)
{
	if ((off & 3) || s->size < sizeof(*val) || off < s->start ||
	    off - s->start > s->size - sizeof(*val))
		return -ERANGE;
	*val = readl(s->base + off - s->start);
	return 0;
}

static int sram_u8(struct e9810_sram *s, u32 off, u8 *val)
{
	u32 w;
	int ret;

	if (off < s->start || off - s->start >= s->size)
		return -ERANGE;

	ret = sram_u32(s, off & ~3u, &w);

	if (ret)
		return ret;
	*val = w >> ((off & 3) * 8);
	return 0;
}

static int sram_u16(struct e9810_sram *s, u32 off, u16 *val)
{
	u32 w;
	int ret;

	if ((off & 1) || off < s->start || off - s->start > s->size ||
	    sizeof(*val) > s->size - (off - s->start))
		return -ERANGE;
	ret = sram_u32(s, off & ~3u, &w);
	if (ret)
		return ret;
	*val = w >> ((off & 2) * 8);
	return 0;
}

/* The DVFS plugin's base, from the APM framework's plugin list */
static int e9810_find_dvfs(struct device *dev, struct e9810_sram *s, u32 *base)
{
	u32 plugins, n, i;
	int ret;

	ret = sram_u32(s, APM_INITDATA, &plugins) ?:
	      sram_u32(s, APM_INITDATA + 4, &n);
	if (ret)
		return ret;
	if (n > 16)
		return -EINVAL;

	for (i = 0; i < n; i++) {
		u32 p = plugins + i * APM_PLUGIN_SIZE, b, name;
		char fw[24];
		unsigned int k;

		ret = sram_u32(s, p + 4, &b) ?: sram_u32(s, p + 44, &name);
		if (ret)
			return ret;
		if (!name)
			continue;
		for (k = 0; k < sizeof(fw) - 1; k++) {
			u8 ch;

			if (sram_u8(s, name + k, &ch) || !ch)
				break;
			fw[k] = ch;
		}
		fw[k] = 0;
		if (strstr(fw, "DVFS")) {
			dev_dbg(dev, "APM plugin %u %s at %#x\n", i, fw, b);
			*base = b & ~1u;
			return 0;
		}
	}
	return -ENOENT;
}

static int e9810_read_fvmap(struct device *dev, struct e9810_sram *s,
			    u32 fvmap, struct e9810_cluster *c)
{
	u32 h = fvmap + c->fv_domain * FV_HEADER_SIZE, pll, addr, w;
	u8 type, nlv, nmem, npll, nmux, ndiv, ngate;
	u16 omem, orv, otab, member, nlevel;
	unsigned int i, j, n = 0;
	int ret;

	ret = sram_u8(s, h, &type) ?: sram_u8(s, h + 1, &nlv) ?:
	      sram_u8(s, h + 2, &nmem) ?: sram_u8(s, h + 3, &npll) ?:
	      sram_u8(s, h + 4, &nmux) ?: sram_u8(s, h + 5, &ndiv) ?:
	      sram_u8(s, h + 9, &ngate) ?: sram_u16(s, h + 18, &omem) ?:
	      sram_u16(s, h + 20, &orv) ?: sram_u16(s, h + 22, &otab);
	if (ret)
		return ret;
	if (type != c->fv_domain || !nlv || nlv > FV_MAX_LEVELS ||
	    npll != 1 || nmux || ngate || ndiv != c->ndiv ||
	    nmem != npll + ndiv) {
		dev_err(dev, "%s: fvmap domain %u not as expected (type %u, %u levels, %u/%u/%u/%u members)\n",
			c->name, c->fv_domain, type, nlv, npll, nmux, ndiv, ngate);
		return -EINVAL;
	}

	/* member 0: the PLL's rate table; then the dividers' registers */
	ret = sram_u16(s, fvmap + omem, &member);
	if (ret)
		return ret;
	pll = fvmap + member;
	ret = sram_u32(s, pll, &addr) ?: sram_u16(s, pll + 6, &nlevel);
	if (ret)
		return ret;
	if ((addr & 0xffff) != c->pll_con0 || nlevel != nlv) {
		dev_err(dev, "%s: fvmap PLL at %#x with %u levels\n",
			c->name, addr, nlevel);
		return -EINVAL;
	}
	for (j = 0; j < ndiv; j++) {
		ret = sram_u16(s, fvmap + omem + 2 * (1 + j), &member);
		if (ret)
			return ret;
		if (member != c->div_off[j]) {
			dev_err(dev, "%s: fvmap divider %u at %#x\n",
				c->name, j, member);
			return -EINVAL;
		}
	}

	for (i = 0; i < nlv; i++) {
		struct e9810_level *l = &c->levels[n];
		u32 rate, uv;
		u8 pll_lv;

		ret = sram_u32(s, fvmap + orv + 8 * i, &rate) ?:
		      sram_u32(s, fvmap + orv + 8 * i + 4, &uv) ?:
		      sram_u8(s, fvmap + otab + i * nmem, &pll_lv);
		if (ret)
			return ret;
		if (pll_lv >= nlv)
			return -EINVAL;
		ret = sram_u32(s, pll + 8 + 4 * pll_lv, &w);
		if (ret)
			return ret;
		for (j = 0; j < ndiv; j++) {
			ret = sram_u8(s, fvmap + otab + i * nmem + 1 + j,
				      &l->div[j]);
			if (ret)
				return ret;
			if (l->div[j] > DIV_RATIO_MASK)
				return -EINVAL;
		}
		if (rate < c->min_khz || rate > c->max_khz)
			continue;
		/* the PLL's own rate is the level's, within 1 MHz */
		if (abs((int)e9810_pms_khz(w & PLL_CON0_PMS_MASK) - (int)rate) > 1000 ||
		    uv < 500000 || uv > 1150000) {
			dev_err(dev, "%s: fvmap level %u kHz: pms %08x, %u uV\n",
				c->name, rate, w, uv);
			return -EINVAL;
		}
		l->khz = rate;
		l->uv = uv;
		l->vsel = BUCK_SEL(uv);
		l->pms = w & PLL_CON0_PMS_MASK;
		n++;
	}
	if (!n)
		return -ENOENT;
	c->nlevels = n;
	return 0;
}

static bool e9810_cluster_present(struct e9810_cluster *c)
{
	unsigned int cpu;

	for_each_possible_cpu(cpu)
		if (e9810_cluster_of(cpu) == c)
			return true;
	return false;
}

static int e9810_cpufreq_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct e9810_sram sram;
	struct resource *res;
	u32 dvfs;
	unsigned int i, j;
	int ret;

	/* the rails go through the APM firmware */
	if (!s9p_acpm_is_ready())
		return -EPROBE_DEFER;

	/* shared with s9p-acpm, which maps the SRAM too: not claimed */
	res = platform_get_resource(pdev, IORESOURCE_MEM, 2);
	if (!res || res->start < APM_SRAM_BASE)
		return -EINVAL;
	sram.base = devm_ioremap(dev, res->start, resource_size(res));
	if (!sram.base)
		return -ENOMEM;
	sram.start = res->start - APM_SRAM_BASE;
	sram.size = resource_size(res);
	ret = e9810_find_dvfs(dev, &sram, &dvfs);
	if (ret)
		return dev_err_probe(dev, ret, "no APM DVFS plugin\n");

	for (i = 0; i < ARRAY_SIZE(e9810_clusters); i++) {
		struct e9810_cluster *c = &e9810_clusters[i];
		u32 pms;
		u8 vsel = 0;

		/*
		 * A cluster whose cores are not brought up (nr_cpus=) may be
		 * powered off: its CMU is left alone.
		 */
		if (!e9810_cluster_present(c)) {
			dev_info(dev, "%s cluster not in use\n", c->name);
			continue;
		}
		ret = e9810_read_fvmap(dev, &sram, dvfs + APM_FVMAP_OFFSET, c);
		if (ret)
			return dev_err_probe(dev, ret,
					     "%s: no frequency-voltage map\n",
					     c->name);
		c->cmu = devm_platform_ioremap_resource(pdev, i);
		if (IS_ERR(c->cmu))
			return PTR_ERR(c->cmu);
		c->table = devm_kcalloc(dev, c->nlevels + 1, sizeof(*c->table),
					GFP_KERNEL);
		if (!c->table)
			return -ENOMEM;

		pms = readl_relaxed(c->cmu + c->pll_con0) & PLL_CON0_PMS_MASK;
		c->cur = -1;
		for (j = 0; j < c->nlevels; j++) {
			c->table[j].frequency = c->levels[j].khz;
			c->table[j].driver_data = j;
			if (e9810_pms_khz(c->levels[j].pms) == e9810_pms_khz(pms))
				c->cur = j;
		}
		c->table[j].frequency = CPUFREQ_TABLE_END;

		s9p_acpm_pmic_read(c->buck_reg, &vsel);
		dev_info(dev, "%s cluster at %u kHz, rail %u uV; this chip's APM table: %u levels, %u-%u kHz at %u-%u uV\n",
			 c->name, e9810_current_khz(c), BUCK_UV(vsel),
			 c->nlevels, c->levels[c->nlevels - 1].khz,
			 c->levels[0].khz, c->levels[c->nlevels - 1].uv,
			 c->levels[0].uv);
	}

	return cpufreq_register_driver(&e9810_cpufreq_driver);
}

static void e9810_cpufreq_remove(struct platform_device *pdev)
{
	m3_limit_stop();
	cpufreq_unregister_driver(&e9810_cpufreq_driver);
}

static const struct of_device_id e9810_cpufreq_of_match[] = {
	{ .compatible = "samsung,exynos9810-cpufreq" },
	{ }
};
MODULE_DEVICE_TABLE(of, e9810_cpufreq_of_match);

static struct platform_driver e9810_cpufreq_platdrv = {
	.probe = e9810_cpufreq_probe,
	.remove = e9810_cpufreq_remove,
	.driver = {
		.name = "exynos9810-cpufreq",
		.of_match_table = e9810_cpufreq_of_match,
	},
};
module_platform_driver(e9810_cpufreq_platdrv);

MODULE_DESCRIPTION("Exynos 9810 CPU clusters: this chip's APM frequency-voltage map, PLL relock and S2MPS18 rails");
MODULE_LICENSE("GPL");
