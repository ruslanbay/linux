// SPDX-License-Identifier: GPL-2.0-only
/*
 * Exynos 9810 CPU power-down handshake for CPU hotplug
 *
 * PSCI CPU_OFF alone leaves an Exynos 9810 core powered, parked in the
 * firmware's last WFI, and CPU_ON then never brings it back ("failed to come
 * online"). The power-down is done by the SoC's flexible PMU (run by the APM)
 * when the core has asked for it first: Samsung's kernel writes the power-mode
 * hint in the core's CPU_INFORM register and arms the core's group 2 line in
 * the PMU interrupt generator, which wakes it again, and undoes both once the
 * core is back (exynos-powermode.c: exynos_hotplug_out_callback and
 * exynos_hotplug_in_callback; cal-if: pmucal_cpu_disable/enable, the coreNN_off
 * and coreNN_on lists of flexpmu_cal_cpu_exynos9810.h, and
 * pmucal_cpuinform_list of flexpmu_cal_powermode_exynos9810.h). The sequences
 * here are those lists, step by step, as stock's pmucal_rae applies them
 * (masked read-modify-writes; the pending clear only when the bit is pending).
 *
 * As on the Exynos 990 (exynos990-cpupm.c), it is done on the core itself and
 * at the edges: once armed, the core is powered down at its next WFI, so the
 * arming is the last step before CPU_OFF, with interrupts off, and the undoing
 * one of the first on the way up, before the core first idles.
 *
 * The PMU numbers the cores cluster * 4 + core, the Cortex-A55 cluster first
 * (stock's linear_phycpu(): the A55s report a multithreading-style MPIDR). The
 * line of core n is bit n + 4 for the A55s and bit n - 4 for the M3s.
 *
 * The last core of a cluster stays online: with it, the PMU would power the
 * whole cluster down, which stock prepares with its cluster sequence (the APM
 * mailbox request and, for the M3s, their reset control). That is for system
 * suspend and is not done here.
 */

#include <linux/bits.h>
#include <linux/cpu.h>
#include <linux/cpuhotplug.h>
#include <linux/cpumask.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/moduleparam.h>
#include <linux/of.h>
#include <linux/printk.h>
#include <asm/arch_timer.h>
#include <linux/spinlock.h>
#include <asm/cputype.h>
#include <asm/smp_plat.h>

#define EXYNOS9810_PMU_BASE		0x14060000
#define EXYNOS9810_PMU_SIZE		0x8000
#define PMU_CPU_INFORM(n)		(0x0860 + 4 * (n))
#define PMU_EVENT_INTERRUPT_ENABLE_GRP2	0x7f08

#define EXYNOS9810_INTR_GEN_BASE	0x14070000
#define EXYNOS9810_INTR_GEN_SIZE	0x1000
#define GRP1_INTR_BID_PEND		0x0108
#define GRP1_INTR_BID_CLEAR		0x010c
#define GRP2_INTR_BID_ENABLE		0x0200
#define GRP2_INTR_BID_PEND		0x0208
#define GRP2_INTR_BID_CLEAR		0x020c

/*
 * The APM mailbox (also used by s9p-acpm, which touches only INTGR0, INTCR1
 * and INTSR1): flexpmu_cal_cpu_exynos9810.h's clusterN_off sets bit 24 of
 * MAILBOX_APM2AP (INTMR0) once a cluster's last core goes, so that the APM
 * powers the cluster down with it, and clusterN_on clears it again.
 */
#define EXYNOS9810_APM_MBOX_BASE	0x14100000
#define EXYNOS9810_APM_MBOX_SIZE	0x1000
#define MAILBOX_APM2AP			0x0010
#define MAILBOX_CLUSTER_DOWN		BIT(24)

/* flexpmu_cal_define_exynos9810.h */
#define CPU_INFORM_CLEAR		0
#define CPU_INFORM_C2			1
#define CPU_INFORM_CPD			2

static void __iomem *pmu;
static void __iomem *intr_gen;
static void __iomem *apm_mbox;
static DEFINE_RAW_SPINLOCK(exynos9810_cpupm_lock);
static int exynos9810_cpupm_online_state;

/*
 * For tests only: lets the last core of a cluster go from userspace too, as
 * system suspend does, so that the cluster-down sequence can be tried awake
 * (echo 0 > cpu4..7/online, then echo 1 > cpu4/online). Root only, off.
 */
static bool cluster_down_test;
module_param(cluster_down_test, bool, 0600);
MODULE_PARM_DESC(cluster_down_test,
		 "let a cluster's last core go from userspace, its cluster with it (tests; default: no)");

/* stock's linear_phycpu() */
static unsigned int exynos9810_phycpu(unsigned int cpu)
{
	u64 mpidr = cpu_logical_map(cpu);
	unsigned int core = (mpidr & MPIDR_MT_BITMASK) ? 1 : 0;
	unsigned int cluster = core + 1;

	return (MPIDR_AFFINITY_LEVEL(mpidr, cluster) << 2) |
	       MPIDR_AFFINITY_LEVEL(mpidr, core);
}

/* pmucal_rae_write() with a mask */
static void exynos9810_rmw(void __iomem *reg, u32 mask, u32 value)
{
	writel_relaxed((readl_relaxed(reg) & ~mask) | value, reg);
}

static void exynos9810_cpu_pmu(unsigned int cpu, bool down)
{
	unsigned int n = exynos9810_phycpu(cpu);
	u32 bit = BIT((n + 4) & 7);

	if (WARN_ON_ONCE(n > 7))
		return;

	raw_spin_lock(&exynos9810_cpupm_lock);
	if (down) {
		/* pmucal_powermode_hint(cpu_inform_c2), then coreNN_off */
		writel_relaxed(CPU_INFORM_C2, pmu + PMU_CPU_INFORM(n));
		exynos9810_rmw(intr_gen + GRP2_INTR_BID_ENABLE, bit, bit);
		if (readl_relaxed(intr_gen + GRP1_INTR_BID_PEND) & bit)
			exynos9810_rmw(intr_gen + GRP1_INTR_BID_CLEAR, bit, bit);
		exynos9810_rmw(pmu + PMU_EVENT_INTERRUPT_ENABLE_GRP2, bit, bit);
	} else {
		/* pmucal_powermode_hint_clear(), then coreNN_on */
		writel_relaxed(CPU_INFORM_CLEAR, pmu + PMU_CPU_INFORM(n));
		exynos9810_rmw(intr_gen + GRP2_INTR_BID_ENABLE, bit, 0);
		if (readl_relaxed(intr_gen + GRP2_INTR_BID_PEND) & bit)
			exynos9810_rmw(intr_gen + GRP2_INTR_BID_CLEAR, bit, bit);
		exynos9810_rmw(pmu + PMU_EVENT_INTERRUPT_ENABLE_GRP2, bit, 0);
	}
	/* the PMU acts on these before the core's next WFI */
	dsb(sy);
	raw_spin_unlock(&exynos9810_cpupm_lock);
}

/* no other online core in this core's cluster, as the PMU counts them */
static bool exynos9810_cluster_empty(unsigned int cpu)
{
	unsigned int other, cluster = exynos9810_phycpu(cpu) / 4;

	for_each_online_cpu(other)
		if (other != cpu && exynos9810_phycpu(other) / 4 == cluster)
			return false;
	return true;
}

/*
 * stock's cal_cluster_enable/disable, pmucal_cpu_cluster_enable/disable():
 * going down, the hint CPD in the calling core's CPU_INFORM first, then
 * clusterN_off (the mailbox bit); coming back, the hint cleared, then
 * clusterN_on. On the cluster's last core going down, and on the first one
 * back, before it first idles.
 */
static void exynos9810_cluster_pmu(unsigned int cpu, bool down)
{
	unsigned int n = exynos9810_phycpu(cpu);

	raw_spin_lock(&exynos9810_cpupm_lock);
	writel_relaxed(down ? CPU_INFORM_CPD : CPU_INFORM_CLEAR,
		       pmu + PMU_CPU_INFORM(n));
	exynos9810_rmw(apm_mbox + MAILBOX_APM2AP, MAILBOX_CLUSTER_DOWN,
		       down ? MAILBOX_CLUSTER_DOWN : 0);
	dsb(sy);
	raw_spin_unlock(&exynos9810_cpupm_lock);
}

/* 4i12i-dbg: the arch counter when each core last asked to go down, and came up (exynos9810-pm's entry log) */
u64 exynos9810_cpupm_down_cnt[NR_CPUS];
u64 exynos9810_cpupm_up_cnt[NR_CPUS];

/* on the core, before it first idles: the cluster first, as stock's hotplug_in */
static int exynos9810_cpu_power_up(unsigned int cpu)
{
	exynos9810_cpupm_up_cnt[cpu] = __arch_counter_get_cntvct();
	if (exynos9810_cluster_empty(cpu))
		exynos9810_cluster_pmu(cpu, false);
	exynos9810_cpu_pmu(cpu, false);
	return 0;
}

/*
 * On the core, interrupts off, right before PSCI CPU_OFF: the core, then
 * its cluster if it is the last (only in system suspend, see may_go).
 */
static int exynos9810_cpu_power_down(unsigned int cpu)
{
	exynos9810_cpu_pmu(cpu, true);
	if (exynos9810_cluster_empty(cpu))
		exynos9810_cluster_pmu(cpu, true);
	exynos9810_cpupm_down_cnt[cpu] = __arch_counter_get_cntvct();
	return 0;
}

/* early on the way down, while it can still be refused (clusters as the PMU counts them) */
static int exynos9810_cpu_may_go(unsigned int cpu)
{
	/*
	 * System suspend takes every secondary core down, and a cluster's
	 * last one powers its cluster down with it (stock's cluster sequence
	 * in power_down); from userspace the last one stays.
	 */
	if (cpuhp_tasks_frozen || READ_ONCE(cluster_down_test) ||
	    !exynos9810_cluster_empty(cpu))
		return 0;
	pr_info("exynos9810-cpupm: CPU%u is the last of its cluster and stays\n",
		cpu);
	return -EBUSY;
}

/* the refusal is only for hotplug from userspace, so it is set up last */
static int __init exynos9810_cpupm_late(void)
{
	int ret;

	if (!pmu)
		return 0;
	ret = cpuhp_setup_state_nocalls(CPUHP_AP_ONLINE_DYN,
					"soc/exynos9810:cluster", NULL,
					exynos9810_cpu_may_go);
	if (ret < 0) {
		pr_err("exynos9810-cpupm: %d, CPU hotplug is off\n", ret);
		cpuhp_remove_state_nocalls(CPUHP_AP_EXYNOS_CPU_POWER_DOWN);
		cpuhp_remove_state_nocalls(CPUHP_AP_EXYNOS_CPU_POWER_UP);
		return ret;
	}
	exynos9810_cpupm_online_state = ret;
	pr_info("exynos9810-cpupm: cores can be taken offline and brought back\n");
	return 0;
}
late_initcall(exynos9810_cpupm_late);

static int __init exynos9810_cpupm_init(void)
{
	int ret;

	if (!of_machine_is_compatible("samsung,exynos9810"))
		return 0;

	pmu = ioremap(EXYNOS9810_PMU_BASE, EXYNOS9810_PMU_SIZE);
	intr_gen = ioremap(EXYNOS9810_INTR_GEN_BASE, EXYNOS9810_INTR_GEN_SIZE);
	apm_mbox = ioremap(EXYNOS9810_APM_MBOX_BASE, EXYNOS9810_APM_MBOX_SIZE);
	if (!pmu || !intr_gen || !apm_mbox) {
		ret = -ENOMEM;
		goto unmap;
	}

	ret = cpuhp_setup_state_nocalls(CPUHP_AP_EXYNOS_CPU_POWER_UP,
					"soc/exynos9810:power-up",
					exynos9810_cpu_power_up, NULL);
	if (ret)
		goto unmap;

	ret = cpuhp_setup_state_nocalls(CPUHP_AP_EXYNOS_CPU_POWER_DOWN,
					"soc/exynos9810:power-down",
					NULL, exynos9810_cpu_power_down);
	if (ret) {
		cpuhp_remove_state_nocalls(CPUHP_AP_EXYNOS_CPU_POWER_UP);
		goto unmap;
	}
	return 0;

unmap:
	if (apm_mbox)
		iounmap(apm_mbox);
	if (intr_gen)
		iounmap(intr_gen);
	if (pmu)
		iounmap(pmu);
	pmu = NULL;
	intr_gen = NULL;
	apm_mbox = NULL;
	pr_err("exynos9810-cpupm: %d, CPUs can not come back once off\n", ret);
	return ret;
}
/* before the secondary cores start (smp_init runs after the early initcalls) */
early_initcall(exynos9810_cpupm_init);
