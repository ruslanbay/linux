// SPDX-License-Identifier: GPL-2.0-only
/*
 * Exynos 9810: the PMU's CPUCL1 (Mongoose M3 cluster) settings before its
 * cores are first started
 *
 * S-Boot leaves the M3 cluster's non-CPU power register and the cluster's
 * memory power options at their cold-boot values. With them, PSCI CPU_ON of
 * an M3 core returns success but the core never reaches the kernel. Samsung's
 * kernel sets them early, before SMP (pmucal_lpm_init, the CPUCL1 entries
 * of cal_if_init -> pmucal_system_init); the Galaxy S9+ mainline port
 * (SheroAbi, galaxy-s9plus-mainline-linux, GPL-2.0) found the same six
 * writes needed and sufficient. They are made once here, before smp_init
 * starts the secondary cores, and only when an M3 core is to be started.
 *
 * The M3 cores have to come up in that first SMP bring-up: started later,
 * by hotplug, they do not, and userspace would also have already chosen its
 * code paths by the A55's features, which the M3 lacks.
 */

#include <linux/bits.h>
#include <linux/cpumask.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/of.h>
#include <linux/printk.h>
#include <asm/smp.h>
#include <asm/smp_plat.h>

#define EXYNOS9810_PMU_BASE	0x14060000
#define EXYNOS9810_PMU_SIZE	0x4000
#define CPUCL1_MPIDR		0x100

static const struct {
	u32 offset, mask, value;
} exynos9810_cpucl1_defaults[] __initconst = {
	/* CPU_QCH_CLUSTER1_NONCPU_SYS_PWR_REG */
	{ 0x1088, 0xff000000, 0x8d000000 },
	/* MEMORY_CLUSTER1_CPU0..3_OPTION, MEMORY_CLUSTER1_NONCPU_OPTION */
	{ 0x2114, 0x3, 0x2 },
	{ 0x2180, 0x3, 0x2 },
	{ 0x21ec, 0x3, 0x2 },
	{ 0x2258, 0x3, 0x2 },
	{ 0x2384, 0x3, 0x2 },
};

static int __init exynos9810_cpucl1_init(void)
{
	void __iomem *pmu;
	unsigned int cpu, i;
	bool m3 = false;

	if (!of_machine_is_compatible("samsung,exynos9810"))
		return 0;

	for_each_possible_cpu(cpu)
		if ((cpu_logical_map(cpu) & ~0xffULL) == CPUCL1_MPIDR)
			m3 = true;
	if (!m3)
		return 0;

	pmu = ioremap(EXYNOS9810_PMU_BASE, EXYNOS9810_PMU_SIZE);
	if (!pmu)
		return -ENOMEM;

	for (i = 0; i < ARRAY_SIZE(exynos9810_cpucl1_defaults); i++) {
		u32 off = exynos9810_cpucl1_defaults[i].offset;
		u32 mask = exynos9810_cpucl1_defaults[i].mask;
		u32 before = readl(pmu + off), after;

		writel((before & ~mask) | exynos9810_cpucl1_defaults[i].value,
		       pmu + off);
		after = readl(pmu + off);
		pr_info("exynos9810-cpucl1: PMU %04x %08x -> %08x\n",
			off, before, after);
	}
	dsb(sy);
	iounmap(pmu);
	return 0;
}
/* before the secondary cores start (smp_init runs after the early initcalls) */
early_initcall(exynos9810_cpucl1_init);
