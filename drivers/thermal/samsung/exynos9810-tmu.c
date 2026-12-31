// SPDX-License-Identifier: GPL-2.0-only
/*
 * Exynos 9810 temperature sensors (Galaxy S9 bring-up)
 *
 * The bootloader leaves both TMU blocks running and calibrated, as the
 * vendor kernel finds them, and this driver only reads them: it never writes
 * a register, so the firmware's own hardware trip (115 C) stays as it set it
 * (but for the sleep_off parameter: stock's switch-off around system sleep).
 * Register facts from the Galaxy S9+ mainline port (SheroAbi,
 * galaxy-s9plus-mainline-linux, s9p-cpufreq.c, GPL-2.0), which reads the
 * same blocks directly:
 *
 *  - TRIMINFO(s) at s * 4: two-point calibration, e1 = [8:0] is the code at
 *    25 C, e2 = [17:9] the code at 85 C;
 *  - CURRENT_TEMP0_1 at 0x40 holds sensors 0-1, CURRENT_TEMP2_4 at 0x44
 *    sensors 2-4, CURRENT_TEMP5_7 at 0x48 sensors 5-7, nine bits each.
 *
 * A zone's sensor cell is a mask of the block's sensors, as the stock DT's
 * "sensors" property: 0x5e (1, 2, 3, 4, 6) is the M3 cluster and 0x20 (5) the
 * A55 cluster in the CPU block, 0x02 the GPU in the G3D block. A zone reads
 * the hottest of its sensors, each held to 10..125 C as stock's does.
 *
 * Stock has the APM read the sensors (its TMU plugin, exynos9810_acpm_tmu.fw:
 * the zone table at 0xe368), and reads the M3 zone in its "balance" mode: the
 * four cores' sensors (1-4, mask 0x1e) less 20 C, sensor 6 as it reads, the
 * hottest of those. The same read also reports the cores' sensors themselves
 * to the vendor kernel, which holds the M3s at the ECT's limited_frequency
 * (2496 MHz) while one of them reads above 89 C, until all four are at 85 C
 * or below, and takes the four M3 cores offline at a zone temperature of
 * 96 C until it is below 91 C (exynos_tmu.c, hotplug_enable, from the ECT's
 * PIDTM block). A zone node with samsung,balance-sensors does all of that
 * here, except that an M3 core taken offline does not come back (stock
 * powers it up through the PMU first), so the cluster is held at a low
 * frequency instead; its power_allocator constants come from the same
 * PIDTM block.
 */

#include <linux/cpufreq.h>
#include <linux/cpumask.h>
#include <linux/err.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_qos.h>
#include <linux/thermal.h>

#include "../thermal_core.h"
#include "../thermal_hwmon.h"

#define TMU_SENSORS		8
#define TMU_CURRENT_TEMP(s)	((s) < 2 ? 0x40 : (s) < 5 ? 0x44 : 0x48)
#define TMU_CURRENT_SHIFT(s)	(9 * ((s) < 2 ? (s) : (s) < 5 ? (s) - 2 : (s) - 5))
#define TMU_CODE_MASK		0x1ff

/*
 * Stock's suspend (exynos_tmu.c, exynos_tmu_suspend -> exynos_tmu_control
 * off -> tmu_core_disable + tmu_irqs_disable): each TMU block's CONTROL
 * loses THERM_TRIP_EN and CORE_EN, and each of the block's sensors gets
 * INTEN 0, before the system sleeps; stock's resume programs the block anew.
 * This driver keeps the bootloader's set-up instead, so it saves those words
 * and puts them back at resume. Off unless sleep_off is set.
 */
#define TMU_CONTROL		0x20
#define TMU_CORE_EN		BIT(0)
#define TMU_THERM_TRIP_EN	BIT(12)
#define TMU_INTEN(s)		((s) < 5 ? 0x110 + 0x10 * (s) : 0x310 + 0x10 * ((s) - 5))

static bool sleep_off;
module_param(sleep_off, bool, 0644);
MODULE_PARM_DESC(sleep_off,
		 "at system suspend, switch each TMU block off as stock does (CORE_EN, THERM_TRIP_EN, INTEN), and back at resume (default: no)");

static unsigned int sleep_offs;
module_param(sleep_offs, uint, 0444);
MODULE_PARM_DESC(sleep_offs, "TMU blocks switched off for a system suspend so far");

struct exynos9810_tmu_block {
	void __iomem *base;
	u32 sleep_sensors;	/* stock's sensors of this block (all its DT nodes) */
	struct exynos9810_tmu_zone *m3_zone;
	bool saved;
	u32 control;
	u32 inten[TMU_SENSORS];
};

/* a sensor that is off or uncalibrated reads nonsense */
#define TMU_MIN_MC		(-20000)
#define TMU_MAX_MC		150000
/* stock's plugin holds each sensor to 10..125 C */
#define TMU_FLOOR_MC		10000
#define TMU_CEIL_MC		125000
/* power_allocator's fixed point (drivers/thermal/gov_power_allocator.c) */
#define TMU_IPA_FRAC_BITS	10

struct exynos9810_tmu_zone {
	struct device *dev;
	struct exynos9810_tmu_block *block;
	void __iomem *base;
	unsigned long mask;
	/* stock's balance mode: these sensors less the offset */
	unsigned long balance_mask;
	int balance_mc;
	/* the M3s at limit_khz from a core above limit_on until all below limit_off */
	int limit_on, limit_off;
	unsigned int limit_khz;
	bool limit_wanted;
	/* stock's hotplug: the M3s at hp_khz from a zone temperature of hp_out until below hp_in */
	int hp_out, hp_in;
	unsigned int hp_khz;
	bool hp_wanted;
	bool reqs_added;
	struct freq_qos_request limit_req, hp_req;
	unsigned int limits, hotplugs;
	struct cpumask cpus;
	int core_mc, zone_mc;
};

static int exynos9810_tmu_sensor(void __iomem *base, unsigned int s, int *mc)
{
	u32 trim = readl_relaxed(base + s * 4);
	int e1 = trim & TMU_CODE_MASK, e2 = (trim >> 9) & TMU_CODE_MASK;
	int code = (readl_relaxed(base + TMU_CURRENT_TEMP(s)) >>
		    TMU_CURRENT_SHIFT(s)) & TMU_CODE_MASK;
	int t;

	if (e2 <= e1)
		return -EINVAL;
	t = (code - e1) * 60000 / (e2 - e1) + 25000;
	if (t < TMU_MIN_MC || t > TMU_MAX_MC)
		return -EINVAL;
	*mc = t;
	return 0;
}

/* the M3s' limits, applied from the zone's own reading */
static void exynos9810_tmu_limits(struct exynos9810_tmu_zone *z)
{
	struct cpufreq_policy *policy;

	if (!z->reqs_added) {
		policy = cpufreq_cpu_get(cpumask_first(&z->cpus));
		if (!policy)
			return;		/* cpufreq not up yet: the next reading */
		if (freq_qos_add_request(&policy->constraints, &z->limit_req,
					 FREQ_QOS_MAX,
					 FREQ_QOS_MAX_DEFAULT_VALUE) >= 0) {
			if (freq_qos_add_request(&policy->constraints, &z->hp_req,
						 FREQ_QOS_MAX,
						 FREQ_QOS_MAX_DEFAULT_VALUE) >= 0)
				z->reqs_added = true;
			else
				freq_qos_remove_request(&z->limit_req);
		}
		cpufreq_cpu_put(policy);
		if (!z->reqs_added)
			return;
	}
	freq_qos_update_request(&z->limit_req, z->limit_wanted ?
				z->limit_khz : FREQ_QOS_MAX_DEFAULT_VALUE);
	freq_qos_update_request(&z->hp_req, z->hp_wanted ?
				z->hp_khz : FREQ_QOS_MAX_DEFAULT_VALUE);
}

static int exynos9810_tmu_get_temp(struct thermal_zone_device *tz, int *temp)
{
	struct exynos9810_tmu_zone *z = thermal_zone_device_priv(tz);
	int best = INT_MIN, core = INT_MIN, t;
	bool changed = false;
	unsigned int s;

	for_each_set_bit(s, &z->mask, TMU_SENSORS) {
		if (exynos9810_tmu_sensor(z->base, s, &t))
			continue;
		t = clamp(t, TMU_FLOOR_MC, TMU_CEIL_MC);
		if (z->balance_mask & BIT(s)) {
			core = max(core, t);
			t = t > z->balance_mc ? t - z->balance_mc : 0;
		}
		best = max(best, t);
	}
	if (best == INT_MIN)
		return -EAGAIN;
	*temp = best;
	WRITE_ONCE(z->zone_mc, best);
	WRITE_ONCE(z->core_mc, core);

	if (cpumask_empty(&z->cpus))
		return 0;
	if (z->limit_khz && core != INT_MIN) {
		bool want = z->limit_wanted ? core >= z->limit_off :
					      core >= z->limit_on;

		if (want != z->limit_wanted) {
			z->limit_wanted = want;
			if (want)
				z->limits++;
			changed = true;
		}
	}
	if (z->hp_khz) {
		bool want = z->hp_wanted ? best >= z->hp_in : best >= z->hp_out;

		if (want != z->hp_wanted) {
			z->hp_wanted = want;
			if (want)
				z->hotplugs++;
			changed = true;
		}
	}
	if (changed || ((z->limit_wanted || z->hp_wanted) && !z->reqs_added))
		exynos9810_tmu_limits(z);
	return 0;
}

static const struct thermal_zone_device_ops exynos9810_tmu_ops = {
	.get_temp = exynos9810_tmu_get_temp,
};

/* every sensor of the block, in mC ("-" for one that reads nonsense) */
static ssize_t all_temp_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	struct exynos9810_tmu_block *blk = dev_get_drvdata(dev);
	void __iomem *base = blk->base;
	unsigned int s;
	int len = 0, t;

	for (s = 0; s < TMU_SENSORS; s++) {
		if (exynos9810_tmu_sensor(base, s, &t))
			len += sysfs_emit_at(buf, len, "- ");
		else
			len += sysfs_emit_at(buf, len, "%d ", t);
	}
	buf[len - 1] = '\n';
	return len;
}
static DEVICE_ATTR_RO(all_temp);

/* the M3 zone's state, for the bring-up's tests */
static ssize_t m3_state_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	struct exynos9810_tmu_block *blk = dev_get_drvdata(dev);
	struct exynos9810_tmu_zone *z = READ_ONCE(blk->m3_zone);

	if (!z)
		return -ENODEV;
	return sysfs_emit(buf, "zone %d core %d limit %u (%u) hotplug %u (%u) qos %d\n",
			  READ_ONCE(z->zone_mc), READ_ONCE(z->core_mc),
			  READ_ONCE(z->limit_wanted), READ_ONCE(z->limits),
			  READ_ONCE(z->hp_wanted), READ_ONCE(z->hotplugs),
			  READ_ONCE(z->reqs_added));
}
static DEVICE_ATTR_RO(m3_state);

static struct attribute *exynos9810_tmu_attrs[] = {
	&dev_attr_all_temp.attr,
	&dev_attr_m3_state.attr,
	NULL,
};

static const struct attribute_group exynos9810_tmu_group = {
	.attrs = exynos9810_tmu_attrs,
};

static void exynos9810_tmu_zone_release(void *data)
{
	struct exynos9810_tmu_zone *z = data;

	if (z->block && READ_ONCE(z->block->m3_zone) == z)
		WRITE_ONCE(z->block->m3_zone, NULL);

	if (z->reqs_added) {
		freq_qos_remove_request(&z->hp_req);
		freq_qos_remove_request(&z->limit_req);
	}
}

/* stock's balance zone (see the top of the file) */
static int exynos9810_tmu_zone_setup(struct device *dev,
				     struct device_node *np,
				     struct exynos9810_tmu_block *blk,
				     struct exynos9810_tmu_zone *z)
{
	u32 v[3];
	int i, n;

	if (!of_find_property(np, "samsung,balance-sensors", NULL))
		return 0;
	if (of_property_read_u32(np, "samsung,balance-sensors", v))
		return -EINVAL;
	if (!v[0] || (v[0] & ~z->mask))
		return -EINVAL;
	z->balance_mask = v[0];
	if (of_property_read_u32(np, "samsung,balance-offset", v) ||
	    v[0] > INT_MAX)
		return -EINVAL;
	z->balance_mc = v[0];

	n = of_count_phandle_with_args(np, "samsung,cpus", NULL);
	if (n <= 0)
		return n ? n : -EINVAL;
	for (i = 0; i < n; i++) {
		struct device_node *cpu_np = of_parse_phandle(np, "samsung,cpus", i);
		int cpu;

		if (!cpu_np)
			return -EINVAL;
		cpu = of_cpu_node_to_id(cpu_np);
		of_node_put(cpu_np);
		if (cpu < 0)
			return cpu;
		if (cpu >= nr_cpu_ids || !cpu_possible(cpu))
			return -EINVAL;
		cpumask_set_cpu(cpu, &z->cpus);
	}
	if (cpumask_empty(&z->cpus))
		return -EINVAL;
	if (of_find_property(np, "samsung,core-limit", NULL)) {
		if (of_property_read_u32_array(np, "samsung,core-limit", v, 3) ||
		    v[0] > INT_MAX || v[1] > INT_MAX || v[1] > v[0] ||
		    !v[2] || v[2] > INT_MAX)
			return -EINVAL;
		z->limit_on = v[0];
		z->limit_off = v[1];
		z->limit_khz = v[2];
	}
	if (of_find_property(np, "samsung,hotplug", NULL)) {
		if (of_property_read_u32_array(np, "samsung,hotplug", v, 3) ||
		    v[0] > INT_MAX || v[1] > INT_MAX || v[1] > v[0] ||
		    !v[2] || v[2] > INT_MAX)
			return -EINVAL;
		z->hp_out = v[0];
		z->hp_in = v[1];
		z->hp_khz = v[2];
	}
	z->block = blk;
	n = devm_add_action(dev, exynos9810_tmu_zone_release, z);
	if (n)
		return n;

	WRITE_ONCE(blk->m3_zone, z);
	return 0;
}

/*
 * power_allocator with stock's constants (the ECT's PIDTM block), in stock's
 * units: Samsung's governor takes the error in whole degrees and keeps the
 * integral term between -sustainable_power and i_max, restarting it at i_max.
 * Given in whole degrees, they are kept when the governor binds (also again,
 * after a policy change through sysfs).
 */
static int exynos9810_tmu_ipa(struct device *dev, struct device_node *np,
			      struct thermal_zone_device *tzd)
{
	u32 v[5];
	int ret;

	if (!of_find_property(np, "samsung,ipa", NULL))
		return 0;
	if (of_property_read_u32_array(np, "samsung,ipa", v, 5) ||
	    !tzd->tzp || v[0] > (INT_MAX >> TMU_IPA_FRAC_BITS) ||
	    v[1] > (INT_MAX >> TMU_IPA_FRAC_BITS) ||
	    v[2] > (INT_MAX >> TMU_IPA_FRAC_BITS) ||
	    v[3] > INT_MAX || v[4] > INT_MAX)
		return -EINVAL;

	tzd->tzp->pid_err_div = 1000;
	tzd->tzp->k_po = v[0] << TMU_IPA_FRAC_BITS;
	tzd->tzp->k_pu = v[1] << TMU_IPA_FRAC_BITS;
	tzd->tzp->k_i = v[2] << TMU_IPA_FRAC_BITS;
	tzd->tzp->integral_cutoff = v[3];
	tzd->tzp->integral_max = v[4];
	ret = thermal_zone_device_set_policy(tzd, "power_allocator");
	if (ret)
		dev_warn(dev, "%pOFn: no power_allocator (%d)\n", np, ret);

	return 0;
}

static int exynos9810_tmu_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *zones, *child;
	struct exynos9810_tmu_block *blk;
	void __iomem *base;
	int n = 0, ret;

	base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(base))
		return PTR_ERR(base);
	blk = devm_kzalloc(dev, sizeof(*blk), GFP_KERNEL);
	if (!blk)
		return -ENOMEM;
	blk->base = base;
	/* stock's DT: the sensors of every TMU node on this block */
	if (of_property_read_u32(dev->of_node, "samsung,sleep-sensors",
				 &blk->sleep_sensors) ||
	    blk->sleep_sensors >= BIT(TMU_SENSORS))
		blk->sleep_sensors = 0;
	platform_set_drvdata(pdev, blk);

	zones = of_find_node_by_path("/thermal-zones");
	if (!zones)
		return -ENODEV;

	/* one zone for each thermal-sensors entry that points here */
	for_each_available_child_of_node(zones, child) {
		struct exynos9810_tmu_zone *z;
		struct thermal_zone_device *tzd;
		struct of_phandle_args args;

		if (of_parse_phandle_with_args(child, "thermal-sensors",
					       "#thermal-sensor-cells", 0, &args))
			continue;
		if (args.np != dev->of_node || args.args_count != 1) {
			of_node_put(args.np);
			continue;
		}
		of_node_put(args.np);
		if (!args.args[0] || args.args[0] >= BIT(TMU_SENSORS)) {
			dev_warn(dev, "%pOFn: bad sensor mask %#x\n", child,
				 args.args[0]);
			continue;
		}

		z = devm_kzalloc(dev, sizeof(*z), GFP_KERNEL);
		if (!z) {
			of_node_put(child);
			of_node_put(zones);
			return -ENOMEM;
		}
		z->dev = dev;
		z->block = blk;
		z->base = base;
		z->mask = args.args[0];
		ret = exynos9810_tmu_zone_setup(dev, child, blk, z);
		if (ret) {
			ret = dev_err_probe(dev, ret, "%pOFn: bad balance\n", child);
			of_node_put(child);
			of_node_put(zones);
			return ret;
		}

		tzd = devm_thermal_of_zone_register(dev, args.args[0], z,
						    &exynos9810_tmu_ops);
		if (IS_ERR(tzd)) {
			ret = dev_err_probe(dev, PTR_ERR(tzd), "%pOFn: no zone\n", child);
			of_node_put(child);
			of_node_put(zones);
			return ret;
		}
		ret = exynos9810_tmu_ipa(dev, child, tzd);
		if (ret) {
			ret = dev_err_probe(dev, ret, "%pOFn: invalid samsung,ipa\n",
					    child);
			of_node_put(child);
			of_node_put(zones);
			return ret;
		}
		devm_thermal_add_hwmon_sysfs(dev, tzd);
		n++;
	}
	of_node_put(zones);

	if (!n)
		return -ENODEV;

	/* Register last: removal drains sysfs readers before freeing zones. */
	ret = devm_device_add_group(dev, &exynos9810_tmu_group);
	if (ret)
		return ret;

	return 0;
}

static int exynos9810_tmu_suspend(struct device *dev)
{
	struct exynos9810_tmu_block *blk = dev_get_drvdata(dev);
	unsigned long sensors = blk->sleep_sensors;
	unsigned int s;

	blk->saved = false;
	if (!sleep_off || !sensors)
		return 0;

	/* tmu_core_disable, then tmu_irqs_disable, as stock */
	blk->control = readl(blk->base + TMU_CONTROL);
	for_each_set_bit(s, &sensors, TMU_SENSORS)
		blk->inten[s] = readl(blk->base + TMU_INTEN(s));
	writel(blk->control & ~(TMU_THERM_TRIP_EN | TMU_CORE_EN),
	       blk->base + TMU_CONTROL);
	for_each_set_bit(s, &sensors, TMU_SENSORS)
		writel(0, blk->base + TMU_INTEN(s));
	blk->saved = true;
	sleep_offs++;
	dev_info(dev, "sleep: TMU off as stock (control %08x -> %08x, inten of %#lx: %08x %08x %08x %08x %08x %08x %08x %08x)\n",
		 blk->control, readl(blk->base + TMU_CONTROL), sensors,
		 blk->inten[0], blk->inten[1], blk->inten[2], blk->inten[3],
		 blk->inten[4], blk->inten[5], blk->inten[6], blk->inten[7]);
	return 0;
}

static int exynos9810_tmu_resume(struct device *dev)
{
	struct exynos9810_tmu_block *blk = dev_get_drvdata(dev);
	unsigned long sensors = blk->sleep_sensors;
	unsigned int s;

	if (!blk->saved)
		return 0;
	/* the bootloader's set-up back: the core first, then its interrupts */
	writel(blk->control, blk->base + TMU_CONTROL);
	for_each_set_bit(s, &sensors, TMU_SENSORS)
		writel(blk->inten[s], blk->base + TMU_INTEN(s));
	blk->saved = false;
	dev_info(dev, "sleep: TMU back (control %08x)\n",
		 readl(blk->base + TMU_CONTROL));
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(exynos9810_tmu_pm_ops, exynos9810_tmu_suspend,
				exynos9810_tmu_resume);

static const struct of_device_id exynos9810_tmu_of_match[] = {
	{ .compatible = "samsung,exynos9810-tmu" },
	{ }
};
MODULE_DEVICE_TABLE(of, exynos9810_tmu_of_match);

static struct platform_driver exynos9810_tmu_driver = {
	.probe = exynos9810_tmu_probe,
	.driver = {
		.name = "exynos9810-tmu",
		.of_match_table = exynos9810_tmu_of_match,
		.pm = pm_sleep_ptr(&exynos9810_tmu_pm_ops),
	},
};
module_platform_driver(exynos9810_tmu_driver);

MODULE_DESCRIPTION("Exynos 9810 temperature sensors, read as the bootloader left them");
MODULE_LICENSE("GPL");
