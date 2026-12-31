// SPDX-License-Identifier: GPL-2.0

#include <linux/arm-smccc.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>

#define MFC_CONFIGURATION	0x0
#define MFC_STATUS		0x4
#define MFC_LOCAL_PWR_CFG	0xf

#define MEMORY_MFC_OPTION_MASK	0x3
#define MEMORY_MFC_OPTION_LPM	0x2

#define PLL_CON0_MUX_CLKCMU_MFC_BUS_USER	0x0100
#define PLL_CON0_MUX_CLKCMU_MFC_WFD_USER	0x0120
#define  PLL_CON0_MUX_SEL			BIT(4)
#define  PLL_CON0_MUX_BUSY			BIT(7)
#define MFC_CMU_MFC_CONTROLLER_OPTION		0x0800
#define  CONTROLLER_OPTION_SAVED		(0x3 << 28)
#define CLK_CON_DIV_DIV_CLK_MFC_BUSP		0x1804
#define QCH_CON_BTM_MFCD0_QCH			0x300c
#define QCH_CON_MFC_QCH				0x302c
#define QCH_CON_SYSMMU_MFCD0_QCH		0x3050
#define QCH_CON_SYSMMU_MFCD1_QCH		0x3054
#define QCH_CON_WFD_QCH				0x305c

#define SYSREG_BUS_COMPONENT_DRCG_EN		0x0104

#define SMC_CMD_PREPARE_PD_ONOFF	0x82000410
#define EXYNOS_GET_IN_PD_DOWN		0
#define EXYNOS_WAKEUP_PD_DOWN		1
#define MFC_TZPC_ADDR			0x17810204

enum { REG_CMU, REG_SYSREG };

struct mfc_pd_reg {
	u8 block;
	u16 offset;
	u32 mask;
};

static const struct mfc_pd_reg mfc_pd_save_list[] = {
	{ REG_CMU, CLK_CON_DIV_DIV_CLK_MFC_BUSP, ~0u },
	{ REG_CMU, PLL_CON0_MUX_CLKCMU_MFC_WFD_USER, ~0u },
	{ REG_CMU, PLL_CON0_MUX_CLKCMU_MFC_BUS_USER, ~0u },
	{ REG_CMU, QCH_CON_WFD_QCH, ~0u },
	{ REG_CMU, 0x3058, ~0u },
	{ REG_CMU, QCH_CON_SYSMMU_MFCD1_QCH, ~0u },
	{ REG_CMU, QCH_CON_SYSMMU_MFCD0_QCH, ~0u },
	{ REG_CMU, 0x304c, ~0u },
	{ REG_CMU, 0x3048, ~0u },
	{ REG_CMU, 0x3044, ~0u },
	{ REG_CMU, 0x3040, ~0u },
	{ REG_CMU, 0x303c, ~0u },
	{ REG_CMU, 0x3038, ~0u },
	{ REG_CMU, 0x3034, ~0u },
	{ REG_CMU, 0x3030, ~0u },
	{ REG_CMU, QCH_CON_MFC_QCH, ~0u },
	{ REG_CMU, 0x3028, ~0u },
	{ REG_CMU, 0x3024, ~0u },
	{ REG_CMU, 0x3020, ~0u },
	{ REG_CMU, 0x301c, ~0u },
	{ REG_CMU, 0x3018, ~0u },
	{ REG_CMU, 0x3014, ~0u },
	{ REG_CMU, 0x3010, ~0u },
	{ REG_CMU, QCH_CON_BTM_MFCD0_QCH, ~0u },
	{ REG_CMU, MFC_CMU_MFC_CONTROLLER_OPTION, CONTROLLER_OPTION_SAVED },
	{ REG_SYSREG, SYSREG_BUS_COMPONENT_DRCG_EN, ~0u },
};

#define MFC_PD_NREGS	ARRAY_SIZE(mfc_pd_save_list)

static bool mfc_pd_smc = true;
module_param_named(smc, mfc_pd_smc, bool, 0444);
MODULE_PARM_DESC(smc, "save/restore the MFC TrustZone protection through EL3 around power-off");

static bool mfc_pd_always_on;
module_param_named(always_on, mfc_pd_always_on, bool, 0644);
MODULE_PARM_DESC(always_on, "veto domain power-off; a failed power-off also sets it");

static unsigned int mfc_pd_power_ons, mfc_pd_power_offs;
module_param_named(power_ons, mfc_pd_power_ons, uint, 0444);
module_param_named(power_offs, mfc_pd_power_offs, uint, 0444);

struct mfc_pd {
	struct generic_pm_domain pd;
	struct device *dev;
	struct mutex lock;
	void __iomem *pmu;
	void __iomem *cmu;
	void __iomem *sysreg;
	void __iomem *mem_option;
	u32 saved[MFC_PD_NREGS];
	bool have_saved;
	bool lpm_done;
};

static inline void __iomem *mfc_pd_reg_addr(struct mfc_pd *m,
					    const struct mfc_pd_reg *r)
{
	return (r->block == REG_SYSREG ? m->sysreg : m->cmu) + r->offset;
}

static void mfc_pd_save(struct mfc_pd *m)
{
	unsigned int i;

	for (i = 0; i < MFC_PD_NREGS; i++)
		m->saved[i] = readl(mfc_pd_reg_addr(m, &mfc_pd_save_list[i])) &
			      mfc_pd_save_list[i].mask;
	m->have_saved = true;
}

static void mfc_pd_restore(struct mfc_pd *m)
{
	unsigned int i;

	for (i = 0; i < MFC_PD_NREGS; i++) {
		const struct mfc_pd_reg *r = &mfc_pd_save_list[i];
		void __iomem *a = mfc_pd_reg_addr(m, r);

		if (r->mask == ~0u)
			writel(m->saved[i], a);
		else
			writel((readl(a) & ~r->mask) | m->saved[i], a);
	}
}

static int mfc_pd_select_bus_clock(struct mfc_pd *m)
{
	void __iomem *a = m->cmu + PLL_CON0_MUX_CLKCMU_MFC_BUS_USER;
	u32 v = readl(a);
	int ret;

	if (v & PLL_CON0_MUX_SEL)
		return 0;
	writel(v | PLL_CON0_MUX_SEL, a);
	ret = readl_poll_timeout(a, v, !(v & PLL_CON0_MUX_BUSY), 1, 1000);
	if (ret)
		dev_err(m->dev, "BUS USER mux stuck busy: %08x\n", v);
	return ret;
}

static void mfc_pd_dump(struct mfc_pd *m, const char *when)
{
	dev_dbg(m->dev, "%s: STATUS=%08x bus_user=%08x busp=%08x option=%08x mfc_qch=%08x sysmmu_qch=%08x/%08x drcg=%08x\n",
		when, readl(m->pmu + MFC_STATUS),
		readl(m->cmu + PLL_CON0_MUX_CLKCMU_MFC_BUS_USER),
		readl(m->cmu + CLK_CON_DIV_DIV_CLK_MFC_BUSP),
		readl(m->cmu + MFC_CMU_MFC_CONTROLLER_OPTION),
		readl(m->cmu + QCH_CON_MFC_QCH),
		readl(m->cmu + QCH_CON_SYSMMU_MFCD0_QCH),
		readl(m->cmu + QCH_CON_SYSMMU_MFCD1_QCH),
		readl(m->sysreg + SYSREG_BUS_COMPONENT_DRCG_EN));
}

static int mfc_pd_tzpc(struct mfc_pd *m, unsigned long op)
{
	struct arm_smccc_res res = {};

	if (!mfc_pd_smc)
		return 0;
	arm_smccc_smc(SMC_CMD_PREPARE_PD_ONOFF, op, MFC_TZPC_ADDR,
		      0, 0, 0, 0, 0, &res);
	if (res.a0) {
		dev_err(m->dev, "TZPC %s failed: %ld\n",
			op == EXYNOS_WAKEUP_PD_DOWN ? "restore" : "save",
			(long)res.a0);
		return -EIO;
	}
	return 0;
}

static int mfc_pd_wait_status(struct mfc_pd *m, u32 want, u32 *v)
{
	return readl_poll_timeout(m->pmu + MFC_STATUS, *v,
				  (*v & MFC_LOCAL_PWR_CFG) == want, 10, 10000);
}

static int mfc_pd_power_on(struct generic_pm_domain *pd)
{
	struct mfc_pd *m = container_of(pd, struct mfc_pd, pd);
	u32 v;
	int ret;

	mutex_lock(&m->lock);
	writel(MFC_LOCAL_PWR_CFG, m->pmu + MFC_CONFIGURATION);
	ret = mfc_pd_wait_status(m, MFC_LOCAL_PWR_CFG, &v);
	if (ret) {

		dev_err(m->dev, "power-up timed out, STATUS=%08x\n", v);
		writel(0, m->pmu + MFC_CONFIGURATION);
		goto out;
	}
	ret = mfc_pd_tzpc(m, EXYNOS_WAKEUP_PD_DOWN);
	if (ret)
		goto out;
	if (m->have_saved)
		mfc_pd_restore(m);
	ret = mfc_pd_select_bus_clock(m);
	if (ret)
		goto out;
	mfc_pd_power_ons++;
	mfc_pd_dump(m, "on");
out:
	mutex_unlock(&m->lock);
	return ret;
}

static int mfc_pd_power_off(struct generic_pm_domain *pd)
{
	struct mfc_pd *m = container_of(pd, struct mfc_pd, pd);
	u32 v;
	int ret, rollback;

	if (READ_ONCE(mfc_pd_always_on))
		return -EBUSY;

	mutex_lock(&m->lock);
	if (!m->lpm_done) {
		writel((readl(m->mem_option) & ~MEMORY_MFC_OPTION_MASK) |
		       MEMORY_MFC_OPTION_LPM, m->mem_option);
		m->lpm_done = true;
		dev_info(m->dev, "MEMORY_MFC_OPTION=%08x\n", readl(m->mem_option));
	}
	mfc_pd_dump(m, "off");
	mfc_pd_save(m);
	ret = mfc_pd_tzpc(m, EXYNOS_GET_IN_PD_DOWN);
	if (ret)
		goto out;

	writel(0, m->pmu + MFC_CONFIGURATION);
	ret = mfc_pd_wait_status(m, 0, &v);
	if (ret) {
		dev_err(m->dev, "power-down timed out, STATUS=%08x\n", v);

		writel(MFC_LOCAL_PWR_CFG, m->pmu + MFC_CONFIGURATION);
		rollback = mfc_pd_wait_status(m, MFC_LOCAL_PWR_CFG, &v);
		if (!rollback)
			rollback = mfc_pd_tzpc(m, EXYNOS_WAKEUP_PD_DOWN);
		if (!rollback)
			mfc_pd_restore(m);
		WRITE_ONCE(mfc_pd_always_on, true);
		if (rollback)
			panic("exynos9810-mfc-pd: power-off rollback failed (%d), STATUS=%08x",
			      rollback, v);
		goto out;
	}
	mfc_pd_power_offs++;
out:
	mutex_unlock(&m->lock);
	return ret;
}

static void __iomem *mfc_pd_map(struct platform_device *pdev, unsigned int i)
{
	struct resource *res = platform_get_resource(pdev, IORESOURCE_MEM, i);

	if (!res)
		return IOMEM_ERR_PTR(-EINVAL);

	return devm_ioremap(&pdev->dev, res->start, resource_size(res)) ?:
	       IOMEM_ERR_PTR(-ENOMEM);
}

static int mfc_pd_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mfc_pd *m;
	void __iomem **maps[4];
	bool on;
	int i, ret;

	m = devm_kzalloc(dev, sizeof(*m), GFP_KERNEL);
	if (!m)
		return -ENOMEM;
	m->dev = dev;
	mutex_init(&m->lock);

	maps[0] = &m->pmu;
	maps[1] = &m->cmu;
	maps[2] = &m->sysreg;
	maps[3] = &m->mem_option;
	for (i = 0; i < 4; i++) {
		*maps[i] = mfc_pd_map(pdev, i);
		if (IS_ERR(*maps[i]))
			return PTR_ERR(*maps[i]);
	}

	on = (readl(m->pmu + MFC_STATUS) & MFC_LOCAL_PWR_CFG) == MFC_LOCAL_PWR_CFG;
	if (on) {
		mfc_pd_save(m);
		mfc_pd_dump(m, "boot");
	}
	dev_info(dev, "MFC domain is %s at probe (STATUS=%08x, MEMORY_MFC_OPTION=%08x)%s\n",
		 on ? "on" : "off", readl(m->pmu + MFC_STATUS),
		 readl(m->mem_option), mfc_pd_always_on ? ", kept on" : "");
	if (on)
		dev_info(dev, "boot CMU_MFC: bus_user=%08x wfd_user=%08x busp=%08x option=%08x mfc_qch=%08x sysmmu_qch=%08x/%08x drcg=%08x\n",
			 m->saved[2], m->saved[1], m->saved[0], m->saved[24],
			 m->saved[15], m->saved[6], m->saved[5], m->saved[25]);

	m->pd.name = "MFC";
	m->pd.power_on = mfc_pd_power_on;
	m->pd.power_off = mfc_pd_power_off;
	if (!on && mfc_pd_always_on) {
		ret = mfc_pd_power_on(&m->pd);
		if (ret)
			return ret;
		on = true;
	}
	ret = pm_genpd_init(&m->pd, NULL, !on);
	if (ret)
		return ret;
	ret = of_genpd_add_provider_simple(dev->of_node, &m->pd);
	if (ret)
		pm_genpd_remove(&m->pd);
	return ret;
}

static const struct of_device_id mfc_pd_of_match[] = {
	{ .compatible = "samsung,exynos9810-mfc-pd" },
	{ }
};
MODULE_DEVICE_TABLE(of, mfc_pd_of_match);

static struct platform_driver mfc_pd_driver = {
	.probe	= mfc_pd_probe,
	.driver	= {
		.name			= "exynos9810-mfc-pd",
		.of_match_table		= mfc_pd_of_match,
		.suppress_bind_attrs	= true,
	},
};

builtin_platform_driver(mfc_pd_driver);

MODULE_DESCRIPTION("Exynos 9810 MFC power domain");
MODULE_LICENSE("GPL");
