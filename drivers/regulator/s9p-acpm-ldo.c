// SPDX-License-Identifier: GPL-2.0-only
//
// One fixed-voltage LDO of the Galaxy S9's S2MPS18 PMIC, switched through
// the APM firmware (s9p-acpm.c), for consumers that need their rail turned
// on and off: the CS47L93 codec's 1.2 V DCVDD/CPVDD2 (LDO34) on the S9.
//
// Only the enable field of the LDO's control register is touched; the
// voltage stays as the bootloader set it (the DT gives it, for consumers).
// The S2MPS18 LDO control registers keep the mode in bits 7:6 and the
// voltage in bits 5:0. Any mode but 0 is on, as stock's s2mps18 driver
// reads it: 3 always, 2 while PWREN_MIF is up (off in the SoC's deepest
// sleep), 1 by the PWREN pin. Enabling writes samsung,on-mode (default 3),
// the stock DT's regulator-initial-mode for that LDO.

#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/machine.h>
#include <linux/regulator/of_regulator.h>
#include <linux/soc/samsung/s9p-acpm.h>

#define S2MPS18_LDO_MODE	0xc0	/* bits 7:6: 0 off, 1-3 on */
#define S2MPS18_LDO_MODE_SHIFT	6
#define S2MPS18_LDO_VSEL	0x3f

struct s9p_acpm_ldo {
	struct regulator_desc desc;
	u8 reg;
	u8 on;		/* the mode bits enable() writes */
};

static int s9p_acpm_ldo_is_enabled(struct regulator_dev *rdev)
{
	struct s9p_acpm_ldo *ldo = rdev_get_drvdata(rdev);
	u8 val;
	int ret;

	ret = s9p_acpm_pmic_read(ldo->reg, &val);
	if (ret)
		return ret < 0 ? ret : -EIO;
	return (val & S2MPS18_LDO_MODE) != 0;
}

static int s9p_acpm_ldo_set(struct regulator_dev *rdev, bool on)
{
	struct s9p_acpm_ldo *ldo = rdev_get_drvdata(rdev);
	int ret;

	ret = s9p_acpm_pmic_update(ldo->reg, on ? ldo->on : 0,
				   S2MPS18_LDO_MODE);
	return ret > 0 ? -EIO : ret;
}

static int s9p_acpm_ldo_enable(struct regulator_dev *rdev)
{
	return s9p_acpm_ldo_set(rdev, true);
}

static int s9p_acpm_ldo_disable(struct regulator_dev *rdev)
{
	return s9p_acpm_ldo_set(rdev, false);
}

static const struct regulator_ops s9p_acpm_ldo_ops = {
	.is_enabled = s9p_acpm_ldo_is_enabled,
	.enable = s9p_acpm_ldo_enable,
	.disable = s9p_acpm_ldo_disable,
};

static int s9p_acpm_ldo_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct regulator_config cfg = { };
	struct regulator_init_data *init;
	struct s9p_acpm_ldo *ldo;
	struct regulator_dev *rdev;
	u32 reg, mode = 3;
	u8 val;
	int ret;

	ldo = devm_kzalloc(dev, sizeof(*ldo), GFP_KERNEL);
	if (!ldo)
		return -ENOMEM;

	if (of_property_read_u32(dev->of_node, "samsung,ctrl-reg", &reg) ||
	    reg > 0xff)
		return dev_err_probe(dev, -EINVAL, "bad samsung,ctrl-reg\n");
	ldo->reg = reg;

	of_property_read_u32(dev->of_node, "samsung,on-mode", &mode);
	if (mode < 1 || mode > 3)
		return dev_err_probe(dev, -EINVAL, "bad samsung,on-mode\n");
	ldo->on = mode << S2MPS18_LDO_MODE_SHIFT;

	init = of_get_regulator_init_data(dev, dev->of_node, &ldo->desc);
	if (!init)
		return -ENOMEM;
	if (!init->constraints.min_uV ||
	    init->constraints.min_uV != init->constraints.max_uV)
		return dev_err_probe(dev, -EINVAL, "needs one fixed voltage\n");

	ret = s9p_acpm_pmic_read(ldo->reg, &val);
	if (ret)
		return dev_err_probe(dev, ret < 0 ? ret : -EIO,
				     "reading %#04x\n", ldo->reg);
	dev_info(dev, "control %#04x = %#04x (%s, mode %u)\n", ldo->reg, val,
		 val & S2MPS18_LDO_MODE ? "on" : "off",
		 (val & S2MPS18_LDO_MODE) >> S2MPS18_LDO_MODE_SHIFT);

	ldo->desc.name = init->constraints.name ?: dev_name(dev);
	ldo->desc.type = REGULATOR_VOLTAGE;
	ldo->desc.owner = THIS_MODULE;
	ldo->desc.ops = &s9p_acpm_ldo_ops;
	ldo->desc.n_voltages = 1;
	ldo->desc.fixed_uV = init->constraints.min_uV;
	/* the stock driver's LDO ramp, with a margin */
	ldo->desc.enable_time = 1000;

	cfg.dev = dev;
	cfg.init_data = init;
	cfg.driver_data = ldo;
	cfg.of_node = dev->of_node;

	rdev = devm_regulator_register(dev, &ldo->desc, &cfg);
	return PTR_ERR_OR_ZERO(rdev);
}

static const struct of_device_id s9p_acpm_ldo_of_match[] = {
	{ .compatible = "samsung,s9p-acpm-ldo" },
	{ }
};
MODULE_DEVICE_TABLE(of, s9p_acpm_ldo_of_match);

static struct platform_driver s9p_acpm_ldo_driver = {
	.driver = {
		.name = "s9p-acpm-ldo",
		.of_match_table = s9p_acpm_ldo_of_match,
	},
	.probe = s9p_acpm_ldo_probe,
};
module_platform_driver(s9p_acpm_ldo_driver);

MODULE_DESCRIPTION("Galaxy S9 S2MPS18 LDO switched through ACPM");
MODULE_LICENSE("GPL");
