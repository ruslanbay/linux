// SPDX-License-Identifier: GPL-2.0-only
//
// Galaxy S9 (starlte) sound card on the Exynos9810 A-Box.
//
// UAIF1 is I2S to the two MAX98512 amplifiers: the top one drives the
// earpiece (stock "Receiver Left"), the bottom one the loudspeaker. UAIF0 is
// I2S to the Cirrus CS47L93 codec's AIF1: headphones and microphones. The
// A-Box provides the bit and frame clocks on both, as on the stock system.
//
// The codec's SYSCLK comes from its FLL1, locked to MCLK1: the PMU's
// CLKOUT0 pad, set to the 26 MHz TCXO. It runs only while the codec is up,
// as on the S10e (s10e_madera.c): a running FLL keeps the codec awake.
//
// The headset jack: mainline has no madera accessory detection, so the card
// does a small one, after Cirrus Logic's extcon-madera (GPL-2.0) and the
// stock DT: JD1 and JD2 behind the mic clamp (clamp mode 8: both low, no
// plug), then one mic detection on MICBIAS2A that tells a headset (a mic's
// high impedance) from headphones (a 3-pole plug grounds the mic contact).

#include <linux/delay.h>
#include <linux/irqchip/irq-madera.h>
#include <linux/mfd/madera/core.h>
#include <linux/mfd/madera/registers.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/workqueue.h>
#include <sound/jack.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>

#include "../codecs/madera.h"

#define STARLTE_MCLK1_RATE	26000000U
#define STARLTE_SYSCLK_RATE	98304000U

/* PMU CLKOUT0 (cal-if clkout_exynos9810.c): [13:8] source, bit 0 disable */
#define PMU_CLKOUT0		0x0a00
#define PMU_CLKOUT0_SEL		GENMASK(13, 8)
#define PMU_CLKOUT0_SEL_TCXO	(1 << 8)
#define PMU_CLKOUT0_DISABLE	BIT(0)

/* the stock DT's accessory detection (cirrus,accdet acc@1) */
#define STARLTE_MICD_CLAMP_MODE	0x8	/* JD1 low and JD2 low: clamped */
#define STARLTE_MICD_SENSE	0	/* cirrus,micd-configs <0 1 4 0 1> */
#define STARLTE_MICD_GND	1
#define STARLTE_MICD_BIAS	4	/* MICBIAS2A */
#define STARLTE_MICD_BIAS_START	1	/* cirrus,micd-bias-start-time */
#define STARLTE_MICD_RATE	7	/* cirrus,micd-rate */
#define STARLTE_JACK_DEBOUNCE_MS 300	/* cirrus,micd-detect-debounce-ms */
/*
 * cirrus,micd-ranges: 116, 173, 321, 752 and 1257 ohms, as steps of Cirrus'
 * level table; the three slots above them at the top (0x3f), and the
 * ranges reported along with levels 0 and 7, as extcon-madera does
 */
static const u8 starlte_micd_levels[] = { 37, 43, 51, 60, 63 };
#define STARLTE_MICD_NUM_SLOTS	8
#define STARLTE_MICD_LVL_SEL	(0x81 | GENMASK(ARRAY_SIZE(starlte_micd_levels) - 1, 0))
#define STARLTE_MICD_LVL_0_TO_7	(MADERA_MICD_LVL_0 | MADERA_MICD_LVL_1 | \
				 MADERA_MICD_LVL_2 | MADERA_MICD_LVL_3 | \
				 MADERA_MICD_LVL_4 | MADERA_MICD_LVL_5 | \
				 MADERA_MICD_LVL_6 | MADERA_MICD_LVL_7)

enum {
	STARLTE_LINK_SPEAKER,
	STARLTE_LINK_CODEC,
	STARLTE_NUM_LINKS,
};

struct starlte_audio {
	struct snd_soc_card card;
	struct regmap *pmu;
	bool has_codec;

	struct madera *madera;
	struct snd_soc_jack jack;
	struct snd_soc_jack_pin jack_pins[2];
	struct delayed_work jack_work;
	unsigned int jack_status;	/* IRQ1_RAW_STATUS_7 at the last IRQ */
	int jack_plugged;		/* what the work last acted on, or -1 */
	bool jack_irqs;
};

static struct snd_soc_component *starlte_codec(struct snd_soc_card *card)
{
	struct snd_soc_pcm_runtime *rtd;

	rtd = snd_soc_get_pcm_runtime(card, &card->dai_link[STARLTE_LINK_CODEC]);
	return rtd ? snd_soc_rtd_to_codec(rtd, 0)->component : NULL;
}

static int starlte_mclk1(struct starlte_audio *priv, bool on)
{
	if (!priv->pmu)
		return 0;

	return regmap_update_bits(priv->pmu, PMU_CLKOUT0,
				  PMU_CLKOUT0_SEL | PMU_CLKOUT0_DISABLE,
				  PMU_CLKOUT0_SEL_TCXO |
				  (on ? 0 : PMU_CLKOUT0_DISABLE));
}

static int starlte_start_sysclk(struct snd_soc_card *card)
{
	struct starlte_audio *priv = snd_soc_card_get_drvdata(card);
	struct snd_soc_component *codec = starlte_codec(card);
	int ret, err;

	ret = starlte_mclk1(priv, true);
	if (ret)
		return ret;

	ret = snd_soc_component_set_pll(codec, MADERA_FLL1_REFCLK,
					MADERA_FLL_SRC_MCLK1,
					STARLTE_MCLK1_RATE,
					STARLTE_SYSCLK_RATE);
	if (ret) {
		dev_err(card->dev, "FLL1: %d\n", ret);
		goto disable_mclk;
	}

	ret = snd_soc_component_set_sysclk(codec, MADERA_CLK_SYSCLK_1,
					   MADERA_CLK_SRC_FLL1,
					   STARLTE_SYSCLK_RATE,
					   SND_SOC_CLOCK_IN);
	if (ret) {
		dev_err(card->dev, "SYSCLK: %d\n", ret);
		err = snd_soc_component_set_pll(codec, MADERA_FLL1_REFCLK,
						0, 0, 0);
		if (err)
			dev_err(card->dev, "FLL1 rollback: %d\n", err);
		goto disable_mclk;
	}
	return 0;

disable_mclk:
	err = starlte_mclk1(priv, false);
	if (err)
		dev_err(card->dev, "MCLK1 rollback: %d\n", err);
	return ret;
}

static int starlte_stop_sysclk(struct snd_soc_card *card)
{
	struct starlte_audio *priv = snd_soc_card_get_drvdata(card);
	struct snd_soc_component *codec = starlte_codec(card);
	int ret, err;

	ret = snd_soc_component_set_sysclk(codec, MADERA_CLK_SYSCLK_1,
					   MADERA_CLK_SRC_FLL1, 0,
					   SND_SOC_CLOCK_IN);
	if (ret)
		dev_err(card->dev, "SYSCLK off: %d\n", ret);

	err = snd_soc_component_set_pll(codec, MADERA_FLL1_REFCLK, 0, 0, 0);
	if (err)
		dev_err(card->dev, "FLL1 off: %d\n", err);
	if (!ret)
		ret = err;

	err = starlte_mclk1(priv, false);
	if (err)
		dev_err(card->dev, "MCLK1 off: %d\n", err);
	if (!ret)
		ret = err;

	return ret;
}

static int starlte_set_bias_level(struct snd_soc_card *card,
				  struct snd_soc_dapm_context *dapm,
				  enum snd_soc_bias_level level)
{
	struct starlte_audio *priv = snd_soc_card_get_drvdata(card);
	struct snd_soc_component *codec;

	if (!priv->has_codec)
		return 0;
	codec = starlte_codec(card);
	if (!codec || snd_soc_dapm_to_dev(dapm) != codec->dev)
		return 0;

	switch (level) {
	case SND_SOC_BIAS_STANDBY:
		if (snd_soc_dapm_get_bias_level(dapm) == SND_SOC_BIAS_OFF)
			return starlte_start_sysclk(card);
		break;
	case SND_SOC_BIAS_OFF:
		return starlte_stop_sysclk(card);
	default:
		break;
	}
	return 0;
}

static void starlte_jack_work(struct work_struct *work)
{
	struct starlte_audio *priv = container_of(to_delayed_work(work),
						  struct starlte_audio,
						  jack_work);
	struct snd_soc_card *card = &priv->card;
	struct madera *madera = priv->madera;
	struct snd_soc_component *codec = starlte_codec(card);
	struct snd_soc_dapm_context *dapm;
	unsigned int val, micd = 0;
	int ret, i, plugged, report = 0;

	if (!codec)
		return;
	dapm = snd_soc_component_to_dapm(codec);

	/*
	 * Only a change of the clamp's state is news. The codec's runtime
	 * resume is a hard reset and a cache sync, which re-arms the clamp
	 * and fires its interrupt again in the state it had: acting on that
	 * (and resuming the codec to look) would go round for ever.
	 */
	val = READ_ONCE(priv->jack_status);
	plugged = !(val & MADERA_MICD_CLAMP_RISE_STS1);
	if (plugged == priv->jack_plugged)
		return;
	priv->jack_plugged = plugged;

	if (plugged) {
		int err;

		ret = pm_runtime_resume_and_get(madera->dev);
		if (ret) {
			dev_err(card->dev, "jack: codec resume: %d\n", ret);
			priv->jack_plugged = -1;
			return;
		}

		ret = snd_soc_dapm_force_enable_pin(dapm, "MICBIAS2A");
		if (ret < 0)
			goto put_codec;

		ret = snd_soc_dapm_sync(dapm);
		if (ret < 0)
			goto disable_bias;

		ret = regmap_update_bits(madera->regmap,
					 MADERA_MIC_DETECT_1_CONTROL_1,
					 MADERA_MICD_ENA, MADERA_MICD_ENA);
		if (ret < 0)
			goto disable_micd;

		for (i = 0; i < 20; i++) {
			msleep(25);
			ret = regmap_read(madera->regmap,
					  MADERA_MIC_DETECT_1_CONTROL_3, &micd);
			if (ret < 0)
				goto disable_micd;
			if ((micd & MADERA_MICD_VALID) &&
			    (micd & MADERA_MICD_LVL_MASK))
				break;
		}

	disable_micd:
		err = regmap_update_bits(madera->regmap,
					 MADERA_MIC_DETECT_1_CONTROL_1,
					 MADERA_MICD_ENA, 0);
		if (ret >= 0)
			ret = err;
	disable_bias:
		err = snd_soc_dapm_disable_pin(dapm, "MICBIAS2A");
		if (ret >= 0)
			ret = err;
		err = snd_soc_dapm_sync(dapm);
		if (ret >= 0)
			ret = err;
	put_codec:
		pm_runtime_mark_last_busy(madera->dev);
		pm_runtime_put_autosuspend(madera->dev);
		if (ret < 0) {
			dev_err(card->dev, "jack: microphone detection failed: %d\n",
				ret);
			return;
		}

		/* a mic: a high impedance, above the buttons' levels 0-7 */
		if ((micd & MADERA_MICD_VALID) && (micd & MADERA_MICD_STS) &&
		    !(micd & STARLTE_MICD_LVL_0_TO_7))
			report = SND_JACK_HEADSET;
		else
			report = SND_JACK_HEADPHONE;
	}
	dev_info(card->dev, "jack: %s (status %#06x, MICDET %#06x)\n",
		 report == SND_JACK_HEADSET ? "headset" :
		 report ? "headphones" : "none", val, micd);
	snd_soc_jack_report(&priv->jack, report, SND_JACK_HEADSET);
}

/* nested in madera's regmap-irq thread, which holds the codec resumed */
static irqreturn_t starlte_jack_irq(int irq, void *data)
{
	struct starlte_audio *priv = data;
	unsigned int val;

	if (regmap_read(priv->madera->regmap, MADERA_IRQ1_RAW_STATUS_7, &val))
		return IRQ_HANDLED;
	WRITE_ONCE(priv->jack_status, val);
	mod_delayed_work(system_power_efficient_wq, &priv->jack_work,
			 msecs_to_jiffies(STARLTE_JACK_DEBOUNCE_MS));
	return IRQ_HANDLED;
}

static int starlte_jack_init(struct snd_soc_card *card,
			     struct snd_soc_component *codec)
{
	struct starlte_audio *priv = snd_soc_card_get_drvdata(card);
	struct madera *madera = dev_get_drvdata(codec->dev->parent);
	struct regmap *map;
	int ret, i;

	if (!madera || !madera->regmap)
		return -ENODEV;
	priv->madera = madera;
	map = madera->regmap;

	priv->jack_pins[0].pin = "Headphone";
	priv->jack_pins[0].mask = SND_JACK_HEADPHONE;
	priv->jack_pins[1].pin = "Headset Mic";
	priv->jack_pins[1].mask = SND_JACK_MICROPHONE;
	ret = snd_soc_card_jack_new_pins(card, "Headset", SND_JACK_HEADSET,
					 &priv->jack, priv->jack_pins,
					 ARRAY_SIZE(priv->jack_pins));
	if (ret)
		return ret;

	INIT_DELAYED_WORK(&priv->jack_work, starlte_jack_work);
	priv->jack_plugged = -1;

	ret = pm_runtime_resume_and_get(madera->dev);
	if (ret)
		return ret;

	ret = regmap_update_bits(map, MADERA_MICD_CLAMP_CONTROL,
				 MADERA_MICD_CLAMP_MODE_MASK,
				 STARLTE_MICD_CLAMP_MODE);
	if (ret < 0)
		goto out;

	ret = regmap_update_bits(map, MADERA_MIC_DETECT_1_CONTROL_0,
				 MADERA_MICD1_SENSE_MASK | MADERA_MICD1_GND_MASK,
				 STARLTE_MICD_SENSE << MADERA_MICD1_SENSE_SHIFT |
				 STARLTE_MICD_GND << MADERA_MICD1_GND_SHIFT);
	if (ret < 0)
		goto out;

	ret = regmap_update_bits(map, MADERA_MIC_DETECT_1_CONTROL_1,
				 MADERA_MICD_BIAS_STARTTIME_MASK |
				 MADERA_MICD_RATE_MASK | MADERA_MICD_BIAS_SRC_MASK |
				 MADERA_MICD_DBTIME | MADERA_MICD_ENA,
				 STARLTE_MICD_BIAS_START <<
				 MADERA_MICD_BIAS_STARTTIME_SHIFT |
				 STARLTE_MICD_RATE << MADERA_MICD_RATE_SHIFT |
				 STARLTE_MICD_BIAS << MADERA_MICD_BIAS_SRC_SHIFT |
				 MADERA_MICD_DBTIME);
	if (ret < 0)
		goto out;

	for (i = 0; i < STARLTE_MICD_NUM_SLOTS; i++) {
		unsigned int lvl = i < ARRAY_SIZE(starlte_micd_levels) ?
				   starlte_micd_levels[i] : 0x3f;
		unsigned int shift = i % 2 ? 0 : 8;

		ret = regmap_update_bits(map,
					 MADERA_MIC_DETECT_1_LEVEL_4 - i / 2,
					 0x3f << shift, lvl << shift);
		if (ret < 0)
			goto out;
	}

	ret = regmap_update_bits(map, MADERA_MIC_DETECT_1_CONTROL_2,
				 MADERA_MICD_LVL_SEL_MASK, STARLTE_MICD_LVL_SEL);
	if (ret < 0)
		goto out;

	ret = regmap_update_bits(map, MADERA_INTERRUPT_DEBOUNCE_7,
				 MADERA_JD1_DB | MADERA_JD2_DB,
				 MADERA_JD1_DB | MADERA_JD2_DB);
	if (ret < 0)
		goto out;

	ret = regmap_update_bits(map, MADERA_JACK_DETECT_ANALOGUE,
				 MADERA_JD1_ENA | MADERA_JD2_ENA,
				 MADERA_JD1_ENA | MADERA_JD2_ENA);
	if (ret < 0)
		goto out;

	ret = madera_request_irq(madera, MADERA_IRQ_MICD_CLAMP_RISE,
				 "Jack out", starlte_jack_irq, priv);
	if (ret)
		goto out;

	ret = madera_request_irq(madera, MADERA_IRQ_MICD_CLAMP_FALL,
				 "Jack in", starlte_jack_irq, priv);
	if (ret) {
		madera_free_irq(madera, MADERA_IRQ_MICD_CLAMP_RISE, priv);
		goto out;
	}

	ret = madera_set_irq_wake(madera, MADERA_IRQ_MICD_CLAMP_RISE, 1);
	if (ret) {
		madera_free_irq(madera, MADERA_IRQ_MICD_CLAMP_FALL, priv);
		madera_free_irq(madera, MADERA_IRQ_MICD_CLAMP_RISE, priv);
		goto out;
	}
	ret = madera_set_irq_wake(madera, MADERA_IRQ_MICD_CLAMP_FALL, 1);
	if (ret) {
		madera_set_irq_wake(madera, MADERA_IRQ_MICD_CLAMP_RISE, 0);
		madera_free_irq(madera, MADERA_IRQ_MICD_CLAMP_FALL, priv);
		madera_free_irq(madera, MADERA_IRQ_MICD_CLAMP_RISE, priv);
		goto out;
	}
	priv->jack_irqs = true;

	ret = regmap_read(map, MADERA_IRQ1_RAW_STATUS_7, &priv->jack_status);
	if (ret)
		priv->jack_status = MADERA_MICD_CLAMP_RISE_STS1;
	ret = 0;
	mod_delayed_work(system_power_efficient_wq, &priv->jack_work, 0);
out:
	pm_runtime_mark_last_busy(madera->dev);
	pm_runtime_put_autosuspend(madera->dev);
	return ret;
}

static int starlte_card_remove(struct snd_soc_card *card)
{
	struct starlte_audio *priv = snd_soc_card_get_drvdata(card);

	if (!priv->jack_irqs)
		return 0;
	madera_set_irq_wake(priv->madera, MADERA_IRQ_MICD_CLAMP_RISE, 0);
	madera_set_irq_wake(priv->madera, MADERA_IRQ_MICD_CLAMP_FALL, 0);
	madera_free_irq(priv->madera, MADERA_IRQ_MICD_CLAMP_RISE, priv);
	madera_free_irq(priv->madera, MADERA_IRQ_MICD_CLAMP_FALL, priv);
	cancel_delayed_work_sync(&priv->jack_work);
	priv->jack_irqs = false;
	return 0;
}

/*
 * The stock DT's mic bias levels (MICBIAS1 1.8 V for the two digital mics,
 * MICBIAS2 2.8 V for the headset's), each with its external capacitor;
 * mainline madera leaves the 2.2 V reset default. 1.5 V + 0.1 V a step.
 */
static int starlte_late_probe(struct snd_soc_card *card)
{
	struct starlte_audio *priv = snd_soc_card_get_drvdata(card);
	struct snd_soc_component *codec;
	int ret;

	if (!priv->has_codec)
		return 0;
	codec = starlte_codec(card);
	if (!codec)
		return 0;

	ret = snd_soc_component_update_bits(codec, MADERA_MIC_BIAS_CTRL_1,
					    MADERA_MICB1_EXT_CAP |
					    MADERA_MICB1_LVL_MASK,
					    MADERA_MICB1_EXT_CAP |
					    (3 << MADERA_MICB1_LVL_SHIFT));
	if (ret >= 0)
		ret = snd_soc_component_update_bits(codec,
						    MADERA_MIC_BIAS_CTRL_2,
						    MADERA_MICB1_EXT_CAP |
						    MADERA_MICB1_LVL_MASK,
						    MADERA_MICB1_EXT_CAP |
						    (13 << MADERA_MICB1_LVL_SHIFT));
	if (ret < 0)
		dev_err(card->dev, "mic bias levels: %d\n", ret);

	ret = starlte_jack_init(card, codec);
	if (ret)
		dev_err(card->dev, "jack detection: %d\n", ret);
	return 0;
}

static const struct snd_soc_dapm_widget starlte_widgets[] = {
	SND_SOC_DAPM_SPK("Earpiece", NULL),
	SND_SOC_DAPM_SPK("Speaker", NULL),
	SND_SOC_DAPM_HP("Headphone", NULL),
	SND_SOC_DAPM_MIC("Main Mic", NULL),
	SND_SOC_DAPM_MIC("Sub Mic", NULL),
	SND_SOC_DAPM_MIC("Headset Mic", NULL),
};

static const struct snd_kcontrol_new starlte_controls[] = {
	SOC_DAPM_PIN_SWITCH("Earpiece"),
	SOC_DAPM_PIN_SWITCH("Speaker"),
	SOC_DAPM_PIN_SWITCH("Headphone"),
	SOC_DAPM_PIN_SWITCH("Main Mic"),
	SOC_DAPM_PIN_SWITCH("Sub Mic"),
	SOC_DAPM_PIN_SWITCH("Headset Mic"),
};

/*
 * A link node: cpu { sound-dai = <&abox N>; }; codec { sound-dai = <...>,
 * ...; }; (several codecs for the amplifiers).
 */
static int starlte_parse_link(struct device *dev, struct device_node *np,
			      const char *name, struct snd_soc_dai_link *link)
{
	struct device_node *child, *sub;
	struct snd_soc_dai_link_component *comp;
	int i, n, ret;

	child = of_get_child_by_name(np, name);
	if (!child)
		return -ENOENT;

	sub = of_get_child_by_name(child, "codec");
	n = sub ? of_count_phandle_with_args(sub, "sound-dai",
					     "#sound-dai-cells") : -EINVAL;
	if (n <= 0) {
		ret = dev_err_probe(dev, -EINVAL, "%s: no codec\n", name);
		goto out;
	}

	comp = devm_kcalloc(dev, 2 + n, sizeof(*comp), GFP_KERNEL);
	if (!comp) {
		ret = -ENOMEM;
		goto out;
	}
	link->cpus = &comp[0];
	link->num_cpus = 1;
	link->platforms = &comp[1];
	link->num_platforms = 1;
	link->codecs = &comp[2];
	link->num_codecs = n;

	for (i = 0; i < n; i++) {
		ret = snd_soc_of_get_dlc(sub, NULL, &link->codecs[i], i);
		if (ret) {
			dev_err_probe(dev, ret, "%s: codec %d\n", name, i);
			goto out;
		}
	}
	of_node_put(sub);

	sub = of_get_child_by_name(child, "cpu");
	ret = sub ? snd_soc_of_get_dlc(sub, NULL, link->cpus, 0) : -EINVAL;
	if (ret) {
		dev_err_probe(dev, ret, "%s: cpu\n", name);
		goto out;
	}
	link->platforms->of_node = link->cpus->of_node;
out:
	of_node_put(sub);
	of_node_put(child);
	return ret;
}

static int starlte_audio_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	struct snd_soc_dai_link *links;
	struct starlte_audio *priv;
	struct snd_soc_card *card;
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	links = devm_kcalloc(dev, STARLTE_NUM_LINKS, sizeof(*links),
			     GFP_KERNEL);
	if (!priv || !links)
		return -ENOMEM;

	priv->pmu = syscon_regmap_lookup_by_phandle_optional(np,
							     "samsung,pmu-syscon");
	if (IS_ERR(priv->pmu))
		return PTR_ERR(priv->pmu);

	card = &priv->card;
	card->dev = dev;
	card->owner = THIS_MODULE;
	card->dai_link = links;
	card->dapm_widgets = starlte_widgets;
	card->num_dapm_widgets = ARRAY_SIZE(starlte_widgets);
	card->controls = starlte_controls;
	card->num_controls = ARRAY_SIZE(starlte_controls);
	card->set_bias_level = starlte_set_bias_level;
	card->late_probe = starlte_late_probe;
	card->remove = starlte_card_remove;
	snd_soc_card_set_drvdata(card, priv);

	ret = snd_soc_of_parse_card_name(card, "model");
	if (ret)
		return ret;
	if (!card->name)
		card->name = "Galaxy S9";
	/* the UCM profile's name: ucm2/conf.d/starlte/starlte.conf */
	card->driver_name = "starlte";

	ret = snd_soc_of_parse_audio_routing(card, "audio-routing");
	if (ret)
		return ret;

	links[STARLTE_LINK_SPEAKER].name = "Speaker";
	links[STARLTE_LINK_SPEAKER].stream_name = "Speaker";
	links[STARLTE_LINK_SPEAKER].playback_only = 1;
	ret = starlte_parse_link(dev, np, "speaker-dai-link",
				 &links[STARLTE_LINK_SPEAKER]);
	if (ret)
		return ret == -ENOENT ?
		       dev_err_probe(dev, ret, "no speaker-dai-link\n") : ret;
	card->num_links = 1;

	links[STARLTE_LINK_CODEC].name = "Codec";
	links[STARLTE_LINK_CODEC].stream_name = "Codec";
	links[STARLTE_LINK_CODEC].ignore_suspend = 1;
	ret = starlte_parse_link(dev, np, "codec-dai-link",
				 &links[STARLTE_LINK_CODEC]);
	if (!ret) {
		priv->has_codec = true;
		card->num_links = 2;
	} else if (ret != -ENOENT) {
		return ret;
	}

	/* stock: every UAIF is I2S, normal polarity, the A-Box provides clocks */
	for (int i = 0; i < card->num_links; i++)
		links[i].dai_fmt = SND_SOC_DAIFMT_I2S | SND_SOC_DAIFMT_NB_NF |
				   SND_SOC_DAIFMT_CBC_CFC;

	return devm_snd_soc_register_card(dev, card);
}

static const struct of_device_id starlte_audio_of_match[] = {
	{ .compatible = "samsung,starlte-audio" },
	{ }
};
MODULE_DEVICE_TABLE(of, starlte_audio_of_match);

static struct platform_driver starlte_audio_driver = {
	.driver = {
		.name = "starlte-audio",
		.of_match_table = starlte_audio_of_match,
		.pm = &snd_soc_pm_ops,
	},
	.probe = starlte_audio_probe,
};
module_platform_driver(starlte_audio_driver);

MODULE_DESCRIPTION("Galaxy S9 sound card (MAX98512 amplifiers, CS47L93 codec)");
MODULE_LICENSE("GPL");
