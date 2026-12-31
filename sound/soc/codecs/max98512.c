// SPDX-License-Identifier: GPL-2.0-only
//
// MAX98512 speaker amplifier.
//
// One I2C device per chip. The Galaxy S9 has two on one I2S bus: 0x39 drives
// the earpiece (top), 0x3a the loudspeaker (bottom). The SoC provides the
// clocks. Each chip takes the left or the right slot, or both mixed
// ("Input"), and runs as a loudspeaker or as an earpiece ("Mode": the
// receiver setting of Samsung's driver, without dynamic element matching).
//
// The two modes keep their own levels. "Digital Volume" and "Speaker
// Volume" are the loudspeaker's. As an earpiece, at the ear in a call, the
// chip plays at "Receiver Volume" with the analogue gain held at +3 dB, and
// never louder than Samsung's handset call level; see MAX98512_RCV_*.
//
// Registers and set-up values are those of Samsung's GPL driver
// (sound/soc/codecs/max98512.c in the Galaxy S9 kernels), with what was
// learned on this phone:
//  - the boost converter has to be out of bypass, or the output stage has
//    no supply and the chip plays nothing while reporting that it runs;
//  - the measurement ADC has to run, or nothing is heard either;
//  - envelope tracking took the supply down to where nothing is heard, and
//    the brown-out limiter half set up held the output muted: both stay off.
//
// Samsung runs Maxim's speaker protection (DSM) on the audio DSP against the
// current and voltage the chips report. Nothing does here; the gains top out
// at Samsung's media levels all the same (digital 0 dB, analogue +15 dB,
// boost 0x1c), as on the Galaxy S10e, whose amps play at stock's levels
// without their protection firmware. Never above them.
//
// The second chip revision moved most registers. The driver uses the first
// revision's addresses and remaps them in its regmap accessors.

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/regmap.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>
#include <sound/tlv.h>

#include "max98512.h"

/* the caps described above */
#define MAX98512_VOL_MAX		0x40	/* 0 dB */
#define MAX98512_GAIN_MAX		5	/* +15 dB */
#define MAX98512_BOOST_VOUT		0x1c

/* at probe: about Samsung's earpiece levels, quiet on the loudspeaker too */
#define MAX98512_VOL_DEFAULT		0x30	/* -4 dB */
#define MAX98512_GAIN_DEFAULT		1	/* +3 dB */

/*
 * Receiver mode. Samsung's handset calls (mixer_gains_r08.xml,
 * gain-incall_nb-handset) set "SPK Analog Left Gain" 3dB (SPK_GAIN 1) and
 * "Rcv Digital Gain" 32, which its driver writes to AMP_VOL in receiver
 * mode (__max98512_spk_enable, MAX98512_OSM_RCV_L): -16 + 32 * 0.25 = -8 dB
 * digital, +3 dB analogue, -5 dB in all. Here the analogue gain stays at
 * +3 dB, the digital one starts 7 dB below, at -15 dB (-12 dB in all), and
 * tops out at Samsung's -8 dB.
 */
#define MAX98512_RCV_GAIN		1	/* +3 dB */
#define MAX98512_RCV_VOL_MAX		0x20	/* -8 dB */
#define MAX98512_RCV_VOL_DEFAULT	0x04	/* -15 dB */

enum { MAX98512_IN_LEFT, MAX98512_IN_RIGHT, MAX98512_IN_MONO };
enum { MAX98512_MODE_SPEAKER, MAX98512_MODE_RECEIVER };
/* the levels, by the "register" of their controls */
enum { MAX98512_LEVEL_VOL, MAX98512_LEVEL_GAIN, MAX98512_LEVEL_RCV_VOL };

struct max98512_priv {
	struct i2c_client *i2c;
	struct regmap *regmap;
	struct mutex lock;
	bool rev_b;
	unsigned int input;
	unsigned int mode;
	unsigned int vol;		/* the loudspeaker's AMP_VOL */
	unsigned int gain;		/* the loudspeaker's SPK_GAIN */
	unsigned int rcv_vol;		/* the earpiece's AMP_VOL */
};

/* ---- register access ---------------------------------------------------- */

static unsigned int max98512_remap(const struct max98512_priv *max98512,
				   unsigned int reg)
{
	if (!max98512->rev_b)
		return reg;

	switch (reg) {
	case MAX98512_R0020_PCM_MODE_CFG ... MAX98512_R0028_ICC_RX_EN_B:
		return reg + 3;
	case MAX98512_R002B_ICC_TX_EN_A ... MAX98512_R004C_MEAS_ADC_CH2_READ:
		return reg + 1;
	case MAX98512_R004F_BROWNOUT_STATUS ... MAX98512_R0053_BROWNOUT_LVL_HOLD:
		return reg + 2;
	case MAX98512_R0058_BROWNOUT_LVL1_THRESH ... MAX98512_R005F_BROWNOUT_AMP1_CLIP_MODE:
		return reg - 2;
	case MAX98512_R0070_BROWNOUT_LVL1_CUR_LIMIT ... MAX98512_R007F_BROWNOUT_LVL4_AMP1_CTRL3:
		return reg - 18;
	case MAX98512_R0080_ENV_TRACK_VOUT_HEADROOM ... MAX98512_R008D_IVADC_BYPASS:
		return reg - 13;
	case MAX98512_R0400_GLOBAL_SHDN:
		return MAX98512B_R0500_GLOBAL_SHDN;
	case MAX98512_R0401_SOFT_RESET:
		return MAX98512B_R0501_SOFT_RESET;
	case MAX98512_R0402_REV_ID:
		return MAX98512B_R0600_REV_ID;
	default:
		return reg;
	}
}

static int max98512_raw_read(struct i2c_client *i2c, unsigned int reg,
			     unsigned int *val)
{
	u8 addr[2] = { reg >> 8, reg & 0xff };
	u8 data;
	struct i2c_msg msgs[2] = {
		{ .addr = i2c->addr, .len = 2, .buf = addr },
		{ .addr = i2c->addr, .flags = I2C_M_RD, .len = 1, .buf = &data },
	};
	int ret;

	ret = i2c_transfer(i2c->adapter, msgs, ARRAY_SIZE(msgs));
	if (ret < 0)
		return ret;
	if (ret != ARRAY_SIZE(msgs))
		return -EIO;
	*val = data;
	return 0;
}

static int max98512_raw_write(struct i2c_client *i2c, unsigned int reg,
			      unsigned int val)
{
	u8 buf[3] = { reg >> 8, reg & 0xff, val };
	int ret;

	ret = i2c_master_send(i2c, buf, sizeof(buf));
	if (ret < 0)
		return ret;
	return ret == sizeof(buf) ? 0 : -EIO;
}

static int max98512_reg_read(void *context, unsigned int reg,
			     unsigned int *val)
{
	struct max98512_priv *max98512 = context;

	return max98512_raw_read(max98512->i2c,
				 max98512_remap(max98512, reg), val);
}

static int max98512_reg_write(void *context, unsigned int reg,
			      unsigned int val)
{
	struct max98512_priv *max98512 = context;

	return max98512_raw_write(max98512->i2c,
				  max98512_remap(max98512, reg), val);
}

static bool max98512_readable_reg(struct device *dev, unsigned int reg)
{
	switch (reg) {
	case MAX98512_R0001_INT_RAW1 ... MAX98512_R0028_ICC_RX_EN_B:
	case MAX98512_R002B_ICC_TX_EN_A ... MAX98512_R004C_MEAS_ADC_CH2_READ:
	case MAX98512_R004E_SQUELCH ... MAX98512_R0053_BROWNOUT_LVL_HOLD:
	case MAX98512_R0058_BROWNOUT_LVL1_THRESH ... MAX98512_R005F_BROWNOUT_AMP1_CLIP_MODE:
	case MAX98512_R0070_BROWNOUT_LVL1_CUR_LIMIT ... MAX98512_R008D_IVADC_BYPASS:
	case MAX98512_R0400_GLOBAL_SHDN ... MAX98512_R0402_REV_ID:
		return true;
	default:
		return false;
	}
}

static const struct regmap_config max98512_regmap = {
	.reg_bits = 16,
	.val_bits = 8,
	.max_register = MAX98512_R0402_REV_ID,
	.reg_read = max98512_reg_read,
	.reg_write = max98512_reg_write,
	.readable_reg = max98512_readable_reg,
	.cache_type = REGCACHE_NONE,
};

/* ---- input and mode ----------------------------------------------------- */

static const struct {
	u8 rx_en, mix_a, mix_b;
} max98512_inputs[] = {
	[MAX98512_IN_LEFT]  = { 0x01, 0x00, 0x00 },	/* slot 0 */
	[MAX98512_IN_RIGHT] = { 0x02, 0x41, 0x01 },	/* slot 1 */
	[MAX98512_IN_MONO]  = { 0x03, 0x80, 0x01 },	/* (slot 0 + slot 1) / 2 */
};

static int max98512_apply_input(struct max98512_priv *max98512)
{
	unsigned int i = max98512->input;
	int ret;

	ret = regmap_write(max98512->regmap, MAX98512_R0018_PCM_RX_EN_A,
			   max98512_inputs[i].rx_en);
	ret = ret ?: regmap_write(max98512->regmap,
				  MAX98512_R0025_PCM_TO_SPK_MONOMIX_A,
				  max98512_inputs[i].mix_a);
	return ret ?: regmap_write(max98512->regmap,
				   MAX98512_R0026_PCM_TO_SPK_MONOMIX_B,
				   max98512_inputs[i].mix_b);
}

/* the levels of the mode the chip is in */
static int max98512_apply_levels(struct max98512_priv *max98512)
{
	bool rcv = max98512->mode == MAX98512_MODE_RECEIVER;
	int ret;

	ret = regmap_update_bits(max98512->regmap, MAX98512_R0035_AMP_VOL_CTRL,
				 MAX98512_AMP_VOL_MASK,
				 rcv ? min(max98512->rcv_vol, MAX98512_RCV_VOL_MAX) :
				       min(max98512->vol, MAX98512_VOL_MAX));
	return ret ?: regmap_update_bits(max98512->regmap,
					 MAX98512_R003A_SPK_GAIN,
					 MAX98512_SPK_PCM_GAIN_MASK,
					 rcv ? MAX98512_RCV_GAIN :
					       min(max98512->gain, MAX98512_GAIN_MAX));
}

/* into receiver mode at the lower levels first, out of it before raising them */
static int max98512_apply_mode(struct max98512_priv *max98512)
{
	bool rcv = max98512->mode == MAX98512_MODE_RECEIVER;
	int ret = 0;

	if (rcv)
		ret = max98512_apply_levels(max98512);
	ret = ret ?: regmap_update_bits(max98512->regmap, MAX98512_R0038_AMP_EN,
					MAX98512_DEM_EN | MAX98512_DEM_OFF_TRIM,
					rcv ? MAX98512_DEM_OFF_TRIM :
					      MAX98512_DEM_EN);
	if (!rcv)
		ret = ret ?: max98512_apply_levels(max98512);
	return ret;
}

static unsigned int *max98512_level(struct max98512_priv *max98512,
				    unsigned int which)
{
	switch (which) {
	case MAX98512_LEVEL_VOL:
		return &max98512->vol;
	case MAX98512_LEVEL_GAIN:
		return &max98512->gain;
	default:
		return &max98512->rcv_vol;
	}
}

static int max98512_level_get(struct snd_kcontrol *kcontrol,
			      struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct max98512_priv *max98512 = snd_soc_component_get_drvdata(component);
	struct soc_mixer_control *mc =
		(struct soc_mixer_control *)kcontrol->private_value;

	mutex_lock(&max98512->lock);
	ucontrol->value.integer.value[0] = *max98512_level(max98512, mc->reg);
	mutex_unlock(&max98512->lock);
	return 0;
}

/* stored for its mode, written to the chip only in that mode */
static int max98512_level_put(struct snd_kcontrol *kcontrol,
			      struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct max98512_priv *max98512 = snd_soc_component_get_drvdata(component);
	struct soc_mixer_control *mc =
		(struct soc_mixer_control *)kcontrol->private_value;
	unsigned int *level = max98512_level(max98512, mc->reg);
	unsigned int old;
	bool active;
	long val = ucontrol->value.integer.value[0];
	int ret, restore;

	mutex_lock(&max98512->lock);
	if (val < 0 || val > mc->max) {
		ret = -EINVAL;
		goto out;
	}
	if (val == *level) {
		ret = 0;
		goto out;
	}

	old = *level;
	*level = val;
	active = max98512->mode == MAX98512_MODE_RECEIVER ?
		 mc->reg == MAX98512_LEVEL_RCV_VOL :
		 mc->reg != MAX98512_LEVEL_RCV_VOL;
	if (!active) {
		ret = 1;
		goto out;
	}

	ret = max98512_apply_levels(max98512);
	if (ret < 0) {
		*level = old;
		restore = max98512_apply_levels(max98512);
		if (restore < 0)
			dev_err(component->dev,
				"failed to restore amplifier levels: %d\n",
				restore);
		goto out;
	}
	ret = 1;
out:
	mutex_unlock(&max98512->lock);
	return ret;
}

static const char * const max98512_input_text[] = { "Left", "Right", "Mono" };
static const char * const max98512_mode_text[] = { "Speaker", "Receiver" };

static SOC_ENUM_SINGLE_EXT_DECL(max98512_input_enum, max98512_input_text);
static SOC_ENUM_SINGLE_EXT_DECL(max98512_mode_enum, max98512_mode_text);

static int max98512_input_get(struct snd_kcontrol *kcontrol,
			      struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct max98512_priv *max98512 = snd_soc_component_get_drvdata(component);

	mutex_lock(&max98512->lock);
	ucontrol->value.enumerated.item[0] = max98512->input;
	mutex_unlock(&max98512->lock);
	return 0;
}

static int max98512_input_put(struct snd_kcontrol *kcontrol,
			      struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct max98512_priv *max98512 = snd_soc_component_get_drvdata(component);
	unsigned int val = ucontrol->value.enumerated.item[0];
	unsigned int old;
	int ret, restore;

	mutex_lock(&max98512->lock);
	if (val >= ARRAY_SIZE(max98512_input_text)) {
		ret = -EINVAL;
		goto out;
	}
	if (val == max98512->input) {
		ret = 0;
		goto out;
	}

	old = max98512->input;
	max98512->input = val;
	ret = max98512_apply_input(max98512);
	if (ret < 0) {
		max98512->input = old;
		restore = max98512_apply_input(max98512);
		if (restore < 0)
			dev_err(component->dev,
				"failed to restore input routing: %d\n",
				restore);
		goto out;
	}
	ret = 1;
out:
	mutex_unlock(&max98512->lock);
	return ret;
}

static int max98512_mode_get(struct snd_kcontrol *kcontrol,
			     struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct max98512_priv *max98512 = snd_soc_component_get_drvdata(component);

	mutex_lock(&max98512->lock);
	ucontrol->value.enumerated.item[0] = max98512->mode;
	mutex_unlock(&max98512->lock);
	return 0;
}

static int max98512_mode_put(struct snd_kcontrol *kcontrol,
			     struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct max98512_priv *max98512 = snd_soc_component_get_drvdata(component);
	unsigned int val = ucontrol->value.enumerated.item[0];
	unsigned int old;
	int ret, restore;

	mutex_lock(&max98512->lock);
	if (val >= ARRAY_SIZE(max98512_mode_text)) {
		ret = -EINVAL;
		goto out;
	}
	if (val == max98512->mode) {
		ret = 0;
		goto out;
	}

	old = max98512->mode;
	max98512->mode = val;
	ret = max98512_apply_mode(max98512);
	if (ret < 0) {
		max98512->mode = old;
		restore = max98512_apply_mode(max98512);
		if (restore < 0)
			dev_err(component->dev,
				"failed to restore amplifier mode: %d\n",
				restore);
		goto out;
	}
	ret = 1;
out:
	mutex_unlock(&max98512->lock);
	return ret;
}

/* ---- controls and DAPM -------------------------------------------------- */

static DECLARE_TLV_DB_SCALE(max98512_digital_tlv, -1600, 25, 0);
static DECLARE_TLV_DB_SCALE(max98512_spk_tlv, 0, 300, 0);

static const struct snd_kcontrol_new max98512_controls[] = {
	SOC_SINGLE_EXT_TLV("Digital Volume", MAX98512_LEVEL_VOL, 0,
			   MAX98512_VOL_MAX, 0, max98512_level_get,
			   max98512_level_put, max98512_digital_tlv),
	SOC_SINGLE_EXT_TLV("Speaker Volume", MAX98512_LEVEL_GAIN, 0,
			   MAX98512_GAIN_MAX, 0, max98512_level_get,
			   max98512_level_put, max98512_spk_tlv),
	SOC_SINGLE_EXT_TLV("Receiver Volume", MAX98512_LEVEL_RCV_VOL, 0,
			   MAX98512_RCV_VOL_MAX, 0, max98512_level_get,
			   max98512_level_put, max98512_digital_tlv),
	SOC_SINGLE("DC Blocker Switch", MAX98512_R0036_AMP_DSP_CFG, 0, 1, 0),
	SOC_ENUM_EXT("Input", max98512_input_enum,
		     max98512_input_get, max98512_input_put),
	SOC_ENUM_EXT("Mode", max98512_mode_enum,
		     max98512_mode_get, max98512_mode_put),
};

static int max98512_dac_event(struct snd_soc_dapm_widget *w,
			      struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *component = snd_soc_dapm_to_component(w->dapm);
	struct max98512_priv *max98512 = snd_soc_component_get_drvdata(component);
	int ret, restore;

	mutex_lock(&max98512->lock);
	switch (event) {
	case SND_SOC_DAPM_POST_PMU:
		ret = snd_soc_component_update_bits(component,
						    MAX98512_R0038_AMP_EN,
						    MAX98512_AMP_EN,
						    MAX98512_AMP_EN);
		if (ret < 0)
			goto out;
		ret = snd_soc_component_update_bits(component,
						    MAX98512_R0400_GLOBAL_SHDN,
						    MAX98512_GLOBAL_EN,
						    MAX98512_GLOBAL_EN);
		if (ret < 0) {
			restore = snd_soc_component_update_bits(component,
								MAX98512_R0038_AMP_EN,
								MAX98512_AMP_EN, 0);
			if (restore < 0)
				dev_err(component->dev,
					"failed to disable amplifier after power-up error: %d\n",
					restore);
			goto out;
		}
		break;
	case SND_SOC_DAPM_PRE_PMD:
		ret = snd_soc_component_update_bits(component,
						    MAX98512_R0400_GLOBAL_SHDN,
						    MAX98512_GLOBAL_EN, 0);
		restore = snd_soc_component_update_bits(component,
							MAX98512_R0038_AMP_EN,
							MAX98512_AMP_EN, 0);
		if (ret >= 0)
			ret = restore;
		usleep_range(15000, 16000);
		break;
	default:
		ret = 0;
		break;
	}
out:
	mutex_unlock(&max98512->lock);
	return ret < 0 ? ret : 0;
}

static const struct snd_soc_dapm_widget max98512_dapm_widgets[] = {
	SND_SOC_DAPM_DAC_E("Amp Enable", "HiFi Playback", SND_SOC_NOPM, 0, 0,
			   max98512_dac_event,
			   SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_PRE_PMD),
	SND_SOC_DAPM_OUTPUT("SPK"),
};

static const struct snd_soc_dapm_route max98512_dapm_routes[] = {
	{ "SPK", NULL, "Amp Enable" },
};

/* ---- DAI ---------------------------------------------------------------- */

static int max98512_dai_set_fmt(struct snd_soc_dai *dai, unsigned int fmt)
{
	struct snd_soc_component *component = dai->component;
	struct max98512_priv *max98512 = snd_soc_component_get_drvdata(component);
	unsigned int format, invert = 0;
	int ret;

	/* the chip can provide the clocks from an MCLK; no board does that */
	if ((fmt & SND_SOC_DAIFMT_CLOCK_PROVIDER_MASK) != SND_SOC_DAIFMT_CBC_CFC)
		return -EINVAL;

	switch (fmt & SND_SOC_DAIFMT_INV_MASK) {
	case SND_SOC_DAIFMT_NB_NF:
		break;
	case SND_SOC_DAIFMT_IB_NF:
		invert = MAX98512_PCM_MODE_CFG_PCM_BCLKEDGE;
		break;
	default:
		return -EINVAL;
	}

	switch (fmt & SND_SOC_DAIFMT_FORMAT_MASK) {
	case SND_SOC_DAIFMT_I2S:
		format = MAX98512_PCM_FORMAT_I2S;
		break;
	case SND_SOC_DAIFMT_LEFT_J:
		format = MAX98512_PCM_FORMAT_LJ;
		break;
	default:
		return -EINVAL;
	}

	mutex_lock(&max98512->lock);
	ret = snd_soc_component_update_bits(component, MAX98512_R0021_PCM_MASTER_MODE,
					    MAX98512_PCM_MASTER_MODE_MASK, 0);
	if (ret >= 0)
		ret = snd_soc_component_update_bits(component,
						    MAX98512_R0020_PCM_MODE_CFG,
						    MAX98512_PCM_MODE_CFG_PCM_BCLKEDGE |
						    MAX98512_PCM_MODE_CFG_FORMAT_MASK,
						    invert |
						    format << MAX98512_PCM_MODE_CFG_FORMAT_SHIFT);
	if (ret >= 0)
		ret = snd_soc_component_update_bits(component,
						    MAX98512_R0039_SPK_SRC_SEL,
						    MAX98512_SPK_SRC_MASK, 0);
	if (ret >= 0)
		ret = snd_soc_component_update_bits(component,
						    MAX98512_R0034_PDM_RX_CTRL,
						    BIT(0), 0);
	mutex_unlock(&max98512->lock);
	return ret < 0 ? ret : 0;
}

static const unsigned int max98512_rates[] = {
	8000, 11025, 12000, 16000, 22050, 24000, 32000, 44100, 48000,
};

static int max98512_dai_hw_params(struct snd_pcm_substream *substream,
				  struct snd_pcm_hw_params *params,
				  struct snd_soc_dai *dai)
{
	struct snd_soc_component *component = dai->component;
	struct max98512_priv *max98512 = snd_soc_component_get_drvdata(component);
	unsigned int width = params_width(params);
	unsigned int ratio, chansz, sr;
	int ret;

	switch (width) {
	case 16:
		chansz = MAX98512_PCM_MODE_CFG_CHANSZ_16;
		break;
	case 24:
		chansz = MAX98512_PCM_MODE_CFG_CHANSZ_24;
		break;
	case 32:
		chansz = MAX98512_PCM_MODE_CFG_CHANSZ_32;
		break;
	default:
		return -EINVAL;
	}

	for (sr = 0; sr < ARRAY_SIZE(max98512_rates); sr++)
		if (max98512_rates[sr] == params_rate(params))
			break;
	if (sr == ARRAY_SIZE(max98512_rates))
		return -EINVAL;

	/* I2S and left justified carry two slots, mono included */
	ratio = 2 * width;
	switch (ratio) {
	case 32:
	case 48:
	case 64:
		break;
	default:
		return -EINVAL;
	}

	mutex_lock(&max98512->lock);
	ret = snd_soc_component_update_bits(component,
					    MAX98512_R0020_PCM_MODE_CFG,
					    MAX98512_PCM_MODE_CFG_CHANSZ_MASK,
					    chansz);
	if (ret >= 0)
		ret = snd_soc_component_update_bits(component,
						    MAX98512_R0022_PCM_CLK_SETUP,
						    MAX98512_PCM_CLK_SETUP_BSEL_MASK,
						    ratio / 16);
	if (ret >= 0)
		ret = snd_soc_component_update_bits(component,
						    MAX98512_R0023_PCM_SR_SETUP1,
						    MAX98512_PCM_SR_SET1_SR_MASK, sr);
	if (ret >= 0)
		ret = snd_soc_component_write(component,
					       MAX98512_R0024_PCM_SR_SETUP2,
					       sr << MAX98512_PCM_SR_SET2_SR_SHIFT | sr);
	mutex_unlock(&max98512->lock);
	return ret < 0 ? ret : 0;
}

static const struct snd_soc_dai_ops max98512_dai_ops = {
	.set_fmt = max98512_dai_set_fmt,
	.hw_params = max98512_dai_hw_params,
};

static struct snd_soc_dai_driver max98512_dai = {
	.name = "max98512-aif1",
	.playback = {
		.stream_name = "HiFi Playback",
		.channels_min = 1,
		.channels_max = 2,
		.rates = SNDRV_PCM_RATE_8000_48000,
		.formats = SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S24_LE |
			   SNDRV_PCM_FMTBIT_S32_LE,
	},
	.ops = &max98512_dai_ops,
};

static const struct snd_soc_component_driver max98512_component = {
	.controls = max98512_controls,
	.num_controls = ARRAY_SIZE(max98512_controls),
	.dapm_widgets = max98512_dapm_widgets,
	.num_dapm_widgets = ARRAY_SIZE(max98512_dapm_widgets),
	.dapm_routes = max98512_dapm_routes,
	.num_dapm_routes = ARRAY_SIZE(max98512_dapm_routes),
	.use_pmdown_time = 1,
	.endianness = 1,
};

/* ---- set-up ------------------------------------------------------------- */

static const struct reg_sequence max98512_init_seq[] = {
	/* no current/voltage measurement: nothing reads it */
	{ MAX98512_R003C_MEAS_EN, 0x00 },
	/* the measurement ADC (battery, boost output, temperature) */
	{ MAX98512_R0041_MEAS_ADC_CFG, 0x07 },
	{ MAX98512_R0042_MEAS_ADC_BASE_MSB, 0x00 },
	{ MAX98512_R0043_MEAS_ADC_BASE_LSB, 0x0b },
	{ MAX98512_R0044_ADC_CH0_DIVIDE, 0x02 },
	{ MAX98512_R0045_ADC_CH1_DIVIDE, 0x02 },
	{ MAX98512_R0046_ADC_CH2_DIVIDE, 0x02 },
	{ MAX98512_R0047_ADC_CH0_FILT_CFG, 0x0c },
	{ MAX98512_R0048_ADC_CH1_FILT_CFG, 0x0c },
	{ MAX98512_R0049_ADC_CH2_FILT_CFG, 0x0c },
	/* its own data output (the measurement slots): high impedance */
	{ MAX98512_R001A_PCM_TX_EN_A, 0x00 },
	{ MAX98512_R001B_PCM_TX_EN_B, 0x00 },
	{ MAX98512_R001C_PCM_TX_HIZ_CTRL_A, 0xff },
	{ MAX98512_R001D_PCM_TX_HIZ_CTRL_B, 0xff },
	/* I2S, 16 bits a slot, 32 bit clocks a frame, 48 kHz, clock consumer */
	{ MAX98512_R0020_PCM_MODE_CFG, 0x40 },
	{ MAX98512_R0021_PCM_MASTER_MODE, 0x00 },
	{ MAX98512_R0022_PCM_CLK_SETUP, 0x02 },
	{ MAX98512_R0023_PCM_SR_SETUP1, 0x08 },
	{ MAX98512_R0024_PCM_SR_SETUP2, 0x88 },
	/* AMP_VOL and SPK_GAIN: max98512_apply_mode() */
	/* DC blockers on the output and on the measurement */
	{ MAX98512_R0036_AMP_DSP_CFG, 0x01 },
	{ MAX98512_R003D_MEAS_DSP_CFG, 0xf7 },
	/* boost: out of bypass (BYPASS_2 set per revision), output, limits */
	{ MAX98512_R0086_BOOST_BYPASS_1, 0x05 },
	{ MAX98512_R0088_BOOST_BYPASS_3, 0x01 },
	{ MAX98512_R003E_BOOST_CTRL0, MAX98512_BOOST_VOUT },
	{ MAX98512_R0040_BOOST_CTRL1, 0x3e },
	{ MAX98512_R003F_BOOST_CTRL3, 0x01 },
	{ MAX98512_R0084_ENV_TRACK_CTRL, 0x00 },
	{ MAX98512_R004E_SQUELCH, 0x10 },
	{ MAX98512_R0050_BROWNOUT_EN, 0x00 },
	{ MAX98512_R0011_CLK_MON, 0x00 },
};

/* Samsung's extra set-up for the second revision */
static const struct reg_sequence max98512b_init_seq[] = {
	{ MAX98512_R000A_INT_EN1, 0x00 },
	{ MAX98512_R000B_INT_EN2, 0x00 },
	{ MAX98512_R0010_IRQ_CTRL, 0x00 },
	{ MAX98512_R003B_SSM_CFG, 0x05 },
	{ MAX98512_R005E_BROWNOUT_AMP_GAIN_ATK_REL, 0x00 },
	{ MAX98512_R0081_ENV_TRACK_BOOST_VOUT_DELAY, 0x00 },
	{ MAX98512_R0082_ENV_TRACK_REL_RATE, 0x00 },
	{ MAX98512_R0083_ENV_TRACK_HOLD_RATE, 0x00 },
};

static int max98512_detect(struct max98512_priv *max98512)
{
	struct device *dev = &max98512->i2c->dev;
	unsigned int id;
	int ret;

	ret = max98512_raw_read(max98512->i2c, MAX98512_R0402_REV_ID, &id);
	if (ret)
		return dev_err_probe(dev, ret, "no answer at %#x\n",
				     max98512->i2c->addr);
	if (id >= MAX98512_REV_ID_MIN) {
		dev_info(dev, "MAX98512, revision ID %#04x\n", id);
		return 0;
	}

	ret = max98512_raw_read(max98512->i2c, MAX98512B_R0600_REV_ID, &id);
	if (ret)
		return dev_err_probe(dev, ret, "revision B ID read failed\n");
	if (id < MAX98512_REV_ID_MIN)
		return dev_err_probe(dev, -ENODEV, "unknown revision ID %#04x\n",
				     id);
	max98512->rev_b = true;
	dev_info(dev, "MAX98512 revision B, ID %#04x\n", id);
	return 0;
}

static int max98512_init(struct max98512_priv *max98512)
{
	struct regmap *map = max98512->regmap;
	int ret;

	ret = regmap_write(map, MAX98512_R0401_SOFT_RESET, MAX98512_SOFT_RESET);
	if (ret)
		return ret;
	usleep_range(20000, 30000);

	ret = regmap_multi_reg_write(map, max98512_init_seq,
				     ARRAY_SIZE(max98512_init_seq));
	if (ret)
		return ret;
	/* the first revision's "bypass off", the second's "automatic" */
	ret = regmap_write(map, MAX98512_R0087_BOOST_BYPASS_2,
			   max98512->rev_b ? 0x00 : 0x02);
	if (ret)
		return ret;
	if (max98512->rev_b) {
		ret = regmap_multi_reg_write(map, max98512b_init_seq,
					     ARRAY_SIZE(max98512b_init_seq));
		if (ret)
			return ret;
	}

	/* amplifier off and out of global enable until a stream needs it */
	ret = regmap_write(map, MAX98512_R0400_GLOBAL_SHDN, 0);
	ret = ret ?: regmap_write(map, MAX98512_R0038_AMP_EN, 0);
	ret = ret ?: max98512_apply_input(max98512);
	return ret ?: max98512_apply_mode(max98512);
}

static int max98512_i2c_probe(struct i2c_client *i2c)
{
	struct device *dev = &i2c->dev;
	struct max98512_priv *max98512;
	u32 val;
	int ret;

	max98512 = devm_kzalloc(dev, sizeof(*max98512), GFP_KERNEL);
	if (!max98512)
		return -ENOMEM;
	max98512->i2c = i2c;
	mutex_init(&max98512->lock);
	max98512->input = MAX98512_IN_MONO;
	max98512->vol = MAX98512_VOL_DEFAULT;
	max98512->gain = MAX98512_GAIN_DEFAULT;
	max98512->rcv_vol = MAX98512_RCV_VOL_DEFAULT;
	if (!device_property_read_u32(dev, "maxim,input", &val) &&
	    val < ARRAY_SIZE(max98512_input_text))
		max98512->input = val;
	i2c_set_clientdata(i2c, max98512);

	ret = max98512_detect(max98512);
	if (ret)
		return ret;

	max98512->regmap = devm_regmap_init(dev, NULL, max98512,
					    &max98512_regmap);
	if (IS_ERR(max98512->regmap))
		return dev_err_probe(dev, PTR_ERR(max98512->regmap),
				     "regmap\n");

	ret = max98512_init(max98512);
	if (ret)
		return dev_err_probe(dev, ret, "set-up failed\n");

	return devm_snd_soc_register_component(dev, &max98512_component,
					       &max98512_dai, 1);
}

static void max98512_i2c_remove(struct i2c_client *i2c)
{
	struct max98512_priv *max98512 = i2c_get_clientdata(i2c);

	mutex_lock(&max98512->lock);
	regmap_write(max98512->regmap, MAX98512_R0400_GLOBAL_SHDN, 0);
	regmap_write(max98512->regmap, MAX98512_R0038_AMP_EN, 0);
	mutex_unlock(&max98512->lock);
}

static const struct i2c_device_id max98512_i2c_id[] = {
	{ "max98512" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, max98512_i2c_id);

static const struct of_device_id max98512_of_match[] = {
	{ .compatible = "maxim,max98512" },
	{ }
};
MODULE_DEVICE_TABLE(of, max98512_of_match);

static struct i2c_driver max98512_i2c_driver = {
	.driver = {
		.name = "max98512",
		.of_match_table = max98512_of_match,
	},
	.probe = max98512_i2c_probe,
	.remove = max98512_i2c_remove,
	.id_table = max98512_i2c_id,
};
module_i2c_driver(max98512_i2c_driver);

MODULE_DESCRIPTION("ASoC MAX98512 speaker amplifier driver");
MODULE_LICENSE("GPL");
