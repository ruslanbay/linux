// SPDX-License-Identifier: GPL-2.0
/*
 * Samsung S5K2L3 (12 MP dual-pixel with stacked DRAM, rear camera of the
 * Galaxy S9) and S5K3H1 (8 MP, its front camera).
 *
 * The S10e's s5k3p9 driver, for the S9's sensors: the same register model,
 * each sensor with its own tables and power order, all of them from
 * Samsung's 4.9 kernel for the S9 (fimc-is-cis-2l3-setB.h, which matches the
 * 2L3's EVT0.3 revision 0xa5 the S9 has, fimc-is-cis-3h1-setA.h, and the
 * fimc-is-device-module-2l3/3h1.c power sequences).
 *
 * A V4L2 sub-device with one source pad, RAW10. The sensor is powered only
 * while it streams: stream on powers it, loads the stock tables, applies the
 * controls and starts it; stream off stops it and powers it off. A lens
 * (lens-focus in DT) is bound through v4l2_async_register_subdev_sensor(),
 * and is powered while the sensor streams, through its runtime PM.
 *
 * The master clock leaves the SoC on a pin that has to be switched to its
 * CIS_CLK function once the rails are up, and back to a driven-low output
 * when they go down, as stock does: pinctrl states "active" and "default".
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pinctrl/consumer.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/unaligned.h>

#include <media/mipi-csi2.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

struct s5k_reg {
	u16 addr, val;
};

#include "s5k2l3-tables.h"
#include "s5k3h1-tables.h"

#define S5K_REG_MODEL_ID	0x0000
#define S5K_REG_REVISION	0x0002	/* 8 bits */
#define S5K_REG_STREAM		0x0100
#define S5K_REG_CIT		0x0202
#define S5K_REG_AGAIN		0x0204
#define S5K_REG_FLL		0x0340
#define S5K_REG_TEST_PATTERN	0x0600
#define S5K_REG_INDIRECT	0x6f12
#define S5K_DELAY		0xffff
#define S5K_MCLK_HZ		26000000

#define S5K_MAX_SUPPLIES	7
#define S5K_AGAIN_MIN		0x20	/* code = gain x 32 */
#define S5K_AGAIN_MAX		0x200
#define S5K_FLL_MAX		0xffff

struct s5k_mode {
	u32 width, height;
	u32 llp, fll;			/* line length (pixel clocks), frame length (lines) */
	u64 pixel_rate;
	const struct s5k_reg *regs;
	unsigned int n;
	unsigned int link_freq;		/* index into s5k_data.link_freqs */
	u32 cit_margin;			/* lines between the exposure and the frame length */
	const struct s5k_reg *post;	/* after the mode table */
	unsigned int n_post;
};

/* a power-off step: a supply (index into s5k_data.supplies), or S5K_OFF_PINS */
struct s5k_off {
	s8 what;
	u16 delay_us;
};

#define S5K_OFF_PINS	-1	/* MCLK pin to output low, MCLK off, into reset */

struct s5k_data {
	const char *model;			/* the subdev name, which libcamera matches its helper and tuning by */
	/* in the stock power-on order */
	const char *supplies[S5K_MAX_SUPPLIES];
	unsigned int n_supplies;
	struct s5k_off off[S5K_MAX_SUPPLIES + 1];	/* the stock power-off order */
	unsigned int power_on_delay_us;		/* after MCLK starts (after reset, see below) */
	bool reset_after_mclk;			/* MCLK first, then out of reset */
	unsigned int reset_delay_us;		/* after reset, when reset_after_mclk */
	u8 revision;				/* the one the tables are for; 0: any */
	const struct s5k_reg *tnp;		/* soft reset + firmware patch, before the global table */
	unsigned int n_tnp;
	const struct s5k_reg *global;
	unsigned int n_global;
	const struct s5k_mode *modes;
	unsigned int n_modes;
	unsigned int n_pd_modes;		/* the first modes, which send phase detection data on VC1 */
	const struct s5k_reg *pre_stream;	/* right before stream on */
	unsigned int n_pre_stream;
	unsigned int pre_stream_delay_us;
	u32 code;				/* Bayer order as streamed */
	u16 stream_on;				/* 0x0100: mode_select, then 0x0101 orientation */
	bool stream_8bit;			/* 0x0100 alone, 8 bits */
	bool wdr_off;				/* 0x0216 = 0 after stream on (stock, outside WDR) */
	const s64 *link_freqs;			/* Hz: half the lane rate */
	unsigned int n_link_freqs;
	u32 cit_min;				/* coarse integration time, lines */
	/*
	 * embedded data lines on VC0 (DT 0x12) ahead of the image: stock's
	 * configs say so with CSI_MODE_VC_DT and a VC0 EMBEDDED_8BIT input,
	 * and the receiver has to tell them from the image by data type
	 */
	bool embedded;
};

#define S5K_TABLE(t)	(t), ARRAY_SIZE(t)

/*
 * S5K2L3: stock's pixel clock is 1011.111 MHz with line lengths of 824 and
 * up, so a line of most modes is shorter than its width, which V4L2's
 * blanking can not say. Everything is in units of a quarter pixel clock
 * instead (the same line and frame times), as on the S10e's S5K2L4.
 */
#define S5K2L3_PIXEL_RATE	(1011111100ULL * 4)

/* 2054 and 1352 Mbps per lane */
static const s64 s5k2l3_link_freqs[] = { 1027000000, 676000000 };

/* the low-noise readout (LN2) stock turns on after the 30 fps full-size modes of revision 0xa5 */
static const struct s5k_reg s5k2l3_ln2[] = {
	{ 0x0104, 0x0101 }, { 0x6028, 0x2000 }, { 0x602a, 0xb65b }, { 0x6f12, 0x0100 },
	{ 0x0b30, 0x0200 }, { 0x0104, 0x0001 },
};

static const struct s5k_mode s5k2l3_modes[] = {
	/* PD data on VC1 (stock PD_MOD3) */
	{ 4032, 3024, 0x0a50 * 4, 0x31d8, S5K2L3_PIXEL_RATE, S5K_TABLE(s5k2l3_mode_4032x3024), 0, 0x10,
	  S5K_TABLE(s5k2l3_ln2) },							/* 30 fps */
	/* stock's "mode2": no PD data */
	{ 4032, 2268, 0x0670 * 4, 0x27d0, S5K2L3_PIXEL_RATE, S5K_TABLE(s5k2l3_mode_4032x2268_60), 0, 0x18 },	/* 60 fps */
	{ 2016, 1512, 0x0338 * 4, 0x9f00, S5K2L3_PIXEL_RATE, S5K_TABLE(s5k2l3_mode_2016x1512), 1, 0x30 },	/* 30 fps */
	{ 2016, 1134, 0x0338 * 4, 0x9f00, S5K2L3_PIXEL_RATE, S5K_TABLE(s5k2l3_mode_2016x1134), 1, 0x30 },	/* 30 fps */
	{ 1008, 756, 0x0870 * 4, 0x0f30, S5K2L3_PIXEL_RATE, S5K_TABLE(s5k2l3_mode_1008x756), 0, 0x18 },	/* 120 fps */
};

/*
 * Stock NORMAL power-on without the OIS: retention core, analog 2.95 and
 * 2.15 V, core, AF, IO, MIPI; MCLK, 1.5 ms, then out of reset (the S9 shares
 * that line with the OIS: 10 ms).
 */
static const struct s5k_data s5k2l3_data = {
	.model = "s5k2l3",
	.supplies = { "vddret", "avdd", "avdd2", "dvdd", "afvdd", "dovdd", "vddq" },
	.n_supplies = 7,
	/* AF, MIPI, core, analog; MCLK pin and reset; retention core, IO */
	.off = { { 4, 10 }, { 6, 1 }, { 3, 10 }, { 1, 0 }, { 2, 0 }, { S5K_OFF_PINS, 10 },
		 { 0, 100 }, { 5, 10 } },
	.power_on_delay_us = 1500,
	.reset_after_mclk = true,
	.reset_delay_us = 10000,
	.revision = 0xa5,
	.tnp = s5k2l3_tnp,
	.n_tnp = ARRAY_SIZE(s5k2l3_tnp),
	.global = s5k2l3_global,
	.n_global = ARRAY_SIZE(s5k2l3_global),
	.modes = s5k2l3_modes,
	.n_modes = ARRAY_SIZE(s5k2l3_modes),
	.n_pd_modes = 1,
	/*
	 * GRBG, stock's bayer_order for this sensor (fimc-is-cis-2l3.c:
	 * OTF_INPUT_ORDER_BAYER_GR_BG). Its test pattern's colour bars read
	 * as GBRG, but real scenes came out with red and blue swapped so.
	 */
	.code = MEDIA_BUS_FMT_SGRBG10_1X10,
	.stream_on = 0x0103,
	.link_freqs = s5k2l3_link_freqs,
	.n_link_freqs = ARRAY_SIZE(s5k2l3_link_freqs),
	.cit_min = 0x02,
};

/* 1473.3 and 719.3 Mbps per lane */
static const s64 s5k3h1_link_freqs[] = { 736650000, 359650000 };

#define S5K3H1_PIXEL_RATE	403600000ULL

static const struct s5k_mode s5k3h1_modes[] = {
	{ 3264, 2448, 0x13d0, 0x0a5c, S5K3H1_PIXEL_RATE, S5K_TABLE(s5k3h1_mode_3264x2448), 0, 4 },	/* 30 fps */
	{ 3264, 1836, 0x13d0, 0x0a5c, S5K3H1_PIXEL_RATE, S5K_TABLE(s5k3h1_mode_3264x1836), 0, 4 },	/* 30 fps */
	{ 1632, 1224, 0x2970, 0x04f2, S5K3H1_PIXEL_RATE, S5K_TABLE(s5k3h1_mode_1632x1224), 1, 4 },	/* 30 fps */
};

static const struct s5k_reg s5k3h1_pre_stream[] = {
	{ 0x6028, 0x4000 },
};

/* VDD_EXT (S2MPB02 BUCK2), AF, analog, IO, core; out of reset, then MCLK and 9 ms */
static const struct s5k_data s5k3h1_data = {
	.model = "s5k3h1",
	.supplies = { "vddext", "afvdd", "avdd", "dovdd", "dvdd" },
	.n_supplies = 5,
	/* MCLK pin and reset; AF, core, analog, IO, VDD_EXT */
	.off = { { S5K_OFF_PINS, 1 }, { 1, 0 }, { 4, 0 }, { 2, 0 }, { 3, 0 }, { 0, 0 } },
	.power_on_delay_us = 9000,
	.modes = s5k3h1_modes,
	.n_modes = ARRAY_SIZE(s5k3h1_modes),
	.pre_stream = s5k3h1_pre_stream,
	.n_pre_stream = ARRAY_SIZE(s5k3h1_pre_stream),
	.pre_stream_delay_us = 8000,
	.code = MEDIA_BUS_FMT_SGRBG10_1X10,
	.stream_on = 0x01,
	.stream_8bit = true,
	.wdr_off = true,
	.embedded = true,
	.link_freqs = s5k3h1_link_freqs,
	.n_link_freqs = ARRAY_SIZE(s5k3h1_link_freqs),
	.cit_min = 0x02,
};

static const char * const s5k_test_patterns[] = {
	"Disabled",
	"Solid Colour",
	"Colour Bars",
	"Fade To Grey Colour Bars",
	"PN9",
};

struct s5k {
	struct i2c_client *client;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct clk *mclk;
	struct gpio_desc *reset;
	struct pinctrl *pins;
	struct pinctrl_state *pins_active, *pins_idle;
	const struct s5k_data *data;
	struct regulator_bulk_data supplies[S5K_MAX_SUPPLIES];

	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *pixel_rate, *link_freq, *hblank, *vblank, *exposure;

	const struct s5k_mode *mode;
	bool streaming;

	struct device *lens;	/* lens-focus, once found */
	bool lens_on;
};

static inline struct s5k *to_s5k(struct v4l2_subdev *sd)
{
	return container_of(sd, struct s5k, sd);
}

static int s5k_read(struct s5k *s, u16 reg, u8 *buf, int len)
{
	u8 addr[2];
	struct i2c_msg msgs[] = {
		{ .addr = s->client->addr, .len = 2, .buf = addr },
		{ .addr = s->client->addr, .flags = I2C_M_RD, .len = len, .buf = buf },
	};
	int ret;

	put_unaligned_be16(reg, addr);
	ret = i2c_transfer(s->client->adapter, msgs, ARRAY_SIZE(msgs));
	if (ret != ARRAY_SIZE(msgs))
		return ret < 0 ? ret : -EIO;
	return 0;
}

static int s5k_read16(struct s5k *s, u16 reg, u16 *val)
{
	u8 buf[2];
	int ret = s5k_read(s, reg, buf, 2);

	if (!ret)
		*val = get_unaligned_be16(buf);
	return ret;
}

static int s5k_read8(struct s5k *s, u16 reg, u8 *val)
{
	return s5k_read(s, reg, val, 1);
}

static int s5k_write(struct s5k *s, u16 reg, const u16 *vals, int n)
{
	u8 *buf;
	int i, ret;

	buf = kmalloc(2 + 2 * n, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;
	put_unaligned_be16(reg, buf);
	for (i = 0; i < n; i++)
		put_unaligned_be16(vals[i], buf + 2 + 2 * i);
	ret = i2c_master_send(s->client, buf, 2 + 2 * n);
	kfree(buf);
	if (ret < 0)
		return ret;
	return ret == 2 + 2 * n ? 0 : -EIO;
}

static int s5k_write16(struct s5k *s, u16 reg, u16 val)
{
	return s5k_write(s, reg, &val, 1);
}

static int s5k_write8(struct s5k *s, u16 reg, u8 val)
{
	u8 buf[3];
	int ret;

	put_unaligned_be16(reg, buf);
	buf[2] = val;
	ret = i2c_master_send(s->client, buf, 3);
	if (ret < 0)
		return ret;
	return ret == 3 ? 0 : -EIO;
}

/* the S10e's bus timed out on longer messages: single writes until bursts are proven here */
static uint burst_max = 1;
module_param(burst_max, uint, 0644);
MODULE_PARM_DESC(burst_max, "words per 0x6f12 burst (the pointer auto-increments)");

/* runs of 0x6f12 writes go out as bursts, as the stock driver sends them */
static int s5k_write_table(struct s5k *s, const struct s5k_reg *t, int n)
{
	u16 burst[300];
	int i, j, ret;

	for (i = 0; i < n; i = j) {
		j = i + 1;
		if (t[i].addr == S5K_DELAY) {
			usleep_range(t[i].val, t[i].val + 100);
			continue;
		}
		if (t[i].addr != S5K_REG_INDIRECT) {
			ret = s5k_write16(s, t[i].addr, t[i].val);
		} else {
			burst[0] = t[i].val;
			while (j < n && t[j].addr == S5K_REG_INDIRECT &&
			       j - i < min_t(uint, ARRAY_SIZE(burst), max(burst_max, 1U))) {
				burst[j - i] = t[j].val;
				j++;
			}
			ret = s5k_write(s, S5K_REG_INDIRECT, burst, j - i);
		}
		if (ret) {
			dev_err(&s->client->dev, "write %#06x (entry %d): %d\n", t[i].addr, i, ret);
			return ret;
		}
	}
	return 0;
}

static void s5k_mclk_pins(struct s5k *s, bool on)
{
	struct pinctrl_state *st = on ? s->pins_active : s->pins_idle;

	if (st && pinctrl_select_state(s->pins, st))
		dev_warn(&s->client->dev, "mclk pins %s\n", on ? "on" : "off");
}

static int s5k_power_on(struct s5k *s)
{
	int i, ret;

	gpiod_set_value_cansleep(s->reset, 1);
	for (i = 0; i < s->data->n_supplies; i++) {
		ret = regulator_enable(s->supplies[i].consumer);
		if (ret)
			goto err_reg;
	}
	usleep_range(1000, 1100);
	if (!s->data->reset_after_mclk)
		gpiod_set_value_cansleep(s->reset, 0);
	ret = clk_prepare_enable(s->mclk);
	if (ret)
		goto err_reset;
	s5k_mclk_pins(s, true);
	usleep_range(s->data->power_on_delay_us, s->data->power_on_delay_us + 400);
	if (s->data->reset_after_mclk) {
		gpiod_set_value_cansleep(s->reset, 0);
		usleep_range(s->data->reset_delay_us, s->data->reset_delay_us + 400);
	}
	return 0;

err_reset:
	gpiod_set_value_cansleep(s->reset, 1);
err_reg:
	while (--i >= 0)
		regulator_disable(s->supplies[i].consumer);
	return ret;
}

static void s5k_power_off(struct s5k *s)
{
	const struct s5k_off *o = s->data->off;
	int i;

	for (i = 0; i < s->data->n_supplies + 1; i++, o++) {
		if (o->what == S5K_OFF_PINS) {
			s5k_mclk_pins(s, false);
			clk_disable_unprepare(s->mclk);
			gpiod_set_value_cansleep(s->reset, 1);
		} else {
			regulator_disable(s->supplies[o->what].consumer);
		}
		if (o->delay_us)
			usleep_range(o->delay_us, o->delay_us + 10);
	}
}

static void s5k_lens_get(struct s5k *s)
{
	if (!s->lens) {
		struct device_node *np = of_parse_phandle(s->client->dev.of_node, "lens-focus", 0);
		struct i2c_client *c = np ? of_find_i2c_device_by_node(np) : NULL;

		of_node_put(np);
		if (!c)
			return;
		s->lens = &c->dev;
	}
	/* fails while no driver has the lens: the sensor streams without it */
	s->lens_on = !pm_runtime_resume_and_get(s->lens);
}

/*
 * At once, not later: the lens parks while its rails are still on, and its
 * references to them are gone before the sensor's power-off order starts.
 */
static void s5k_lens_put(struct s5k *s)
{
	if (s->lens_on)
		pm_runtime_put_sync(s->lens);
	s->lens_on = false;
}

/* the exposure range follows the frame length */
static void s5k_update_exposure_range(struct s5k *s)
{
	u32 fll = s->mode->height + s->vblank->val;
	u32 max = fll - s->mode->cit_margin;

	__v4l2_ctrl_modify_range(s->exposure, s->data->cit_min, max, 1,
				 min_t(u32, s->exposure->val, max));
}

static int s5k_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct s5k *s = container_of(ctrl->handler, struct s5k, ctrls);
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK)
		s5k_update_exposure_range(s);

	if (!s->streaming)
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		ret = s5k_write16(s, S5K_REG_CIT, ctrl->val);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = s5k_write16(s, S5K_REG_AGAIN, ctrl->val);
		break;
	case V4L2_CID_VBLANK:
		ret = s5k_write16(s, S5K_REG_FLL, s->mode->height + ctrl->val);
		break;
	case V4L2_CID_TEST_PATTERN:
		ret = s5k_write16(s, S5K_REG_TEST_PATTERN, ctrl->val);
		break;
	default:
		break;
	}
	return ret;
}

static const struct v4l2_ctrl_ops s5k_ctrl_ops = {
	.s_ctrl = s5k_set_ctrl,
};

/* blanking and pixel rate for a new mode */
static void s5k_update_mode_ctrls(struct s5k *s)
{
	const struct s5k_mode *m = s->mode;
	u32 vblank = m->fll - m->height;

	__v4l2_ctrl_modify_range(s->pixel_rate, m->pixel_rate, m->pixel_rate, 1, m->pixel_rate);
	__v4l2_ctrl_s_ctrl(s->link_freq, m->link_freq);
	__v4l2_ctrl_modify_range(s->hblank, m->llp - m->width, m->llp - m->width, 1,
				 m->llp - m->width);
	__v4l2_ctrl_modify_range(s->vblank, vblank, S5K_FLL_MAX - m->height, 1, vblank);
	__v4l2_ctrl_s_ctrl(s->vblank, vblank);
	s5k_update_exposure_range(s);
}

static int s5k_init_ctrls(struct s5k *s)
{
	struct v4l2_ctrl_handler *h = &s->ctrls;
	const struct s5k_mode *m = s->mode;
	struct v4l2_fwnode_device_properties props;
	u32 fll_max_cit = m->fll - m->cit_margin;
	int ret;

	v4l2_ctrl_handler_init(h, 12);

	s->pixel_rate = v4l2_ctrl_new_std(h, &s5k_ctrl_ops, V4L2_CID_PIXEL_RATE,
					  m->pixel_rate, m->pixel_rate, 1, m->pixel_rate);
	s->link_freq = v4l2_ctrl_new_int_menu(h, &s5k_ctrl_ops, V4L2_CID_LINK_FREQ,
					      s->data->n_link_freqs - 1, m->link_freq,
					      s->data->link_freqs);
	if (s->link_freq)
		s->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	s->hblank = v4l2_ctrl_new_std(h, &s5k_ctrl_ops, V4L2_CID_HBLANK,
				      m->llp - m->width, m->llp - m->width, 1, m->llp - m->width);
	if (s->hblank)
		s->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	s->vblank = v4l2_ctrl_new_std(h, &s5k_ctrl_ops, V4L2_CID_VBLANK,
				      m->fll - m->height, S5K_FLL_MAX - m->height, 1,
				      m->fll - m->height);
	s->exposure = v4l2_ctrl_new_std(h, &s5k_ctrl_ops, V4L2_CID_EXPOSURE,
					s->data->cit_min, fll_max_cit, 1, fll_max_cit);
	v4l2_ctrl_new_std(h, &s5k_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  S5K_AGAIN_MIN, S5K_AGAIN_MAX, 1, S5K_AGAIN_MIN);
	v4l2_ctrl_new_std_menu_items(h, &s5k_ctrl_ops, V4L2_CID_TEST_PATTERN,
				     ARRAY_SIZE(s5k_test_patterns) - 1, 0, 0,
				     s5k_test_patterns);

	ret = v4l2_fwnode_device_parse(&s->client->dev, &props);
	if (!ret)
		v4l2_ctrl_new_fwnode_properties(h, &s5k_ctrl_ops, &props);

	if (h->error) {
		ret = h->error;
		v4l2_ctrl_handler_free(h);
		return ret;
	}
	s->sd.ctrl_handler = h;
	return 0;
}

static void s5k_fill_fmt(const struct s5k *s, const struct s5k_mode *m,
			 struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = m->width;
	fmt->height = m->height;
	fmt->code = s->data->code;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int s5k_enum_mbus_code(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
			      struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;
	code->code = to_s5k(sd)->data->code;
	return 0;
}

/*
 * The 2L3's 4032x3024 mode sends its phase detection pixels on virtual
 * channel 1. Until exynos9810-csis is shown to keep them out of the picture
 * it is not offered, and libcamera serves every size from the modes without
 * PD data. The selection rectangles still describe the whole pixel array.
 * full_modes=1 offers it again.
 */
static bool full_modes;
module_param(full_modes, bool, 0444);
MODULE_PARM_DESC(full_modes, "offer modes that send PD data on VC1 (the S5K2L3's 4032x3024)");

/* the modes offered: all of them, or those after the PD ones */
static const struct s5k_mode *s5k_modes(const struct s5k_data *d)
{
	return d->modes + (full_modes ? 0 : d->n_pd_modes);
}

static unsigned int s5k_n_modes(const struct s5k_data *d)
{
	return d->n_modes - (full_modes ? 0 : d->n_pd_modes);
}

static int s5k_enum_frame_size(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
			       struct v4l2_subdev_frame_size_enum *fse)
{
	struct s5k *s = to_s5k(sd);

	if (fse->code != s->data->code || fse->index >= s5k_n_modes(s->data))
		return -EINVAL;
	fse->min_width = fse->max_width = s5k_modes(s->data)[fse->index].width;
	fse->min_height = fse->max_height = s5k_modes(s->data)[fse->index].height;
	return 0;
}

static int s5k_set_fmt(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
		       struct v4l2_subdev_format *fmt)
{
	struct s5k *s = to_s5k(sd);
	const struct s5k_mode *m;

	m = v4l2_find_nearest_size(s5k_modes(s->data), s5k_n_modes(s->data), width, height,
				   fmt->format.width, fmt->format.height);
	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE && s->streaming)
		return -EBUSY;

	s5k_fill_fmt(s, m, &fmt->format);
	*v4l2_subdev_state_get_format(state, 0) = fmt->format;

	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE) {
		s->mode = m;
		s5k_update_mode_ctrls(s);
	}
	return 0;
}

static int s5k_get_selection(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
			     struct v4l2_subdev_selection *sel)
{
	const struct s5k_mode *m = &to_s5k(sd)->data->modes[0];
	const struct v4l2_mbus_framefmt *fmt = v4l2_subdev_state_get_format(state, 0);
	int i, w = 0, h = 0;

	/* the largest mode is the full active array */
	for (i = 0; i < to_s5k(sd)->data->n_modes; i++, m++) {
		w = max_t(int, w, m->width);
		h = max_t(int, h, m->height);
	}

	sel->r.left = 0;
	sel->r.top = 0;
	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
		/* binned modes read the whole array too */
		sel->r.width = fmt->width * (w / fmt->width);
		sel->r.height = fmt->height * (h / fmt->height);
		sel->r.left = (w - sel->r.width) / 2;
		sel->r.top = (h - sel->r.height) / 2;
		return 0;
	case V4L2_SEL_TGT_NATIVE_SIZE:
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		sel->r.width = w;
		sel->r.height = h;
		return 0;
	}
	return -EINVAL;
}

static int s5k_enable_streams(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
			      u32 pad, u64 streams_mask)
{
	struct s5k *s = to_s5k(sd);
	const struct s5k_mode *m = s->mode;
	int ret = 0;

	ret = s5k_power_on(s);
	if (ret)
		return ret;
	s5k_lens_get(s);
	/* the stock driver waits 3 ms before each table */
	usleep_range(3000, 3100);
	if (s->data->tnp)
		ret = s5k_write_table(s, s->data->tnp, s->data->n_tnp);
	if (!ret && s->data->global)
		ret = s5k_write_table(s, s->data->global, s->data->n_global);
	usleep_range(3000, 3100);
	if (!ret)
		ret = s5k_write_table(s, m->regs, m->n);
	if (!ret && m->post)
		ret = s5k_write_table(s, m->post, m->n_post);
	if (ret)
		goto err;

	s->streaming = true;
	ret = __v4l2_ctrl_handler_setup(&s->ctrls);
	if (ret)
		goto err;

	if (s->data->pre_stream_delay_us)
		usleep_range(s->data->pre_stream_delay_us, s->data->pre_stream_delay_us + 200);
	if (s->data->pre_stream)
		ret = s5k_write_table(s, s->data->pre_stream, s->data->n_pre_stream);
	if (!ret)
		ret = s->data->stream_8bit ?
			s5k_write8(s, S5K_REG_STREAM, s->data->stream_on) :
			s5k_write16(s, S5K_REG_STREAM, s->data->stream_on);
	if (!ret && s->data->wdr_off)
		ret = s5k_write8(s, 0x0216, 0x00);
	if (ret)
		goto err;
	return 0;

err:
	s->streaming = false;
	s5k_lens_put(s);
	s5k_power_off(s);
	return ret;
}

static int s5k_disable_streams(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
			       u32 pad, u64 streams_mask)
{
	struct s5k *s = to_s5k(sd);
	int ret;

	ret = s->data->stream_8bit ? s5k_write8(s, S5K_REG_STREAM, 0x00) :
				     s5k_write16(s, S5K_REG_STREAM, 0x0000);
	if (ret)
		dev_err(&s->client->dev, "stream off failed: %d\n", ret);

	/* stock stops after LN2 only once the next frames are out */
	msleep(s->mode->post == s5k2l3_ln2 ? 300 : 20);
	s->streaming = false;
	s5k_lens_put(s);
	s5k_power_off(s);
	return ret;
}

static int s5k_init_state(struct v4l2_subdev *sd, struct v4l2_subdev_state *state)
{
	struct s5k *s = to_s5k(sd);

	s5k_fill_fmt(s, s5k_modes(s->data), v4l2_subdev_state_get_format(state, 0));
	return 0;
}

/* the image on VC0, and the embedded data lines of a sensor that sends them */
static int s5k_get_frame_desc(struct v4l2_subdev *sd, unsigned int pad,
			      struct v4l2_mbus_frame_desc *fd)
{
	struct s5k *s = to_s5k(sd);

	if (pad)
		return -EINVAL;
	memset(fd, 0, sizeof(*fd));
	fd->type = V4L2_MBUS_FRAME_DESC_TYPE_CSI2;
	fd->entry[0].pixelcode = s->data->code;
	fd->entry[0].bus.csi2.dt = MIPI_CSI2_DT_RAW10;
	fd->num_entries = 1;
	if (s->data->embedded) {
		fd->entry[1].stream = 1;
		fd->entry[1].pixelcode = MEDIA_BUS_FMT_META_8;
		fd->entry[1].bus.csi2.dt = MIPI_CSI2_DT_EMBEDDED_8B;
		fd->num_entries = 2;
	}
	return 0;
}

static const struct v4l2_subdev_video_ops s5k_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops s5k_pad_ops = {
	.enum_mbus_code = s5k_enum_mbus_code,
	.enum_frame_size = s5k_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = s5k_set_fmt,
	.get_selection = s5k_get_selection,
	.get_frame_desc = s5k_get_frame_desc,
	.enable_streams = s5k_enable_streams,
	.disable_streams = s5k_disable_streams,
};

static const struct v4l2_subdev_ops s5k_subdev_ops = {
	.video = &s5k_video_ops,
	.pad = &s5k_pad_ops,
};

static const struct v4l2_subdev_internal_ops s5k_internal_ops = {
	.init_state = s5k_init_state,
};

/* power on and read the ID */
static int s5k_identify(struct s5k *s, u16 *model, u8 *rev)
{
	int ret;

	ret = s5k_power_on(s);
	if (ret)
		return dev_err_probe(&s->client->dev, ret, "power on\n");
	ret = s5k_read16(s, S5K_REG_MODEL_ID, model);
	if (!ret)
		ret = s5k_read8(s, S5K_REG_REVISION, rev);
	s5k_power_off(s);
	return ret;
}

static int s5k_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct s5k *s;
	u16 model = 0;
	u8 rev = 0;
	int i, ret;

	s = devm_kzalloc(dev, sizeof(*s), GFP_KERNEL);
	if (!s)
		return -ENOMEM;
	s->client = client;
	s->data = of_device_get_match_data(dev);
	s->mode = s5k_modes(s->data);

	s->mclk = devm_clk_get(dev, NULL);
	if (IS_ERR(s->mclk))
		return dev_err_probe(dev, PTR_ERR(s->mclk), "no mclk\n");
	ret = clk_set_rate(s->mclk, S5K_MCLK_HZ);
	if (ret)
		return dev_err_probe(dev, ret, "mclk rate\n");
	if (clk_get_rate(s->mclk) != S5K_MCLK_HZ)
		return dev_err_probe(dev, -EINVAL, "mclk runs at %lu Hz\n", clk_get_rate(s->mclk));

	/* the pinctrl core has selected "default" (MCLK pin off) by now */
	s->pins = devm_pinctrl_get(dev);
	if (IS_ERR(s->pins))
		return dev_err_probe(dev, PTR_ERR(s->pins), "pins\n");
	s->pins_active = pinctrl_lookup_state(s->pins, "active");
	s->pins_idle = pinctrl_lookup_state(s->pins, PINCTRL_STATE_DEFAULT);
	if (IS_ERR(s->pins_active) || IS_ERR(s->pins_idle))
		return dev_err_probe(dev, -EINVAL, "needs pinctrl states default (MCLK off) and active\n");

	/* asserted = held in reset */
	s->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(s->reset))
		return dev_err_probe(dev, PTR_ERR(s->reset), "no reset gpio\n");

	for (i = 0; i < s->data->n_supplies; i++)
		s->supplies[i].supply = s->data->supplies[i];
	ret = devm_regulator_bulk_get(dev, s->data->n_supplies, s->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "supplies\n");

	ret = s5k_identify(s, &model, &rev);
	if (ret)
		return dev_err_probe(dev, ret, "no answer at %#x\n", client->addr);
	dev_info(dev, "%s: model %#06x revision %#04x\n", s->data->model, model, rev);
	if (s->data->revision && rev != s->data->revision)
		dev_warn(dev, "the tables are for revision %#04x\n", s->data->revision);

	v4l2_i2c_subdev_init(&s->sd, client, &s5k_subdev_ops);
	v4l2_i2c_subdev_set_name(&s->sd, client, s->data->model, NULL);
	s->sd.internal_ops = &s5k_internal_ops;
	s->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	s->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;

	ret = s5k_init_ctrls(s);
	if (ret)
		return dev_err_probe(dev, ret, "controls\n");

	s->pad.flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&s->sd.entity, 1, &s->pad);
	if (ret)
		goto err_ctrls;

	s->sd.state_lock = s->ctrls.lock;
	ret = v4l2_subdev_init_finalize(&s->sd);
	if (ret)
		goto err_entity;

	ret = v4l2_async_register_subdev_sensor(&s->sd);
	if (ret)
		goto err_state;
	return 0;

err_state:
	v4l2_subdev_cleanup(&s->sd);
err_entity:
	media_entity_cleanup(&s->sd.entity);
err_ctrls:
	v4l2_ctrl_handler_free(&s->ctrls);
	return ret;
}

static void s5k_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct s5k *s = to_s5k(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&s->ctrls);
	if (s->streaming) {
		s5k_lens_put(s);
		s5k_power_off(s);
	}
	put_device(s->lens);
}

static const struct of_device_id s5k_of_match[] = {
	{ .compatible = "samsung,s5k2l3", .data = &s5k2l3_data },
	{ .compatible = "samsung,s5k3h1", .data = &s5k3h1_data },
	{ }
};
MODULE_DEVICE_TABLE(of, s5k_of_match);

static struct i2c_driver s5k_driver = {
	.driver = {
		.name = "s5k2l3",
		.of_match_table = s5k_of_match,
	},
	.probe = s5k_probe,
	.remove = s5k_remove,
};
module_i2c_driver(s5k_driver);

MODULE_DESCRIPTION("Samsung S5K2L3 / S5K3H1 image sensors (Galaxy S9)");
MODULE_LICENSE("GPL");
