// SPDX-License-Identifier: GPL-2.0-only
/*
 * Galaxy S9 (Exynos 9810) DisplayPort link controller: the Galaxy S10e's
 * exynos9820-dp (the 9810's link controller has the 9820's registers) with
 * the 9810's DP PHY (the DP half of the USB/DP combo PHY, stock
 * dpu_9810/displayport_reg.c) in place of the S10e's PHY driver, and the AUX
 * switch on the PCAL6524 expander. It is the bridge behind s9p-decon's
 * DECON2 output, which calls s9dp_stream_on()/off() around DECON2's start
 * and stop. The bring-up controls stay in debugfs (s9dp/):
 *
 *   power  write 1/0: PHY + controller on (AUX usable) / off
 *   dpcd   read/write at file offset = DPCD address
 *   edid   read: the sink's EDID over I2C-over-AUX
 *   train  write: full link training on 2 or 4 lanes, HBR2 down to HBR
 *   bist   write 1/0: 1920x1080p60 colour bars from the controller itself
 *   video  write 1/0: 1920x1080p60 stream from DECON2 (no BIST)
 *   lh     write 1/0: the LH P-channel from DECON2, before DECON2 starts
 *   regs   read: controller state
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/seq_file.h>
#include <linux/usb/max77705-dp.h>
#include <linux/workqueue.h>

#include <drm/display/drm_dp_helper.h>
#include <drm/drm_bridge.h>
#include <drm/drm_connector.h>
#include <drm/drm_edid.h>
#include <drm/drm_encoder.h>
#include <drm/drm_modes.h>

#include "s9p-dp.h"

#define DP_SW_RESET			0x0004
#define  DP_SW_RESET_EN			BIT(0)
#define DP_LANE_COUNT			0x0010
#define DP_SW_FUNCTION_EN		0x0014
#define  DP_SW_FUNC_EN			BIT(0)
#define DP_COMMON_FUNCTION_EN		0x0018
#define  DP_PCS_FUNC_EN			BIT(1)
#define  DP_AUX_FUNC_EN			BIT(0)
#define DP_SST1_FUNCTION_EN		0x001c
#define  DP_SST1_LH_PWR_ON_STATUS	BIT(5)
#define  DP_SST1_LH_PWR_ON		BIT(4)
#define  DP_SST1_VIDEO_FUNC_EN		BIT(0)
#define DP_PLL_LOCK_CONTROL		0x002c
#define  DP_PLL_LOCK_STATUS		BIT(4)
#define DP_IRQ_COMMON_STATUS		0x0108
#define DP_IRQ_COMMON_MASK		0x010c

#define DP_AUX_CONTROL			0x1000
#define  DP_AUX_REPLY_TIMER_MODE	GENMASK(13, 12)
#define DP_AUX_TRANSACTION_START	0x1004
#define  DP_AUX_TRAN_START		BIT(0)
#define DP_AUX_BUFFER_CLEAR		0x1008
#define DP_AUX_ADDR_ONLY		0x100c
#define DP_AUX_REQUEST_CONTROL		0x1010
#define  DP_AUX_REQ_COMM		GENMASK(31, 28)
#define  DP_AUX_REQ_ADDR		GENMASK(27, 8)
#define  DP_AUX_REQ_LENGTH		GENMASK(5, 0)
#define DP_AUX_COMMAND_CONTROL		0x1014
#define  DP_AUX_DEFER_CTRL_EN		BIT(8)
#define DP_AUX_MONITOR_1		0x1018
#define  DP_AUX_CMD_STATUS		GENMASK(11, 8)
#define DP_AUX_MONITOR_2		0x101c
#define DP_AUX_TX_DATA(n)		(0x1030 + 4 * (n))
#define DP_AUX_RX_DATA(n)		(0x1040 + 4 * (n))

#define DP_PCS_CONTROL			0x3000
#define  DP_PCS_TRAINING_PATTERN	GENMASK(5, 4)
#define  DP_PCS_SCRAMBLE_BYPASS		BIT(0)
#define DP_PCS_LANE_CONTROL		0x3004
#define DP_PCS_TEST_PATTERN_CONTROL	0x3008
#define  DP_PCS_QUALITY_PATTERN		GENMASK(2, 0)

#define DP_SST1_MAIN_CONTROL		0x5000
#define  DP_SST1_MVID_MODE		BIT(11)
#define  DP_SST1_VIDEO_MODE		BIT(6)
#define  DP_SST1_ENHANCED_MODE		BIT(5)
#define DP_SST1_INT_STATUS0		0x5024
#define DP_SST1_INT_STATUS1		0x5028
#define DP_SST1_INT_MASK0		0x502c
#define DP_SST1_MVID_MASTER		0x5044
#define DP_SST1_NVID_MASTER		0x5048
#define DP_SST1_MVID_SFR		0x504c
#define DP_SST1_NVID_SFR		0x5050
#define DP_SST1_AS_INT_FEC_OFF		0x5080
#define DP_SST1_AS_FRAC_FEC_OFF		0x5084
#define DP_SST1_AS_THR_FEC_OFF		0x5088
#define DP_SST1_AS_THR_SEL_FEC_OFF	0x508c
#define DP_SST1_AS_INT_FEC_ON		0x5090
#define DP_SST1_AS_FRAC_FEC_ON		0x5094
#define DP_SST1_AS_THR_FEC_ON		0x5098
#define DP_SST1_AS_THR_SEL_FEC_ON	0x509c
#define DP_SST1_AS_MODE_CONTROL		0x5104
#define DP_SST1_VIDEO_CONTROL		0x5400
#define  DP_VIDEO_STRM_VALID		GENMASK(9, 8)
#define  DP_VIDEO_CEA_RANGE		BIT(7)
#define  DP_VIDEO_BPC			GENMASK(6, 4)
#define  DP_VIDEO_COLOR_FORMAT		GENMASK(3, 2)
#define  DP_VIDEO_VSYNC_POS		BIT(1)
#define  DP_VIDEO_HSYNC_POS		BIT(0)
#define DP_SST1_VIDEO_ENABLE		0x5404
#define DP_SST1_VIDEO_TIMING_GEN	0x5408
#define DP_SST1_HTOTAL			0x5414
#define DP_SST1_VTOTAL			0x5418
#define DP_SST1_HFP			0x541c
#define DP_SST1_HBP			0x5420
#define DP_SST1_HACTIVE			0x5424
#define DP_SST1_VFP			0x5428
#define DP_SST1_VBP			0x542c
#define DP_SST1_VACTIVE			0x5430
#define DP_SST1_BIST_CONTROL		0x5450
#define  DP_BIST_CTS_EN			BIT(17)
#define  DP_BIST_EN			BIT(3)
#define  DP_BIST_TYPE			GENMASK(1, 0)
#define DP_SST1_VIDEO_FSM		0x5460
#define DP_SST2_INT_STATUS0		0x6024
#define DP_SST2_INT_STATUS1		0x6028

#define DP_MAX_LANES			4

struct s9dp {
	struct drm_bridge bridge;
	struct device *dev;
	void __iomem *regs;
	struct clk *gtc;		/* optional: no 9810 CMU driver, S-Boot leaves it running */
	void __iomem *pma;		/* the combo PMA (0x110a0000) */
	void __iomem *usbcon;		/* the USB PHY's USBCON block: COMBO_PMA_CTRL only */
	u32 pma_ctrl_saved;
	bool pma_on;
	struct gpio_desc *aux_en;
	struct gpio_desc *sbu_sel;
	struct gpio_desc *port;
	struct drm_dp_aux aux;
	bool aux_registered;
	struct mutex lock;	/* power, training and video state */
	struct dentry *debugfs;
	bool powered;
	bool trained;
	unsigned int lanes;		/* of the trained link: 2 (pins D/F) or 4 (C/E) */
	bool bist;
	bool video;
	bool lh;
	int port_val;
	int link_rate;		/* symbol clock, kHz (drm_dp_helper units) */
	u8 dpcd[DP_RECEIVER_CAP_SIZE];
	bool dpcd_valid;

	struct notifier_block nb;
	struct work_struct hpd_work;
	struct delayed_work cec_work;	/* CEC-Tunneling-over-AUX IRQs */
	bool cec_adapter;	/* drm_dp_cec_register_connector() done */
	bool cec_registered;	/* ... and not detached: cec_work may run */
	unsigned long port_state;	/* MAX77705_DP_* */
	bool hpd_enabled;

	/* the link looked at after an IRQ_HPD or HPD coming back (s9dp_link_work) */
	struct delayed_work link_work;
	unsigned int link_tries;	/* trainings in a row that did not take (lock) */
	struct drm_display_mode mode;	/* of the stream (lock) */
};

static inline struct s9dp *bridge_to_dp(struct drm_bridge *b)
{
	return container_of(b, struct s9dp, bridge);
}

/* CEA VIC 16, for the colour bars */
static const struct drm_display_mode s9dp_bist_mode = {
	DRM_MODE("1920x1080", DRM_MODE_TYPE_DRIVER, 148500,
		 1920, 2008, 2052, 2200, 0, 1080, 1084, 1089, 1125, 0,
		 DRM_MODE_FLAG_PHSYNC | DRM_MODE_FLAG_PVSYNC)
};

static inline u32 dp_read(struct s9dp *dp, u32 reg)
{
	return readl(dp->regs + reg);
}

static inline void dp_write(struct s9dp *dp, u32 reg, u32 val)
{
	writel(val, dp->regs + reg);
}

static void dp_update(struct s9dp *dp, u32 reg, u32 mask, u32 val)
{
	u32 v = dp_read(dp, reg);

	dp_write(dp, reg, (v & ~mask) | (val & mask));
}

static unsigned int s9dp_port_lanes(struct s9dp *dp);

/*
 * The clocks and power the module needs, checked before any of its registers
 * is touched (a read behind a closed gate is an SError on this kernel). There
 * is no 9810 CMU driver: S-Boot and the USB/panel drivers leave these on, and
 * the module refuses to go on if one is not known open. Auto-gated counts as
 * closed. The order matters: PMU and CMU_TOP are always on, CMU_FSYS0's own
 * registers need its bus clock from CMU_TOP.
 */
#define S9_PMU_PD_DPU_STATUS		0x14064024	/* 0xf: on */
#define S9_PMU_USBDP_PHY_CONTROL	0x14060704	/* bit 0: isolation bypassed */
#define S9_TOP_GATE_FSYS0_BUS		0x1a242058
#define S9_TOP_GATE_FSYS0_DPGTC		0x1a24205c
#define S9_FSYS0_GATE_USBDPPHY_REF	0x11002008
#define S9_FSYS0_GATE_DP_GTC		0x11002024
#define S9_FSYS0_QCH_DP_LINK		0x11003014
#define S9_FSYS0_QCH_DP_LINK_GTC	0x11003018
#define S9_FSYS0_QCH_USBDPPHY		0x11003054

static u32 s9dp_peek(struct device *dev, phys_addr_t pa)
{
	void __iomem *va = ioremap(pa, 4);
	u32 v;

	if (!va)
		return 0;
	v = readl(va);
	iounmap(va);
	return v;
}

/* MANUAL (bit 20) with CG_VAL (bit 21), or no MANUAL and no automatic gating (bit 28) */
static bool s9dp_gate_open(u32 v)
{
	if (v & BIT(20))
		return v & BIT(21);
	return !(v & BIT(28));
}

/* the Q-channel off (ENABLE, bit 0) with the clock requested (CLOCK_REQ, bit 1) */
static bool s9dp_qch_open(u32 v)
{
	return !(v & BIT(0)) && (v & BIT(1));
}

static int s9dp_check_clocks(struct device *dev)
{
	static const struct { const char *name; phys_addr_t pa; bool qch; } c[] = {
		{ "TOP FSYS0_BUS", S9_TOP_GATE_FSYS0_BUS, false },
		{ "TOP FSYS0_DPGTC", S9_TOP_GATE_FSYS0_DPGTC, false },
		{ "FSYS0 USBDPPHY_REF_SOC_PLL", S9_FSYS0_GATE_USBDPPHY_REF, false },
		{ "FSYS0 DP_GTC_CLK", S9_FSYS0_GATE_DP_GTC, false },
		{ "FSYS0 QCH DP_LINK", S9_FSYS0_QCH_DP_LINK, true },
		{ "FSYS0 QCH DP_LINK_GTC", S9_FSYS0_QCH_DP_LINK_GTC, true },
		{ "FSYS0 QCH USBDPPHY", S9_FSYS0_QCH_USBDPPHY, true },
	};
	u32 v;
	int i;

	v = s9dp_peek(dev, S9_PMU_PD_DPU_STATUS);
	if ((v & 0xf) != 0xf) {
		dev_err(dev, "pd-dpu is not on (%08x)\n", v);
		return -EIO;
	}
	/* stock's displayport-phy power_on is this bit, which the USB PHY driver sets */
	v = s9dp_peek(dev, S9_PMU_USBDP_PHY_CONTROL);
	if (!(v & BIT(0))) {
		dev_err(dev, "USB/DP PHY still isolated (PMU 0x704 = %08x)\n", v);
		return -EIO;
	}
	for (i = 0; i < ARRAY_SIZE(c); i++) {
		v = s9dp_peek(dev, c[i].pa);
		if (!(c[i].qch ? s9dp_qch_open(v) : s9dp_gate_open(v))) {
			dev_err(dev, "%s (%pa) is not known open: %08x\n", c[i].name, &c[i].pa, v);
			return -EIO;
		}
	}
	return 0;
}

/*
 * The DP half of the 9810's USB/DP combo PHY ("USBDP gen1", stock
 * displayport_reg.c and phy-exynos-usb3p1.c). The S9's USB PHY driver
 * brings up USB 2.0 only and leaves the combo PMA in low power
 * (COMBO_PMA_CTRL in its USBCON block); DP takes the PMA out of it with
 * stock's pma_ready and reset release, without the steps that switch the
 * USB link to the PIPE3 clock, and puts it back as it found it.
 */
#define USBCON_COMBO_PMA_CTRL		0x48
#define  PMA_PLL_REF_REQ		GENMASK(11, 10)
#define  PMA_REF_FREQ			GENMASK(9, 8)
#define  PMA_LOW_PWRN			BIT(4)
#define  PMA_TRSV_SW_RST		BIT(3)
#define  PMA_CMN_SW_RST			BIT(2)
#define  PMA_INIT_SW_RST		BIT(1)
#define  PMA_APB_SW_RST			BIT(0)

#define PMA_CMN_REG2C			0x00b0
#define  CMN2C_MAN_USBDP_MODE		GENMASK(2, 1)
#define  CMN2C_MAN_USBDP_MODE_EN	BIT(0)
#define PMA_CMN_REG2D			0x00b4
#define  CMN2D_USB_TX1_SEL		BIT(5)
#define  CMN2D_USB_TX3_SEL		BIT(4)
#define PMA_DP_REG_0			0x0800	/* AUX, BGR, bias, ROPLL; lane 0-3 enables in 3:0 */
#define  DP0_COMMON_EN			0xf0
#define  DP0_LN(n)			BIT(3 - (n))
#define PMA_DP_REG_1			0x0804
#define  DP1_CMN_INIT_RSTN		BIT(0)
#define PMA_DP_REG_3			0x080c	/* TX amplitude, 2 bits per lane, lane 0 at 7:6 */
#define PMA_DP_REG_4			0x0810	/* TX emphasis, likewise */
#define PMA_DP_REG_B			0x082c
#define  DPB_TXCLK_SOURCE_LANE		GENMASK(1, 0)
#define PMA_DP_REG_F			0x083c
#define  DPF_AUX_TX_LVL			GENMASK(3, 0)
#define PMA_DP_AMP(lane, lvl)		(0x0858 + 0x80 * (lane) + 4 * (lvl))	/* DP_REG_16.. */
#define PMA_DP_EMP(lane, lvl)		(0x0868 + 0x80 * (lane) + 4 * (lvl))	/* DP_REG_1A.. */
#define  DP_AMP_IDRV_EN_SHIFT		4
#define PMA_DP_REG_B3			0x0acc
#define  DPB3_DUMMY_7_6			GENMASK(7, 6)
#define  DPB3_DUMMY_1_0			GENMASK(1, 0)

#define DP_MAIN_LINK_BANDWIDTH		0x000c

/* stock phy_tune_parameters[swing][pre-emphasis]: amplitude, emphasis, IDRV_EN */
static const u8 s9dp_tune[4][4][3] = {
	{ { 4, 0, 0 }, { 0, 7, 0 }, { 2,  9, 1 }, { 0, 13, 1 } },
	{ { 2, 0, 0 }, { 2, 6, 1 }, { 0, 10, 1 }, { 0, 10, 1 } },
	{ { 2, 0, 1 }, { 0, 6, 1 }, { 0,  6, 1 }, { 0,  6, 1 } },
	{ { 0, 0, 1 }, { 0, 0, 1 }, { 0,  0, 1 }, { 0,  0, 1 } },
};

static void pma_write(struct s9dp *dp, u32 reg, u32 val)
{
	writel(val, dp->pma + reg);
}

static void pma_update(struct s9dp *dp, u32 reg, u32 mask, u32 val)
{
	u32 v = readl(dp->pma + reg);

	writel((v & ~mask) | (val & mask), dp->pma + reg);
}

/* the USB side's plug-orientation input, as stock's dp_sw_sel (port_val is its inverse) */
static bool s9dp_sw_sel(struct s9dp *dp)
{
	return !dp->port_val;
}

/*
 * stock phy_init_setting() and phy_mode_setting(), with CMN_INIT_RSTN held.
 * The mode follows the pin assignment, not the trained lane count: on pin C
 * all four lanes are DP's even when the sink trains two.
 */
static void s9dp_phy_setup(struct s9dp *dp)
{
	bool four = s9dp_port_lanes(dp) == 4, sel = s9dp_sw_sel(dp);
	u32 en;
	int i;

	pma_update(dp, PMA_DP_REG_1, DP1_CMN_INIT_RSTN, 0);

	for (i = 0; i < 4; i++)
		pma_write(dp, 0x0844 + 0x80 * i, 0x00);		/* DP_REG_11/31/51/71 */
	pma_write(dp, 0x0b18, 0x20);				/* DP_REG_C6 */
	pma_write(dp, 0x0b24, 0x1e);				/* DP_REG_C9 */
	pma_write(dp, 0x0b64, 0x30);				/* DP_REG_D9 */
	pma_write(dp, 0x0ba4, 0x30);				/* DP_REG_E9 */
	pma_write(dp, 0x0b3c, 0x0d);				/* DP_REG_CF */
	pma_write(dp, 0x0b7c, 0x08);				/* DP_REG_DF */
	pma_write(dp, 0x0bbc, 0x08);				/* DP_REG_EF */

	pma_update(dp, PMA_CMN_REG2C, CMN2C_MAN_USBDP_MODE_EN, CMN2C_MAN_USBDP_MODE_EN);
	if (four) {
		/* pins C/E: all four lanes DP */
		pma_update(dp, PMA_CMN_REG2C, CMN2C_MAN_USBDP_MODE,
			   FIELD_PREP(CMN2C_MAN_USBDP_MODE, 2));
		pma_update(dp, PMA_CMN_REG2D, CMN2D_USB_TX1_SEL | CMN2D_USB_TX3_SEL, 0);
		pma_update(dp, PMA_DP_REG_B3, DPB3_DUMMY_1_0 | DPB3_DUMMY_7_6,
			   FIELD_PREP(DPB3_DUMMY_1_0, 2));
		en = DP0_LN(0) | DP0_LN(1) | DP0_LN(2) | DP0_LN(3);
		pma_update(dp, PMA_DP_REG_B, DPB_TXCLK_SOURCE_LANE, 0);
	} else if (sel) {
		/* pin D, flipped plug: DP on lanes 2/3 */
		pma_update(dp, PMA_CMN_REG2C, CMN2C_MAN_USBDP_MODE,
			   FIELD_PREP(CMN2C_MAN_USBDP_MODE, 3));
		pma_update(dp, PMA_CMN_REG2D, CMN2D_USB_TX1_SEL | CMN2D_USB_TX3_SEL,
			   CMN2D_USB_TX1_SEL);
		pma_update(dp, PMA_DP_REG_B3, DPB3_DUMMY_1_0 | DPB3_DUMMY_7_6,
			   FIELD_PREP(DPB3_DUMMY_1_0, 3) | FIELD_PREP(DPB3_DUMMY_7_6, 1));
		en = DP0_LN(2) | DP0_LN(3);
		pma_update(dp, PMA_DP_REG_B, DPB_TXCLK_SOURCE_LANE, 3);
	} else {
		/* pin D: DP on lanes 0/1 */
		pma_update(dp, PMA_CMN_REG2C, CMN2C_MAN_USBDP_MODE, 0);
		pma_update(dp, PMA_CMN_REG2D, CMN2D_USB_TX1_SEL | CMN2D_USB_TX3_SEL,
			   CMN2D_USB_TX3_SEL);
		pma_update(dp, PMA_DP_REG_B3, DPB3_DUMMY_1_0 | DPB3_DUMMY_7_6,
			   FIELD_PREP(DPB3_DUMMY_7_6, 2));
		en = DP0_LN(0) | DP0_LN(1);
		pma_update(dp, PMA_DP_REG_B, DPB_TXCLK_SOURCE_LANE, 0);
	}
	pma_write(dp, PMA_DP_REG_0, DP0_COMMON_EN | en);
}

/* the link rate and lane count, stock's link-rate change: PHY reset around it */
static int s9dp_phy_rate(struct s9dp *dp, int rate, unsigned int lanes)
{
	s9dp_phy_setup(dp);
	dp_write(dp, DP_MAIN_LINK_BANDWIDTH, drm_dp_link_rate_to_bw_code(rate));
	dp_write(dp, DP_LANE_COUNT, lanes);
	udelay(60);
	pma_update(dp, PMA_DP_REG_1, DP1_CMN_INIT_RSTN, DP1_CMN_INIT_RSTN);
	return 0;
}

/* one DP lane's swing and pre-emphasis, on the PHY lane the plug puts it */
static void s9dp_phy_tune(struct s9dp *dp, int phy_lane, u8 vs, u8 pe)
{
	const u8 *t;

	vs = min_t(u8, vs, 3);
	pe = min_t(u8, pe, 3);
	t = s9dp_tune[vs][pe];
	pma_write(dp, PMA_DP_AMP(phy_lane, vs), t[0] | (t[2] << DP_AMP_IDRV_EN_SHIFT));
	pma_write(dp, PMA_DP_EMP(phy_lane, pe), t[1]);
}

/* stock set_voltage_and_pre_emphasis() for pins C/E/D */
static void s9dp_phy_drive(struct s9dp *dp, const u8 *vs, const u8 *pe)
{
	bool four = s9dp_port_lanes(dp) == 4, sel = s9dp_sw_sel(dp);
	u8 v[DP_MAX_LANES] = { }, p[DP_MAX_LANES] = { };
	u32 amp = 0, emp = 0;
	int i;

	for (i = 0; i < dp->lanes && i < DP_MAX_LANES; i++) {
		v[i] = vs[i];
		p[i] = pe[i];
	}
	if (four) {
		if (sel) {
			s9dp_phy_tune(dp, 0, v[2], p[2]);
			s9dp_phy_tune(dp, 1, v[3], p[3]);
			s9dp_phy_tune(dp, 2, v[1], p[1]);
			s9dp_phy_tune(dp, 3, v[0], p[0]);
		} else {
			s9dp_phy_tune(dp, 0, v[0], p[0]);
			s9dp_phy_tune(dp, 1, v[1], p[1]);
			s9dp_phy_tune(dp, 2, v[3], p[3]);
			s9dp_phy_tune(dp, 3, v[2], p[2]);
		}
	} else if (sel) {
		s9dp_phy_tune(dp, 2, v[1], p[1]);
		s9dp_phy_tune(dp, 3, v[0], p[0]);
		pma_write(dp, PMA_DP_AMP(0, 0), 0);
		pma_write(dp, PMA_DP_EMP(0, 0), 0);
	} else {
		s9dp_phy_tune(dp, 0, v[0], p[0]);
		s9dp_phy_tune(dp, 1, v[1], p[1]);
		pma_write(dp, PMA_DP_AMP(2, 0), 0);
		pma_write(dp, PMA_DP_EMP(2, 0), 0);
	}
	for (i = 0; i < DP_MAX_LANES; i++) {
		amp |= (v[i] & 3) << (6 - 2 * i);
		emp |= (p[i] & 3) << (6 - 2 * i);
	}
	pma_write(dp, PMA_DP_REG_3, amp);
	pma_write(dp, PMA_DP_REG_4, emp);
}

/* the PMA out of low power (stock pma_ready + pma_sw_rst_release, DP's part), then the DP PHY */
static int s9dp_phy_on(struct s9dp *dp)
{
	void __iomem *ctrl = dp->usbcon + USBCON_COMBO_PMA_CTRL;
	u32 v;

	if (!dp->pma_on) {
		dp->pma_ctrl_saved = readl(ctrl);
		v = dp->pma_ctrl_saved & ~PMA_LOW_PWRN;
		writel(v, ctrl);
		udelay(1);
		v |= PMA_APB_SW_RST | PMA_INIT_SW_RST | PMA_CMN_SW_RST | PMA_TRSV_SW_RST;
		writel(v, ctrl);
		udelay(1);
		v &= ~(PMA_APB_SW_RST | PMA_INIT_SW_RST | PMA_PLL_REF_REQ | PMA_REF_FREQ);
		v |= FIELD_PREP(PMA_REF_FREQ, 1);
		writel(v, ctrl);
		v &= ~(PMA_CMN_SW_RST | PMA_TRSV_SW_RST);
		writel(v, ctrl);
		udelay(200);
		dp->pma_on = true;
		dev_info(dp->dev, "combo PMA on: COMBO_PMA_CTRL %08x -> %08x\n",
			 dp->pma_ctrl_saved, readl(ctrl));
	}

	/* stock phy_init(): the setup with CMN_INIT_RSTN held, released, PLL lock, AUX level */
	dp->lanes = s9dp_port_lanes(dp);
	s9dp_phy_setup(dp);
	pma_update(dp, PMA_DP_REG_1, DP1_CMN_INIT_RSTN, DP1_CMN_INIT_RSTN);
	return 0;
}

static void s9dp_phy_aux_level(struct s9dp *dp)
{
	pma_update(dp, PMA_DP_REG_F, DPF_AUX_TX_LVL, DPF_AUX_TX_LVL);
}

/* stock phy_disable(), then the PMA back in low power as the USB PHY left it */
static void s9dp_phy_off(struct s9dp *dp)
{
	if (!dp->pma_on)
		return;
	pma_update(dp, PMA_DP_REG_1, DP1_CMN_INIT_RSTN, 0);
	pma_write(dp, PMA_DP_REG_0, 0);
	writel(readl(dp->usbcon + USBCON_COMBO_PMA_CTRL) | PMA_LOW_PWRN,
	       dp->usbcon + USBCON_COMBO_PMA_CTRL);
	writel(dp->pma_ctrl_saved, dp->usbcon + USBCON_COMBO_PMA_CTRL);
	dp->pma_on = false;
}

static ssize_t s9dp_aux_transfer(struct drm_dp_aux *aux, struct drm_dp_aux_msg *msg)
{
	struct s9dp *dp = container_of(aux, struct s9dp, aux);
	bool read = msg->request & DP_AUX_I2C_READ;
	u8 *buf = msg->buffer;
	u32 req, m1, m2, w;
	size_t i;
	int ret;

	if (msg->size > DP_AUX_MAX_PAYLOAD_BYTES)
		return -E2BIG;
	if (!READ_ONCE(dp->powered))
		return -ENODEV;

	dp_write(dp, DP_AUX_BUFFER_CLEAR, 1);
	dp_update(dp, DP_AUX_COMMAND_CONTROL, DP_AUX_DEFER_CTRL_EN, DP_AUX_DEFER_CTRL_EN);
	dp_update(dp, DP_AUX_CONTROL, DP_AUX_REPLY_TIMER_MODE,
		  FIELD_PREP(DP_AUX_REPLY_TIMER_MODE, 3));
	req = FIELD_PREP(DP_AUX_REQ_COMM, msg->request & 0xf) |
	      FIELD_PREP(DP_AUX_REQ_ADDR, msg->address) |
	      FIELD_PREP(DP_AUX_REQ_LENGTH, msg->size ? msg->size - 1 : 0);
	dp_write(dp, DP_AUX_REQUEST_CONTROL, req);
	dp_write(dp, DP_AUX_ADDR_ONLY, msg->size ? 0 : 1);

	if (!read) {
		for (i = 0, w = 0; i < msg->size; i++) {
			w |= buf[i] << (8 * (i % 4));
			if (i % 4 == 3 || i == msg->size - 1) {
				dp_write(dp, DP_AUX_TX_DATA(i / 4), w);
				w = 0;
			}
		}
	}

	dp_write(dp, DP_AUX_TRANSACTION_START, DP_AUX_TRAN_START);
	ret = readl_poll_timeout(dp->regs + DP_AUX_TRANSACTION_START, w,
				 !(w & DP_AUX_TRAN_START), 10, 50000);
	m1 = dp_read(dp, DP_AUX_MONITOR_1);
	m2 = dp_read(dp, DP_AUX_MONITOR_2);
	dp_write(dp, DP_AUX_ADDR_ONLY, 0);
	if (ret) {
		dev_dbg(dp->dev, "AUX %x@%05x timed out\n", msg->request, msg->address);
		return -ETIMEDOUT;
	}
	if (FIELD_GET(DP_AUX_CMD_STATUS, m1) || m2) {
		dev_dbg(dp->dev, "AUX %x@%05x len %zu failed: mon1 %08x mon2 %08x\n",
			msg->request, msg->address, msg->size, m1, m2);
		udelay(400);
		return -EIO;
	}

	if (read) {
		for (i = 0; i < msg->size; i++) {
			if (i % 4 == 0)
				w = dp_read(dp, DP_AUX_RX_DATA(i / 4));
			buf[i] = w >> (8 * (i % 4));
		}
	}
	msg->reply = DP_AUX_NATIVE_REPLY_ACK | DP_AUX_I2C_REPLY_ACK;
	return msg->size;
}

static int s9dp_wait_pll(struct s9dp *dp)
{
	u32 v;
	int ret;

	ret = readl_poll_timeout(dp->regs + DP_PLL_LOCK_CONTROL, v,
				 v & DP_PLL_LOCK_STATUS, 1, 3000);
	if (ret)
		dev_err(dp->dev, "PHY PLL did not lock (%08x)\n", v);
	return ret;
}

static int s9dp_lh(struct s9dp *dp, bool on);

static void s9dp_power_off(struct s9dp *dp)
{
	if (!dp->powered)
		return;

	dp_write(dp, DP_SST1_VIDEO_ENABLE, 0);
	dp_write(dp, DP_SST1_BIST_CONTROL, 0);
	if (dp->lh)
		s9dp_lh(dp, false);
	/* Stop new AUX requests and let any in-flight transfer finish. */
	mutex_lock(&dp->aux.hw_mutex);
	WRITE_ONCE(dp->powered, false);
	mutex_unlock(&dp->aux.hw_mutex);
	dp_update(dp, DP_SW_FUNCTION_EN, DP_SW_FUNC_EN, 0);
	dp->trained = false;
	dp->bist = false;
	dp->video = false;
	s9dp_phy_off(dp);
	gpiod_set_value_cansleep(dp->aux_en, 0);
	clk_disable_unprepare(dp->gtc);
	dev_info(dp->dev, "off\n");
}

/* displayport_hpd_changed(1) up to the first AUX access */
static int s9dp_power_on(struct s9dp *dp)
{
	u32 v;
	int ret;

	if (dp->powered)
		return 0;

	ret = s9dp_check_clocks(dp->dev);
	if (ret)
		return ret;
	ret = clk_prepare_enable(dp->gtc);
	if (ret)
		return ret;

	/* the SBU switch: polarity from the plug orientation, then on */
	dp->port_val = gpiod_get_value_cansleep(dp->port);
	if (dp->port_val < 0) {
		ret = dp->port_val;
		goto err_clk;
	}
	ret = gpiod_direction_output(dp->sbu_sel, dp->port_val);
	if (ret)
		goto err_clk;
	gpiod_set_value_cansleep(dp->aux_en, 1);
	msleep(100);

	dp_write(dp, DP_SW_RESET, DP_SW_RESET_EN);
	ret = readl_poll_timeout(dp->regs + DP_SW_RESET, v, !(v & DP_SW_RESET_EN), 1, 100);
	if (ret)
		dev_warn(dp->dev, "sw reset did not self-clear\n");

	ret = s9dp_phy_on(dp);
	if (ret)
		goto err_gpio;
	ret = s9dp_wait_pll(dp);
	if (ret)
		goto err_power;
	s9dp_phy_aux_level(dp);

	dp_update(dp, DP_COMMON_FUNCTION_EN, DP_PCS_FUNC_EN | DP_AUX_FUNC_EN,
		  DP_PCS_FUNC_EN | DP_AUX_FUNC_EN);
	dp_update(dp, DP_SST1_FUNCTION_EN, DP_SST1_VIDEO_FUNC_EN, DP_SST1_VIDEO_FUNC_EN);
	dp_update(dp, DP_SW_FUNCTION_EN, DP_SW_FUNC_EN, DP_SW_FUNC_EN);

	/* no interrupt handler yet: clear everything, unmask nothing */
	dp_write(dp, DP_IRQ_COMMON_MASK, 0);
	dp_write(dp, DP_SST1_INT_MASK0, 0);
	dp_write(dp, DP_IRQ_COMMON_STATUS, ~0);
	dp_write(dp, DP_SST1_INT_STATUS0, ~0);
	dp_write(dp, DP_SST1_INT_STATUS1, ~0);
	dp_write(dp, DP_SST2_INT_STATUS0, ~0);
	dp_write(dp, DP_SST2_INT_STATUS1, ~0);

	/* pins C/D/E/F: DP lanes 0/1 on the pair USB is not using */
	dp_write(dp, DP_PCS_LANE_CONTROL, dp->port_val ?
		 (0 << 0) | (1 << 4) | (3 << 8) | (2 << 12) :
		 (3 << 0) | (2 << 4) | (0 << 8) | (1 << 12));

	WRITE_ONCE(dp->powered, true);
	usleep_range(10000, 11000);
	dev_info(dp->dev, "on, port %d\n", dp->port_val);
	return 0;

err_power:
	s9dp_phy_off(dp);
err_gpio:
	gpiod_set_value_cansleep(dp->aux_en, 0);
err_clk:
	clk_disable_unprepare(dp->gtc);
	return ret;
}

static void s9dp_set_pattern(struct s9dp *dp, int pattern)
{
	dp_update(dp, DP_PCS_TEST_PATTERN_CONTROL, DP_PCS_QUALITY_PATTERN, 0);
	dp_update(dp, DP_PCS_CONTROL, DP_PCS_TRAINING_PATTERN | DP_PCS_SCRAMBLE_BYPASS,
		  FIELD_PREP(DP_PCS_TRAINING_PATTERN, pattern) |
		  (pattern ? DP_PCS_SCRAMBLE_BYPASS : 0));
}

static int s9dp_set_drive(struct s9dp *dp, const u8 vs[DP_MAX_LANES],
			      const u8 pe[DP_MAX_LANES])
{
	u8 set[DP_MAX_LANES];
	int i;

	for (i = 0; i < dp->lanes; i++) {
		set[i] = (vs[i] << DP_TRAIN_VOLTAGE_SWING_SHIFT) |
			 (pe[i] << DP_TRAIN_PRE_EMPHASIS_SHIFT);
		if (vs[i] == 3)
			set[i] |= DP_TRAIN_MAX_SWING_REACHED;
		if (vs[i] + pe[i] >= 3)
			set[i] |= DP_TRAIN_MAX_PRE_EMPHASIS_REACHED;
	}
	s9dp_phy_drive(dp, vs, pe);

	return drm_dp_dpcd_write_data(&dp->aux, DP_TRAINING_LANE0_SET, set, dp->lanes);
}

static void s9dp_adjust(const u8 status[DP_LINK_STATUS_SIZE], unsigned int lanes,
			    u8 vs[DP_MAX_LANES], u8 pe[DP_MAX_LANES])
{
	int i;

	for (i = 0; i < lanes; i++) {
		vs[i] = drm_dp_get_adjust_request_voltage(status, i) >> DP_TRAIN_VOLTAGE_SWING_SHIFT;
		pe[i] = drm_dp_get_adjust_request_pre_emphasis(status, i) >> DP_TRAIN_PRE_EMPHASIS_SHIFT;
		pe[i] = min_t(u8, pe[i], 3 - vs[i]);
	}
}

static int s9dp_train_at(struct s9dp *dp, int rate)
{
	u8 status[DP_LINK_STATUS_SIZE];
	u8 vs[DP_MAX_LANES] = { }, pe[DP_MAX_LANES] = { }, last_vs = 0;
	bool enhanced = drm_dp_enhanced_frame_cap(dp->dpcd);
	u8 link[2];
	int tps, tries, same, ret;

	ret = s9dp_phy_rate(dp, rate, dp->lanes);
	if (ret)
		return ret;
	dp_update(dp, DP_SST1_MAIN_CONTROL, DP_SST1_ENHANCED_MODE,
		  enhanced ? DP_SST1_ENHANCED_MODE : 0);
	ret = s9dp_wait_pll(dp);
	if (ret)
		return ret;

	link[0] = drm_dp_link_rate_to_bw_code(rate);
	link[1] = dp->lanes | (enhanced ? DP_LANE_COUNT_ENHANCED_FRAME_EN : 0);
	ret = drm_dp_dpcd_write_data(&dp->aux, DP_LINK_BW_SET, link, 2);
	if (ret)
		return ret;

	/* clock recovery */
	s9dp_set_pattern(dp, 1);
	ret = drm_dp_dpcd_write_byte(&dp->aux, DP_TRAINING_PATTERN_SET,
				     DP_TRAINING_PATTERN_1 | DP_LINK_SCRAMBLING_DISABLE);
	if (ret < 0)
		return ret;
	for (tries = 0, same = 0; ; tries++) {
		ret = s9dp_set_drive(dp, vs, pe);
		if (ret)
			return ret;
		drm_dp_link_train_clock_recovery_delay(&dp->aux, dp->dpcd);
		ret = drm_dp_dpcd_read_link_status(&dp->aux, status);
		if (ret)
			return ret;
		if (drm_dp_clock_recovery_ok(status, dp->lanes))
			break;
		last_vs = vs[0];
		s9dp_adjust(status, dp->lanes, vs, pe);
		same = vs[0] == last_vs ? same + 1 : 0;
		if (tries >= 15 || same >= 4) {
			dev_info(dp->dev, "CR failed at %d: status %*ph\n", rate,
				 DP_LINK_STATUS_SIZE, status);
			return -EAGAIN;
		}
	}
	dev_info(dp->dev, "CR done at %d, swing %u/%u pre %u/%u\n", rate, vs[0], vs[1], pe[0], pe[1]);

	/* channel equalisation */
	tps = drm_dp_tps3_supported(dp->dpcd) ? 3 : 2;
	s9dp_set_pattern(dp, tps);
	ret = drm_dp_dpcd_write_byte(&dp->aux, DP_TRAINING_PATTERN_SET,
				     (tps == 3 ? DP_TRAINING_PATTERN_3 : DP_TRAINING_PATTERN_2) |
				     DP_LINK_SCRAMBLING_DISABLE);
	if (ret < 0)
		return ret;
	for (tries = 0; tries < 6; tries++) {
		drm_dp_link_train_channel_eq_delay(&dp->aux, dp->dpcd);
		ret = drm_dp_dpcd_read_link_status(&dp->aux, status);
		if (ret)
			return ret;
		if (!drm_dp_clock_recovery_ok(status, dp->lanes))
			break;
		if (drm_dp_channel_eq_ok(status, dp->lanes)) {
			s9dp_set_pattern(dp, 0);
			drm_dp_dpcd_write_byte(&dp->aux, DP_TRAINING_PATTERN_SET,
					       DP_TRAINING_PATTERN_DISABLE);
			dev_info(dp->dev, "link trained: %d x%d, TPS%d, swing %u/%u pre %u/%u\n",
				 rate, dp->lanes, tps, vs[0], vs[1], pe[0], pe[1]);
			return 0;
		}
		s9dp_adjust(status, dp->lanes, vs, pe);
		ret = s9dp_set_drive(dp, vs, pe);
		if (ret)
			return ret;
	}
	dev_info(dp->dev, "EQ failed at %d: status %*ph\n", rate, DP_LINK_STATUS_SIZE, status);
	return -EAGAIN;
}

/* the lane count the port's pin assignment gives DP */
static unsigned int s9dp_port_lanes(struct s9dp *dp)
{
	return READ_ONCE(dp->port_state) & MAX77705_DP_FOUR_LANES ? 4 : 2;
}

static int s9dp_train(struct s9dp *dp)
{
	int rate, ret;

	dp->lanes = s9dp_port_lanes(dp);

	ret = drm_dp_read_dpcd_caps(&dp->aux, dp->dpcd);
	if (ret)
		return ret;
	dp->dpcd_valid = true;
	dev_info(dp->dev, "sink DPCD %*ph\n", DP_RECEIVER_CAP_SIZE, dp->dpcd);
	/* a dock's DP-to-HDMI converter may take two lanes even on pin C */
	dp->lanes = min_t(unsigned int, dp->lanes, drm_dp_max_lane_count(dp->dpcd));
	if (dp->lanes != 2 && dp->lanes != 4)
		dp->lanes = 2;

	/* 1080p60 needs HBR on two lanes, 4K60 HBR2 on four; RBR is not tried */
	rate = min(drm_dp_max_link_rate(dp->dpcd), 540000);
	for (; rate >= 270000; rate = rate == 540000 ? 270000 : 0) {
		ret = s9dp_train_at(dp, rate);
		if (!ret) {
			dp->link_rate = rate;
			dp->trained = true;
			return 0;
		}
		s9dp_set_pattern(dp, 0);
		drm_dp_dpcd_write_byte(&dp->aux, DP_TRAINING_PATTERN_SET,
				       DP_TRAINING_PATTERN_DISABLE);
	}
	return ret ?: -EAGAIN;
}

/* SST1_LH_PWR_ON: the stream interface DECON2 feeds (decon_reg_start/stop) */
static int s9dp_lh(struct s9dp *dp, bool on)
{
	u32 v;
	int ret;

	dp_update(dp, DP_SST1_FUNCTION_EN, DP_SST1_LH_PWR_ON, on ? DP_SST1_LH_PWR_ON : 0);
	ret = readl_poll_timeout(dp->regs + DP_SST1_FUNCTION_EN, v,
				 !!(v & DP_SST1_LH_PWR_ON_STATUS) == on, 1, 20000);
	if (ret)
		dev_err(dp->dev, "LH P-channel power %s timed out (%08x)\n", on ? "on" : "off", v);
	else
		dp->lh = on;
	return ret;
}

/*
 * set_video_configuration() for CEA 1920x1080p60, then either the BIST
 * colour bars or the stream DECON2 sends, and VIDEO_EN.
 */
static int s9dp_video(struct s9dp *dp, bool on, bool bist,
			  const struct drm_display_mode *m)
{
	const u32 pclk = m->clock, bpp = 24;
	const u32 hact = m->hdisplay, hfp = m->hsync_start - m->hdisplay;
	const u32 hbp = m->htotal - m->hsync_end;
	const u32 vact = m->vdisplay, vfp = m->vsync_start - m->vdisplay;
	const u32 vbp = m->vtotal - m->vsync_end;
	u32 ls = dp->link_rate;		/* drm's link_rate is the symbol clock in kHz */
	u64 tu, tu_on, unit = 10000000000ULL;
	u32 i_off, f_off, i_on, f_on;

	if (!on) {
		dp_write(dp, DP_SST1_VIDEO_ENABLE, 0);
		dp_update(dp, DP_SST1_VIDEO_CONTROL, DP_VIDEO_STRM_VALID, 0);
		dp_write(dp, DP_SST1_BIST_CONTROL, 0);
		dp->bist = false;
		dp->video = false;
		return 0;
	}
	if (!dp->trained)
		return -ENOLINK;
	/* 24 bpp over the trained lanes: lanes x symbol clock x 8 bits */
	if ((u64)pclk * bpp > (u64)dp->lanes * ls * 8)
		return -ENOSPC;

	dp_update(dp, DP_SST1_VIDEO_CONTROL,
		  DP_VIDEO_CEA_RANGE | DP_VIDEO_BPC | DP_VIDEO_COLOR_FORMAT |
		  DP_VIDEO_VSYNC_POS | DP_VIDEO_HSYNC_POS,
		  (drm_match_cea_mode(m) ? DP_VIDEO_CEA_RANGE : 0) |
		  FIELD_PREP(DP_VIDEO_BPC, 1) |
		  (m->flags & DRM_MODE_FLAG_PVSYNC ? DP_VIDEO_VSYNC_POS : 0) |
		  (m->flags & DRM_MODE_FLAG_PHSYNC ? DP_VIDEO_HSYNC_POS : 0));
	dp_write(dp, DP_SST1_VTOTAL, m->vtotal);
	dp_write(dp, DP_SST1_HTOTAL, m->htotal);
	dp_write(dp, DP_SST1_VACTIVE, vact);
	dp_write(dp, DP_SST1_VFP, vfp);
	dp_write(dp, DP_SST1_VBP, vbp);
	dp_write(dp, DP_SST1_HACTIVE, hact);
	dp_write(dp, DP_SST1_HFP, hfp);
	dp_write(dp, DP_SST1_HBP, hbp);

	dp_write(dp, DP_SST1_MVID_MASTER, pclk >> 1);
	dp_write(dp, DP_SST1_NVID_MASTER, ls);
	dp_update(dp, DP_SST1_MAIN_CONTROL, DP_SST1_MVID_MODE, DP_SST1_MVID_MODE);
	dp_write(dp, DP_SST1_MVID_SFR, pclk);
	dp_write(dp, DP_SST1_NVID_SFR, ls);

	/* transfer unit fill, in 1e-10 steps as the CAL computes it */
	tu = div64_u64((u64)pclk * bpp * 32 * unit, (u64)dp->lanes * ls * 8);
	tu_on = div64_u64(tu * 1000, 976);
	i_off = div64_u64(tu, unit);
	f_off = div64_u64(tu - i_off * unit, 10);
	i_on = div64_u64(tu_on, unit);
	f_on = div64_u64(tu_on - i_on * unit, 10);
	dp_write(dp, DP_SST1_AS_MODE_CONTROL, 1);
	dp_write(dp, DP_SST1_AS_THR_SEL_FEC_OFF, 1);
	dp_write(dp, DP_SST1_AS_THR_SEL_FEC_ON, 1);
	dp_write(dp, DP_SST1_AS_INT_FEC_OFF, i_off);
	dp_write(dp, DP_SST1_AS_FRAC_FEC_OFF, f_off);
	dp_write(dp, DP_SST1_AS_THR_FEC_OFF, i_off <= 2 ? 7 : i_off <= 5 ? 8 : 9);
	dp_write(dp, DP_SST1_AS_INT_FEC_ON, i_on);
	dp_write(dp, DP_SST1_AS_FRAC_FEC_ON, f_on);
	dp_write(dp, DP_SST1_AS_THR_FEC_ON, i_on <= 2 ? 7 : i_on <= 5 ? 8 : 9);

	dp_write(dp, DP_SST1_VIDEO_TIMING_GEN, 1);
	dp_update(dp, DP_SST1_MAIN_CONTROL, DP_SST1_VIDEO_MODE, 0);

	if (bist) {
		dp_write(dp, DP_SST1_BIST_CONTROL, FIELD_PREP(DP_BIST_TYPE, 0));
		dp_update(dp, DP_SST1_VIDEO_CONTROL, DP_VIDEO_STRM_VALID, DP_VIDEO_STRM_VALID);
		dp_update(dp, DP_SST1_BIST_CONTROL, DP_BIST_EN, DP_BIST_EN);
	} else {
		dp_write(dp, DP_SST1_BIST_CONTROL, 0);
		dp_update(dp, DP_SST1_VIDEO_CONTROL, DP_VIDEO_STRM_VALID, 0);
	}
	dp_write(dp, DP_SST1_VIDEO_ENABLE, 1);
	dp->bist = bist;
	dp->video = !bist;
	dev_info(dp->dev, "%s %ux%u@%d (%u kHz) on, ls %u kHz, TU %u.%09u\n",
		 bist ? "BIST" : "video", hact, vact, drm_mode_vrefresh(m), pclk,
		 ls, i_off, f_off);
	return 0;
}

/* the stream, for the display controller (s9p-dp.h) */

int s9dp_stream_on(struct drm_bridge *bridge, const struct drm_display_mode *mode)
{
	struct s9dp *dp = bridge_to_dp(bridge);
	int ret;

	guard(mutex)(&dp->lock);
	ret = s9dp_power_on(dp);
	if (ret)
		return ret;
	if (!dp->trained) {
		ret = s9dp_train(dp);
		if (ret)
			goto err;
	}
	drm_mode_copy(&dp->mode, mode);
	dp->link_tries = 0;
	ret = s9dp_video(dp, true, false, mode);
	if (ret)
		goto err;
	ret = s9dp_lh(dp, true);
	if (ret)
		goto err;
	return 0;
err:
	dev_err(dp->dev, "stream %s failed: %d\n", mode->name, ret);
	s9dp_power_off(dp);
	return ret;
}
EXPORT_SYMBOL_GPL(s9dp_stream_on);

/* after DECON2 has stopped */
void s9dp_stream_off(struct drm_bridge *bridge)
{
	struct s9dp *dp = bridge_to_dp(bridge);

	guard(mutex)(&dp->lock);
	s9dp_power_off(dp);
}
EXPORT_SYMBOL_GPL(s9dp_stream_off);

static int s9dp_bridge_attach(struct drm_bridge *bridge, struct drm_encoder *encoder,
				  enum drm_bridge_attach_flags flags)
{
	struct s9dp *dp = bridge_to_dp(bridge);
	int ret;

	if (!(flags & DRM_BRIDGE_ATTACH_NO_CONNECTOR))
		return -EINVAL;

	dp->aux.drm_dev = encoder->dev;
	ret = drm_dp_aux_register(&dp->aux);
	if (ret) {
		dp->aux.drm_dev = NULL;
		return ret;
	}
	WRITE_ONCE(dp->aux_registered, true);

	return 0;
}

static void s9dp_bridge_detach(struct drm_bridge *bridge)
{
	struct s9dp *dp = bridge_to_dp(bridge);
	bool aux_registered = READ_ONCE(dp->aux_registered);

	WRITE_ONCE(dp->hpd_enabled, false);
	WRITE_ONCE(dp->aux_registered, false);
	cancel_work_sync(&dp->hpd_work);
	cancel_delayed_work_sync(&dp->link_work);
	WRITE_ONCE(dp->cec_registered, false);
	cancel_delayed_work_sync(&dp->cec_work);
	guard(mutex)(&dp->lock);
	if (dp->cec_adapter)
		drm_dp_cec_unregister_connector(&dp->aux);
	dp->cec_adapter = false;
	s9dp_power_off(dp);
	if (aux_registered)
		drm_dp_aux_unregister(&dp->aux);
	dp->aux.drm_dev = NULL;
}

/*
 * Connected while the alt mode is configured. The dock drops HPD when its
 * AUX has been idle for a while and raises it again on the first AUX
 * access, so HPD low alone does not mean the sink is gone.
 */
static enum drm_connector_status s9dp_bridge_detect(struct drm_bridge *bridge,
							struct drm_connector *connector)
{
	struct s9dp *dp = bridge_to_dp(bridge);

	return READ_ONCE(dp->port_state) & MAX77705_DP_CONFIGURED ?
	       connector_status_connected : connector_status_disconnected;
}

static const struct drm_edid *s9dp_read_edid(struct s9dp *dp,
						 struct drm_connector *connector)
{
	const struct drm_edid *edid;
	bool was_on;

	guard(mutex)(&dp->lock);
	was_on = dp->powered;
	if (!was_on && s9dp_power_on(dp))
		return NULL;
	dp->dpcd_valid = false;
	if (!drm_dp_read_dpcd_caps(&dp->aux, dp->dpcd))
		dp->dpcd_valid = true;
	edid = drm_edid_read_ddc(connector, &dp->aux.ddc);
	/*
	 * HDMI CEC, when the dock's DP-to-HDMI converter tunnels it over AUX
	 * (DPCD 0x3000); the EDID gives the CEC physical address.
	 */
	if (!dp->cec_adapter) {
		drm_dp_cec_register_connector(&dp->aux, connector);
		dp->cec_adapter = true;
		WRITE_ONCE(dp->cec_registered, true);
	}
	drm_dp_cec_set_edid(&dp->aux, edid ? drm_edid_raw(edid) : NULL);
	mod_delayed_work(system_dfl_wq, &dp->cec_work, 0);
	if (!was_on)
		s9dp_power_off(dp);
	return edid;
}

/*
 * Every EDID mode, but 1920x1080@60 is the one a compositor starts with
 * (TVs tend to prefer 4K, which two lanes cannot carry at 60 Hz).
 */
static int s9dp_bridge_get_modes(struct drm_bridge *bridge, struct drm_connector *connector)
{
	struct s9dp *dp = bridge_to_dp(bridge);
	const struct drm_edid *edid = s9dp_read_edid(dp, connector);
	struct drm_display_mode *m, *pick = NULL;
	int n;

	drm_edid_connector_update(connector, edid);
	n = drm_edid_connector_add_modes(connector);
	drm_edid_free(edid);
	if (!n) {
		n = drm_add_modes_noedid(connector, 1920, 1080);
		drm_set_preferred_mode(connector, 1920, 1080);
		return n;
	}

	list_for_each_entry(m, &connector->probed_modes, head) {
		if (m->hdisplay == 1920 && m->vdisplay == 1080 &&
		    drm_mode_vrefresh(m) == 60 && !(m->flags & DRM_MODE_FLAG_INTERLACE) &&
		    (!pick || m->clock > pick->clock))
			pick = m;
	}
	if (pick) {
		list_for_each_entry(m, &connector->probed_modes, head)
			m->type &= ~DRM_MODE_TYPE_PREFERRED;
		pick->type |= DRM_MODE_TYPE_PREFERRED;
	}
	return n;
}

static enum drm_mode_status s9dp_bridge_mode_valid(struct drm_bridge *bridge,
						       const struct drm_display_info *info,
						       const struct drm_display_mode *mode)
{
	struct s9dp *dp = bridge_to_dp(bridge);
	unsigned int lanes;
	int rate = 540000;

	if (dp->dpcd_valid)
		rate = min(drm_dp_max_link_rate(dp->dpcd), rate);
	lanes = s9dp_port_lanes(dp);
	if (dp->dpcd_valid)
		lanes = min_t(unsigned int, lanes, drm_dp_max_lane_count(dp->dpcd));
	if ((u64)mode->clock * 24 > (u64)lanes * rate * 8)
		return MODE_CLOCK_HIGH;
	if (mode->hdisplay > 4096 || mode->vdisplay > 2160)
		return MODE_BAD;
	if (mode->flags & DRM_MODE_FLAG_INTERLACE)
		return MODE_NO_INTERLACE;
	return MODE_OK;
}

static void s9dp_bridge_hpd_enable(struct drm_bridge *bridge)
{
	struct s9dp *dp = bridge_to_dp(bridge);

	WRITE_ONCE(dp->hpd_enabled, true);
	schedule_work(&dp->hpd_work);
}

static void s9dp_bridge_hpd_disable(struct drm_bridge *bridge)
{
	struct s9dp *dp = bridge_to_dp(bridge);

	WRITE_ONCE(dp->hpd_enabled, false);
}

static const struct drm_bridge_funcs s9dp_bridge_funcs = {
	.attach = s9dp_bridge_attach,
	.detach = s9dp_bridge_detach,
	.detect = s9dp_bridge_detect,
	.get_modes = s9dp_bridge_get_modes,
	.mode_valid = s9dp_bridge_mode_valid,
	.hpd_enable = s9dp_bridge_hpd_enable,
	.hpd_disable = s9dp_bridge_hpd_disable,
};

static void s9dp_hpd_work(struct work_struct *work)
{
	struct s9dp *dp = container_of(work, struct s9dp, hpd_work);
	bool connected;

	if (!READ_ONCE(dp->aux_registered))
		return;
	connected = READ_ONCE(dp->port_state) & MAX77705_DP_CONFIGURED;
	if (!connected) {
		dp->dpcd_valid = false;
		if (READ_ONCE(dp->cec_registered))
			drm_dp_cec_unset_edid(&dp->aux);
	}
	if (READ_ONCE(dp->hpd_enabled) && READ_ONCE(dp->aux_registered))
		drm_bridge_hpd_notify(&dp->bridge, connected ? connector_status_connected :
						     connector_status_disconnected);
}

/*
 * The sink's link status, after an IRQ_HPD or HPD coming back. The dock asks for the USB host role right after the
 * first training and resets its DP-to-HDMI converter for it: the link drops while the stream runs (lanes unlocked,
 * "no signal" on the TV), and nothing in DRM changes to train it again (2026-11-20, every boot with the TV plugged
 * in). A link that lost its lock is trained again where it is, the stream left running: the TV came back so.
 */
static void s9dp_link_work(struct work_struct *work)
{
	struct s9dp *dp = container_of(to_delayed_work(work), struct s9dp, link_work);
	u8 status[DP_LINK_STATUS_SIZE];
	int rate, ret;

	guard(mutex)(&dp->lock);
	if (!READ_ONCE(dp->aux_registered) ||
	    !(READ_ONCE(dp->port_state) & MAX77705_DP_CONFIGURED) ||
	    !dp->powered || !dp->video)
		return;
	ret = drm_dp_dpcd_read_link_status(&dp->aux, status);
	if (ret)
		goto again;
	if (dp->trained && drm_dp_channel_eq_ok(status, dp->lanes)) {
		dp->link_tries = 0;
		return;
	}
	dev_info(dp->dev, "link lost: status %*ph, training again\n", DP_LINK_STATUS_SIZE, status);
	rate = dp->link_rate;
	dp->trained = false;
	ret = s9dp_train(dp);
	/* the transfer units are worked out for the rate: a fallback needs them anew */
	if (!ret && dp->link_rate != rate)
		ret = s9dp_video(dp, true, false, &dp->mode);
	if (!ret) {
		dp->link_tries = 0;
		return;
	}
again:
	/* Do not retry after the bridge or Type-C alt mode has gone away. */
	if (!READ_ONCE(dp->aux_registered) ||
	    !(READ_ONCE(dp->port_state) & MAX77705_DP_CONFIGURED))
		return;
	/* the dock still busy (no AUX answer, no lock): again a little later, a few times */
	if (++dp->link_tries <= 5)
		mod_delayed_work(system_dfl_wq, &dp->link_work, msecs_to_jiffies(250 << dp->link_tries));
	else
		dev_warn(dp->dev, "link not trained again: %d\n", ret);
}

static int s9dp_port_event(struct notifier_block *nb, unsigned long state, void *data)
{
	struct s9dp *dp = container_of(nb, struct s9dp, nb);
	unsigned long old = READ_ONCE(dp->port_state);

	dev_dbg(dp->dev, "port state %lx\n", state);
	WRITE_ONCE(dp->port_state, state & ~MAX77705_DP_HPD_IRQ);
	if (!READ_ONCE(dp->aux_registered))
		return NOTIFY_OK;
	schedule_work(&dp->hpd_work);
	if ((state & MAX77705_DP_HPD_IRQ) && READ_ONCE(dp->cec_registered))
		mod_delayed_work(system_dfl_wq, &dp->cec_work, 0);
	/* the sink's word that its link changed, or HPD back after a drop: the last of a burst decides */
	if (state & MAX77705_DP_HPD_IRQ || state & ~old & MAX77705_DP_HPD)
		mod_delayed_work(system_dfl_wq, &dp->link_work, msecs_to_jiffies(100));
	return NOTIFY_OK;
}

static unsigned int cec_poll_ms = 50;
module_param(cec_poll_ms, uint, 0644);
MODULE_PARM_DESC(cec_poll_ms, "CEC: poll the sink's CEC IRQ every N ms (0: IRQ_HPD only)");

/*
 * A received CEC message, and the end of a transmit, set DP_CEC_IRQ in ESI1
 * and should raise IRQ_HPD. Docks deliver that Attention only now and then
 * (the PS176 one: none for minutes, then a burst), so poll ESI1 while the
 * sink is there; an IRQ_HPD just runs the poll at once.
 */
static void s9dp_cec_work(struct work_struct *work)
{
	struct s9dp *dp = container_of(to_delayed_work(work), struct s9dp,
					   cec_work);

	if (!READ_ONCE(dp->cec_registered) ||
	    !(READ_ONCE(dp->port_state) & MAX77705_DP_CONFIGURED))
		return;
	if (READ_ONCE(dp->powered))
		drm_dp_cec_irq(&dp->aux);
	if (READ_ONCE(cec_poll_ms))
		queue_delayed_work(system_dfl_wq, &dp->cec_work,
				   msecs_to_jiffies(READ_ONCE(cec_poll_ms)));
}

/* debugfs */

static ssize_t power_write(struct file *f, const char __user *ubuf, size_t len, loff_t *ppos)
{
	struct s9dp *dp = file_inode(f)->i_private;
	bool on;
	int ret;

	ret = kstrtobool_from_user(ubuf, len, &on);
	if (ret)
		return ret;
	guard(mutex)(&dp->lock);
	if (on)
		ret = s9dp_power_on(dp);
	else
		s9dp_power_off(dp);
	return ret ?: len;
}

static ssize_t train_write(struct file *f, const char __user *ubuf, size_t len, loff_t *ppos)
{
	struct s9dp *dp = file_inode(f)->i_private;
	int ret;

	guard(mutex)(&dp->lock);
	if (!dp->powered)
		return -ENODEV;
	dp->trained = false;
	ret = s9dp_train(dp);
	return ret ?: len;
}

static ssize_t bist_write(struct file *f, const char __user *ubuf, size_t len, loff_t *ppos)
{
	struct s9dp *dp = file_inode(f)->i_private;
	bool on;
	int ret;

	ret = kstrtobool_from_user(ubuf, len, &on);
	if (ret)
		return ret;
	guard(mutex)(&dp->lock);
	if (!dp->powered)
		return -ENODEV;
	ret = s9dp_video(dp, on, true, &s9dp_bist_mode);
	return ret ?: len;
}

static ssize_t video_write(struct file *f, const char __user *ubuf, size_t len, loff_t *ppos)
{
	struct s9dp *dp = file_inode(f)->i_private;
	bool on;
	int ret;

	ret = kstrtobool_from_user(ubuf, len, &on);
	if (ret)
		return ret;
	guard(mutex)(&dp->lock);
	if (!dp->powered)
		return -ENODEV;
	ret = s9dp_video(dp, on, false, &s9dp_bist_mode);
	return ret ?: len;
}

static ssize_t lh_write(struct file *f, const char __user *ubuf, size_t len, loff_t *ppos)
{
	struct s9dp *dp = file_inode(f)->i_private;
	bool on;
	int ret;

	ret = kstrtobool_from_user(ubuf, len, &on);
	if (ret)
		return ret;
	guard(mutex)(&dp->lock);
	if (!dp->powered)
		return -ENODEV;
	ret = s9dp_lh(dp, on);
	return ret ?: len;
}

static ssize_t dpcd_read(struct file *f, char __user *ubuf, size_t len, loff_t *ppos)
{
	struct s9dp *dp = file_inode(f)->i_private;
	u8 buf[DP_AUX_MAX_PAYLOAD_BYTES];
	ssize_t ret;

	if (*ppos >= 0x100000)
		return 0;
	len = min_t(size_t, len, sizeof(buf));
	len = min_t(size_t, len, 0x100000 - *ppos);
	guard(mutex)(&dp->lock);
	ret = drm_dp_dpcd_read(&dp->aux, *ppos, buf, len);
	if (ret <= 0)
		return ret ?: -EIO;
	if (copy_to_user(ubuf, buf, ret))
		return -EFAULT;
	*ppos += ret;
	return ret;
}

static ssize_t dpcd_write(struct file *f, const char __user *ubuf, size_t len, loff_t *ppos)
{
	struct s9dp *dp = file_inode(f)->i_private;
	u8 buf[DP_AUX_MAX_PAYLOAD_BYTES];
	ssize_t ret;

	if (*ppos >= 0x100000)
		return -ENOSPC;
	len = min_t(size_t, len, sizeof(buf));
	len = min_t(size_t, len, 0x100000 - *ppos);
	if (copy_from_user(buf, ubuf, len))
		return -EFAULT;
	guard(mutex)(&dp->lock);
	ret = drm_dp_dpcd_write(&dp->aux, *ppos, buf, len);
	if (ret <= 0)
		return ret ?: -EIO;
	*ppos += ret;
	return ret;
}

static int edid_show(struct seq_file *s, void *unused)
{
	struct s9dp *dp = s->private;
	u8 edid[256], offset = 0;
	struct i2c_msg msgs[] = {
		{ .addr = 0x50, .flags = 0, .len = 1, .buf = &offset },
		{ .addr = 0x50, .flags = I2C_M_RD, .len = 128, .buf = edid },
	};
	int ret, len = 128;

	guard(mutex)(&dp->lock);
	if (!dp->powered)
		return -ENODEV;
	ret = i2c_transfer(&dp->aux.ddc, msgs, 2);
	if (ret != 2)
		return ret < 0 ? ret : -EIO;
	if (edid[126]) {
		offset = 128;
		msgs[1].buf = edid + 128;
		if (i2c_transfer(&dp->aux.ddc, msgs, 2) == 2)
			len = 256;
	}
	seq_write(s, edid, len);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(edid);

static int regs_show(struct seq_file *s, void *unused)
{
	struct s9dp *dp = s->private;
	static const u32 regs[] = {
		0x0000, 0x0004, 0x0008, 0x000c, 0x0010, 0x0014, 0x0018, 0x001c,
		0x002c, 0x0108, 0x1000, 0x1018, 0x101c, 0x3000, 0x3004, 0x3008,
		0x5000, 0x5024, 0x5028, 0x5400, 0x5404, 0x5408, 0x5450, 0x5460,
	};
	int i;

	guard(mutex)(&dp->lock);
	seq_printf(s, "powered %d trained %d (rate %d) bist %d video %d lh %d port %d\n",
		   dp->powered, dp->trained, dp->link_rate, dp->bist, dp->video, dp->lh,
		   dp->port_val);
	if (!dp->powered)
		return 0;
	for (i = 0; i < ARRAY_SIZE(regs); i++)
		seq_printf(s, "%04x: %08x\n", regs[i], dp_read(dp, regs[i]));
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(regs);

static const struct file_operations power_fops = {
	.owner = THIS_MODULE, .write = power_write,
};
static const struct file_operations train_fops = {
	.owner = THIS_MODULE, .write = train_write,
};
static const struct file_operations bist_fops = {
	.owner = THIS_MODULE, .write = bist_write,
};
static const struct file_operations video_fops = {
	.owner = THIS_MODULE, .write = video_write,
};
static const struct file_operations lh_fops = {
	.owner = THIS_MODULE, .write = lh_write,
};
static const struct file_operations dpcd_fops = {
	.owner = THIS_MODULE, .read = dpcd_read, .write = dpcd_write,
	.llseek = default_llseek,
};

static int s9dp_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct resource *res;
	struct s9dp *dp;
	int ret;

	dp = devm_drm_bridge_alloc(dev, struct s9dp, bridge, &s9dp_bridge_funcs);
	if (IS_ERR(dp))
		return PTR_ERR(dp);
	dp->dev = dev;
	ret = devm_mutex_init(dev, &dp->lock);
	if (ret)
		return ret;

	ret = s9dp_check_clocks(dev);
	if (ret)
		return ret;
	dp->regs = devm_platform_ioremap_resource_byname(pdev, "dp");
	if (IS_ERR(dp->regs))
		return PTR_ERR(dp->regs);
	dp->pma = devm_platform_ioremap_resource_byname(pdev, "pma");
	if (IS_ERR(dp->pma))
		return PTR_ERR(dp->pma);
	/* inside the USB PHY's region, which it has requested: mapped, not requested */
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "usbcon");
	if (!res || resource_size(res) < USBCON_COMBO_PMA_CTRL + 4)
		return dev_err_probe(dev, -EINVAL, "usbcon region\n");
	dp->usbcon = devm_ioremap(dev, res->start, resource_size(res));
	if (!dp->usbcon)
		return -ENOMEM;
	dp->gtc = devm_clk_get_optional(dev, "gtc");
	if (IS_ERR(dp->gtc))
		return dev_err_probe(dev, PTR_ERR(dp->gtc), "gtc clock\n");

	/* AUX switch off until a sink is there, as downstream's probe leaves it */
	dp->aux_en = devm_gpiod_get(dev, "aux-en", GPIOD_OUT_LOW);
	if (IS_ERR(dp->aux_en))
		return dev_err_probe(dev, PTR_ERR(dp->aux_en), "aux-en gpio\n");
	dp->sbu_sel = devm_gpiod_get(dev, "sbu-sel", GPIOD_ASIS);
	if (IS_ERR(dp->sbu_sel))
		return dev_err_probe(dev, PTR_ERR(dp->sbu_sel), "sbu-sel gpio\n");
	/* the USB/DP PHY reads the same input */
	dp->port = devm_gpiod_get(dev, "port", GPIOD_IN | GPIOD_FLAGS_BIT_NONEXCLUSIVE);
	if (IS_ERR(dp->port))
		return dev_err_probe(dev, PTR_ERR(dp->port), "port gpio\n");

	dp->aux.name = "s9dp";
	dp->aux.dev = dev;
	dp->aux.transfer = s9dp_aux_transfer;
	drm_dp_aux_init(&dp->aux);

	dev_info(dev, "version %08x, COMBO_PMA_CTRL %08x\n", dp_read(dp, 0),
		 readl(dp->usbcon + USBCON_COMBO_PMA_CTRL));

	dp->debugfs = debugfs_create_dir("s9dp", NULL);
	debugfs_create_file("power", 0200, dp->debugfs, dp, &power_fops);
	debugfs_create_file("train", 0200, dp->debugfs, dp, &train_fops);
	debugfs_create_file("bist", 0200, dp->debugfs, dp, &bist_fops);
	debugfs_create_file("video", 0200, dp->debugfs, dp, &video_fops);
	debugfs_create_file("lh", 0200, dp->debugfs, dp, &lh_fops);
	debugfs_create_file("dpcd", 0600, dp->debugfs, dp, &dpcd_fops);
	debugfs_create_file("edid", 0400, dp->debugfs, dp, &edid_fops);
	debugfs_create_file("regs", 0400, dp->debugfs, dp, &regs_fops);

	platform_set_drvdata(pdev, dp);

	INIT_WORK(&dp->hpd_work, s9dp_hpd_work);
	INIT_DELAYED_WORK(&dp->cec_work, s9dp_cec_work);
	INIT_DELAYED_WORK(&dp->link_work, s9dp_link_work);
	dp->lanes = 2;
	dp->bridge.of_node = dev->of_node;
	dp->bridge.type = DRM_MODE_CONNECTOR_DisplayPort;
	dp->bridge.ops = DRM_BRIDGE_OP_DETECT | DRM_BRIDGE_OP_MODES | DRM_BRIDGE_OP_HPD;
	ret = devm_drm_bridge_add(dev, &dp->bridge);
	if (ret)
		return ret;

	dp->nb.notifier_call = s9dp_port_event;
	return max77705_dp_register_notifier(&dp->nb);
}

static void s9dp_remove(struct platform_device *pdev)
{
	struct s9dp *dp = platform_get_drvdata(pdev);

	max77705_dp_unregister_notifier(&dp->nb);
	cancel_work_sync(&dp->hpd_work);
	cancel_delayed_work_sync(&dp->link_work);
	WRITE_ONCE(dp->cec_registered, false);
	cancel_delayed_work_sync(&dp->cec_work);
	debugfs_remove_recursive(dp->debugfs);
	guard(mutex)(&dp->lock);
	s9dp_power_off(dp);
}

static const struct of_device_id s9dp_of_match[] = {
	{ .compatible = "samsung,exynos9810-dp" },
	{ }
};
MODULE_DEVICE_TABLE(of, s9dp_of_match);

static struct platform_driver s9dp_driver = {
	.probe = s9dp_probe,
	.remove = s9dp_remove,
	.driver = {
		.name = "s9p-dp",
		.of_match_table = s9dp_of_match,
		/* the DECON driver holds the bridge from its probe on */
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(s9dp_driver);

MODULE_DESCRIPTION("Galaxy S9 (Exynos 9810) DisplayPort link controller");
MODULE_LICENSE("GPL");
