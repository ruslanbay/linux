// SPDX-License-Identifier: GPL-2.0
/*
 * From SheroAbi's galaxy-s9plus-mainline-linux (src/gpu/drm/s9p/s9p-decon.c,
 * commit bcee601, GPL-2.0), but for the panel's physical size: the Galaxy S9
 * (starlte) has the S9+'s pipeline (DECON0, DSIM0, an S6E3HA8 at 1440x2960 in
 * command mode, left running by S-Boot) on a 5.8" panel, 64 x 132 mm.
 *
 * DECON scanout for the Galaxy S9 (starlte, Exynos 9810) under mainline.
 *
 * Samsung's bootloader leaves DECON0 (0x16030000) scanning out the boot
 * framebuffer at 0xcc000000 through DSIM0, with the panel fully configured
 * and running. This driver adopts that pipeline unchanged and owns exactly
 * two things afterwards:
 *
 *  1. the IDMA scanout base address of the live window, and
 *  2. the update/trigger handshake that makes a new base address visible.
 *
 * The stock panel runs MIPI command mode with hardware (TE) trigger
 * (stock DT: psr_mode=2, trig_mode=0, dsi_mode=0). In that mode a new
 * frame is transferred only after the shadow update has been requested
 * AND the hardware trigger has been unmasked; the next TE edge starts
 * the transfer. The handshake follows Samsung's exynos9 CAL model
 * (cal_9845 decon_reg.c: decon_reg_update_req_and_unmask /
 * wait_update_done_and_mask):
 *
 *      wait until shadow request idle
 *      write IDMA_IN_BASE_ADDR_Y(ch)
 *      wmb
 *      SHADOW_REG_UPDATE_REQ = BIT(31) | BIT(win)   (global + window)
 *      RMW HW_SW_TRIG_CONTROL: set HW_TRIG_EN, clear HW_TRIG_MASK_DECON
 *      next TE edge latches and transfers; FRAME_START IRQ completes flips
 *
 * Everything else -- window geometry, format, size, channel map, DSC,
 * OUTFIFO, DSIM, panel, clocks, power -- is inherited from sboot and
 * never written. The trigger control register is only ever modified
 * read-modify-write: uniLoader's proven unlock value 0x1281 sets bits
 * (12|9|7|0) that this generation's header does not fully name, so the
 * unknown bits must survive every write.
 *
 * The live (window, channel) pair is identified by consistency, never by
 * one enable bit: window enabled && channel == CHMAP(win) &&
 * IDMA base == 0xcc000000. The driver name is "exynos" so Mesa pairs it
 * with Panfrost through kmsro.
 */
#include <linux/aperture.h>
#include <linux/backlight.h>
#include <linux/bitfield.h>
#include <linux/cleanup.h>
#include <linux/device/faux.h>
#include <linux/ktime.h>
#include <linux/mutex.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/sysfs.h>
#include <linux/unaligned.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

#include <drm/clients/drm_client_setup.h>
#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_bridge.h>
#include <drm/drm_bridge_connector.h>
#include <drm/drm_color_mgmt.h>
#include <drm/drm_crtc_helper.h>
#include <drm/drm_drv.h>
#include <linux/delay.h>
#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_fbdev_dma.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_module.h>
#include <drm/drm_prime.h>
#include <drm/drm_print.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_simple_kms_helper.h>
#include <drm/drm_vblank.h>
#include <linux/iopoll.h>
#include <linux/of.h>
#include <video/mipi_display.h>

#include "s9p-dp.h"

#define DRIVER_NAME "exynos"

/* The framebuffer sboot scans out (its boot logo), from the port's DT. */
#define S9P_SBOOT_FB_BASE	0xcc000000

/* DECON0, 0x16030000 */
#define DECON_INTERRUPT_ENABLE		0x0040
#define  DECON_FRAME_START_INT_EN	BIT(12)
#define  DECON_INT_EN			BIT(0)
#define DECON_INTERRUPT_PENDING		0x004c
#define  DECON_FRAME_START_INT_PEND	BIT(12)
#define  DECON_FRAME_DONE_INT_PEND	BIT(13)
#define  DECON_EXTRA_INT_PEND		BIT(4)
#define DECON_EXTRA_INTERRUPT_PENDING	0x0050
#define DECON_GLOBAL_CONTROL		0x0000
#define  DECON_GLOBAL_IDLE_STATUS	BIT(5)
#define DECON_SHADOW_REG_UPDATE_REQ	0x0060
#define  DECON_SHADOW_REQ_GLOBAL	BIT(31)
#define  DECON_SHADOW_REQ_WIN(win)	BIT(win)
#define DECON_HW_SW_TRIG_CONTROL	0x0070
#define  DECON_HW_TRIG_EN		BIT(0)
#define  DECON_HW_TRIG_MASK_DECON	BIT(4)
#define DECON_DATA_PATH_CONTROL_0	0x0214
#define  DECON_WIN_EN(win)		BIT(4 * (win) + 0)
#define DECON_DATA_PATH_CONTROL_1	0x0218
#define DECON_MAX_WIN			6

/* Blender window registers, per window inside the DECON block */
#define WIN_START_POSITION(win)		(0x1008 + (win) * 0x30)
#define WIN_END_POSITION(win)		(0x100c + (win) * 0x30)

/* DPU_DMA channels, 0x16071000 + 0x1000 * channel.
 * Each channel has TWO banks: the normal registers (0x000.., the queued
 * state a flip writes) and a hardware shadow copy at +0x800 mirroring the
 * ACTIVE scanout state (the vendor dumps it as "SHADOW SFR").
 *
 * NOTE (measured live on this device, bootfb build, display active):
 * the fetch channel behind the sboot framebuffer is channel 0 -- exactly
 * what the stock DT's decon_f node declares with default_idma = <0x0>.
 * Channel 0 reads IN_CON=02000000 (format 0 = ARGB8888, IC_MAX 64),
 * SRC/IMG_SIZE=0b9005a0 (2960x1440) and BASE=0xcc000000 in BOTH banks;
 * channels 1..5 -- including the one the window's CHMAP nibble (5) would
 * suggest -- are all zero. The CHMAP value is a DMA *type* (G0/G1/VG0/
 * VG1/VGF0/VGF1), not the hardware channel index; sboot bypassed that
 * mapping and wired the window straight to channel 0. The driver must
 * therefore INHERIT the channel configuration untouched (programming
 * base=0 into the live channel kills the scanout) and only ever write
 * the base address for a flip. */
#define IDMA_SHD_BANK			0x800
#define IDMA_IN_CON			0x0008
#define  IDMA_IMG_FORMAT_XRGB8888	(4u << 11)
#define  IDMA_IMG_FORMAT_MASK		(0x1fu << 11)
#define IDMA_SRC_SIZE			0x0010
#define IDMA_IMG_SIZE			0x0018
#define IDMA_IN_BASE_ADDR_Y		0x0040

/*
 * DSIM0 (0x16080000), the MIPI host the bootloader configured and left
 * running. The driver never reconfigures its link; it only sends the panel
 * commands through its packet FIFOs (s9p_dsim_send()). Layout from the
 * vendor register header (dpu_9810/regs-dsim.h): the payload FIFO takes 32
 * bits a write, the header FIFO the data type in bits 7:0 and the two data
 * bytes (or the word count) in bits 23:8, and bit 24 asks for a bus
 * turnaround, which a write does not.
 */
#define DSIM_PHYS			0x16080000
#define DSIM_INTSRC			0x0050
#define  DSIM_INTSRC_PH_FIFO_EMPTY	BIT(28)
#define DSIM_PKTHDR			0x0058
#define  DSIM_PKTHDR_DATA		GENMASK(23, 0)
#define DSIM_PAYLOAD			0x005c
#define DSIM_FIFOCTRL			0x0068
#define  DSIM_FIFOCTRL_EMPTY_PH_SFR	BIT(10)

/*
 * DCS timing from the MIPI DCS specification, which every Samsung AMOLED
 * controller in this family follows: after enter_sleep_mode the panel needs
 * a frame before its supplies are down, and after exit_sleep_mode the
 * internal boost converter needs 120 ms before it can be told to display
 * again. Sending set_display_on too early leaves the panel dark.
 */
#define PANEL_SLEEP_DELAY_MS		120
#define PANEL_FRAME_DELAY_MS		20

/*
 * Sending the panel DCS display-off is the difference between a black
 * screen and a dark one: the pixels stop emitting instead of being told to
 * show black. Switchable because it is the one thing here that writes to a
 * block the bootloader owns.
 */
static bool s9p_panel_dcs = true;
module_param_named(panel_dcs, s9p_panel_dcs, bool, 0644);
MODULE_PARM_DESC(panel_dcs, "send the panel DCS display off/on when blanking");

/*
 * set_display_off alone stops the emission but leaves the panel controller,
 * its gate driver and its boost converter running -- perhaps 150 mW, and on
 * a panel with a damaged spot it is still visibly lit from behind.
 * enter_sleep_mode is what actually shuts those down.
 *
 * It is a separate switch from panel_dcs because it is the riskier half: a
 * panel that does not come back out of sleep stays dark until the next
 * reboot, and this port does not carry the panel's power-on sequence (sboot
 * owns it).
 */
static bool s9p_panel_sleep = true;
module_param_named(panel_sleep, s9p_panel_sleep, bool, 0644);
MODULE_PARM_DESC(panel_sleep, "also put the panel into sleep mode when blanking");

#define PANEL_W				1440
#define PANEL_H				2960

#define DECON_SCALED_SIZE_CONTROL_0	0x00a0
#define DECON_OUTFIFO_SIZE_CONTROL_0	0x0120
#define DECON_BLENDER_BG_IMAGE_SIZE_0	0x0200
#define DECON_DATA_PATH_CONTROL_2	0x0230
#define DPP_IMG_SIZE			0x0018

/* the S6E3HA8's test key levels (s9p_test_key) */
#define S9P_KEY_LEVELS			3

/*
 * FHD+ (the S9's resolution, as the owner chose it 12-23): the picture is
 * 1080x2220, and the S6E3HA8 scales it up to its 1440x2960 itself. Stock
 * calls the panel's resolutions DSU modes and switches between them in
 * set_dsu_config() (dpu_9810/dsu.c); its "Screen resolution" setting picks
 * mode 2, FHD+. Here the switch is made once, at probe, before the DRM
 * device exists (s9p_set_dsu_config()), and only from exactly what S-Boot
 * leaves for mode 1: a bootloader that set anything else keeps its mode.
 */
static bool s9p_fhd = true;
module_param_named(fhd, s9p_fhd, bool, 0444);
MODULE_PARM_DESC(fhd, "1080x2220 (FHD+), scaled up by the panel; 0 keeps the bootloader's 1440x2960");

/* the two DSU modes used here, as indexes into the tables below */
enum s9p_dsu {
	S9P_DSU_WQHD,		/* stock's DSU_MODE_1, 1440x2960 */
	S9P_DSU_FHD,		/* stock's DSU_MODE_2, 1080x2220 */
	S9P_DSU_MODES
};

static const struct {
	unsigned int w, h;
} s9p_dsu_size[S9P_DSU_MODES] = {
	[S9P_DSU_WQHD] = { 1440, 2960 },
	[S9P_DSU_FHD] = { 1080, 2220 },
};

/* Registers, from stock's regs-decon.h and regs-dsim.h */
#define DECON_OUTFIFO_SIZE_CONTROL_1	0x0124
#define DECON_OUTFIFO_SIZE_CONTROL_2	0x0128
#define  DECON_COMP_OUTIF_PATH		GENMASK(7, 0)
#define  DECON_DPATH_DSCC_DSCENC01_OUTFIFO01_DSIMIF0	0x0b1
#define DECON_DSC(n)			(0x4000 + 0x1000 * (n))	/* DSC0/1_OFFSET */
#define DSIM_NUM_OF_TRANSFER		0x0030
#define DSIM_UNDERRUN_CTRL		0x0034
#define DSIM_THRESHOLD			0x0038
#define DSIM_RESOL			0x003c
#define DSIM_SLICE01			0x0078
#define DPP0_PHYS			0x16021000	/* channel 0's DPP (G0) */

/* one register field and its value in each mode */
struct s9p_dsu_field {
	u16 reg;
	u32 mask;
	u32 val[S9P_DSU_MODES];
};

#define S9P_HW(h, w)			((h) << 16 | (w))

/*
 * DECON0, as decon_reg_set_dsu() sets it with two DSC encoders: the
 * blender's and the scaled size, and the output FIFOs, whose width is the
 * compressed one, CEIL(slice width / 6) * 2 (decon_reg_config_data_path_size()).
 */
static const struct s9p_dsu_field s9p_dsu_decon[] = {
	{ DECON_BLENDER_BG_IMAGE_SIZE_0, 0x3fff3fff,
	  { S9P_HW(2960, 1440), S9P_HW(2220, 1080) } },
	{ DECON_SCALED_SIZE_CONTROL_0,   0x3fff3fff,
	  { S9P_HW(2960, 1440), S9P_HW(2220, 1080) } },
	{ DECON_OUTFIFO_SIZE_CONTROL_0,  0x3fff3fff,
	  { S9P_HW(2960, 240), S9P_HW(2220, 180) } },
	{ DECON_OUTFIFO_SIZE_CONTROL_1,  0x00003fff, { 240, 180 } },
	{ DECON_OUTFIFO_SIZE_CONTROL_2,  0x3fff3fff,
	  { S9P_HW(40, 240), S9P_HW(30, 180) } },
};

/*
 * Each DSC encoder compresses one half of the picture as one slice, 720 or
 * 540 pixels wide and 40 or 30 lines high (the stock DT's lcd_info). The
 * values are what stock's dsc_calc_pps_info() works out for that, as
 * dsc_reg_set_pps() writes them (with its fixed initial_dec_delay of 1B4h),
 * and dsc_reg_init()'s remainder and groups per line; the masks are its
 * fields'.
 */
static const struct s9p_dsu_field s9p_dsu_dsc[] = {
	/* DSC_CONTROL3: remainder 3, groups per line (slice width + 2) / 3 */
	{ 0x0c, 0x000033ff, { 3 << 12 | 240, 3 << 12 | 180 } },
	/* PPS04-07: comp_cfg 30h, 8 bits a pixel, the picture's height */
	{ 0x24, 0x3fffffff, { 0x3080u << 16 | 2960, 0x3080u << 16 | 2220 } },
	/* PPS08-11: the encoder's picture width, the slice height */
	{ 0x28, 0xffffffff, { S9P_HW(720, 40), S9P_HW(540, 30) } },
	/* PPS12-15: the slice width, the chunk size */
	{ 0x2c, 0xffffffff, { S9P_HW(720, 720), S9P_HW(540, 540) } },
	/* PPS16-19: initial transmit and decode delay */
	{ 0x30, 0x03ffffff, { S9P_HW(0x200, 0x1b4), S9P_HW(0x200, 0x1b4) } },
	/* PPS20-23: initial scale value, scale increment interval */
	{ 0x34, 0x003fffff, { S9P_HW(0x20, 0x046c), S9P_HW(0x20, 0x02e3) } },
	/* PPS24-27: scale decrement interval, first line's BPG offset */
	{ 0x38, 0x0fff001f, { S9P_HW(0x0a, 0x0c), S9P_HW(0x07, 0x0c) } },
	/* PPS28-31: the other lines' and the slice's BPG offset */
	{ 0x3c, 0xffffffff, { S9P_HW(0x0277, 0x01e9), S9P_HW(0x0350, 0x0364) } },
	/* PPS32-35: initial and final offset */
	{ 0x40, 0xffffffff, { S9P_HW(0x1800, 0x10f0), S9P_HW(0x1800, 0x10f0) } },
};

/*
 * DSIM0, as dsim_reg_set_dsu() sets it for a compressed picture: a third of
 * the width per line, as many transfers as lines, two slices. The underrun
 * reference is S-Boot's own value for mode 1 and the stock DT's
 * cmd_underrun_lp_ref for mode 2.
 */
static const struct s9p_dsu_field s9p_dsu_dsim[] = {
	{ DSIM_NUM_OF_TRANSFER, 0x000fffff, { 2960, 2220 } },
	{ DSIM_UNDERRUN_CTRL,   0x0000ffff, { 0x0bce, 0x14ef } },
	{ DSIM_THRESHOLD,       0x0000ffff, { 1440 / 3, 1080 / 3 } },
	{ DSIM_RESOL,           0x1fff1fff,
	  { S9P_HW(2960, 1440 / 3), S9P_HW(2220, 1080 / 3) } },
	{ DSIM_SLICE01,         0x1fff1fff,
	  { S9P_HW(720, 720), S9P_HW(540, 540) } },
};

/*
 * The panel's side: stock's star_a3_s0 tables for the DSC decoder's
 * compression command (star_a3_s0_dsc_table, on), its PPS
 * (star_a3_s0_pps_table, the rest of each row zero), the picture's column
 * and page window (star_a3_s0_caset_table, _paset_table) and the scaler
 * (star_a3_s0_scaler_table: off, or on at 1.78 times by area).
 */
static const u8 s9p_dsc_on[] = { 0x01 };

static const u8 s9p_pps[S9P_DSU_MODES][128] = {
	[S9P_DSU_WQHD] = {	/* DSU mode 1: 1440x2960, slices 720x40 */
		0x11, 0x00, 0x00, 0x89, 0x30, 0x80, 0x0b, 0x90,
		0x05, 0xa0, 0x00, 0x28, 0x02, 0xd0, 0x02, 0xd0,
		0x02, 0x00, 0x02, 0x68, 0x00, 0x20, 0x04, 0x6c,
		0x00, 0x0a, 0x00, 0x0c, 0x02, 0x77, 0x01, 0xe9,
		0x18, 0x00, 0x10, 0xf0, 0x03, 0x0c, 0x20, 0x00,
		0x06, 0x0b, 0x0b, 0x33, 0x0e, 0x1c, 0x2a, 0x38,
		0x46, 0x54, 0x62, 0x69, 0x70, 0x77, 0x79, 0x7b,
		0x7d, 0x7e, 0x01, 0x02, 0x01, 0x00, 0x09, 0x40,
		0x09, 0xbe, 0x19, 0xfc, 0x19, 0xfa, 0x19, 0xf8,
		0x1a, 0x38, 0x1a, 0x78, 0x1a, 0xb6, 0x2a, 0xf6,
		0x2b, 0x34, 0x2b, 0x74, 0x3b, 0x74, 0x6b, 0xf4,
	},
	[S9P_DSU_FHD] = {	/* DSU mode 2: 1080x2220, slices 540x30 */
		0x11, 0x00, 0x00, 0x89, 0x30, 0x80, 0x08, 0xac,
		0x04, 0x38, 0x00, 0x1e, 0x02, 0x1c, 0x02, 0x1c,
		0x02, 0x00, 0x02, 0x0e, 0x00, 0x20, 0x02, 0xe3,
		0x00, 0x07, 0x00, 0x0c, 0x03, 0x50, 0x03, 0x64,
		0x18, 0x00, 0x10, 0xf0, 0x03, 0x0c, 0x20, 0x00,
		0x06, 0x0b, 0x0b, 0x33, 0x0e, 0x1c, 0x2a, 0x38,
		0x46, 0x54, 0x62, 0x69, 0x70, 0x77, 0x79, 0x7b,
		0x7d, 0x7e, 0x01, 0x02, 0x01, 0x00, 0x09, 0x40,
		0x09, 0xbe, 0x19, 0xfc, 0x19, 0xfa, 0x19, 0xf8,
		0x1a, 0x38, 0x1a, 0x78, 0x1a, 0xb6, 0x2a, 0xf6,
		0x2b, 0x34, 0x2b, 0x74, 0x3b, 0x74, 0x6b, 0xf4,
	},
};

static const u8 s9p_caset[S9P_DSU_MODES][5] = {
	[S9P_DSU_WQHD] = { MIPI_DCS_SET_COLUMN_ADDRESS, 0x00, 0x00, 0x05, 0x9f },
	[S9P_DSU_FHD] = { MIPI_DCS_SET_COLUMN_ADDRESS, 0x00, 0x00, 0x04, 0x37 },
};

static const u8 s9p_paset[S9P_DSU_MODES][5] = {
	[S9P_DSU_WQHD] = { MIPI_DCS_SET_PAGE_ADDRESS, 0x00, 0x00, 0x0b, 0x8f },
	[S9P_DSU_FHD] = { MIPI_DCS_SET_PAGE_ADDRESS, 0x00, 0x00, 0x08, 0xab },
};

static const u8 s9p_scaler[S9P_DSU_MODES][6] = {
	[S9P_DSU_WQHD] = { 0xba, 0x01, 0x26, 0x08, 0x08, 0xf3 },
	[S9P_DSU_FHD] = { 0xba, 0x02, 0x26, 0x08, 0x08, 0xf3 },
};

struct s9p_decon {
	struct drm_device drm;
	struct drm_simple_display_pipe pipe;
	struct drm_connector connector;
	void __iomem *decon;
	void __iomem *dpp;		/* DPU_DMA region 0x16070000; the IDMA
					 * channel registers sit at
					 * 0x16071000 + 0x1000 * channel */
	unsigned int win;		/* the window sboot left scanning */
	unsigned int chan;		/* DPU_DMA channel behind that window */
	unsigned int width, height;
	unsigned int fetch_w;		/* the fetch channel's line, pixels */
	enum s9p_dsu dsu;		/* the panel's resolution (FHD+) */
	void __iomem *dpp_ch0;		/* channel 0's DPP, for its size */
	bool command_mode;		/* stock DT psr_mode=2: TE-driven */
	bool hw_trigger;		/* stock DT trig_mode=0 */
	bool enabled;
	/*
	 * A flip's event that waits for its flip to latch (s9p_decon_pipe_update),
	 * with the vblank reference that keeps the frame-start interrupt on;
	 * under event_lock. flip_event_late hands it back should no latch come.
	 */
	struct drm_pending_vblank_event *flip_event;
	struct delayed_work flip_event_late;
	/* in system sleep, DECON at rest (s9p_decon_suspend_noirq); under
	 * cmd_lock. The trigger and the interrupts as they were before. */
	bool sleeping;
	u32 sleep_trig_ctrl, sleep_int_en;
	u32 inherited_trig_ctrl;
	u32 inherited_path0;
	u32 inherited_path1;
	int irq_frame_start;
	/* one all-black frame, for display-off (see s9p_decon_blank) */
	void __iomem *dsim;		/* DSIM0, for the panel's commands */
	void *black_cpu;
	dma_addr_t black_dma;
	struct backlight_device *bl;	/* the panel's AOR (s9p_panel_bl_*) */
	/* the panel's low power mode, for an always-on display (s9p_alpm_*) */
	unsigned int lpm_nits;		/* its luminance; 0, the normal mode */
	ktime_t panel_on;		/* the last sleep-out */
	struct faux_device *dsi_faux;	/* the DSI host's device */
	struct mipi_dsi_host dsi_host;	/* the home of the `lpm` file */
	/*
	 * Night Light, the panel's mDNIe night mode (s9p_night_*): the level
	 * the CRTC's GAMMA_LUT asks for, set by the commit that changes it, and
	 * the level last sent, under cmd_lock; S9P_NIGHT_OFF for none.
	 */
	struct work_struct night_work;
	int night_want;
	int night_applied;
	/*
	 * Held for every flip and every panel command, and while the pipe
	 * goes up or down: a command wants the frame trigger off (see
	 * s9p_cmd_window_open()), a flip waits for a latch only the trigger
	 * gives. Named after Samsung's dsim->cmd_lock.
	 */
	struct mutex cmd_lock;
	/* how often each test key level is open, as stock's props.key[] */
	unsigned int key_open[S9P_KEY_LEVELS + 1];

	/* the DisplayPort output: DECON2, window 4 on G1 (s9p_dp_*) */
	struct drm_simple_display_pipe dp_pipe;
	struct device_node *dp_np;	/* s9p-dp's node */
	struct drm_bridge *dp_bridge;	/* set once s9p-dp has bound */
	struct notifier_block dp_bus_nb;
	struct work_struct dp_attach_work;
	void __iomem *decon2;
	void __iomem *dp_dma;		/* G1's IDMA, inside the DPU_DMA region */
	void __iomem *dp_dpp;		/* G1's DPP */
	struct mutex dp_lock;		/* DECON2 start, flips and stop */
	struct drm_pending_vblank_event *dp_event;	/* under event_lock */
	u32 dp_saved_270, dp_saved_dma_en, dp_saved_dpp_en;
	u32 dp_win_ctl0, dp_win_ctl1;
	bool dp_pipe_ok, dp_running;
};

#define to_s9p_decon(x) container_of(x, struct s9p_decon, drm)

static void __iomem *s9p_chan_regs(const struct s9p_decon *priv,
				   unsigned int ch)
{
	/* per the stock DT: dpp@0x16021000 carries three ranges, the IDMA
	 * one starting at 0x16071000, one page per channel */
	return priv->dpp + 0x1000 + 0x1000 * ch;
}

static const u32 s9p_formats[] = {
	DRM_FORMAT_XRGB8888,
};

/* --------------------------------------------------------------- scanout */

static u32 s9p_shadow_mask(const struct s9p_decon *priv)
{
	/* the vendor pan path requests the window bit only
	 * (decon_reg_update_req_window); the global bit is for GLOBAL_CONTROL
	 * changes, which this driver never makes. */
	return DECON_SHADOW_REQ_WIN(priv->win);
}

/*
 * Poll interval for the shadow handshake.
 *
 * Before a flip the request is almost always already clear, so the first read
 * ends it. After a flip the wait is for the next TE edge, up to 16.7 ms away,
 * and a 10 us interval would put roughly 1600 timer wake-ups into every one
 * of the 60 frames a second. 250 us costs a quarter of a millisecond of
 * latency and turns that into 64.
 */
#define SHADOW_POLL_US		250
#define SHADOW_TIMEOUT_US	50000

static int s9p_wait_shadow_idle(struct s9p_decon *priv)
{
	u32 v;

	return readl_poll_timeout(priv->decon + DECON_SHADOW_REG_UPDATE_REQ,
				  v, (v & s9p_shadow_mask(priv)) == 0,
				  SHADOW_POLL_US, SHADOW_TIMEOUT_US);
}

/*
 * A flip's event tells the compositor that the previous framebuffer is free,
 * and the atomic helper cleans that framebuffer up once the event is out. So
 * the event goes out only once DECON has latched the new address, as in
 * mainline's Exynos 5433 DECON (exynos5433_drm_decon.c), whose event waits
 * for the frame counter to show a frame sent after the update. A flip that
 * has not latched by the end of s9p_decon_flip()'s wait keeps its event here,
 * and the frame-start interrupt of the TE that latches it sends it.
 */
#define S9P_FLIP_EVENT_LATE_MS	250

/* under event_lock: the held event out, its vblank reference back */
static void s9p_flip_event_send(struct s9p_decon *priv)
{
	struct drm_crtc *crtc = &priv->pipe.crtc;

	drm_crtc_send_vblank_event(crtc, priv->flip_event);
	drm_crtc_vblank_put(crtc);
	priv->flip_event = NULL;
}

/* under event_lock: the held event out once its flip has latched */
static void s9p_flip_event_check(struct s9p_decon *priv)
{
	if (priv->flip_event &&
	    !(readl_relaxed(priv->decon + DECON_SHADOW_REG_UPDATE_REQ) &
	      s9p_shadow_mask(priv)))
		s9p_flip_event_send(priv);
}

/*
 * No latch in S9P_FLIP_EVENT_LATE_MS (the TE gone): the event goes out all
 * the same, as before this hold, rather than freeze the compositor for the
 * atomic helper's 10 s flip_done timeout.
 */
static void s9p_flip_event_late_work(struct work_struct *work)
{
	struct s9p_decon *priv = container_of(to_delayed_work(work),
					      struct s9p_decon, flip_event_late);
	unsigned long flags;

	spin_lock_irqsave(&priv->drm.event_lock, flags);
	if (priv->flip_event) {
		dev_warn_ratelimited(priv->drm.dev,
				     "flip not latched after %d ms: its event sent unlatched\n",
				     S9P_FLIP_EVENT_LATE_MS);
		s9p_flip_event_send(priv);
	}
	spin_unlock_irqrestore(&priv->drm.event_lock, flags);
}

/*
 * The commit's event, held until its flip latches. Takes over the caller's
 * vblank reference and returns true if it holds the event; false if there is
 * nothing to hold or the flip has latched meanwhile (the caller sends it).
 */
static bool s9p_flip_event_hold(struct s9p_decon *priv, struct drm_crtc *crtc)
{
	guard(spinlock_irqsave)(&crtc->dev->event_lock);
	if (!crtc->state->event)
		return false;
	/* one held at a time: an older one (after a 10 s flip_done timeout)
	 * goes out now */
	if (priv->flip_event)
		s9p_flip_event_send(priv);
	if (!(readl_relaxed(priv->decon + DECON_SHADOW_REG_UPDATE_REQ) &
	      s9p_shadow_mask(priv)))
		return false;
	priv->flip_event = crtc->state->event;
	crtc->state->event = NULL;
	mod_delayed_work(system_wq, &priv->flip_event_late,
			 msecs_to_jiffies(S9P_FLIP_EVENT_LATE_MS));
	return true;
}

static void s9p_hw_trigger_unmask(struct s9p_decon *priv)
{
	u32 v;

	if (!priv->command_mode || !priv->hw_trigger)
		return;
	/* in system sleep the trigger stays masked: s9p_decon_resume_noirq()
	 * puts it back */
	if (priv->sleeping)
		return;

	/* read-modify-write: the inherited bits (incl. uniLoader's 0x1281
	 * bits 7/9/12) must survive; only the two proven bits change. */
	v = readl_relaxed(priv->decon + DECON_HW_SW_TRIG_CONTROL);
	v |= DECON_HW_TRIG_EN;
	v &= ~DECON_HW_TRIG_MASK_DECON;
	writel_relaxed(v, priv->decon + DECON_HW_SW_TRIG_CONTROL);
}

static void s9p_decon_program_address(struct s9p_decon *priv, dma_addr_t addr)
{
	void __iomem *ch = s9p_chan_regs(priv, priv->chan);

	/* packed XRGB8888: the vendor writes the primary Y/C pair only;
	 * Y2/C2 are extra bitplanes of 10-bit formats, not ping-pong. */
	writel_relaxed((u32)addr, ch + IDMA_IN_BASE_ADDR_Y);
	writel_relaxed((u32)addr, ch + IDMA_IN_BASE_ADDR_Y + 4);
	wmb();
	writel_relaxed(s9p_shadow_mask(priv),
		       priv->decon + DECON_SHADOW_REG_UPDATE_REQ);
	s9p_hw_trigger_unmask(priv);
}

/*
 * The fetch channel is left EXACTLY as sboot configured it (format, sizes,
 * alpha, the lot): it is the live pipeline feeding the panel, and the boot
 * framebuffer node describes the same layout we hand out (XRGB8888,
 * 1440*4 stride, 1440x2960). A flip only ever moves the base address.
 */

static irqreturn_t s9p_decon_irq(int irq, void *data)
{
	struct s9p_decon *priv = data;
	static bool mapped[3];
	u32 pend = readl_relaxed(priv->decon + DECON_INTERRUPT_PENDING);
	int i;

	/* First fire per IRQ line proves the 182/183/188 mapping. */
	for (i = 0; i < 3; i++) {
		if (irq == priv->irq_frame_start + i && !mapped[i]) {
			mapped[i] = true;
			dev_info(priv->drm.dev,
				 "irq %d (index %d) pending %08x\n",
				 irq, i, pend);
		}
	}

	if (pend & DECON_FRAME_START_INT_PEND) {
		writel_relaxed(DECON_FRAME_START_INT_PEND,
			       priv->decon + DECON_INTERRUPT_PENDING);
		drm_crtc_handle_vblank(&priv->pipe.crtc);
		spin_lock(&priv->drm.event_lock);
		s9p_flip_event_check(priv);
		spin_unlock(&priv->drm.event_lock);
	}
	if (pend & DECON_FRAME_DONE_INT_PEND)
		writel_relaxed(DECON_FRAME_DONE_INT_PEND,
			       priv->decon + DECON_INTERRUPT_PENDING);
	if (pend & DECON_EXTRA_INT_PEND) {
		u32 ext = readl_relaxed(priv->decon +
					DECON_EXTRA_INTERRUPT_PENDING);

		writel_relaxed(DECON_EXTRA_INT_PEND,
			       priv->decon + DECON_INTERRUPT_PENDING);
		writel_relaxed(ext, priv->decon + DECON_EXTRA_INTERRUPT_PENDING);
	}
	return IRQ_HANDLED;
}

static void s9p_frame_start_irq_set(struct s9p_decon *priv, bool on)
{
	u32 v = readl_relaxed(priv->decon + DECON_INTERRUPT_ENABLE);

	if (on)
		v |= DECON_INT_EN | DECON_FRAME_START_INT_EN;
	else
		v &= ~(DECON_INT_EN | DECON_FRAME_START_INT_EN);
	writel_relaxed(v, priv->decon + DECON_INTERRUPT_ENABLE);
}

static int s9p_decon_enable_vblank(struct drm_simple_display_pipe *pipe)
{
	s9p_frame_start_irq_set(container_of(pipe, struct s9p_decon, pipe),
				true);
	return 0;
}

static void s9p_decon_disable_vblank(struct drm_simple_display_pipe *pipe)
{
	s9p_frame_start_irq_set(container_of(pipe, struct s9p_decon, pipe),
				false);
}

/* -------------------------------------------------------- panel commands */

/*
 * The S6E3HA8's commands go out the way Samsung's stock kernel sends them
 * (the Exynos9810-LTS universal9810 tree, GPL-2.0: mipi_write() in
 * dpu_9810/panels/common_mipi_lcd.c over dsim_write_data() in
 * dpu_9810/dsim_drv.c):
 *
 *  - a command of one byte is a DCS short write (05h), a longer one a DCS
 *    long write (39h); the compression command is a short 07h packet with
 *    its one byte, the decoder's picture parameters a long 0Ah packet;
 *  - a command written from an offset into its register is preceded by
 *    that offset, a short write with parameter (15h) of B0h;
 *  - DSIM takes a long packet's payload first and its header last, which
 *    sends it, and the packet is out once the header FIFO is empty again.
 *    Stock waits for that interrupt (INTSRC's SFR_PH_FIFO_EMPTY) and, when
 *    it times out, still counts the write as done if FIFOCTRL shows the
 *    header FIFO empty. Its MIPI_WR_TIMEOUT is 50 ms.
 *
 * The header and payload themselves come from the DRM core's
 * mipi_dsi_create_packet(), as in mainline's DSI host drivers.
 */
#define S9P_DSIM_WR_TIMEOUT_US		50000

static int s9p_dsim_send(struct s9p_decon *priv, u8 type, const u8 *data,
			 size_t len)
{
	const struct mipi_dsi_msg msg = {
		.type = type,
		.tx_buf = data,
		.tx_len = len,
	};
	struct mipi_dsi_packet pkt;
	const u8 *p;
	size_t left;
	u32 st;
	int ret;

	if (!priv->dsim)
		return -ENODEV;
	ret = mipi_dsi_create_packet(&pkt, &msg);
	if (ret)
		return ret;

	writel_relaxed(DSIM_INTSRC_PH_FIFO_EMPTY, priv->dsim + DSIM_INTSRC);
	p = pkt.payload;
	for (left = pkt.payload_length; left >= 4; left -= 4, p += 4)
		writel_relaxed(get_unaligned_le32(p), priv->dsim + DSIM_PAYLOAD);
	if (left) {
		u8 tail[4] = { };

		memcpy(tail, p, left);
		writel_relaxed(get_unaligned_le32(tail),
			       priv->dsim + DSIM_PAYLOAD);
	}
	/* byte 3, the ECC, is the hardware's; here it is DSIM's BTA bit */
	writel_relaxed(get_unaligned_le32(pkt.header) & DSIM_PKTHDR_DATA,
		       priv->dsim + DSIM_PKTHDR);

	ret = readl_poll_timeout(priv->dsim + DSIM_INTSRC, st,
				 st & DSIM_INTSRC_PH_FIFO_EMPTY, 10,
				 S9P_DSIM_WR_TIMEOUT_US);
	if (ret && (readl_relaxed(priv->dsim + DSIM_FIFOCTRL) &
		    DSIM_FIFOCTRL_EMPTY_PH_SFR))
		ret = 0;
	if (ret)
		dev_err_ratelimited(priv->drm.dev,
				    "panel: packet %02xh (%02xh) not sent, INTSRC %08x\n",
				    type, len ? data[0] : 0, st);
	return ret;
}

/* stock's kinds of command packet (panel.h: DSI_PKT_TYPE_WR, _COMP, _PPS) */
enum s9p_pkt_kind {
	S9P_PKT_WR,
	S9P_PKT_COMP,
	S9P_PKT_PPS,
};

static int s9p_mipi_write(struct s9p_decon *priv, enum s9p_pkt_kind kind,
			  const u8 *cmd, size_t size, u8 offset)
{
	u8 type;
	int ret;

	if (!size)
		return -EINVAL;
	switch (kind) {
	case S9P_PKT_COMP:
		type = MIPI_DSI_COMPRESSION_MODE;
		size = 1;
		break;
	case S9P_PKT_PPS:
		type = MIPI_DSI_PICTURE_PARAMETER_SET;
		break;
	default:
		type = size == 1 ? MIPI_DSI_DCS_SHORT_WRITE :
				   MIPI_DSI_DCS_LONG_WRITE;
		break;
	}
	if (offset) {
		const u8 gpara[] = { 0xb0, offset };

		ret = s9p_dsim_send(priv, MIPI_DSI_DCS_SHORT_WRITE_PARAM,
				    gpara, sizeof(gpara));
		if (ret)
			return ret;
	}
	return s9p_dsim_send(priv, type, cmd, size);
}

/*
 * The panel's test keys: most of its registers only take writes while the
 * key of their level is open. Stock's STAR_A3_S0_KEY{1,2,3}_ENABLE and
 * _DISABLE (s6e3ha8_star_a3_s0_panel.h).
 */
static const struct {
	u8 enable[3];
	u8 disable[3];
} s9p_test_key[S9P_KEY_LEVELS + 1] = {
	[1] = { { 0x9f, 0xa5, 0xa5 }, { 0x9f, 0x5a, 0x5a } },
	[2] = { { 0xf0, 0x5a, 0x5a }, { 0xf0, 0xa5, 0xa5 } },
	[3] = { { 0xfc, 0x5a, 0x5a }, { 0xfc, 0xa5, 0xa5 } },
};

/*
 * A key level is counted as stock's panel_do_setkey() counts it: the enable
 * packet goes out when the first user opens the level, the disable packet
 * when the last one closes it.
 */
static int s9p_setkey(struct s9p_decon *priv, unsigned int level, bool enable)
{
	unsigned int *open;

	if (!level || level > S9P_KEY_LEVELS)
		return -EINVAL;
	open = &priv->key_open[level];
	if (enable) {
		if ((*open)++)
			return 0;
		return s9p_mipi_write(priv, S9P_PKT_WR,
				      s9p_test_key[level].enable,
				      sizeof(s9p_test_key[level].enable), 0);
	}
	if (!*open) {
		dev_warn(priv->drm.dev, "panel: key level %u closed twice\n",
			 level);
		return -EINVAL;
	}
	if (--(*open))
		return 0;
	return s9p_mipi_write(priv, S9P_PKT_WR, s9p_test_key[level].disable,
			      sizeof(s9p_test_key[level].disable), 0);
}

/*
 * A command sequence, as stock's seqtbl lists one (panel.h): packets, key
 * levels opened and closed, and delays. The macros carry stock's names.
 */
enum s9p_step_type {
	S9P_STEP_PKT,
	S9P_STEP_KEY,
	S9P_STEP_DELAY,
};

struct s9p_step {
	u8 type;		/* enum s9p_step_type */
	u8 kind;		/* a packet's enum s9p_pkt_kind, a key's level */
	u8 offset;		/* a packet's offset (B0h), 0 for none */
	bool enable;		/* a key: open, or close */
	u16 len;		/* a packet's length */
	const u8 *data;		/* a packet's bytes, command first */
	unsigned int usec;	/* a delay */
};

#define S9P_PKTINFO_OFS(cmd, ofs)	{ .type = S9P_STEP_PKT, .kind = S9P_PKT_WR, \
					  .data = (cmd), .len = sizeof(cmd), \
					  .offset = (ofs) }
#define S9P_PKTINFO(cmd)		S9P_PKTINFO_OFS(cmd, 0)
#define S9P_COMPINFO(cmd)		{ .type = S9P_STEP_PKT, .kind = S9P_PKT_COMP, \
					  .data = (cmd), .len = sizeof(cmd) }
#define S9P_PPSINFO(cmd)		{ .type = S9P_STEP_PKT, .kind = S9P_PKT_PPS, \
					  .data = (cmd), .len = sizeof(cmd) }
#define S9P_KEYINFO(lvl, on)		{ .type = S9P_STEP_KEY, .kind = (lvl), \
					  .enable = (on) }
#define S9P_DLYINFO(us)			{ .type = S9P_STEP_DELAY, .usec = (us) }

/*
 * Runs @seq as stock's panel_do_seqtbl() does, up to the first step that
 * fails. A sequence cut short can leave a key level open, through which a
 * later command would reach registers not meant for it, so every level
 * still open afterwards is closed. Called with cmd_lock held.
 */
static int s9p_do_seq(struct s9p_decon *priv, const struct s9p_step *seq,
		      size_t n)
{
	unsigned int level;
	size_t i;
	int ret = 0;

	for (i = 0; i < n && !ret; i++) {
		const struct s9p_step *step = &seq[i];

		switch (step->type) {
		case S9P_STEP_PKT:
			ret = s9p_mipi_write(priv, step->kind, step->data,
					     step->len, step->offset);
			break;
		case S9P_STEP_KEY:
			ret = s9p_setkey(priv, step->kind, step->enable);
			break;
		case S9P_STEP_DELAY:
			fsleep(step->usec);
			break;
		}
	}
	for (level = 1; level <= S9P_KEY_LEVELS; level++) {
		if (!priv->key_open[level])
			continue;
		priv->key_open[level] = 1;
		s9p_setkey(priv, level, false);
	}
	return ret;
}

/*
 * Commands share DSIM's FIFOs with the frames DECON sends, so they go out
 * between frames, the way stock's command-mode path leaves DECON after each
 * update: decon_reg_wait_update_done_and_mask() waits until the shadow
 * update has latched and then disables the trigger
 * (decon_reg_set_trigger(DECON_TRIG_DISABLE): for the hardware trigger,
 * HW_TRIG_EN off and HW_TRIG_MASK_DECON on, the other bits as they are), and
 * decon_reg_wait_idle_status_timeout() waits for the frame in flight to
 * finish (GLOBAL_CONTROL's IDLE_STATUS). s9p_cmd_window_close() enables the
 * trigger again, as a flip leaves it. Called with cmd_lock held.
 */
#define S9P_IDLE_TIMEOUT_US		50000

static void s9p_cmd_window_open(struct s9p_decon *priv)
{
	u32 v;

	if (s9p_wait_shadow_idle(priv))
		dev_warn_ratelimited(priv->drm.dev,
				     "panel: a shadow update is still pending\n");
	if (priv->command_mode && priv->hw_trigger) {
		v = readl_relaxed(priv->decon + DECON_HW_SW_TRIG_CONTROL);
		v &= ~DECON_HW_TRIG_EN;
		v |= DECON_HW_TRIG_MASK_DECON;
		writel_relaxed(v, priv->decon + DECON_HW_SW_TRIG_CONTROL);
	}
	if (readl_poll_timeout(priv->decon + DECON_GLOBAL_CONTROL, v,
			       v & DECON_GLOBAL_IDLE_STATUS, 10,
			       S9P_IDLE_TIMEOUT_US))
		dev_warn_ratelimited(priv->drm.dev,
				     "panel: DECON not idle before a command\n");
}

static void s9p_cmd_window_close(struct s9p_decon *priv)
{
	s9p_hw_trigger_unmask(priv);
}

/* a sequence between frames; called with cmd_lock held and the pipe up */
static int s9p_panel_do_seq(struct s9p_decon *priv,
			    const struct s9p_step *seq, size_t n)
{
	int ret;

	s9p_cmd_window_open(priv);
	ret = s9p_do_seq(priv, seq, n);
	s9p_cmd_window_close(priv);
	return ret;
}

/* --------------------------------------------------- night light (mDNIe) */

/*
 * Night Light. DECON0 has no gamma table to tint the picture with (stock's
 * dpu_9810 has no DQE gamma), so the tint is the panel's: the S6E3HA8's
 * mDNIe in night mode, stock's blue light filter (panel/mdnie.c, its
 * night_mode file). The bytes are stock's for this panel, star_a3_s0, from
 * s6e3ha8_star_a3_s0_panel_mdnie.h (star_a3_s1's tables are the same), sent
 * as stock's set-mdnie-seq (star_a3_s0_mdnie_cmdtbl) sends them: behind the
 * level-2 key, the mDNIe's three registers DFh, DEh and DDh, each one DCS
 * long write of its whole length (S6E3HA8_MDNIE_0/1/2_REG and _LEN in
 * s6e3ha8.h).
 *
 *  - A level is star_a3_s0_mdnie_night_table with that level's row of
 *    star_a3_s0_night_mode_table over DFh's SCR, from byte 31
 *    (S6E3HA8_NIGHT_MODE_OFS), as init_mdnie_night_mode_table() in
 *    s6e3ha8.c puts it there.
 *  - Off is star_a3_s0_mdnie_bypass_table, which is the night table with
 *    the identity SCR and the mDNIe's processing off: DDh's fourth byte is
 *    00h where the night table has F0h, and nothing else differs. Until
 *    night light is first on nothing is sent, and the panel stays as S-Boot
 *    left it.
 *  - DDh's transition byte (S6E3HA8_TRANS_MODE_OFS) is the table's, FFh,
 *    the panel fading over to the new colours, except in the first write
 *    after the panel comes on: stock's mdnie_enable() makes that one with
 *    trans_mode off, star_a3_s0_trans_mode_table[TRANS_OFF], 00h.
 *
 * Stock's mdnie_current_state() picks the night table over its scenario
 * tables and its HBM table, and under bypass, the accessibility modes, the
 * colour lens, HDR and HMD, none of which this driver has. The night table
 * is a whole mDNIe state of its own: no scenario or mode in it, and no
 * coordinate-tuned white (scr_white_mode none in night mode). In doze stock
 * keeps it (night mode is not among the modes it turns to bypass in ALPM),
 * and the low power mode here writes none of these registers, so a level
 * stays through the always-on display. The mDNIe and the brightness (AOR,
 * B1h, latched by F7h) are separate registers: stock writes them in no
 * particular order, each under the panel's op_lock, as cmd_lock keeps them
 * apart here.
 */
#define S9P_MDNIE_0_REG			0xdf	/* S6E3HA8_MDNIE_0_REG */
#define S9P_MDNIE_0_LEN			55
#define S9P_MDNIE_1_REG			0xde
#define S9P_MDNIE_1_OFS			S9P_MDNIE_0_LEN
#define S9P_MDNIE_1_LEN			187
#define S9P_MDNIE_2_REG			0xdd
#define S9P_MDNIE_2_OFS			(S9P_MDNIE_1_OFS + S9P_MDNIE_1_LEN)
#define S9P_MDNIE_2_LEN			19
#define S9P_MDNIE_LEN			(S9P_MDNIE_2_OFS + S9P_MDNIE_2_LEN)
#define S9P_NIGHT_MODE_OFS		31	/* in DFh: S6E3HA8_SCR_CR_OFS */
#define S9P_NIGHT_MODE_LEN		24
#define S9P_TRANS_MODE_OFS		16	/* in DDh */
#define S9P_TRANS_OFF			0x00	/* trans_mode_table[TRANS_OFF] */

/* star_a3_s0_mdnie_night_table */
static const u8 s9p_mdnie_night_table[S9P_MDNIE_LEN] = {
	/* DFh */
	0x00, 0x6a, 0x9a, 0x25, 0x1a, 0x16, 0x2a, 0x00,
	0x37, 0x5a, 0x00, 0x4e, 0xc5, 0x00, 0x5d, 0x17,
	0x00, 0x30, 0xc3, 0xff, 0x00, 0x00, 0xff, 0xff,
	0x00, 0xff, 0x00, 0xff, 0xff, 0xff, 0xff, 0x00,
	0xff, 0xff, 0x00, 0xff, 0x00, 0xff, 0x00, 0x00,
	0xff, 0xff, 0x00, 0xff, 0x00, 0xff, 0x00, 0x00,
	0xff, 0xff, 0x00, 0xff, 0x00, 0xff, 0x00,
	/* DEh */
	0x00, 0x40, 0x04, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x04, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x04, 0x00, 0x00, 0x00, 0x30, 0x01,
	0x00, 0x70, 0x01, 0x34, 0x01, 0x40, 0x66, 0x03,
	0x01, 0x55, 0x00, 0x08, 0x08, 0x10, 0x20, 0x40,
	0x60, 0x00, 0x40, 0x00, 0x50, 0x00, 0x60, 0x00,
	0x70, 0x00, 0x80, 0x00, 0x80, 0x00, 0x80, 0x00,
	0x00, 0x20, 0x40, 0x60, 0x01, 0x40, 0x01, 0x80,
	0x01, 0x80, 0x01, 0x80, 0x02, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x40, 0x03, 0xb6,
	0x23, 0x24, 0x00, 0x72, 0x01, 0x00, 0x0d, 0x00,
	0x04, 0x07, 0x40, 0x00, 0x6e, 0x82, 0xe6, 0xff,
	0x00, 0xff, 0x00, 0x00, 0x02, 0x00, 0x02, 0x00,
	0x14, 0x00, 0x01, 0x00, 0x01, 0x00, 0x10, 0x00,
	0x00, 0x28, 0x3c, 0x04, 0x0f, 0x01, 0x00, 0x00,
	0x08, 0x10, 0x18, 0x20, 0x28, 0x30, 0x38, 0x40,
	0x48, 0x50, 0x58, 0x60, 0x68, 0x70, 0x78, 0x80,
	0x88, 0x90, 0x98, 0xa0, 0xa8, 0xb0, 0xb8, 0xc0,
	0xc8, 0xd0, 0xd8, 0xe0, 0xe8, 0xf0, 0xf8, 0x01,
	0x00, 0x00, 0x08, 0x10, 0x18, 0x20, 0x28, 0x30,
	0x38, 0x40, 0x48, 0x50, 0x58, 0x60, 0x68, 0x70,
	0x78, 0x80, 0x88, 0x90, 0x98, 0xa0, 0xa8, 0xb0,
	0xb8, 0xc0, 0xc8, 0xd0, 0xd8, 0xe0, 0xe8, 0xf0,
	0xf8, 0x01, 0x00,
	/* DDh */
	0x01, 0x00, 0x07, 0xf0, 0x7f, 0x7f, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0xff, 0x04, 0x01,
};

/* star_a3_s0_mdnie_bypass_table */
static const u8 s9p_mdnie_bypass_table[S9P_MDNIE_LEN] = {
	/* DFh */
	0x00, 0x6a, 0x9a, 0x25, 0x1a, 0x16, 0x2a, 0x00,
	0x37, 0x5a, 0x00, 0x4e, 0xc5, 0x00, 0x5d, 0x17,
	0x00, 0x30, 0xc3, 0xff, 0x00, 0x00, 0xff, 0xff,
	0x00, 0xff, 0x00, 0xff, 0xff, 0xff, 0xff, 0x00,
	0xff, 0xff, 0x00, 0xff, 0x00, 0xff, 0x00, 0x00,
	0xff, 0xff, 0x00, 0xff, 0x00, 0xff, 0x00, 0x00,
	0xff, 0xff, 0x00, 0xff, 0x00, 0xff, 0x00,
	/* DEh */
	0x00, 0x40, 0x04, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x04, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x04, 0x00, 0x00, 0x00, 0x30, 0x01,
	0x00, 0x70, 0x01, 0x34, 0x01, 0x40, 0x66, 0x03,
	0x01, 0x55, 0x00, 0x08, 0x08, 0x10, 0x20, 0x40,
	0x60, 0x00, 0x40, 0x00, 0x50, 0x00, 0x60, 0x00,
	0x70, 0x00, 0x80, 0x00, 0x80, 0x00, 0x80, 0x00,
	0x00, 0x20, 0x40, 0x60, 0x01, 0x40, 0x01, 0x80,
	0x01, 0x80, 0x01, 0x80, 0x02, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x40, 0x03, 0xb6,
	0x23, 0x24, 0x00, 0x72, 0x01, 0x00, 0x0d, 0x00,
	0x04, 0x07, 0x40, 0x00, 0x6e, 0x82, 0xe6, 0xff,
	0x00, 0xff, 0x00, 0x00, 0x02, 0x00, 0x02, 0x00,
	0x14, 0x00, 0x01, 0x00, 0x01, 0x00, 0x10, 0x00,
	0x00, 0x28, 0x3c, 0x04, 0x0f, 0x01, 0x00, 0x00,
	0x08, 0x10, 0x18, 0x20, 0x28, 0x30, 0x38, 0x40,
	0x48, 0x50, 0x58, 0x60, 0x68, 0x70, 0x78, 0x80,
	0x88, 0x90, 0x98, 0xa0, 0xa8, 0xb0, 0xb8, 0xc0,
	0xc8, 0xd0, 0xd8, 0xe0, 0xe8, 0xf0, 0xf8, 0x01,
	0x00, 0x00, 0x08, 0x10, 0x18, 0x20, 0x28, 0x30,
	0x38, 0x40, 0x48, 0x50, 0x58, 0x60, 0x68, 0x70,
	0x78, 0x80, 0x88, 0x90, 0x98, 0xa0, 0xa8, 0xb0,
	0xb8, 0xc0, 0xc8, 0xd0, 0xd8, 0xe0, 0xe8, 0xf0,
	0xf8, 0x01, 0x00,
	/* DDh */
	0x01, 0x00, 0x07, 0x00, 0x7f, 0x7f, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0xff, 0x04, 0x01,
};

/*
 * star_a3_s0_night_mode_table, 6500 K to 2500 K (NIGHT_LEVEL_6500K to _2500K
 * in stock's mdnie.h; its last row, 7000 K "Game_Mode", is not used): the
 * SCR's eight corners as DFh holds them from S6E3HA8_SCR_CR_OFS, in pairs,
 * cyan and red, magenta and green, yellow and blue, white and black, each
 * pair a channel at a time (Cr Rr Cg Rg Cb Rb ..., white's red, green and
 * blue at S6E3HA8_SCR_WR/WG/WB_OFS). Red stays at FFh; green and blue go
 * down with the kelvin.
 */
static const u8 s9p_night_mode_table[][S9P_NIGHT_MODE_LEN] = {
	/* 6500 K */
	{ 0x00, 0xff, 0xf7, 0x00, 0xef, 0x00, 0xff, 0x00, 0x00, 0xf7, 0xef, 0x00,
	  0xff, 0x00, 0xf7, 0x00, 0x00, 0xef, 0xff, 0x00, 0xf7, 0x00, 0xef, 0x00 },
	/* 6100 K */
	{ 0x00, 0xff, 0xf8, 0x00, 0xea, 0x00, 0xff, 0x00, 0x00, 0xf8, 0xea, 0x00,
	  0xff, 0x00, 0xf8, 0x00, 0x00, 0xea, 0xff, 0x00, 0xf8, 0x00, 0xea, 0x00 },
	/* 5700 K */
	{ 0x00, 0xff, 0xf5, 0x00, 0xe2, 0x00, 0xff, 0x00, 0x00, 0xf5, 0xe2, 0x00,
	  0xff, 0x00, 0xf5, 0x00, 0x00, 0xe2, 0xff, 0x00, 0xf5, 0x00, 0xe2, 0x00 },
	/* 5300 K */
	{ 0x00, 0xff, 0xf2, 0x00, 0xda, 0x00, 0xff, 0x00, 0x00, 0xf2, 0xda, 0x00,
	  0xff, 0x00, 0xf2, 0x00, 0x00, 0xda, 0xff, 0x00, 0xf2, 0x00, 0xda, 0x00 },
	/* 4900 K */
	{ 0x00, 0xff, 0xee, 0x00, 0xd0, 0x00, 0xff, 0x00, 0x00, 0xee, 0xd0, 0x00,
	  0xff, 0x00, 0xee, 0x00, 0x00, 0xd0, 0xff, 0x00, 0xee, 0x00, 0xd0, 0x00 },
	/* 4500 K */
	{ 0x00, 0xff, 0xea, 0x00, 0xc5, 0x00, 0xff, 0x00, 0x00, 0xea, 0xc5, 0x00,
	  0xff, 0x00, 0xea, 0x00, 0x00, 0xc5, 0xff, 0x00, 0xea, 0x00, 0xc5, 0x00 },
	/* 4100 K */
	{ 0x00, 0xff, 0xe5, 0x00, 0xb7, 0x00, 0xff, 0x00, 0x00, 0xe5, 0xb7, 0x00,
	  0xff, 0x00, 0xe5, 0x00, 0x00, 0xb7, 0xff, 0x00, 0xe5, 0x00, 0xb7, 0x00 },
	/* 3700 K */
	{ 0x00, 0xff, 0xde, 0x00, 0xa5, 0x00, 0xff, 0x00, 0x00, 0xde, 0xa5, 0x00,
	  0xff, 0x00, 0xde, 0x00, 0x00, 0xa5, 0xff, 0x00, 0xde, 0x00, 0xa5, 0x00 },
	/* 3300 K */
	{ 0x00, 0xff, 0xd8, 0x00, 0x93, 0x00, 0xff, 0x00, 0x00, 0xd8, 0x93, 0x00,
	  0xff, 0x00, 0xd8, 0x00, 0x00, 0x93, 0xff, 0x00, 0xd8, 0x00, 0x93, 0x00 },
	/* 2900 K */
	{ 0x00, 0xff, 0xcf, 0x00, 0x7f, 0x00, 0xff, 0x00, 0x00, 0xcf, 0x7f, 0x00,
	  0xff, 0x00, 0xcf, 0x00, 0x00, 0x7f, 0xff, 0x00, 0xcf, 0x00, 0x7f, 0x00 },
	/* 2500 K */
	{ 0x00, 0xff, 0xc3, 0x00, 0x6a, 0x00, 0xff, 0x00, 0x00, 0xc3, 0x6a, 0x00,
	  0xff, 0x00, 0xc3, 0x00, 0x00, 0x6a, 0xff, 0x00, 0xc3, 0x00, 0x6a, 0x00 },
};

/*
 * The level from the CRTC's GAMMA_LUT, which is there only for this. mutter's
 * night light LUT (generate_gamma_lut() in meta-color-profile.c, used
 * without a colour profile) is a straight ramp whose last entry is 0xffff
 * times the blackbody white of the temperature gsd-color asks for, from
 * colord's Planckian table (cd_color_get_blackbody_rgb_full() with
 * CD_COLOR_BLACKBODY_FLAG_USE_PLANCKIAN): below 6500 K red at full, green
 * and blue lower the warmer it is, blue the most. The blue of that white,
 * against its red, gives the temperature back, and the level is stock's
 * whose kelvin is nearest, a tie going to the cooler of the two. The bounds
 * are the blue mutter makes for the kelvins halfway between two levels:
 * colord's 0.9778 at 6300 K, 0.9778 * 0xffff = 0xfa50, and so on. Only the
 * white is used, as the panel has no curve to take.
 *
 * A white with its blue at full -- mutter's identity at 6500 K, no LUT at all,
 * or a white cooler than 6500 K, with red down -- is night light off.
 */
#define S9P_GAMMA_LUT_SIZE		256
#define S9P_NIGHT_OFF			(-1)

static const struct {
	u16 kelvin;
	u16 blue;	/* the least blue, against red, that asks for it */
} s9p_night_level[] = {
	{ 6500, 0xfa50 },	/* from 6300 K */
	{ 6100, 0xee5b },	/* 5900 K */
	{ 5700, 0xe19b },	/* 5500 K */
	{ 5300, 0xd411 },	/* 5100 K */
	{ 4900, 0xc4e9 },	/* 4700 K */
	{ 4500, 0xb3e9 },	/* 4300 K */
	{ 4100, 0xa0fe },	/* 3900 K */
	{ 3700, 0x8be0 },	/* 3500 K */
	{ 3300, 0x7425 },	/* 3100 K */
	{ 2900, 0x590f },	/* 2700 K */
	{ 2500, 0 },		/* below 2700 K */
};
static_assert(ARRAY_SIZE(s9p_night_level) == ARRAY_SIZE(s9p_night_mode_table));

static int s9p_night_level_from_lut(const struct drm_property_blob *blob)
{
	const struct drm_color_lut *white;
	unsigned int i;
	u32 blue;

	if (!blob || !drm_color_lut_size(blob))
		return S9P_NIGHT_OFF;
	white = (const struct drm_color_lut *)blob->data +
		drm_color_lut_size(blob) - 1;
	if (!white->red)
		return S9P_NIGHT_OFF;
	blue = min_t(u32, (u32)white->blue * 0xffff / white->red, 0xffff);
	if (blue == 0xffff)
		return S9P_NIGHT_OFF;
	for (i = 0; i < ARRAY_SIZE(s9p_night_level) - 1; i++)
		if (blue >= s9p_night_level[i].blue)
			break;
	return i;
}

static unsigned int s9p_night_kelvin(int level)
{
	return level == S9P_NIGHT_OFF ? 0 : s9p_night_level[level].kelvin;
}

/*
 * set-mdnie-seq with @level, or with the bypass table for S9P_NIGHT_OFF,
 * between frames. @trans: stock's trans_mode, off only for the first write
 * after the panel came on. Called with cmd_lock held, the pipe up or coming
 * up.
 */
static int s9p_night_apply(struct s9p_decon *priv, int level, bool trans)
{
	const u8 *tbl = level == S9P_NIGHT_OFF ? s9p_mdnie_bypass_table :
						 s9p_mdnie_night_table;
	u8 mdnie0[1 + S9P_MDNIE_0_LEN];
	u8 mdnie1[1 + S9P_MDNIE_1_LEN];
	u8 mdnie2[1 + S9P_MDNIE_2_LEN];
	const struct s9p_step seq[] = {
		S9P_KEYINFO(2, true),
		S9P_PKTINFO(mdnie0),
		S9P_PKTINFO(mdnie1),
		S9P_PKTINFO(mdnie2),
		S9P_KEYINFO(2, false),
	};
	int ret;

	mdnie0[0] = S9P_MDNIE_0_REG;
	memcpy(mdnie0 + 1, tbl, S9P_MDNIE_0_LEN);
	if (level != S9P_NIGHT_OFF)
		memcpy(mdnie0 + 1 + S9P_NIGHT_MODE_OFS,
		       s9p_night_mode_table[level], S9P_NIGHT_MODE_LEN);
	mdnie1[0] = S9P_MDNIE_1_REG;
	memcpy(mdnie1 + 1, tbl + S9P_MDNIE_1_OFS, S9P_MDNIE_1_LEN);
	mdnie2[0] = S9P_MDNIE_2_REG;
	memcpy(mdnie2 + 1, tbl + S9P_MDNIE_2_OFS, S9P_MDNIE_2_LEN);
	if (!trans)
		mdnie2[1 + S9P_TRANS_MODE_OFS] = S9P_TRANS_OFF;

	ret = s9p_panel_do_seq(priv, seq, ARRAY_SIZE(seq));
	if (ret) {
		dev_err_ratelimited(priv->drm.dev,
				    "night light: %u K not sent (%d)\n",
				    s9p_night_kelvin(level), ret);
		return ret;
	}
	WRITE_ONCE(priv->night_applied, level);
	dev_dbg(priv->drm.dev, "night light: %u K%s\n",
		s9p_night_kelvin(level), trans ? "" : ", no transition");
	return 0;
}

/*
 * A commit's level goes out from a work item, so that the commit never waits
 * for the panel: the item takes cmd_lock as a backlight write does, and a
 * flip waits for it no longer than for one of those. Blanked, it is left to
 * the pipe's enable (s9p_night_panel_up()); the item sits on the freezable
 * workqueue, so it does not run in system sleep.
 */
static void s9p_night_work(struct work_struct *work)
{
	struct s9p_decon *priv = container_of(work, struct s9p_decon,
					      night_work);
	int level;

	guard(mutex)(&priv->cmd_lock);
	level = READ_ONCE(priv->night_want);
	if (!priv->enabled || priv->sleeping || !s9p_panel_dcs ||
	    level == priv->night_applied)
		return;
	s9p_night_apply(priv, level, true);
}

/*
 * From the commit, first thing: the panel CRTC's level, if its GAMMA_LUT
 * changed, for night_work. A pipe's enable in the same commit sends it
 * itself, and night_work then finds it sent.
 *
 * Only a level not yet on the panel wakes night_work. gsd-color's fades give
 * mutter a new LUT for each step (a new blob, so color_mgmt_changed, even
 * with the same contents), and most of the steps land on the level already
 * sent: those take nothing here, not even cmd_lock for a moment. A level
 * asked for but not sent (blanked, or a write that failed) still wakes it.
 * Steps that come faster than the item runs coalesce in it: the last level
 * asked for is the one sent.
 */
static void s9p_night_commit(struct s9p_decon *priv,
			     struct drm_atomic_commit *state)
{
	struct drm_crtc_state *crtc_state =
		drm_atomic_get_new_crtc_state(state, &priv->pipe.crtc);
	int level;

	if (!crtc_state || !crtc_state->color_mgmt_changed)
		return;
	level = s9p_night_level_from_lut(crtc_state->gamma_lut);
	if (level == READ_ONCE(priv->night_want) &&
	    level == READ_ONCE(priv->night_applied))
		return;
	WRITE_ONCE(priv->night_want, level);
	queue_work(system_freezable_wq, &priv->night_work);
}

/*
 * The pipe's enable, after the sleep-out and before display-on, as stock's
 * panel_display_on() runs mdnie_enable() before its display-on sequence: the
 * level asked for, with no transition, whether or not the sleep-out kept the
 * panel's last one. Off goes out only if the panel was last sent a level.
 * Called from s9p_panel_up(), with cmd_lock held.
 */
static void s9p_night_panel_up(struct s9p_decon *priv)
{
	int level = READ_ONCE(priv->night_want);

	if (level == S9P_NIGHT_OFF && priv->night_applied == S9P_NIGHT_OFF)
		return;
	s9p_night_apply(priv, level, false);
}

static void s9p_night_cancel(void *data)
{
	struct s9p_decon *priv = data;

	cancel_work_sync(&priv->night_work);
}

/* ------------------------------------------------------ panel off and on */

/*
 * The blanking path's DCS commands. They go out with the frame trigger as it
 * is, as the base driver sent them; panel_dcs off leaves the panel alone.
 */
static const u8 s9p_display_off[] = { MIPI_DCS_SET_DISPLAY_OFF };
static const u8 s9p_display_on[] = { MIPI_DCS_SET_DISPLAY_ON };
static const u8 s9p_sleep_in[] = { MIPI_DCS_ENTER_SLEEP_MODE };
static const u8 s9p_sleep_out[] = { MIPI_DCS_EXIT_SLEEP_MODE };

/*
 * Panel down: stop the emission, then power the controller down. The order
 * is the one the MIPI DCS specification gives -- set_display_off first, so
 * the panel does not latch a half-drawn frame, then enter_sleep_mode.
 * Called with cmd_lock held.
 */
static void s9p_panel_down(struct s9p_decon *priv)
{
	static const struct s9p_step seq[] = {
		S9P_PKTINFO(s9p_display_off),
		S9P_DLYINFO(PANEL_FRAME_DELAY_MS * USEC_PER_MSEC),
		S9P_PKTINFO(s9p_sleep_in),
		S9P_DLYINFO(PANEL_SLEEP_DELAY_MS * USEC_PER_MSEC),
	};

	if (s9p_panel_dcs)
		s9p_do_seq(priv, seq, s9p_panel_sleep ? ARRAY_SIZE(seq) : 1);
}

/*
 * A sleep-out puts the panel back to its own defaults. At FHD+ it is told
 * the picture's format again in the order of stock's init-seq
 * (star_a3_s0_init_cmdtbl): the compression and the PPS before the
 * sleep-out, the scaler and the window after it.
 */
static const struct s9p_step s9p_fhd_before_sleep_out[] = {
	S9P_KEYINFO(1, true),
	S9P_COMPINFO(s9p_dsc_on),
	S9P_PPSINFO(s9p_pps[S9P_DSU_FHD]),
	S9P_KEYINFO(1, false),
};

static const struct s9p_step s9p_fhd_after_sleep_out[] = {
	S9P_KEYINFO(2, true),
	S9P_PKTINFO(s9p_scaler[S9P_DSU_FHD]),
	S9P_KEYINFO(2, false),
	S9P_PKTINFO(s9p_caset[S9P_DSU_FHD]),
	S9P_PKTINFO(s9p_paset[S9P_DSU_FHD]),
};

/*
 * Panel up: the reverse, with the boost converter's settling time, and night
 * light's level before display-on (s9p_night_panel_up()).
 * Called with cmd_lock held.
 */
static void s9p_panel_up(struct s9p_decon *priv)
{
	static const struct s9p_step sleep_out[] = {
		S9P_PKTINFO(s9p_sleep_out),
		S9P_DLYINFO(PANEL_SLEEP_DELAY_MS * USEC_PER_MSEC),
	};
	static const struct s9p_step display_on[] = {
		S9P_PKTINFO(s9p_display_on),
	};
	const bool fhd = priv->dsu == S9P_DSU_FHD;

	if (!s9p_panel_dcs)
		return;
	if (s9p_panel_sleep) {
		if (fhd)
			s9p_do_seq(priv, s9p_fhd_before_sleep_out,
				   ARRAY_SIZE(s9p_fhd_before_sleep_out));
		s9p_do_seq(priv, sleep_out, ARRAY_SIZE(sleep_out));
		if (fhd)
			s9p_do_seq(priv, s9p_fhd_after_sleep_out,
				   ARRAY_SIZE(s9p_fhd_after_sleep_out));
	}
	s9p_night_panel_up(priv);
	s9p_do_seq(priv, display_on, ARRAY_SIZE(display_on));
	priv->panel_on = ktime_get();
}

/* ------------------------------------------------------ resolution (FHD+) */

/* the fields of one block, set to their values for @mode */
static void s9p_dsu_write(void __iomem *base, const struct s9p_dsu_field *f,
			  size_t n, enum s9p_dsu mode)
{
	u32 v;

	for (; n; n--, f++) {
		v = readl_relaxed(base + f->reg) & ~f->mask;
		writel_relaxed(v | f->val[mode], base + f->reg);
	}
}

/* whether the fields of one block read as S-Boot sets them for mode 1 */
static bool s9p_dsu_block_is_sboot(struct s9p_decon *priv, const char *block,
				   void __iomem *base,
				   const struct s9p_dsu_field *f, size_t n)
{
	u32 v;

	for (; n; n--, f++) {
		v = readl_relaxed(base + f->reg) & f->mask;
		if (v == f->val[S9P_DSU_WQHD])
			continue;
		dev_warn(priv->drm.dev,
			 "FHD+: %s %03xh reads %08x where S-Boot sets %08x; staying at 1440x2960\n",
			 block, f->reg, v, f->val[S9P_DSU_WQHD]);
		return false;
	}
	return true;
}

/*
 * Is the pipeline the one S-Boot leaves for 1440x2960? The fetch channel
 * must be channel 0 with its DPP mapped; the encoders are read only once
 * DATA_PATH_CONTROL_2 shows both of them feeding DSIM0, so that they are
 * clocked.
 */
static bool s9p_dsu_from_sboot(struct s9p_decon *priv)
{
	const u32 sboot = S9P_HW(PANEL_H, PANEL_W);
	void __iomem *ch;
	u32 path;

	if (priv->chan || !priv->dpp_ch0 || !priv->dsim || !priv->black_cpu) {
		dev_warn(priv->drm.dev,
			 "FHD+: needs channel 0, its DPP, DSIM0 and the black frame; staying at 1440x2960\n");
		return false;
	}
	path = readl_relaxed(priv->decon + DECON_DATA_PATH_CONTROL_2) &
	       DECON_COMP_OUTIF_PATH;
	if (path != DECON_DPATH_DSCC_DSCENC01_OUTFIFO01_DSIMIF0) {
		dev_warn(priv->drm.dev,
			 "FHD+: data path %03xh is not both encoders to DSIM0; staying at 1440x2960\n",
			 path);
		return false;
	}
	ch = s9p_chan_regs(priv, priv->chan);
	if (readl_relaxed(ch + IDMA_SRC_SIZE) != sboot ||
	    readl_relaxed(ch + IDMA_IMG_SIZE) != sboot ||
	    readl_relaxed(priv->dpp_ch0 + DPP_IMG_SIZE) != sboot) {
		dev_warn(priv->drm.dev,
			 "FHD+: the fetch channel is not at 1440x2960; staying there\n");
		return false;
	}
	return s9p_dsu_block_is_sboot(priv, "DECON0", priv->decon, s9p_dsu_decon,
				      ARRAY_SIZE(s9p_dsu_decon)) &&
	       s9p_dsu_block_is_sboot(priv, "DSC0", priv->decon + DECON_DSC(0),
				      s9p_dsu_dsc, ARRAY_SIZE(s9p_dsu_dsc)) &&
	       s9p_dsu_block_is_sboot(priv, "DSC1", priv->decon + DECON_DSC(1),
				      s9p_dsu_dsc, ARRAY_SIZE(s9p_dsu_dsc)) &&
	       s9p_dsu_block_is_sboot(priv, "DSIM0", priv->dsim, s9p_dsu_dsim,
				      ARRAY_SIZE(s9p_dsu_dsim));
}

/* stock's dsu-mode-seq (star_a3_s0_dsu_mode_cmdtbl) for @mode */
static int s9p_panel_dsu_seq(struct s9p_decon *priv, enum s9p_dsu mode)
{
	const struct s9p_step seq[] = {
		S9P_KEYINFO(1, true),
		S9P_COMPINFO(s9p_dsc_on),
		S9P_PPSINFO(s9p_pps[mode]),
		S9P_KEYINFO(1, false),
		S9P_PKTINFO(s9p_caset[mode]),
		S9P_PKTINFO(s9p_paset[mode]),
		S9P_KEYINFO(2, true),
		S9P_PKTINFO(s9p_scaler[mode]),
		S9P_KEYINFO(2, false),
	};

	return s9p_do_seq(priv, seq, ARRAY_SIZE(seq));
}

/*
 * The switch to @mode, in stock's set_dsu_config() order, between frames:
 * the panel's dsu-mode-seq and DSIM0's sizes (its DSIM_IOC_DSU), then
 * DECON0's and the encoders' (decon_reg_set_dsu()). The window, the fetch
 * channel and its DPP take the new size too, and the channel is pointed at
 * the black frame until the first flip. One global shadow update request
 * makes it all one change, latched at the next TE. Called with cmd_lock
 * held, before the DRM device exists.
 */
static int s9p_set_dsu_config(struct s9p_decon *priv, enum s9p_dsu mode)
{
	void __iomem *ch = s9p_chan_regs(priv, priv->chan);
	const unsigned int w = s9p_dsu_size[mode].w;
	const unsigned int h = s9p_dsu_size[mode].h;
	const u32 req = DECON_SHADOW_REQ_GLOBAL | s9p_shadow_mask(priv);
	unsigned int i;
	u32 v;
	int ret;

	s9p_cmd_window_open(priv);
	ret = s9p_panel_dsu_seq(priv, mode);
	s9p_dsu_write(priv->dsim, s9p_dsu_dsim, ARRAY_SIZE(s9p_dsu_dsim), mode);
	s9p_dsu_write(priv->decon, s9p_dsu_decon, ARRAY_SIZE(s9p_dsu_decon),
		      mode);
	for (i = 0; i < 2; i++)
		s9p_dsu_write(priv->decon + DECON_DSC(i), s9p_dsu_dsc,
			      ARRAY_SIZE(s9p_dsu_dsc), mode);
	writel_relaxed(S9P_HW(h - 1, w - 1),
		       priv->decon + WIN_END_POSITION(priv->win));
	writel_relaxed(S9P_HW(h, w), ch + IDMA_SRC_SIZE);
	writel_relaxed(S9P_HW(h, w), ch + IDMA_IMG_SIZE);
	writel_relaxed(S9P_HW(h, w), priv->dpp_ch0 + DPP_IMG_SIZE);
	writel_relaxed(lower_32_bits(priv->black_dma), ch + IDMA_IN_BASE_ADDR_Y);
	writel_relaxed(lower_32_bits(priv->black_dma),
		       ch + IDMA_IN_BASE_ADDR_Y + 4);
	wmb();
	writel_relaxed(req, priv->decon + DECON_SHADOW_REG_UPDATE_REQ);
	s9p_cmd_window_close(priv);

	if (readl_poll_timeout(priv->decon + DECON_SHADOW_REG_UPDATE_REQ, v,
			       !(v & req), SHADOW_POLL_US, SHADOW_TIMEOUT_US)) {
		dev_err(priv->drm.dev, "FHD+: the %ux%u update did not latch (%08x)\n",
			w, h, v);
		if (!ret)
			ret = -ETIMEDOUT;
	}
	priv->width = w;
	priv->height = h;
	priv->fetch_w = w;
	priv->dsu = mode;
	return ret;
}

/* the fetch channel's line length follows the framebuffer's pitch */
static void s9p_decon_fetch_width(struct s9p_decon *priv,
				  const struct drm_framebuffer *fb)
{
	unsigned int w = fb->pitches[0] / 4;

	if (w == priv->fetch_w)
		return;
	writel_relaxed(S9P_HW(priv->height, w),
		       s9p_chan_regs(priv, priv->chan) + IDMA_SRC_SIZE);
	priv->fetch_w = w;
}

/* ------------------------------------------------------ panel brightness */

/*
 * The S6E3HA8 has no DCS brightness. Stock's set-bl-seq
 * (star_a3_s0_set_bl_cmdtbl in s6e3ha8_star_a3_s0_panel.h) writes, behind
 * the level-2 key, each step's gamma (CAh), AOR (B1h), ELVSS (B5h) and
 * more, and latches them with the gamma update (F7h 03h). The gamma is
 * built from each panel's own factory calibration, so it is left as the
 * bootloader set it, at its brightest, and only AOR is written: how much of
 * each frame the OLED is kept dark. That is the part of stock's table that
 * still dims below its gamma steps, and with one gamma the light falls
 * steadily from AOR 000Ch (STAR_A3_S0_AOR, stock's brightest) to 0B76h (the
 * first row of star_a3_s0_aor_table, its darkest).
 *
 * The light is in proportion to the lit share of a frame, so the level sets
 * AOR in proportion and the device reports a linear scale.
 */
#define S9P_BRIGHTNESS_MAX		1000
#define S9P_AOR_MAX_LUM			0x000c
#define S9P_AOR_MIN_LUM			0x0b76

/* STAR_A3_S0_GAMMA_UPDATE_ENABLE: latches what was written */
static const u8 s9p_gamma_update[] = { 0xf7, 0x03 };

static u16 s9p_level_to_aor(unsigned int level)
{
	const unsigned int span = S9P_AOR_MIN_LUM - S9P_AOR_MAX_LUM;

	level = min(level, S9P_BRIGHTNESS_MAX);
	return S9P_AOR_MIN_LUM - DIV_ROUND_CLOSEST(span * level,
						   S9P_BRIGHTNESS_MAX);
}

/* AOR, behind the level-2 key. Called with cmd_lock held and the pipe up. */
static int s9p_panel_write_aor(struct s9p_decon *priv, u16 aor)
{
	const u8 aor_cmd[] = { 0xb1, aor >> 8, aor & 0xff };
	const struct s9p_step seq[] = {
		S9P_KEYINFO(2, true),
		S9P_PKTINFO(aor_cmd),
		S9P_PKTINFO(s9p_gamma_update),
		S9P_KEYINFO(2, false),
	};

	if (!s9p_panel_dcs)
		return 0;
	return s9p_panel_do_seq(priv, seq, ARRAY_SIZE(seq));
}

/*
 * The backlight's level, onto the panel. Sleep-out reloads the panel's
 * registers, so the pipe's enable sends it again. Called with cmd_lock held
 * and the pipe up.
 */
static void s9p_panel_bl_apply(struct s9p_decon *priv)
{
	if (priv->bl)
		s9p_panel_write_aor(priv,
			s9p_level_to_aor(backlight_get_brightness(priv->bl)));
}

/*
 * The backlight core's update_status, its suspend and resume included: off,
 * blanked or suspended, backlight_get_brightness() is 0, AOR's darkest.
 * While the pipe is down the level waits for its enable, and in low power
 * mode, which has a luminance of its own, for the way out of it. A failed
 * write has been logged; the level stays the one asked for.
 */
static int s9p_panel_set_brightness(struct backlight_device *bd)
{
	struct s9p_decon *priv = bl_get_data(bd);

	guard(mutex)(&priv->cmd_lock);
	if (priv->enabled && !priv->lpm_nits)
		s9p_panel_bl_apply(priv);
	return 0;
}

static const struct backlight_ops s9p_panel_backlight_ops = {
	.options = BL_CORE_SUSPENDRESUME,
	.update_status = s9p_panel_set_brightness,
};

/* "panel", the name stock's panel_bl_probe() gives its backlight device */
static void s9p_panel_bl_probe(struct s9p_decon *priv, struct device *dev)
{
	const struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.scale = BACKLIGHT_SCALE_LINEAR,
		.max_brightness = S9P_BRIGHTNESS_MAX,
		/* S-Boot leaves AOR at its brightest */
		.brightness = S9P_BRIGHTNESS_MAX,
	};
	struct backlight_device *bd;

	bd = devm_backlight_device_register(dev, "panel", dev, priv,
					    &s9p_panel_backlight_ops, &props);
	if (IS_ERR(bd)) {
		dev_warn(dev, "no backlight device for the panel: %pe\n", bd);
		return;
	}
	scoped_guard(mutex, &priv->cmd_lock)
		priv->bl = bd;
}

/* ------------------------------------------------- always-on display (HLPM) */

/*
 * The S6E3HA8's low power mode for an always-on display, stock's HLPM: the
 * panel shows the picture in its memory at a luminance of its own, 2, 10,
 * 30 or 60 nits, whatever the backlight says, and flips go on updating it.
 * VibeOS's shell finds it as an `lpm` file on a MIPI DSI device, as on the
 * Galaxy S10e: it writes 10 once its always-on display is up and 0 when the
 * phone wakes.
 *
 * Entering is stock's __panel_seq_set_alpm() (panel/panel_drv.c): the
 * 124 ms from the sleep-out of its __delay_normal_alpm(), then alpm-enter-seq
 * (star_a3_s0_alpm_enter_cmdtbl) and the AOD driver's enter_aod
 * (s6e3ha8_aod_enter_aod_cmdtbl, sent by its CONFIG_EXTEND_LIVE_CLOCK).
 * Leaving is __panel_seq_exit_alpm(): exit_aod (s6e3ha8_aod_exit_aod_cmdtbl),
 * then alpm-exit-seq (star_a3_s0_alpm_exit_cmdtbl), then the backlight's
 * level again. The bytes are stock's for this panel, star_a3_s0, from
 * s6e3ha8_star_a3_s0_panel.h and s6e3ha8_aod_panel.h; the luminance rows
 * are the HLPM layer of its LPM tables.
 *
 * Not done here, as stock does it around the doze: the self-drawn clock and
 * its images, the self mask, the display PMIC's 1.5 V and short detection
 * (no driver for it here). Low power mode neither sleeps nor resets the
 * panel, so FHD+ stays as it is.
 */
#define S9P_ALPM_ENTER_DELAY_US		124000	/* alpm-enter-delay-seq */
#define S9P_ONE_FRAME_60HZ_US		16700	/* star_a3_s0_wait_1_frame_in_60hz */

struct s9p_alpm_level {
	unsigned int nits;
	u8 lpm_nit[7];		/* STAR_A3_S0_LPM_NIT, with its HLPM row */
	u8 lpm_mode[2];		/* STAR_A3_S0_LPM_MODE, with its HLPM row */
};

static const struct s9p_alpm_level s9p_alpm_levels[] = {
	{  2, { 0xbb, 0x05, 0x0c, 0xbb, 0x4f, 0x4f, 0x84 }, { 0x53, 0x03 } },
	{ 10, { 0xbb, 0x05, 0x0c, 0x9b, 0xee, 0x4f, 0x84 }, { 0x53, 0x02 } },
	{ 30, { 0xbb, 0x05, 0x0c, 0x6b, 0x3f, 0x4f, 0x84 }, { 0x53, 0x02 } },
	{ 60, { 0xbb, 0x05, 0x0c, 0x0b, 0x10, 0x4f, 0x04 }, { 0x53, 0x02 } },
};

/* s6e3ha8_star_a3_s0_panel.h */
static const u8 s9p_lpm_aor[] = { 0xb1, 0x0b, 0x74 };
static const u8 s9p_avs_on[] = { 0xfd, 0x03 };			/* at 2Bh */
static const u8 s9p_avc2_off[] = { 0xf4, 0xeb, 0x23, 0x0b, 0x17, 0x8a };
static const u8 s9p_avc2_on[] = { 0xf4, 0xeb, 0x23, 0x0b, 0x17, 0xca };
static const u8 s9p_lpm_off_nit[] = { 0xbb, 0x01 };	/* star_a3_s0_lpm_off_table */
static const u8 s9p_exit_alpm[] = { 0x53, 0x00 };
/* s6e3ha8_aod_panel.h */
static const u8 s9p_aod_move_setting[] = { 0xfe, 0x00 };	/* at 15h */
static const u8 s9p_aod_aod_setting[] = {
	0x76, 0x09, 0x0f, 0x85, 0xa0, 0x0b, 0x90
};
static const u8 s9p_aod_normal_setting[] = { 0x76, 0x09, 0x0f, 0x00 };
static const u8 s9p_aod_timer_off_ctrl[] = { 0x77, 0x00, 0x00 };
static const u8 s9p_aod_digital_blink_off[] = { 0x79, 0x00, 0x00 };

static const struct s9p_step s9p_aod_enter_aod_seq[] = {
	S9P_KEYINFO(3, true),
	S9P_PKTINFO_OFS(s9p_aod_move_setting, 0x15),
	S9P_PKTINFO(s9p_aod_aod_setting),
	S9P_KEYINFO(3, false),
};

static const struct s9p_step s9p_aod_exit_aod_seq[] = {
	S9P_KEYINFO(2, true),
	S9P_PKTINFO(s9p_aod_normal_setting),
	S9P_PKTINFO(s9p_aod_timer_off_ctrl),
	S9P_PKTINFO(s9p_aod_digital_blink_off),
	S9P_KEYINFO(2, false),
};

static const struct s9p_step s9p_alpm_exit_seq[] = {
	S9P_KEYINFO(2, true),
	S9P_PKTINFO(s9p_lpm_off_nit),
	S9P_PKTINFO(s9p_avc2_on),
	S9P_PKTINFO(s9p_exit_alpm),
	S9P_KEYINFO(2, false),
};

/* stock's __delay_normal_alpm(): against a current leak after a sleep-out */
static void s9p_delay_normal_alpm(struct s9p_decon *priv)
{
	s64 gap = ktime_us_delta(ktime_get(), priv->panel_on);

	if (gap >= 0 && gap < S9P_ALPM_ENTER_DELAY_US)
		fsleep(S9P_ALPM_ENTER_DELAY_US - gap);
}

/* into low power mode at @l. Called with cmd_lock held and the pipe up. */
static int s9p_panel_seq_set_alpm(struct s9p_decon *priv,
				  const struct s9p_alpm_level *l)
{
	const struct s9p_step alpm_enter[] = {
		S9P_KEYINFO(2, true),
		S9P_PKTINFO(s9p_lpm_aor),
		S9P_PKTINFO(s9p_gamma_update),
		S9P_KEYINFO(2, false),
		S9P_DLYINFO(S9P_ONE_FRAME_60HZ_US),
		S9P_KEYINFO(2, true),
		S9P_PKTINFO(l->lpm_nit),
		S9P_KEYINFO(3, true),
		S9P_PKTINFO_OFS(s9p_avs_on, 0x2b),
		S9P_KEYINFO(3, false),
		S9P_PKTINFO(l->lpm_mode),
		S9P_PKTINFO(s9p_avc2_off),
		S9P_PKTINFO(s9p_gamma_update),
		S9P_KEYINFO(2, false),
	};
	int ret;

	s9p_delay_normal_alpm(priv);
	s9p_cmd_window_open(priv);
	ret = s9p_do_seq(priv, alpm_enter, ARRAY_SIZE(alpm_enter));
	if (!ret)
		ret = s9p_do_seq(priv, s9p_aod_enter_aod_seq,
				 ARRAY_SIZE(s9p_aod_enter_aod_seq));
	s9p_cmd_window_close(priv);
	return ret;
}

/* out of low power mode. Called with cmd_lock held and the pipe up. */
static int s9p_panel_seq_exit_alpm(struct s9p_decon *priv)
{
	int ret;

	s9p_cmd_window_open(priv);
	ret = s9p_do_seq(priv, s9p_aod_exit_aod_seq,
			 ARRAY_SIZE(s9p_aod_exit_aod_seq));
	if (!ret)
		ret = s9p_do_seq(priv, s9p_alpm_exit_seq,
				 ARRAY_SIZE(s9p_alpm_exit_seq));
	s9p_cmd_window_close(priv);
	return ret;
}

/*
 * To @l's luminance, from the normal mode or from another luminance (stock's
 * panel_update_doze() runs the entry again for that), or back to the normal
 * mode with @l NULL. An entry that fails goes back out, so that the panel is
 * not left halfway; an exit that fails is tried once more, and otherwise the
 * mode stays set, with the backlight still kept out of it, for the next write
 * to try again. Called with cmd_lock held and the pipe up.
 */
static int s9p_alpm_update(struct s9p_decon *priv,
			   const struct s9p_alpm_level *l)
{
	struct device *dev = priv->drm.dev;
	int ret;

	if (l) {
		ret = s9p_panel_seq_set_alpm(priv, l);
		if (!ret) {
			WRITE_ONCE(priv->lpm_nits, l->nits);
			dev_info(dev, "low power mode: %u nits\n", l->nits);
			return 0;
		}
		dev_err(dev, "low power mode at %u nits failed (%d), back to the normal mode\n",
			l->nits, ret);
		if (s9p_panel_seq_exit_alpm(priv))
			dev_err(dev, "and leaving it failed too\n");
	} else {
		ret = s9p_panel_seq_exit_alpm(priv);
		if (ret)
			ret = s9p_panel_seq_exit_alpm(priv);
		if (ret) {
			dev_err(dev, "leaving low power mode failed (%d)\n", ret);
			return ret;
		}
		dev_info(dev, "low power mode off\n");
	}
	WRITE_ONCE(priv->lpm_nits, 0);
	s9p_panel_bl_apply(priv);
	return ret;
}

/* lpm: 0 for the normal mode, or 2, 10, 30 or 60 for that many nits */
static ssize_t s9p_lpm_attr_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct s9p_decon *priv = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", READ_ONCE(priv->lpm_nits));
}

static ssize_t s9p_lpm_attr_store(struct device *dev,
				  struct device_attribute *attr,
				  const char *buf, size_t count)
{
	struct s9p_decon *priv = dev_get_drvdata(dev);
	const struct s9p_alpm_level *l = NULL;
	unsigned int nits, i;
	int ret;

	ret = kstrtouint(buf, 0, &nits);
	if (ret)
		return ret;
	for (i = 0; nits && i < ARRAY_SIZE(s9p_alpm_levels); i++)
		if (s9p_alpm_levels[i].nits == nits)
			l = &s9p_alpm_levels[i];
	if (nits && !l)
		return -EINVAL;
	if (!priv->dsim || !s9p_panel_dcs)
		return -ENODEV;

	guard(mutex)(&priv->cmd_lock);
	if (nits == priv->lpm_nits)
		return count;
	/* blanked, the panel sleeps, and it wakes in the normal mode */
	if (!priv->enabled)
		return -EBUSY;
	ret = s9p_alpm_update(priv, l);
	return ret ? ret : count;
}

/*
 * sleep_ok: always 1. This panel comes back from blanking (sleep-in, then
 * the sleep-out with FHD+'s format again), so the shell may blank it when
 * there is nothing to show and keep low power mode for its always-on
 * display. The S10e's panel driver has no such file: its DSI link does not
 * come back once it went down.
 */
static ssize_t s9p_sleep_ok_attr_show(struct device *dev,
				      struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "1\n");
}

/*
 * night: the night light level the panel was last sent (s9p_night_apply()),
 * in kelvin, 0 for none or off. Read only: the level is the CRTC's
 * GAMMA_LUT's.
 */
static ssize_t s9p_night_attr_show(struct device *dev,
				   struct device_attribute *attr, char *buf)
{
	struct s9p_decon *priv = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n",
			  s9p_night_kelvin(READ_ONCE(priv->night_applied)));
}

static struct device_attribute s9p_attr_lpm =
	__ATTR(lpm, 0644, s9p_lpm_attr_show, s9p_lpm_attr_store);
static struct device_attribute s9p_attr_sleep_ok =
	__ATTR(sleep_ok, 0444, s9p_sleep_ok_attr_show, NULL);
static struct device_attribute s9p_attr_night =
	__ATTR(night, 0444, s9p_night_attr_show, NULL);

static struct attribute *s9p_alpm_dev_attrs[] = {
	&s9p_attr_lpm.attr,
	&s9p_attr_sleep_ok.attr,
	&s9p_attr_night.attr,
	NULL
};
ATTRIBUTE_GROUPS(s9p_alpm_dev);

/*
 * Where `lpm` lives: a MIPI DSI device of type "s9p-panel" on a DSI host of
 * this driver's (s9p-dsi.0 on the mipi-dsi bus), bound by a DSI driver of
 * the same name whose dev_groups carry the files, so that they are there
 * when udev sees the bind. The device package's 63-starlte-panel-aod.rules
 * matches that driver and gives `lpm` to the video group. The host sits on
 * a faux device of its own, "s9p-dsi", so that its teardown concerns that
 * device alone. Nothing goes through the host: the panel's commands keep
 * to cmd_lock and the command window.
 */
#define S9P_ALPM_DSI_NAME		"s9p-panel"

static ssize_t s9p_alpm_host_transfer(struct mipi_dsi_host *host,
				      const struct mipi_dsi_msg *msg)
{
	return -EOPNOTSUPP;
}

static const struct mipi_dsi_host_ops s9p_alpm_host_ops = {
	.transfer = s9p_alpm_host_transfer,
};

static int s9p_alpm_dsi_probe(struct mipi_dsi_device *dsi)
{
	struct s9p_decon *priv = container_of(dsi->host, struct s9p_decon,
					      dsi_host);

	mipi_dsi_set_drvdata(dsi, priv);
	return 0;
}

static struct mipi_dsi_driver s9p_alpm_dsi_driver = {
	.probe = s9p_alpm_dsi_probe,
	.driver = {
		.name = S9P_ALPM_DSI_NAME,
		.dev_groups = s9p_alpm_dev_groups,
	},
};

static void s9p_alpm_host_remove(void *data)
{
	struct s9p_decon *priv = data;

	/* unregisters the panel's DSI device with the host */
	mipi_dsi_host_unregister(&priv->dsi_host);
	faux_device_destroy(priv->dsi_faux);
}

static void s9p_alpm_host_add(struct s9p_decon *priv, struct device *dev)
{
	const struct mipi_dsi_device_info info = {
		.type = S9P_ALPM_DSI_NAME,
	};
	struct mipi_dsi_device *dsi;
	int ret;

	if (!priv->dsim)
		return;
	priv->dsi_faux = faux_device_create("s9p-dsi", dev, NULL);
	if (!priv->dsi_faux) {
		dev_warn(dev, "no DSI host for the panel's low power mode\n");
		return;
	}
	priv->dsi_host.dev = &priv->dsi_faux->dev;
	priv->dsi_host.ops = &s9p_alpm_host_ops;
	ret = mipi_dsi_host_register(&priv->dsi_host);
	if (ret) {
		dev_warn(dev, "the panel's DSI host: %d, no low power mode\n", ret);
		faux_device_destroy(priv->dsi_faux);
		return;
	}
	dsi = mipi_dsi_device_register_full(&priv->dsi_host, &info);
	if (IS_ERR(dsi)) {
		dev_warn(dev, "the panel's DSI device: %pe, no low power mode\n",
			 dsi);
		s9p_alpm_host_remove(priv);
		return;
	}
	if (devm_add_action_or_reset(dev, s9p_alpm_host_remove, priv))
		dev_warn(dev, "the panel's DSI device could not stay: no low power mode\n");
}

/* ----------------------------------------------------------------- pipe */

static void s9p_decon_pipe_enable(struct drm_simple_display_pipe *pipe,
				  struct drm_crtc_state *crtc_state,
				  struct drm_plane_state *plane_state)
{
	struct s9p_decon *priv = container_of(pipe, struct s9p_decon, pipe);
	struct drm_gem_dma_object *obj;

	/*
	 * DECON and DSIM have been running since the bootloader; "enabling"
	 * the pipeline means pointing the inherited fetch channel at our
	 * buffer (the first flip below) and arming the trigger. The channel
	 * configuration itself is never touched.
	 */
	mutex_lock(&priv->cmd_lock);
	s9p_panel_up(priv);
	obj = to_drm_gem_dma_obj(plane_state->fb->obj[0]);
	s9p_wait_shadow_idle(priv);
	s9p_decon_fetch_width(priv, plane_state->fb);
	s9p_decon_program_address(priv, obj->dma_addr);
	s9p_frame_start_irq_set(priv, true);
	priv->enabled = true;
	s9p_panel_bl_apply(priv);
	mutex_unlock(&priv->cmd_lock);
	drm_crtc_vblank_on(&pipe->crtc);
}


/*
 * Turning the display off is three steps, because this is a MIPI command-mode
 * panel with its own frame memory: a panel that simply stops receiving frames
 * keeps showing the last one it got.
 *
 *  1. push one all-black frame, so the panel's own memory holds black if
 *     anything ever brings it back without a flip,
 *  2. set_display_off, which stops the emission,
 *  3. enter_sleep_mode, which powers the panel controller, its gate driver
 *     and its boost converter down -- this is the step that makes the panel
 *     actually dark instead of merely black. Measured against a damaged spot
 *     in this device's panel, step 2 alone still leaves it visibly lit.
 */
static void s9p_decon_blank(struct s9p_decon *priv)
{
	struct drm_framebuffer *fb = priv->pipe.plane.state->fb;
	struct drm_gem_dma_object *obj;

	if (!priv->black_cpu)
		return;
	if (s9p_wait_shadow_idle(priv))
		return;
	s9p_decon_program_address(priv, priv->black_dma);
	/*
	 * One frame has to leave for the panel to store it. The trigger is
	 * TE-driven at 60 Hz; 50 ms covers a frame even if TE is late.
	 */
	msleep(50);
	s9p_panel_down(priv);
	if (fb) {
		/* leave the plane's own buffer as the programmed source again,
		 * so a re-enable without a flip shows the client's content */
		obj = to_drm_gem_dma_obj(fb->obj[0]);
		if (!s9p_wait_shadow_idle(priv))
			writel_relaxed((u32)obj->dma_addr,
				       s9p_chan_regs(priv, priv->chan) +
				       IDMA_IN_BASE_ADDR_Y);
	}
}

static void s9p_decon_pipe_disable(struct drm_simple_display_pipe *pipe)
{
	struct s9p_decon *priv = container_of(pipe, struct s9p_decon, pipe);

	/*
	 * Before the interrupt goes: the vblank core accounts for an enabled
	 * CRTC and warns ("driver forgot to call drm_crtc_vblank_off") on the
	 * first real DPMS off otherwise. It also releases anything waiting on
	 * a vblank that will now never arrive.
	 */
	drm_crtc_vblank_off(&pipe->crtc);
	/* a flip's event still held: no latch is coming now */
	scoped_guard(spinlock_irqsave, &priv->drm.event_lock) {
		if (priv->flip_event)
			s9p_flip_event_send(priv);
	}
	mutex_lock(&priv->cmd_lock);
	/* the wake is to come up in the normal mode */
	if (priv->lpm_nits && s9p_panel_seq_exit_alpm(priv))
		dev_warn(priv->drm.dev, "blanking: low power mode not left\n");
	WRITE_ONCE(priv->lpm_nits, 0);
	s9p_decon_blank(priv);
	s9p_frame_start_irq_set(priv, false);
	priv->enabled = false;
	mutex_unlock(&priv->cmd_lock);
}

/*
 * One flip: the new address, the window's shadow update request and the
 * trigger, then the wait for that request to clear. Returns 0 once the TE
 * edge has latched it, from when DECON fetches @fb. Called with cmd_lock
 * held.
 */
static int s9p_decon_flip(struct s9p_decon *priv, struct drm_framebuffer *fb)
{
	/*
	 * A request still pending latches whatever address is programmed at
	 * the next TE, so this flip replaces it. Skipping the flip instead
	 * left DECON on the previous commit's framebuffer, which the helper
	 * then cleaned up as no longer scanned out.
	 */
	if (s9p_wait_shadow_idle(priv))
		dev_warn_ratelimited(priv->drm.dev,
				     "previous shadow update still pending: this flip replaces it\n");
	s9p_decon_fetch_width(priv, fb);
	s9p_decon_program_address(priv, drm_fb_dma_get_gem_obj(fb, 0)->dma_addr);
	/*
	 * The vendor's wait_update_done_and_mask half of the handshake. The
	 * new base address only becomes the one DECON reads when the shadow
	 * request is latched at a TE edge; until then the block is still
	 * fetching the previous framebuffer.
	 *
	 * Returning before the latch lets the atomic helper finish the commit
	 * and hand that previous framebuffer back to the compositor, which
	 * then draws the next frame into it while DECON is still reading it.
	 * On screen that is a torn, half-drawn frame right after every click,
	 * followed by the correct one.
	 */
	if (s9p_wait_shadow_idle(priv)) {
		dev_warn_ratelimited(priv->drm.dev,
				     "flip did not latch within 50 ms: its event waits for the latch\n");
		return -ETIMEDOUT;
	}
	return 0;
}

/*
 * The frame-start interrupt of the TE that latched a flip normally runs
 * before the shadow poll notices the latch; give it up to a millisecond
 * more, so that the vblank count and time the event reports are that TE's.
 */
#define S9P_LATCH_IRQ_WAIT_US	1000

static void s9p_wait_vblank_after(struct drm_crtc *crtc, u64 count)
{
	wait_event_hrtimeout(*drm_crtc_vblank_waitqueue(crtc),
			     drm_crtc_vblank_count(crtc) != count,
			     us_to_ktime(S9P_LATCH_IRQ_WAIT_US));
}

/* the commit's event, now: see s9p_decon_pipe_update() */
static void s9p_crtc_send_event_now(struct drm_crtc *crtc,
				    struct drm_crtc_state *state)
{
	guard(spinlock_irqsave)(&crtc->dev->event_lock);
	if (state->event) {
		drm_crtc_send_vblank_event(crtc, state->event);
		state->event = NULL;
	}
}

/*
 * A flip's event goes out as soon as the flip has latched, not at the next
 * frame start. In command mode a frame starts only when a flip has asked for
 * one, and the frame start of the TE that latched this flip is already past
 * by the time the latch is seen: drm_crtc_arm_vblank_event() would hold the
 * event until the following flip's frame, a whole frame late. The compositor
 * then misses every other TE, and the panel shows 30 frames a second
 * (starlte, 12-23). The vblank reference held across the flip keeps the
 * frame-start interrupt on, so the latching TE is counted and the event
 * carries its time. A flip that has not latched within s9p_decon_flip()'s
 * wait keeps its event, and that reference, until the frame-start interrupt
 * sees the latch (s9p_flip_event_hold()): the event frees the previous
 * framebuffer, which DECON still reads until then.
 */
static void s9p_decon_pipe_update(struct drm_simple_display_pipe *pipe,
				  struct drm_plane_state *old_state)
{
	struct s9p_decon *priv = container_of(pipe, struct s9p_decon, pipe);
	struct drm_crtc *crtc = &pipe->crtc;
	struct drm_framebuffer *fb = pipe->plane.state->fb;
	bool have_vblank = false;
	u64 count = 0;
	int ret;

	if (fb && priv->enabled) {
		if (crtc->state->active && !drm_crtc_vblank_get(crtc)) {
			have_vblank = true;
			count = drm_crtc_vblank_count(crtc);
		}
		mutex_lock(&priv->cmd_lock);
		ret = s9p_decon_flip(priv, fb);
		mutex_unlock(&priv->cmd_lock);
		if (!ret && have_vblank)
			s9p_wait_vblank_after(crtc, count);
		else if (ret == -ETIMEDOUT && have_vblank &&
			 s9p_flip_event_hold(priv, crtc))
			return;
	}
	s9p_crtc_send_event_now(crtc, crtc->state);
	if (have_vblank)
		drm_crtc_vblank_put(crtc);
}

/*
 * The panel's pipe scans out its own size from a framebuffer at least that
 * large; the fetch channel takes a line of up to 3FFFh pixels (IDMA_SRC_SIZE).
 * The mode config's size limits are the DisplayPort pipe's too.
 */
static int s9p_decon_pipe_check(struct drm_simple_display_pipe *pipe,
				struct drm_plane_state *plane_state,
				struct drm_crtc_state *crtc_state)
{
	struct s9p_decon *priv = container_of(pipe, struct s9p_decon, pipe);
	const struct drm_framebuffer *fb = plane_state->fb;
	unsigned int line;

	if (!fb)
		return 0;
	line = fb->pitches[0] / 4;
	if (fb->pitches[0] % 4 || line < priv->width || line > 0x3fff ||
	    fb->height < priv->height ||
	    crtc_state->mode.hdisplay != priv->width ||
	    crtc_state->mode.vdisplay != priv->height ||
	    plane_state->src.x1 || plane_state->src.y1 ||
	    plane_state->src.x2 != (priv->width << 16) ||
	    plane_state->src.y2 != (priv->height << 16) ||
	    plane_state->dst.x1 || plane_state->dst.y1 ||
	    plane_state->dst.x2 != priv->width ||
	    plane_state->dst.y2 != priv->height)
		return -EINVAL;
	return 0;
}

static const struct drm_simple_display_pipe_funcs s9p_pipe_funcs = {
	.check = s9p_decon_pipe_check,
	.enable = s9p_decon_pipe_enable,
	.disable = s9p_decon_pipe_disable,
	.update = s9p_decon_pipe_update,
	.enable_vblank = s9p_decon_enable_vblank,
	.disable_vblank = s9p_decon_disable_vblank,
};

/* ------------------------------------------------------------- connector */

static int s9p_decon_get_modes(struct drm_connector *connector)
{
	struct s9p_decon *priv = container_of(connector, struct s9p_decon,
					      connector);
	struct drm_display_mode *mode;

	mode = drm_cvt_mode(connector->dev, priv->width, priv->height, 60,
			    false, false, false);
	if (!mode)
		return 0;
	mode->type |= DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED;
	drm_mode_set_name(mode);
	drm_mode_probed_add(connector, mode);

	/* 6.4 inch diagonal; userspace uses this for its scale factor. */
	connector->display_info.width_mm = 64;	/* the S9's 5.8": mutter's scale 4, 3 at FHD+ */
	connector->display_info.height_mm = 132;

	return 1;
}

static enum drm_connector_status
s9p_decon_detect(struct drm_connector *connector, bool force)
{
	return connector_status_connected;
}

static const struct drm_connector_helper_funcs s9p_conn_help = {
	.get_modes = s9p_decon_get_modes,
};

static const struct drm_connector_funcs s9p_conn_funcs = {
	.reset = drm_atomic_helper_connector_reset,
	.detect = s9p_decon_detect,
	.fill_modes = drm_helper_probe_single_connector_modes,
	.destroy = drm_connector_cleanup,
	.atomic_duplicate_state = drm_atomic_helper_connector_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_connector_destroy_state,
};

/* ------------------------------------------------------------ DisplayPort */

#if IS_ENABLED(CONFIG_DRM_S9P_DP)
/*
 * DECON2 to the DisplayPort, after the Galaxy S10e's exynos9820-decon-kms
 * (decon2_start/stop, vgrfs_set_fb), with the 9810's values from stock
 * dpu_9810 decon_reg.c and dpp_reg.c. It was tried first from a test module
 * (12-24: 1920x1080 colour bars on the owner's TV, the panel untouched):
 *
 *  - DECON2 (the decon node's third region; its frame start is the fourth
 *    interrupt) takes window 4 on the G1 channel: CHMAP 3, DPU_DMA channel 1
 *    (0x16072000) and its DPP at 0x16022000, with no scaler and no CSC.
 *    It uses SRAM 1-3, DECON2_NOCOMP_OUTFIFO0_DPIF, RGB order and video
 *    mode; the DP controller makes the timing.
 *  - SysMMU DPUD2 is in bypass: G1 reads physical addresses, as channel 0
 *    does.
 *  - In DECON0's space: DP_CONNECTION_CONTROL's SEL_DP0 (set at start, put
 *    back at stop) and window 4's blend, position and start time. Window 4
 *    is only ever enabled in DECON2's own DATA_PATH_CONTROL_0, and nothing
 *    here asks DECON0 for a shadow update.
 *
 * The bridge is s9p-dp. It binds after this driver, as its AUX switch sits
 * on an I2C expander whose driver is a module, so the pipe (plane, CRTC,
 * encoder) is made at probe without a connector, and the bridge and its
 * connector join when s9p-dp binds.
 */
#define DECON_GC_TEN_BPC		BIT(20)
#define DECON_GC_SRESET			BIT(28)
#define DECON_GC_CMD_MODE		BIT(8)
#define DECON_GC_RUN_STATUS		BIT(4)
#define DECON_GC_EN			BIT(1)
#define DECON_GC_EN_F			BIT(0)
#define DECON_SRAM_SHARE_ENABLE		0x0030
#define  DECON_SRAM1_3_SHARE		(BIT(16) | BIT(20) | BIT(24))
#define DECON_EXTRA_TIME_OUT		BIT(4)
#define DECON_EXTRA_RES_CONFLICT	BIT(8)
#define DECON_CLOCK_CONTROL_0		0x00f0
#define  DECON_CC_CG_QACTIVE_MASK	(0x11111 | BIT(24) | BIT(28))
#define  DECON_CC_TE_QACTIVE_PLL_ON	BIT(28)
#define DECON_OUTFIFO_TH_CONTROL_0	0x012c
#define DECON_OUTFIFO_DATA_ORDER	0x0130
#define  DECON_OUTFIFO_SWAP_MASK	GENMASK(6, 4)
#define DECON_WIN_MAPCOLOR_EN(w)	BIT(4 * (w) + 1)
#define DECON_WIN_CHMAP(w, ch)		(((ch) & 7) << (4 * (w)))
#define DECON_WIN_CHMAP_MASK(w)		(7 << (4 * (w)))
#define DECON2_NOCOMP_OUTFIFO0_DPIF	0x008
#define DECON_DP_CONNECTION_CONTROL	0x0270	/* DECON0 */
#define  DECON_SEL_DP0_MASK		GENMASK(2, 0)
#define DECON_WIN_CONTROL_0(w)		(0x1000 + (w) * 0x30)	/* DECON0 */
#define DECON_WIN_CONTROL_1(w)		(0x1004 + (w) * 0x30)
#define DECON_WIN_START_TIME(w)		(0x1018 + (w) * 0x30)
#define  DECON_WIN_SRESET		BIT(4)

#define DP_WIN				4
#define DP_CHMAP_G1			3
#define DP_DMA_CHAN			1	/* G1's IDMA, 0x16072000 */
#define DPP_G1_PHYS			0x16022000

#define IDMA_ENABLE			0x0000
#define  IDMA_SRAM_CLOCK_GATE_EN	BIT(9)
#define IDMA_IRQ			0x0004
#define  IDMA_ALL_IRQ_CLEAR		(0x1fb << 16)
#define  IDMA_ALL_IRQ_MASK		(0x1fb << 1)
#define  IDMA_IRQ_ENABLE		BIT(0)
#define IDMA_OUT_CON			0x000c
#define  IDMA_OUT_FRAME_ALPHA		GENMASK(31, 24)
#define IDMA_SRC_OFFSET			0x0014
#define IDMA_DYNAMIC_GATING_EN		0x0058
#define IDMA_FMT_ARGB8888		0
#define IDMA_FMT_XRGB8888		4
#define IDMA_IN_CON_DEFAULT		0x02000000	/* as S-Boot leaves G0 and G1 */

#define DPP_ENABLE			0x0000
#define  DPP_CLOCK_GATE_EN		(7 << 8)
#define DPP_IRQ				0x0004
#define  DPP_ALL_IRQ_CLEAR		(0x21 << 16)
#define  DPP_ALL_IRQ_MASK		(0x21 << 1)
#define  DPP_IRQ_ENABLE			BIT(0)
#define DPP_IN_CON			0x0008
#define DPP_DYNAMIC_GATING_EN		0x0a54
#define DPP_LINECNT_CON			0x0d00

/* read before DECON2, G1 or SysMMU DPUD2 is touched: open, or no DisplayPort */
#define PMU_PD_DPU_STATUS		0x14064024
static const struct {
	const char *name;
	phys_addr_t pa;
	bool qch;
} s9p_dp_gates[] = {
	{ "DPU DECON0", 0x1600200c }, { "DPU DECON2", 0x1600201c },
	{ "DPU DPP", 0x16002024 }, { "DPU DMA", 0x1600202c },
	{ "DPU SMMU2", 0x1600206c }, { "DPU AXI2APB0", 0x16002078 },
	{ "DPU AXI2APB1", 0x1600207c },
	{ "QCH DPU", 0x16003020, true }, { "QCH DPU_DMA", 0x16003024, true },
	{ "QCH DPU_DPP", 0x16003028, true }, { "QCH LHS_D2", 0x1600303c, true },
	{ "QCH SMMU_DPUD2", 0x16003054, true },
};
#define SMMU_DPUD2_CTRL			0x160c0000	/* bit 0: translating */

static const u32 s9p_dp_formats[] = {
	DRM_FORMAT_XRGB8888,
	DRM_FORMAT_ARGB8888,
};

static void s9p_rmw(void __iomem *base, u32 reg, u32 mask, u32 val)
{
	writel((readl(base + reg) & ~mask) | (val & mask), base + reg);
}

static u32 s9p_peek(phys_addr_t pa)
{
	void __iomem *va = ioremap(pa, 4);
	u32 v = 0;

	if (va) {
		v = readl(va);
		iounmap(va);
	}
	return v;
}

static int s9p_dp_check_gates(struct device *dev)
{
	u32 v = s9p_peek(PMU_PD_DPU_STATUS);
	int i;

	if ((v & 0xf) != 0xf) {
		dev_warn(dev, "DisplayPort: pd-dpu off (%08x)\n", v);
		return -EIO;
	}
	for (i = 0; i < ARRAY_SIZE(s9p_dp_gates); i++) {
		bool open;

		v = s9p_peek(s9p_dp_gates[i].pa);
		if (s9p_dp_gates[i].qch)
			open = !(v & BIT(0)) && (v & BIT(1));
		else
			open = (v & BIT(20)) ? !!(v & BIT(21)) : !(v & BIT(28));
		if (!open) {
			dev_warn(dev, "DisplayPort: %s gate not known open (%08x)\n",
				 s9p_dp_gates[i].name, v);
			return -EIO;
		}
	}
	v = s9p_peek(SMMU_DPUD2_CTRL);
	if (v & BIT(0)) {
		dev_warn(dev, "DisplayPort: SysMMU DPUD2 translating (%08x)\n", v);
		return -EIO;
	}
	return 0;
}

static inline struct s9p_decon *dp_pipe_to_priv(struct drm_simple_display_pipe *pipe)
{
	return container_of(pipe, struct s9p_decon, dp_pipe);
}

/* stock dpp_reg_init() for G1 */
static void s9p_dp_g1_init(struct s9p_decon *priv)
{
	priv->dp_saved_dma_en = readl(priv->dp_dma + IDMA_ENABLE);
	priv->dp_saved_dpp_en = readl(priv->dp_dpp + DPP_ENABLE);
	s9p_rmw(priv->dp_dma, IDMA_IRQ, IDMA_ALL_IRQ_MASK | IDMA_IRQ_ENABLE, IDMA_IRQ_ENABLE);
	s9p_rmw(priv->dp_dma, IDMA_ENABLE, IDMA_SRAM_CLOCK_GATE_EN, 0);
	writel(0, priv->dp_dma + IDMA_DYNAMIC_GATING_EN);
	s9p_rmw(priv->dp_dma, IDMA_OUT_CON, IDMA_OUT_FRAME_ALPHA, IDMA_OUT_FRAME_ALPHA);
	s9p_rmw(priv->dp_dpp, DPP_IRQ, DPP_ALL_IRQ_MASK | DPP_IRQ_ENABLE, DPP_IRQ_ENABLE);
	s9p_rmw(priv->dp_dpp, DPP_ENABLE, DPP_CLOCK_GATE_EN, 0);
	writel(0, priv->dp_dpp + DPP_DYNAMIC_GATING_EN);
	s9p_rmw(priv->dp_dpp, DPP_LINECNT_CON, 0x5, 0x1);	/* line counter on, capture mode 0 */
	writel(0, priv->dp_dpp + DPP_IN_CON);	/* ARGB8888 path, per-frame alpha */
}

/* stock dpp_reg_deinit() without the reset, and the enables put back as found */
static void s9p_dp_g1_deinit(struct s9p_decon *priv)
{
	writel(IDMA_ALL_IRQ_CLEAR | IDMA_ALL_IRQ_MASK, priv->dp_dma + IDMA_IRQ);
	writel(DPP_ALL_IRQ_CLEAR | DPP_ALL_IRQ_MASK, priv->dp_dpp + DPP_IRQ);
	s9p_rmw(priv->dp_dma, IDMA_ENABLE, IDMA_SRAM_CLOCK_GATE_EN, priv->dp_saved_dma_en);
	s9p_rmw(priv->dp_dpp, DPP_ENABLE, DPP_CLOCK_GATE_EN, priv->dp_saved_dpp_en);
}

static void s9p_dp_set_fb(struct s9p_decon *priv, struct drm_plane_state *state)
{
	struct drm_framebuffer *fb = state->fb;
	u32 w = drm_rect_width(&state->dst), h = drm_rect_height(&state->dst);
	u32 x = state->src.x1 >> 16, y = state->src.y1 >> 16;
	u32 fmt = fb->format->format == DRM_FORMAT_ARGB8888 ?
		  IDMA_FMT_ARGB8888 : IDMA_FMT_XRGB8888;

	writel((y << 16) | x, priv->dp_dma + IDMA_SRC_OFFSET);
	writel((fb->height << 16) | (fb->pitches[0] / 4), priv->dp_dma + IDMA_SRC_SIZE);
	writel((h << 16) | w, priv->dp_dma + IDMA_IMG_SIZE);
	writel((h << 16) | w, priv->dp_dpp + DPP_IMG_SIZE);
	writel(lower_32_bits(drm_fb_dma_get_gem_addr(fb, state, 0)),
	       priv->dp_dma + IDMA_IN_BASE_ADDR_Y);
	writel(IDMA_IN_CON_DEFAULT | FIELD_PREP(IDMA_IMG_FORMAT_MASK, fmt),
	       priv->dp_dma + IDMA_IN_CON);
}

/* stock decon_reg_init(2)/decon_reg_start() for DECON_OUT_DP */
static int s9p_dp_decon2_start(struct s9p_decon *priv, const struct drm_display_mode *mode,
			       struct drm_plane_state *state)
{
	void __iomem *d2 = priv->decon2, *d0 = priv->decon;
	u32 size = (mode->vdisplay << 16) | mode->hdisplay, v;
	int ret;

	s9p_dp_g1_init(priv);
	s9p_dp_set_fb(priv, state);

	/* DECON0's TE_QACTIVE_PLL_ON is set (checked at probe): not written */
	s9p_rmw(d2, DECON_CLOCK_CONTROL_0, DECON_CC_CG_QACTIVE_MASK, 0);
	writel(DECON_SRAM1_3_SHARE, d2 + DECON_SRAM_SHARE_ENABLE);
	s9p_rmw(d2, DECON_GLOBAL_CONTROL, DECON_GC_CMD_MODE, 0);
	writel(size, d2 + DECON_BLENDER_BG_IMAGE_SIZE_0);
	writel(size, d2 + DECON_SCALED_SIZE_CONTROL_0);
	s9p_rmw(d2, DECON_HW_SW_TRIG_CONTROL, DECON_HW_TRIG_EN, DECON_HW_TRIG_EN);
	s9p_rmw(d2, DECON_OUTFIFO_DATA_ORDER, DECON_OUTFIFO_SWAP_MASK, 0);	/* RGB for DP */
	s9p_rmw(d2, DECON_DATA_PATH_CONTROL_2, GENMASK(25, 24) | GENMASK(7, 0),
		DECON2_NOCOMP_OUTFIFO0_DPIF);
	writel(size, d2 + DECON_OUTFIFO_SIZE_CONTROL_0);
	s9p_rmw(d2, DECON_OUTFIFO_TH_CONTROL_0, 0x7, 0x5);
	s9p_rmw(d2, DECON_GLOBAL_CONTROL, DECON_GC_TEN_BPC | DECON_GC_EN_F, 0);	/* 8 bpc */
	writel(DECON_FRAME_DONE_INT_PEND | DECON_FRAME_START_INT_PEND | DECON_EXTRA_INT_PEND,
	       d2 + DECON_INTERRUPT_PENDING);
	writel(DECON_EXTRA_RES_CONFLICT | DECON_EXTRA_TIME_OUT, d2 + DECON_EXTRA_INTERRUPT_PENDING);
	writel(DECON_FRAME_START_INT_EN | DECON_INT_EN, d2 + DECON_INTERRUPT_ENABLE);
	priv->dp_saved_270 = readl(d0 + DECON_DP_CONNECTION_CONTROL);
	s9p_rmw(d0, DECON_DP_CONNECTION_CONTROL, DECON_SEL_DP0_MASK, 2);

	/* window 4: full screen, the panel window's blend */
	writel(priv->dp_win_ctl0, d0 + DECON_WIN_CONTROL_0(DP_WIN));
	writel(priv->dp_win_ctl1, d0 + DECON_WIN_CONTROL_1(DP_WIN));
	writel(0, d0 + WIN_START_POSITION(DP_WIN));
	writel(((mode->vdisplay - 1) << 16) | (mode->hdisplay - 1), d0 + WIN_END_POSITION(DP_WIN));
	writel(0, d0 + DECON_WIN_START_TIME(DP_WIN));
	s9p_rmw(d2, DECON_DATA_PATH_CONTROL_1, DECON_WIN_CHMAP_MASK(DP_WIN),
		DECON_WIN_CHMAP(DP_WIN, DP_CHMAP_G1));
	s9p_rmw(d2, DECON_DATA_PATH_CONTROL_0, DECON_WIN_EN(DP_WIN) | DECON_WIN_MAPCOLOR_EN(DP_WIN),
		DECON_WIN_EN(DP_WIN));

	/* the DP side has already put the LH channel on */
	s9p_rmw(d2, DECON_GLOBAL_CONTROL, DECON_GC_EN | DECON_GC_EN_F, DECON_GC_EN | DECON_GC_EN_F);
	writel(DECON_SHADOW_REQ_GLOBAL | DECON_SHADOW_REQ_WIN(DP_WIN),
	       d2 + DECON_SHADOW_REG_UPDATE_REQ);
	ret = readl_poll_timeout(d2 + DECON_GLOBAL_CONTROL, v, v & DECON_GC_RUN_STATUS, 10, 20000);
	if (ret)
		drm_err(&priv->drm, "DECON2 did not start (%08x)\n", v);
	return ret;
}

/* stock decon_reg_stop() for DP: instant off, then the soft reset */
static void s9p_dp_decon2_stop(struct s9p_decon *priv)
{
	void __iomem *d2 = priv->decon2;
	u32 v;

	writel(0, d2 + DECON_INTERRUPT_ENABLE);
	s9p_rmw(d2, DECON_DATA_PATH_CONTROL_0, DECON_WIN_EN(DP_WIN), 0);
	s9p_rmw(d2, DECON_GLOBAL_CONTROL, DECON_GC_EN | DECON_GC_EN_F, 0);
	writel(DECON_SHADOW_REQ_GLOBAL | DECON_SHADOW_REQ_WIN(DP_WIN),
	       d2 + DECON_SHADOW_REG_UPDATE_REQ);
	if (readl_poll_timeout(d2 + DECON_GLOBAL_CONTROL, v, !(v & DECON_GC_RUN_STATUS),
			       100, 100000))
		drm_err(&priv->drm, "DECON2 did not stop (%08x)\n", v);
	s9p_rmw(priv->decon, DECON_DP_CONNECTION_CONTROL, DECON_SEL_DP0_MASK, priv->dp_saved_270);
	s9p_dp_g1_deinit(priv);
	writel(readl(d2 + DECON_GLOBAL_CONTROL) | DECON_GC_SRESET, d2 + DECON_GLOBAL_CONTROL);
	if (readl_poll_timeout(d2 + DECON_GLOBAL_CONTROL, v, !(v & DECON_GC_SRESET), 10, 20000))
		drm_err(&priv->drm, "DECON2 reset did not clear (%08x)\n", v);
	writel(DECON_FRAME_DONE_INT_PEND | DECON_FRAME_START_INT_PEND | DECON_EXTRA_INT_PEND,
	       d2 + DECON_INTERRUPT_PENDING);
}

static int s9p_dp_check(struct drm_simple_display_pipe *pipe,
			struct drm_plane_state *plane_state,
			struct drm_crtc_state *crtc_state)
{
	struct drm_framebuffer *fb = plane_state->fb;
	int ret;

	ret = drm_atomic_helper_check_plane_state(plane_state, crtc_state,
						  DRM_PLANE_NO_SCALING, DRM_PLANE_NO_SCALING,
						  false, false);
	if (ret || !fb || !plane_state->visible)
		return ret;

	/* a full-screen window; IDMA's stride, height and offset fields */
	if (drm_rect_width(&plane_state->dst) != crtc_state->mode.hdisplay ||
	    drm_rect_height(&plane_state->dst) != crtc_state->mode.vdisplay ||
	    fb->pitches[0] % 4 || fb->pitches[0] / 4 > 0xffff || fb->height > 0x3fff ||
	    (plane_state->src.x1 >> 16) > 0x1fff || (plane_state->src.y1 >> 16) > 0x1fff)
		return -EINVAL;
	return 0;
}

/* under event_lock: hand back the held flip event */
static void s9p_dp_complete_event(struct s9p_decon *priv)
{
	struct drm_crtc *crtc = &priv->dp_pipe.crtc;

	drm_crtc_send_vblank_event(crtc, priv->dp_event);
	drm_crtc_vblank_put(crtc);
	priv->dp_event = NULL;
}

/*
 * The flip is done when DECON2 has taken the shadow registers, not at the
 * next frame start: a client told at the frame start that saw an update
 * written just after a latch would draw into the buffer still scanned out.
 */
static void s9p_dp_send_event(struct s9p_decon *priv, struct drm_crtc *crtc, bool armed)
{
	struct drm_pending_vblank_event *event = crtc->state->event;
	unsigned long flags;

	if (!event)
		return;
	crtc->state->event = NULL;
	spin_lock_irqsave(&crtc->dev->event_lock, flags);
	if (armed && !priv->dp_event && drm_crtc_vblank_get(crtc) == 0)
		priv->dp_event = event;
	else
		drm_crtc_send_vblank_event(crtc, event);
	spin_unlock_irqrestore(&crtc->dev->event_lock, flags);
}

/* dp_lock held: the DP stream and its LH channel first, then DECON2 (downstream's order) */
static int s9p_dp_start(struct s9p_decon *priv, const struct drm_display_mode *mode,
			struct drm_plane_state *plane_state)
{
	int ret;

	ret = s9dp_stream_on(priv->dp_bridge, mode);
	if (ret)
		return ret;
	ret = s9p_dp_decon2_start(priv, mode, plane_state);
	if (ret) {
		s9p_dp_decon2_stop(priv);
		s9dp_stream_off(priv->dp_bridge);
		return ret;
	}
	priv->dp_running = true;
	return 0;
}

/* dp_lock held: vblank off, the held flip handed back, DECON2 and the link stopped */
static void s9p_dp_stop(struct s9p_decon *priv)
{
	unsigned long flags;

	drm_crtc_vblank_off(&priv->dp_pipe.crtc);
	spin_lock_irqsave(&priv->drm.event_lock, flags);
	if (priv->dp_event)
		s9p_dp_complete_event(priv);
	spin_unlock_irqrestore(&priv->drm.event_lock, flags);
	if (!priv->dp_running)
		return;
	s9p_dp_decon2_stop(priv);
	s9dp_stream_off(priv->dp_bridge);
	priv->dp_running = false;
}

static void s9p_dp_enable(struct drm_simple_display_pipe *pipe,
			  struct drm_crtc_state *crtc_state,
			  struct drm_plane_state *plane_state)
{
	struct s9p_decon *priv = dp_pipe_to_priv(pipe);
	const struct drm_display_mode *mode = &crtc_state->adjusted_mode;

	guard(mutex)(&priv->dp_lock);
	if (!priv->dp_bridge || !plane_state->fb || s9p_dp_start(priv, mode, plane_state))
		return;
	drm_info(&priv->drm, "DisplayPort: %s@%d\n", mode->name, drm_mode_vrefresh(mode));
	drm_crtc_vblank_on(&pipe->crtc);
}

static void s9p_dp_disable(struct drm_simple_display_pipe *pipe)
{
	struct s9p_decon *priv = dp_pipe_to_priv(pipe);

	guard(mutex)(&priv->dp_lock);
	s9p_dp_stop(priv);
}

static void s9p_dp_update(struct drm_simple_display_pipe *pipe,
			  struct drm_plane_state *old_state)
{
	struct s9p_decon *priv = dp_pipe_to_priv(pipe);
	struct drm_plane_state *state = pipe->plane.state;
	u32 val;

	guard(mutex)(&priv->dp_lock);
	if (priv->dp_running && state->fb && state->visible) {
		if (readl_poll_timeout(priv->decon2 + DECON_SHADOW_REG_UPDATE_REQ, val,
				       !val, 100, 50000))
			drm_warn_once(&priv->drm, "DECON2 shadow update stuck: 0x%08x\n", val);
		s9p_dp_set_fb(priv, state);
		writel(DECON_SHADOW_REQ_GLOBAL | DECON_SHADOW_REQ_WIN(DP_WIN),
		       priv->decon2 + DECON_SHADOW_REG_UPDATE_REQ);
	}
	s9p_dp_send_event(priv, &pipe->crtc, priv->dp_running);
}

static int s9p_dp_enable_vblank(struct drm_simple_display_pipe *pipe)
{
	return 0;	/* the frame start is on whenever DECON2 runs */
}

static void s9p_dp_disable_vblank(struct drm_simple_display_pipe *pipe)
{
}

static const struct drm_simple_display_pipe_funcs s9p_dp_pipe_funcs = {
	.check = s9p_dp_check,
	.update = s9p_dp_update,
	.enable = s9p_dp_enable,
	.disable = s9p_dp_disable,
	.enable_vblank = s9p_dp_enable_vblank,
	.disable_vblank = s9p_dp_disable_vblank,
};

static irqreturn_t s9p_dp_irq(int irq, void *data)
{
	struct s9p_decon *priv = data;
	u32 pend = readl(priv->decon2 + DECON_INTERRUPT_PENDING) &
		   (DECON_FRAME_START_INT_PEND | DECON_FRAME_DONE_INT_PEND | DECON_EXTRA_INT_PEND);
	u32 ext;

	if (!pend)
		return IRQ_NONE;
	writel(pend, priv->decon2 + DECON_INTERRUPT_PENDING);
	if (!(pend & DECON_FRAME_START_INT_PEND))
		return IRQ_HANDLED;
	ext = readl(priv->decon2 + DECON_EXTRA_INTERRUPT_PENDING) &
	      (DECON_EXTRA_RES_CONFLICT | DECON_EXTRA_TIME_OUT);
	if (ext) {
		writel(ext, priv->decon2 + DECON_EXTRA_INTERRUPT_PENDING);
		dev_warn_ratelimited(priv->drm.dev, "DECON2:%s%s\n",
				     ext & DECON_EXTRA_RES_CONFLICT ? " resource conflict" : "",
				     ext & DECON_EXTRA_TIME_OUT ? " time-out" : "");
	}
	drm_crtc_handle_vblank(&priv->dp_pipe.crtc);
	spin_lock(&priv->drm.event_lock);
	if (priv->dp_event && !(readl(priv->decon2 + DECON_SHADOW_REG_UPDATE_REQ) &
				(DECON_SHADOW_REQ_GLOBAL | DECON_SHADOW_REQ_WIN(DP_WIN))))
		s9p_dp_complete_event(priv);
	spin_unlock(&priv->drm.event_lock);
	return IRQ_HANDLED;
}

/*
 * s9p-dp has bound: the bridge and its connector join the DP pipe, once.
 * Until then the encoder has no connector, so no commit can reach it.
 */
static void s9p_dp_attach_work(struct work_struct *work)
{
	struct s9p_decon *priv = container_of(work, struct s9p_decon, dp_attach_work);
	struct drm_device *drm = &priv->drm;
	struct drm_encoder *encoder = &priv->dp_pipe.encoder;
	struct drm_connector *connector;
	struct drm_bridge *bridge;
	int ret;

	if (READ_ONCE(priv->dp_bridge))
		return;
	bridge = of_drm_find_and_get_bridge(priv->dp_np);
	if (!bridge)
		return;

	mutex_lock(&drm->mode_config.mutex);
	ret = drm_bridge_attach(encoder, bridge, NULL, DRM_BRIDGE_ATTACH_NO_CONNECTOR);
	if (ret)
		goto err;
	connector = drm_bridge_connector_init(drm, encoder);
	if (IS_ERR(connector)) {
		ret = PTR_ERR(connector);
		goto err;
	}
	ret = drm_connector_attach_encoder(connector, encoder);
	if (ret)
		goto err;
	if (connector->funcs->reset)
		connector->funcs->reset(connector);
	WRITE_ONCE(priv->dp_bridge, bridge);
	mutex_unlock(&drm->mode_config.mutex);

	ret = drm_connector_register(connector);
	if (ret)
		drm_warn(drm, "DisplayPort connector not registered: %d\n", ret);
	if (connector->helper_private && connector->helper_private->enable_hpd)
		connector->helper_private->enable_hpd(connector);
	drm_info(drm, "DisplayPort: %s on DECON2\n", connector->name);
	drm_kms_helper_hotplug_event(drm);
	return;

err:
	mutex_unlock(&drm->mode_config.mutex);
	drm_err(drm, "DisplayPort bridge not attached: %d\n", ret);
	drm_bridge_put(bridge);
}

static int s9p_dp_bus_event(struct notifier_block *nb, unsigned long action, void *data)
{
	struct s9p_decon *priv = container_of(nb, struct s9p_decon, dp_bus_nb);
	struct device *dev = data;

	if (action == BUS_NOTIFY_BOUND_DRIVER && dev->of_node == priv->dp_np)
		schedule_work(&priv->dp_attach_work);
	return NOTIFY_DONE;
}

static void s9p_dp_cleanup(void *data)
{
	struct s9p_decon *priv = data;

	bus_unregister_notifier(&platform_bus_type, &priv->dp_bus_nb);
	cancel_work_sync(&priv->dp_attach_work);
	of_node_put(priv->dp_np);
}

/* the DP pipe, if the DP controller is in the DT and DECON2's blocks are open */
static int s9p_dp_init(struct s9p_decon *priv, struct platform_device *pdev)
{
	struct drm_device *drm = &priv->drm;
	struct device *dev = &pdev->dev;
	struct device_node *np;
	struct resource *res;
	u32 v;
	int irq, ret;

	np = of_find_compatible_node(NULL, NULL, "samsung,exynos9810-dp");
	if (!np || !of_device_is_available(np)) {
		of_node_put(np);
		return 0;
	}
	of_node_put(np);	/* found again below, once the pipe is there */
	res = platform_get_resource(pdev, IORESOURCE_MEM, 2);
	irq = platform_get_irq_optional(pdev, 3);
	if (!res || irq < 0) {
		dev_info(dev, "DisplayPort: no DECON2 region or interrupt in the DT\n");
		return 0;
	}
	if (priv->chan == DP_DMA_CHAN) {
		dev_warn(dev, "DisplayPort: the panel scans out on G1\n");
		return 0;
	}
	if (s9p_dp_check_gates(dev))
		return 0;
	v = readl(priv->decon + DECON_CLOCK_CONTROL_0);
	if (!(v & DECON_CC_TE_QACTIVE_PLL_ON)) {
		dev_warn(dev, "DisplayPort: DECON0 CLOCK_CONTROL_0 %08x\n", v);
		return 0;
	}
	v = readl(priv->decon + DECON_DATA_PATH_CONTROL_0);
	if (v & (DECON_WIN_EN(DP_WIN) | DECON_WIN_MAPCOLOR_EN(DP_WIN))) {
		dev_warn(dev, "DisplayPort: window %d is DECON0's (%08x)\n", DP_WIN, v);
		return 0;
	}
	/* window 4 blends as the panel's window does (read once) */
	priv->dp_win_ctl0 = readl(priv->decon + DECON_WIN_CONTROL_0(priv->win)) & ~DECON_WIN_SRESET;
	priv->dp_win_ctl1 = readl(priv->decon + DECON_WIN_CONTROL_1(priv->win));

	priv->decon2 = devm_ioremap_resource(dev, res);
	if (IS_ERR(priv->decon2))
		return PTR_ERR(priv->decon2);
	priv->dp_dpp = devm_ioremap(dev, DPP_G1_PHYS, 0x1000);
	if (!priv->dp_dpp)
		return -ENOMEM;
	priv->dp_dma = s9p_chan_regs(priv, DP_DMA_CHAN);
	v = readl(priv->decon2 + DECON_GLOBAL_CONTROL);
	if (v & (DECON_GC_RUN_STATUS | DECON_GC_EN | DECON_GC_EN_F)) {
		dev_warn(dev, "DisplayPort: DECON2 already running (%08x)\n", v);
		return 0;
	}

	ret = devm_mutex_init(dev, &priv->dp_lock);
	if (ret)
		return ret;
	ret = drm_simple_display_pipe_init(drm, &priv->dp_pipe, &s9p_dp_pipe_funcs,
					   s9p_dp_formats, ARRAY_SIZE(s9p_dp_formats),
					   NULL, NULL);
	if (ret)
		return ret;
	ret = devm_request_irq(dev, irq, s9p_dp_irq, 0, "s9p-decon-dp", priv);
	if (ret)
		return ret;

	priv->dp_np = of_find_compatible_node(NULL, NULL, "samsung,exynos9810-dp");
	INIT_WORK(&priv->dp_attach_work, s9p_dp_attach_work);
	priv->dp_bus_nb.notifier_call = s9p_dp_bus_event;
	ret = devm_add_action_or_reset(dev, s9p_dp_cleanup, priv);
	if (ret)
		return ret;
	priv->dp_pipe_ok = true;
	return 0;
}

/* after drm_dev_register(): s9p-dp binding from now on, or bound already */
static void s9p_dp_start_attach(struct s9p_decon *priv)
{
	int ret;

	if (!priv->dp_pipe_ok)
		return;
	ret = bus_register_notifier(&platform_bus_type, &priv->dp_bus_nb);
	if (ret)
		drm_warn(&priv->drm, "DisplayPort: no bus notifier (%d), only a bound bridge\n", ret);
	schedule_work(&priv->dp_attach_work);
}
#else
static int s9p_dp_init(struct s9p_decon *priv, struct platform_device *pdev)
{
	return 0;
}

static void s9p_dp_start_attach(struct s9p_decon *priv)
{
}
#endif

/* ------------------------------------------------------------- drm device */

/*
 * drm_atomic_helper_commit_tail() with flip_done in place of its
 * drm_atomic_helper_wait_for_vblanks(). That wait expects a frame start after
 * every commit, which a command-mode panel only gives when a flip triggers
 * one: the last commit of a burst sat out the whole 100 ms and warned "vblank
 * wait timed out". What the wait is for, that no plane still scans out a
 * framebuffer about to be cleaned up, holds here once a flip has latched,
 * and the flip's event is sent then (s9p_decon_pipe_update()).
 *
 * A commit that changes the CRTC but not its plane never reaches the flip,
 * so an event it carries is sent here, once everything is enabled. A new
 * GAMMA_LUT on the panel's CRTC is night light's, handed on first
 * (s9p_night_commit()).
 */
static void s9p_atomic_commit_tail(struct drm_atomic_commit *state)
{
	struct drm_device *drm = state->dev;
	struct drm_crtc_state *crtc_state;
	struct drm_crtc *crtc;
	int i;

	s9p_night_commit(to_s9p_decon(drm), state);
	drm_atomic_helper_commit_modeset_disables(drm, state);
	drm_atomic_helper_commit_planes(drm, state, 0);
	drm_atomic_helper_commit_modeset_enables(drm, state);
	drm_atomic_helper_fake_vblank(state);
	for_each_new_crtc_in_state(state, crtc, crtc_state, i)
		s9p_crtc_send_event_now(crtc, crtc_state);
	drm_atomic_helper_commit_hw_done(state);
	drm_atomic_helper_wait_for_flip_done(drm, state);
	drm_atomic_helper_cleanup_planes(drm, state);
}

static const struct drm_mode_config_helper_funcs s9p_mode_config_helpers = {
	.atomic_commit_tail = s9p_atomic_commit_tail,
};

static const struct drm_mode_config_funcs s9p_mode_funcs = {
	.fb_create = drm_gem_fb_create,
	.atomic_check = drm_atomic_helper_check,
	.atomic_commit = drm_atomic_helper_commit,
};

DEFINE_DRM_GEM_FOPS(s9p_fops);

/*
 * starlte (12-24): DECON scans out physically contiguous memory below 4 GB
 * only. A buffer exported by another DRM device -- Panfrost's shmem objects,
 * scattered over all of RAM since the GPU no longer allocates below 4 GB --
 * never qualifies, and mapping one for this 32-bit device only fills the
 * swiotlb ("swiotlb buffer is full", several times a second while mutter
 * tries a fullscreen client for direct scanout) before
 * drm_gem_dma_prime_import_sg_table() refuses it for being scattered. Refuse
 * it before the mapping. Our own buffers (Mesa's kmsro allocates scanout
 * buffers as dumb buffers here) and dma-heap buffers take the usual path.
 * Panfrost exports under its own name, the DRM helpers' exporters as "drm".
 */
static struct drm_gem_object *s9p_gem_prime_import(struct drm_device *dev,
						   struct dma_buf *dma_buf)
{
	if (!drm_gem_is_prime_exported_dma_buf(dev, dma_buf) && dma_buf->exp_name &&
	    (!strcmp(dma_buf->exp_name, "drm") ||
	     !strcmp(dma_buf->exp_name, "panfrost")))
		return ERR_PTR(-EOPNOTSUPP);
	return drm_gem_prime_import(dev, dma_buf);
}

static const struct drm_driver s9p_drm_driver = {
	.driver_features = DRIVER_GEM | DRIVER_MODESET | DRIVER_ATOMIC,
	DRM_GEM_DMA_DRIVER_OPS,
	.gem_prime_import = s9p_gem_prime_import,
	.fbdev_probe = drm_fbdev_dma_driver_fbdev_probe,
	.fops = &s9p_fops,
	.name = DRIVER_NAME,
	.desc = "Galaxy S9 DECON scanout",
	.major = 1,
	.minor = 1,
};

/* ---------------------------------------------------------------- probe */

static void s9p_black_frame_free(void *data)
{
	struct s9p_decon *priv = data;

	dma_free_wc(priv->drm.dev, PANEL_W * PANEL_H * 4,
		    priv->black_cpu, priv->black_dma);
}

static int s9p_decon_probe(struct platform_device *pdev)
{
	struct s9p_decon *priv;
	struct drm_device *drm;
	u32 win_en, win_chmap, base, src, img;
	int ret, i, nirq = 0;

	priv = devm_drm_dev_alloc(&pdev->dev, &s9p_drm_driver,
				  struct s9p_decon, drm);
	if (IS_ERR(priv))
		return PTR_ERR(priv);
	drm = &priv->drm;
	platform_set_drvdata(pdev, priv);
	INIT_DELAYED_WORK(&priv->flip_event_late, s9p_flip_event_late_work);
	ret = devm_mutex_init(&pdev->dev, &priv->cmd_lock);
	if (ret)
		return ret;
	priv->night_want = S9P_NIGHT_OFF;
	priv->night_applied = S9P_NIGHT_OFF;
	INIT_WORK(&priv->night_work, s9p_night_work);
	/* after the mutex, so that the item is gone before cmd_lock is */
	ret = devm_add_action_or_reset(&pdev->dev, s9p_night_cancel, priv);
	if (ret)
		return ret;

	priv->decon = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(priv->decon))
		return PTR_ERR(priv->decon);
	priv->dpp = devm_platform_ioremap_resource(pdev, 1);
	if (IS_ERR(priv->dpp))
		return PTR_ERR(priv->dpp);

	/*
	 * Identify the live window by geometry -- NEVER by reading DPP
	 * registers of arbitrary windows here: a clock-gated channel bus-
	 * aborts on read and wedges the SoC silently (measured). The sboot
	 * scanout window is the enabled fullscreen one.
	 */
	win_en = readl_relaxed(priv->decon + DECON_DATA_PATH_CONTROL_0);
	win_chmap = readl_relaxed(priv->decon + DECON_DATA_PATH_CONTROL_1);
	priv->inherited_path0 = win_en;
	priv->inherited_path1 = win_chmap;
	priv->inherited_trig_ctrl =
		readl_relaxed(priv->decon + DECON_HW_SW_TRIG_CONTROL);

	priv->win = DECON_MAX_WIN;
	for (i = 0; i < DECON_MAX_WIN; i++) {
		u32 start, end;

		if (!(win_en & DECON_WIN_EN(i)))
			continue;
		start = readl_relaxed(priv->decon + WIN_START_POSITION(i));
		end = readl_relaxed(priv->decon + WIN_END_POSITION(i));
		dev_info(&pdev->dev,
			 "window %u: enabled, chmap %u, start %08x end %08x\n",
			 i, (win_chmap >> (4 * i)) & 0x7, start, end);
		if (start == 0 && end == ((PANEL_H - 1) << 16 | (PANEL_W - 1))) {
			priv->win = i;
			priv->chan = (win_chmap >> (4 * i)) & 0x7;
		}
	}

	/*
	 * The channel comes from live evidence, not from the CHMAP nibble:
	 * CHMAP is a DMA type (G0..VGF1), and sboot wired the window to
	 * channel 0 (stock DT default_idma = <0x0>), whose shadow bank holds
	 * the scanout address 0xcc000000. Candidate channels are 0 and the
	 * CHMAP-derived one -- both are proven readable in a fresh boot
	 * (channel 0 is the active fetch, channel 5 was read throughout
	 * earlier probes without a bus wedge). Anything else is not touched;
	 * no blind scans: a read into a really clock-gated channel wedges
	 * the SoC and arm64 does not fix external aborts via the exception
	 * table.
	 */
	if (priv->win == DECON_MAX_WIN) {
		dev_err(&pdev->dev,
			"no fullscreen DECON window (path0=%08x path1=%08x)\n",
			win_en, win_chmap);
		return -ENODEV;
	}

	{
		static const unsigned int candidates[] = { 0 };
		unsigned int chmap_chan = (win_chmap >> (4 * priv->win)) & 0x7;
		bool found = false;
		unsigned int ci, ch;

		for (ci = 0; ci < ARRAY_SIZE(candidates) && !found; ci++) {
			ch = candidates[ci];
			if (readl_relaxed(s9p_chan_regs(priv, ch) +
					  IDMA_SHD_BANK + IDMA_IN_BASE_ADDR_Y)
			    == S9P_SBOOT_FB_BASE) {
				priv->chan = ch;
				found = true;
			}
		}
		if (!found && chmap_chan < DECON_MAX_WIN &&
		    readl_relaxed(s9p_chan_regs(priv, chmap_chan) +
				  IDMA_SHD_BANK + IDMA_IN_BASE_ADDR_Y)
		    == S9P_SBOOT_FB_BASE) {
			priv->chan = chmap_chan;
			found = true;
		}
		if (!found) {
			dev_err(&pdev->dev,
				"no fetch channel carries the sboot framebuffer (chmap_chan=%u)\n",
				chmap_chan);
			return -ENODEV;
		}
	}

	/*
	 * Identification evidence. Both banks should carry the sboot
	 * configuration; log it once so a mismatch is visible in the log.
	 */
	base = readl_relaxed(s9p_chan_regs(priv, priv->chan) +
			     IDMA_SHD_BANK + IDMA_IN_BASE_ADDR_Y);
	src = readl_relaxed(s9p_chan_regs(priv, priv->chan) + IDMA_SRC_SIZE);
	img = readl_relaxed(s9p_chan_regs(priv, priv->chan) + IDMA_IMG_SIZE);
	dev_info(&pdev->dev,
		 "inherited channel %u: shadow_base=%08x normal_base=%08x src_size=%08x img_size=%08x con=%08x\n",
		 priv->chan, base,
		 readl_relaxed(s9p_chan_regs(priv, priv->chan) +
			       IDMA_IN_BASE_ADDR_Y), src, img,
		 readl_relaxed(s9p_chan_regs(priv, priv->chan) + IDMA_IN_CON));

	/*
	 * Stock DT: psr_mode=2 (MIPI command mode), trig_mode=0 (hardware
	 * trigger, TE-driven), dsi_mode=0 (single DSI). In command mode a
	 * frame only transfers after the trigger is unmasked and TE fires.
	 */
	priv->command_mode = true;
	priv->hw_trigger = true;
	priv->width = PANEL_W;
	priv->height = PANEL_H;
	priv->fetch_w = src & 0x3fff;
	priv->dsu = S9P_DSU_WQHD;

	/* Enable only our observation interrupt, read-modify-write. */
	s9p_frame_start_irq_set(priv, false);
	for (i = 0; i < 3; i++) {
		int irq = platform_get_irq(pdev, i);

		if (irq < 0)
			continue;
		ret = devm_request_irq(&pdev->dev, irq, s9p_decon_irq, 0,
				       "s9p-decon", priv);
		if (ret == 0) {
			if (nirq == 0)
				priv->irq_frame_start = irq;
			nirq++;
		} else {
			dev_warn(&pdev->dev, "irq %d: %d\n", i, ret);
		}
	}
	dev_info(&pdev->dev,
		 "take over win=%u ch=%u trig=%08x, %d irq(s), command-mode\n",
		 priv->win, priv->chan, priv->inherited_trig_ctrl, nirq);

	/*
	 * Take the display away from simpledrm. The /chosen framebuffer node
	 * stays enabled so the early boot is identical to the bootfb builds
	 * that are proven on this device; this evicts the generic driver
	 * (and with it the phantom second KMS device mutter would otherwise
	 * drive as a second monitor). fbcon moves over to this driver's fbdev.
	 */
	/*
	 * One black frame, allocated once from CMA. Writing black into the
	 * client's own buffer instead would corrupt what it hands back on
	 * the next flip.
	 */
	priv->dsim = devm_ioremap(&pdev->dev, DSIM_PHYS, 0x100);
	if (priv->chan == 0)
		priv->dpp_ch0 = devm_ioremap(&pdev->dev, DPP0_PHYS, 0x100);

	priv->black_cpu = dma_alloc_wc(&pdev->dev, PANEL_W * PANEL_H * 4,
				       &priv->black_dma, GFP_KERNEL);
	if (priv->black_cpu) {
		memset(priv->black_cpu, 0, PANEL_W * PANEL_H * 4);
		ret = devm_add_action_or_reset(&pdev->dev, s9p_black_frame_free, priv);
		if (ret)
			return ret;
	} else {
		dev_warn(&pdev->dev, "no black frame: display-off keeps the last image\n");
	}

	aperture_remove_conflicting_devices(S9P_SBOOT_FB_BASE,
					    PANEL_W * PANEL_H * 4, DRIVER_NAME);

	if (s9p_fhd && s9p_panel_dcs && s9p_dsu_from_sboot(priv)) {
		guard(mutex)(&priv->cmd_lock);
		ret = s9p_set_dsu_config(priv, S9P_DSU_FHD);
		if (!ret) {
			dev_info(&pdev->dev, "FHD+: 1080x2220, scaled up by the panel\n");
		} else {
			dev_err(&pdev->dev, "FHD+ failed (%d): back to 1440x2960\n", ret);
			ret = s9p_set_dsu_config(priv, S9P_DSU_WQHD);
			if (ret)
				dev_err(&pdev->dev, "1440x2960 failed too (%d)\n", ret);
		}
	}

	drm_mode_config_init(drm);
	drm->mode_config.min_width = priv->width;
	drm->mode_config.max_width = priv->width;
	drm->mode_config.min_height = priv->height;
	drm->mode_config.max_height = priv->height;
	drm->mode_config.funcs = &s9p_mode_funcs;
	drm->mode_config.helper_private = &s9p_mode_config_helpers;

	ret = drm_connector_init(drm, &priv->connector, &s9p_conn_funcs,
				 DRM_MODE_CONNECTOR_DSI);
	if (ret)
		goto err_config;
	drm_connector_helper_add(&priv->connector, &s9p_conn_help);

	ret = drm_simple_display_pipe_init(drm, &priv->pipe, &s9p_pipe_funcs,
					   s9p_formats,
					   ARRAY_SIZE(s9p_formats), NULL,
					   &priv->connector);
	if (ret)
		goto err_config;
	/*
	 * Night light's GAMMA_LUT, for the panel's mDNIe (s9p_night_*): only
	 * with DSIM0 to send it. No legacy gamma size, so that neither the
	 * legacy gamma ioctl nor fbdev's colour map sets it, and no CTM, which
	 * mutter uses only without a GAMMA_LUT.
	 */
	if (priv->dsim)
		drm_crtc_enable_color_mgmt(&priv->pipe.crtc, 0, false,
					   S9P_GAMMA_LUT_SIZE);

	/* the second output; the panel works without it */
	ret = s9p_dp_init(priv, pdev);
	if (ret)
		drm_warn(drm, "no DisplayPort output: %d\n", ret);
	if (priv->dp_pipe_ok) {
		/* the panel's pipe keeps to its own size; the DP's goes to 4096x2160 */
		drm->mode_config.min_width = 640;
		drm->mode_config.min_height = 480;
		drm->mode_config.max_width = max(priv->width, 4096u);
		drm->mode_config.max_height = max(priv->height, 2160u);
	}

	drm_mode_config_reset(drm);
	ret = drm_vblank_init(drm, drm->mode_config.num_crtc);
	if (ret)
		goto err_config;
	if (priv->dp_pipe_ok)
		drm_crtc_vblank_reset(&priv->dp_pipe.crtc);	/* DECON2 starts off */

	ret = drm_dev_register(drm, 0);
	if (ret)
		goto err_config;
	s9p_dp_start_attach(priv);

	s9p_panel_bl_probe(priv, &pdev->dev);
	s9p_alpm_host_add(priv, &pdev->dev);
	drm_client_setup_with_fourcc(drm, s9p_formats[0]);
	drm_info(drm, "DECON scanout %ux%u on window %u\n",
		 priv->width, priv->height, priv->win);
	return 0;

err_config:
	drm_mode_config_cleanup(drm);
	return ret;
}

static const struct of_device_id s9p_decon_of_match[] = {
	{ .compatible = "samsung,exynos9810-decon" },
	{ },
};
MODULE_DEVICE_TABLE(of, s9p_decon_of_match);

/* --------------------------------------------------------- system sleep */

/*
 * Stock never makes the SYS_SLEEP call with DECON running. Its blank and
 * doze-suspend paths (_decon_disable) stop DECON first (decon_reg_stop: the
 * trigger disabled, a per-frame off, the wait for RUN_STATUS to drop), stop
 * the DPPs, and runtime PM then powers the DPU domain off. This driver keeps
 * the bootloader's pipeline running, and in command mode it leaves the
 * hardware trigger unmasked after a flip (and after a panel command, also
 * on the blanking path), so DECON fetches and sends a whole frame at every
 * TE edge, 60 times a second. A frame in flight when cpu0 makes the call
 * hangs the firmware: in the real root's sleep hangs of 12-26, DECON's
 * frame-start and frame-done lines had latched pending after the
 * interrupts were masked, every time.
 *
 * So, as late as a device can: the last flip's shadow update latched, the
 * trigger masked (stock's DECON_TRIG_DISABLE), the frame in flight finished
 * (GLOBAL_CONTROL's IDLE_STATUS), the fetch channel and its DPP idle
 * (stock's dpp_reg_wait_idle_status: IDMA_ENABLE's and DPP_ENABLE's
 * OP_STATUS), DECON's interrupts off and their pending bits cleared. A flip
 * that is still in flight after this leaves the trigger alone (sleeping).
 * The panel keeps the last frame in its own memory; resume puts the trigger
 * and the interrupts back as they were, and the next TE edge sends the same
 * buffer again.
 */
#define S9P_OP_STATUS			BIT(2)	/* IDMA_ENABLE, DPP_ENABLE */
#define S9P_SLEEP_IDLE_TIMEOUT_US	20000

static int s9p_decon_suspend_noirq(struct device *dev)
{
	struct s9p_decon *priv = dev_get_drvdata(dev);
	void __iomem *ch = s9p_chan_regs(priv, priv->chan);
	u32 gc, dma, dpp = 0, pend, v;
	int idle, dma_idle, dpp_idle = 0;

	if (priv->dp_running)
		dev_warn(dev, "system sleep: the DisplayPort output is still running\n");

	mutex_lock(&priv->cmd_lock);
	priv->sleep_trig_ctrl = readl_relaxed(priv->decon + DECON_HW_SW_TRIG_CONTROL);
	priv->sleep_int_en = readl_relaxed(priv->decon + DECON_INTERRUPT_ENABLE);
	pend = readl_relaxed(priv->decon + DECON_INTERRUPT_PENDING);

	/* the shadow wait, the trigger masked and the wait for IDLE_STATUS */
	s9p_cmd_window_open(priv);
	priv->sleeping = true;
	idle = readl_poll_timeout(priv->decon + DECON_GLOBAL_CONTROL, gc,
				  gc & DECON_GLOBAL_IDLE_STATUS, 10,
				  S9P_SLEEP_IDLE_TIMEOUT_US);
	dma_idle = readl_poll_timeout(ch + IDMA_ENABLE, dma,
				      !(dma & S9P_OP_STATUS), 10,
				      S9P_SLEEP_IDLE_TIMEOUT_US);
	if (priv->dpp_ch0 && priv->chan == 0)
		dpp_idle = readl_poll_timeout(priv->dpp_ch0 + DPP_ENABLE, dpp,
					      !(dpp & S9P_OP_STATUS), 10,
					      S9P_SLEEP_IDLE_TIMEOUT_US);

	v = priv->sleep_int_en & ~(DECON_INT_EN | DECON_FRAME_START_INT_EN);
	writel_relaxed(v, priv->decon + DECON_INTERRUPT_ENABLE);
	writel_relaxed(readl_relaxed(priv->decon + DECON_EXTRA_INTERRUPT_PENDING),
		       priv->decon + DECON_EXTRA_INTERRUPT_PENDING);
	writel_relaxed(DECON_FRAME_START_INT_PEND | DECON_FRAME_DONE_INT_PEND |
		       DECON_EXTRA_INT_PEND,
		       priv->decon + DECON_INTERRUPT_PENDING);
	mutex_unlock(&priv->cmd_lock);

	if (idle || dma_idle || dpp_idle)
		dev_warn(dev, "system sleep: DECON not at rest: GLOBAL_CONTROL %08x, IDMA %08x, DPP %08x\n",
			 gc, dma, dpp);
	dev_info(dev, "system sleep: DECON at rest: trigger %08x -> %08x, interrupts %08x -> %08x, pending was %08x, GLOBAL_CONTROL %08x, IDMA %08x, DPP %08x\n",
		 priv->sleep_trig_ctrl,
		 readl_relaxed(priv->decon + DECON_HW_SW_TRIG_CONTROL),
		 priv->sleep_int_en,
		 readl_relaxed(priv->decon + DECON_INTERRUPT_ENABLE),
		 pend, gc, dma, dpp);
	return 0;
}

static int s9p_decon_resume_noirq(struct device *dev)
{
	struct s9p_decon *priv = dev_get_drvdata(dev);

	mutex_lock(&priv->cmd_lock);
	writel_relaxed(DECON_FRAME_START_INT_PEND | DECON_FRAME_DONE_INT_PEND |
		       DECON_EXTRA_INT_PEND,
		       priv->decon + DECON_INTERRUPT_PENDING);
	writel_relaxed(priv->sleep_int_en, priv->decon + DECON_INTERRUPT_ENABLE);
	writel_relaxed(priv->sleep_trig_ctrl,
		       priv->decon + DECON_HW_SW_TRIG_CONTROL);
	priv->sleeping = false;
	mutex_unlock(&priv->cmd_lock);
	dev_info(dev, "system sleep: DECON back: trigger %08x, interrupts %08x\n",
		 readl_relaxed(priv->decon + DECON_HW_SW_TRIG_CONTROL),
		 readl_relaxed(priv->decon + DECON_INTERRUPT_ENABLE));
	return 0;
}

static const struct dev_pm_ops s9p_decon_pm_ops = {
	NOIRQ_SYSTEM_SLEEP_PM_OPS(s9p_decon_suspend_noirq,
				  s9p_decon_resume_noirq)
};

static struct platform_driver s9p_decon_driver = {
	.probe = s9p_decon_probe,
	.driver = {
		.name = "s9p-decon",
		.of_match_table = s9p_decon_of_match,
		.pm = pm_sleep_ptr(&s9p_decon_pm_ops),
		.suppress_bind_attrs = true,
	},
};
/* after simpledrm (a device_initcall) has bound, so the eviction above
 * finds it and it cannot come back afterwards */
static int __init s9p_decon_init(void)
{
	/* the DSI driver first, so that it binds the device the probe makes */
	if (mipi_dsi_driver_register(&s9p_alpm_dsi_driver))
		pr_warn("s9p-decon: no driver for the panel's DSI device: no low power mode\n");
	return platform_driver_register(&s9p_decon_driver);
}
late_initcall(s9p_decon_init);

MODULE_DESCRIPTION("Galaxy S9 DECON scanout (bootloader display takeover)");
MODULE_LICENSE("GPL v2");
