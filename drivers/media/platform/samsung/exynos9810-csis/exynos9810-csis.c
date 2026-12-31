// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung Exynos9810 MIPI CSI-2 receiver (CSIS v5.1) with its VC DMA
 *
 * Captures the raw Bayer stream of a sensor straight to memory, without
 * the camera ISP (whose image processing is proprietary firmware). Each
 * CSIS instance is one platform device with one video capture node;
 * virtual channel 0 only. Register layout and programming sequence
 * follow Samsung's GPL fimc-is2 driver (fimc-is-hw-csi-v5_1.c,
 * fimc-is-device-csi_v4.c).
 *
 * Pipeline: sensor (source pad) -> CSIS video node.
 *
 * Galaxy S9 (starlte): the rear camera is on CSIS0, whose D-PHY (M4S4) is
 * shared with the panel's DSIM0, and the front camera on CSIS1, whose D-PHY
 * is the M0S4S2 type (slave S0). That PHY has its own power isolation in
 * the PMU (stock dphy_m0s4s2_csis1: isolation 0x730, SYSREG_ISPPRE reset
 * bit 2) and its slave registers sit 0x1400 lower than the M4S4's
 * (csi_phy_regs[] of fimc-is-hw-csi-v5_1.h).
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/slab.h>
#include <linux/workqueue.h>

#include <asm/barrier.h>

#include <media/media-device.h>
#include <media/mipi-csi2.h>
#include <media/v4l2-async.h>
#include <media/v4l2-common.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mc.h>
#include <media/v4l2-subdev.h>
#include <media/videobuf2-dma-contig.h>

#define CSIS_DRV_NAME		"exynos9810-csis"

/*
 * Bring-up aid: the media device driver name reported to user space.
 * libcamera's simple pipeline matches media devices by driver name, so
 * until it knows this driver, e.g. mc_driver_name=qcom-camss (a receiver
 * it runs with the software ISP) lets an unpatched libcamera use it.
 */
static char *mc_driver_name;
module_param(mc_driver_name, charp, 0444);
MODULE_PARM_DESC(mc_driver_name, "media device driver name override");

/*
 * Bring-up aid: override the shared DMA SRAM split and CSIS-to-SRAM
 * matrix (COMMON_DMA_SRAM_SPLIT / COMMON_DMA_MATRIX) for experiments.
 */
static uint cdma_split;
module_param(cdma_split, uint, 0644);
MODULE_PARM_DESC(cdma_split, "COMMON_DMA_SRAM_SPLIT value (SRAM1_0 entries << 16 | SRAM0_0 entries), 0: the streaming receiver's own");
static uint dvfs_settle_ms = 10;
module_param(dvfs_settle_ms, uint, 0644);
MODULE_PARM_DESC(dvfs_settle_ms, "wait after the streaming DVFS request before the receiver starts");
/*
 * Bring-up aid: the common DMA's test pattern generator feeds the DMA
 * instead of the CSIS (stock csi_hw_s_dma_common_pattern()). The sensor is
 * neither powered nor started and the D-PHY stays in reset, so this proves
 * the DMA and buffer path alone. tpg_bus_mhz is the ISPPRE bus clock the
 * frame timing is computed from (25 MHz at the cam DVFS floor).
 */
static bool tpg;
module_param(tpg, bool, 0644);
MODULE_PARM_DESC(tpg, "stream the common DMA's test pattern instead of the sensor");
static uint tpg_fps = 5;
module_param(tpg_fps, uint, 0644);
MODULE_PARM_DESC(tpg_fps, "test pattern frame rate");
static uint tpg_bus_mhz = 25;
module_param(tpg_bus_mhz, uint, 0644);
MODULE_PARM_DESC(tpg_bus_mhz, "ISPPRE bus clock in MHz for the test pattern timing");
static bool cdma_init = true;
module_param(cdma_init, bool, 0444);
MODULE_PARM_DESC(cdma_init, "reset and set up the common DMA at probe");
static int cdma_matrix = -1;
module_param(cdma_matrix, int, 0644);
MODULE_PARM_DESC(cdma_matrix, "COMMON_DMA_MATRIX value (0, 2, 5, 14, 16, 17, 22, 23), -1: the streaming receiver on SRAM0");

/* CSIS core */
#define CSIS_VERSION		0x0000
#define CSIS_CMN_CTRL		0x0004
#define  CMN_CTRL_PHY_SEL		BIT(21)
#define  CMN_CTRL_QCHANNEL_EN		BIT(20)
#define  CMN_CTRL_UPDATE_SHADOW		GENMASK(19, 16)
#define  CMN_CTRL_INTERLEAVE_MODE	GENMASK(11, 10)
#define  CMN_CTRL_INTERLEAVE_VC_ONLY	2
#define  CMN_CTRL_INTERLEAVE_VC_DT	3
#define  CMN_CTRL_LANE_NUMBER		GENMASK(9, 8)
#define  CMN_CTRL_SW_RESET		BIT(1)
#define  CMN_CTRL_CSI_EN		BIT(0)
#define CSIS_INT_MSK0		0x0010
#define CSIS_INT_SRC0		0x0014
#define  INT0_FRAMESTART(vc)		BIT(24 + (vc))
#define  INT0_FRAMEEND(vc)		BIT(20 + (vc))
#define  INT0_ERR_SOT_HS(vc)		BIT(16 + (vc))
#define  INT0_ERR_LOST_FS(vc)		BIT(12 + (vc))
#define  INT0_ERR_LOST_FE(vc)		BIT(8 + (vc))
#define  INT0_ERR_OVER			BIT(4)
#define  INT0_ERR_WRONG_CFG		BIT(3)
#define  INT0_ERR_ECC			BIT(2)
#define  INT0_ERR_CRC			BIT(1)
#define  INT0_ERR_ID			BIT(0)
#define  INT0_ERRORS			0x000fff1f
#define CSIS_INT_MSK1		0x0018
#define CSIS_INT_SRC1		0x001c
#define  INT1_ERRORS			0x0000fff0
#define CSIS_ISP_CONFIG(vc)	(0x0040 + 0x10 * (vc))
#define  ISP_CONFIG_PIXEL_MODE		GENMASK(13, 12)
#define  ISP_CONFIG_PIXEL_MODE_DUAL	1
#define  ISP_CONFIG_DATAFORMAT		GENMASK(7, 2)
#define  ISP_CONFIG_VC			GENMASK(1, 0)
#define CSIS_ISP_RESOL(vc)	(0x0044 + 0x10 * (vc))
#define CSIS_FRM_CNT(vc)	(0x0100 + 4 * (vc))
#define CSIS_PHY_STATUS		0x0700
#define CSIS_PHY_CMN_CTRL	0x0704
#define  PHY_CMN_ENABLE_DAT		GENMASK(4, 1)
#define  PHY_CMN_ENABLE_CLK		BIT(0)

/* receiver errors in one frame before the error interrupts are masked */
#define CSIS_ERR_BURST		64

/* VC DMA, one register window per virtual channel */
#define DMA_CTRL		0x00
#define  DMA_CTRL_UPDT_FRAMEPTR		GENMASK(4, 2)
#define  DMA_CTRL_UPDT_PTR_EN		BIT(1)
#define  DMA_CTRL_ENABLE		BIT(0)	/* "DMA_N_DISABLE" in the GPL code */
#define DMA_FMT			0x04
#define  DMA_FMT_DIM_1D			BIT(5)
#define  DMA_FMT_PACKET_MODE		BIT(4)
#define  DMA_FMT_PACK12			BIT(3)	/* 12-bit containers, else 16-bit */
#define  DMA_FMT_DATAFORMAT		GENMASK(1, 0)
#define DMA_ADDR(n)		(0x10 + 4 * (n))
#define DMA_NR_ADDR		8
#define DMA_ACT_CTRL		0x30
#define DMA_RESOL		0x40

/* VC DMA common window */
#define DMA_DATA_CTRL		0x00
#define DMA_INT_MASK		0x04
#define DMA_INT_SRC		0x08
#define  DMA_INT_OTF_OVERLAP(vc)	BIT(20 + (vc))
#define  DMA_INT_ABORT_DONE		BIT(16)
#define  DMA_INT_ERROR			BIT(12)
#define  DMA_INT_FRM_END(vc)		BIT(8 + (vc))
#define  DMA_INT_FRM_START(vc)		BIT(4 + (vc))
#define DMA_CMN_CTRL		0x14
#define  DMA_CMN_CTRL_ABORT_REQ		BIT(0)
#define DMA_ERR_CODE		0x18
#define DMA_OTF_FORMAT		0x1c

/* CSIS common DMA (shared by all instances) */
#define CDMA_ARB_PRI		0x00
#define CDMA_CTRL		0x08
#define  CDMA_CTRL_IP_PROCESSING	BIT(1)
#define  CDMA_CTRL_SW_RESET		BIT(0)
#define CDMA_SRAM_SPLIT		0x0c
#define  CDMA_SRAM_ENTRIES		640	/* 16 bytes each, per bank */
#define CDMA_MATRIX		0x10
#define CDMA_TP_ENABLE		0x20
#define  CDMA_TP_EN			BIT(31)
#define  CDMA_TP_PPC_DUAL		BIT(30)
#define  CDMA_TP_VBLANK			GENMASK(29, 0)
#define CDMA_TP_CTRL		0x24
#define  CDMA_TP_VTOHBLANK		GENMASK(23, 16)
#define  CDMA_TP_HBLANK			GENMASK(15, 8)
#define  CDMA_TP_HTOVBLANK		GENMASK(7, 0)
#define CDMA_TP_RESOL		0x28
#define  CDMA_TP_VSIZE			GENMASK(29, 16)
#define  CDMA_TP_HSIZE			GENMASK(13, 0)

/*
 * D-PHY slave, M4S4 offsets; the M0S4S2_S0 of CSIS1 has the same registers
 * at csis_soc_data.phy_shift below (the bias block is common)
 */
#define PHY_BIAS_CTRL(n)	(0x0400 + 4 * (n))
#define PHY_ACTRL_SC_06		0x2418
#define PHY_DCTRL_SC_02		0x2484
#define PHY_ACTRL_SD_08(l)	(0x283c + 0x400 * (l))
#define PHY_DCTRL_SD_05(l)	(0x28ac + 0x400 * (l))
#define PHY_DCTRL_SD_06(l)	(0x28b0 + 0x400 * (l))
#define PHY_DCTRL_SD_13(l)	(0x28e0 + 0x400 * (l))

/* SYSREG_ISPPRE: D-PHY reset (1 = out of reset) */
#define SYSREG_PHY_RESET	0x500

#define CSIS_MIN_SIZE		64
/* a line has to fit the 10 KiB SRAM bank of the DMA, at 2 bytes a pixel */
#define CSIS_MAX_WIDTH		(CDMA_SRAM_ENTRIES * 16 / 2)
#define CSIS_MAX_HEIGHT		8192

/*
 * A level of the ACPM "cam" DVFS domain (its fvmap "rate" in kHz, which is
 * a level name, not a frequency) and the ISPPRE bus clock it sets.
 */
struct csis_cam_level {
	unsigned long khz;
	unsigned long bus_hz;
};

struct csis_soc_data {
	/* streaming levels, lowest first; cam_off when nothing streams */
	const struct csis_cam_level *cam_levels;
	unsigned int n_cam_levels;
	unsigned long cam_off;
	/* CSIS instances: register base of the first, stride */
	phys_addr_t csis0_base;
	u32 csis_stride;
	/* COMMON_DMA_MATRIX value putting CSIS<n>'s DMA on a part of SRAM0 */
	u8 matrix_sram0[4];
	/* COMMON_DMA_SRAM_SPLIT that gives that part the lines, its entries */
	u32 sram_split[4];
	u16 sram_entries[4];
	/* D-PHY slave registers of CSIS<n> below the M4S4 layout's */
	u16 phy_shift[4];
};

/*
 * Matrix values from the GPL driver (csi_hw_s_dma_common()):
 *       CSIS0    CSIS1    CSIS2    CSIS3
 *  0 :  SRAM0_0  SRAM0_1  SRAM1_0  SRAM1_1
 * 14 :  SRAM1_0  SRAM0_1  SRAM0_0  SRAM1_1
 * 17 :  SRAM1_0  SRAM1_1  SRAM0_1  SRAM0_0
 * The GPL table gives CSIS1 "SRAM0_0" at matrix 0, but each row uses all
 * four parts: with SRAM0 split 640/0 CSIS1's DMA failed every frame
 * (DMA_ERROR, code 0), with 320/320 it wrote exact frames (Galaxy S9 front
 * camera, 2026-12-24). SRAM0 is 640 entries of 16 bytes; the SRAM0 split
 * gives SRAM0_0 its entries and SRAM0_1 the rest.
 */
/*
 * Exynos 9810 "cam" levels from the APM's fvmap (read on a Galaxy S9): only
 * CLKCMU_ISPPRE_BUS (CMU_TOP 0x1094 mux, 0x1890 div) of its members feeds
 * the CSIS and its DMA. 590000 (the boot level) leaves it at SHARED2/2/16
 * = 25 MHz at 581.25 mV; 600000 gives SHARED4/2/2 = 166.6 MHz at the same
 * voltage and changes nothing else; 610000 gives SHARED4/2 = 333 MHz at
 * 612.5 mV. The intcam domain only drives ISPLP/ISPHQ, which nothing here
 * uses.
 */
static const struct csis_cam_level exynos9810_cam_levels[] = {
	{ 600000, 166562500 },
	{ 610000, 333125000 },
	/*
	 * stock's level for every rear scenario (rear_*_cam = <0x9c400>):
	 * ISPPRE from PLL_SHARED1_DIV4 undivided, read on a Galaxy S9
	 */
	{ 640000, 466375000 },
};

static const struct csis_soc_data exynos9810_csis_data = {
	.cam_levels = exynos9810_cam_levels,
	.n_cam_levels = ARRAY_SIZE(exynos9810_cam_levels),
	.cam_off = 590000,
	.csis0_base = 0x16230000,
	.csis_stride = 0x10000,
	.matrix_sram0 = { 0, 0, 14, 17 },
	/*
	 * SRAM0_0 whole (10 KiB) for CSIS0/2/3; CSIS1 gets SRAM0_1 at stock's
	 * 320/320 split (5 KiB: packed lines up to 4096 pixels), the only one
	 * measured on it.
	 */
	.sram_split = { 640 << 16 | 640, 640 << 16 | 320,
			640 << 16 | 640, 640 << 16 | 640 },
	.sram_entries = { 640, 320, 640, 640 },
	/* M4S4_TOP, M0S4S2_S0, M4S4_MODULE, M0S4S2_S2 (stock: as M4S4) */
	.phy_shift = { 0, 0x1400, 0, 0 },
};

/* the receiver whose DMA has the line buffer, while it streams */
static DEFINE_MUTEX(csis_sram_lock);
static struct csis_device *csis_sram_owner;

struct csis_format {
	u32 code;
	u32 fourcc;
	u8 dt;
	u8 bpp;		/* bits per pixel on the bus */
	bool packed;	/* DMA packet mode: the CSI-2 payload as received */
};

/*
 * The VC DMA in legacy storage mode stores each RAW10 pixel LSB-aligned
 * in a 16-bit little endian word (DMA_FMT PACK12 clear, the stock
 * SBGGR16 path; Samsung's FIMC-LITE driver in mainline exposes the same
 * mode as V4L2_PIX_FMT_SGRBG10), each line padded to 16 bytes. With
 * PACK12 set it would use 12-bit little endian containers (2 pixels in
 * 3 bytes), a layout V4L2 and libcamera have no format for.
 */
static const struct csis_format csis_formats[] = {
	{ MEDIA_BUS_FMT_SBGGR10_1X10, V4L2_PIX_FMT_SBGGR10, MIPI_CSI2_DT_RAW10, 10 },
	{ MEDIA_BUS_FMT_SGBRG10_1X10, V4L2_PIX_FMT_SGBRG10, MIPI_CSI2_DT_RAW10, 10 },
	{ MEDIA_BUS_FMT_SGRBG10_1X10, V4L2_PIX_FMT_SGRBG10, MIPI_CSI2_DT_RAW10, 10 },
	{ MEDIA_BUS_FMT_SRGGB10_1X10, V4L2_PIX_FMT_SRGGB10, MIPI_CSI2_DT_RAW10, 10 },
	/*
	 * DMA packet storage mode stores the CSI-2 payload bytes unchanged:
	 * MIPI RAW10 packed, 4 pixels in 5 bytes (stride to be confirmed).
	 */
	{ MEDIA_BUS_FMT_SBGGR10_1X10, V4L2_PIX_FMT_SBGGR10P, MIPI_CSI2_DT_RAW10, 10, true },
	{ MEDIA_BUS_FMT_SGBRG10_1X10, V4L2_PIX_FMT_SGBRG10P, MIPI_CSI2_DT_RAW10, 10, true },
	{ MEDIA_BUS_FMT_SGRBG10_1X10, V4L2_PIX_FMT_SGRBG10P, MIPI_CSI2_DT_RAW10, 10, true },
	{ MEDIA_BUS_FMT_SRGGB10_1X10, V4L2_PIX_FMT_SRGGB10P, MIPI_CSI2_DT_RAW10, 10, true },
};

struct csis_buffer {
	struct vb2_v4l2_buffer vb;
	struct list_head list;
	dma_addr_t addr;
	void *vaddr;			/* CPU view, for the focus samples */
};

/*
 * Contrast autofocus for a sensor with a focus lens (the rear S5K3L6 and
 * its DW9808). libcamera's simple pipeline never drives a lens, so the
 * receiver does: when userspace dequeues a frame (buf_finish, process
 * context, the buffer already synced for the CPU by vb2) it samples a
 * central window, and a work item scans the lens and holds the sharpest
 * position, rescanning when the scene changes. Whoever else sets the lens
 * position wins: autofocus then stays off until the next stream.
 */
enum csis_af_state {
	CSIS_AF_OFF,
	CSIS_AF_COARSE,
	CSIS_AF_FINE,
	CSIS_AF_LOCKED,
};

struct csis_af {
	struct v4l2_ctrl *lens;		/* the lens subdev's FOCUS_ABSOLUTE */
	s32 min, max;
	enum csis_af_state state;
	struct work_struct work;
	struct mutex lock;		/* the state machine */

	/* buf_finish and the work item, under csis->slock */
	u32 want_seq;			/* first frame worth a sample */
	u32 seq;			/* frame of the last sample */
	u64 sharp, base;		/* last sample */
	bool sample;			/* a sample waits for the work */

	/* cost of the sampling, for the af_status attribute */
	u32 samples;
	u32 last_ns, max_ns;
	u64 total_ns;
	u64 last_m;			/* last measure, scaled by 2^16 */

	s32 pos, best_pos, park;
	u64 best, worst;		/* measures scaled by 2^16 */
	s32 scan_lo, scan_hi, step;
	unsigned int below;
	u64 locked, locked_base;
	bool have_ref;			/* locked/locked_base are set */
	unsigned int low, since_lock;
};

struct csis_device {
	struct device *dev;
	void __iomem *regs;
	void __iomem *phy;
	void __iomem *vcdma;
	void __iomem *dmacmn;
	void __iomem *cdma;
	struct regmap *sysreg;
	u32 phy_reset_bit;
	bool phy_bias;
	u32 phy_shift;
	struct regmap *pmu;		/* D-PHY power isolation, or NULL */
	u32 phy_iso;
	struct clk *dvfs_cam;
	unsigned int index;		/* CSIS<n> */
	u8 emb_dt;			/* the sensor's other data type on VC0, 0: none */
	bool tpg;			/* this stream comes from the test pattern */
	const struct csis_soc_data *soc;
	u8 matrix;			/* COMMON_DMA_MATRIX for this receiver */
	u32 sram_split;			/* COMMON_DMA_SRAM_SPLIT for this receiver */
	unsigned int sram_bytes;	/* its line buffer */

	struct media_device mdev;
	struct v4l2_device v4l2_dev;
	struct video_device vdev;
	struct media_pad vpad;
	struct vb2_queue queue;
	struct mutex lock;		/* serialises the video node */

	struct v4l2_async_notifier notifier;
	struct v4l2_subdev *sensor;
	u16 sensor_pad;
	struct v4l2_mbus_config_mipi_csi2 bus;

	struct v4l2_pix_format pix;
	const struct csis_format *fmt;

	spinlock_t slock;		/* protects the buffer state below */
	struct list_head queued;
	struct csis_buffer *active;	/* being written */
	struct csis_buffer *next;	/* programmed, latched at frame start */
	void *scratch;			/* frames with no queued buffer */
	dma_addr_t scratch_addr;
	size_t scratch_size;
	u32 sequence;

	/* per stream, reported when it stops */
	u32 cnt_fs;			/* receiver frame starts */
	u32 cnt_dma_fs;			/* DMA frame starts */
	u32 err_csis;
	u32 err_burst;			/* receiver errors since the last frame start */
	u32 err_dma;
	u32 last_err0, last_err1;
	u32 dma_err_src;		/* error bits of DMA_INT_SRC, ORed */
	u32 dma_err_code;		/* DMA_ERR_CODE at the last error */
	u32 dma_first[3];		/* the first error: DMA_INT_SRC, DMA_ERR_CODE, DMA_ACT_CTRL */

	struct csis_af af;
};

static inline struct csis_buffer *to_csis_buffer(struct vb2_v4l2_buffer *vb)
{
	return container_of(vb, struct csis_buffer, vb);
}

static void csis_rmw(void __iomem *base, u32 off, u32 mask, u32 val)
{
	writel((readl(base + off) & ~mask) | (val & mask), base + off);
}

/*
 * Only MIPI-packed RAW10 by default: libcamera's GPU debayer (SoftISP with
 * EGL) takes 8-bit and CSI-2 packed Bayer only. With 16-bit words the
 * SoftISP falls back to debayering on the CPU, which the A55 cores do at a
 * few frames per second, and the lines are 8/5 the size.
 */
static bool unpacked16;
module_param(unpacked16, bool, 0444);
MODULE_PARM_DESC(unpacked16, "also offer RAW10 in 16-bit words");

/*
 * Off by default: in the user's hands it hunted visibly (2026-10-24); the
 * lens then stays at its driver's start position (the module's pan focus).
 */
static bool af;
module_param(af, bool, 0644);
MODULE_PARM_DESC(af, "contrast autofocus for a sensor with a focus lens (default off: fixed pan focus)");

static uint af_coarse = 96;
module_param(af_coarse, uint, 0644);
MODULE_PARM_DESC(af_coarse, "autofocus coarse scan step (lens units)");

static uint af_fine = 24;
module_param(af_fine, uint, 0644);
MODULE_PARM_DESC(af_fine, "autofocus fine scan step (lens units)");

static uint af_park = 600;
module_param(af_park, uint, 0644);
MODULE_PARM_DESC(af_park, "lens position with nothing to focus on (mid distance)");

static bool csis_format_usable(const struct csis_format *fmt)
{
	return fmt->packed || unpacked16;
}

static const struct csis_format *csis_default_format(void)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(csis_formats); i++)
		if (csis_format_usable(&csis_formats[i]))
			return &csis_formats[i];
	return &csis_formats[0];
}

static const struct csis_format *csis_find_code(u32 code)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(csis_formats); i++)
		if (csis_formats[i].code == code &&
		    csis_format_usable(&csis_formats[i]))
			return &csis_formats[i];
	return NULL;
}

static const struct csis_format *csis_find_fourcc(u32 fourcc)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(csis_formats); i++)
		if (csis_formats[i].fourcc == fourcc &&
		    csis_format_usable(&csis_formats[i]))
			return &csis_formats[i];
	return NULL;
}

/* -----------------------------------------------------------------------------
 * Hardware
 */

/*
 * HS settle in byte clocks, fitted to Samsung's 10 nm LPP table
 * (fimc-is-hw-settle-10nm-lpp.h): 49 per Gbps below 1.5 Gbps per lane
 * (HS mode select, e.g. 1196 Mbps -> 59), and from 7 at 1.5 Gbps up by 6
 * per Gbps with skew calibration above it.
 */
static u32 csis_settle(u32 mbps)
{
	if (mbps >= 1500)
		return 7 + (mbps - 1500) * 6 / 1000;
	return DIV_ROUND_CLOSEST(mbps * 49, 1000);
}

static void csis_phy_config(struct csis_device *csis, u32 mbps)
{
	unsigned int lanes = csis->bus.num_data_lanes, l;
	bool slow = mbps < 1500;
	u32 settle = csis_settle(mbps);
	u32 dly = mbps >= 3000 ? 1 : mbps >= 2000 ? 2 : 3;

	void __iomem *sl = csis->phy - csis->phy_shift;

	if (csis->phy_bias) {
		writel(0x10, csis->phy + PHY_BIAS_CTRL(1));
		writel(0x05, csis->phy + PHY_BIAS_CTRL(3));
		writel(0x68, csis->phy + PHY_BIAS_CTRL(5));
		writel(0x6c, csis->phy + PHY_BIAS_CTRL(6));
	}
	writel(0x02, sl + PHY_ACTRL_SC_06);
	csis_rmw(sl, PHY_DCTRL_SC_02, 0xff, 1);	/* CLKSETTLECTL */

	for (l = 0; l < lanes; l++) {
		csis_rmw(sl, PHY_DCTRL_SD_13(l), BIT(0), slow ? 0 : BIT(0));
		csis_rmw(sl, PHY_ACTRL_SD_08(l), GENMASK(6, 5),
			 slow ? 0 : dly << 5);
		csis_rmw(sl, PHY_DCTRL_SD_05(l), BIT(2), slow ? BIT(2) : 0);
		csis_rmw(sl, PHY_DCTRL_SD_06(l), 0xff, settle);
	}

	dev_dbg(csis->dev, "D-PHY %u lanes, %u Mbps, settle %u\n", lanes, mbps,
		settle);
}

/*
 * A D-PHY with its own isolation (stock __set_phy_alone()): isolation
 * bypassed before the reset is released, enabled again after the reset.
 * CSIS0's isolation belongs to the panel's DSIM0 and is never touched.
 */
static void csis_phy_reset(struct csis_device *csis, bool release)
{
	if (release && csis->pmu)
		regmap_update_bits(csis->pmu, csis->phy_iso, BIT(0), BIT(0));
	regmap_update_bits(csis->sysreg, SYSREG_PHY_RESET,
			   BIT(csis->phy_reset_bit),
			   release ? BIT(csis->phy_reset_bit) : 0);
	if (!release && csis->pmu)
		regmap_update_bits(csis->pmu, csis->phy_iso, BIT(0), 0);
}

static int csis_sw_reset(struct csis_device *csis)
{
	u32 val;
	int ret;

	csis_rmw(csis->regs, CSIS_CMN_CTRL, CMN_CTRL_SW_RESET, CMN_CTRL_SW_RESET);
	ret = readl_poll_timeout(csis->regs + CSIS_CMN_CTRL, val,
				 !(val & CMN_CTRL_SW_RESET), 10, 1000);
	if (ret)
		dev_err(csis->dev, "software reset timed out\n");
	return ret;
}

static void csis_dma_set_addr(struct csis_device *csis, dma_addr_t addr)
{
	unsigned int i;

	/*
	 * All eight frame slots get the same address: if the frame pointer
	 * advances on its own (late interrupt), the DMA never writes to a
	 * stale address (same workaround as csi_hw_s_dma_addr()).
	 */
	for (i = 0; i < DMA_NR_ADDR; i++)
		writel(lower_32_bits(addr), csis->vcdma + DMA_ADDR(i));
}

static void csis_cdma_setup(struct csis_device *csis)
{
	csis_rmw(csis->cdma, CDMA_ARB_PRI, 0xf, 1 << 2 | 2);
	csis_rmw(csis->cdma, CDMA_CTRL, CDMA_CTRL_IP_PROCESSING,
		 CDMA_CTRL_IP_PROCESSING);
	writel(cdma_split ?: csis->sram_split, csis->cdma + CDMA_SRAM_SPLIT);
	writel(cdma_matrix >= 0 ? cdma_matrix : csis->matrix,
	       csis->cdma + CDMA_MATRIX);
}

/*
 * The first stream after the common DMA is set up loses every frame
 * (DMA_OTF_OVERLAP), later ones work: set the line buffer up at probe,
 * after a reset of the block, so that no stream starts on the reset split.
 */
static void csis_cdma_init(struct csis_device *csis)
{
	csis_rmw(csis->cdma, CDMA_CTRL, CDMA_CTRL_SW_RESET, CDMA_CTRL_SW_RESET);
	udelay(10);
	csis_rmw(csis->cdma, CDMA_CTRL, CDMA_CTRL_SW_RESET, 0);
	csis_cdma_setup(csis);
}

/*
 * Stop the VC DMA for good. Turning DMA_CTRL off only takes effect at the
 * next frame start; a stream stopped in the middle of a frame left the DMA
 * busy, and the next stream on it got DMA_OTF_OVERLAP on every frame
 * without one DMA start (SM-T570, camt6, 2026-10-23). Cancel it as the
 * stock driver does a failed DMA, and wait until it is idle.
 */
static int csis_dma_abort(struct csis_device *csis)
{
	u32 act;
	int ret;

	writel(0, csis->vcdma + DMA_CTRL);
	writel(DMA_CMN_CTRL_ABORT_REQ, csis->dmacmn + DMA_CMN_CTRL);
	ret = readl_poll_timeout(csis->vcdma + DMA_ACT_CTRL, act,
				 !(act & DMA_CTRL_ENABLE), 100, 40000);
	writel(0, csis->dmacmn + DMA_CMN_CTRL);
	writel(DMA_INT_ABORT_DONE, csis->dmacmn + DMA_INT_SRC);
	if (ret)
		dev_warn(csis->dev, "VC DMA still active after abort (%08x)\n",
			 act);
	return ret;
}

/* the stock test pattern timing: hblank 8, v-to-h 16, h-to-v 2 clocks */
static void csis_tpg(struct csis_device *csis, bool on)
{
	u32 w = csis->pix.width, h = csis->pix.height;
	u64 clocks = div_u64((u64)tpg_bus_mhz * 1000000 * 2, max(tpg_fps, 1U));
	u64 active = (u64)(w + 8) * h + 16 + 2;
	u32 vblank;

	if (!on) {
		writel(0, csis->cdma + CDMA_TP_ENABLE);
		return;
	}
	/* stock falls back to 100 us of blanking when the rate cannot be met */
	vblank = clocks > active ? min_t(u64, clocks - active, CDMA_TP_VBLANK) :
				   tpg_bus_mhz * 100;
	writel(FIELD_PREP(CDMA_TP_VTOHBLANK, 16) | FIELD_PREP(CDMA_TP_HBLANK, 8) |
	       FIELD_PREP(CDMA_TP_HTOVBLANK, 2), csis->cdma + CDMA_TP_CTRL);
	writel(FIELD_PREP(CDMA_TP_VSIZE, h) | FIELD_PREP(CDMA_TP_HSIZE, w),
	       csis->cdma + CDMA_TP_RESOL);
	writel(CDMA_TP_PPC_DUAL | FIELD_PREP(CDMA_TP_VBLANK, vblank),
	       csis->cdma + CDMA_TP_ENABLE);
	writel(CDMA_TP_EN | CDMA_TP_PPC_DUAL | FIELD_PREP(CDMA_TP_VBLANK, vblank),
	       csis->cdma + CDMA_TP_ENABLE);
	dev_info(csis->dev, "test pattern %ux%u, vblank %u clocks at %u MHz\n",
		 w, h, vblank, tpg_bus_mhz);
}

static void csis_hw_start(struct csis_device *csis)
{
	u32 w = csis->pix.width, h = csis->pix.height;
	u32 val;

	/* lanes, one VC per stream */
	val = readl(csis->regs + CSIS_CMN_CTRL);
	val &= ~(CMN_CTRL_LANE_NUMBER | CMN_CTRL_INTERLEAVE_MODE);
	val |= FIELD_PREP(CMN_CTRL_LANE_NUMBER, csis->bus.num_data_lanes - 1);
	val |= FIELD_PREP(CMN_CTRL_INTERLEAVE_MODE, csis->emb_dt ?
			  CMN_CTRL_INTERLEAVE_VC_DT : CMN_CTRL_INTERLEAVE_VC_ONLY);
	writel(val, csis->regs + CSIS_CMN_CTRL);
	csis_rmw(csis->regs, CSIS_PHY_CMN_CTRL, PHY_CMN_ENABLE_DAT,
		 FIELD_PREP(PHY_CMN_ENABLE_DAT,
			    GENMASK(csis->bus.num_data_lanes - 1, 0)));

	writel(FIELD_PREP(ISP_CONFIG_PIXEL_MODE, ISP_CONFIG_PIXEL_MODE_DUAL) |
	       FIELD_PREP(ISP_CONFIG_DATAFORMAT, csis->fmt->dt) |
	       FIELD_PREP(ISP_CONFIG_VC, 0), csis->regs + CSIS_ISP_CONFIG(0));
	writel(h << 16 | w, csis->regs + CSIS_ISP_RESOL(0));
	/*
	 * A sensor's embedded data lines on VC0 (the S5K3H1's): matched by
	 * VC and data type, they go to channel 2, whose DMA stays off, as in
	 * stock's VC_DT configs; else channel 2 keeps its reset value (VC2,
	 * no data type). In VC-only mode channel 0's DMA would take them as
	 * image lines and fail every frame.
	 */
	writel(csis->emb_dt ? FIELD_PREP(ISP_CONFIG_DATAFORMAT, csis->emb_dt) :
	       FIELD_PREP(ISP_CONFIG_DATAFORMAT, 0x3f) | FIELD_PREP(ISP_CONFIG_VC, 2),
	       csis->regs + CSIS_ISP_CONFIG(2));
	writel(0, csis->regs + CSIS_ISP_RESOL(2));

	/* VC0 DMA: 2D; legacy storage (RAW10 in 16-bit words) or packets */
	writel(csis->fmt->packed ? DMA_FMT_PACKET_MODE :
	       FIELD_PREP(DMA_FMT_DATAFORMAT, 0), csis->vcdma + DMA_FMT);
	writel(w, csis->vcdma + DMA_RESOL);
	writel(0, csis->dmacmn + DMA_OTF_FORMAT);
	writel(0, csis->dmacmn + DMA_DATA_CTRL);	/* input: OTF */

	/*
	 * Common DMA arbitration as the GPL driver sets it. The line buffer:
	 * a line has to fit the SRAM partition of the receiver's DMA, or the
	 * DMA drops every frame (DMA_OTF_OVERLAP, or DMA_ERROR on an empty
	 * part). Measured on the SM-T570 with the split at 640/640: SRAM0_0
	 * holds 5152-byte lines (CSIS2 at 2576 pixels, matrix 14) and
	 * 4128-byte ones (CSIS0, matrix 0), SRAM1_0 not even 4128 bytes
	 * (CSIS0, matrix 14), so how the SRAM1 split counts is not known.
	 * The streaming receiver gets a part of SRAM0 through the matrix and
	 * the split (see exynos9810_csis_data); one receiver streams at a
	 * time.
	 */
	csis_cdma_setup(csis);

	/* interrupts: frame start/end per VC and errors */
	writel(0xffffffff, csis->regs + CSIS_INT_SRC0);
	writel(0xffffffff, csis->regs + CSIS_INT_SRC1);
	writel(0xffffffff, csis->dmacmn + DMA_INT_SRC);
	writel(INT0_ERRORS | INT0_FRAMESTART(0), csis->regs + CSIS_INT_MSK0);
	writel(INT1_ERRORS, csis->regs + CSIS_INT_MSK1);
	writel(DMA_INT_FRM_START(0) | DMA_INT_FRM_END(0) | DMA_INT_ERROR |
	       DMA_INT_OTF_OVERLAP(0), csis->dmacmn + DMA_INT_MASK);

	writel(DMA_CTRL_UPDT_PTR_EN | DMA_CTRL_ENABLE, csis->vcdma + DMA_CTRL);

	/* stock leaves the receiver off when the pattern generator feeds the DMA */
	if (csis->tpg) {
		csis_tpg(csis, true);
		return;
	}

	/* csi_hw_enable() */
	csis_rmw(csis->regs, CSIS_CMN_CTRL, CMN_CTRL_UPDATE_SHADOW,
		 CMN_CTRL_UPDATE_SHADOW);
	csis_rmw(csis->regs, CSIS_CMN_CTRL, CMN_CTRL_PHY_SEL, 0);
	csis_rmw(csis->regs, CSIS_PHY_CMN_CTRL, PHY_CMN_ENABLE_CLK,
		 PHY_CMN_ENABLE_CLK);
	csis_rmw(csis->regs, CSIS_CMN_CTRL, CMN_CTRL_QCHANNEL_EN, 0);
	csis_rmw(csis->regs, CSIS_CMN_CTRL, CMN_CTRL_CSI_EN, CMN_CTRL_CSI_EN);
}

static void csis_hw_stop(struct csis_device *csis)
{
	if (csis->tpg)
		csis_tpg(csis, false);
	writel(0, csis->vcdma + DMA_CTRL);
	writel(0, csis->dmacmn + DMA_INT_MASK);
	writel(0, csis->regs + CSIS_INT_MSK0);
	writel(0, csis->regs + CSIS_INT_MSK1);
	csis_rmw(csis->regs, CSIS_PHY_CMN_CTRL,
		 PHY_CMN_ENABLE_CLK | PHY_CMN_ENABLE_DAT, 0);
	csis_rmw(csis->regs, CSIS_CMN_CTRL, CMN_CTRL_CSI_EN, 0);
	csis_rmw(csis->regs, CSIS_CMN_CTRL, CMN_CTRL_QCHANNEL_EN,
		 CMN_CTRL_QCHANNEL_EN);
}

/* -----------------------------------------------------------------------------
 * Interrupts and buffer rotation
 *
 * The DMA takes the address of a frame when the frame starts. At each
 * frame start the buffer that was programmed becomes the active one and
 * the next queued buffer (or the scratch buffer) is programmed; at frame
 * end the active buffer is complete.
 */

static void csis_program_next(struct csis_device *csis)
{
	struct csis_buffer *buf;

	buf = list_first_entry_or_null(&csis->queued, struct csis_buffer, list);
	if (buf)
		list_del(&buf->list);
	csis->next = buf;
	csis_dma_set_addr(csis, buf ? buf->addr : csis->scratch_addr);
}

/* -----------------------------------------------------------------------------
 * Contrast autofocus
 */

/* rows sampled in the central third of the frame (pairs, Bayer-agnostic) */
#define CSIS_AF_ROWS		24
/* a coarse step this far below the best is past the peak */
#define CSIS_AF_PAST_PEAK(best)	((best) * 85 / 100)
/* best/worst coarse measure up to 1.08 (dark: both 0): nothing to focus on */
#define CSIS_AF_FLAT(best, worst)	((best) * 100 <= (worst) * 108)
/* frames between a lens move and the first sample worth taking */
#define CSIS_AF_SETTLE		2
/* frames between samples while holding */
#define CSIS_AF_HOLD_EVERY	4
/* samples held before a rescan may start */
#define CSIS_AF_HOLD_MIN	15

/* 8-bit value of pixel x of a line: MIPI RAW10 packed or 16-bit words */
static inline unsigned int csis_af_px(const u8 *line, unsigned int x, bool packed)
{
	if (packed)
		return line[x / 4 * 5 + x % 4];
	return ((const u16 *)line)[x] >> 2;
}

/*
 * From buf_finish, for a frame userspace is about to get: the horizontal
 * gradient energy of 2x2-block sums (a luma proxy that ignores the Bayer
 * order) over the central third, and the block sum it was taken over. vb2
 * has synced the buffer for the CPU unless userspace asked it not to.
 */
static void csis_af_sample(struct csis_device *csis, struct csis_buffer *buf,
			   bool sync)
{
	struct csis_af *a = &csis->af;
	const struct v4l2_pix_format *pix = &csis->pix;
	bool packed = csis->fmt && csis->fmt->packed;
	unsigned int x0 = pix->width / 3 & ~1u, x1 = pix->width * 2 / 3 & ~1u;
	unsigned int y0 = pix->height / 3 & ~1u, y1 = pix->height * 2 / 3 & ~1u;
	unsigned int r, x, line_bytes;
	u64 sharp = 0, base = 0;
	unsigned long flags;
	ktime_t t0;
	u32 ns;

	if (!buf->vaddr || x1 <= x0 + 4 || y1 <= y0 + 2 * CSIS_AF_ROWS)
		return;
	t0 = ktime_get();

	line_bytes = packed ? DIV_ROUND_UP(x1 * 5, 4) : x1 * 2;
	for (r = 0; r < CSIS_AF_ROWS; r++) {
		unsigned int y = (y0 + (y1 - y0) * r / CSIS_AF_ROWS) & ~1u;
		size_t off = (size_t)y * pix->bytesperline;
		const u8 *l0 = buf->vaddr + off;
		const u8 *l1 = l0 + pix->bytesperline;
		int prev = -1;

		if (sync)
			dma_sync_single_range_for_cpu(csis->dev, buf->addr, off,
						      pix->bytesperline + line_bytes,
						      DMA_FROM_DEVICE);
		for (x = x0; x < x1; x += 2) {
			int v = csis_af_px(l0, x, packed) + csis_af_px(l0, x + 1, packed) +
				csis_af_px(l1, x, packed) + csis_af_px(l1, x + 1, packed);

			if (prev >= 0)
				sharp += (v - prev) * (v - prev);
			prev = v;
			base += v;
		}
	}

	ns = ktime_to_ns(ktime_sub(ktime_get(), t0));

	spin_lock_irqsave(&csis->slock, flags);
	a->sharp = sharp;
	a->base = base;
	a->seq = buf->vb.sequence;
	a->sample = true;
	a->samples++;
	a->last_ns = ns;
	a->max_ns = max(a->max_ns, ns);
	a->total_ns += ns;
	spin_unlock_irqrestore(&csis->slock, flags);
	schedule_work(&a->work);
}

/* with a->lock held */
static bool csis_af_move(struct csis_device *csis, s32 pos)
{
	struct csis_af *a = &csis->af;
	unsigned long flags;

	/* someone else moved the lens since our last write: theirs wins */
	if (a->state != CSIS_AF_OFF && v4l2_ctrl_g_ctrl(a->lens) != a->pos) {
		dev_info(csis->dev, "af: lens set to %d from elsewhere, autofocus off for this stream\n",
			 v4l2_ctrl_g_ctrl(a->lens));
		a->state = CSIS_AF_OFF;
		return false;
	}
	pos = clamp(pos, a->min, a->max);
	if (v4l2_ctrl_s_ctrl(a->lens, pos)) {
		/* the lens stays where it was (busy, I2C): scan on from there */
		dev_warn_ratelimited(csis->dev, "af: lens move to %d failed\n", pos);
		pos = v4l2_ctrl_g_ctrl(a->lens);
	}
	a->pos = pos;
	spin_lock_irqsave(&csis->slock, flags);
	a->want_seq = csis->sequence + CSIS_AF_SETTLE;
	a->sample = false;
	spin_unlock_irqrestore(&csis->slock, flags);
	return true;
}

/* with a->lock held */
static void csis_af_scan(struct csis_device *csis, s32 lo, s32 hi, s32 step,
			 enum csis_af_state state)
{
	struct csis_af *a = &csis->af;

	a->scan_lo = clamp(lo, a->min, a->max);
	a->scan_hi = clamp(hi, a->min, a->max);
	/* module parameters: keep pos + step from overflowing */
	a->step = clamp(step, 1, max(a->max - a->min, 1));
	a->best = 0;
	a->best_pos = a->scan_lo;
	a->worst = U64_MAX;
	a->below = 0;
	if (csis_af_move(csis, a->scan_lo))
		a->state = state;
}

/* with a->lock held */
static void csis_af_lock(struct csis_device *csis, s32 pos)
{
	struct csis_af *a = &csis->af;

	if (!csis_af_move(csis, pos))
		return;
	a->state = CSIS_AF_LOCKED;
	a->have_ref = false;
	a->low = 0;
	a->since_lock = 0;
}

static void csis_af_work(struct work_struct *work)
{
	struct csis_af *a = container_of(work, struct csis_af, work);
	struct csis_device *csis = container_of(a, struct csis_device, af);
	unsigned long flags;
	u64 sharp, base, m;
	u32 seq;

	spin_lock_irqsave(&csis->slock, flags);
	if (!a->sample) {
		spin_unlock_irqrestore(&csis->slock, flags);
		return;
	}
	a->sample = false;
	sharp = a->sharp;
	base = a->base;
	seq = a->seq;
	spin_unlock_irqrestore(&csis->slock, flags);

	if (!base)
		return;
	m = div64_u64(sharp << 16, base);
	a->last_m = m;

	mutex_lock(&a->lock);
	switch (a->state) {
	case CSIS_AF_OFF:
		break;

	case CSIS_AF_COARSE:
	case CSIS_AF_FINE:
		dev_dbg(csis->dev, "af %s %d: %llu\n",
			a->state == CSIS_AF_COARSE ? "coarse" : "fine", a->pos, m);
		if (m > a->best) {
			a->best = m;
			a->best_pos = a->pos;
			a->below = 0;
		} else if (m < CSIS_AF_PAST_PEAK(a->best)) {
			a->below++;
		}
		a->worst = min(a->worst, m);

		if (a->pos < a->scan_hi &&
		    !(a->state == CSIS_AF_COARSE && a->below >= 2)) {
			csis_af_move(csis, min(a->pos + a->step, a->scan_hi));
			break;
		}

		if (a->state == CSIS_AF_COARSE) {
			if (CSIS_AF_FLAT(a->best, a->worst)) {
				dev_dbg(csis->dev, "af: no contrast, parking\n");
				csis_af_lock(csis, a->park);
				break;
			}
			csis_af_scan(csis, a->best_pos - (s32)af_coarse,
				     a->best_pos + (s32)af_coarse, af_fine,
				     CSIS_AF_FINE);
			break;
		}

		dev_dbg(csis->dev, "af: focus at %d\n", a->best_pos);
		csis_af_lock(csis, a->best_pos);
		break;

	case CSIS_AF_LOCKED:
		spin_lock_irqsave(&csis->slock, flags);
		a->want_seq = seq + CSIS_AF_HOLD_EVERY;
		spin_unlock_irqrestore(&csis->slock, flags);

		/* the first sample at the held position is the reference */
		if (!a->have_ref) {
			a->locked = m;
			a->locked_base = base;
			a->have_ref = true;
			break;
		}
		a->since_lock++;
		a->locked = max(a->locked, m);
		if (m * 2 < a->locked ||
		    base * 100 < a->locked_base * 65 || base * 100 > a->locked_base * 135)
			a->low++;
		else
			a->low = 0;
		if (a->low >= 3 && a->since_lock >= CSIS_AF_HOLD_MIN) {
			dev_dbg(csis->dev, "af: scene changed, rescanning\n");
			csis_af_scan(csis, a->min, a->max, af_coarse, CSIS_AF_COARSE);
		}
		break;
	}
	mutex_unlock(&a->lock);
}

/*
 * Stream start: find the sensor's focus lens, start with a full scan. The
 * lens control is only borrowed: its module cannot go (the subdev holds a
 * reference), but unbinding the lens by hand while streaming is not
 * supported.
 */
static void csis_af_start(struct csis_device *csis)
{
	struct csis_af *a = &csis->af;
	struct v4l2_subdev *sd;

	a->lens = NULL;
	a->state = CSIS_AF_OFF;
	if (!af)
		return;

	list_for_each_entry(sd, &csis->v4l2_dev.subdevs, list) {
		if (sd->entity.function != MEDIA_ENT_F_LENS || !sd->ctrl_handler)
			continue;
		a->lens = v4l2_ctrl_find(sd->ctrl_handler, V4L2_CID_FOCUS_ABSOLUTE);
		if (a->lens)
			break;
	}
	if (!a->lens)
		return;

	a->min = a->lens->minimum;
	a->max = a->lens->maximum;
	a->park = clamp_t(s32, af_park, a->min, a->max);
	mutex_lock(&a->lock);
	/* the lens starts wherever it is; the scan state arms the manual check */
	a->pos = v4l2_ctrl_g_ctrl(a->lens);
	a->state = CSIS_AF_COARSE;
	csis_af_scan(csis, a->min, a->max, af_coarse, CSIS_AF_COARSE);
	mutex_unlock(&a->lock);
}

static void csis_af_stop(struct csis_device *csis)
{
	struct csis_af *a = &csis->af;

	mutex_lock(&a->lock);
	a->state = CSIS_AF_OFF;
	mutex_unlock(&a->lock);
	cancel_work_sync(&a->work);
	a->sample = false;
	a->lens = NULL;
}

/* state of the autofocus and the cost of its sampling, for tuning */
static ssize_t af_status_show(struct device *dev, struct device_attribute *attr,
			      char *page)
{
	static const char * const states[] = {
		[CSIS_AF_OFF] = "off", [CSIS_AF_COARSE] = "coarse",
		[CSIS_AF_FINE] = "fine", [CSIS_AF_LOCKED] = "locked",
	};
	struct csis_device *csis = dev_get_drvdata(dev);
	struct csis_af *a = &csis->af;
	u32 samples, last_ns, max_ns;
	unsigned long flags;
	u64 total_ns;

	spin_lock_irqsave(&csis->slock, flags);
	samples = a->samples;
	last_ns = a->last_ns;
	max_ns = a->max_ns;
	total_ns = a->total_ns;
	spin_unlock_irqrestore(&csis->slock, flags);

	return sysfs_emit(page,
			  "lens %s\nstate %s\nposition %d\nbest %d\nmeasure %llu\n"
			  "samples %u\nsample_us last %u max %u avg %llu\n",
			  a->lens ? "yes" : "no", states[a->state], a->pos,
			  a->best_pos, a->last_m, samples, last_ns / 1000,
			  max_ns / 1000,
			  samples ? div_u64(total_ns, samples) / 1000 : 0);
}
static DEVICE_ATTR_RO(af_status);

static struct attribute *csis_attrs[] = {
	&dev_attr_af_status.attr,
	NULL
};
ATTRIBUTE_GROUPS(csis);

static irqreturn_t csis_dma_irq(int irq, void *data)
{
	struct csis_device *csis = data;
	u32 src = readl(csis->dmacmn + DMA_INT_SRC);

	if (!src)
		return IRQ_NONE;
	writel(src, csis->dmacmn + DMA_INT_SRC);

	spin_lock(&csis->slock);

	if (src & (DMA_INT_ERROR | DMA_INT_OTF_OVERLAP(0))) {
		if (!csis->err_dma) {
			csis->dma_first[0] = src;
			csis->dma_first[1] = readl(csis->dmacmn + DMA_ERR_CODE);
			csis->dma_first[2] = readl(csis->vcdma + DMA_ACT_CTRL);
		}
		csis->err_dma++;
		csis->dma_err_src |= src & (DMA_INT_ERROR | DMA_INT_ABORT_DONE |
					    DMA_INT_OTF_OVERLAP(0));
		csis->dma_err_code = readl(csis->dmacmn + DMA_ERR_CODE);
	}

	/* an end and the following start in one interrupt: end first */
	if (src & DMA_INT_FRM_END(0)) {
		struct csis_buffer *buf = csis->active;

		csis->active = NULL;
		if (buf) {
			buf->vb.vb2_buf.timestamp = ktime_get_ns();
			buf->vb.sequence = csis->sequence;
			buf->vb.field = V4L2_FIELD_NONE;
			vb2_buffer_done(&buf->vb.vb2_buf, VB2_BUF_STATE_DONE);
		}
		csis->sequence++;
	}

	if (src & DMA_INT_FRM_START(0)) {
		csis->cnt_dma_fs++;
		if (csis->active) {
			/* no end seen for the last frame: give it back */
			list_add(&csis->active->list, &csis->queued);
			csis->active = NULL;
		}
		csis->active = csis->next;
		csis_program_next(csis);
	}

	spin_unlock(&csis->slock);
	return IRQ_HANDLED;
}

static irqreturn_t csis_irq(int irq, void *data)
{
	struct csis_device *csis = data;
	u32 s0 = readl(csis->regs + CSIS_INT_SRC0);
	u32 s1 = readl(csis->regs + CSIS_INT_SRC1);

	if (!s0 && !s1)
		return IRQ_NONE;
	writel(s0, csis->regs + CSIS_INT_SRC0);
	writel(s1, csis->regs + CSIS_INT_SRC1);

	if (s0 & INT0_FRAMESTART(0)) {
		csis->cnt_fs++;
		/* errors masked by a burst: back on with the next frame */
		if (csis->err_burst >= CSIS_ERR_BURST) {
			writel(INT0_ERRORS | INT0_FRAMESTART(0),
			       csis->regs + CSIS_INT_MSK0);
			writel(INT1_ERRORS, csis->regs + CSIS_INT_MSK1);
		}
		csis->err_burst = 0;
	}
	if ((s0 & INT0_ERRORS) || (s1 & INT1_ERRORS)) {
		csis->err_csis++;
		csis->last_err0 = s0;
		csis->last_err1 = s1;
		dev_dbg_ratelimited(csis->dev, "CSIS error %08x %08x\n", s0, s1);
		/*
		 * A receiver whose FIFO overflowed can raise ERR_OVER
		 * continuously (35 million interrupts in 3 minutes on the
		 * front camera, 2026-10-24) and starve CPU0: after a burst,
		 * leave only frame start unmasked until the next frame.
		 */
		if (++csis->err_burst == CSIS_ERR_BURST) {
			writel(INT0_FRAMESTART(0), csis->regs + CSIS_INT_MSK0);
			writel(0, csis->regs + CSIS_INT_MSK1);
		}
	}
	return IRQ_HANDLED;
}

/* -----------------------------------------------------------------------------
 * videobuf2
 */

static int csis_queue_setup(struct vb2_queue *vq, unsigned int *nbuffers,
			    unsigned int *nplanes, unsigned int sizes[],
			    struct device *alloc_devs[])
{
	struct csis_device *csis = vb2_get_drv_priv(vq);

	if (*nplanes)
		return sizes[0] < csis->pix.sizeimage ? -EINVAL : 0;

	*nplanes = 1;
	sizes[0] = csis->pix.sizeimage;
	return 0;
}

static void csis_buf_finish(struct vb2_buffer *vb)
{
	struct csis_device *csis = vb2_get_drv_priv(vb->vb2_queue);
	struct csis_buffer *buf = to_csis_buffer(to_vb2_v4l2_buffer(vb));
	struct csis_af *a = &csis->af;
	unsigned long flags;
	bool want;

	if (vb->state != VB2_BUF_STATE_DONE || !a->lens)
		return;

	spin_lock_irqsave(&csis->slock, flags);
	want = a->state != CSIS_AF_OFF && !a->sample &&
	       (s32)(buf->vb.sequence - a->want_seq) >= 0;
	spin_unlock_irqrestore(&csis->slock, flags);
	if (want)
		csis_af_sample(csis, buf, vb->skip_cache_sync_on_finish);
}

static int csis_buf_init(struct vb2_buffer *vb)
{
	struct csis_buffer *buf = to_csis_buffer(to_vb2_v4l2_buffer(vb));

	/* the CPU view for the focus samples, mapped now (it may sleep) */
	buf->vaddr = vb2_plane_vaddr(vb, 0);
	return 0;
}

static int csis_buf_prepare(struct vb2_buffer *vb)
{
	struct csis_device *csis = vb2_get_drv_priv(vb->vb2_queue);
	dma_addr_t addr = vb2_dma_contig_plane_dma_addr(vb, 0);

	if (vb2_plane_size(vb, 0) < csis->pix.sizeimage)
		return -EINVAL;
	/* the VC DMA takes 32-bit addresses */
	if (upper_32_bits(addr + csis->pix.sizeimage - 1))
		return -EINVAL;

	vb2_set_plane_payload(vb, 0, csis->pix.sizeimage);
	to_csis_buffer(to_vb2_v4l2_buffer(vb))->addr = addr;
	return 0;
}

static void csis_buf_queue(struct vb2_buffer *vb)
{
	struct csis_device *csis = vb2_get_drv_priv(vb->vb2_queue);
	struct csis_buffer *buf = to_csis_buffer(to_vb2_v4l2_buffer(vb));
	unsigned long flags;

	spin_lock_irqsave(&csis->slock, flags);
	list_add_tail(&buf->list, &csis->queued);
	spin_unlock_irqrestore(&csis->slock, flags);
}

static void csis_return_buffers(struct csis_device *csis,
				enum vb2_buffer_state state)
{
	struct csis_buffer *buf, *tmp;
	unsigned long flags;

	spin_lock_irqsave(&csis->slock, flags);
	if (csis->active)
		list_add_tail(&csis->active->list, &csis->queued);
	if (csis->next)
		list_add_tail(&csis->next->list, &csis->queued);
	csis->active = NULL;
	csis->next = NULL;
	list_for_each_entry_safe(buf, tmp, &csis->queued, list) {
		list_del(&buf->list);
		vb2_buffer_done(&buf->vb.vb2_buf, state);
	}
	spin_unlock_irqrestore(&csis->slock, flags);
}

/*
 * The ISPPRE bus runs from the cam DVFS domain; at its boot level it crawls
 * at 25 MHz, far below a sensor's pixel rate. In dual-pixel mode the CSIS
 * takes two pixels a clock, so a stream needs the lowest level whose bus
 * clock is above half its pixel rate, with 10% to spare. pixel_rate 0 goes
 * back to the floor, and only if a level was asked for.
 */
static DEFINE_MUTEX(csis_dvfs_lock);
/* the level each CSIS streams at (0: idle), and the one last set */
static unsigned long csis_dvfs_want[4];
static unsigned long csis_dvfs_cur;

static int csis_dvfs(struct csis_device *csis, u64 pixel_rate)
{
	const struct csis_soc_data *soc = csis->soc;
	unsigned long want = 0, khz = 0, old;
	unsigned int i;
	int ret = 0;

	if (!csis->dvfs_cam)
		return 0;
	if (pixel_rate) {
		/* two pixels a clock, and a tenth to spare */
		u64 need = div_u64(pixel_rate * 11, 20);

		for (i = 0; i < soc->n_cam_levels; i++) {
			if (soc->cam_levels[i].bus_hz >= need) {
				want = soc->cam_levels[i].khz;
				break;
			}
		}
		if (!want) {
			dev_err(csis->dev, "no camera bus level for %llu Mpixel/s\n",
				div_u64(pixel_rate, 1000000));
			return -ERANGE;
		}
	}

	/* the receivers share the domain: the busiest one sets it */
	mutex_lock(&csis_dvfs_lock);
	old = csis_dvfs_want[csis->index];
	csis_dvfs_want[csis->index] = want;
	for (i = 0; i < ARRAY_SIZE(csis_dvfs_want); i++)
		khz = max(khz, csis_dvfs_want[i]);
	if (!khz && csis_dvfs_cur)
		khz = soc->cam_off;
	if (khz && khz != csis_dvfs_cur) {
		ret = clk_set_rate(csis->dvfs_cam, khz * 1000);
		if (!ret)
			csis_dvfs_cur = khz;
		else if (want)
			csis_dvfs_want[csis->index] = old;
	}
	mutex_unlock(&csis_dvfs_lock);
	dev_dbg(csis->dev, "cam DVFS %lu kHz: %d\n", khz, ret);
	return ret;
}

static void csis_free_scratch(struct csis_device *csis)
{
	if (csis->scratch)
		dma_free_attrs(csis->dev, csis->scratch_size, csis->scratch,
			       csis->scratch_addr, DMA_ATTR_NO_KERNEL_MAPPING);
	csis->scratch = NULL;
}

static void csis_release_sram(struct csis_device *csis)
{
	mutex_lock(&csis_sram_lock);
	if (csis_sram_owner == csis)
		csis_sram_owner = NULL;
	mutex_unlock(&csis_sram_lock);
}

/* the data type of anything else the sensor sends on VC0 */
static u8 csis_embedded_dt(struct csis_device *csis)
{
	struct v4l2_mbus_frame_desc fd;
	unsigned int i;

	if (v4l2_subdev_call(csis->sensor, pad, get_frame_desc,
			     csis->sensor_pad, &fd) ||
	    fd.type != V4L2_MBUS_FRAME_DESC_TYPE_CSI2)
		return 0;
	for (i = 0; i < fd.num_entries; i++)
		if (!fd.entry[i].bus.csi2.vc &&
		    fd.entry[i].bus.csi2.dt != csis->fmt->dt)
			return fd.entry[i].bus.csi2.dt;
	return 0;
}

static int csis_start_streaming(struct vb2_queue *vq, unsigned int count)
{
	struct csis_device *csis = vb2_get_drv_priv(vq);
	struct v4l2_subdev *sensor;
	struct media_pad *spad;
	unsigned long flags;
	s64 link_freq;
	u32 mbps;
	int ret;

	sensor = smp_load_acquire(&csis->sensor);
	if (!sensor) {
		dev_dbg(csis->dev, "sensor not bound yet\n");
		ret = -ENODEV;
		goto err_return;
	}
	spad = &sensor->entity.pads[csis->sensor_pad];

	ret = pm_runtime_resume_and_get(csis->dev);
	if (ret)
		goto err_return;

	ret = video_device_pipeline_alloc_start(&csis->vdev);
	if (ret)
		goto err_pm;

	/*
	 * The DMA writes a whole frame to the scratch buffer when starved;
	 * the margin covers a sensor that sends more lines than configured.
	 */
	csis->scratch_size = PAGE_ALIGN(csis->pix.sizeimage * 5 / 4);
	csis->scratch = dma_alloc_attrs(csis->dev, csis->scratch_size,
					&csis->scratch_addr, GFP_KERNEL,
					DMA_ATTR_NO_KERNEL_MAPPING);
	if (!csis->scratch ||
	    upper_32_bits(csis->scratch_addr + csis->scratch_size - 1)) {
		ret = -ENOMEM;
		goto err_pipe;
	}

	if (!cdma_split && csis->pix.bytesperline > csis->sram_bytes) {
		dev_err(csis->dev,
			"%u-byte lines do not fit this receiver's %u-byte DMA line buffer\n",
			csis->pix.bytesperline, csis->sram_bytes);
		ret = -EINVAL;
		goto err_pipe;
	}

	link_freq = v4l2_get_link_freq(spad, csis->fmt->bpp,
				       2 * csis->bus.num_data_lanes);
	if (link_freq < 0) {
		dev_err(csis->dev, "no link frequency from the sensor\n");
		ret = link_freq;
		goto err_pipe;
	}
	mbps = div_u64(link_freq * 2, 1000000);

	ret = csis_dvfs(csis, div_u64(link_freq * 2 * csis->bus.num_data_lanes,
				      csis->fmt->bpp));
	if (ret)
		goto err_pipe;
	/* the camera bus has to be at the streaming level before data comes */
	msleep(dvfs_settle_ms);

	csis->sequence = 0;
	csis->cnt_fs = 0;
	csis->cnt_dma_fs = 0;
	csis->err_csis = 0;
	csis->err_burst = 0;
	csis->err_dma = 0;
	csis->dma_err_src = 0;
	csis->dma_err_code = 0;
	memset(csis->dma_first, 0, sizeof(csis->dma_first));

	mutex_lock(&csis_sram_lock);
	if (csis_sram_owner && csis_sram_owner != csis) {
		mutex_unlock(&csis_sram_lock);
		dev_err(csis->dev,
			"%s is streaming: one receiver at a time (shared DMA SRAM)\n",
			dev_name(csis_sram_owner->dev));
		ret = -EBUSY;
		goto err_dvfs;
	}
	csis_sram_owner = csis;
	mutex_unlock(&csis_sram_lock);

	csis->tpg = tpg;
	if (!csis->tpg)
		csis_phy_reset(csis, true);
	ret = csis_sw_reset(csis);
	if (ret)
		goto err_phy;
	if (!csis->tpg)
		csis_phy_config(csis, mbps);

	/* A DMA left busy by an earlier stream must be idle before new buffers. */
	if (readl(csis->vcdma + DMA_ACT_CTRL) & DMA_CTRL_ENABLE) {
		ret = csis_dma_abort(csis);
		if (ret) {
			dev_err(csis->dev, "stale VC DMA did not stop: %d\n", ret);
			csis_hw_stop(csis);
			goto err_phy;
		}
	}

	spin_lock_irqsave(&csis->slock, flags);
	csis->active = NULL;
	csis_program_next(csis);
	spin_unlock_irqrestore(&csis->slock, flags);
	csis->emb_dt = csis->tpg ? 0 : csis_embedded_dt(csis);
	if (csis->emb_dt)
		dev_info(csis->dev, "VC0 data type %#x besides the image: by VC and data type\n",
			 csis->emb_dt);
	csis_hw_start(csis);
	if (csis->tpg)
		return 0;

	ret = v4l2_subdev_enable_streams(csis->sensor, csis->sensor_pad, BIT(0));
	if (ret) {
		dev_err(csis->dev, "sensor stream on failed: %d\n", ret);
		goto err_hw;
	}
	csis_af_start(csis);
	return 0;

err_hw:
	csis_dma_abort(csis);
	csis_hw_stop(csis);
err_phy:
	csis_phy_reset(csis, false);
	csis_release_sram(csis);
err_dvfs:
	csis_dvfs(csis, 0);
err_pipe:
	csis_free_scratch(csis);
	video_device_pipeline_stop(&csis->vdev);
err_pm:
	pm_runtime_put(csis->dev);
err_return:
	csis_return_buffers(csis, VB2_BUF_STATE_QUEUED);
	return ret;
}

static void csis_stop_streaming(struct vb2_queue *vq)
{
	struct csis_device *csis = vb2_get_drv_priv(vq);

	/*
	 * DMA off and idle first, so nothing lands in a returned buffer and
	 * the next stream starts on an idle DMA
	 */
	csis_dma_abort(csis);
	csis_af_stop(csis);
	if (!csis->tpg)
		v4l2_subdev_disable_streams(csis->sensor, csis->sensor_pad, BIT(0));
	csis_hw_stop(csis);
	if (!csis->tpg)
		csis_phy_reset(csis, false);
	csis_dvfs(csis, 0);

	/* a stream that delivered nothing or had errors is worth a line */
	if (!csis->sequence || csis->err_csis || csis->err_dma || csis->tpg)
		dev_warn(csis->dev,
			 "stream: %u frame starts, %u DMA starts, %u frames, %u receiver errors (last %08x %08x), %u DMA errors (status %08x, code %08x; first %08x %08x act %08x), common DMA ctrl %08x split %08x matrix %08x\n",
			 csis->cnt_fs, csis->cnt_dma_fs, csis->sequence,
			 csis->err_csis, csis->last_err0, csis->last_err1,
			 csis->err_dma, csis->dma_err_src, csis->dma_err_code,
			 csis->dma_first[0], csis->dma_first[1], csis->dma_first[2],
			 readl(csis->cdma + CDMA_CTRL),
			 readl(csis->cdma + CDMA_SRAM_SPLIT),
			 readl(csis->cdma + CDMA_MATRIX));
	csis_release_sram(csis);

	csis_return_buffers(csis, VB2_BUF_STATE_ERROR);
	csis_free_scratch(csis);
	video_device_pipeline_stop(&csis->vdev);
	pm_runtime_put(csis->dev);
}

static const struct vb2_ops csis_vb2_ops = {
	.queue_setup		= csis_queue_setup,
	.buf_init		= csis_buf_init,
	.buf_prepare		= csis_buf_prepare,
	.buf_finish		= csis_buf_finish,
	.buf_queue		= csis_buf_queue,
	.start_streaming	= csis_start_streaming,
	.stop_streaming		= csis_stop_streaming,
};

/* -----------------------------------------------------------------------------
 * Video node
 */

static void csis_fill_pix(struct v4l2_pix_format *pix,
			  const struct csis_format *fmt)
{
	pix->width = clamp_t(u32, ALIGN(pix->width, 4), CSIS_MIN_SIZE, CSIS_MAX_WIDTH);
	pix->height = clamp_t(u32, pix->height, CSIS_MIN_SIZE, CSIS_MAX_HEIGHT);
	pix->pixelformat = fmt->fourcc;
	pix->field = V4L2_FIELD_NONE;
	pix->bytesperline = ALIGN(fmt->packed ? pix->width * 5 / 4 :
				  pix->width * 2, 16);
	pix->sizeimage = pix->bytesperline * pix->height;
	pix->colorspace = V4L2_COLORSPACE_RAW;
	pix->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	pix->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	pix->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int csis_querycap(struct file *file, void *fh,
			 struct v4l2_capability *cap)
{
	strscpy(cap->driver, CSIS_DRV_NAME, sizeof(cap->driver));
	strscpy(cap->card, "Exynos9810 CSIS", sizeof(cap->card));
	return 0;
}

static int csis_enum_fmt(struct file *file, void *fh, struct v4l2_fmtdesc *f)
{
	unsigned int i, n = 0;

	for (i = 0; i < ARRAY_SIZE(csis_formats); i++) {
		if (f->mbus_code && csis_formats[i].code != f->mbus_code)
			continue;
		if (!csis_format_usable(&csis_formats[i]))
			continue;
		if (n++ == f->index) {
			f->pixelformat = csis_formats[i].fourcc;
			return 0;
		}
	}
	return -EINVAL;
}

static int csis_g_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct csis_device *csis = video_drvdata(file);

	f->fmt.pix = csis->pix;
	return 0;
}

static int csis_try_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	const struct csis_format *fmt = csis_find_fourcc(f->fmt.pix.pixelformat);

	csis_fill_pix(&f->fmt.pix, fmt ?: csis_default_format());
	return 0;
}

static int csis_s_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct csis_device *csis = video_drvdata(file);

	if (vb2_is_busy(&csis->queue))
		return -EBUSY;
	csis_try_fmt(file, fh, f);
	csis->pix = f->fmt.pix;
	csis->fmt = csis_find_fourcc(csis->pix.pixelformat);
	return 0;
}

static int csis_enum_framesizes(struct file *file, void *fh,
				struct v4l2_frmsizeenum *fsize)
{
	if (fsize->index || !csis_find_fourcc(fsize->pixel_format))
		return -EINVAL;

	fsize->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	fsize->stepwise.min_width = CSIS_MIN_SIZE;
	fsize->stepwise.max_width = CSIS_MAX_WIDTH;
	fsize->stepwise.step_width = 4;
	fsize->stepwise.min_height = CSIS_MIN_SIZE;
	fsize->stepwise.max_height = CSIS_MAX_HEIGHT;
	fsize->stepwise.step_height = 1;
	return 0;
}

/*
 * Cacheable MMAP buffers by default: libcamera's software ISP reads every
 * raw frame on the CPU (statistics, debayer fallback) and uncached reads
 * cost 50 ms a frame at 2064x1548; vb2 syncs the caches around the DMA and
 * around dma-buf CPU access. Asked for here rather than forced in
 * queue_setup, so vb2 keeps the queue's coherency consistent between
 * REQBUFS and later CREATE_BUFS and reports it back to userspace.
 */
static int csis_reqbufs(struct file *file, void *fh,
			struct v4l2_requestbuffers *p)
{
	if (p->memory == V4L2_MEMORY_MMAP)
		p->flags |= V4L2_MEMORY_FLAG_NON_COHERENT;
	return vb2_ioctl_reqbufs(file, fh, p);
}

static int csis_create_bufs(struct file *file, void *fh,
			    struct v4l2_create_buffers *p)
{
	if (p->memory == V4L2_MEMORY_MMAP)
		p->flags |= V4L2_MEMORY_FLAG_NON_COHERENT;
	return vb2_ioctl_create_bufs(file, fh, p);
}

static const struct v4l2_ioctl_ops csis_ioctl_ops = {
	.vidioc_querycap		= csis_querycap,
	.vidioc_enum_fmt_vid_cap	= csis_enum_fmt,
	.vidioc_g_fmt_vid_cap		= csis_g_fmt,
	.vidioc_s_fmt_vid_cap		= csis_s_fmt,
	.vidioc_try_fmt_vid_cap		= csis_try_fmt,
	.vidioc_enum_framesizes		= csis_enum_framesizes,
	.vidioc_reqbufs			= csis_reqbufs,
	.vidioc_create_bufs		= csis_create_bufs,
	.vidioc_prepare_buf		= vb2_ioctl_prepare_buf,
	.vidioc_querybuf		= vb2_ioctl_querybuf,
	.vidioc_qbuf			= vb2_ioctl_qbuf,
	.vidioc_dqbuf			= vb2_ioctl_dqbuf,
	.vidioc_expbuf			= vb2_ioctl_expbuf,
	.vidioc_streamon		= vb2_ioctl_streamon,
	.vidioc_streamoff		= vb2_ioctl_streamoff,
};

static const struct v4l2_file_operations csis_fops = {
	.owner		= THIS_MODULE,
	.open		= v4l2_fh_open,
	.release	= vb2_fop_release,
	.unlocked_ioctl	= video_ioctl2,
	.mmap		= vb2_fop_mmap,
	.poll		= vb2_fop_poll,
};

static int csis_link_validate(struct media_link *link)
{
	struct csis_device *csis =
		container_of(link->sink->entity, struct csis_device, vdev.entity);
	struct v4l2_subdev_format sfmt = {
		.which = V4L2_SUBDEV_FORMAT_ACTIVE,
		.pad = link->source->index,
	};
	const struct csis_format *fmt;
	int ret;

	ret = v4l2_subdev_call_state_active(csis->sensor, pad, get_fmt, &sfmt);
	if (ret)
		return ret;

	fmt = csis_find_code(sfmt.format.code);
	if (!fmt || fmt->code != csis->fmt->code ||
	    sfmt.format.width != csis->pix.width ||
	    sfmt.format.height != csis->pix.height) {
		dev_dbg(csis->dev, "sensor %ux%u %04x, video node %ux%u %p4cc\n",
			sfmt.format.width, sfmt.format.height, sfmt.format.code,
			csis->pix.width, csis->pix.height, &csis->pix.pixelformat);
		return -EPIPE;
	}
	return 0;
}

static const struct media_entity_operations csis_entity_ops = {
	.link_validate = csis_link_validate,
};

/* -----------------------------------------------------------------------------
 * Sensor binding
 */

static int csis_notify_bound(struct v4l2_async_notifier *n,
			     struct v4l2_subdev *sd,
			     struct v4l2_async_connection *asc)
{
	struct csis_device *csis = container_of(n, struct csis_device, notifier);
	int ret, pad;

	pad = media_entity_get_fwnode_pad(&sd->entity, asc->match.fwnode,
					  MEDIA_PAD_FL_SOURCE);
	if (pad < 0)
		return pad;

	ret = media_create_pad_link(&sd->entity, pad, &csis->vdev.entity, 0,
				    MEDIA_LNK_FL_ENABLED | MEDIA_LNK_FL_IMMUTABLE);
	if (ret)
		return ret;

	csis->sensor_pad = pad;
	smp_store_release(&csis->sensor, sd);
	return 0;
}

static int csis_notify_complete(struct v4l2_async_notifier *n)
{
	struct csis_device *csis = container_of(n, struct csis_device, notifier);
	int ret;

	ret = v4l2_device_register_subdev_nodes(&csis->v4l2_dev);
	if (ret)
		return ret;
	return media_device_register(&csis->mdev);
}

static const struct v4l2_async_notifier_operations csis_notify_ops = {
	.bound		= csis_notify_bound,
	.complete	= csis_notify_complete,
};

static int csis_parse_endpoint(struct csis_device *csis)
{
	struct v4l2_fwnode_endpoint vep = { .bus_type = V4L2_MBUS_CSI2_DPHY };
	struct v4l2_async_connection *asc;
	struct fwnode_handle *ep;
	int ret;

	ep = fwnode_graph_get_endpoint_by_id(dev_fwnode(csis->dev), 0, 0,
					     FWNODE_GRAPH_ENDPOINT_NEXT);
	if (!ep)
		return dev_err_probe(csis->dev, -ENODEV, "no endpoint\n");

	ret = v4l2_fwnode_endpoint_parse(ep, &vep);
	if (ret) {
		fwnode_handle_put(ep);
		return dev_err_probe(csis->dev, ret, "bad endpoint\n");
	}
	csis->bus = vep.bus.mipi_csi2;
	if (csis->bus.num_data_lanes < 1 || csis->bus.num_data_lanes > 4) {
		fwnode_handle_put(ep);
		return dev_err_probe(csis->dev, -EINVAL, "%u data lanes\n",
				     csis->bus.num_data_lanes);
	}

	asc = v4l2_async_nf_add_fwnode_remote(&csis->notifier, ep,
					      struct v4l2_async_connection);
	fwnode_handle_put(ep);
	return PTR_ERR_OR_ZERO(asc);
}

/* -----------------------------------------------------------------------------
 * Probe
 */

static int csis_register_video(struct csis_device *csis)
{
	struct video_device *vdev = &csis->vdev;
	struct vb2_queue *q = &csis->queue;
	int ret;

	q->type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	q->io_modes = VB2_MMAP | VB2_DMABUF;
	q->drv_priv = csis;
	q->buf_struct_size = sizeof(struct csis_buffer);
	q->ops = &csis_vb2_ops;
	q->mem_ops = &vb2_dma_contig_memops;
	q->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
	q->lock = &csis->lock;
	q->min_queued_buffers = 1;
	q->dev = csis->dev;
	/*
	 * Let userspace ask for cacheable buffers: libcamera's software ISP
	 * reads every raw frame on the CPU (statistics), from uncached
	 * memory 50 ms a frame at 2064x1548; it brackets those reads with
	 * DMA_BUF_IOCTL_SYNC, and vb2 syncs the caches around the DMA.
	 */
	q->allow_cache_hints = 1;
	ret = vb2_queue_init(q);
	if (ret)
		return ret;

	csis->vpad.flags = MEDIA_PAD_FL_SINK | MEDIA_PAD_FL_MUST_CONNECT;
	vdev->entity.ops = &csis_entity_ops;
	ret = media_entity_pads_init(&vdev->entity, 1, &csis->vpad);
	if (ret)
		return ret;

	snprintf(vdev->name, sizeof(vdev->name), "%s", dev_name(csis->dev));
	vdev->fops = &csis_fops;
	vdev->ioctl_ops = &csis_ioctl_ops;
	vdev->release = video_device_release_empty;
	vdev->v4l2_dev = &csis->v4l2_dev;
	vdev->queue = q;
	vdev->lock = &csis->lock;
	vdev->device_caps = V4L2_CAP_VIDEO_CAPTURE | V4L2_CAP_STREAMING |
			    V4L2_CAP_IO_MC;
	video_set_drvdata(vdev, csis);

	ret = video_register_device(vdev, VFL_TYPE_VIDEO, -1);
	if (ret)
		media_entity_cleanup(&vdev->entity);
	return ret;
}

static int csis_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct csis_device *csis;
	struct resource *res;
	unsigned int id;
	int irq, ret;

	csis = devm_kzalloc(dev, sizeof(*csis), GFP_KERNEL);
	if (!csis)
		return -ENOMEM;
	csis->dev = dev;
	mutex_init(&csis->lock);
	spin_lock_init(&csis->slock);
	mutex_init(&csis->af.lock);
	INIT_WORK(&csis->af.work, csis_af_work);
	INIT_LIST_HEAD(&csis->queued);
	platform_set_drvdata(pdev, csis);

	csis->regs = devm_platform_ioremap_resource_byname(pdev, "csis");
	if (IS_ERR(csis->regs))
		return PTR_ERR(csis->regs);
	csis->phy = devm_platform_ioremap_resource_byname(pdev, "phy");
	if (IS_ERR(csis->phy))
		return PTR_ERR(csis->phy);
	csis->vcdma = devm_platform_ioremap_resource_byname(pdev, "vcdma");
	if (IS_ERR(csis->vcdma))
		return PTR_ERR(csis->vcdma);
	csis->dmacmn = devm_platform_ioremap_resource_byname(pdev, "vcdma-common");
	if (IS_ERR(csis->dmacmn))
		return PTR_ERR(csis->dmacmn);
	/* the common DMA block is shared by every CSIS: map, do not claim */
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "dma-common");
	if (!res)
		return -EINVAL;
	csis->cdma = devm_ioremap(dev, res->start, resource_size(res));
	if (!csis->cdma)
		return -ENOMEM;

	csis->sysreg = syscon_regmap_lookup_by_phandle_args(dev->of_node,
							    "samsung,sysreg", 1,
							    &csis->phy_reset_bit);
	if (IS_ERR(csis->sysreg))
		return dev_err_probe(dev, PTR_ERR(csis->sysreg), "no sysreg\n");
	csis->phy_bias = of_property_read_bool(dev->of_node, "samsung,phy-bias");
	if (of_property_present(dev->of_node, "samsung,pmu-syscon")) {
		csis->pmu = syscon_regmap_lookup_by_phandle_args(dev->of_node,
								 "samsung,pmu-syscon",
								 1, &csis->phy_iso);
		if (IS_ERR(csis->pmu))
			return dev_err_probe(dev, PTR_ERR(csis->pmu),
					     "no PMU for the D-PHY isolation\n");
	}

	csis->dvfs_cam = devm_clk_get_optional(dev, "cam");
	if (IS_ERR(csis->dvfs_cam))
		return PTR_ERR(csis->dvfs_cam);
	csis->soc = device_get_match_data(dev);

	/* which CSIS this is, for its SRAM matrix */
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "csis");
	id = (res->start - csis->soc->csis0_base) / csis->soc->csis_stride;
	if (res->start < csis->soc->csis0_base ||
	    id >= ARRAY_SIZE(csis->soc->matrix_sram0))
		return dev_err_probe(dev, -EINVAL, "unknown CSIS instance\n");
	csis->index = id;
	csis->matrix = csis->soc->matrix_sram0[id];
	csis->sram_split = csis->soc->sram_split[id];
	csis->sram_bytes = csis->soc->sram_entries[id] * 16;
	csis->phy_shift = csis->soc->phy_shift[id];

	irq = platform_get_irq_byname(pdev, "csis");
	if (irq < 0)
		return irq;
	ret = devm_request_irq(dev, irq, csis_irq, 0, dev_name(dev), csis);
	if (ret)
		return ret;
	irq = platform_get_irq_byname(pdev, "dma");
	if (irq < 0)
		return irq;
	ret = devm_request_irq(dev, irq, csis_dma_irq, 0, dev_name(dev), csis);
	if (ret)
		return ret;

	/* the VC DMA takes 32-bit addresses (the SysMMU is left in bypass) */
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	/* default format: the sensor's usual binned mode */
	csis->pix.width = 2048;
	csis->pix.height = 1536;
	csis->fmt = csis_default_format();
	csis_fill_pix(&csis->pix, csis->fmt);

	dev_info(dev, "CSIS version %08x\n", readl(csis->regs + CSIS_VERSION));
	if (cdma_init)
		csis_cdma_init(csis);

	csis->mdev.dev = dev;
	strscpy(csis->mdev.model, "Exynos9810 CSIS", sizeof(csis->mdev.model));
	if (mc_driver_name)
		strscpy(csis->mdev.driver_name, mc_driver_name,
			sizeof(csis->mdev.driver_name));
	media_device_init(&csis->mdev);
	csis->v4l2_dev.mdev = &csis->mdev;
	ret = v4l2_device_register(dev, &csis->v4l2_dev);
	if (ret)
		goto err_mdev;

	ret = csis_register_video(csis);
	if (ret)
		goto err_v4l2;

	v4l2_async_nf_init(&csis->notifier, &csis->v4l2_dev);
	csis->notifier.ops = &csis_notify_ops;
	ret = csis_parse_endpoint(csis);
	if (ret)
		goto err_nf;
	ret = v4l2_async_nf_register(&csis->notifier);
	if (ret)
		goto err_nf;
	return 0;

err_nf:
	v4l2_async_nf_cleanup(&csis->notifier);
	video_unregister_device(&csis->vdev);
	media_entity_cleanup(&csis->vdev.entity);
err_v4l2:
	v4l2_device_unregister(&csis->v4l2_dev);
err_mdev:
	media_device_cleanup(&csis->mdev);
	return ret;
}

static void csis_remove(struct platform_device *pdev)
{
	struct csis_device *csis = platform_get_drvdata(pdev);

	/*
	 * No autofocus work may outlive the lens control it drives; the
	 * queue lock keeps a DQBUF (buf_finish) from queueing one after.
	 */
	mutex_lock(&csis->lock);
	csis_af_stop(csis);
	mutex_unlock(&csis->lock);
	media_device_unregister(&csis->mdev);
	v4l2_async_nf_unregister(&csis->notifier);
	v4l2_async_nf_cleanup(&csis->notifier);
	video_unregister_device(&csis->vdev);
	media_entity_cleanup(&csis->vdev.entity);
	v4l2_device_unregister(&csis->v4l2_dev);
	media_device_cleanup(&csis->mdev);
}

static const struct of_device_id csis_of_match[] = {
	{
		.compatible = "samsung,exynos9810-csis",
		.data = &exynos9810_csis_data,
	},
	{ }
};
MODULE_DEVICE_TABLE(of, csis_of_match);

static struct platform_driver csis_driver = {
	.probe	= csis_probe,
	.remove	= csis_remove,
	.driver	= {
		.dev_groups = csis_groups,
		.name		= CSIS_DRV_NAME,
		.of_match_table	= csis_of_match,
	},
};
module_platform_driver(csis_driver);

MODULE_DESCRIPTION("Samsung Exynos9810 MIPI CSI-2 receiver and raw capture");
MODULE_LICENSE("GPL");