// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung Exynos9810 A-Box audio subsystem, firmware-less ("direct") mode.
 *
 * Copyright (c) 2026 dixonSolutions
 *
 * The A-Box is a Cortex-A7 audio DSP ("Calliope") with a set of hardware
 * blocks around it: read DMAs (RDMA0-7), write DMAs (WDMA0-4), a speaker-side
 * sample processing unit (SPUS: per-RDMA ASRC, a mixer and the SIFS0-2
 * serial outputs), a mic-side one (SPUM: NSRC0-3 inputs, SIFM0-3 outputs) and
 * the UAIF0-3 I2S/TDM ports.
 *
 * Samsung's driver (sound/soc/samsung/abox/ in the downstream 4.9 kernels)
 * boots the Calliope firmware and only sends it IPC messages; the firmware
 * then programs the DMAs. The AP side still owns the routing, the SPUS/SPUM
 * and the UAIF registers through a regmap.
 *
 * This driver does not run any firmware. It programs the RDMA/WDMA registers
 * itself, with the bit layout taken from the register accessors of the
 * Calliope firmware (vendor/firmware/calliope_sram.bin, T570XXSFEYI1,
 * functions at 0x209c-0x2330 for RDMA at 0x17c51000, and
 * calliope_dram.bin 0x80002b6a-0x80002d18 for WDMA at 0x17c52000), and it
 * uses fixed routes:
 *
 *   playback UAIF0: RDMA0 -> SPUS IN0 (ASRC off) -> SIFS1 -> UAIF0 SPK
 *   playback UAIF1: RDMA1 -> SPUS IN1 (ASRC off) -> SIFS2 -> UAIF1 SPK
 *   capture  UAIFn: UAIFn MIC -> NSRCn -> SPUM (ASRC off) -> SIFMn -> WDMAn+1
 *
 * The DMA interrupts are only routed to the A-Box's own GIC (ids 38+n and
 * 46+n for RDMAn, 54+n and 59+n for WDMAn according to the firmware), so the
 * period interrupts are emulated with an hrtimer and the hardware position is
 * read back from the DMA status register.
 *
 * The A-Box clocks live in CMU_AUD (0x17c00000), which has no mainline clock
 * driver yet. For bring-up the driver can program the few CMU_AUD registers
 * it needs itself (PLL_AUD, the AUDIF and UAIF dividers and the UAIF bit
 * clock gates) when the node has a "cmu" register range and the
 * "samsung,cmu-bringup" property. This is to be replaced by a CMU_AUD clock
 * driver.
 *
 * Firmware mode (bring-up, only with the DT's iommus and memory-region):
 * debugfs exynos9810-abox/firmware can boot the Calliope firmware, talk to it
 * through the SRAM mailbox, start the voice firmware (VSS) and route a
 * handset call through it to the earpiece amp and from the codec's mics.
 * Only for that is the A-Box put behind a SysMMU_AUD domain of its own, with
 * the stock IOVAs; the rest of the time SysMMU_AUD is bypassed (the DT's
 * samsung,iommu-identity-default) and media uses the DMA API's physical
 * addresses, as without iommus. While Calliope runs, the card's streams are
 * keep-alive streams. See "Calliope firmware mode" below.
 */

#include <linux/arm-smccc.h>
#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/ctype.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/firmware.h>
#include <linux/hrtimer.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iommu.h>
#include <linux/iopoll.h>
#include <linux/ioport.h>
#include <linux/math64.h>
#include <linux/mfd/syscon.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/of_reserved_mem.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/sched/clock.h>
#include <linux/seq_file.h>
#include <linux/sizes.h>
#include <linux/workqueue.h>

#include <sound/pcm.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>

/* ---- A-Box SFR (0x17c50000), abox.h in the downstream kernel ------------ */
#define ABOX_IP_INDEX			0x0000	/* reads "ABOX" */
#define ABOX_VERSION			0x0004
#define ABOX_SYSPOWER_CTRL		0x0010
#define ABOX_SYSPOWER_STATUS		0x0014
#define ABOX_SYSTEM_CONFIG0		0x0020	/* then REMAP_MASK, REMAP_ADDR */
#define ABOX_DYN_CLOCK_OFF		0x0030
#define ABOX_QCHANNEL_DISABLE		0x0038
#define ABOX_ROUTE_CTRL0		0x0040	/* UAIFn SPK source, 4 bits each */
#define ABOX_ROUTE_CTRL1		0x0044	/* NSRCn source, 4 bits each */
#define ABOX_SPUS_CTRL0			0x0200	/* per RDMA: IN, OUT, ASRC */
#define ABOX_SPUS_CTRL1			0x0204
#define ABOX_SPUS_CTRL2			0x0208	/* MIXP flush */
#define ABOX_SPUS_CTRL3			0x020c	/* SIFS flush */
#define ABOX_SPUS_SBANK_RDMA(x)		(0x0220 + 4 * (x))
#define ABOX_SPUS_SBANK_ASRC(x)		(0x0240 + 4 * (x))
#define ABOX_SPUS_SIFS_CNT0		0x0280	/* SIFS0 [15:0], SIFS1 [31:16] */
#define ABOX_SPUM_CTRL0			0x0300	/* per NSRC: ASRC, OUT */
#define ABOX_SPUM_SBANK_NSRC(x)		(0x0328 + 4 * (x))	/* S10 kernel name */
#define ABOX_SPUM_SBANK_BASE		0x0320	/* RSRC0/1, NSRC0-3, ... */
#define ABOX_SPUM_CTRL3			0x030c	/* SIFM flush */
#define ABOX_UAIF_CTRL0(x)		(0x0500 + 0x10 * (x))
#define ABOX_UAIF_CTRL1(x)		(0x0504 + 0x10 * (x))
#define ABOX_UAIF_STATUS(x)		(0x050c + 0x10 * (x))
#define ABOX_RDMA_BASE(x)		(0x1000 + 0x100 * (x))
#define ABOX_WDMA_BASE(x)		(0x2000 + 0x100 * (x))
#define ABOX_SFR_SIZE			0x2d10

/* QCHANNEL_DISABLE bits (enum qchannel) */
#define ABOX_QCH_ACLK			BIT(1)
#define ABOX_QCH_BCLK_UAIF(x)		BIT(2 + (x))

/* ROUTE_CTRL0: UAIFn speaker source */
#define ABOX_ROUTE_UAIF_SPK(x)		(GENMASK(3, 0) << (4 * (x)))
#define ABOX_ROUTE_SPK_SIFS0		1
#define ABOX_ROUTE_SPK_SIFS1		2
#define ABOX_ROUTE_SPK_SIFS2		3
/* ROUTE_CTRL1: NSRCn source */
#define ABOX_ROUTE_NSRC(x)		(GENMASK(3, 0) << (4 * (x)))
#define ABOX_ROUTE_NSRC_UAIF(x)		(8 + (x))

/* SPUS_CTRL0, FUNC_CHAIN_SRC: bit 4n ASRC, bits 4n+2:4n+1 OUT, bit 4n+3 IN */
#define ABOX_SPUS_ASRC(x)		BIT(4 * (x))
#define ABOX_SPUS_OUT(x)		(GENMASK(2, 1) << (4 * (x)))
#define ABOX_SPUS_OUT_SIFS1		0
#define ABOX_SPUS_OUT_SIFS0		1
#define ABOX_SPUS_OUT_SIFS2		2
#define ABOX_SPUS_IN(x)			BIT(4 * (x) + 3)	/* 0: RDMA */
/* SPUS_CTRL1 */
#define ABOX_SPUS_MIXP_FORMAT		GENMASK(4, 0)	/* SIFS0's mixer */
#define ABOX_SIFS_OUT1_SEL		GENMASK(18, 16)
#define ABOX_SIFS_OUT2_SEL		GENMASK(21, 19)
/* SPUS_CTRL2 */
#define ABOX_SPUS_MIXP_FLUSH		BIT(0)
/* SPUS_SIFS_CNT0 */
#define ABOX_SIFS0_CNT			GENMASK(15, 0)
/* SPUS_CTRL3 */
#define ABOX_SPUS_SIFS1_FLUSH		BIT(0)
#define ABOX_SPUS_SIFS2_FLUSH		BIT(1)
/* SBANK registers: [13:7] start (128 byte units), [29:20] size (16 bytes) */
#define ABOX_SBANK_STR			GENMASK(13, 7)
#define ABOX_SBANK_SIZE			GENMASK(29, 20)

/* SPUM_CTRL0, FUNC_CHAIN_NSRC: bit 4n+4 ASRC, bit 4n+7 OUT (0: WDMA) */
#define ABOX_SPUM_ASRC(x)		BIT(4 * (x) + 4)
#define ABOX_SPUM_OUT(x)		BIT(4 * (x) + 7)
#define ABOX_SPUM_RSRC_ASRC		BIT(0)
/* SPUM_CTRL3: SIFMn flush, bit n */
#define ABOX_SPUM_SIFM_FLUSH(x)		BIT(x)

/* UAIF_CTRL0 */
#define ABOX_UAIF_DATA_MODE		BIT(4)
#define ABOX_UAIF_IRQ_MODE		BIT(3)
#define ABOX_UAIF_MODE			BIT(2)	/* 1: A-Box drives BCLK/WS */
#define ABOX_UAIF_MIC_ENABLE		BIT(1)
#define ABOX_UAIF_SPK_ENABLE		BIT(0)
/* UAIF_CTRL1 */
#define ABOX_UAIF_FORMAT		GENMASK(28, 24)
#define ABOX_UAIF_BCLK_POLARITY		BIT(23)
#define ABOX_UAIF_WS_MODE		BIT(22)	/* 0: I2S, 1: DSP_A */
#define ABOX_UAIF_WS_POLAR		BIT(21)
#define ABOX_UAIF_SLOT_MAX		GENMASK(20, 18)
#define ABOX_UAIF_SBIT_MAX		GENMASK(17, 12)
#define ABOX_UAIF_VALID_STR		GENMASK(11, 6)
#define ABOX_UAIF_VALID_END		GENMASK(5, 0)

/*
 * RDMA/WDMA registers, from the Calliope firmware accessors (see top). The
 * names follow the later A-Box drivers (abox_dma.h, Exynos 2100), whose
 * layout matches.
 */
#define DMA_CTRL0			0x00
#define DMA_CTRL1			0x04
#define DMA_BUF_STR			0x08	/* [31:4] */
#define DMA_BUF_END			0x0c	/* [31:4] */
#define DMA_BUF_OFFSET			0x10	/* [15:4], period bytes */
#define DMA_STR_POINT			0x14	/* [31:4] */
#define DMA_VOL_FACTOR			0x18	/* [23:0], 0x800000 = 0 dB */
#define DMA_VOL_CHANGE			0x1c	/* [23:0] */
#define DMA_SBANK_LIMIT			0x20	/* [13:7] */
#define DMA_STATUS			0x30

#define DMA_CTRL0_ENABLE		BIT(0)
#define DMA_CTRL0_BUF_TYPE		BIT(4)	/* firmware: setbuffer type */
#define DMA_CTRL0_BUF_UPDATE		BIT(5)	/* firmware sets it to 1 */
#define DMA_CTRL0_FORMAT		GENMASK(12, 8)
#define DMA_CTRL0_EXPAND		BIT(13)	/* RDMA: mono 16 bit -> stereo */
#define DMA_CTRL0_FUNC			GENMASK(18, 16)	/* 0: normal, 1: pending */
#define DMA_CTRL0_BURST_LEN		GENMASK(22, 19)
#define DMA_STATUS_PROGRESS		BIT(31)
#define DMA_STATUS_OFFSET		GENMASK(28, 16)	/* << 4 = bytes */
#define DMA_STATUS_CNT			GENMASK(12, 0)	/* in the period, << 4 = bytes */

#define ABOX_VOL_0DB			0x800000

/* ---- CMU_AUD (0x17c00000), cmucal-sfr.c in the downstream kernel -------- */
#define CMU_PLL_LOCKTIME_PLL_AUD	0x0000
#define CMU_PLL_CON0_PLL_AUD		0x0120
#define CMU_PLL_CON3_PLL_AUD		0x018c
#define CMU_MUX_CLK_AUD_UAIF(x)		(0x1004 + 4 * (x))
#define CMU_DIV_CLK_AUD_AUDIF		0x1800
#define CMU_DIV_CLK_AUD_BUS		0x1804
#define CMU_DIV_CLK_AUD_BUSP		0x1808
#define CMU_DIV_CLK_AUD_CPU_ACLK	0x180c
#define CMU_DIV_CLK_AUD_CPU_ATCLK	0x1810
#define CMU_DIV_CLK_AUD_UAIF(x)		(0x1824 + 4 * (x))
#define CMU_GAT_ABOX_BCLK_UAIF(x)	(0x201c + 4 * (x))
#define CMU_GAT_RSTNSYNC_UAIF(x)	(0x2090 + 4 * (x))

#define CMU_PLL_ENABLE			BIT(31)
#define CMU_PLL_STABLE			BIT(29)
#define CMU_PLL_MUX_BUSY		BIT(7)
#define CMU_PLL_MUX_SEL			BIT(4)	/* 0: FIN (26 MHz), 1: FOUT */
#define CMU_PLL_M			GENMASK(25, 16)
#define CMU_PLL_P			GENMASK(13, 8)
#define CMU_PLL_S			GENMASK(2, 0)
#define CMU_PLL_K			GENMASK(15, 0)
#define CMU_DIV_RATIO			GENMASK(8, 0)
#define CMU_DIV_BUS_RATIO		GENMASK(3, 0)	/* ztOS sifs_pace */
#define CMU_DIV_BUSY			BIT(16)
#define CMU_GATE_MANUAL			BIT(20)
#define CMU_GATE_CG_VAL			BIT(21)
#define CMU_GATE_HWACG			BIT(28)

/* PLL_AUD for the 48 kHz family: 26 MHz * (45 + 24319/65536) = 1179.648 MHz */
#define AUD_PLL_RATE			1179648000UL
#define AUD_PLL_M			45
#define AUD_PLL_P			1
#define AUD_PLL_S			0
#define AUD_PLL_K			24319
#define AUDIF_RATE			24576000UL	/* AUDIF_RATE_HZ */

/* PMU (0x14060000), abox.c in the downstream kernel */
#define PMU_AUD_CONFIGURATION		0x4000	/* flexpmu_cal aud_on/aud_off */
#define PMU_AUD_LOCAL_PWR		GENMASK(3, 0)
#define PMU_AUD_STATUS			0x4004	/* flexpmu_cal aud_status */
#define PMU_AUD_STATUS_ON		GENMASK(3, 0)
#define PMU_ABOX_CPU_STATUS		0x4160
#define PMU_ABOX_CPU_OPTION		0x4164
#define PMU_GPIO_MODE_ABOX_SYS_PWR_REG	0x1424
#define PMU_GPIO_MODE_ABOX		BIT(0)
#define PMU_PAD_RETENTION_ABOX_OPTION	0x4170
#define PMU_PAD_RETENTION_RELEASE	BIT(28)
/* the Calliope core, stock abox.c (CONFIG_SOC_EXYNOS9810) */
#define PMU_ABOX_CPU_STANDBY		0x3804
#define PMU_ABOX_CPU_STANDBY_WFI	BIT(28)
#define PMU_ABOX_CPU_CONFIGURATION	0x415c
#define PMU_ABOX_CPU_LOCAL_PWR_CFG	BIT(0)
#define PMU_ABOX_CPU_STATUS_ON		BIT(0)
#define PMU_ABOX_CPU_OPTION_ENABLE	BIT(28)

/* ---- Calliope firmware mode ---------------------------------------------- */
#define ABOX_CPU_PC			0x2c3c	/* stock abox.h */
#define SYSREG_ABOX_MISC_CON		0x032c
/*
 * The secure monitor's save and restore of the AUD block's TZPC around a
 * power-down (stock exynos-el3_mon.c exynos_pd_tz_save/_restore, its
 * SMC_CMD_PREAPRE_PD_ONOFF; the TZPC is the stock DT pd-aud need_smc,
 * 0x17c10204, in SYSREG_AUD; ztOS snd-zrn-abox.c SMC_PD_ONOFF, AUD_TZPC).
 */
#define ABOX_SMC_PD_ONOFF		0x82000410
#define ABOX_PD_SAVE			0	/* EXYNOS_GET_IN_PD_DOWN */
#define ABOX_PD_RESTORE			1	/* EXYNOS_WAKEUP_PD_DOWN */
#define SYSREG_AUD_TZPC			0x0204

/* A-Box SRAM (0x17d00000): the old mailbox (stock DT ipc_*_offset) */
#define ABOX_SRAM_SIZE			0x31000
#define ABOX_IPC_TX			0x30000
#define ABOX_IPC_TX_ACK			0x302fc
#define ABOX_IPC_RX			0x30300
#define ABOX_IPC_RX_ACK			0x305fc
#define ABOX_IPC_MSG_WORDS		(764 / 4)	/* sizeof(ABOX_IPC_MSG) */
#define ABOX_IPC_TRIES			10	/* stock IPC_RETRY */
#define ABOX_IPC_TIMEOUT_US		10000
#define ABOX_RX_WORDS			8	/* kept of each message */
#define ABOX_RX_LOG			8

/* the A-Box's own GIC-400 (0x17cf1000), stock abox_gic.c */
#define ABOX_GICD_CTLR			0x000
#define ABOX_GICD_IPRIORITYR(n)		(0x400 + 4 * (n))
#define ABOX_GICD_SGIR			0xf00
#define ABOX_GICD_SGIR_CPU0		BIT(16)	/* target list: Calliope */
#define ABOX_GICC_CTLR			0x000
#define ABOX_GICC_PMR			0x004
#define ABOX_GICC_IAR			0x00c
#define ABOX_GICC_EOIR			0x010
#define ABOX_GICC_DIR			0x1000
#define ABOX_GICC_SIZE			0x1004
#define ABOX_GIC_INTID			GENMASK(9, 0)

/* CMU_AUD: the Calliope clock, cmucal-sfr.c / cmucal-node.c */
#define CMU_MUX_CLKCMU_AUD_CPU_USER	0x0100	/* bit 4: 0 OSCCLK, 1 CMU_TOP */
#define CMU_MUX_CLK_AUD_CPU		0x1000	/* bit 0: 0 DIV_CLK_AUD_PLL, 1 USER */
#define CMU_MUX_HCHGEN_CLK_AUD_CPU	0x1014	/* [4:0]: 0 MUX_CLK_AUD_CPU, 1 OSCCLK */
#define CMU_DIV_CLK_AUD_PLL		0x1820	/* [3:0] */
#define CMU_USER_MUX_SEL		BIT(4)
#define CMU_MUX_SELECT			BIT(0)
#define CMU_HCHGEN_SELECT		GENMASK(4, 0)
#define CMU_DIV_PLL_RATIO		GENMASK(3, 0)
#define OSCCLK_RATE			26000000UL

/* messages (stock abox_ipc.h): words { ipcid, task_id, msgtype, param... } */
#define IPC_SYSTEM			1
#define IPC_PCMPLAYBACK			2
#define IPC_PCMCAPTURE			3
#define IPC_ABOX_CONFIG			0xa
#define SET_MIXER_SAMPLE_RATE		1	/* param1 the rate */
#define SET_MIXER_FORMAT		0x10	/* param1 width, param2 channels */
#define ABOX_SUSPEND			1
#define ABOX_RESUME			2
#define ABOX_BOOT_DONE			3
#define ABOX_CHANGE_GEAR		4
#define ABOX_CHANGED_GEAR		9

/*
 * Gears (stock abox.h, abox.c): 1 the fastest (ABOX_CPU_GEAR_MAX), 12 a
 * request let go (ABOX_CPU_GEAR_MIN). Each requester has an id, the lowest
 * gear among them wins, and gear n is pm_qos_aud[n - 1] of the stock DT
 * (abox node): 1180000, 800000, 590000, 394000 kHz, then 0, no request.
 * The AP asks for gear 1 under its own id (stock DEFAULT_CPU_GEAR_ID) from
 * before Calliope runs until it has been resumed and set up.
 */
#define ABOX_CPU_GEAR_MAX		1
#define ABOX_CPU_GEAR_MIN		12
#define ABOX_GEAR_ID_AP			0xab0cdefa
#define ABOX_GEAR_REQS			16
#define ABOX_SET_MODE			0x50
#define ABOX_SET_TYPE			0x60
#define ABOX_START_VSS			0xa0
#define AUDIO_MODE_NORMAL		0
#define AUDIO_MODE_IN_CALL		2
#define SOUND_TYPE_VOICE		0
#define PCM_PLTDAI_OPEN			11
#define PCM_PLTDAI_CLOSE		12
#define PCM_PLTDAI_HW_PARAMS		14
#define PCM_PLTDAI_HW_FREE		15
#define PCM_PLTDAI_PREPARE		16
#define PCM_PLTDAI_TRIGGER		17
#define PCM_PLTDAI_POINTER		18
#define PCM_SET_BUFFER			20

/* Calliope's addresses behind SysMMU_AUD, as the firmware is linked (abox.h) */
#define IOVA_DRAM_FIRMWARE		0x80000000
#define IOVA_IVA_FIRMWARE		0x90000000
#define IOVA_RDMA_BUFFER(x)		(0x91000000 + SZ_1M * (x))
#define IOVA_WDMA_BUFFER(x)		(0x92000000 + SZ_1M * (x))
#define IOVA_VSS_FIRMWARE		0xa0000000
#define IOVA_VSS_PARAMETER		0xa1000000
#define ABOX_CHIPID_PAGE		0x10000000	/* mapped 1:1, read-only */

/* SysMMU_AUD (0x17e00000), exynos-iommu.c: REG_MMU_CTRL, CTRL_ENABLE */
#define SYSMMU_MMU_CTRL			0x000
#define SYSMMU_CTRL_ENABLE		0x5
#define DRAM_FIRMWARE_SIZE		(SZ_16M + SZ_2M)
#define IVA_FIRMWARE_SIZE		SZ_512K

/* abox_rmem: Calliope's DRAM, its IVA, then the DMA buffers (see abox_bufs) */
#define ABOX_RMEM_DRAM			0x0
#define ABOX_RMEM_IVA			0x1200000
#define ABOX_RMEM_BUFS			0x1280000

/* the call's DMAs and their streams, as ztOS voice_stream (stock pcm4p/14c) */
#define ABOX_CALL_RDMA			4
#define ABOX_CALL_WDMA			2
#define ABOX_CALL_BUF			SZ_64K
#define ABOX_CALL_RATE			48000
#define ABOX_CALL_WIDTH			16
#define ABOX_CALL_CHANNELS		2
#define ABOX_CALL_PERIOD_BYTES		(480 * 4)
#define ABOX_CALL_PERIODS		4

/*
 * The handset call's ports (stock incall_nb-handset and route-cp-tx):
 * SIFS0 out on UAIF1 to the amps, the mics from the codec on UAIF0 into
 * NSRC1, whose SIFM1 feeds WDMA2. Both ports as stock's DAI links have them
 * (star_madera.c UAIF0/UAIF1: I2S, NB_NF, the A-Box the clock provider) at
 * stock's UAIF defaults (mixer_paths_r08.xml: 16 bit, 2 channels, 48 kHz).
 */
#define ABOX_CALL_UAIF_CODEC		0
#define ABOX_CALL_UAIF_AMPS		1
#define ABOX_CALL_NSRC			1
#define ABOX_CALL_FMT			(SND_SOC_DAIFMT_I2S | SND_SOC_DAIFMT_NB_NF | \
					 SND_SOC_DAIFMT_BP_FP)

/*
 * SPUS_CTRL0 at stock's mixer defaults (mixer_paths_r08.xml, "Initial Mixer
 * control configurations": SPUS ASRC0-7 On, OUT0-5 SIFS0, OUT6 SIFS2, OUT7
 * SIFS1, every input its RDMA): 3 a chain, 5 for chain 6, 1 for chain 7.
 * The value ztOS writes at DSP start (spus_ctrl0, snd-zrn-abox.c).
 */
#define ABOX_SPUS_CTRL0_FW		0x15333333
/*
 * SPUM_CTRL0's, the same list: SPUM ASRC0-3 On (stock abox.c: RSRC's and
 * NSRC0-2's converters; NSRC3's has no control) and SIFM0-3 to WDMA.
 */
#define ABOX_SPUM_CTRL0_FW_MASK		(ABOX_SPUM_RSRC_ASRC | \
					 ABOX_SPUM_ASRC(0) | ABOX_SPUM_ASRC(1) | \
					 ABOX_SPUM_ASRC(2) | \
					 ABOX_SPUM_OUT(0) | ABOX_SPUM_OUT(1) | \
					 ABOX_SPUM_OUT(2) | ABOX_SPUM_OUT(3))
#define ABOX_SPUM_CTRL0_FW		(ABOX_SPUM_RSRC_ASRC | \
					 ABOX_SPUM_ASRC(0) | ABOX_SPUM_ASRC(1) | \
					 ABOX_SPUM_ASRC(2))

#define ABOX_NUM_UAIF			4
#define ABOX_NUM_RDMA			8
#define ABOX_NUM_WDMA			5

/* what abox_fw_save() keeps: SFRs below this, and each DMA's 0x00-0x20 */
#define ABOX_FW_SAVE_END		0x0540
#define ABOX_DMA_SAVE_WORDS		9

#define ABOX_RATES	(SNDRV_PCM_RATE_8000 | SNDRV_PCM_RATE_16000 | \
			 SNDRV_PCM_RATE_32000 | SNDRV_PCM_RATE_48000 | \
			 SNDRV_PCM_RATE_96000 | SNDRV_PCM_RATE_192000)
#define ABOX_FORMATS	(SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S32_LE)

static bool cmu_init = true;
module_param(cmu_init, bool, 0444);
MODULE_PARM_DESC(cmu_init, "Program PLL_AUD/AUDIF with samsung,cmu-bringup (0: only dump CMU_AUD)");

static unsigned int sbank_size = 512;
module_param(sbank_size, uint, 0644);
MODULE_PARM_DESC(sbank_size, "SBANK size per RDMA in bytes (RE, default 512)");

static unsigned int burst_len = 8;
module_param(burst_len, uint, 0644);
MODULE_PARM_DESC(burst_len, "DMA burst length field (firmware uses 8)");

static unsigned int vol_change;
module_param(vol_change, uint, 0644);
MODULE_PARM_DESC(vol_change, "DMA VOL_CHANGE value (RE, unknown semantics)");

/*
 * Stock maps the chip-ID block's first page (0x10000000) 1:1 for Calliope
 * (abox.c abox_probe). It holds the chip's unique ID: mapped read-only, and
 * this driver never reads, logs or exposes it.
 */
static bool chipid_map = true;
module_param(chipid_map, bool, 0444);
MODULE_PARM_DESC(chipid_map, "Firmware mode: map the chip-ID page 0x10000000 read-only for Calliope, as stock (default 1)");

static unsigned int fw_cpu_hz;
module_param(fw_cpu_hz, uint, 0644);
MODULE_PARM_DESC(fw_cpu_hz, "Firmware mode: Calliope clock told in CHANGED_GEAR, Hz (0: read from CMU_AUD)");

/*
 * Stock sets a SIFS's count only when the SIFS feeds an NSRC (abox.c
 * abox_sifs_hw_params), so not for a handset call, where SIFS0 goes out on
 * UAIF1. ztOS found its firmware-played media, through the converters into
 * SIFS0, 2.8-3.75 times too fast until SIFS0 was paced (sifs_pace). If the
 * call's downlink runs fast, this paces SIFS0 for the call with stock's
 * formula (abox_sifsx_cnt_val).
 */
static bool call_sifs_pace;
module_param(call_sifs_pace, bool, 0644);
MODULE_PARM_DESC(call_sifs_pace, "Firmware mode: pace SIFS0 during a call (default 0, as stock)");

/*
 * Calliope boots once per power-up of the AUD block: after a stop the next
 * boot hung ("no BOOT_DONE", PC 0x2266) until the block had lost power, as
 * ztOS found (aud_power_cycle, dsp_recover); stock's runtime PM powers the
 * block off whenever the A-Box is idle. With this set, stop powers the block
 * off and on (abox_aud_power_cycle()), or failing that the next boot does.
 * Off: a second boot is refused.
 */
static bool aud_power_cycle;
module_param(aud_power_cycle, bool, 0644);
MODULE_PARM_DESC(aud_power_cycle, "Firmware mode: power the AUD block off and on after Calliope, so that it can boot again (default 0: one boot per power-up)");

struct abox_dma {
	struct abox *abox;
	void __iomem *base;
	unsigned int id;
	bool capture;
	struct snd_pcm_substream *substream;
	struct hrtimer timer;
	ktime_t period_time;
	size_t period_bytes;
	size_t buffer_bytes;
	/* the call's DMAs (firmware mode): a fixed buffer in abox_rmem */
	void *buf;
	phys_addr_t buf_phys;
	size_t buf_size;
	u32 iova;
	/* a keep-alive stream: Calliope owns the A-Box, nothing is programmed */
	bool passive;
	size_t sw_pos;			/* its position, moved by the timer */
};

enum abox_fw_state {
	ABOX_FW_OFF,		/* the core held off: direct mode may run */
	ABOX_FW_BOOTING,
	ABOX_FW_RUNNING,
	ABOX_FW_STUCK,		/* the core did not confirm off: no direct mode */
};

/* one SysMMU_AUD window, kept to check it again before each boot */
struct abox_map {
	const char *name;
	u32 iova;
	phys_addr_t phys;
	size_t size;
	int prot;
};

#define ABOX_NUM_MAPS			12

struct abox_fw {
	enum abox_fw_state state;	/* OFF<->other under abox->lock */
	bool available;			/* firmware mode set up at probe */
	bool booted;			/* BOOT_DONE seen: IPC allowed */
	bool core_maybe_on;		/* never detach the domain then */
	bool irq_on;
	bool vss_started;		/* once per boot */
	bool in_call;
	bool gear_ok;			/* CHANGE_GEAR answered from now on */
	bool call_routed;		/* the call's routing set, saved below */
	bool aud_used;			/* let go since the AUD block powered up */
	bool sfr_saved;			/* the A-Box as before the boot, below */
	u32 sfr_save[ABOX_FW_SAVE_END / 4];
	u32 dma_save[ABOX_NUM_RDMA + ABOX_NUM_WDMA][ABOX_DMA_SAVE_WORDS];
	struct {
		u32 route0, route1, qch, sifs_cnt0;
		u32 uaif_ctrl0[2], uaif_ctrl1[2];
	} call_save;			/* UAIF0, UAIF1 */
	int last_err;
	u32 version;
	void __iomem *cmu;		/* CMU_AUD, read for the Calliope clock */
	struct mutex lock;		/* debugfs commands */
	struct mutex tx_lock;		/* the TX mailbox */
	struct completion boot_done;
	struct work_struct gear_work;
	struct clk *aud_clk;		/* the APM's dvfs_aud, or NULL */
	struct mutex gear_lock;		/* the level set */
	spinlock_t gear_req_lock;	/* gear_reqs */
	struct {
		u32 id, gear;
	} gear_reqs[ABOX_GEAR_REQS];
	atomic_t gear_unanswered;	/* requests not yet answered */
	u32 gear_khz;			/* the level asked of the APM (0: none) */
	spinlock_t rx_lock;		/* rx_log */
	u32 rx_log[ABOX_RX_LOG][ABOX_RX_WORDS];
	unsigned int rx_head;
	unsigned int tx_count, tx_retries, tx_fail;
	unsigned int rx_count, irq_count, pointers[2];
	unsigned int gear_asks, gear_answers;
	u32 gear_req, gear_id, gear_hz;
	atomic_t faults;
	unsigned long fault_page;
	int fault_flags;
	struct dentry *debugfs;
};

struct abox {
	struct device *dev;
	void __iomem *sfr;
	void __iomem *sysreg;
	phys_addr_t sysreg_phys;
	void __iomem *cmu;
	struct regmap *pmu;
	struct clk_bulk_data *clks;
	int num_clks;
	struct clk *bclk[ABOX_NUM_UAIF];
	spinlock_t lock;		/* read-modify-write of shared SFRs */
	unsigned int fmt[ABOX_NUM_UAIF];
	unsigned int active;		/* streams running */
	unsigned int keepalive;		/* keep-alive streams open */
	bool tone;			/* the "tone" self test runs */
	struct abox_dma rdma[ABOX_NUM_RDMA];
	struct abox_dma wdma[ABOX_NUM_WDMA];

	/* SysMMU_AUD: NULL keeps the DMA API's default domain (or none) */
	struct device *sysmmu;		/* held runtime-active while bound */
	void __iomem *sysmmu_ctrl;	/* its MMU_CTRL, only read */

	/* the AUD block's power cycle (aud_power_cycle) */
	struct pinctrl *pinctrl;
	struct pinctrl_state *pins_default, *pins_sleep;
	bool aud_dead;			/* it did not come back: left alone */
	unsigned int aud_cycles;
	struct iommu_domain *domain;
	bool attached;
	struct abox_map maps[ABOX_NUM_MAPS];
	unsigned int num_maps;
	void *rmem;			/* abox_rmem, write-combined */
	phys_addr_t rmem_phys;

	/* Calliope firmware mode */
	void __iomem *sram;
	void __iomem *gicd;
	void __iomem *gicc;
	int irq;
	struct resource vss, vparam;
	struct abox_fw fw;
};

static void abox_update(struct abox *abox, u32 reg, u32 mask, u32 val)
{
	unsigned long flags;
	u32 tmp;

	spin_lock_irqsave(&abox->lock, flags);
	tmp = readl(abox->sfr + reg);
	tmp = (tmp & ~mask) | (val & mask);
	writel(tmp, abox->sfr + reg);
	spin_unlock_irqrestore(&abox->lock, flags);
}

static void dma_update(struct abox_dma *dma, u32 reg, u32 mask, u32 val)
{
	u32 tmp = readl(dma->base + reg);

	writel((tmp & ~mask) | (val & mask), dma->base + reg);
}

/* abox_get_format() in the downstream abox.h, also used by the DMAs */
static u32 abox_format(unsigned int width, unsigned int channels)
{
	u32 fmt = channels - 1;

	switch (width) {
	case 16:
		fmt |= 1 << 3;
		break;
	case 24:
		fmt |= 2 << 3;
		break;
	case 32:
		fmt |= 3 << 3;
		break;
	}
	return fmt;
}

/* ---- CMU_AUD bring-up --------------------------------------------------- */

static void abox_cmu_gate_on(struct abox *abox, u32 reg)
{
	u32 val = readl(abox->cmu + reg);

	val &= ~CMU_GATE_HWACG;
	val |= CMU_GATE_MANUAL | CMU_GATE_CG_VAL;
	writel(val, abox->cmu + reg);
}

static int abox_cmu_set_div(struct abox *abox, u32 reg, unsigned int ratio)
{
	u32 val = readl(abox->cmu + reg);

	val &= ~CMU_DIV_RATIO;
	val |= FIELD_PREP(CMU_DIV_RATIO, ratio);
	writel(val, abox->cmu + reg);

	return readl_poll_timeout_atomic(abox->cmu + reg, val,
					 !(val & CMU_DIV_BUSY), 1, 1000);
}

static int abox_cmu_init(struct abox *abox)
{
	u32 con0, con3, val;
	int ret;

	con0 = readl(abox->cmu + CMU_PLL_CON0_PLL_AUD);
	con3 = readl(abox->cmu + CMU_PLL_CON3_PLL_AUD);
	dev_info(abox->dev, "CMU_AUD: PLL_CON0 %08x CON3 %08x BUS %08x BUSP %08x AUDIF %08x\n",
		 con0, con3, readl(abox->cmu + CMU_DIV_CLK_AUD_BUS),
		 readl(abox->cmu + CMU_DIV_CLK_AUD_BUSP),
		 readl(abox->cmu + CMU_DIV_CLK_AUD_AUDIF));
	for (val = 0; val < 2; val++)
		dev_info(abox->dev, "CMU_AUD: UAIF%u mux %08x div %08x gate %08x rstn %08x\n",
			 val, readl(abox->cmu + CMU_MUX_CLK_AUD_UAIF(val)),
			 readl(abox->cmu + CMU_DIV_CLK_AUD_UAIF(val)),
			 readl(abox->cmu + CMU_GAT_ABOX_BCLK_UAIF(val)),
			 readl(abox->cmu + CMU_GAT_RSTNSYNC_UAIF(val)));

	if (!cmu_init) {
		dev_info(abox->dev, "CMU_AUD left as found (cmu_init=0)\n");
		return 0;
	}

	/*
	 * A bootloader may already run PLL_AUD at the same rate with other
	 * P/M/S/K values (the Galaxy S9's: P 2, M 91, K -16898): keep it.
	 */
	if ((con0 & CMU_PLL_ENABLE) && (con0 & CMU_PLL_STABLE) &&
	    (con0 & CMU_PLL_MUX_SEL) && FIELD_GET(CMU_PLL_P, con0)) {
		s64 num = (s64)FIELD_GET(CMU_PLL_M, con0) * 65536 +
			  (s16)FIELD_GET(CMU_PLL_K, con3);
		u64 rate = div_u64(26000000ULL * num,
				   (65536U * FIELD_GET(CMU_PLL_P, con0)) <<
				   FIELD_GET(CMU_PLL_S, con0));

		if (num > 0 && rate > AUD_PLL_RATE - 1000 &&
		    rate < AUD_PLL_RATE + 1000) {
			dev_info(abox->dev, "CMU_AUD: PLL_AUD already at %llu Hz\n",
				 rate);
			goto pll_done;
		}
	}

	/*
	 * The AUD bus dividers hang off PLL_AUD: put them at the CMUCAL boot
	 * values (blk_aud_lut_params: ATCLK /2, ACLK /2, BUS /2, BUSP /3)
	 * before the PLL goes from 26 MHz to 1.18 GHz.
	 */
	ret = abox_cmu_set_div(abox, CMU_DIV_CLK_AUD_CPU_ATCLK, 1);
	ret = ret ?: abox_cmu_set_div(abox, CMU_DIV_CLK_AUD_CPU_ACLK, 1);
	ret = ret ?: abox_cmu_set_div(abox, CMU_DIV_CLK_AUD_BUS, 1);
	ret = ret ?: abox_cmu_set_div(abox, CMU_DIV_CLK_AUD_BUSP, 2);
	if (ret)
		return dev_err_probe(abox->dev, ret, "CMU_AUD divider busy\n");

	/*
	 * ra_enable_pll(0) + ra_pll_set_pmsk() in the downstream CMUCAL:
	 * switch the PLL mux to FIN first, so that the AUD clocks keep
	 * running at 26 MHz while the PLL relocks.
	 */
	con0 &= ~CMU_PLL_MUX_SEL;
	writel(con0, abox->cmu + CMU_PLL_CON0_PLL_AUD);
	ret = readl_poll_timeout_atomic(abox->cmu + CMU_PLL_CON0_PLL_AUD, val,
					!(val & CMU_PLL_MUX_BUSY), 1, 1000);
	if (ret)
		return dev_err_probe(abox->dev, ret, "PLL_AUD mux busy\n");
	con0 &= ~CMU_PLL_ENABLE;
	writel(con0, abox->cmu + CMU_PLL_CON0_PLL_AUD);

	writel(AUD_PLL_P * 500, abox->cmu + CMU_PLL_LOCKTIME_PLL_AUD);
	con3 = (con3 & ~CMU_PLL_K) | FIELD_PREP(CMU_PLL_K, AUD_PLL_K);
	writel(con3, abox->cmu + CMU_PLL_CON3_PLL_AUD);
	con0 &= ~(CMU_PLL_M | CMU_PLL_P | CMU_PLL_S);
	con0 |= FIELD_PREP(CMU_PLL_M, AUD_PLL_M) |
		FIELD_PREP(CMU_PLL_P, AUD_PLL_P) |
		FIELD_PREP(CMU_PLL_S, AUD_PLL_S) |
		CMU_PLL_MUX_SEL | CMU_PLL_ENABLE;
	writel(con0, abox->cmu + CMU_PLL_CON0_PLL_AUD);
	ret = readl_poll_timeout_atomic(abox->cmu + CMU_PLL_CON0_PLL_AUD, val,
					val & CMU_PLL_STABLE, 1, 10000);
	if (ret)
		return dev_err_probe(abox->dev, ret, "PLL_AUD did not lock\n");

pll_done:
	/* AUDIF = PLL_AUD / 48 = 24.576 MHz */
	ret = abox_cmu_set_div(abox, CMU_DIV_CLK_AUD_AUDIF,
			       AUD_PLL_RATE / AUDIF_RATE - 1);
	if (ret)
		return dev_err_probe(abox->dev, ret, "AUDIF divider busy\n");

	dev_info(abox->dev, "CMU_AUD: PLL_AUD on, AUDIF %lu Hz\n", AUDIF_RATE);
	return 0;
}

static int abox_set_bclk(struct abox *abox, unsigned int uaif,
			 unsigned long rate)
{
	unsigned int ratio;
	int ret;

	if (abox->bclk[uaif])
		return clk_set_rate(abox->bclk[uaif], rate);

	if (!abox->cmu || !cmu_init)
		return 0;	/* left as the bootloader set it */

	if (!rate || AUDIF_RATE % rate) {
		dev_err(abox->dev, "UAIF%u: BCLK %lu Hz not a divisor of %lu\n",
			uaif, rate, AUDIF_RATE);
		return -EINVAL;
	}
	ratio = AUDIF_RATE / rate;
	if (ratio > FIELD_MAX(CMU_DIV_RATIO) + 1)
		return -EINVAL;

	/* MUX_CLK_AUD_UAIFn: 0 = DIV_CLK_AUD_UAIFn, 1 = external CLKIO */
	writel(readl(abox->cmu + CMU_MUX_CLK_AUD_UAIF(uaif)) & ~BIT(0),
	       abox->cmu + CMU_MUX_CLK_AUD_UAIF(uaif));
	ret = abox_cmu_set_div(abox, CMU_DIV_CLK_AUD_UAIF(uaif), ratio - 1);
	if (ret)
		return ret;
	abox_cmu_gate_on(abox, CMU_GAT_RSTNSYNC_UAIF(uaif));
	abox_cmu_gate_on(abox, CMU_GAT_ABOX_BCLK_UAIF(uaif));

	return 0;
}

/* ---- DMA ---------------------------------------------------------------- */

static struct abox_dma *abox_stream_dma(struct abox *abox,
					struct snd_pcm_substream *substream)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	unsigned int uaif = snd_soc_rtd_to_cpu(rtd, 0)->id;

	if (substream->stream == SNDRV_PCM_STREAM_CAPTURE)
		return &abox->wdma[uaif + 1];
	return &abox->rdma[uaif];
}

static enum hrtimer_restart abox_dma_timer(struct hrtimer *t)
{
	struct abox_dma *dma = container_of(t, struct abox_dma, timer);

	if (dma->passive && dma->buffer_bytes)
		WRITE_ONCE(dma->sw_pos, (dma->sw_pos + dma->period_bytes) %
					dma->buffer_bytes);
	snd_pcm_period_elapsed(dma->substream);
	hrtimer_forward_now(t, dma->period_time);
	return HRTIMER_RESTART;
}

static const struct snd_pcm_hardware abox_pcm_hw = {
	.info = SNDRV_PCM_INFO_INTERLEAVED | SNDRV_PCM_INFO_BLOCK_TRANSFER |
		SNDRV_PCM_INFO_MMAP | SNDRV_PCM_INFO_MMAP_VALID |
		SNDRV_PCM_INFO_PAUSE | SNDRV_PCM_INFO_RESUME,
	.formats = ABOX_FORMATS,
	.rates = ABOX_RATES,
	.rate_min = 8000,
	.rate_max = 192000,
	.channels_min = 2,
	.channels_max = 2,
	.buffer_bytes_max = SZ_512K,
	/* BUF_OFFSET is [15:4]: periods are 16..65520 bytes, 16 byte aligned */
	.period_bytes_min = SZ_256,
	.period_bytes_max = SZ_32K,
	.periods_min = 2,
	.periods_max = 64,
};

/*
 * Keep-alive streams: while Calliope runs it owns the A-Box, the DMAs
 * included, and a call's audio never passes through ALSA. A stream opened
 * then on either PCM only powers its DAI links (DAPM: the amps, the codec's
 * AIF1 and mics) as on the S10e: nothing in the A-Box is programmed for it,
 * its position comes from the timer, what it plays goes nowhere and what it
 * captures is silence. Such
 * streams are held to the call's format, so that the codec and the amps are
 * set up for the ports the call drives. Calliope only boots with no stream
 * open, and a stream that outlives a "stop" stays a keep-alive stream: no
 * direct-mode stream opens until it has closed.
 */
static void abox_pcm_unclaim(struct abox *abox, struct abox_dma *dma)
{
	unsigned long flags;

	if (!dma->passive)
		return;
	spin_lock_irqsave(&abox->lock, flags);
	abox->keepalive--;
	spin_unlock_irqrestore(&abox->lock, flags);
	dma->passive = false;
}

static int abox_pcm_open(struct snd_soc_component *component,
			 struct snd_pcm_substream *substream)
{
	struct abox *abox = snd_soc_component_get_drvdata(component);
	struct abox_dma *dma = abox_stream_dma(abox, substream);
	struct snd_pcm_runtime *runtime = substream->runtime;
	unsigned long flags;
	int ret = 0;

	if (dma->substream)
		return -EBUSY;

	spin_lock_irqsave(&abox->lock, flags);
	switch (abox->fw.state) {
	case ABOX_FW_OFF:
		if (abox->keepalive)
			ret = -EBUSY;
		break;
	case ABOX_FW_RUNNING:
		/* never on one of the call's DMAs (UAIF1 capture is WDMA2) */
		if (dma == &abox->rdma[ABOX_CALL_RDMA] ||
		    dma == &abox->wdma[ABOX_CALL_WDMA]) {
			ret = -EBUSY;
			break;
		}
		abox->keepalive++;
		dma->passive = true;
		break;
	default:
		ret = -EBUSY;	/* booting, or the core not confirmed off */
		break;
	}
	spin_unlock_irqrestore(&abox->lock, flags);
	if (ret)
		return ret;

	snd_soc_set_runtime_hwparams(substream, &abox_pcm_hw);
	ret = snd_pcm_hw_constraint_step(runtime, 0,
					 SNDRV_PCM_HW_PARAM_PERIOD_BYTES, 16);
	if (ret)
		goto err;
	ret = snd_pcm_hw_constraint_step(runtime, 0,
					 SNDRV_PCM_HW_PARAM_BUFFER_BYTES, 16);
	if (ret)
		goto err;
	ret = snd_pcm_hw_constraint_integer(runtime,
					    SNDRV_PCM_HW_PARAM_PERIODS);
	if (ret < 0)
		goto err;
	if (dma->passive) {
		ret = snd_pcm_hw_constraint_single(runtime,
						   SNDRV_PCM_HW_PARAM_RATE,
						   ABOX_CALL_RATE);
		if (ret < 0)
			goto err;
		ret = snd_pcm_hw_constraint_mask64(runtime,
						   SNDRV_PCM_HW_PARAM_FORMAT,
						   SNDRV_PCM_FMTBIT_S16_LE);
		if (ret < 0)
			goto err;
	}

	dma->substream = substream;
	return 0;

err:
	abox_pcm_unclaim(abox, dma);
	return ret;
}

static int abox_pcm_close(struct snd_soc_component *component,
			  struct snd_pcm_substream *substream)
{
	struct abox *abox = snd_soc_component_get_drvdata(component);
	struct abox_dma *dma = abox_stream_dma(abox, substream);

	hrtimer_cancel(&dma->timer);
	abox_pcm_unclaim(abox, dma);
	dma->substream = NULL;
	return 0;
}

static void abox_route_playback(struct abox *abox, unsigned int uaif)
{
	unsigned int sifs = uaif ? ABOX_SPUS_OUT_SIFS2 : ABOX_SPUS_OUT_SIFS1;
	unsigned int spk = uaif ? ABOX_ROUTE_SPK_SIFS2 : ABOX_ROUTE_SPK_SIFS1;
	unsigned int start = uaif * DIV_ROUND_UP(sbank_size, 128);

	/* RDMAn -> SPUS IN n, ASRC off, -> SIFS1/2 */
	abox_update(abox, ABOX_SPUS_CTRL0,
		    ABOX_SPUS_IN(uaif) | ABOX_SPUS_ASRC(uaif) |
		    ABOX_SPUS_OUT(uaif),
		    sifs << (4 * uaif + 1));
	if (uaif)
		abox_update(abox, ABOX_SPUS_CTRL1, ABOX_SIFS_OUT2_SEL,
			    FIELD_PREP(ABOX_SIFS_OUT2_SEL, uaif));
	else
		abox_update(abox, ABOX_SPUS_CTRL1, ABOX_SIFS_OUT1_SEL, 0);

	writel(FIELD_PREP(ABOX_SBANK_STR, start) |
	       FIELD_PREP(ABOX_SBANK_SIZE, sbank_size / 16),
	       abox->sfr + ABOX_SPUS_SBANK_RDMA(uaif));

	/* SIFS1/2 -> UAIFn speaker */
	abox_update(abox, ABOX_ROUTE_CTRL0, ABOX_ROUTE_UAIF_SPK(uaif),
		    spk << (4 * uaif));
	writel(uaif ? ABOX_SPUS_SIFS2_FLUSH : ABOX_SPUS_SIFS1_FLUSH,
	       abox->sfr + ABOX_SPUS_CTRL3);
}

static void abox_route_capture(struct abox *abox, unsigned int uaif)
{
	/* UAIFn mic -> NSRCn, ASRC off, -> SIFMn -> WDMAn+1 */
	abox_update(abox, ABOX_ROUTE_CTRL1, ABOX_ROUTE_NSRC(uaif),
		    ABOX_ROUTE_NSRC_UAIF(uaif) << (4 * uaif));
	abox_update(abox, ABOX_SPUM_CTRL0,
		    ABOX_SPUM_ASRC(uaif) | ABOX_SPUM_OUT(uaif), 0);
	/*
	 * NSRCn's sample bank reads 0 after the Galaxy S9's boot; with it 0,
	 * WDMA says PROGRESS but writes nothing and UAIF STATUS says
	 * ERROR_OF_MIC. Give it the size of an RDMA's.
	 */
	writel(FIELD_PREP(ABOX_SBANK_STR, uaif * DIV_ROUND_UP(sbank_size, 128)) |
	       FIELD_PREP(ABOX_SBANK_SIZE, sbank_size / 16),
	       abox->sfr + ABOX_SPUM_SBANK_NSRC(uaif));
	writel(BIT(uaif), abox->sfr + ABOX_SPUM_CTRL3);
}

static int abox_dma_setup(struct abox *abox, struct abox_dma *dma,
			  unsigned int uaif, dma_addr_t addr,
			  size_t buffer_bytes, size_t period_bytes,
			  unsigned int width, unsigned int channels)
{
	u32 ctrl;

	if (upper_32_bits(addr) || upper_32_bits(addr + buffer_bytes)) {
		dev_err(abox->dev, "DMA buffer %pad above 4 GiB\n", &addr);
		return -EINVAL;
	}
	if (!IS_ALIGNED(addr, 16) || !IS_ALIGNED(period_bytes, 16)) {
		dev_err(abox->dev, "DMA buffer %pad/%zu not 16 byte aligned\n",
			&addr, period_bytes);
		return -EINVAL;
	}

	dma->period_bytes = period_bytes;
	dma->buffer_bytes = buffer_bytes;

	/* Same order as the firmware's setbuffer (calliope_dram 0x8000048e) */
	writel(ABOX_VOL_0DB, dma->base + DMA_VOL_FACTOR);
	writel(vol_change, dma->base + DMA_VOL_CHANGE);
	dma_update(dma, DMA_CTRL0, DMA_CTRL0_FUNC, 0);
	writel(lower_32_bits(addr), dma->base + DMA_BUF_STR);
	writel(lower_32_bits(addr) + buffer_bytes, dma->base + DMA_BUF_END);
	writel(lower_32_bits(addr), dma->base + DMA_STR_POINT);
	writel(period_bytes & GENMASK(15, 4), dma->base + DMA_BUF_OFFSET);
	if (!dma->capture)
		writel(FIELD_PREP(ABOX_SBANK_STR, DIV_ROUND_UP(sbank_size, 128)),
		       dma->base + DMA_SBANK_LIMIT);

	ctrl = readl(dma->base + DMA_CTRL0);
	ctrl &= ~(DMA_CTRL0_BURST_LEN | DMA_CTRL0_FORMAT | DMA_CTRL0_BUF_TYPE |
		  DMA_CTRL0_EXPAND | DMA_CTRL0_ENABLE);
	ctrl |= FIELD_PREP(DMA_CTRL0_BURST_LEN, burst_len) |
		FIELD_PREP(DMA_CTRL0_FORMAT, abox_format(width, channels)) |
		DMA_CTRL0_BUF_UPDATE;
	writel(ctrl, dma->base + DMA_CTRL0);

	if (dma->capture)
		abox_route_capture(abox, uaif);
	else
		abox_route_playback(abox, uaif);

	dev_dbg(abox->dev, "%cDMA%u: %pad +%zu period %zu, ctrl %08x\n",
		dma->capture ? 'W' : 'R', dma->id, &addr, buffer_bytes,
		period_bytes, readl(dma->base + DMA_CTRL0));
	return 0;
}

static int abox_pcm_hw_params(struct snd_soc_component *component,
			      struct snd_pcm_substream *substream,
			      struct snd_pcm_hw_params *params)
{
	struct abox *abox = snd_soc_component_get_drvdata(component);
	struct abox_dma *dma = abox_stream_dma(abox, substream);
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	unsigned int uaif = snd_soc_rtd_to_cpu(rtd, 0)->id;

	dma->period_time = ns_to_ktime(div_u64((u64)NSEC_PER_SEC *
					       params_period_size(params),
					       params_rate(params)));

	/* keep-alive: the DMA is left alone, the buffer silent */
	if (dma->passive) {
		memset(substream->runtime->dma_area, 0,
		       params_buffer_bytes(params));
		dma->period_bytes = params_period_bytes(params);
		dma->buffer_bytes = params_buffer_bytes(params);
		return 0;
	}

	return abox_dma_setup(abox, dma, uaif, substream->runtime->dma_addr,
			      params_buffer_bytes(params),
			      params_period_bytes(params),
			      params_width(params), params_channels(params));
}

static int abox_dma_wait_progress(struct abox_dma *dma, bool on)
{
	u32 status;

	return readl_poll_timeout_atomic(dma->base + DMA_STATUS, status,
					 !!(status & DMA_STATUS_PROGRESS) == on,
					 10, 2000);
}

static int abox_pcm_trigger(struct snd_soc_component *component,
			    struct snd_pcm_substream *substream, int cmd)
{
	struct abox *abox = snd_soc_component_get_drvdata(component);
	struct abox_dma *dma = abox_stream_dma(abox, substream);

	if (dma->passive) {
		switch (cmd) {
		case SNDRV_PCM_TRIGGER_START:
			WRITE_ONCE(dma->sw_pos, 0);
			fallthrough;
		case SNDRV_PCM_TRIGGER_RESUME:
		case SNDRV_PCM_TRIGGER_PAUSE_RELEASE:
			hrtimer_start(&dma->timer, dma->period_time,
				      HRTIMER_MODE_REL_SOFT);
			return 0;
		case SNDRV_PCM_TRIGGER_STOP:
		case SNDRV_PCM_TRIGGER_SUSPEND:
		case SNDRV_PCM_TRIGGER_PAUSE_PUSH:
			hrtimer_try_to_cancel(&dma->timer);
			return 0;
		default:
			return -EINVAL;
		}
	}

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
		dma_update(dma, DMA_CTRL0, DMA_CTRL0_FUNC, 0);
		dma_update(dma, DMA_CTRL0, DMA_CTRL0_ENABLE, DMA_CTRL0_ENABLE);
		if (abox_dma_wait_progress(dma, true))
			dev_warn_ratelimited(abox->dev, "%cDMA%u did not start, status %08x\n",
					     dma->capture ? 'W' : 'R', dma->id,
					     readl(dma->base + DMA_STATUS));
		hrtimer_start(&dma->timer, dma->period_time,
			      HRTIMER_MODE_REL_SOFT);
		return 0;
	case SNDRV_PCM_TRIGGER_PAUSE_RELEASE:
		dma_update(dma, DMA_CTRL0, DMA_CTRL0_FUNC, 0);
		hrtimer_start(&dma->timer, dma->period_time,
			      HRTIMER_MODE_REL_SOFT);
		return 0;
	case SNDRV_PCM_TRIGGER_PAUSE_PUSH:
		hrtimer_try_to_cancel(&dma->timer);
		dma_update(dma, DMA_CTRL0, DMA_CTRL0_FUNC,
			   FIELD_PREP(DMA_CTRL0_FUNC, 1));
		return 0;
	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_SUSPEND:
		hrtimer_try_to_cancel(&dma->timer);
		dma_update(dma, DMA_CTRL0, DMA_CTRL0_ENABLE, 0);
		if (abox_dma_wait_progress(dma, false)) {
			/* abox_dma_barrier(): toggle enable to force it off */
			dma_update(dma, DMA_CTRL0, DMA_CTRL0_ENABLE,
				   DMA_CTRL0_ENABLE);
			dma_update(dma, DMA_CTRL0, DMA_CTRL0_ENABLE, 0);
		}
		return 0;
	default:
		return -EINVAL;
	}
}

static snd_pcm_uframes_t abox_pcm_pointer(struct snd_soc_component *component,
					  struct snd_pcm_substream *substream)
{
	struct abox *abox = snd_soc_component_get_drvdata(component);
	struct abox_dma *dma = abox_stream_dma(abox, substream);
	ssize_t buffer_bytes = dma->buffer_bytes;
	size_t offset, count;
	u32 status;

	if (dma->passive)
		return bytes_to_frames(substream->runtime, READ_ONCE(dma->sw_pos));

	status = readl(dma->base + DMA_STATUS);
	if (!(status & DMA_STATUS_PROGRESS) || !dma->period_bytes)
		return 0;

	/*
	 * abox_rdma_pointer() in the downstream driver, but CNT counts 16 byte
	 * words: on the Galaxy S9 it runs 0..255 through a 4096 byte period.
	 * Taken as bytes, the position stood still for a period and then
	 * jumped, and PipeWire's rate matching, misled, played the sound at
	 * a wrong pitch and broke it up.
	 */
	offset = FIELD_GET(DMA_STATUS_OFFSET, status) << 4;
	count = FIELD_GET(DMA_STATUS_CNT, status) << 4;
	while ((offset % dma->period_bytes) && buffer_bytes >= 0) {
		buffer_bytes -= dma->period_bytes;
		if ((buffer_bytes & offset) == offset)
			offset = buffer_bytes;
	}

	return bytes_to_frames(substream->runtime,
			       (offset + count) % dma->buffer_bytes);
}

/*
 * Media buffers from the DMA API: SysMMU_AUD is bypassed whenever a
 * direct-mode stream can run (the driver's own domain is attached only
 * while Calliope is booted), so these are physical addresses.
 */
static int abox_pcm_new(struct snd_soc_component *component,
			struct snd_soc_pcm_runtime *rtd)
{
	struct abox *abox = snd_soc_component_get_drvdata(component);

	snd_pcm_set_managed_buffer_all(rtd->pcm, SNDRV_DMA_TYPE_DEV, abox->dev,
				       SZ_64K, SZ_512K);
	return 0;
}

/* ---- UAIF DAIs ---------------------------------------------------------- */

static int abox_uaif_set_fmt(struct snd_soc_dai *dai, unsigned int fmt)
{
	struct abox *abox = snd_soc_dai_get_drvdata(dai);

	switch (fmt & SND_SOC_DAIFMT_FORMAT_MASK) {
	case SND_SOC_DAIFMT_I2S:
	case SND_SOC_DAIFMT_DSP_A:
		break;
	default:
		return -EINVAL;
	}
	switch (fmt & SND_SOC_DAIFMT_CLOCK_PROVIDER_MASK) {
	case SND_SOC_DAIFMT_BP_FP:
	case SND_SOC_DAIFMT_BC_FC:
		break;
	default:
		return -EINVAL;
	}

	abox->fmt[dai->id] = fmt;
	return 0;
}

static int abox_uaif_config(struct abox *abox, unsigned int id,
			    unsigned int fmt, unsigned int rate,
			    unsigned int width, unsigned int channels)
{
	u32 ctrl1 = 0;
	int ret;

	if ((fmt & SND_SOC_DAIFMT_CLOCK_PROVIDER_MASK) == SND_SOC_DAIFMT_BP_FP) {
		ret = abox_set_bclk(abox, id, rate * channels * width);
		if (ret)
			return ret;
		abox_update(abox, ABOX_UAIF_CTRL0(id), ABOX_UAIF_MODE,
			    ABOX_UAIF_MODE);
	} else {
		abox_update(abox, ABOX_UAIF_CTRL0(id), ABOX_UAIF_MODE, 0);
	}

	/* abox_uaif_set_fmt() / abox_uaif_hw_params() downstream */
	if ((fmt & SND_SOC_DAIFMT_FORMAT_MASK) == SND_SOC_DAIFMT_DSP_A)
		ctrl1 |= ABOX_UAIF_WS_MODE;
	switch (fmt & SND_SOC_DAIFMT_INV_MASK) {
	case SND_SOC_DAIFMT_NB_NF:
		ctrl1 |= ABOX_UAIF_BCLK_POLARITY;
		break;
	case SND_SOC_DAIFMT_NB_IF:
		ctrl1 |= ABOX_UAIF_BCLK_POLARITY | ABOX_UAIF_WS_POLAR;
		break;
	case SND_SOC_DAIFMT_IB_NF:
		break;
	case SND_SOC_DAIFMT_IB_IF:
		ctrl1 |= ABOX_UAIF_WS_POLAR;
		break;
	}
	ctrl1 |= FIELD_PREP(ABOX_UAIF_SBIT_MAX, width - 1);
	if (channels != 2)
		ctrl1 |= FIELD_PREP(ABOX_UAIF_VALID_STR, width - 1) |
			 FIELD_PREP(ABOX_UAIF_VALID_END, width - 1);
	ctrl1 |= FIELD_PREP(ABOX_UAIF_SLOT_MAX, channels - 1);
	ctrl1 |= FIELD_PREP(ABOX_UAIF_FORMAT, abox_format(width, channels));
	writel(ctrl1, abox->sfr + ABOX_UAIF_CTRL1(id));

	return 0;
}

static int abox_uaif_hw_params(struct snd_pcm_substream *substream,
			       struct snd_pcm_hw_params *params,
			       struct snd_soc_dai *dai)
{
	struct abox *abox = snd_soc_dai_get_drvdata(dai);

	/* keep-alive: the port is the call's ("call" sets it up) */
	if (abox_stream_dma(abox, substream)->passive)
		return 0;
	/* the other direction may already have configured the port */
	if (snd_soc_dai_stream_active(dai, !substream->stream))
		return 0;

	return abox_uaif_config(abox, dai->id, abox->fmt[dai->id],
				params_rate(params), params_width(params),
				params_channels(params));
}

static int abox_uaif_trigger(struct snd_pcm_substream *substream, int cmd,
			     struct snd_soc_dai *dai)
{
	struct abox *abox = snd_soc_dai_get_drvdata(dai);
	u32 bit = substream->stream == SNDRV_PCM_STREAM_CAPTURE ?
		  ABOX_UAIF_MIC_ENABLE : ABOX_UAIF_SPK_ENABLE;

	if (abox_stream_dma(abox, substream)->passive)
		return 0;

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
	case SNDRV_PCM_TRIGGER_PAUSE_RELEASE:
		abox_update(abox, ABOX_UAIF_CTRL0(dai->id), bit, bit);
		return 0;
	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_SUSPEND:
	case SNDRV_PCM_TRIGGER_PAUSE_PUSH:
		abox_update(abox, ABOX_UAIF_CTRL0(dai->id), bit, 0);
		return 0;
	default:
		return -EINVAL;
	}
}

static int abox_uaif_startup(struct snd_pcm_substream *substream,
			     struct snd_soc_dai *dai)
{
	struct abox *abox = snd_soc_dai_get_drvdata(dai);
	unsigned long flags;

	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK && dai->id > 1)
		return -EINVAL;	/* only SIFS1/SIFS2 are routed */

	/* keep-alive: SYSPOWER and the clocks are Calliope's and the call's */
	if (abox_stream_dma(abox, substream)->passive)
		return 0;

	spin_lock_irqsave(&abox->lock, flags);
	/*
	 * A direct-mode stream not while Calliope is up: the firmware owns
	 * the A-Box then, and the stream would turn SYSPOWER (its DRAM
	 * access) off when it ends. Opened since, it is a keep-alive stream.
	 */
	if (abox->fw.state != ABOX_FW_OFF) {
		spin_unlock_irqrestore(&abox->lock, flags);
		return -EBUSY;
	}
	if (!abox->active++)
		writel(1, abox->sfr + ABOX_SYSPOWER_CTRL);	/* DRAM on */
	spin_unlock_irqrestore(&abox->lock, flags);

	/* keep the bit clock and the bus clock requested while running */
	abox_update(abox, ABOX_QCHANNEL_DISABLE,
		    ABOX_QCH_ACLK | ABOX_QCH_BCLK_UAIF(dai->id),
		    ABOX_QCH_ACLK | ABOX_QCH_BCLK_UAIF(dai->id));

	/* abox_if_startup(): the mic side wants DATA_MODE 1, IRQ_MODE 0 */
	if (substream->stream == SNDRV_PCM_STREAM_CAPTURE)
		abox_update(abox, ABOX_UAIF_CTRL0(dai->id),
			    ABOX_UAIF_DATA_MODE | ABOX_UAIF_IRQ_MODE,
			    ABOX_UAIF_DATA_MODE);
	return 0;
}

static void abox_uaif_shutdown(struct snd_pcm_substream *substream,
			       struct snd_soc_dai *dai)
{
	struct abox *abox = snd_soc_dai_get_drvdata(dai);
	unsigned long flags;

	if (abox_stream_dma(abox, substream)->passive)
		return;

	if (!snd_soc_dai_active(dai))
		abox_update(abox, ABOX_QCHANNEL_DISABLE,
			    ABOX_QCH_BCLK_UAIF(dai->id), 0);

	spin_lock_irqsave(&abox->lock, flags);
	if (abox->active && !--abox->active)
		writel(0, abox->sfr + ABOX_SYSPOWER_CTRL);
	spin_unlock_irqrestore(&abox->lock, flags);
}

static const struct snd_soc_dai_ops abox_uaif_ops = {
	.set_fmt	= abox_uaif_set_fmt,
	.startup	= abox_uaif_startup,
	.shutdown	= abox_uaif_shutdown,
	.hw_params	= abox_uaif_hw_params,
	.trigger	= abox_uaif_trigger,
};

#define ABOX_UAIF_DAI(_id)						\
	{								\
		.name = "UAIF" #_id,					\
		.id = _id,						\
		.playback = {						\
			.stream_name = "UAIF" #_id " Playback",		\
			.channels_min = 2,				\
			.channels_max = 2,				\
			.rates = ABOX_RATES,				\
			.formats = ABOX_FORMATS,			\
		},							\
		.capture = {						\
			.stream_name = "UAIF" #_id " Capture",		\
			.channels_min = 2,				\
			.channels_max = 2,				\
			.rates = ABOX_RATES,				\
			.formats = ABOX_FORMATS,			\
		},							\
		.ops = &abox_uaif_ops,					\
		.symmetric_rate = 1,					\
	}

static struct snd_soc_dai_driver abox_dais[] = {
	ABOX_UAIF_DAI(0),
	ABOX_UAIF_DAI(1),
	ABOX_UAIF_DAI(2),
	ABOX_UAIF_DAI(3),
};

static const struct snd_soc_component_driver abox_component = {
	.name		= "exynos9810-abox",
	.open		= abox_pcm_open,
	.close		= abox_pcm_close,
	.hw_params	= abox_pcm_hw_params,
	.trigger	= abox_pcm_trigger,
	.pointer	= abox_pcm_pointer,
	.pcm_new	= abox_pcm_new,
};

/* ---- register dump for bring-up ----------------------------------------- */

static const struct {
	const char *name;
	u32 reg;
} abox_dump_regs[] = {
	{ "IP_INDEX", ABOX_IP_INDEX },
	{ "VERSION", ABOX_VERSION },
	{ "SYSPOWER_CTRL", ABOX_SYSPOWER_CTRL },
	{ "SYSPOWER_STATUS", ABOX_SYSPOWER_STATUS },
	{ "QCHANNEL_DISABLE", ABOX_QCHANNEL_DISABLE },
	{ "ROUTE_CTRL0", ABOX_ROUTE_CTRL0 },
	{ "ROUTE_CTRL1", ABOX_ROUTE_CTRL1 },
	{ "SPUS_CTRL0", ABOX_SPUS_CTRL0 },
	{ "SPUS_CTRL1", ABOX_SPUS_CTRL1 },
	{ "SPUS_SIFS_CNT0", ABOX_SPUS_SIFS_CNT0 },
	{ "SPUS_SBANK_RDMA0", ABOX_SPUS_SBANK_RDMA(0) },
	{ "SPUS_SBANK_RDMA1", ABOX_SPUS_SBANK_RDMA(1) },
	{ "SPUS_SBANK_ASRC0", ABOX_SPUS_SBANK_ASRC(0) },
	{ "SPUM_CTRL0", ABOX_SPUM_CTRL0 },
	{ "SPUM_SBANK_NSRC0", ABOX_SPUM_SBANK_NSRC(0) },
	{ "SPUM_SBANK_NSRC1", ABOX_SPUM_SBANK_NSRC(1) },
	{ "UAIF0_CTRL0", ABOX_UAIF_CTRL0(0) },
	{ "UAIF0_CTRL1", ABOX_UAIF_CTRL1(0) },
	{ "UAIF0_STATUS", ABOX_UAIF_STATUS(0) },
	{ "UAIF1_CTRL0", ABOX_UAIF_CTRL0(1) },
	{ "UAIF1_CTRL1", ABOX_UAIF_CTRL1(1) },
	{ "UAIF1_STATUS", ABOX_UAIF_STATUS(1) },
};

static ssize_t regs_show(struct device *dev, struct device_attribute *attr,
			 char *buf)
{
	static const unsigned int rdmas[] = { 0, 1, ABOX_CALL_RDMA };
	struct abox *abox = dev_get_drvdata(dev);
	int i, n = 0;

	if (READ_ONCE(abox->aud_dead))
		return -EIO;	/* the AUD block is off */

	for (i = 0; i < ARRAY_SIZE(abox_dump_regs); i++)
		n += sysfs_emit_at(buf, n, "%-18s %08x\n", abox_dump_regs[i].name,
				   readl(abox->sfr + abox_dump_regs[i].reg));
	/* RDMA0/1 (direct mode) and RDMA4 (the call's, Calliope's) */
	for (i = 0; i < ARRAY_SIZE(rdmas); i++) {
		void __iomem *b = abox->sfr + ABOX_RDMA_BASE(rdmas[i]);

		n += sysfs_emit_at(buf, n,
				   "RDMA%u ctrl %08x %08x buf %08x-%08x off %08x str %08x vol %08x/%08x lim %08x st %08x\n",
				   rdmas[i], readl(b), readl(b + 4), readl(b + 8),
				   readl(b + 0xc), readl(b + 0x10),
				   readl(b + 0x14), readl(b + 0x18),
				   readl(b + 0x1c), readl(b + 0x20),
				   readl(b + 0x30));
	}
	for (i = 1; i < 3; i++) {
		void __iomem *b = abox->sfr + ABOX_WDMA_BASE(i);

		n += sysfs_emit_at(buf, n,
				   "WDMA%d ctrl %08x buf %08x-%08x off %08x str %08x st %08x\n",
				   i, readl(b), readl(b + 8), readl(b + 0xc),
				   readl(b + 0x10), readl(b + 0x14),
				   readl(b + 0x30));
	}
	return n;
}
static DEVICE_ATTR_RO(regs);

/*
 * Bring-up self test without ALSA userspace: "echo UAIF MS > tone" plays a
 * 1 kHz square wave (-12 dBFS, 48 kHz S16 stereo, A-Box clock provider) on
 * UAIF0 or UAIF1 through RDMA0/1 for MS milliseconds and logs the DMA and
 * UAIF status. It only proves that the DMA runs and the port clocks out;
 * the codec/amplifier path is not enabled by it.
 */
static ssize_t tone_store(struct device *dev, struct device_attribute *attr,
			  const char *buf, size_t count)
{
	struct abox *abox = dev_get_drvdata(dev);
	const unsigned int rate = 48000, frames = 4800, period = 480;
	unsigned int uaif, ms, i, steps;
	struct abox_dma *dma;
	unsigned long flags;
	dma_addr_t addr;
	s16 *pcm;
	int ret;

	if (sscanf(buf, "%u %u", &uaif, &ms) != 2 || uaif > 1 || !ms ||
	    ms > 10000)
		return -EINVAL;
	dma = &abox->rdma[uaif];
	spin_lock_irqsave(&abox->lock, flags);
	ret = dma->substream || abox->active || abox->keepalive ||
	      abox->tone || abox->fw.state != ABOX_FW_OFF ? -EBUSY : 0;
	if (!ret)
		abox->tone = true;
	spin_unlock_irqrestore(&abox->lock, flags);
	if (ret)
		return ret;

	pcm = dma_alloc_coherent(dev, frames * 4, &addr, GFP_KERNEL);
	if (!pcm) {
		ret = -ENOMEM;
		goto out;
	}
	for (i = 0; i < frames; i++)
		pcm[2 * i] = pcm[2 * i + 1] = (i % 48) < 24 ? 0x2000 : -0x2000;

	ret = abox_dma_setup(abox, dma, uaif, addr, frames * 4, period * 4,
			     16, 2);
	if (ret)
		goto free;
	ret = abox_uaif_config(abox, uaif, SND_SOC_DAIFMT_I2S |
			       SND_SOC_DAIFMT_NB_NF | SND_SOC_DAIFMT_BP_FP,
			       rate, 16, 2);
	if (ret)
		goto free;

	writel(1, abox->sfr + ABOX_SYSPOWER_CTRL);
	abox_update(abox, ABOX_QCHANNEL_DISABLE,
		    ABOX_QCH_ACLK | ABOX_QCH_BCLK_UAIF(uaif),
		    ABOX_QCH_ACLK | ABOX_QCH_BCLK_UAIF(uaif));
	dma_update(dma, DMA_CTRL0, DMA_CTRL0_ENABLE, DMA_CTRL0_ENABLE);
	if (abox_dma_wait_progress(dma, true))
		dev_warn(dev, "tone: RDMA%u did not start\n", uaif);
	abox_update(abox, ABOX_UAIF_CTRL0(uaif), ABOX_UAIF_SPK_ENABLE,
		    ABOX_UAIF_SPK_ENABLE);

	steps = min(ms / 10, 20U) ?: 1;
	for (i = 0; i < steps; i++) {
		msleep(ms / steps);
		dev_info(dev, "tone: t=%ums RDMA%u st %08x UAIF%u ctrl0 %08x st %08x\n",
			 (i + 1) * (ms / steps), uaif,
			 readl(dma->base + DMA_STATUS), uaif,
			 readl(abox->sfr + ABOX_UAIF_CTRL0(uaif)),
			 readl(abox->sfr + ABOX_UAIF_STATUS(uaif)));
	}

	abox_update(abox, ABOX_UAIF_CTRL0(uaif), ABOX_UAIF_SPK_ENABLE, 0);
	dma_update(dma, DMA_CTRL0, DMA_CTRL0_ENABLE, 0);
	if (abox_dma_wait_progress(dma, false))
		dev_warn(dev, "tone: RDMA%u did not stop\n", uaif);
	abox_update(abox, ABOX_QCHANNEL_DISABLE, ABOX_QCH_BCLK_UAIF(uaif), 0);
	writel(0, abox->sfr + ABOX_SYSPOWER_CTRL);
	ret = 0;
free:
	dma_free_coherent(dev, frames * 4, pcm, addr);
out:
	WRITE_ONCE(abox->tone, false);
	return ret ?: count;
}
static DEVICE_ATTR_WO(tone);

static struct attribute *abox_attrs[] = {
	&dev_attr_regs.attr,
	&dev_attr_tone.attr,
	NULL
};
ATTRIBUTE_GROUPS(abox);

/*
 * ---- Calliope firmware mode ----------------------------------------------
 *
 * Calliope is the A-Box's Cortex-A7. Samsung's firmware for it
 * (calliope_sram.bin, calliope_dram.bin, calliope_iva.bin from the phone's
 * vendor partition) runs the voice firmware (VSS) that the CP loads into its
 * own carve-out: in a call the CP talks to VSS, and without it the CP
 * resets ("No response of Abox in inCallMode").
 *
 * Calliope sees memory only through SysMMU_AUD, at the addresses the
 * firmware is linked for (stock abox.h), so the driver builds the A-Box a
 * paging domain of its own at probe with these windows, and nothing else:
 *
 *   0x80000000  18 MiB   firmware DRAM    abox_rmem +0
 *   0x90000000  512 KiB  IVA              abox_rmem +0x1200000
 *   0x91400000  64 KiB   RDMA4 buffer     abox_rmem +0x1280000 (the call's)
 *   0x92200000  64 KiB   WDMA2 buffer     abox_rmem +0x1290000 (the call's)
 *   0xa0000000  7 MiB    VSS              CP carve-out (samsung,vss-window)
 *   0xa1000000  2 MiB    VSS parameters   CP carve-out (samsung,vparam-window)
 *   0x10000000  4 KiB    chip-ID page     1:1, read-only (chipid_map)
 *
 * Every window is checked to lie in a reserved no-map region (or to be the
 * chip-ID page), and checked again before Calliope is let go.
 *
 * The domain is attached only for Calliope: at boot, with no stream open,
 * and detached at stop once the core is confirmed off, the A-Box's
 * registers as they were before the boot and its DMAs stopped
 * (abox_fw_save(), abox_fw_restore()). The rest of the time the A-Box is in
 * its default domain, the identity (samsung,iommu-identity-default):
 * stock's SysMMU_AUD has TLB and QoS settings for the A-Box that mainline
 * does not, and media played under the domain had static. A core not
 * confirmed off keeps the domain, and the A-Box stays refused to media.
 *
 * Calliope boots once per power-up of the AUD block: a second boot hangs
 * until the block has lost power. With aud_power_cycle, stop powers it off
 * and on (abox_aud_power_cycle()); without, a second boot is refused.
 *
 * Nothing runs at probe beyond the domain. debugfs exynos9810-abox/firmware
 * takes "boot", "call", "hangup", "stop" (and "gear": tell the clock again),
 * and reads back the state. Boot and stop are the sequences in abox_fw_boot()
 * and abox_fw_stop(), a call's in abox_fw_call() and abox_fw_hangup(). For a
 * call userspace boots Calliope with the card's PCMs closed, then holds a
 * playback stream on PCM 0 (the amps) and a capture stream on PCM 1 (the
 * codec) open and running at 48 kHz S16_LE, so that DAPM powers what the
 * call needs (see abox_pcm_open()), then says "call"; "hangup" and "stop"
 * undo it. The IPC is the old SRAM mailbox of the 9810's firmware
 * (stock abox.c __abox_process_ipc and abox_irq_handler; the GPL-2.0 ztOS
 * driver snd-zrn-abox.c ipc_send, rx_one, abox_isr), not the 9820's queues.
 */

/* the call's DMA buffers in abox_rmem from ABOX_RMEM_BUFS on, at their IOVAs */
static const struct {
	bool capture;
	u8 id;
	u32 size;
} abox_bufs[] = {
	{ false, ABOX_CALL_RDMA, ABOX_CALL_BUF },	/* the call's downlink */
	{ true, ABOX_CALL_WDMA, ABOX_CALL_BUF },	/* the call's uplink */
};

static size_t abox_rmem_used(void)
{
	size_t end = ABOX_RMEM_BUFS;
	int i;

	for (i = 0; i < ARRAY_SIZE(abox_bufs); i++)
		end += abox_bufs[i].size;
	return end;
}

static struct abox_dma *abox_buf_dma(struct abox *abox, int i)
{
	return abox_bufs[i].capture ? &abox->wdma[abox_bufs[i].id]
				    : &abox->rdma[abox_bufs[i].id];
}

/*
 * A window [offset, offset + size) of the reserved region named @name in
 * memory-region-names: it has to be no-map in the DT, lie wholly inside the
 * region, and none of it may be System RAM.
 */
static int abox_rmem_window(struct device *dev, const char *name, u64 offset,
			    u64 size, struct resource *win)
{
	struct device_node *np = dev->of_node, *rnp;
	struct resource res;
	bool nomap;
	int idx, ret;

	idx = of_property_match_string(np, "memory-region-names", name);
	if (idx < 0)
		return idx;
	rnp = of_parse_phandle(np, "memory-region", idx);
	if (!rnp)
		return -EINVAL;
	nomap = of_property_read_bool(rnp, "no-map");
	of_node_put(rnp);
	ret = of_reserved_mem_region_to_resource(np, idx, &res);
	if (ret)
		return ret;

	if (!nomap) {
		dev_err(dev, "memory-region \"%s\" is not no-map\n", name);
		return -EINVAL;
	}
	if (!size || offset >= resource_size(&res) ||
	    size > resource_size(&res) - offset ||
	    !IS_ALIGNED(res.start + offset, PAGE_SIZE) ||
	    !IS_ALIGNED(size, PAGE_SIZE)) {
		dev_err(dev, "window %#llx+%#llx not inside memory-region \"%s\" %pR\n",
			offset, size, name, &res);
		return -EINVAL;
	}
	*win = DEFINE_RES_MEM_NAMED(res.start + offset, size, name);
	if (region_intersects(win->start, size, IORESOURCE_SYSTEM_RAM,
			      IORES_DESC_NONE) != REGION_DISJOINT) {
		dev_err(dev, "window %pR is System RAM\n", win);
		return -EINVAL;
	}
	return 0;
}

/* a window given as <offset size> in @prop, inside memory-region @name */
static int abox_rmem_window_prop(struct device *dev, const char *name,
				 const char *prop, struct resource *win)
{
	u32 v[2];
	int ret;

	ret = of_property_read_u32_array(dev->of_node, prop, v, 2);
	if (ret)
		return ret;
	return abox_rmem_window(dev, name, v[0], v[1], win);
}

static int abox_iommu_fault(struct iommu_domain *domain, struct device *dev,
			    unsigned long iova, int flags, void *token)
{
	struct abox *abox = token;
	const char *rw = flags & IOMMU_FAULT_WRITE ? "write" : "read";

	atomic_inc(&abox->fw.faults);
	WRITE_ONCE(abox->fw.fault_page, iova & PAGE_MASK);
	WRITE_ONCE(abox->fw.fault_flags, flags);
	/* the chip-ID page: its address and the access only, nothing of it */
	if ((iova & PAGE_MASK) == ABOX_CHIPID_PAGE)
		dev_err_ratelimited(dev, "SysMMU fault: %s in the chip-ID page %#x\n",
				    rw, ABOX_CHIPID_PAGE);
	else
		dev_err_ratelimited(dev, "SysMMU fault at IOVA %#lx (%s), Calliope PC %#010x\n",
				    iova, rw, readl(abox->sfr + ABOX_CPU_PC));
	/* logged; exynos-iommu clears it and lets the master go on */
	return 0;
}

static int abox_map(struct abox *abox, const char *name, u32 iova,
		    phys_addr_t phys, size_t size, int prot)
{
	struct abox_map *m;
	int ret;

	if (WARN_ON(abox->num_maps == ABOX_NUM_MAPS))
		return -ENOSPC;
	ret = iommu_map(abox->domain, iova, phys, size, prot, GFP_KERNEL);
	if (ret) {
		dev_err(abox->dev, "SysMMU map %s %#x -> %pa +%#zx: %d\n",
			name, iova, &phys, size, ret);
		return ret;
	}
	m = &abox->maps[abox->num_maps++];
	m->name = name;
	m->iova = iova;
	m->phys = phys;
	m->size = size;
	m->prot = prot;
	return 0;
}

/*
 * Conditions for letting Calliope go: the driver's own domain attached,
 * SysMMU_AUD powered (runtime-suspended it is disabled, and passes the
 * A-Box's addresses through untranslated) and every window in place.
 */
static int abox_fw_check_domain(struct abox *abox)
{
	int i;

	if (!abox->domain || !abox->attached ||
	    iommu_get_domain_for_dev(abox->dev) != abox->domain) {
		dev_err(abox->dev, "the SysMMU domain is not attached\n");
		return -ENODEV;
	}
	/* exynos-iommu enables it on pm_runtime_active(); force-suspended is off */
	if (!abox->sysmmu || !pm_runtime_active(abox->sysmmu) ||
	    pm_runtime_status_suspended(abox->sysmmu)) {
		dev_err(abox->dev, "SysMMU_AUD is suspended (bypass)\n");
		return -EIO;
	}
	for (i = 0; i < abox->num_maps; i++) {
		const struct abox_map *m = &abox->maps[i];
		phys_addr_t last = m->size - PAGE_SIZE;

		if (iommu_iova_to_phys(abox->domain, m->iova) != m->phys ||
		    iommu_iova_to_phys(abox->domain, m->iova + last) !=
		    m->phys + last) {
			dev_err(abox->dev, "SysMMU window %s at %#x is not mapped\n",
				m->name, m->iova);
			return -EFAULT;
		}
	}
	return 0;
}

static void abox_domain_release(void *data)
{
	struct abox *abox = data;

	/* a core that may run would see the bare bus behind a detached SysMMU */
	if (abox->fw.core_maybe_on) {
		dev_crit(abox->dev, "Calliope may still run: SysMMU domain left attached\n");
		return;
	}
	if (abox->attached)
		iommu_detach_device(abox->domain, abox->dev);
	abox->attached = false;
	iommu_domain_free(abox->domain);
	abox->domain = NULL;
}

/*
 * SysMMU_AUD follows the A-Box's runtime PM through its device link, and is
 * disabled (bypass) while runtime-suspended. Keep the A-Box runtime-active
 * for as long as the driver is bound, so that the SysMMU translates.
 */
static void abox_sysmmu_release(void *data)
{
	struct abox *abox = data;

	pm_runtime_disable(abox->dev);
	pm_runtime_set_suspended(abox->dev);
	pm_runtime_put_noidle(abox->dev);
	put_device(abox->sysmmu);
}

static int abox_sysmmu_hold(struct abox *abox)
{
	struct device *dev = abox->dev;
	struct platform_device *pdev;
	struct device_node *np;
	struct resource *res;
	int ret;

	np = of_parse_phandle(dev->of_node, "iommus", 0);
	pdev = np ? of_find_device_by_node(np) : NULL;
	of_node_put(np);
	if (!pdev)
		return dev_err_probe(dev, -ENODEV, "no SysMMU device\n");
	abox->sysmmu = &pdev->dev;

	/* its MMU_CTRL, read back before Calliope is let go (exynos-iommu's) */
	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	abox->sysmmu_ctrl = res ? devm_ioremap(dev, res->start, SZ_4K) : NULL;
	if (!abox->sysmmu_ctrl) {
		put_device(abox->sysmmu);
		return dev_err_probe(dev, -ENOMEM, "SysMMU registers\n");
	}

	pm_runtime_get_noresume(dev);
	ret = pm_runtime_set_active(dev);	/* resumes the SysMMU */
	if (ret) {
		pm_runtime_put_noidle(dev);
		put_device(abox->sysmmu);
		return dev_err_probe(dev, ret, "SysMMU not resumed\n");
	}
	pm_runtime_enable(dev);
	return devm_add_action_or_reset(dev, abox_sysmmu_release, abox);
}

/*
 * The driver's own domain, built at probe and attached only for Calliope
 * (abox_domain_attach()): abox_rmem's windows (firmware DRAM, IVA and the
 * call's DMA buffers), VSS, its parameters and the chip-ID page. All mapped
 * before it is ever attached, so the SysMMU starts translating with every
 * window in place.
 */
static int abox_domain_setup(struct abox *abox, const struct resource *rmem)
{
	struct device *dev = abox->dev;
	const int rw = IOMMU_READ | IOMMU_WRITE;
	phys_addr_t pa;
	size_t off;
	int i, ret;

	abox->rmem_phys = rmem->start;
	abox->rmem = devm_memremap(dev, rmem->start, resource_size(rmem),
				   MEMREMAP_WC);
	if (IS_ERR(abox->rmem))
		return dev_err_probe(dev, PTR_ERR(abox->rmem), "abox_rmem\n");

	abox->domain = iommu_paging_domain_alloc(dev);
	if (IS_ERR(abox->domain)) {
		ret = PTR_ERR(abox->domain);
		abox->domain = NULL;
		return dev_err_probe(dev, ret, "no SysMMU domain\n");
	}
	ret = devm_add_action_or_reset(dev, abox_domain_release, abox);
	if (ret)
		return ret;
	iommu_set_fault_handler(abox->domain, abox_iommu_fault, abox);

	ret = abox_map(abox, "dram", IOVA_DRAM_FIRMWARE,
		       abox->rmem_phys + ABOX_RMEM_DRAM, DRAM_FIRMWARE_SIZE, rw);
	ret = ret ?: abox_map(abox, "iva", IOVA_IVA_FIRMWARE,
			      abox->rmem_phys + ABOX_RMEM_IVA,
			      IVA_FIRMWARE_SIZE, rw);
	for (i = 0, off = ABOX_RMEM_BUFS; !ret && i < ARRAY_SIZE(abox_bufs);
	     off += abox_bufs[i++].size) {
		struct abox_dma *dma = abox_buf_dma(abox, i);

		dma->buf = abox->rmem + off;
		dma->buf_phys = abox->rmem_phys + off;
		dma->buf_size = abox_bufs[i].size;
		dma->iova = abox_bufs[i].capture ? IOVA_WDMA_BUFFER(dma->id)
						 : IOVA_RDMA_BUFFER(dma->id);
		ret = abox_map(abox, abox_bufs[i].capture ? "wdma" : "rdma",
			       dma->iova, dma->buf_phys, dma->buf_size, rw);
	}
	if (!ret) {
		ret = abox_map(abox, "vss", IOVA_VSS_FIRMWARE, abox->vss.start,
			       resource_size(&abox->vss), rw);
		ret = ret ?: abox_map(abox, "vparam", IOVA_VSS_PARAMETER,
				      abox->vparam.start,
				      resource_size(&abox->vparam), rw);
		if (!ret && chipid_map)
			ret = abox_map(abox, "chipid", ABOX_CHIPID_PAGE,
				       ABOX_CHIPID_PAGE, PAGE_SIZE, IOMMU_READ);
	}
	if (ret)
		return ret;

	pa = abox->rmem_phys;
	dev_info(dev, "SysMMU_AUD: own domain for Calliope, abox_rmem %pa, %u windows\n",
		 &pa, abox->num_maps);
	return 0;
}

/*
 * Condition 2 for letting Calliope go: SysMMU_AUD's MMU_CTRL, read back,
 * says it translates (exynos-iommu's CTRL_ENABLE), whatever the software
 * state says.
 */
static int abox_fw_check_sysmmu(struct abox *abox)
{
	u32 ctrl = readl(abox->sysmmu_ctrl + SYSMMU_MMU_CTRL);

	if (ctrl != SYSMMU_CTRL_ENABLE) {
		dev_err(abox->dev, "SysMMU_AUD MMU_CTRL %#x, not translating (%#x)\n",
			ctrl, SYSMMU_CTRL_ENABLE);
		return -EIO;
	}
	return 0;
}

/* the driver's own domain in place of the identity, then checked */
static int abox_domain_attach(struct abox *abox)
{
	int ret;

	if (!abox->attached) {
		ret = iommu_attach_device(abox->domain, abox->dev);
		if (ret) {
			dev_err(abox->dev, "SysMMU domain not attached: %d\n", ret);
			return ret;
		}
		abox->attached = true;
	}
	return abox_fw_check_domain(abox);
}

/* back to the identity: only with the core confirmed off, the DMAs stopped */
static void abox_domain_detach(struct abox *abox)
{
	if (!abox->attached || WARN_ON(abox->fw.core_maybe_on))
		return;
	iommu_detach_device(abox->domain, abox->dev);
	abox->attached = false;
}

/* ---- IPC: the SRAM mailbox ---------------------------------------------- */

/*
 * One message: written whole into the TX box, TX_ACK set, and Calliope's
 * software interrupt number ipcid raised on the A-Box GIC; Calliope clears
 * TX_ACK when it has taken it. 10 ms per try, 10 tries (stock IPC_RETRY;
 * ztOS ipc_send). Process context only.
 */
static int abox_ipc_send(struct abox *abox, const u32 *words, unsigned int n)
{
	unsigned int i, try;
	u32 ack;
	int ret = -ETIMEDOUT;

	if (WARN_ON(n < 3 || n > ABOX_IPC_MSG_WORDS))
		return -EINVAL;

	mutex_lock(&abox->fw.tx_lock);
	if (!READ_ONCE(abox->fw.booted)) {
		ret = -ENODEV;
		goto out;
	}
	for (try = 0; try < ABOX_IPC_TRIES; try++) {
		for (i = 0; i < ABOX_IPC_MSG_WORDS; i++)
			writel_relaxed(i < n ? words[i] : 0,
				       abox->sram + ABOX_IPC_TX + 4 * i);
		writel(1, abox->sram + ABOX_IPC_TX_ACK);
		writel(ABOX_GICD_SGIR_CPU0 | (words[0] & 0xf),
		       abox->gicd + ABOX_GICD_SGIR);
		ret = readl_poll_timeout(abox->sram + ABOX_IPC_TX_ACK, ack, !ack,
					 100, ABOX_IPC_TIMEOUT_US);
		if (!ret)
			break;
		abox->fw.tx_retries++;
	}
	if (ret) {
		writel(0, abox->sram + ABOX_IPC_TX_ACK);
		abox->fw.tx_fail++;
		dev_err_ratelimited(abox->dev, "Calliope did not take message %u/%#x\n",
				    words[0], words[2]);
	} else {
		abox->fw.tx_count++;
	}
out:
	mutex_unlock(&abox->fw.tx_lock);
	return ret;
}

static int abox_ipc_system(struct abox *abox, u32 type, u32 p1, u32 p2, u32 p3)
{
	const u32 m[] = { IPC_SYSTEM, 0, type, p1, p2, p3 };

	return abox_ipc_send(abox, m, ARRAY_SIZE(m));
}

/* stock abox_sample_rate_put_ipc / abox_sif_format_put_ipc */
static int abox_ipc_config(struct abox *abox, u32 type, u32 p1, u32 p2)
{
	const u32 m[] = { IPC_ABOX_CONFIG, 0, type, p1, p2 };

	return abox_ipc_send(abox, m, ARRAY_SIZE(m));
}

/* ztOS dma_msg: the DMA's number as task and as channel */
static int abox_ipc_pcm(struct abox *abox, u32 ipc, u32 ch, u32 type,
			u32 a, u32 b, u32 c)
{
	const u32 m[] = { ipc, ch, type, ch, a, b, c };

	return abox_ipc_send(abox, m, ARRAY_SIZE(m));
}

static unsigned long abox_pll_aud_rate(void __iomem *cmu)
{
	u32 con0 = readl(cmu + CMU_PLL_CON0_PLL_AUD);
	u32 con3 = readl(cmu + CMU_PLL_CON3_PLL_AUD);
	unsigned int p = FIELD_GET(CMU_PLL_P, con0);
	s64 num;

	if (!(con0 & CMU_PLL_MUX_SEL))
		return OSCCLK_RATE;		/* the PLL mux on FIN */
	if (!(con0 & CMU_PLL_ENABLE) || !p)
		return 0;
	num = (s64)FIELD_GET(CMU_PLL_M, con0) * 65536 +
	      (s16)FIELD_GET(CMU_PLL_K, con3);
	if (num <= 0)
		return 0;
	return div_u64((u64)OSCCLK_RATE * num,
		       (65536U * p) << FIELD_GET(CMU_PLL_S, con0));
}

/*
 * The clock Calliope runs at, from CMU_AUD: MUX_HCHGEN_CLK_AUD_CPU <-
 * MUX_CLK_AUD_CPU <- DIV_CLK_AUD_PLL <- PLL_AUD (stock cmucal-node.c). When
 * MUX_CLK_AUD_CPU takes CMU_TOP's CLKCMU_AUD_CPU instead, the rate is not
 * readable here: *exact says so, and DIV_CLK_AUD_PLL's is returned (ztOS's
 * reading).
 */
static unsigned long abox_fw_cpu_rate(struct abox *abox, bool *exact)
{
	void __iomem *cmu = abox->fw.cmu;
	unsigned long pll = abox_pll_aud_rate(cmu);
	u32 hch = readl(cmu + CMU_MUX_HCHGEN_CLK_AUD_CPU);
	u32 mux = readl(cmu + CMU_MUX_CLK_AUD_CPU);
	u32 user = readl(cmu + CMU_MUX_CLKCMU_AUD_CPU_USER);
	u32 div = FIELD_GET(CMU_DIV_PLL_RATIO,
			    readl(cmu + CMU_DIV_CLK_AUD_PLL));

	*exact = true;
	if (FIELD_GET(CMU_HCHGEN_SELECT, hch) == 1)
		return OSCCLK_RATE;
	if (!FIELD_GET(CMU_HCHGEN_SELECT, hch) && (mux & CMU_MUX_SELECT) &&
	    !(user & CMU_USER_MUX_SEL))
		return OSCCLK_RATE;
	if (FIELD_GET(CMU_HCHGEN_SELECT, hch) || (mux & CMU_MUX_SELECT))
		*exact = false;
	return pll / (div + 1);
}

static u32 abox_fw_told_hz(struct abox *abox)
{
	unsigned long hz = READ_ONCE(fw_cpu_hz);
	bool exact;

	if (hz)
		return hz;
	/* the level dvfs_aud runs Calliope at, once one has been set */
	hz = abox->fw.aud_clk ? clk_get_rate(abox->fw.aud_clk) : 0;
	if (hz)
		return hz;
	hz = abox_fw_cpu_rate(abox, &exact);
	if (!exact)
		dev_warn_once(abox->dev, "Calliope's clock is not from DIV_CLK_AUD_PLL (CPU mux %#x, HCHGEN %#x): telling %lu Hz\n",
			      readl(abox->fw.cmu + CMU_MUX_CLK_AUD_CPU),
			      readl(abox->fw.cmu + CMU_MUX_HCHGEN_CLK_AUD_CPU),
			      hz);
	return hz;
}

/*
 * CHANGED_GEAR, as ztOS gear_tell and stock abox_notify_cpu_gear: the
 * firmware asks for a gear and keeps time by the clock it is told, the rate
 * dvfs_aud runs at (or, without it, what CMU_AUD says).
 */
static int abox_fw_tell_gear(struct abox *abox)
{
	u64 now = local_clock();
	u32 nsec = do_div(now, NSEC_PER_SEC);
	u32 hz = abox_fw_told_hz(abox);
	int ret;

	ret = abox_ipc_system(abox, ABOX_CHANGED_GEAR, hz, (u32)now, nsec);
	if (!ret) {
		abox->fw.gear_answers++;
		WRITE_ONCE(abox->fw.gear_hz, hz);
	}
	return ret;
}

/* one requester's gear, from any context (stock abox_request_cpu_gear) */
static void abox_fw_gear_request(struct abox *abox, u32 id, u32 gear)
{
	struct abox_fw *fw = &abox->fw;
	unsigned long flags;
	int i, free = -1;

	spin_lock_irqsave(&fw->gear_req_lock, flags);
	for (i = 0; i < ABOX_GEAR_REQS; i++) {
		if (fw->gear_reqs[i].id == id)
			break;
		if (!fw->gear_reqs[i].id && free < 0)
			free = i;
	}
	if (i == ABOX_GEAR_REQS)
		i = free;
	if (i >= 0) {
		fw->gear_reqs[i].id = id;
		fw->gear_reqs[i].gear = gear;
	}
	spin_unlock_irqrestore(&fw->gear_req_lock, flags);
	if (i < 0)
		dev_err_ratelimited(abox->dev, "gear %u from %#x: no room\n",
				    gear, id);
}

/* the level the requests want, in kHz (stock abox_change_cpu_gear) */
static u32 abox_fw_gear_wanted(struct abox *abox)
{
	static const u32 khz[] = { 1180000, 800000, 590000, 394000 };
	struct abox_fw *fw = &abox->fw;
	u32 gear = U32_MAX;
	unsigned long flags;
	int i;

	spin_lock_irqsave(&fw->gear_req_lock, flags);
	for (i = 0; i < ABOX_GEAR_REQS; i++)
		if (fw->gear_reqs[i].id && fw->gear_reqs[i].gear < gear)
			gear = fw->gear_reqs[i].gear;
	spin_unlock_irqrestore(&fw->gear_req_lock, flags);
	gear = max(gear, 1U);
	return gear <= ARRAY_SIZE(khz) ? khz[gear - 1] : 0;
}

/*
 * The level set through the APM (s9p-acpm's dvfs_aud, rounded up to one of
 * the phone's fvmap levels; 0, none wanted, the lowest of them). On failure
 * the old level stays, and is what Calliope is told.
 */
static void abox_fw_gear_apply(struct abox *abox)
{
	struct abox_fw *fw = &abox->fw;
	u32 khz;
	int ret;

	if (!fw->aud_clk)
		return;
	mutex_lock(&fw->gear_lock);
	khz = abox_fw_gear_wanted(abox);
	if (khz != fw->gear_khz) {
		ret = clk_set_rate(fw->aud_clk, (unsigned long)khz * 1000);
		if (ret)
			dev_warn_ratelimited(abox->dev, "dvfs_aud to %u kHz: %d\n",
					     khz, ret);
		else
			fw->gear_khz = khz;
	}
	mutex_unlock(&fw->gear_lock);
}

/* every request set and then answered, once Calliope may be told */
static void abox_fw_gear_work(struct work_struct *work)
{
	struct abox *abox = container_of(work, struct abox, fw.gear_work);

	abox_fw_gear_apply(abox);
	if (!READ_ONCE(abox->fw.gear_ok))
		return;		/* answered once it has been resumed */
	while (atomic_add_unless(&abox->fw.gear_unanswered, -1, 0))
		abox_fw_tell_gear(abox);
}

/* every request let go, and the level with them (stock's at disable) */
static void abox_fw_gear_release(struct abox *abox)
{
	struct abox_fw *fw = &abox->fw;
	unsigned long flags;

	spin_lock_irqsave(&fw->gear_req_lock, flags);
	memset(fw->gear_reqs, 0, sizeof(fw->gear_reqs));
	spin_unlock_irqrestore(&fw->gear_req_lock, flags);
	atomic_set(&fw->gear_unanswered, 0);
	abox_fw_gear_apply(abox);
}

/* one message from the RX box (stock abox_irq_handler, ztOS rx_one) */
static void abox_fw_rx(struct abox *abox, const u32 *m)
{
	struct abox_fw *fw = &abox->fw;
	u32 id = m[0], type = m[2];

	fw->rx_count++;
	/* the call DMAs' periods: counted, not logged */
	if ((id == IPC_PCMPLAYBACK || id == IPC_PCMCAPTURE) &&
	    type == PCM_PLTDAI_POINTER) {
		fw->pointers[id == IPC_PCMCAPTURE]++;
		return;
	}

	spin_lock(&fw->rx_lock);
	memcpy(fw->rx_log[fw->rx_head++ % ABOX_RX_LOG], m,
	       sizeof(fw->rx_log[0]));
	spin_unlock(&fw->rx_lock);

	if (id == IPC_SYSTEM && type == ABOX_BOOT_DONE) {
		WRITE_ONCE(fw->version, m[5]);
		complete(&fw->boot_done);
		return;
	}
	if (id == IPC_SYSTEM && type == ABOX_CHANGE_GEAR) {
		/* param1 the gear, param2 who asks (stock abox_request_cpu_gear) */
		WRITE_ONCE(fw->gear_req, m[3]);
		WRITE_ONCE(fw->gear_id, m[4]);
		fw->gear_asks++;
		abox_fw_gear_request(abox, m[4], m[3]);
		atomic_inc(&fw->gear_unanswered);
		schedule_work(&fw->gear_work);
		return;
	}
	dev_info_ratelimited(abox->dev, "Calliope: message %u/%#x %08x %08x %08x\n",
			     id, type, m[3], m[4], m[5]);
}

/*
 * The A-Box GIC's line to the AP (SPI 76): acknowledged on the A-Box GIC
 * (IAR, EOI, and DIR for its SGIs, as stock abox_gic.c and ztOS abox_isr),
 * then the RX box read if Calliope has filled it.
 */
static irqreturn_t abox_fw_irq(int irq, void *data)
{
	struct abox *abox = data;
	irqreturn_t ret = IRQ_NONE;
	u32 m[ABOX_RX_WORDS];
	int i;

	for (i = 0; i < 32; i++) {
		u32 iar = readl(abox->gicc + ABOX_GICC_IAR);
		u32 intid = FIELD_GET(ABOX_GIC_INTID, iar);

		if (intid >= 1020)
			break;
		writel(iar, abox->gicc + ABOX_GICC_EOIR);
		if (intid < 16)
			writel(iar, abox->gicc + ABOX_GICC_DIR);
		abox->fw.irq_count++;
		ret = IRQ_HANDLED;
	}

	if (readl(abox->sram + ABOX_IPC_RX_ACK)) {
		for (i = 0; i < ABOX_RX_WORDS; i++)
			m[i] = readl(abox->sram + ABOX_IPC_RX + 4 * i);
		/* once acknowledged, Calliope may reuse the box */
		writel(0, abox->sram + ABOX_IPC_RX_ACK);
		abox_fw_rx(abox, m);
		ret = IRQ_HANDLED;
	}
	return ret;
}

static void abox_fw_irq_on(struct abox *abox, bool on)
{
	if (abox->fw.irq_on == on)
		return;
	abox->fw.irq_on = on;
	if (on)
		enable_irq(abox->irq);
	else
		disable_irq(abox->irq);
}

/* ---- boot and stop ------------------------------------------------------ */

/* a byte of the firmware's version word, printable */
static char abox_fw_char(u32 v)
{
	v &= 0xff;
	return isprint(v) ? v : '?';
}

static void abox_fw_set_state(struct abox *abox, enum abox_fw_state state)
{
	unsigned long flags;

	spin_lock_irqsave(&abox->lock, flags);
	abox->fw.state = state;
	spin_unlock_irqrestore(&abox->lock, flags);
}

/* the core held in reset and unpowered (ztOS core_off; stock abox_cpu_*) */
static int abox_fw_core_off(struct abox *abox)
{
	u32 st = 0;
	int i;

	regmap_update_bits(abox->pmu, PMU_ABOX_CPU_OPTION,
			   PMU_ABOX_CPU_OPTION_ENABLE, 0);
	regmap_update_bits(abox->pmu, PMU_ABOX_CPU_CONFIGURATION,
			   PMU_ABOX_CPU_LOCAL_PWR_CFG, 0);
	for (i = 0; i < 100; i++) {
		regmap_read(abox->pmu, PMU_ABOX_CPU_STATUS, &st);
		if (!(st & PMU_ABOX_CPU_STATUS_ON)) {
			abox->fw.core_maybe_on = false;
			return 0;
		}
		usleep_range(1000, 2000);
	}
	abox->fw.core_maybe_on = true;
	dev_err(abox->dev, "Calliope did not power off (CPU status %#x)\n", st);
	return -ETIMEDOUT;
}

/*
 * The A-Box registers Calliope may change, kept from before it is let go
 * (boot step 0) and put back once it is confirmed off: it leaves sample
 * banks, UAIF0's mic side, an RDMA's SBANK_LIMIT and WDMA2 on an SRAM
 * buffer behind, and media then played distorted. The system
 * configuration, the routing, SPUS and SPUM (not their flush triggers,
 * CTRL2/3), the sample banks, the SIFS counts, the Q-channels, the UAIFs,
 * and every DMA's set-up registers (0x00-0x20, not its status). After a
 * power cycle of the AUD block the same list brings direct mode's state
 * back over the reset values. The SPUM sample banks from 0x320 are taken
 * 16 words long, as SPUS's: only what changed is written back.
 */
static const struct {
	u16 reg, words;
} abox_fw_saved[] = {
	{ ABOX_SYSTEM_CONFIG0, 3 },		/* and REMAP_MASK, REMAP_ADDR */
	{ ABOX_DYN_CLOCK_OFF, 1 },
	{ ABOX_QCHANNEL_DISABLE, 1 },
	{ ABOX_ROUTE_CTRL0, 3 },		/* ROUTE_CTRL0-2 */
	{ ABOX_SPUS_CTRL0, 2 },
	{ ABOX_SPUS_SBANK_RDMA(0), 16 },	/* SBANK_RDMA0-7, SBANK_ASRC0-7 */
	{ ABOX_SPUS_SIFS_CNT0, 2 },		/* SIFS_CNT0-1 */
	{ ABOX_SPUM_CTRL0, 2 },
	{ ABOX_SPUM_SBANK_BASE, 16 },
	{ ABOX_UAIF_CTRL0(0), 2 },		/* each UAIF's CTRL0, CTRL1 */
	{ ABOX_UAIF_CTRL0(1), 2 },
	{ ABOX_UAIF_CTRL0(2), 2 },
	{ ABOX_UAIF_CTRL0(3), 2 },
};

static struct abox_dma *abox_fw_dma(struct abox *abox, int i)
{
	return i < ABOX_NUM_RDMA ? &abox->rdma[i] : &abox->wdma[i - ABOX_NUM_RDMA];
}

static void abox_fw_save(struct abox *abox)
{
	struct abox_fw *fw = &abox->fw;
	int i, j;

	/* again after a core left on: the first snapshot is the one */
	if (fw->sfr_saved)
		return;
	for (i = 0; i < ARRAY_SIZE(abox_fw_saved); i++)
		for (j = 0; j < abox_fw_saved[i].words; j++) {
			u32 reg = abox_fw_saved[i].reg + 4 * j;

			fw->sfr_save[reg / 4] = readl(abox->sfr + reg);
		}
	for (i = 0; i < ARRAY_SIZE(fw->dma_save); i++)
		for (j = 0; j < ABOX_DMA_SAVE_WORDS; j++)
			fw->dma_save[i][j] = readl(abox_fw_dma(abox, i)->base + 4 * j);
	fw->sfr_saved = true;
}

/* any DMA Calliope left enabled, stopped while still translated */
static void abox_fw_dmas_off(struct abox *abox)
{
	int i;

	for (i = 0; i < ABOX_NUM_RDMA + ABOX_NUM_WDMA; i++) {
		struct abox_dma *dma = abox_fw_dma(abox, i);

		if (!(readl(dma->base + DMA_CTRL0) & DMA_CTRL0_ENABLE))
			continue;
		dma_update(dma, DMA_CTRL0, DMA_CTRL0_ENABLE, 0);
		if (abox_dma_wait_progress(dma, false)) {
			/* abox_dma_barrier(): toggle enable to force it off */
			dma_update(dma, DMA_CTRL0, DMA_CTRL0_ENABLE,
				   DMA_CTRL0_ENABLE);
			dma_update(dma, DMA_CTRL0, DMA_CTRL0_ENABLE, 0);
		}
		dev_info(abox->dev, "Calliope left %cDMA%u running: stopped\n",
			 dma->capture ? 'W' : 'R', dma->id);
	}
}

/* abox_fw_save()'s registers back, the DMAs first and never enabled */
static void abox_fw_restore(struct abox *abox)
{
	struct abox_fw *fw = &abox->fw;
	unsigned int changed = 0;
	int i, j;

	if (!fw->sfr_saved)
		return;
	for (i = 0; i < ARRAY_SIZE(fw->dma_save); i++) {
		void __iomem *base = abox_fw_dma(abox, i)->base;
		u32 v;

		for (j = ABOX_DMA_SAVE_WORDS - 1; j >= 0; j--) {
			v = fw->dma_save[i][j];
			if (!j)
				v &= ~DMA_CTRL0_ENABLE;
			if (readl(base + 4 * j) == v)
				continue;
			writel(v, base + 4 * j);
			changed++;
		}
	}
	for (i = 0; i < ARRAY_SIZE(abox_fw_saved); i++)
		for (j = 0; j < abox_fw_saved[i].words; j++) {
			u32 reg = abox_fw_saved[i].reg + 4 * j;
			u32 v = readl(abox->sfr + reg);

			if (v == fw->sfr_save[reg / 4])
				continue;
			dev_dbg(abox->dev, "SFR %#06x: %08x back to %08x\n", reg,
				v, fw->sfr_save[reg / 4]);
			writel(fw->sfr_save[reg / 4], abox->sfr + reg);
			changed++;
		}
	fw->sfr_saved = false;
	fw->call_routed = false;	/* its registers are among these */
	dev_info(abox->dev, "A-Box registers as before Calliope (%u put back)\n",
		 changed);
}

/*
 * ---- the AUD block's power cycle (aud_power_cycle) ----------------------
 *
 * Stock's blkpwr_aud power domain (cal-if flexpmu_cal_local_exynos9810.h
 * aud_save/aud_off/aud_on, pmucal_local.c pmucal_local_disable/_enable),
 * as ztOS does it (snd-zrn-abox.c aud_power_cycle, dsp_recover): CMU_AUD's
 * and SYSREG_AUD's registers in stock's aud_save list saved, the TZPC saved
 * through the secure monitor, the block off and on through the PMU, the TZPC
 * restored, the registers written back in the list's order with PLL_AUD's
 * lock awaited. Around it, as stock's abox_disable/abox_enable: the pins to
 * their idle state and back, MISC_CON, the pads released. Before the block
 * goes, nothing of it may be reached any more: the A-Box interrupt off
 * (synchronously), the domain detached, so that exynos-iommu disables
 * SysMMU_AUD and its fault interrupt stays quiet, and the A-Box GIC off.
 * While the block is off the core is held off in the PMU again.
 *
 * Only with nothing running: the core confirmed off, every DMA stopped,
 * DRAM access off, no stream open. ztOS kept its core in WFI for this and
 * found that the block did not power down under a core held off before it:
 * then this fails, the block reporting it is still on, and Calliope is not
 * booted again. The A-Box's own registers are the caller's to bring back
 * (abox_fw_restore()); the next boot attaches the domain and turns the
 * interrupt on again.
 */
static const struct {
	bool sysreg;			/* SYSREG_AUD, else CMU_AUD */
	u16 reg;
	u32 mask;
} abox_aud_saved[] = {
	{ false, 0x0000, U32_MAX },	/* PLL_LOCKTIME_PLL_AUD */
	{ false, 0x0144, U32_MAX },	/* PLL_CON1-4_PLL_AUD */
	{ false, 0x0168, U32_MAX },
	{ false, 0x018c, U32_MAX },
	{ false, 0x01b0, U32_MAX },
	{ false, 0x1830, U32_MAX },	/* DIV_CLK_AUD_UAIF3 */
	{ false, 0x182c, U32_MAX },	/* DIV_CLK_AUD_UAIF2 */
	{ false, 0x1828, U32_MAX },	/* DIV_CLK_AUD_UAIF1 */
	{ false, 0x1824, U32_MAX },	/* DIV_CLK_AUD_UAIF0 */
	{ false, 0x1820, U32_MAX },	/* DIV_CLK_AUD_PLL */
	{ false, 0x181c, U32_MAX },	/* DIV_CLK_AUD_DSIF */
	{ false, 0x1818, U32_MAX },	/* DIV_CLK_AUD_DMIC */
	{ false, 0x1814, U32_MAX },	/* DIV_CLK_AUD_CPU_PCLKDBG */
	{ false, 0x1810, U32_MAX },	/* DIV_CLK_AUD_CPU_ATCLK */
	{ false, 0x180c, U32_MAX },	/* DIV_CLK_AUD_CPU_ACLK */
	{ false, 0x1808, U32_MAX },	/* DIV_CLK_AUD_BUSP */
	{ false, 0x1804, U32_MAX },	/* DIV_CLK_AUD_BUS */
	{ false, 0x1800, U32_MAX },	/* DIV_CLK_AUD_AUDIF */
	{ false, 0x1014, U32_MAX },	/* MUX_HCHGEN_CLK_AUD_CPU */
	{ false, 0x1010, U32_MAX },	/* MUX_CLK_AUD_UAIF3-0 */
	{ false, 0x100c, U32_MAX },
	{ false, 0x1008, U32_MAX },
	{ false, 0x1004, U32_MAX },
	{ false, 0x1000, U32_MAX },	/* MUX_CLK_AUD_CPU */
	{ false, 0x0100, U32_MAX },	/* MUX_CLKCMU_AUD_CPU_USER */
	{ false, 0x0120, U32_MAX },	/* PLL_CON0_PLL_AUD, then its lock */
	{ false, 0x0850, U32_MAX },	/* AUD_HCHGEN_CLKMUX */
	{ false, 0x306c, U32_MAX },	/* QCH_CON_WDT_AUD ... _ABOX_QCH_ACLK */
	{ false, 0x3068, U32_MAX },
	{ false, 0x3064, U32_MAX },
	{ false, 0x3060, U32_MAX },
	{ false, 0x305c, U32_MAX },
	{ false, 0x3058, U32_MAX },
	{ false, 0x3054, U32_MAX },
	{ false, 0x3050, U32_MAX },
	{ false, 0x304c, U32_MAX },
	{ false, 0x3048, U32_MAX },
	{ false, 0x3044, U32_MAX },
	{ false, 0x3040, U32_MAX },
	{ false, 0x303c, U32_MAX },
	{ false, 0x3038, U32_MAX },
	{ false, 0x3034, U32_MAX },
	{ false, 0x3030, U32_MAX },
	{ false, 0x302c, U32_MAX },
	{ false, 0x3028, U32_MAX },
	{ false, 0x3024, U32_MAX },
	{ false, 0x3008, U32_MAX },	/* DMYQCH_CON_DMIC, _DFTMUX_AUD, _DUMMY */
	{ false, 0x3004, U32_MAX },
	{ false, 0x3000, U32_MAX },
	{ false, 0x0800, GENMASK(29, 28) },	/* AUD_CMU_AUD_CONTROLLER_OPTION */
	{ true, 0x0104, U32_MAX },	/* BUS_COMPONENT_DRCG_EN */
	{ true, 0x0300, U32_MAX },	/* SNPS_EMA */
};

static void __iomem *abox_aud_reg(struct abox *abox, int i)
{
	return (abox_aud_saved[i].sysreg ? abox->sysreg : abox->cmu) +
	       abox_aud_saved[i].reg;
}

/* the caller has DRAM access off and its DMAs stopped (abox_fw_dmas_off()) */
static int abox_aud_power_cycle(struct abox *abox)
{
	unsigned long tzpc = abox->sysreg_phys + SYSREG_AUD_TZPC;
	u32 saved[ARRAY_SIZE(abox_aud_saved)], st = 0;
	struct arm_smccc_res res;
	bool off;
	int i, ret;

	if (!abox->cmu || !abox->pins_sleep) {
		dev_err(abox->dev, "no AUD power cycle without samsung,cmu-bringup and a \"sleep\" pin state\n");
		return -ENODEV;
	}
	regmap_read(abox->pmu, PMU_ABOX_CPU_STATUS, &st);
	if (abox->fw.core_maybe_on || (st & PMU_ABOX_CPU_STATUS_ON)) {
		dev_err(abox->dev, "Calliope not confirmed off: no AUD power cycle\n");
		return -EBUSY;
	}
	for (i = 0; i < ABOX_NUM_RDMA + ABOX_NUM_WDMA; i++)
		if (readl(abox_fw_dma(abox, i)->base + DMA_STATUS) &
		    DMA_STATUS_PROGRESS) {
			dev_err(abox->dev, "a DMA runs: no AUD power cycle\n");
			return -EBUSY;
		}

	for (i = 0; i < ARRAY_SIZE(abox_aud_saved); i++)
		saved[i] = readl(abox_aud_reg(abox, i)) & abox_aud_saved[i].mask;

	/* 1: the pins idle (stock abox_disable) */
	pinctrl_select_state(abox->pinctrl, abox->pins_sleep);
	/* 2: the A-Box interrupt off, a running handler waited for */
	abox_fw_irq_on(abox, false);
	/* 3: the domain detached: exynos-iommu disables SysMMU_AUD */
	abox_domain_detach(abox);
	/* 4: the A-Box GIC off (ztOS dsp_recover) */
	writel(0, abox->gicd + ABOX_GICD_CTLR);

	/* 5 */
	arm_smccc_smc(ABOX_SMC_PD_ONOFF, ABOX_PD_SAVE, tzpc, 0, 0, 0, 0, 0, &res);
	if (res.a0) {
		/* nothing is off yet */
		dev_err(abox->dev, "AUD TZPC not saved (%#lx): no power cycle\n",
			res.a0);
		ret = -EIO;
		goto pins;
	}

	/* 6: off, the core held off meanwhile, on */
	regmap_update_bits(abox->pmu, PMU_AUD_CONFIGURATION, PMU_AUD_LOCAL_PWR, 0);
	off = !regmap_read_poll_timeout(abox->pmu, PMU_AUD_STATUS, st,
					!(st & PMU_AUD_STATUS_ON), 10, 10000);
	if (!off)
		dev_err(abox->dev, "AUD block did not power off (status %#x)\n", st);
	/* the core held off while the block is off: it stays off after */
	regmap_update_bits(abox->pmu, PMU_ABOX_CPU_OPTION,
			   PMU_ABOX_CPU_OPTION_ENABLE, 0);
	regmap_update_bits(abox->pmu, PMU_ABOX_CPU_CONFIGURATION,
			   PMU_ABOX_CPU_LOCAL_PWR_CFG, 0);

	regmap_update_bits(abox->pmu, PMU_AUD_CONFIGURATION, PMU_AUD_LOCAL_PWR,
			   PMU_AUD_LOCAL_PWR);
	if (regmap_read_poll_timeout(abox->pmu, PMU_AUD_STATUS, st,
				     (st & PMU_AUD_STATUS_ON) == PMU_AUD_STATUS_ON,
				     10, 10000)) {
		abox->aud_dead = true;
		dev_crit(abox->dev, "AUD block did not power on (status %#x): the A-Box is left alone\n",
			 st);
		return -EIO;
	}
	/* 7 */
	arm_smccc_smc(ABOX_SMC_PD_ONOFF, ABOX_PD_RESTORE, tzpc, 0, 0, 0, 0, 0,
		      &res);
	if (res.a0) {
		/* without it the block may not let the AP in */
		abox->aud_dead = true;
		dev_crit(abox->dev, "AUD TZPC not restored (%#lx): the A-Box is left alone\n",
			 res.a0);
		return -EIO;
	}

	/* 8: the registers, the driver's CMU set-up, MISC_CON, the pads */
	for (i = 0; i < ARRAY_SIZE(abox_aud_saved); i++) {
		void __iomem *r = abox_aud_reg(abox, i);
		u32 mask = abox_aud_saved[i].mask, v;

		writel(mask == U32_MAX ? saved[i] : (readl(r) & ~mask) | saved[i],
		       r);
		if (!abox_aud_saved[i].sysreg &&
		    abox_aud_saved[i].reg == CMU_PLL_CON0_PLL_AUD &&
		    (saved[i] & CMU_PLL_ENABLE) &&
		    readl_poll_timeout_atomic(r, v, v & CMU_PLL_STABLE, 1, 10000))
			dev_warn(abox->dev, "PLL_AUD did not lock again\n");
	}
	if (abox_cmu_init(abox))
		dev_warn(abox->dev, "CMU_AUD not set up again\n");
	writel(1, abox->sysreg + SYSREG_ABOX_MISC_CON);
	/* abox_pad_retention(false) */
	regmap_update_bits(abox->pmu, PMU_PAD_RETENTION_ABOX_OPTION,
			   PMU_PAD_RETENTION_RELEASE, PMU_PAD_RETENTION_RELEASE);
	regmap_update_bits(abox->pmu, PMU_GPIO_MODE_ABOX_SYS_PWR_REG,
			   PMU_GPIO_MODE_ABOX, PMU_GPIO_MODE_ABOX);
	abox->aud_cycles++;
	dev_info(abox->dev, "AUD block powered off and on (%u)%s\n",
		 abox->aud_cycles, off ? "" : ", but it had not reported off");
	ret = off ? 0 : -EIO;

pins:
	/* 9: the pins back (stock abox_enable) */
	pinctrl_select_state(abox->pinctrl, abox->pins_default);
	return ret;
}

/* no stream open, and none opening until the state is set again */
static bool abox_aud_claim(struct abox *abox)
{
	unsigned long flags;
	bool ok;

	spin_lock_irqsave(&abox->lock, flags);
	ok = !abox->active && !abox->keepalive && !abox->tone;
	if (ok)
		abox->fw.state = ABOX_FW_BOOTING;
	spin_unlock_irqrestore(&abox->lock, flags);
	return ok;
}

/*
 * Stop: ABOX_SUSPEND (if it booted), wait for WFI (at most 1000 reads, stock
 * abox_cpu_pm_ipc), the DMAs stopped, DRAM access off, the pads to the PMU
 * (stock abox_pad_retention(true)), then the core held off as at boot step
 * 0. Confirmed off (WFI, or not powered when stop began, and its power
 * status off) the A-Box registers are put back and the domain detached;
 * otherwise both stay, and the state is STUCK. Confirmed off, with
 * aud_power_cycle and no stream open, the AUD block is first powered off
 * and on, so that Calliope can boot again.
 */
static void abox_fw_stop(struct abox *abox)
{
	struct abox_fw *fw = &abox->fw;
	u32 st = 0, v = 0;
	bool idle;
	int i;

	WRITE_ONCE(fw->gear_ok, false);
	cancel_work_sync(&fw->gear_work);
	if (abox->aud_dead) {
		/* the block is off: nothing of it is touched again */
		abox_fw_irq_on(abox, false);
		abox_fw_gear_release(abox);
		abox_fw_set_state(abox, ABOX_FW_STUCK);
		return;
	}

	if (READ_ONCE(fw->booted))
		abox_ipc_system(abox, ABOX_SUSPEND, 0, 0, 0);
	regmap_read(abox->pmu, PMU_ABOX_CPU_STATUS, &st);
	idle = !(st & PMU_ABOX_CPU_STATUS_ON);
	for (i = 0; !idle && i < 1000; i++) {
		regmap_read(abox->pmu, PMU_ABOX_CPU_STANDBY, &v);
		idle = v & PMU_ABOX_CPU_STANDBY_WFI;
		if (!idle)
			usleep_range(10, 20);
	}
	if (!idle)
		dev_warn(abox->dev, "Calliope did not reach WFI (standby %#x)\n", v);
	WRITE_ONCE(fw->booted, false);

	if (idle)
		abox_fw_dmas_off(abox);
	writel(0, abox->sfr + ABOX_SYSPOWER_CTRL);
	regmap_update_bits(abox->pmu, PMU_GPIO_MODE_ABOX_SYS_PWR_REG,
			   PMU_GPIO_MODE_ABOX, PMU_GPIO_MODE_ABOX);
	abox_fw_core_off(abox);
	if (!idle)
		fw->core_maybe_on = true;

	abox_fw_irq_on(abox, false);
	cancel_work_sync(&fw->gear_work);
	abox_fw_gear_release(abox);

	if (!fw->core_maybe_on) {
		if (fw->aud_used && READ_ONCE(aud_power_cycle)) {
			if (!abox_aud_claim(abox))
				dev_info(abox->dev, "streams open: the AUD block is power-cycled at the next boot\n");
			else if (!abox_aud_power_cycle(abox))
				fw->aud_used = false;
			if (abox->aud_dead) {
				abox_fw_set_state(abox, ABOX_FW_STUCK);
				return;
			}
		}
		abox_fw_restore(abox);
		abox_domain_detach(abox);
	}
	fw->in_call = false;
	fw->vss_started = false;
	abox_fw_set_state(abox, fw->core_maybe_on ? ABOX_FW_STUCK : ABOX_FW_OFF);
	dev_info(abox->dev, "Calliope stopped%s\n",
		 fw->core_maybe_on ? ", but not confirmed off: SysMMU domain kept, no media" : "");
}

static int abox_fw_request(struct abox *abox, const struct firmware **f,
			   const char *name, size_t max, bool required)
{
	int ret;

	ret = request_firmware_direct(f, name, abox->dev);
	if (ret) {
		*f = NULL;
		if (!required) {
			dev_warn(abox->dev, "%s not found (%d), left empty\n",
				 name, ret);
			return 0;
		}
		dev_err(abox->dev, "%s not found: %d\n", name, ret);
		return ret;
	}
	if ((*f)->size > max) {
		dev_err(abox->dev, "%s: %zu bytes, more than %#zx\n", name,
			(*f)->size, max);
		release_firmware(*f);
		*f = NULL;
		return -EFBIG;
	}
	return 0;
}

/* stock abox_download_firmware: each image in place, the rest zeroed */
static void abox_fw_download(struct abox *abox, const struct firmware *sram,
			     const struct firmware *dram,
			     const struct firmware *iva)
{
	size_t words = sram->size / 4, off;
	void *buf;

	/* 32-bit accesses only into the A-Box SRAM */
	__iowrite32_copy(abox->sram, sram->data, words);
	if (sram->size & 3) {
		u32 tail = 0;

		memcpy(&tail, sram->data + words * 4, sram->size & 3);
		writel(tail, abox->sram + words * 4);
		words++;
	}
	for (off = words * 4; off < ABOX_SRAM_SIZE; off += 4)
		writel_relaxed(0, abox->sram + off);

	buf = abox->rmem + ABOX_RMEM_DRAM;
	memcpy(buf, dram->data, dram->size);
	memset(buf + dram->size, 0, DRAM_FIRMWARE_SIZE - dram->size);

	buf = abox->rmem + ABOX_RMEM_IVA;
	off = iva ? iva->size : 0;
	if (iva)
		memcpy(buf, iva->data, iva->size);
	memset(buf + off, 0, IVA_FIRMWARE_SIZE - off);

	/*
	 * VSS and its parameters are the CP's (it loaded VSS there): not
	 * touched. Only the call's own buffers are cleared.
	 */
	memset(abox->rdma[ABOX_CALL_RDMA].buf, 0, ABOX_CALL_BUF);
	memset(abox->wdma[ABOX_CALL_WDMA].buf, 0, ABOX_CALL_BUF);
	/* the write-combined copies out before Calliope is let go */
	wmb();
}

/* stock abox_gic_init_gic(), ztOS dsp_boot */
static void abox_fw_gic_init(struct abox *abox)
{
	int i;

	writel(0xff, abox->gicc + ABOX_GICC_PMR);
	writel(0x3, abox->gicd + ABOX_GICD_CTLR);
	for (i = 0; i < 40; i++)
		writel(0x10101010, abox->gicd + ABOX_GICD_IPRIORITYR(i));
	writel(0x3, abox->gicc + ABOX_GICC_CTLR);
}

static void abox_fw_log_pmu(struct abox *abox, const char *what)
{
	u32 cfg = 0, st = 0, opt = 0, stby = 0;

	regmap_read(abox->pmu, PMU_ABOX_CPU_CONFIGURATION, &cfg);
	regmap_read(abox->pmu, PMU_ABOX_CPU_STATUS, &st);
	regmap_read(abox->pmu, PMU_ABOX_CPU_OPTION, &opt);
	regmap_read(abox->pmu, PMU_ABOX_CPU_STANDBY, &stby);
	dev_err(abox->dev, "%s: PC %#010x, CPU cfg %#x status %#x option %#x standby %#x, %u messages\n",
		what, readl(abox->sfr + ABOX_CPU_PC), cfg, st, opt, stby,
		abox->fw.rx_count);
}

static int abox_fw_boot(struct abox *abox)
{
	const struct firmware *sram = NULL, *dram = NULL, *iva = NULL;
	struct abox_fw *fw = &abox->fw;
	unsigned long flags, hz;
	bool exact;
	u32 v;
	int ret;

	lockdep_assert_held(&fw->lock);
	if (fw->state == ABOX_FW_BOOTING || fw->state == ABOX_FW_RUNNING)
		return -EALREADY;
	if (abox->aud_dead)
		return -EIO;

	/* the images first: a missing one changes nothing */
	ret = abox_fw_request(abox, &sram, "calliope_sram.bin",
			      ABOX_SRAM_SIZE, true);
	ret = ret ?: abox_fw_request(abox, &dram, "calliope_dram.bin",
				     DRAM_FIRMWARE_SIZE, true);
	ret = ret ?: abox_fw_request(abox, &iva, "calliope_iva.bin",
				     IVA_FIRMWARE_SIZE, false);
	if (ret)
		goto out;

	/*
	 * 0: no stream open at all (keep-alive streams start after it; none
	 * opens while BOOTING), the core held off, the driver's own domain
	 * attached and checked, and the registers Calliope may change kept.
	 */
	spin_lock_irqsave(&abox->lock, flags);
	if (abox->active || abox->keepalive || abox->tone)
		ret = -EBUSY;
	else
		fw->state = ABOX_FW_BOOTING;
	spin_unlock_irqrestore(&abox->lock, flags);
	if (ret)
		goto out;

	ret = abox_fw_core_off(abox);
	if (ret)
		goto stop;
	if (fw->aud_used) {
		/* it has run since the block powered up, and was not cycled */
		if (!READ_ONCE(aud_power_cycle)) {
			dev_err(abox->dev, "Calliope boots once per power-up of the AUD block: refused (aud_power_cycle powers it off and on)\n");
			ret = -EOPNOTSUPP;
			goto stop;
		}
		/* not cycled at its stop: now, the core held off (step 0) */
		abox_fw_restore(abox);
		abox_fw_dmas_off(abox);
		writel(0, abox->sfr + ABOX_SYSPOWER_CTRL);
		abox_fw_save(abox);
		ret = abox_aud_power_cycle(abox);
		if (!abox->aud_dead)
			abox_fw_restore(abox);
		if (ret)
			goto stop;
		fw->aud_used = false;
	}
	ret = abox_domain_attach(abox);
	if (ret)
		goto stop;
	abox_fw_save(abox);

	/* 1 */
	writel(1, abox->sysreg + SYSREG_ABOX_MISC_CON);

	/*
	 * 2: the clocks. Stock abox_enable enables the "cpu" clock and sets
	 * AUDIF to 24.576 MHz. Here S-Boot leaves the Calliope clock running
	 * (its gates are on HWACG; ztOS boots Calliope without touching
	 * them) and samsung,cmu-bringup has set PLL_AUD and AUDIF at probe:
	 * nothing to do but log what Calliope will be told.
	 */
	hz = abox_fw_cpu_rate(abox, &exact);
	dev_info(abox->dev, "booting Calliope: CPU clock %lu Hz%s, AUDIF div %#x\n",
		 hz, exact ? "" : " (not from DIV_CLK_AUD_PLL)",
		 readl(fw->cmu + CMU_DIV_CLK_AUD_AUDIF));

	/* 3 */
	abox_fw_gic_init(abox);

	/* 4: the images; VSS and vparam are left to the CP */
	abox_fw_download(abox, sram, dram, iva);

	/*
	 * 4b: the SPUS converters and outputs, and SPUM's, at stock's mixer
	 * defaults, before Calliope runs and never changed while it does
	 * (ztOS: switching a converter at a stream's prepare stopped the
	 * firmware taking messages). Put back at stop (abox_fw_restore()).
	 */
	writel(ABOX_SPUS_CTRL0_FW, abox->sfr + ABOX_SPUS_CTRL0);
	abox_update(abox, ABOX_SPUM_CTRL0, ABOX_SPUM_CTRL0_FW_MASK,
		    ABOX_SPUM_CTRL0_FW);

	/* 5 */
	writel(1, abox->sfr + ABOX_SYSPOWER_CTRL);

	/* condition 1: translating, with every window, before the core runs */
	ret = abox_fw_check_domain(abox);
	if (ret)
		goto stop;

	reinit_completion(&fw->boot_done);
	fw->version = 0;
	fw->rx_count = 0;
	fw->irq_count = 0;
	fw->pointers[0] = 0;
	fw->pointers[1] = 0;
	fw->vss_started = false;
	abox_fw_irq_on(abox, true);

	/* the fastest level from before Calliope runs (stock abox_enable) */
	abox_fw_gear_request(abox, ABOX_GEAR_ID_AP, ABOX_CPU_GEAR_MAX);
	abox_fw_gear_apply(abox);

	/* condition 2: the SysMMU's own register says it translates */
	ret = abox_fw_check_sysmmu(abox);
	if (ret)
		goto stop;

	/* 6, 7 */
	fw->core_maybe_on = true;
	fw->aud_used = true;
	regmap_update_bits(abox->pmu, PMU_ABOX_CPU_CONFIGURATION,
			   PMU_ABOX_CPU_LOCAL_PWR_CFG, PMU_ABOX_CPU_LOCAL_PWR_CFG);
	regmap_update_bits(abox->pmu, PMU_ABOX_CPU_OPTION,
			   PMU_ABOX_CPU_OPTION_ENABLE, PMU_ABOX_CPU_OPTION_ENABLE);
	ret = regmap_read_poll_timeout(abox->pmu, PMU_ABOX_CPU_STATUS, v,
				       v & PMU_ABOX_CPU_STATUS_ON, 1000,
				       USEC_PER_SEC);
	if (ret) {
		abox_fw_log_pmu(abox, "Calliope did not power on");
		goto stop;
	}

	/* 8: abox_pad_retention(false) */
	regmap_update_bits(abox->pmu, PMU_PAD_RETENTION_ABOX_OPTION,
			   PMU_PAD_RETENTION_RELEASE, PMU_PAD_RETENTION_RELEASE);
	regmap_update_bits(abox->pmu, PMU_GPIO_MODE_ABOX_SYS_PWR_REG,
			   PMU_GPIO_MODE_ABOX, PMU_GPIO_MODE_ABOX);

	/* 9 */
	if (!wait_for_completion_timeout(&fw->boot_done,
					 msecs_to_jiffies(4000))) {
		abox_fw_log_pmu(abox, "no BOOT_DONE from Calliope");
		ret = -ETIMEDOUT;
		goto stop;
	}
	v = READ_ONCE(fw->version);
	dev_info(abox->dev, "Calliope is ready to sing (version %c%c%c%c)\n",
		 abox_fw_char(v >> 24), abox_fw_char(v >> 16),
		 abox_fw_char(v >> 8), abox_fw_char(v));
	WRITE_ONCE(fw->booted, true);
	abox_fw_set_state(abox, ABOX_FW_RUNNING);
	ret = abox_ipc_system(abox, ABOX_RESUME, 0, 0, 0);
	if (ret)
		goto stop;

	/* gear requests from now on are answered, those made during boot now */
	WRITE_ONCE(fw->gear_ok, true);
	schedule_work(&fw->gear_work);

	/*
	 * SIFS0's mixer, which the call's downlink goes through: 48 kHz,
	 * 16 bit, stereo, as stock tells it after each boot (abox.c
	 * abox_restore_data, the "Sampling Rate Mixer" and "Bit Width Mixer"
	 * defaults) and ztOS after RESUME and the gear. Stock sets MIXP_FORMAT
	 * with the format message (abox_sif_format_put_ipc).
	 */
	ret = abox_ipc_config(abox, SET_MIXER_SAMPLE_RATE, ABOX_CALL_RATE, 0);
	if (ret)
		goto stop;
	abox_update(abox, ABOX_SPUS_CTRL1, ABOX_SPUS_MIXP_FORMAT,
		    abox_format(ABOX_CALL_WIDTH, ABOX_CALL_CHANNELS));
	ret = abox_ipc_config(abox, SET_MIXER_FORMAT, ABOX_CALL_WIDTH,
			      ABOX_CALL_CHANNELS);
	if (ret)
		goto stop;

	/*
	 * Set up: the AP's own request let go, and answered as stock's gear
	 * work answers each change (abox_boot_done_work_func).
	 */
	abox_fw_gear_request(abox, ABOX_GEAR_ID_AP, ABOX_CPU_GEAR_MIN);
	atomic_inc(&fw->gear_unanswered);
	schedule_work(&fw->gear_work);
	goto out;

stop:
	abox_fw_stop(abox);
out:
	release_firmware(iva);
	release_firmware(dram);
	release_firmware(sram);
	return ret;
}

/* ztOS voice_stream: one call DMA opened (or closed) on the firmware */
static int abox_fw_call_stream(struct abox *abox, u32 ipc, u32 ch, u32 iova,
			       bool on)
{
	int ret, r;

	if (!on) {
		ret = abox_ipc_pcm(abox, ipc, ch, PCM_PLTDAI_TRIGGER, 0, 0, 0);
		r = abox_ipc_pcm(abox, ipc, ch, PCM_PLTDAI_HW_FREE, 0, 0, 0);
		ret = ret ?: r;
		r = abox_ipc_pcm(abox, ipc, ch, PCM_PLTDAI_CLOSE, 0, 0, 0);
		return ret ?: r;
	}
	ret = abox_ipc_pcm(abox, ipc, ch, PCM_PLTDAI_OPEN, 0, 0, 0);
	ret = ret ?: abox_ipc_pcm(abox, ipc, ch, PCM_SET_BUFFER, iova,
				  ABOX_CALL_PERIOD_BYTES, ABOX_CALL_PERIODS);
	ret = ret ?: abox_ipc_pcm(abox, ipc, ch, PCM_PLTDAI_HW_PARAMS,
				  ABOX_CALL_RATE, ABOX_CALL_WIDTH,
				  ABOX_CALL_CHANNELS);
	ret = ret ?: abox_ipc_pcm(abox, ipc, ch, PCM_PLTDAI_PREPARE, 0, 0, 0);
	ret = ret ?: abox_ipc_pcm(abox, ipc, ch, PCM_PLTDAI_TRIGGER, 1, 0, 0);
	return ret;
}

/*
 * Stock's formula for a SIFS's count (abox.c abox_sifsx_cnt_val), with the
 * bus clock from CMU_AUD (ztOS sifs_pace): 24569 at 589.824 MHz. 0 if the
 * clock is not readable.
 */
static u32 abox_fw_sifs_cnt(struct abox *abox)
{
	u32 div = FIELD_GET(CMU_DIV_BUS_RATIO,
			    readl(abox->fw.cmu + CMU_DIV_CLK_AUD_BUS));
	unsigned long aclk = abox_pll_aud_rate(abox->fw.cmu) / (div + 1);
	unsigned long cnt = aclk * 2 * (32 / ABOX_CALL_WIDTH) /
			    ABOX_CALL_CHANNELS / ABOX_CALL_RATE;

	return cnt > 7 && cnt - 7 <= FIELD_MAX(ABOX_SIFS0_CNT) ? cnt - 7 : 0;
}

/*
 * The handset call's routing, as stock's incall_nb-handset and
 * incall_nb-handset-mic paths set it (mixer_paths_r08.xml), on top of the
 * mixer defaults set at boot:
 *
 *   RDMA4 (Calliope) -> SPUS IN4, ASRC4 on, OUT4 SIFS0 (boot) -> SIFS0
 *     -> "ABOX UAIF1 SPK" SIFS0: ROUTE_CTRL0 [7:4] = 1 -> UAIF1 -> amps
 *   codec AIF1TX -> UAIF0 -> "ABOX NSRC1" UAIF0: ROUTE_CTRL1 [7:4] = 8
 *     -> NSRC1, "SPUM ASRC2" on (boot) -> "ABOX SIFM1" WDMA (boot)
 *     -> WDMA2 (Calliope)
 *
 * Stock's "try to asrc off" quirk leaves the call DMAs' converters on
 * (abox_rdma.c and abox_wdma.c skip it for type "call"). Both UAIFs at
 * 16 bit, 2 slots, 48 kHz, BCLK 1.536 MHz from the A-Box, as stock's DAI
 * links and UAIF defaults; their bit clocks and the bus clock kept requested
 * (QCHANNEL_DISABLE, as direct mode and stock's set_tristate). The sample
 * banks are Calliope's: stock's AP never writes them. Stock's call path
 * also sends the downlink through RSRC0 and RECP into WDMA0, for an AP-side
 * capture: left out. With on false, all of it is put back as it was.
 *
 * The ports are enabled with abox_fw_call_ports() once Calliope runs the
 * call's DMAs.
 */
static void abox_fw_call_route(struct abox *abox, bool on)
{
	struct abox_fw *fw = &abox->fw;
	const u32 qch = ABOX_QCH_ACLK |
			ABOX_QCH_BCLK_UAIF(ABOX_CALL_UAIF_CODEC) |
			ABOX_QCH_BCLK_UAIF(ABOX_CALL_UAIF_AMPS);
	int i;

	if (!on) {
		if (!fw->call_routed)
			return;
		/* stock's SIFS0 and SIFM1 widget events at power-down */
		writel(ABOX_SPUS_MIXP_FLUSH, abox->sfr + ABOX_SPUS_CTRL2);
		writel(ABOX_SPUM_SIFM_FLUSH(ABOX_CALL_NSRC),
		       abox->sfr + ABOX_SPUM_CTRL3);
		writel(fw->call_save.route0, abox->sfr + ABOX_ROUTE_CTRL0);
		writel(fw->call_save.route1, abox->sfr + ABOX_ROUTE_CTRL1);
		writel(fw->call_save.sifs_cnt0, abox->sfr + ABOX_SPUS_SIFS_CNT0);
		for (i = 0; i < 2; i++) {
			writel(fw->call_save.uaif_ctrl1[i],
			       abox->sfr + ABOX_UAIF_CTRL1(i));
			writel(fw->call_save.uaif_ctrl0[i],
			       abox->sfr + ABOX_UAIF_CTRL0(i));
		}
		writel(fw->call_save.qch, abox->sfr + ABOX_QCHANNEL_DISABLE);
		fw->call_routed = false;
		return;
	}

	if (fw->call_routed)
		return;
	fw->call_save.route0 = readl(abox->sfr + ABOX_ROUTE_CTRL0);
	fw->call_save.route1 = readl(abox->sfr + ABOX_ROUTE_CTRL1);
	fw->call_save.sifs_cnt0 = readl(abox->sfr + ABOX_SPUS_SIFS_CNT0);
	fw->call_save.qch = readl(abox->sfr + ABOX_QCHANNEL_DISABLE);
	for (i = 0; i < 2; i++) {
		fw->call_save.uaif_ctrl0[i] = readl(abox->sfr + ABOX_UAIF_CTRL0(i));
		fw->call_save.uaif_ctrl1[i] = readl(abox->sfr + ABOX_UAIF_CTRL1(i));
	}
	fw->call_routed = true;

	abox_update(abox, ABOX_QCHANNEL_DISABLE, qch, qch);
	for (i = 0; i < 2; i++)
		abox_update(abox, ABOX_UAIF_CTRL0(i),
			    ABOX_UAIF_SPK_ENABLE | ABOX_UAIF_MIC_ENABLE, 0);
	/* abox_if_startup(): the mic side wants DATA_MODE 1, IRQ_MODE 0 */
	abox_update(abox, ABOX_UAIF_CTRL0(ABOX_CALL_UAIF_CODEC),
		    ABOX_UAIF_DATA_MODE | ABOX_UAIF_IRQ_MODE,
		    ABOX_UAIF_DATA_MODE);

	abox_update(abox, ABOX_ROUTE_CTRL0,
		    ABOX_ROUTE_UAIF_SPK(ABOX_CALL_UAIF_AMPS),
		    ABOX_ROUTE_SPK_SIFS0 << (4 * ABOX_CALL_UAIF_AMPS));
	abox_update(abox, ABOX_ROUTE_CTRL1, ABOX_ROUTE_NSRC(ABOX_CALL_NSRC),
		    ABOX_ROUTE_NSRC_UAIF(ABOX_CALL_UAIF_CODEC) <<
		    (4 * ABOX_CALL_NSRC));
	if (READ_ONCE(call_sifs_pace)) {
		u32 cnt = abox_fw_sifs_cnt(abox);

		if (cnt)
			abox_update(abox, ABOX_SPUS_SIFS_CNT0, ABOX_SIFS0_CNT,
				    FIELD_PREP(ABOX_SIFS0_CNT, cnt));
		dev_info(abox->dev, "call: SIFS0 count %u\n", cnt);
	}
	/* stock's SIFS0 widget event at power-up (abox_flush_mixp) */
	writel(ABOX_SPUS_MIXP_FLUSH, abox->sfr + ABOX_SPUS_CTRL2);
}

/* the ports' formats and bit clocks, as for a direct-mode stream */
static int abox_fw_call_ports_setup(struct abox *abox)
{
	int ret;

	ret = abox_uaif_config(abox, ABOX_CALL_UAIF_CODEC, ABOX_CALL_FMT,
			       ABOX_CALL_RATE, ABOX_CALL_WIDTH,
			       ABOX_CALL_CHANNELS);
	return ret ?: abox_uaif_config(abox, ABOX_CALL_UAIF_AMPS,
				       ABOX_CALL_FMT, ABOX_CALL_RATE,
				       ABOX_CALL_WIDTH, ABOX_CALL_CHANNELS);
}

/* UAIF0's mic side and UAIF1's speaker side, on or off */
static void abox_fw_call_ports(struct abox *abox, bool on)
{
	abox_update(abox, ABOX_UAIF_CTRL0(ABOX_CALL_UAIF_CODEC),
		    ABOX_UAIF_MIC_ENABLE, on ? ABOX_UAIF_MIC_ENABLE : 0);
	abox_update(abox, ABOX_UAIF_CTRL0(ABOX_CALL_UAIF_AMPS),
		    ABOX_UAIF_SPK_ENABLE, on ? ABOX_UAIF_SPK_ENABLE : 0);
}

/*
 * A handset call: VSS started once per boot, voice type, in-call mode, the
 * call's routing (abox_fw_call_route), then the call's DMAs RDMA4
 * (downlink) and WDMA2 (uplink) opened on the firmware, then the ports.
 * The codec and the amps are powered by keep-alive streams on the card's
 * two PCMs, started before or after this.
 * Stock sends no gear message of its own for calls: 0xCA11/0xCA12 are only
 * the ids of DVFS requests (abox_rdma/abox_wdma open, abox_vss).
 */
static int abox_fw_call(struct abox *abox)
{
	struct abox_fw *fw = &abox->fw;
	int ret;

	if (fw->state != ABOX_FW_RUNNING)
		return -ENODEV;
	if (fw->in_call)
		return -EALREADY;

	if (!fw->vss_started) {
		ret = abox_ipc_system(abox, ABOX_START_VSS, 0, 0, 0);
		if (ret)
			return ret;
		fw->vss_started = true;
	}
	ret = abox_ipc_system(abox, ABOX_SET_TYPE, SOUND_TYPE_VOICE, 0, 0);
	if (ret)
		return ret;
	/* from here "hangup" has something to undo */
	fw->in_call = true;
	ret = abox_ipc_system(abox, ABOX_SET_MODE, AUDIO_MODE_IN_CALL, 0, 0);
	if (ret)
		return ret;
	abox_fw_call_route(abox, true);
	ret = abox_fw_call_ports_setup(abox);
	ret = ret ?: abox_fw_call_stream(abox, IPC_PCMPLAYBACK, ABOX_CALL_RDMA,
					 IOVA_RDMA_BUFFER(ABOX_CALL_RDMA), true);
	ret = ret ?: abox_fw_call_stream(abox, IPC_PCMCAPTURE, ABOX_CALL_WDMA,
					 IOVA_WDMA_BUFFER(ABOX_CALL_WDMA), true);
	if (ret)
		return ret;
	abox_fw_call_ports(abox, true);
	dev_info(abox->dev, "Calliope: in call (UAIF1 to the amps, UAIF0 from the codec)\n");
	return 0;
}

/* the reverse of abox_fw_call(), the routing put back whatever fails */
static int abox_fw_hangup(struct abox *abox)
{
	struct abox_fw *fw = &abox->fw;
	int ret, r;

	if (!fw->in_call)
		return 0;
	abox_fw_call_ports(abox, false);
	ret = abox_fw_call_stream(abox, IPC_PCMCAPTURE, ABOX_CALL_WDMA,
				  IOVA_WDMA_BUFFER(ABOX_CALL_WDMA), false);
	r = abox_fw_call_stream(abox, IPC_PCMPLAYBACK, ABOX_CALL_RDMA,
				IOVA_RDMA_BUFFER(ABOX_CALL_RDMA), false);
	ret = ret ?: r;
	r = abox_ipc_system(abox, ABOX_SET_MODE, AUDIO_MODE_NORMAL, 0, 0);
	ret = ret ?: r;
	abox_fw_call_route(abox, false);
	fw->in_call = false;
	dev_info(abox->dev, "Calliope: call ended\n");
	return ret;
}

/* ---- debugfs exynos9810-abox/firmware ------------------------------------ */

static const char * const abox_fw_state_names[] = {
	[ABOX_FW_OFF]		= "off",
	[ABOX_FW_BOOTING]	= "booting",
	[ABOX_FW_RUNNING]	= "running",
	[ABOX_FW_STUCK]		= "stuck (core not confirmed off)",
};

static int abox_fw_show(struct seq_file *s, void *unused)
{
	struct abox *abox = s->private;
	struct abox_fw *fw = &abox->fw;
	u32 log[ABOX_RX_LOG][ABOX_RX_WORDS], pmu[6] = {};
	static const u32 pmu_regs[] = {
		PMU_ABOX_CPU_CONFIGURATION, PMU_ABOX_CPU_STATUS,
		PMU_ABOX_CPU_OPTION, PMU_ABOX_CPU_STANDBY,
		PMU_PAD_RETENTION_ABOX_OPTION, PMU_GPIO_MODE_ABOX_SYS_PWR_REG,
	};
	unsigned int head, n, i;
	unsigned long flags, hz;
	bool exact;
	u32 v;

	/* no fw->lock: readable while a boot waits for BOOT_DONE */
	seq_printf(s, "state: %s%s%s%s%s, %u keep-alive streams\n",
		   abox_fw_state_names[READ_ONCE(fw->state)],
		   fw->booted ? ", booted" : "",
		   fw->vss_started ? ", VSS started" : "",
		   fw->in_call ? ", in call" : "",
		   fw->call_routed ? ", call routed" : "",
		   READ_ONCE(abox->keepalive));
	seq_printf(s, "last error: %d\n", fw->last_err);
	v = READ_ONCE(fw->version);
	seq_printf(s, "firmware: %c%c%c%c (%#010x)\n", abox_fw_char(v >> 24),
		   abox_fw_char(v >> 16), abox_fw_char(v >> 8), abox_fw_char(v),
		   v);
	seq_printf(s, "ipc: tx %u (retries %u, failed %u), rx %u, irqs %u, pointer ticks RDMA%u %u WDMA%u %u\n",
		   fw->tx_count, fw->tx_retries, fw->tx_fail,
		   READ_ONCE(fw->rx_count), READ_ONCE(fw->irq_count),
		   ABOX_CALL_RDMA, READ_ONCE(fw->pointers[0]),
		   ABOX_CALL_WDMA, READ_ONCE(fw->pointers[1]));
	seq_printf(s, "gear: %u asked (last gear %u from %#x), %u answered, %d to answer, told %u Hz, dvfs_aud %s %u kHz\n",
		   READ_ONCE(fw->gear_asks), READ_ONCE(fw->gear_req),
		   READ_ONCE(fw->gear_id), fw->gear_answers,
		   atomic_read(&fw->gear_unanswered), READ_ONCE(fw->gear_hz),
		   fw->aud_clk ? "at" : "missing,", READ_ONCE(fw->gear_khz));
	seq_puts(s, "gear requests:");
	spin_lock_irqsave(&fw->gear_req_lock, flags);
	for (i = 0; i < ABOX_GEAR_REQS; i++)
		if (fw->gear_reqs[i].id)
			seq_printf(s, " %#x:%u", fw->gear_reqs[i].id,
				   fw->gear_reqs[i].gear);
	spin_unlock_irqrestore(&fw->gear_req_lock, flags);
	seq_putc(s, '\n');
	for (i = 0; i < ARRAY_SIZE(pmu_regs); i++)
		regmap_read(abox->pmu, pmu_regs[i], &pmu[i]);
	seq_printf(s, "pmu: cpu_cfg(0x415c) %#x cpu_status(0x4160) %#x cpu_option(0x4164) %#x cpu_standby(0x3804) %#x pad_ret(0x4170) %#x gpio_mode(0x1424) %#x\n",
		   pmu[0], pmu[1], pmu[2], pmu[3], pmu[4], pmu[5]);
	seq_printf(s, "aud block: %s, %u power cycles (aud_power_cycle %s)%s\n",
		   abox->aud_dead ? "OFF, did not come back" : "on",
		   abox->aud_cycles, aud_power_cycle ? "on" : "off",
		   fw->aud_used ? ", Calliope has run since it powered up" : "");
	/* nothing of the block read while it is off */
	if (abox->aud_dead)
		goto log;
	hz = abox_fw_cpu_rate(abox, &exact);
	seq_printf(s, "cpu clock: %lu Hz%s (PLL_AUD %lu Hz; CMU_AUD 0x100 %#x 0x1000 %#x 0x1014 %#x 0x1820 %#x)\n",
		   hz, exact ? "" : " (inexact)", abox_pll_aud_rate(fw->cmu),
		   readl(fw->cmu + CMU_MUX_CLKCMU_AUD_CPU_USER),
		   readl(fw->cmu + CMU_MUX_CLK_AUD_CPU),
		   readl(fw->cmu + CMU_MUX_HCHGEN_CLK_AUD_CPU),
		   readl(fw->cmu + CMU_DIV_CLK_AUD_PLL));
	seq_printf(s, "calliope pc: %#010x\n", readl(abox->sfr + ABOX_CPU_PC));
	seq_printf(s, "sysmmu: %s (MMU_CTRL %#x), %s, %u faults (last at page %#lx, %s)\n",
		   abox->attached ? "own domain" : "identity (bypass)",
		   readl(abox->sysmmu_ctrl + SYSMMU_MMU_CTRL),
		   pm_runtime_status_suspended(abox->sysmmu) ? "suspended" : "active",
		   atomic_read(&fw->faults), READ_ONCE(fw->fault_page),
		   READ_ONCE(fw->fault_flags) & IOMMU_FAULT_WRITE ? "write" : "read");
	seq_printf(s, "sfr: syspower_ctrl %#x status %#x\n",
		   readl(abox->sfr + ABOX_SYSPOWER_CTRL),
		   readl(abox->sfr + ABOX_SYSPOWER_STATUS));

log:
	spin_lock_irqsave(&fw->rx_lock, flags);
	memcpy(log, fw->rx_log, sizeof(log));
	head = fw->rx_head;
	spin_unlock_irqrestore(&fw->rx_lock, flags);
	seq_puts(s, "last messages (newest first): id task type: params\n");
	for (n = 0; n < min_t(unsigned int, head, ABOX_RX_LOG); n++) {
		const u32 *m = log[(head - 1 - n) % ABOX_RX_LOG];

		seq_printf(s, "  %u %u %#x: %08x %08x %08x %08x %08x\n",
			   m[0], m[1], m[2], m[3], m[4], m[5], m[6], m[7]);
	}
	return 0;
}

static int abox_fw_open(struct inode *inode, struct file *file)
{
	return single_open(file, abox_fw_show, inode->i_private);
}

static ssize_t abox_fw_write(struct file *file, const char __user *ubuf,
			     size_t len, loff_t *ppos)
{
	struct abox *abox = file_inode(file)->i_private;
	struct abox_fw *fw = &abox->fw;
	char buf[16];
	int ret;

	if (len >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, len))
		return -EFAULT;
	buf[len] = '\0';

	mutex_lock(&fw->lock);
	if (sysfs_streq(buf, "boot")) {
		ret = abox_fw_boot(abox);
	} else if (sysfs_streq(buf, "call")) {
		ret = abox_fw_call(abox);
	} else if (sysfs_streq(buf, "hangup")) {
		ret = abox_fw_hangup(abox);
	} else if (sysfs_streq(buf, "stop")) {
		ret = abox_fw_hangup(abox);
		if (fw->state != ABOX_FW_OFF)
			abox_fw_stop(abox);
	} else if (sysfs_streq(buf, "gear")) {
		abox_fw_gear_apply(abox);
		ret = abox_fw_tell_gear(abox);
	} else {
		mutex_unlock(&fw->lock);
		return -EINVAL;
	}
	fw->last_err = ret;
	mutex_unlock(&fw->lock);
	return ret ? ret : (ssize_t)len;
}

static const struct file_operations abox_fw_fops = {
	.owner		= THIS_MODULE,
	.open		= abox_fw_open,
	.read		= seq_read,
	.write		= abox_fw_write,
	.llseek		= seq_lseek,
	.release	= single_release,
};

static void abox_fw_teardown(void *data)
{
	struct abox *abox = data;
	struct abox_fw *fw = &abox->fw;

	debugfs_remove_recursive(fw->debugfs);
	mutex_lock(&fw->lock);
	abox_fw_hangup(abox);
	if (fw->state != ABOX_FW_OFF)
		abox_fw_stop(abox);
	mutex_unlock(&fw->lock);
	cancel_work_sync(&fw->gear_work);
}

/* registers, interrupt and CP windows; the firmware mode needs them all */
static int abox_fw_resources(struct abox *abox, struct platform_device *pdev)
{
	struct device *dev = abox->dev;
	struct resource *res;
	int ret;

	if (!abox->pmu || !abox->sysreg)
		return -ENODEV;

	ret = abox_rmem_window_prop(dev, "cp", "samsung,vss-window",
				    &abox->vss);
	ret = ret ?: abox_rmem_window_prop(dev, "cp", "samsung,vparam-window",
					   &abox->vparam);
	if (ret)
		return ret;

	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "sram");
	if (!res || resource_size(res) < ABOX_SRAM_SIZE)
		return -EINVAL;
	abox->sram = devm_ioremap_resource(dev, res);
	if (IS_ERR(abox->sram))
		return PTR_ERR(abox->sram);
	abox->gicd = devm_platform_ioremap_resource_byname(pdev, "gicd");
	if (IS_ERR(abox->gicd))
		return PTR_ERR(abox->gicd);
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "gicc");
	if (!res || resource_size(res) < ABOX_GICC_SIZE)
		return -EINVAL;
	abox->gicc = devm_ioremap_resource(dev, res);
	if (IS_ERR(abox->gicc))
		return PTR_ERR(abox->gicc);
	/* CMU_AUD, only read here (the bring-up writes stay cmu-bringup's) */
	abox->fw.cmu = abox->cmu ?: devm_platform_ioremap_resource_byname(pdev, "cmu");
	if (IS_ERR(abox->fw.cmu))
		return PTR_ERR(abox->fw.cmu);

	abox->irq = platform_get_irq_optional(pdev, 0);
	if (abox->irq < 0)
		return abox->irq;
	/* on only while Calliope may run */
	return devm_request_irq(dev, abox->irq, abox_fw_irq, IRQF_NO_AUTOEN,
				"abox-calliope", abox);
}

/*
 * Without iommus: nothing (direct mode, physical addresses, as before).
 * With iommus: SysMMU_AUD kept powered, media in the A-Box's default domain;
 * with the "firmware" memory-region and all the firmware resources also
 * firmware mode and the driver's own domain for it.
 */
static int abox_fw_probe(struct abox *abox, struct platform_device *pdev)
{
	struct device *dev = abox->dev;
	struct abox_fw *fw = &abox->fw;
	struct iommu_domain *def;
	struct resource rmem;
	int ret;

	mutex_init(&fw->lock);
	mutex_init(&fw->tx_lock);
	spin_lock_init(&fw->rx_lock);
	init_completion(&fw->boot_done);
	INIT_WORK(&fw->gear_work, abox_fw_gear_work);
	mutex_init(&fw->gear_lock);
	spin_lock_init(&fw->gear_req_lock);

	if (!device_iommu_mapped(dev))
		return 0;

	ret = abox_sysmmu_hold(abox);
	if (ret)
		return ret;

	/* media: the identity (bypass), or else the DMA API's translation */
	def = iommu_get_domain_for_dev(dev);
	if (def && def->type != IOMMU_DOMAIN_IDENTITY)
		dev_warn(dev, "SysMMU_AUD translates media (no samsung,iommu-identity-default)\n");

	ret = abox_rmem_window(dev, "firmware", 0, abox_rmem_used(), &rmem);
	if (ret) {
		dev_warn(dev, "no firmware memory-region (%d): no firmware mode\n",
			 ret);
		return 0;
	}

	ret = abox_fw_resources(abox, pdev);
	if (ret) {
		dev_warn(dev, "firmware mode off: %d\n", ret);
		return 0;
	}

	ret = abox_domain_setup(abox, &rmem);
	if (ret)
		return ret;

	/* Calliope's clock, the APM's DVFS domain (s9p-acpm's clkdev) */
	fw->aud_clk = devm_clk_get_optional(dev, "dvfs_aud");
	if (IS_ERR(fw->aud_clk))
		return dev_err_probe(dev, PTR_ERR(fw->aud_clk), "dvfs_aud\n");
	if (!fw->aud_clk)
		dev_warn(dev, "no dvfs_aud clock: Calliope's gears are not set, only told CMU_AUD's rate\n");

	/* the pins' two states, written again around an AUD power cycle */
	abox->pinctrl = devm_pinctrl_get(dev);
	if (!IS_ERR(abox->pinctrl)) {
		struct pinctrl_state *def, *sleep;

		def = pinctrl_lookup_state(abox->pinctrl, PINCTRL_STATE_DEFAULT);
		sleep = pinctrl_lookup_state(abox->pinctrl, PINCTRL_STATE_SLEEP);
		if (!IS_ERR(def) && !IS_ERR(sleep)) {
			abox->pins_default = def;
			abox->pins_sleep = sleep;
		}
	}
	fw->available = true;

	ret = devm_add_action_or_reset(dev, abox_fw_teardown, abox);
	if (ret)
		return ret;
	fw->debugfs = debugfs_create_dir("exynos9810-abox", NULL);
	debugfs_create_file("firmware", 0600, fw->debugfs, abox, &abox_fw_fops);
	dev_info(dev, "Calliope firmware mode: VSS %pR, vparam %pR, IRQ %d%s\n",
		 &abox->vss, &abox->vparam, abox->irq,
		 chipid_map ? ", chip-ID page mapped" : "");
	return 0;
}

static int abox_prepare(struct device *dev)
{
	struct abox *abox = dev_get_drvdata(dev);

	/* the SysMMU would go to bypass under a running Calliope */
	if (READ_ONCE(abox->fw.state) != ABOX_FW_OFF) {
		dev_info(dev, "Calliope is up: no system sleep (\"stop\" it first)\n");
		return -EBUSY;
	}
	return 0;
}

/* the domain is attached only while Calliope is not off: no sleep then */
static const struct dev_pm_ops abox_pm_ops = {
	.prepare = abox_prepare,
};

/* ---- probe -------------------------------------------------------------- */

static int abox_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct abox *abox;
	struct resource *res;
	u32 ip, ver, smc_addr;
	int i, ret;

	abox = devm_kzalloc(dev, sizeof(*abox), GFP_KERNEL);
	if (!abox)
		return -ENOMEM;
	abox->dev = dev;
	spin_lock_init(&abox->lock);
	platform_set_drvdata(pdev, abox);

	/* The A-Box DMA address registers are 32 bit wide */
	ret = dma_coerce_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	abox->sfr = devm_platform_ioremap_resource_byname(pdev, "sfr");
	if (IS_ERR(abox->sfr))
		return PTR_ERR(abox->sfr);

	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "sysreg");
	if (res) {
		abox->sysreg = devm_ioremap_resource(dev, res);
		if (IS_ERR(abox->sysreg))
			return PTR_ERR(abox->sysreg);
		abox->sysreg_phys = res->start;
	}

	if (of_property_read_bool(dev->of_node, "samsung,cmu-bringup")) {
		abox->cmu = devm_platform_ioremap_resource_byname(pdev, "cmu");
		if (IS_ERR(abox->cmu))
			return PTR_ERR(abox->cmu);
	}

	abox->pmu = syscon_regmap_lookup_by_phandle_optional(dev->of_node,
							     "samsung,pmu-syscon");
	if (IS_ERR(abox->pmu))
		return PTR_ERR(abox->pmu);

	ret = devm_clk_bulk_get_all_enabled(dev, &abox->clks);
	if (ret < 0)
		return dev_err_probe(dev, ret, "failed to get clocks\n");
	abox->num_clks = ret;
	for (i = 0; i < ABOX_NUM_UAIF; i++) {
		char name[8];

		snprintf(name, sizeof(name), "bclk%d", i);
		abox->bclk[i] = devm_clk_get_optional(dev, name);
		if (IS_ERR(abox->bclk[i]))
			return PTR_ERR(abox->bclk[i]);
	}

	/*
	 * Touching a powered-down AUD block is an SError. S-Boot leaves the
	 * domain on (PMU 0x14064004 reads 0x0010000f on the device), but
	 * check it, since there is no power domain driver for it yet.
	 */
	if (abox->pmu) {
		u32 st = 0, cpu = 0, opt = 0, ret_opt = 0;

		regmap_read(abox->pmu, PMU_AUD_STATUS, &st);
		if ((st & PMU_AUD_STATUS_ON) != PMU_AUD_STATUS_ON)
			return dev_err_probe(dev, -ENODEV,
					     "AUD power domain is off (%08x)\n", st);

		/* the Calliope CPU stays in reset: nothing boots it here */
		regmap_read(abox->pmu, PMU_ABOX_CPU_STATUS, &cpu);
		regmap_read(abox->pmu, PMU_ABOX_CPU_OPTION, &opt);
		regmap_read(abox->pmu, PMU_PAD_RETENTION_ABOX_OPTION, &ret_opt);
		dev_info(dev, "PMU: AUD %08x CPU status %08x option %08x pad retention %08x\n",
			 st, cpu, opt, ret_opt);
	}

	/*
	 * Downstream exynos-pd restores the AUD DTZPC with this SMC after
	 * powering the domain up. Only issued when the DT asks for it.
	 */
	if (!of_property_read_u32(dev->of_node, "samsung,dtzpc-smc", &smc_addr)) {
		struct arm_smccc_res smc;

		arm_smccc_smc(0x82000410, 1, smc_addr, 0, 0, 0, 0, 0, &smc);
		dev_info(dev, "DTZPC restore SMC(%#x): %ld\n", smc_addr,
			 (long)smc.a0);
	}

	if (abox->cmu) {
		ret = abox_cmu_init(abox);
		if (ret)
			return ret;
	}

	ip = readl(abox->sfr + ABOX_IP_INDEX);
	ver = readl(abox->sfr + ABOX_VERSION);
	dev_info(dev, "IP %08x (%.4s) version %08x\n", ip, (char *)&ip, ver);

	if (abox->pmu) {
		/* abox_pad_retention(false) */
		regmap_update_bits(abox->pmu, PMU_PAD_RETENTION_ABOX_OPTION,
				   PMU_PAD_RETENTION_RELEASE,
				   PMU_PAD_RETENTION_RELEASE);
		regmap_update_bits(abox->pmu, PMU_GPIO_MODE_ABOX_SYS_PWR_REG,
				   PMU_GPIO_MODE_ABOX, PMU_GPIO_MODE_ABOX);
	}
	if (abox->sysreg)
		writel(1, abox->sysreg + 0x32c);	/* ABOX_SYSREG_MISC_CON */

	for (i = 0; i < ABOX_NUM_RDMA; i++) {
		struct abox_dma *dma = &abox->rdma[i];

		dma->abox = abox;
		dma->id = i;
		dma->base = abox->sfr + ABOX_RDMA_BASE(i);
		hrtimer_setup(&dma->timer, abox_dma_timer, CLOCK_MONOTONIC,
			      HRTIMER_MODE_REL_SOFT);
	}
	for (i = 0; i < ABOX_NUM_WDMA; i++) {
		struct abox_dma *dma = &abox->wdma[i];

		dma->abox = abox;
		dma->id = i;
		dma->capture = true;
		dma->base = abox->sfr + ABOX_WDMA_BASE(i);
		hrtimer_setup(&dma->timer, abox_dma_timer, CLOCK_MONOTONIC,
			      HRTIMER_MODE_REL_SOFT);
	}

	/* SysMMU_AUD and the Calliope firmware mode, if the DT has them */
	ret = abox_fw_probe(abox, pdev);
	if (ret)
		return ret;

	return devm_snd_soc_register_component(dev, &abox_component, abox_dais,
					       ARRAY_SIZE(abox_dais));
}

static const struct of_device_id abox_of_match[] = {
	{ .compatible = "samsung,exynos9810-abox" },
	{ }
};
MODULE_DEVICE_TABLE(of, abox_of_match);

static struct platform_driver abox_driver = {
	.driver = {
		.name = "exynos9810-abox",
		.of_match_table = abox_of_match,
		.dev_groups = abox_groups,
		.pm = pm_sleep_ptr(&abox_pm_ops),
	},
	.probe = abox_probe,
};
module_platform_driver(abox_driver);

MODULE_DESCRIPTION("Samsung Exynos9810 A-Box firmware-less ASoC driver");
MODULE_LICENSE("GPL");
