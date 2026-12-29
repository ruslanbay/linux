/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Register definition file for Samsung MFC V12.x Interface (FIMV) driver
 *
 * Copyright (c) 2020 Samsung Electronics Co., Ltd.
 *     http://www.samsung.com/
 */

#ifndef _REGS_MFC_V12_H
#define _REGS_MFC_V12_H

#include <linux/sizes.h>
#include "regs-mfc-v10.h"

/* MFCv12 Context buffer sizes */
#define MFC_CTX_BUF_SIZE_V12		(30 * SZ_1K)
#define MFC_H264_DEC_CTX_BUF_SIZE_V12	(2 * SZ_1M)
#define MFC_OTHER_DEC_CTX_BUF_SIZE_V12	(30 * SZ_1K)
#define MFC_H264_ENC_CTX_BUF_SIZE_V12	(100 * SZ_1K)
#define MFC_HEVC_ENC_CTX_BUF_SIZE_V12	(40 * SZ_1K)
#define MFC_OTHER_ENC_CTX_BUF_SIZE_V12	(25 * SZ_1K)

/* MFCv12 variant defines */
#define MAX_FW_SIZE_V12			(SZ_1M)
#define MAX_CPB_SIZE_V12		(7 * SZ_1M)
#define MFC_VERSION_V12			0xC0
#define MFC_NUM_PORTS_V12		1
#define S5P_FIMV_CODEC_VP9_ENC		27
#define MFC_CHROMA_PAD_BYTES_V12        256
#define S5P_FIMV_D_ALIGN_PLANE_SIZE_V12 256

/* Encoder buffer size for MFCv12 */
#define ENC_V120_BASE_SIZE(x, y) \
	((((x) + 3) * ((y) + 3) * 8) \
	+ ((((y) * 64) + 2304) * ((x) + 7) / 8))

#define ENC_V120_H264_ME_SIZE(x, y) \
	ALIGN((ENC_V120_BASE_SIZE(x, y) \
	+ (DIV_ROUND_UP((x) * (y), 64) * 32)), 256)

#define ENC_V120_MPEG4_ME_SIZE(x, y) \
	ALIGN((ENC_V120_BASE_SIZE(x, y) \
	+ (DIV_ROUND_UP((x) * (y), 128) * 16)), 256)

#define ENC_V120_VP8_ME_SIZE(x, y) \
	ALIGN(ENC_V120_BASE_SIZE((x), (y)), 256)

#define ENC_V120_HEVC_ME_SIZE(x, y)     \
	ALIGN(((((x) + 3) * ((y) + 3) * 32)       \
	+ ((((y) * 128) + 2304) * ((x) + 3) / 4)), 256)

/*
 * Samsung's phone firmware for the v12 host interface: MFC v12.0 in the
 * Exynos 9810 (stock ip_ver IP_VER_MFC_9L_0) and v13.0 in the Exynos 9820.
 * Its version register is filled in at SYS_INIT, it takes buffer addresses
 * as offsets from its base, and the stock drivers' window for them is
 * [0x10000000, 0xd0000000) on both chips.
 */
#define S5P_FIMV_MFC_HW_VERSION_V12	0xf028
#define MFC_HW_VERSION_EXYNOS9810	0x1200
#define MFC_IOVA_START_EXYNOS		0x10000000
/* what the stock drivers set on top of the v6 bits (9810: Samsung's 4.9 s5p_mfc_inst.c) */
#define S5P_FIMV_D_OPT_CONCEAL_SHIFT_V12	8
#define S5P_FIMV_D_OPT_REALLOC_SHIFT_V12	13
#define S5P_FIMV_D_OPT_SPECIAL_PARSING_SHIFT_V12 15
#define S5P_FIMV_D_FORCE_PIXEL_VAL_V12		0xf0c8
#define S5P_FIMV_D_SEI_RECOVERY_SHIFT_V12	2
#define MFC_CONCEAL_COLOR_V12			0x8020000
/* decoder capture rows, padded so that a GPU can import them (Panfrost: 64) */
#define MFC_DEC_STRIDE_ALIGN_PHONE		64

/*
 * MFCv13 (Exynos 9820): the v12 host interface, with the context buffer
 * sizes of the stock driver.
 */
#define MFC_CTX_BUF_SIZE_V13		(30 * SZ_1K)
#define MFC_H264_DEC_CTX_BUF_SIZE_V13	(2 * SZ_1M)
#define MFC_OTHER_DEC_CTX_BUF_SIZE_V13	(50 * SZ_1K)
#define MFC_H264_ENC_CTX_BUF_SIZE_V13	(100 * SZ_1K)
#define MFC_HEVC_ENC_CTX_BUF_SIZE_V13	(50 * SZ_1K)
#define MFC_OTHER_ENC_CTX_BUF_SIZE_V13	(50 * SZ_1K)
#define MAX_FW_SIZE_V13			(SZ_1M)
#define MAX_CPB_SIZE_V13		(3 * SZ_1M)
#define MFC_VERSION_V13			0xD0
#define MFC_NUM_PORTS_V13		1
#define MFC_HW_VERSION_V13		0x1300
/* v13 only: the stock 4.14 driver clears the context memory at OPEN_INSTANCE */
#define S5P_FIMV_CLEAR_CTX_MEM_SHIFT_V13	16

/*
 * The Exynos 9810's own buffer sizes (Samsung's 4.9 s5p_mfc.c,
 * mfc_buf_size_v6/buf_size_v6) are mainline v12's, but for the 3 MiB CPB.
 */
#define MAX_CPB_SIZE_EXYNOS9810		(3 * SZ_1M)

#endif /*_REGS_MFC_V12_H*/
