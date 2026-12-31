/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * VEPU511A (RV1126B RKVENC) register offsets and fields.
 *
 * Unlike vepu541 there is no indirect L2 window: every register class is
 * direct-mapped in one 0x6000 window:
 *   CTL 0x0000  FRAME 0x0270  RC/ROI 0x1000  PARAM 0x1700
 *   SQI 0x2000  SCL   0x2200  SLICE  0x2e20  STATUS 0x4000
 */
#ifndef RKVENC_VEPU511A_REGS_H
#define RKVENC_VEPU511A_REGS_H

#include <linux/bits.h>

#define VEPU511A_VERSION			0x0000
#define   VEPU511A_VERSION_SUB_VER		GENMASK(7, 0)
#define   VEPU511A_VERSION_H264_CAP		BIT(8)
#define   VEPU511A_VERSION_HEVC_CAP		BIT(9)
#define   VEPU511A_VERSION_RES_CAP		GENMASK(15, 12)
#define   VEPU511A_VERSION_OSD_CAP		GENMASK(17, 16)
#define   VEPU511A_VERSION_FILTR_CAP		GENMASK(19, 18)
#define   VEPU511A_VERSION_BFRM_CAP		BIT(20)
#define   VEPU511A_VERSION_FBC_CAP		GENMASK(22, 21)
#define   VEPU511A_VERSION_IP_ID		GENMASK(31, 24)

#define VEPU511A_ENC_STRT			0x0010
#define   VEPU511A_ENC_STRT_LKT_NUM		GENMASK(7, 0)
#define   VEPU511A_ENC_STRT_CMD			GENMASK(10, 8)

#define VEPU511A_ENC_CLR			0x0014
#define   VEPU511A_ENC_CLR_SAFE			BIT(0)
#define   VEPU511A_ENC_CLR_FORCE		BIT(1)

#define VEPU511A_INT_EN				0x0020
#define VEPU511A_INT_MSK			0x0024
#define VEPU511A_INT_CLR			0x0028
#define VEPU511A_INT_STA			0x002c
#define   VEPU511A_INT_ENC_DONE			BIT(0)
#define   VEPU511A_INT_LKT_NODE_DONE		BIT(1)
#define   VEPU511A_INT_SCLR_DONE		BIT(2)
#define   VEPU511A_INT_SLICE_DONE		BIT(3)
#define   VEPU511A_INT_BSF_OFLW			BIT(4)
#define   VEPU511A_INT_BUF_LENS			BIT(5)
#define   VEPU511A_INT_ENC_ERR			BIT(6)
#define   VEPU511A_INT_SRC_ERR			BIT(7)
#define   VEPU511A_INT_WDG			BIT(8)
#define   VEPU511A_INT_LKT_ERR			BIT(9)
#define   VEPU511A_INT_LKT_ERR_STOP		BIT(10)
#define   VEPU511A_INT_LKT_FORCE_STOP		BIT(11)
#define   VEPU511A_INT_JSLICE_DONE		BIT(12)
#define   VEPU511A_INT_JBSF_OFLW		BIT(13)
#define   VEPU511A_INT_JBUF_LENS		BIT(14)
#define   VEPU511A_INT_DVBM_ERR			BIT(15)
#define   VEPU511A_INT_ALL			GENMASK(15, 0)
/* Everything that ends a job badly, apart from the bitstream overflow. */
#define   VEPU511A_INT_ERRORS	(VEPU511A_INT_BUF_LENS | VEPU511A_INT_ENC_ERR | \
				 VEPU511A_INT_SRC_ERR | VEPU511A_INT_WDG | \
				 VEPU511A_INT_LKT_ERR | VEPU511A_INT_LKT_ERR_STOP | \
				 VEPU511A_INT_LKT_FORCE_STOP | VEPU511A_INT_DVBM_ERR)

/* FRAME class: buffer addresses */
#define VEPU511A_ADR_SRC0			0x0280	/* luma */
#define VEPU511A_ADR_SRC1			0x0284	/* chroma */
#define VEPU511A_ADR_SRC2			0x0288
#define VEPU511A_RFPW_H_ADDR			0x028c	/* recon write, FBC header */
#define VEPU511A_RFPW_B_ADDR			0x0290	/* recon write, FBC body */
#define VEPU511A_RFPR_H_ADDR			0x0294	/* reference read, header */
#define VEPU511A_RFPR_B_ADDR			0x0298	/* reference read, body */
#define VEPU511A_DSPW_ADDR			0x02a4	/* 1/4 thumbnail write */
#define VEPU511A_DSPR_ADDR			0x02a8	/* 1/4 thumbnail read */
#define VEPU511A_BSBT_ADDR			0x02b0	/* bitstream ring top */
#define VEPU511A_BSBB_ADDR			0x02b4	/* bitstream ring bottom */
#define VEPU511A_ADR_BSBS			0x02b8	/* bitstream write start */
#define VEPU511A_BSBR_ADDR			0x02bc	/* bitstream read pointer */
#define VEPU511A_ADR_SMEAR_RD			0x02e0
#define VEPU511A_ADR_SMEAR_WR			0x02e4

/*
 * FRAME class: JPEG uses its own source and bitstream address registers,
 * distinct from the H.264 set above (confirmed against a stock RV1126B
 * register capture). Geometry/format/stride registers are shared.
 */
#define VEPU511A_JPEG_BSBT_ADDR			0x0400	/* bitstream ring top */
#define VEPU511A_JPEG_BSBB_ADDR			0x0404	/* bitstream ring bottom */
#define VEPU511A_JPEG_ADR_BSBS			0x0408	/* bitstream write start */
#define VEPU511A_JPEG_BSBR_ADDR			0x040c	/* bitstream read pointer */
#define VEPU511A_JPEG_ADR_SRC0			0x0420	/* luma */
#define VEPU511A_JPEG_ADR_SRC1			0x0424	/* chroma */
#define VEPU511A_JPEG_ADR_SRC2			0x0428
/* Same fields as ENC_RSL, SRC_FILL, SRC_FMT and SRC_STRD0/1, JPEG only */
#define VEPU511A_JPEG_ENC_RSL			0x0440
#define VEPU511A_JPEG_SRC_FILL			0x0444
#define VEPU511A_JPEG_SRC_FMT			0x0448
#define   VEPU511A_JPEG_SRC_FMT_RANGE_EN	BIT(8)
#define   VEPU511A_JPEG_SRC_FMT_RANGE_TO_FULL	BIT(9)
#define VEPU511A_JPEG_SRC_STRD0			0x0464
#define VEPU511A_JPEG_SRC_STRD1			0x0468
/* SCL class: baseline-JPEG quant tables, 3 x 64 u16 (Y, Cb, Cr), two per
 * register, stored as the transposed reciprocal 0x8000 / q. */
#define VEPU511A_JPEG_QTAB			0x2ca0

/* FRAME class: picture */
#define VEPU511A_ENC_PIC			0x0300
#define   VEPU511A_ENC_PIC_ENC_STND		GENMASK(1, 0)
#define   VEPU511A_ENC_PIC_CUR_FRM_REF		BIT(2)
#define   VEPU511A_ENC_PIC_BS_SCP		BIT(4)
#define   VEPU511A_ENC_PIC_QP			GENMASK(13, 8)
#define VEPU511A_ENC_RSL			0x0310
#define   VEPU511A_ENC_RSL_WD8_M1		GENMASK(10, 0)
#define   VEPU511A_ENC_RSL_HD8_M1		GENMASK(26, 16)
#define VEPU511A_SRC_FILL			0x0314
#define   VEPU511A_SRC_FILL_W			GENMASK(5, 0)
#define   VEPU511A_SRC_FILL_H			GENMASK(21, 16)
#define VEPU511A_SRC_FMT			0x0318
#define   VEPU511A_SRC_FMT_RBUV_SWAP		BIT(1)
#define   VEPU511A_SRC_FMT_CFMT			GENMASK(5, 2)
#define     VEPU511A_CFMT_YUV420SP		6
#define     VEPU511A_CFMT_YUYV422		8
#define     VEPU511A_CFMT_UYVY422		9
#define   VEPU511A_SRC_FMT_OUT_420		BIT(7)
#define VEPU511A_SRC_STRD0			0x0334
#define VEPU511A_SRC_STRD1			0x0338
#define VEPU511A_RC_CFG				0x0350
#define   VEPU511A_RC_CFG_RC_EN			BIT(0)
#define   VEPU511A_RC_CFG_AQ_EN			BIT(1)
#define   VEPU511A_RC_CFG_CTU_NUM		GENMASK(31, 12)
#define VEPU511A_RC_QP				0x0354
#define   VEPU511A_RC_QP_RANGE			GENMASK(19, 16)
#define   VEPU511A_RC_QP_MAX			GENMASK(25, 20)
#define   VEPU511A_RC_QP_MIN			GENMASK(31, 26)
#define VEPU511A_RC_TGT				0x0358
#define   VEPU511A_RC_TGT_CTU_EBIT		GENMASK(19, 0)

/* FRAME class: H.264 syntax the hardware writes into the slice header */
#define VEPU511A_SYNT_NAL			0x03b0
#define   VEPU511A_H264_NAL_REF_IDC		GENMASK(1, 0)
#define   VEPU511A_H264_NAL_UNIT_TYPE		GENMASK(6, 2)
#define VEPU511A_SYNT_SPS			0x03b4
#define   VEPU511A_H264_SPS_MAX_FNUM		GENMASK(3, 0)
#define   VEPU511A_H264_SPS_DRCT_8X8		BIT(4)
#define   VEPU511A_H264_SPS_MPOC_LM4		GENMASK(8, 5)
#define   VEPU511A_H264_SPS_POC_TYPE		GENMASK(10, 9)
#define VEPU511A_SYNT_PPS			0x03b8
#define   VEPU511A_H264_PPS_ETPY_MODE		BIT(0)
#define   VEPU511A_H264_PPS_TRNS_8X8		BIT(1)
#define   VEPU511A_H264_PPS_CSIP_FLAG		BIT(2)
#define   VEPU511A_H264_PPS_NUM_REF0_IDX	GENMASK(4, 3)
#define   VEPU511A_H264_PPS_NUM_REF1_IDX	GENMASK(6, 5)
#define   VEPU511A_H264_PPS_PIC_INIT_QP		GENMASK(12, 7)
#define   VEPU511A_H264_PPS_CB_OFST		GENMASK(17, 13)
#define   VEPU511A_H264_PPS_CR_OFST		GENMASK(22, 18)
#define   VEPU511A_H264_PPS_DBF_CP_FLG		BIT(24)
#define VEPU511A_SYNT_SLI0			0x03bc
#define   VEPU511A_H264_SLI0_SLI_TYPE		GENMASK(1, 0)
#define   VEPU511A_H264_SLI0_PPS_ID		GENMASK(9, 2)
#define   VEPU511A_H264_SLI0_FRM_NUM		GENMASK(31, 16)
#define VEPU511A_SYNT_SLI1			0x03c0
#define   VEPU511A_H264_SLI1_IDR_PID		GENMASK(15, 0)
#define   VEPU511A_H264_SLI1_POC_LSB		GENMASK(31, 16)
#define VEPU511A_SYNT_SLI2			0x03c4
#define   VEPU511A_H264_SLI2_BETA_OFST		GENMASK(6, 3)
#define   VEPU511A_H264_SLI2_ALPH_OFST		GENMASK(10, 7)
#define   VEPU511A_H264_SLI2_DIS_DBLK_IDC	GENMASK(12, 11)
#define VEPU511A_SYNT_REFM0			0x03c8

#define VEPU511A_HW_CNT_CLR			0x5300

/* STATUS class */
#define VEPU511A_ST_BS_LEN_L32			0x4000
#define VEPU511A_ST_SSE_BSL			0x4004
#define   VEPU511A_ST_BS_LEN_H8			GENMASK(7, 0)
#define VEPU511A_ST_QP_SUM			0x400c
#define VEPU511A_ST_ENC				0x4020
#define   VEPU511A_ST_ENC_BUSY			GENMASK(1, 0)
#define   VEPU511A_ST_ENC_SCLR			BIT(2)
/* JPEG encoded byte count (the vendor HAL's jpeg_head_bits_l32). */
#define VEPU511A_ST_JPEG_BS_LEN			0x4064

#define VEPU511A_REG_WINDOW			0x6000

#endif
