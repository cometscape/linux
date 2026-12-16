// SPDX-License-Identifier: GPL-2.0-only
/*
 * VEPU511A (RV1126B RKVENC) register interface.
 *
 * Bring-up stage: H.264 by replaying a register image captured at 1080p
 * from the vendor encoder (rkvenc-vepu511a-golden.c) with the per-frame fields
 * (addresses, geometry, syntax, QP) computed here. HEVC and widths over 4096
 * fail with -EOPNOTSUPP.
 */

#include <linux/bitfield.h>
#include <linux/device.h>
#include <linux/io.h>
#include <linux/sizes.h>
#include <linux/videodev2.h>

#include "rkvenc-vepu511a-golden.h"
#include "rkvenc-vepu511a-jpeg-golden.h"
#include "rkvenc-vepu511a-regs.h"
#include "rkvenc.h"

/* Register image: every class lives in the one direct-mapped window. */
struct rkvenc_vepu511a_img {
	u32 regs[VEPU511A_REG_WINDOW / 4];
};

static int rkvenc_vepu511a_init(struct rkvenc_dev *dev)
{
	u32 ver = readl(dev->regs + VEPU511A_VERSION);

	dev_info(dev->dev,
		 "VEPU511A ip_id 0x%02lx sub_ver 0x%02lx h264 %lu hevc %lu res_cap %lu bfrm %lu fbc %lu (0x%08x)\n",
		 FIELD_GET(VEPU511A_VERSION_IP_ID, ver),
		 FIELD_GET(VEPU511A_VERSION_SUB_VER, ver),
		 FIELD_GET(VEPU511A_VERSION_H264_CAP, ver),
		 FIELD_GET(VEPU511A_VERSION_HEVC_CAP, ver),
		 FIELD_GET(VEPU511A_VERSION_RES_CAP, ver),
		 FIELD_GET(VEPU511A_VERSION_BFRM_CAP, ver),
		 FIELD_GET(VEPU511A_VERSION_FBC_CAP, ver), ver);

	if (!(ver & VEPU511A_VERSION_H264_CAP)) {
		dev_err(dev->dev, "no H.264 capability, not a VEPU511A?\n");
		return -ENODEV;
	}

	/* TODO: derive from res_cap once its encoding is known. */
	dev->max_width = 4096;
	dev->max_height = 2304;

	dev->img = devm_kzalloc(dev->dev, sizeof(struct rkvenc_vepu511a_img),
				GFP_KERNEL);
	return dev->img ? 0 : -ENOMEM;
}

#define H264_NAL_SLICE		1
#define H264_NAL_IDR		5
#define H264_SLICE_P		0
#define H264_SLICE_I		2

/*
 * Past 4096 pixels the vendor HAL adds an external line buffer, which this
 * backend doesn't set up. Below it, nothing in the H.264 register image
 * depends on frame size apart from what vepu511a_frame_patch() computes.
 */
#define VEPU511A_MAX_W_NO_EXT_LINE_BUF	4096

static inline void img_set(u32 *r, u32 reg, u32 val)
{
	r[reg / 4] = val;
}

static inline void img_field(u32 *r, u32 reg, u32 mask, u32 val)
{
	r[reg / 4] = (r[reg / 4] & ~mask) | ((val << __ffs(mask)) & mask);
}

/* Slice-header syntax, mirroring what rkvenc-nal.c puts in the SPS/PPS. */
static void vepu511a_h264_syntax(const struct rkvenc_frame *f, u32 *r)
{
	const struct rkvenc_h264_seq *seq = f->h264.seq;
	const struct rkvenc_h264_pic *pic = &f->h264;

	img_set(r, VEPU511A_SYNT_NAL,
		FIELD_PREP(VEPU511A_H264_NAL_REF_IDC, pic->nal_ref_idc) |
		FIELD_PREP(VEPU511A_H264_NAL_UNIT_TYPE,
			   f->intra ? H264_NAL_IDR : H264_NAL_SLICE));
	img_set(r, VEPU511A_SYNT_SPS,
		FIELD_PREP(VEPU511A_H264_SPS_MAX_FNUM, seq->log2_max_frame_num_m4) |
		VEPU511A_H264_SPS_DRCT_8X8 |
		FIELD_PREP(VEPU511A_H264_SPS_MPOC_LM4, seq->log2_max_poc_lsb_m4));
	img_set(r, VEPU511A_SYNT_PPS,
		(seq->cabac ? VEPU511A_H264_PPS_ETPY_MODE : 0) |
		(seq->transform_8x8 ? VEPU511A_H264_PPS_TRNS_8X8 : 0) |
		FIELD_PREP(VEPU511A_H264_PPS_PIC_INIT_QP, seq->pic_init_qp) |
		FIELD_PREP(VEPU511A_H264_PPS_CB_OFST,
			   rkvenc_s2u(seq->chroma_qp_offset, 5)) |
		FIELD_PREP(VEPU511A_H264_PPS_CR_OFST,
			   rkvenc_s2u(seq->chroma_qp_offset, 5)) |
		VEPU511A_H264_PPS_DBF_CP_FLG);
	img_set(r, VEPU511A_SYNT_SLI0,
		FIELD_PREP(VEPU511A_H264_SLI0_SLI_TYPE,
			   f->intra ? H264_SLICE_I : H264_SLICE_P) |
		FIELD_PREP(VEPU511A_H264_SLI0_FRM_NUM, pic->frame_num));
	img_set(r, VEPU511A_SYNT_SLI1,
		FIELD_PREP(VEPU511A_H264_SLI1_IDR_PID,
			   f->intra ? pic->idr_pic_id : 0xffff) |
		FIELD_PREP(VEPU511A_H264_SLI1_POC_LSB, pic->poc_lsb));
	img_set(r, VEPU511A_SYNT_SLI2,
		FIELD_PREP(VEPU511A_H264_SLI2_DIS_DBLK_IDC, seq->dblk_idc) |
		FIELD_PREP(VEPU511A_H264_SLI2_ALPH_OFST,
			   rkvenc_s2u(seq->alpha_offset, 4)) |
		FIELD_PREP(VEPU511A_H264_SLI2_BETA_OFST,
			   rkvenc_s2u(seq->beta_offset, 4)));
	/* Sliding-window marking, no reordering: all MMCO fields zero. */
	img_set(r, VEPU511A_SYNT_REFM0, 0);
}

/*
 * Rate control. The core runs frame-level RC in software and picks f->qp;
 * with f->rc == NULL (all it passes today) the hardware's CTU-level RC
 * stays off so the frame encodes at exactly that QP, as on vepu541.
 */
static void vepu511a_rc(const struct rkvenc_frame *f, u32 *r)
{
	u32 qp_max = f->qp_max ?: RKVENC_QP_MAX;

	WARN_ONCE(f->rc, "VEPU511A: hardware CTU rate control not implemented\n");

	img_set(r, VEPU511A_RC_CFG, f->aq ? VEPU511A_RC_CFG_AQ_EN : 0);
	img_set(r, VEPU511A_RC_QP,
		FIELD_PREP(VEPU511A_RC_QP_RANGE, 0) |
		FIELD_PREP(VEPU511A_RC_QP_MAX, min_t(u32, qp_max, RKVENC_QP_MAX)) |
		FIELD_PREP(VEPU511A_RC_QP_MIN, min_t(u32, f->qp_min, qp_max)));
	img_set(r, VEPU511A_RC_TGT, 0);
}

static u32 vepu511a_src_fmt(u32 fourcc)
{
	switch (fourcc) {
	case V4L2_PIX_FMT_YUYV:
		return FIELD_PREP(VEPU511A_SRC_FMT_CFMT, VEPU511A_CFMT_YUYV422);
	case V4L2_PIX_FMT_YVYU:
		return FIELD_PREP(VEPU511A_SRC_FMT_CFMT, VEPU511A_CFMT_YUYV422) |
		       VEPU511A_SRC_FMT_RBUV_SWAP;
	case V4L2_PIX_FMT_UYVY:
		return FIELD_PREP(VEPU511A_SRC_FMT_CFMT, VEPU511A_CFMT_UYVY422);
	case V4L2_PIX_FMT_VYUY:
		return FIELD_PREP(VEPU511A_SRC_FMT_CFMT, VEPU511A_CFMT_UYVY422) |
		       VEPU511A_SRC_FMT_RBUV_SWAP;
	default:	/* NV12, NV12M */
		return FIELD_PREP(VEPU511A_SRC_FMT_CFMT, VEPU511A_CFMT_YUV420SP);
	}
}

/* Everything that changes per frame, on top of the golden image. */
static void vepu511a_frame_patch(const struct rkvenc_frame *f, u32 *r)
{
	u32 w16 = ALIGN(f->src.width, 16), h16 = ALIGN(f->src.height, 16);

	img_set(r, VEPU511A_ENC_RSL,
		FIELD_PREP(VEPU511A_ENC_RSL_WD8_M1, w16 / 8 - 1) |
		FIELD_PREP(VEPU511A_ENC_RSL_HD8_M1, h16 / 8 - 1));
	img_set(r, VEPU511A_SRC_FILL,
		FIELD_PREP(VEPU511A_SRC_FILL_W, w16 - f->src.width) |
		FIELD_PREP(VEPU511A_SRC_FILL_H, h16 - f->src.height));
	img_set(r, VEPU511A_SRC_STRD0, f->src.stride[0]);
	img_set(r, VEPU511A_SRC_STRD1, f->src.stride[1]);

	/*
	 * NV12: luma, then one interleaved chroma plane. Packed 4:2:2: one
	 * plane (the core passes plane[1] == plane[0]); encoded as 4:2:0.
	 */
	img_set(r, VEPU511A_SRC_FMT, vepu511a_src_fmt(f->src.fourcc) |
				    VEPU511A_SRC_FMT_OUT_420);
	img_set(r, VEPU511A_ADR_SRC0, f->src.plane[0]);
	img_set(r, VEPU511A_ADR_SRC1, f->src.plane[1]);
	img_set(r, VEPU511A_ADR_SRC2, f->src.plane[1]);

	/* Reconstruction and reference (an IDR "references" its own slot). */
	img_set(r, VEPU511A_RFPW_H_ADDR, f->recon.rfp_hdr);
	img_set(r, VEPU511A_RFPW_B_ADDR, f->recon.rfp_body);
	img_set(r, VEPU511A_RFPR_H_ADDR, f->ref.rfp_hdr);
	img_set(r, VEPU511A_RFPR_B_ADDR, f->ref.rfp_body);
	img_set(r, VEPU511A_DSPW_ADDR, f->recon.dsp);
	img_set(r, VEPU511A_DSPR_ADDR, f->ref.dsp);
	img_set(r, VEPU511A_ADR_SMEAR_WR, f->recon.cmv);
	img_set(r, VEPU511A_ADR_SMEAR_RD, f->ref.cmv);

	/*
	 * Linear bitstream buffer: the hardware appends after the headers the
	 * core already wrote at the front. The read pointer stays at the
	 * bottom so running off the top reads as an overflow, not a wrap.
	 */
	img_set(r, VEPU511A_BSBB_ADDR, f->bs.base);
	img_set(r, VEPU511A_BSBT_ADDR, f->bs.base + f->bs.size - 1);
	img_set(r, VEPU511A_ADR_BSBS, f->bs.base + f->bs.offset);
	img_set(r, VEPU511A_BSBR_ADDR, f->bs.base);

	img_field(r, VEPU511A_ENC_PIC, VEPU511A_ENC_PIC_QP, f->qp);
	img_field(r, VEPU511A_ENC_PIC, VEPU511A_ENC_PIC_CUR_FRM_REF,
		  f->referenced);

	vepu511a_rc(f, r);
	vepu511a_h264_syntax(f, r);
}

/*
 * Baseline JPEG, picture-format mode 2 of the same core. The vendor driver
 * writes a strict subset of the H.264 register set for JPEG; we replay the
 * captured JPEG image and overwrite geometry, the JPEG source/bitstream
 * addresses (a different register set from H.264), and the quant tables.
 *
 * Scope and known limitations (validated on RV1126B silicon, 2026-12-16):
 *  - Input is NV12 (4:2:0 semi-planar) only. The stock encoder always fed
 *    JPEG NV12 (the captured golden has SRC_FMT CFMT=0 with the chroma plane
 *    at +w*h), and in picture-format mode the core does NOT honor the UYVY
 *    SRC_FMT CFMT bit the way H.264 mode does on this same core: packed UYVY
 *    is then read as planar and comes out striped with a magenta cast. Do
 *    NOT point a UYVY 4:2:2 producer at this path (e.g. ustreamer
 *    --encoder=m2m-image on the rkcif UYVY capture) without first teaching
 *    picture-mode to honor the packed-format bits.
 *  - Output is ~8x larger than CPU libjpeg at the same nominal quality (poor
 *    quant/entropy efficiency); tune the quant tables before using this as an
 *    MJPEG stream source. Direct-V4L2 NV12 encodes/snapshots are fine.
 */
static void vepu511a_jpeg_patch(const struct rkvenc_frame *f, u32 *r)
{
	u32 w8 = ALIGN(f->src.width, 8), h8 = ALIGN(f->src.height, 8);
	const u16 *q = f->jpeg.qtab_regs;
	unsigned int i;

	img_set(r, VEPU511A_ENC_RSL,
		FIELD_PREP(VEPU511A_ENC_RSL_WD8_M1, w8 / 8 - 1) |
		FIELD_PREP(VEPU511A_ENC_RSL_HD8_M1, h8 / 8 - 1));
	img_set(r, VEPU511A_SRC_FILL,
		FIELD_PREP(VEPU511A_SRC_FILL_W, w8 - f->src.width) |
		FIELD_PREP(VEPU511A_SRC_FILL_H, h8 - f->src.height));
	img_set(r, VEPU511A_SRC_STRD0, f->src.stride[0]);
	img_set(r, VEPU511A_SRC_STRD1, f->src.stride[1]);
	img_set(r, VEPU511A_SRC_FMT,
		vepu511a_src_fmt(f->src.fourcc) | VEPU511A_SRC_FMT_OUT_420);

	img_set(r, VEPU511A_JPEG_ADR_SRC0, f->src.plane[0]);
	img_set(r, VEPU511A_JPEG_ADR_SRC1, f->src.plane[1]);
	img_set(r, VEPU511A_JPEG_ADR_SRC2, f->src.plane[1]);

	/* Linear bitstream buffer; the hardware appends after the JFIF header
	 * the core wrote at the front (f->bs.offset). */
	img_set(r, VEPU511A_JPEG_BSBB_ADDR, f->bs.base);
	img_set(r, VEPU511A_JPEG_BSBT_ADDR, f->bs.base + f->bs.size - 1);
	img_set(r, VEPU511A_JPEG_ADR_BSBS, f->bs.base + f->bs.offset);
	img_set(r, VEPU511A_JPEG_BSBR_ADDR, f->bs.base);

	/* 3 x 64 u16 quant tables, two entries per 32-bit register. */
	for (i = 0; i < 192; i += 2)
		img_set(r, VEPU511A_JPEG_QTAB + i * 2, rkvenc_pair(q[i], q[i + 1]));
}

static int rkvenc_vepu511a_jpeg_run(struct rkvenc_dev *dev,
				    const struct rkvenc_frame *f)
{
	struct rkvenc_vepu511a_img *img = dev->img;
	void __iomem *regs = dev->regs;
	unsigned int i;
	u32 off;

	for (i = 0; i < VEPU511A_JPEG_GOLDEN_N; i++)
		img->regs[rkvenc_vepu511a_jpeg_golden_off[i] / 4] =
			rkvenc_vepu511a_jpeg_golden_val[i];
	vepu511a_jpeg_patch(f, img->regs);

	/* Encode-done and the JPEG bitstream-overflow/length interrupts; the
	 * captured image enables all 15 sources, most of which don't end a job. */
	img->regs[VEPU511A_INT_EN / 4] = VEPU511A_INT_ENC_DONE |
					 VEPU511A_INT_JBSF_OFLW |
					 VEPU511A_INT_JBUF_LENS |
					 VEPU511A_INT_ERRORS;

	writel(VEPU511A_INT_ALL, regs + VEPU511A_INT_CLR);
	for (i = 0; i < VEPU511A_JPEG_GOLDEN_N; i++) {
		off = rkvenc_vepu511a_jpeg_golden_off[i];
		writel_relaxed(img->regs[off / 4], regs + off);
	}
	writel(FIELD_PREP(VEPU511A_ENC_STRT_CMD, 1), regs + VEPU511A_ENC_STRT);
	return 0;
}

static int rkvenc_vepu511a_run(struct rkvenc_dev *dev,
			       const struct rkvenc_frame *f)
{
	struct rkvenc_vepu511a_img *img = dev->img;
	const u32 *golden;
	void __iomem *regs = dev->regs;
	unsigned int i;
	u32 off;

	if (ALIGN(f->src.width, 64) > VEPU511A_MAX_W_NO_EXT_LINE_BUF) {
		dev_err_once(dev->dev,
			     "VEPU511A: widths over %u need the external line buffer (got %u)\n",
			     VEPU511A_MAX_W_NO_EXT_LINE_BUF, f->src.width);
		return -EOPNOTSUPP;
	}

	/* JPEG is picture-format mode 2 of this same core. HEVC has no backend. */
	if (f->codec == RKVENC_CODEC_JPEG)
		return rkvenc_vepu511a_jpeg_run(dev, f);
	if (f->codec != RKVENC_CODEC_H264) {
		dev_err_once(dev->dev,
			     "VEPU511A: only H.264 and JPEG are implemented (codec %d)\n",
			     f->codec);
		return -EOPNOTSUPP;
	}

	golden = f->intra ? rkvenc_vepu511a_golden_idr : rkvenc_vepu511a_golden_p;
	for (i = 0; i < VEPU511A_GOLDEN_N; i++)
		img->regs[rkvenc_vepu511a_golden_off[i] / 4] = golden[i];
	vepu511a_frame_patch(f, img->regs);
	/*
	 * The captured image enables every source (0x7fff), including
	 * link-table and slice done, which don't end a job. Only take the
	 * interrupts that do, so a non-terminal one can't be mistaken for a
	 * failed frame.
	 */
	img->regs[VEPU511A_INT_EN / 4] = VEPU511A_INT_ENC_DONE |
					 VEPU511A_INT_SCLR_DONE |
					 VEPU511A_INT_BSF_OFLW |
					 VEPU511A_INT_ERRORS;

	/* Status latches across a start; clear it first. */
	writel(VEPU511A_INT_ALL, regs + VEPU511A_INT_CLR);

	/* Same order as the vendor driver; ENC_STRT is not in the table. */
	for (i = 0; i < VEPU511A_GOLDEN_N; i++) {
		off = rkvenc_vepu511a_golden_off[i];
		writel_relaxed(img->regs[off / 4], regs + off);
	}

	/* Order every relaxed write before the start. */
	writel(FIELD_PREP(VEPU511A_ENC_STRT_CMD, 1), regs + VEPU511A_ENC_STRT);
	return 0;
}

static void rkvenc_vepu511a_result(struct rkvenc_dev *dev, u32 *bytes,
				   u32 *qp_sum)
{
	/* JPEG reports its encoded length in a separate status register and
	 * has no QP accounting. */
	if (dev->job_ctx && dev->job_ctx->codec == RKVENC_CODEC_JPEG) {
		*bytes = readl(dev->regs + VEPU511A_ST_JPEG_BS_LEN);
		*qp_sum = 0;
		return;
	}

	/* The high 8 bits of the length only matter past 4 GiB. */
	*bytes = readl(dev->regs + VEPU511A_ST_BS_LEN_L32);
	*qp_sum = readl(dev->regs + VEPU511A_ST_QP_SUM);
}

static u32 rkvenc_vepu511a_irq_ack(struct rkvenc_dev *dev)
{
	u32 sta, ev = 0;

	sta = readl(dev->regs + VEPU511A_INT_STA);
	if (!sta)
		return 0;

	writel(sta, dev->regs + VEPU511A_INT_CLR);
	/* Read back to flush the posted clear write. */
	readl(dev->regs + VEPU511A_INT_STA);

	if (sta & VEPU511A_INT_ENC_DONE)
		ev |= RKVENC_EV_DONE;
	if (sta & VEPU511A_INT_SCLR_DONE)
		ev |= RKVENC_EV_SCLR;
	if (sta & (VEPU511A_INT_BSF_OFLW | VEPU511A_INT_JBSF_OFLW))
		ev |= RKVENC_EV_OFLW;
	if (sta & VEPU511A_INT_ERRORS)
		ev |= RKVENC_EV_ERROR;
	return ev ?: RKVENC_EV_OTHER;
}

static bool rkvenc_vepu511a_force_clear(struct rkvenc_dev *dev)
{
	void __iomem *regs = dev->regs;

	writel(VEPU511A_INT_ALL, regs + VEPU511A_INT_MSK);
	writel(VEPU511A_ENC_CLR_FORCE, regs + VEPU511A_ENC_CLR);
	writel(0, regs + VEPU511A_ENC_CLR);
	writel(VEPU511A_INT_ALL, regs + VEPU511A_INT_CLR);
	readl(regs + VEPU511A_INT_STA);
	writel(0, regs + VEPU511A_INT_MSK);

	return !(readl(regs + VEPU511A_ST_ENC) & VEPU511A_ST_ENC_BUSY);
}

static void rkvenc_vepu511a_safe_clear_start(struct rkvenc_dev *dev)
{
	void __iomem *regs = dev->regs;

	writel(VEPU511A_INT_ALL & ~VEPU511A_INT_SCLR_DONE,
	       regs + VEPU511A_INT_MSK);
	writel(VEPU511A_INT_ALL, regs + VEPU511A_INT_CLR);
	writel(VEPU511A_ENC_CLR_SAFE, regs + VEPU511A_ENC_CLR);
}

static void rkvenc_vepu511a_unmask_all(struct rkvenc_dev *dev)
{
	writel(0, dev->regs + VEPU511A_INT_MSK);
}

/*
 * H.264 reconstruction/reference slot: FBC header + body, a 1/4 thumbnail
 * for coarse ME, and the per-frame anti-smear buffer (carried in ->cmv).
 * Height is padded by 16 lines like the vendor HAL; the header rounds to
 * 4 KiB as on the hardware we captured.
 */
static void rkvenc_vepu511a_slot_sizes(enum rkvenc_codec codec, u32 width,
				       u32 height, struct rkvenc_slot_sizes *sz)
{
	u32 aw = ALIGN(width, 64), ah = ALIGN(height, 16) + 16;

	memset(sz, 0, sizeof(*sz));
	if (codec != RKVENC_CODEC_H264)
		return;		/* HEVC not implemented: allocation fails */

	sz->rfp_hdr = ALIGN(aw * ah / 64, SZ_4K);
	sz->rfp_body = aw * ah * 3 / 2;
	/* Not aw / 64 * (ah / 64): ah is only 16-aligned, as in MPP. */
	sz->dsp = ALIGN(aw / 64 * ah / 64 * 256, SZ_8K);
	sz->cmv = ALIGN(aw / 64, 16) * ALIGN(ah / 16, 16);
}

const struct rkvenc_hw_ops rkvenc_vepu511a_hw_ops = {
	.init = rkvenc_vepu511a_init,
	.run = rkvenc_vepu511a_run,
	.result = rkvenc_vepu511a_result,
	.irq_ack = rkvenc_vepu511a_irq_ack,
	.force_clear = rkvenc_vepu511a_force_clear,
	.safe_clear_start = rkvenc_vepu511a_safe_clear_start,
	.unmask_all = rkvenc_vepu511a_unmask_all,
	.slot_sizes = rkvenc_vepu511a_slot_sizes,
};
