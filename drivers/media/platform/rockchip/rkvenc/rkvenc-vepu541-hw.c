// SPDX-License-Identifier: GPL-2.0-only
/*
 * RKVENC v1 (vepu540/vepu541) register interface: program one frame from
 * the image built by rkvenc_vepu541_img_build(), read back the result, and
 * the interrupt/clear primitives the core's job and recovery policy uses.
 *
 * Moved out of rkvenc.c unchanged so other encoder generations can provide
 * their own struct rkvenc_hw_ops.
 */

#include <linux/device.h>
#include <linux/io.h>

#include "rkvenc-vepu541-regs.h"
#include "rkvenc.h"

static int rkvenc_vepu541_init(struct rkvenc_dev *dev)
{
	u32 ver, pic_size;

	/* Read VERSION to derive the size limit (design/03 step 6). */
	ver = readl(dev->regs + RKVENC_VERSION);
	pic_size = (ver >> 12) & 0xf;
	switch (pic_size) {
	case 0:
		dev->max_width = 4096;
		dev->max_height = 2304;
		break;
	case 1:
		dev->max_width = 1920;
		dev->max_height = 1088;
		break;
	default:
		dev_warn(dev->dev, "unknown VERSION pic_size %u (0x%08x)\n",
			 pic_size, ver);
		dev->max_width = 4096;
		dev->max_height = 2304;
		break;
	}
	if (pic_size != 0)
		dev_info(dev->dev, "RKVENC VERSION 0x%08x (pic_size %u)\n",
			 ver, pic_size);

	dev->img = devm_kzalloc(dev->dev, sizeof(struct rkvenc_img),
				GFP_KERNEL);
	return dev->img ? 0 : -ENOMEM;
}

/* Build and program one frame. */
static int rkvenc_vepu541_run(struct rkvenc_dev *dev,
			      const struct rkvenc_frame *f)
{
	struct rkvenc_img *img = dev->img;
	void __iomem *regs = dev->regs;
	unsigned int a;
	int ret;

	ret = rkvenc_vepu541_img_build(f, img);
	if (WARN_ON(ret))
		return ret;

	/*
	 * INT_STA latches across a start; clear it first (lab harness
	 * spec/11 4.1, design/02 7). The relaxed writes below are ordered
	 * before the final ENC_STRT writel() (design/02 10.2 step 5).
	 */
	writel(RKVENC_INT_ALL, regs + RKVENC_INT_CLR);

	/* L2 window, ascending, with address auto-increment (spec/01 2.2). */
	writel(RKVENC_L2_FIRST | RKVENC_L2CFG_ADDR_AUTO_INC,
	       regs + RKVENC_L2CFG_ADDR);
	for (a = RKVENC_L2_FIRST; a <= img->l2_last; a += 4)
		writel(img->l2[a / 4], regs + RKVENC_L2CFG_WDATA);

	/*
	 * L1 configuration, descending. Skip VERSION/ENC_STRT (below the
	 * window), ENC_CLR and the gaps of spec/02 4, which
	 * rkvenc_vepu541_l1_written() already excludes; ENC_CLR (0x008)
	 * is intentionally omitted (design/02 10.2).
	 */
	for (a = RKVENC_L1_CFG_END - 4; a >= 0x00c; a -= 4)
		if (rkvenc_vepu541_l1_written(a))
			writel(img->l1[a / 4], regs + a);

	/* Order every relaxed write before the start (spec/01 5.4). */
	writel(img->enc_strt, regs + RKVENC_ENC_STRT);
	return 0;
}

static void rkvenc_vepu541_result(struct rkvenc_dev *dev, u32 *bytes,
				  u32 *qp_sum)
{
	void __iomem *regs = dev->regs;

	*bytes = FIELD_GET(RKVENC_ST_BSL_LEN, readl(regs + RKVENC_ST_BSL));
	*qp_sum = readl(regs + RKVENC_ST_SSE_QP) & GENMASK(23, 0);
}

/* Hard IRQ: latch INT_STA, clear it, map it to RKVENC_EV_*. */
static u32 rkvenc_vepu541_irq_ack(struct rkvenc_dev *dev)
{
	u32 sta, ev = 0;

	sta = readl(dev->regs + RKVENC_INT_STA);
	if (!sta)
		return 0;

	writel(sta, dev->regs + RKVENC_INT_CLR);
	/* Read INT_STA back to flush the posted clear write (design/02 7). */
	readl(dev->regs + RKVENC_INT_STA);

	if (sta & RKVENC_INT_ENC_DONE)
		ev |= RKVENC_EV_DONE;
	if (sta & RKVENC_INT_SCLR_DONE)
		ev |= RKVENC_EV_SCLR;
	if (sta & RKVENC_INT_OFLW)
		ev |= RKVENC_EV_OFLW;
	if (sta & RKVENC_INT_ERRORS & ~RKVENC_INT_OFLW)
		ev |= RKVENC_EV_ERROR;
	/* A non-event bit (LKT/slice done) still means the IRQ was ours. */
	return ev ?: RKVENC_EV_OTHER;
}

static bool rkvenc_vepu541_force_clear(struct rkvenc_dev *dev)
{
	void __iomem *regs = dev->regs;

	writel(RKVENC_INT_ALL, regs + RKVENC_INT_MSK);
	writel(RKVENC_ENC_CLR_FORCE, regs + RKVENC_ENC_CLR);
	writel(0, regs + RKVENC_ENC_CLR);
	writel(RKVENC_INT_ALL, regs + RKVENC_INT_CLR);
	readl(regs + RKVENC_INT_STA);
	writel(0, regs + RKVENC_INT_MSK);

	return !(readl(regs + RKVENC_ST_ENC) & GENMASK(1, 0));
}

static void rkvenc_vepu541_safe_clear_start(struct rkvenc_dev *dev)
{
	void __iomem *regs = dev->regs;

	/*
	 * Mask every source except safe-clear, clear all latched status
	 * (design/02 13 step 1), then request the safe clear.
	 */
	writel(RKVENC_INT_ALL & ~RKVENC_INT_SCLR_DONE, regs + RKVENC_INT_MSK);
	writel(RKVENC_INT_ALL, regs + RKVENC_INT_CLR);
	writel(RKVENC_ENC_CLR_SAFE, regs + RKVENC_ENC_CLR);
}

static void rkvenc_vepu541_unmask_all(struct rkvenc_dev *dev)
{
	writel(0, dev->regs + RKVENC_INT_MSK);
}

const struct rkvenc_hw_ops rkvenc_vepu541_hw_ops = {
	.init = rkvenc_vepu541_init,
	.run = rkvenc_vepu541_run,
	.result = rkvenc_vepu541_result,
	.irq_ack = rkvenc_vepu541_irq_ack,
	.force_clear = rkvenc_vepu541_force_clear,
	.safe_clear_start = rkvenc_vepu541_safe_clear_start,
	.unmask_all = rkvenc_vepu541_unmask_all,
	.slot_sizes = rkvenc_vepu541_slot_sizes,
};
