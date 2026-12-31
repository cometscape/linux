// SPDX-License-Identifier: GPL-2.0-only
/*
 * Rockchip RKVENC v1 platform driver: probe/remove, clocks, resets, power
 * management, the interrupt (hard + threaded) model, the job watchdog and
 * the hardware programming of one frame.
 *
 * The validated register image is built by the codec-neutral engine in
 * rkvenc-vepu541*.c (rkvenc_vepu541_img_build()); this file only writes
 * that image to the device and reacts to its completion. See
 * design/02-architecture.md section 7 (interrupt/job/watchdog) and
 * section 10 (register programming).
 */

#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/reset.h>

#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>

#include "rkvenc.h"

/*
 * Job watchdog delay. design/04 section 1.2 lists this as C1, "needs
 * approval": a bound is unavoidable because the awaited event (the
 * frame-done interrupt) is exactly the one that failed to arrive. The
 * lab harness measures the worst frame at 4096x2304 HEVC P as 40.8 ms;
 * one second leaves a wide safety factor for lower core clocks and
 * scheduling variance. Replace with the owner-approved value when known.
 */
#define RKVENC_WATCHDOG_MS	1000

/*
 * Safe-clear completion bound (design/04 C3, "needs approval"). Only a
 * safety net for the wait on sclr_done during recovery; derived generous
 * placeholder until measured.
 */
#define RKVENC_SAFE_CLEAR_MS	100

/*
 * CRU reset pulse (design/04 C4, "needs approval"). Rockchip soft-reset
 * ops have assert/deassert only, so this is the delay between the two.
 * Derived placeholder; the vendor's 5 us has no stated derivation.
 */
#define RKVENC_RESET_PULSE_US	5

static const struct rkvenc_variant rkvenc_variant_rv1126 = {
	.vepu540 = false,
	.yuv422_packed = true,
	.ops = &rkvenc_vepu541_hw_ops,
};

static const struct rkvenc_variant rkvenc_variant_rk3568 = {
	.vepu540 = true,
	.ops = &rkvenc_vepu541_hw_ops,
};

static const struct rkvenc_variant rkvenc_variant_rv1126b = {
	.yuv422_packed = true,
	.h264_only = true,	/* VEPU511A backend has no HEVC path yet */
	.jpeg = true,		/* ...but it does baseline JPEG (fmt mode 2) */
	.ops = &rkvenc_vepu511a_hw_ops,
};

/* rkvenc_hw_run(): build and program one frame, arm the watchdog. */
int rkvenc_hw_run(struct rkvenc_dev *dev, const struct rkvenc_frame *f)
{
	int ret;

	/*
	 * A timed out job must not be judged by the previous status. Safe to
	 * reset here: no interrupt can arrive before ops->run() starts the job.
	 */
	dev->irq_sta = 0;

	/*
	 * Arm the watchdog before the start: a short frame can complete, and
	 * the IRQ thread cancel the watchdog, before a later arm would run.
	 * mod_delayed_work() also replaces any deadline left over from an
	 * earlier job instead of keeping it.
	 */
	mod_delayed_work(system_wq, &dev->watchdog,
			 msecs_to_jiffies(RKVENC_WATCHDOG_MS));

	ret = dev->variant->ops->run(dev, f);
	if (ret)
		cancel_delayed_work(&dev->watchdog);
	return ret;
}

/* *int_sta is the RKVENC_EV_* mask latched by the hard IRQ. */
void rkvenc_hw_status_read(struct rkvenc_dev *dev, u32 *int_sta, u32 *bytes,
			   u32 *qp_sum)
{
	*int_sta = dev->irq_sta;
	dev->variant->ops->result(dev, bytes, qp_sum);
}

/*
 * Recovery runs from the threaded handler of an IRQF_ONESHOT interrupt, with
 * the line masked until it returns, so the hard IRQ cannot report the safe
 * clear there: poll the status through the variant's ack as well. From the
 * watchdog the hard IRQ may consume the status first; it then completes
 * sclr_done, which is checked too.
 */
static bool rkvenc_wait_safe_clear(struct rkvenc_dev *dev)
{
	unsigned long timeout = jiffies + msecs_to_jiffies(RKVENC_SAFE_CLEAR_MS);

	do {
		if (try_wait_for_completion(&dev->sclr_done) ||
		    (dev->variant->ops->irq_ack(dev) & RKVENC_EV_SCLR))
			return true;
		usleep_range(100, 200);
	} while (time_before(jiffies, timeout));

	return try_wait_for_completion(&dev->sclr_done);
}

void rkvenc_hw_recover(struct rkvenc_dev *dev)
{
	const struct rkvenc_hw_ops *ops = dev->variant->ops;

	if (ops->force_clear(dev))
		return;

	dev_err(dev->dev, "job did not stop on force clear, resetting\n");

	/* Safe clear, then wait for it to finish before the CRU reset. */
	reinit_completion(&dev->sclr_done);
	ops->safe_clear_start(dev);
	if (!rkvenc_wait_safe_clear(dev))
		dev_warn(dev->dev, "safe clear did not complete\n");

	/* Full CRU reset (design/02 13 step 3a). */
	if (dev->num_resets) {
		reset_control_bulk_assert(dev->num_resets, dev->resets);
		udelay(RKVENC_RESET_PULSE_US);
		reset_control_bulk_deassert(dev->num_resets, dev->resets);
	}

	/* Re-enable all interrupt sources. */
	ops->unmask_all(dev);
}

/* Hard IRQ: latch and clear the status, wake the threaded handler. */
static irqreturn_t rkvenc_irq(int irq, void *priv)
{
	struct rkvenc_dev *dev = priv;
	u32 ev;

	ev = dev->variant->ops->irq_ack(dev);
	if (!ev)
		return IRQ_NONE;

	/*
	 * If recovery is waiting on a safe clear, let it know (design/02 7
	 * step 3). Harmless if nobody is waiting.
	 */
	if (ev & RKVENC_EV_SCLR)
		complete(&dev->sclr_done);

	dev->irq_sta = ev;
	return IRQ_WAKE_THREAD;
}

/*
 * A frame that does not fit its capture buffer is encoded again at a coarser
 * QP, up to the highest one allowed. Both buffers stay queued, and other
 * contexts can run before the retry. Returns false if the frame is lost.
 */
static bool rkvenc_retry_overflow(struct rkvenc_dev *dev,
				  struct rkvenc_ctx *ctx, u32 int_sta)
{
	struct vb2_v4l2_buffer *dst = v4l2_m2m_next_dst_buf(ctx->m2m_ctx);
	u32 cap_size;

	/* The QP does not apply to JPEG */
	if (!dst || ctx->codec == RKVENC_CODEC_JPEG ||
	    (int_sta & (RKVENC_EV_OFLW | RKVENC_EV_ERROR)) != RKVENC_EV_OFLW)
		return false;

	cap_size = vb2_plane_size(&dst->vb2_buf, 0);
	if (!rkvenc_rc_overflow(ctx, cap_size, ctx->cur_intra ? 0 : 1))
		return false;

	dev_dbg(dev->dev, "%s frame overflowed %u bytes at QP %u\n",
		ctx->cur_intra ? "I" : "P", cap_size, ctx->cur_qp);

	rkvenc_hw_recover(dev);
	if (ctx->cur_prepend)
		ctx->joined_header_done = false;

	dev->job_ctx = NULL;
	pm_runtime_put(dev->dev);
	rkvenc_dvfs_job_end(dev, ctx);
	v4l2_m2m_job_finish(dev->m2m_dev, ctx->m2m_ctx);
	return true;
}

static void rkvenc_finish_job(struct rkvenc_dev *dev, struct rkvenc_ctx *ctx,
			      enum vb2_buffer_state state)
{
	struct vb2_v4l2_buffer *src, *dst;
	u32 payload, int_sta, bytes, qp_sum;
	u8 frame_type, qp_avg;
	struct v4l2_ctrl *avg_qp;

	rkvenc_hw_status_read(dev, &int_sta, &bytes, &qp_sum);

	if (state == VB2_BUF_STATE_DONE) {
		src = v4l2_m2m_next_src_buf(ctx->m2m_ctx);
		dst = v4l2_m2m_next_dst_buf(ctx->m2m_ctx);

		payload = ctx->cur_prepend + bytes;
		frame_type = ctx->cur_intra ? 0 : 1;
		if (ctx->qp_blocks)
			qp_avg = (u8)(qp_sum / ctx->qp_blocks);
		else
			qp_avg = ctx->cur_qp;

		if (dst) {
			vb2_set_plane_payload(&dst->vb2_buf, 0, payload);
			if (src)
				v4l2_m2m_buf_copy_metadata(src, dst, false);
			dst->flags |= ctx->cur_intra ? V4L2_BUF_FLAG_KEYFRAME
						     : V4L2_BUF_FLAG_PFRAME;
		}

		rkvenc_rc_update(ctx, payload, qp_avg, frame_type);
		rkvenc_gop_commit(ctx);
		ctx->consecutive_errors = 0;

		avg_qp = v4l2_ctrl_find(&ctx->ctrl_hdl,
					V4L2_CID_MPEG_VIDEO_AVERAGE_QP);
		if (avg_qp)
			v4l2_ctrl_s_ctrl(avg_qp, qp_avg);
	} else if (rkvenc_retry_overflow(dev, ctx, int_sta)) {
		return;
	} else {
		rkvenc_hw_recover(dev);
		rkvenc_gop_rollback(ctx);
		ctx->consecutive_errors++;
		if (ctx->consecutive_errors >= RKVENC_MAX_CONSEC_ERRORS) {
			vb2_queue_error(&ctx->m2m_ctx->out_q_ctx.q);
			vb2_queue_error(&ctx->m2m_ctx->cap_q_ctx.q);
		}
	}

	src = v4l2_m2m_next_src_buf(ctx->m2m_ctx);
	dst = v4l2_m2m_next_dst_buf(ctx->m2m_ctx);
	if (src && dst &&
	    v4l2_m2m_is_last_draining_src_buf(ctx->m2m_ctx, src)) {
		dst->flags |= V4L2_BUF_FLAG_LAST;
		v4l2_m2m_mark_stopped(ctx->m2m_ctx);
	}

	dev->job_ctx = NULL;
	pm_runtime_put(dev->dev);
	rkvenc_dvfs_job_end(dev, ctx);

	v4l2_m2m_buf_done_and_job_finish(dev->m2m_dev, ctx->m2m_ctx, state);
}

static irqreturn_t rkvenc_irq_thread(int irq, void *priv)
{
	struct rkvenc_dev *dev = priv;
	struct rkvenc_ctx *ctx;
	enum vb2_buffer_state state;
	u32 int_sta, bytes, qp_sum;
	unsigned long flags;

	/*
	 * Claim the job under the IRQ lock: whoever clears job_running
	 * first (this thread or the watchdog) owns the completion, so the
	 * other path backs off. This prevents a double finish.
	 */
	spin_lock_irqsave(&dev->irq_lock, flags);
	if (!dev->job_running) {
		spin_unlock_irqrestore(&dev->irq_lock, flags);
		return IRQ_HANDLED;
	}
	ctx = dev->job_ctx;
	dev->job_running = false;
	spin_unlock_irqrestore(&dev->irq_lock, flags);

	/* We own the job now; stop the watchdog from finishing it too. */
	cancel_delayed_work(&dev->watchdog);

	rkvenc_hw_status_read(dev, &int_sta, &bytes, &qp_sum);

	/* Success iff frame done and no error, overflow included (design/02 7). */
	if ((int_sta & RKVENC_EV_DONE) &&
	    !(int_sta & (RKVENC_EV_OFLW | RKVENC_EV_ERROR)))
		state = VB2_BUF_STATE_DONE;
	else
		state = VB2_BUF_STATE_ERROR;

	rkvenc_finish_job(dev, ctx, state);
	return IRQ_HANDLED;
}

/* Watchdog: the frame-done interrupt never arrived. */
static void rkvenc_watchdog_work(struct work_struct *work)
{
	struct rkvenc_dev *dev = container_of(to_delayed_work(work),
					      struct rkvenc_dev, watchdog);
	struct rkvenc_ctx *ctx;
	unsigned long flags;

	spin_lock_irqsave(&dev->irq_lock, flags);
	if (!dev->job_running) {
		spin_unlock_irqrestore(&dev->irq_lock, flags);
		return;
	}
	ctx = dev->job_ctx;
	dev->job_running = false;
	spin_unlock_irqrestore(&dev->irq_lock, flags);

	dev_err(dev->dev, "RKVENC encode timed out\n");
	rkvenc_finish_job(dev, ctx, VB2_BUF_STATE_ERROR);
}

static int rkvenc_runtime_resume(struct device *dev)
{
	struct rkvenc_dev *rkvenc = dev_get_drvdata(dev);

	return clk_bulk_prepare_enable(rkvenc->num_clocks, rkvenc->clocks);
}

static int rkvenc_runtime_suspend(struct device *dev)
{
	struct rkvenc_dev *rkvenc = dev_get_drvdata(dev);

	clk_bulk_disable_unprepare(rkvenc->num_clocks, rkvenc->clocks);
	return 0;
}

static int rkvenc_suspend(struct device *dev)
{
	struct rkvenc_dev *rkvenc = dev_get_drvdata(dev);

	v4l2_m2m_suspend(rkvenc->m2m_dev);
	return pm_runtime_force_suspend(dev);
}

static int rkvenc_resume(struct device *dev)
{
	struct rkvenc_dev *rkvenc = dev_get_drvdata(dev);
	int ret;

	ret = pm_runtime_force_resume(dev);
	if (ret)
		return ret;
	/*
	 * Every job rewrites L1 and L2 and the reconstruction buffers keep
	 * their content, so the GOP continues without an IDR (design/02 5).
	 */
	v4l2_m2m_resume(rkvenc->m2m_dev);
	return 0;
}

static void rkvenc_init_clocks_resets(struct rkvenc_dev *rkvenc)
{
	static const char *const clk_names[] = { "axi", "ahb", "core" };
	static const char *const rst_names[] = { "axi", "ahb", "core" };
	unsigned int i;

	for (i = 0; i < RKVENC_NUM_CLKS; i++)
		rkvenc->clocks[i].id = clk_names[i];
	for (i = 0; i < RKVENC_NUM_RESETS; i++)
		rkvenc->resets[i].id = rst_names[i];
	rkvenc->num_clocks = RKVENC_NUM_CLKS;
	rkvenc->num_resets = RKVENC_NUM_RESETS;
}

/*
 * The device outlives remove() while a file handle is still open: an open
 * context keeps the m2m device in use until its release(). Free both when
 * the last reference to the V4L2 device goes.
 */
static void rkvenc_dev_release(struct v4l2_device *v4l2_dev)
{
	struct rkvenc_dev *rkvenc =
		container_of(v4l2_dev, struct rkvenc_dev, v4l2_dev);

	if (!IS_ERR_OR_NULL(rkvenc->m2m_dev))
		v4l2_m2m_release(rkvenc->m2m_dev);
	kfree(rkvenc);
}

static int rkvenc_probe(struct platform_device *pdev)
{
	const struct rkvenc_variant *variant;
	struct rkvenc_dev *rkvenc;
	struct device *dev = &pdev->dev;
	int ret, irq;

	variant = of_device_get_match_data(dev);
	if (!variant)
		return -EINVAL;

	rkvenc = kzalloc(sizeof(*rkvenc), GFP_KERNEL);
	if (!rkvenc)
		return -ENOMEM;

	platform_set_drvdata(pdev, rkvenc);
	rkvenc->dev = dev;
	rkvenc->variant = variant;

	spin_lock_init(&rkvenc->irq_lock);
	mutex_init(&rkvenc->vdev_lock);
	init_completion(&rkvenc->sclr_done);
	INIT_DELAYED_WORK(&rkvenc->watchdog, rkvenc_watchdog_work);

	/* One register window 0x000..0xeff (design/03, spec/01 2.1). */
	rkvenc->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(rkvenc->regs)) {
		ret = PTR_ERR(rkvenc->regs);
		goto err_free;
	}

	rkvenc_init_clocks_resets(rkvenc);

	ret = devm_clk_bulk_get(dev, rkvenc->num_clocks, rkvenc->clocks);
	if (ret)
		goto err_free;

	ret = devm_reset_control_bulk_get_exclusive(dev, rkvenc->num_resets,
						     rkvenc->resets);
	if (ret)
		goto err_free;

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret) {
		dev_err(dev, "Could not set DMA mask\n");
		goto err_free;
	}

	ret = vb2_dma_contig_set_max_seg_size(dev, DMA_BIT_MASK(32));
	if (ret)
		goto err_free;

	irq = platform_get_irq(pdev, 0);
	if (irq < 0) {
		ret = irq;
		goto err_free;
	}
	rkvenc->irq = irq;

	ret = devm_request_threaded_irq(dev, irq, rkvenc_irq,
					rkvenc_irq_thread, IRQF_ONESHOT,
					dev_name(dev), rkvenc);
	if (ret) {
		dev_err(dev, "Could not request encoder IRQ\n");
		goto err_free;
	}

	pm_runtime_enable(dev);

	/*
	 * Let the backend identify the IP, set the size limits and allocate
	 * its register image. Keep the device on only for that.
	 */
	ret = pm_runtime_resume_and_get(dev);
	if (ret)
		goto err_pm_free;

	ret = variant->ops->init(rkvenc);
	pm_runtime_put(dev);
	if (ret)
		goto err_pm_free;

	rkvenc->v4l2_dev.release = rkvenc_dev_release;
	ret = v4l2_device_register(dev, &rkvenc->v4l2_dev);
	if (ret) {
		dev_err(dev, "Failed to register V4L2 device\n");
		goto err_pm_free;
	}

	rkvenc->m2m_dev = v4l2_m2m_init(&rkvenc_m2m_ops);
	if (IS_ERR(rkvenc->m2m_dev)) {
		v4l2_err(&rkvenc->v4l2_dev, "Failed to init mem2mem device\n");
		ret = PTR_ERR(rkvenc->m2m_dev);
		goto err_unreg_v4l2;
	}

	ret = rkvenc_dvfs_init(rkvenc);
	if (ret)
		goto err_unreg_v4l2;

	ret = rkvenc_v4l2_init(rkvenc);
	if (ret)
		goto err_dvfs;

	return 0;

err_dvfs:
	rkvenc_dvfs_exit(rkvenc);
err_unreg_v4l2:
	/* The IRQ cookie is freed by the put below, so free the IRQ first. */
	devm_free_irq(dev, irq, rkvenc);
	v4l2_device_unregister(&rkvenc->v4l2_dev);
	pm_runtime_disable(dev);
	v4l2_device_put(&rkvenc->v4l2_dev);	/* also releases m2m_dev */
	return ret;

err_pm_free:
	pm_runtime_disable(dev);
	devm_free_irq(dev, irq, rkvenc);
err_free:
	kfree(rkvenc);
	return ret;
}

static void rkvenc_remove(struct platform_device *pdev)
{
	struct rkvenc_dev *rkvenc = platform_get_drvdata(pdev);

	/*
	 * Unregister the nodes first so no new job can be prepared, then let
	 * the running job finish and stop the scheduler: job_ready() re-arms
	 * the DVFS throttle work and hw_run() the watchdog, so both must be
	 * idle before they are cancelled and their device freed.
	 */
	rkvenc_v4l2_cleanup(rkvenc);
	v4l2_m2m_suspend(rkvenc->m2m_dev);
	cancel_delayed_work_sync(&rkvenc->watchdog);
	rkvenc_dvfs_exit(rkvenc);
	/*
	 * An open file handle keeps rkvenc and the m2m device until its
	 * release(); only the hardware-facing parts go now. Its IRQ cookie
	 * may be freed by the put below, so free the IRQ here, not by devres.
	 */
	devm_free_irq(&pdev->dev, rkvenc->irq, rkvenc);
	v4l2_device_unregister(&rkvenc->v4l2_dev);
	pm_runtime_disable(&pdev->dev);
	v4l2_device_put(&rkvenc->v4l2_dev);
}

static const struct of_device_id rkvenc_dt_match[] = {
	{ .compatible = "rockchip,rv1126-rkvenc", .data = &rkvenc_variant_rv1126 },
	{ .compatible = "rockchip,rk3568-rkvenc", .data = &rkvenc_variant_rk3568 },
	{ .compatible = "rockchip,rv1126b-rkvenc", .data = &rkvenc_variant_rv1126b },
	{ /* sentinel */ },
};
MODULE_DEVICE_TABLE(of, rkvenc_dt_match);

static const struct dev_pm_ops rkvenc_pm_ops = {
	RUNTIME_PM_OPS(rkvenc_runtime_suspend, rkvenc_runtime_resume, NULL)
	SYSTEM_SLEEP_PM_OPS(rkvenc_suspend, rkvenc_resume)
};

static struct platform_driver rkvenc_driver = {
	.probe = rkvenc_probe,
	.remove = rkvenc_remove,
	.driver = {
		.name = "rockchip-rkvenc",
		.of_match_table = rkvenc_dt_match,
		.pm = pm_ptr(&rkvenc_pm_ops),
	},
};

static int __init rkvenc_init(void)
{
	rkvenc_tables_init();

	return platform_driver_register(&rkvenc_driver);
}
module_init(rkvenc_init);

static void __exit rkvenc_exit(void)
{
	platform_driver_unregister(&rkvenc_driver);
}
module_exit(rkvenc_exit);

MODULE_AUTHOR("Daniel Golle <daniel@makrotopia.org>");
MODULE_DESCRIPTION("Rockchip RKVENC v1 H.264/HEVC encoder driver");
MODULE_LICENSE("GPL");
