/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Rockchip RKVENC v1 H.264 / HEVC encoder driver.
 *
 * Stateful V4L2 memory-to-memory encoder for the RV1109/RV1126
 * ("vepu541") and RK3566/RK3568 ("vepu540") encoder. The hardware
 * programming, reference management, rate control and parameter-set
 * writing are kept free of V4L2 types so a later stateless or hybrid
 * front end can reuse them (see design/02-architecture.md).
 */

#ifndef RKVENC_H
#define RKVENC_H

#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/devfreq.h>
#include <linux/ktime.h>
#include <linux/list.h>
#include <linux/mutex.h>
#include <linux/pm_qos.h>
#include <linux/spinlock.h>
#include <linux/thermal.h>
#include <linux/wait.h>
#include <linux/workqueue.h>
#include <linux/reset.h>

#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-mem2mem.h>

#include "rkvenc-vepu541.h"

/* Worst-case parameter-set bytes written ahead of the hardware output.
 * H.264 SPS+PPS and HEVC VPS+SPS+PPS fit well within this; the design
 * notes it is a safe upper bound to be tightened by a KUnit test.
 */
#define RKVENC_HDR_MAX		1024

#define RKVENC_SLOTS		2

/* Clock and reset names, in bulk-programming order (design/02 3). */
#define RKVENC_NUM_CLKS		3
#define RKVENC_NUM_RESETS	3
#define RKVENC_CLK_CORE 2

/* Consecutive-job failure policy (design/04 C10: "needs approval").
 * A second consecutive failed job of one context ends the stream. Until
 * the owner approves a different value, 2 is the safe, conventional
 * choice (more retries would hide a persistent fault).
 */
#define RKVENC_MAX_CONSEC_ERRORS	2

struct rkvenc_dev;

/*
 * Interrupt events, normalised by a backend's irq_ack() so the core's job,
 * overflow-retry and recovery policy doesn't depend on any one register map.
 */
#define RKVENC_EV_DONE		BIT(0)	/* frame done */
#define RKVENC_EV_SCLR		BIT(1)	/* safe clear done */
#define RKVENC_EV_OFLW		BIT(2)	/* bitstream buffer overflow */
#define RKVENC_EV_ERROR		BIT(3)	/* any other error */
#define RKVENC_EV_OTHER		BIT(4)	/* ours, but none of the above */

/**
 * struct rkvenc_hw_ops - one encoder generation's register interface.
 * @init:	probe time, device powered: check the IP, set dev->max_width/
 *		max_height and allocate the backend's register image (dev->img).
 * @run:	build the register image for @f, program it and start the job.
 * @result:	read the encoded length and the QP sum of the finished job.
 * @irq_ack:	read and clear the interrupt status (hard IRQ context);
 *		return the RKVENC_EV_* events, 0 if the IRQ wasn't ours.
 * @force_clear: stop any job; true if the core reports idle afterwards.
 * @safe_clear_start: mask all but safe-clear, clear status, request a
 *		safe clear (the core waits for RKVENC_EV_SCLR).
 * @unmask_all:	re-enable every interrupt source after recovery.
 * @slot_sizes:	reference/recon buffer sizes for a codec and frame size.
 */
struct rkvenc_hw_ops {
	int (*init)(struct rkvenc_dev *dev);
	int (*run)(struct rkvenc_dev *dev, const struct rkvenc_frame *f);
	void (*result)(struct rkvenc_dev *dev, u32 *bytes, u32 *qp_sum);
	u32 (*irq_ack)(struct rkvenc_dev *dev);
	bool (*force_clear)(struct rkvenc_dev *dev);
	void (*safe_clear_start)(struct rkvenc_dev *dev);
	void (*unmask_all)(struct rkvenc_dev *dev);
	void (*slot_sizes)(enum rkvenc_codec codec, u32 width, u32 height,
			   struct rkvenc_slot_sizes *sz);
};

extern const struct rkvenc_hw_ops rkvenc_vepu541_hw_ops;
extern const struct rkvenc_hw_ops rkvenc_vepu511a_hw_ops;

struct rkvenc_dvfs {
	struct devfreq *devfreq;
	struct devfreq_dev_profile profile;
	unsigned long *freqs;
	unsigned int num_freqs;

	struct mutex freq_lock;
	wait_queue_head_t idle_wq;

	struct thermal_cooling_device *cdev;
	struct dev_pm_qos_request max_freq_req;
	bool qos_added;
	unsigned int cooling_state;
	struct delayed_work throttle_work;
	struct mutex ctx_lock; /* protects ctx_list */
	struct list_head ctx_list;

	spinlock_t lock; /* protects the fields below */
	bool dead;	/* set by rkvenc_dvfs_exit(): queue no more work */
	bool busy;
	ktime_t job_start;
	ktime_t busy_since;
	ktime_t busy_total;
	ktime_t last_eval;
	ktime_t next_start;
	unsigned int duty_pct;
	struct rkvenc_ctx *round_ctx;
};

/**
 * struct rkvenc_variant - per-SoC integration differences.
 * @vepu540: true for the RK3566/RK3568 "vepu540" (longer HEVC L2, tiles,
 *	     scaling-list bit 20, OSD_INV_CFG); false for RV1109/RV1126
 *	     "vepu541". The shared register range is identical; the vepu540
 *	     extras are added in series D.
 */
struct rkvenc_variant {
	bool vepu540;
	bool yuv422_packed;	/* takes YUYV/UYVY/YVYU/VYUY sources */
	bool h264_only;		/* the backend has no HEVC support */
	bool jpeg;		/* the backend can emit baseline JPEG (VEPU511A) */
	const struct rkvenc_hw_ops *ops;
};

/**
 * struct rkvenc_dev - device-wide state.
 * @img: backend register image of the single in-flight job (one job at a
 *	 time); allocated and owned by variant->ops.
 */
struct rkvenc_dev {
	struct v4l2_device v4l2_dev;
	struct media_device mdev;
	struct video_device vdev;
	struct v4l2_m2m_dev *m2m_dev;
	struct device *dev;
	void __iomem *regs;

	struct clk_bulk_data clocks[RKVENC_NUM_CLKS];
	int num_clocks;
	struct reset_control_bulk_data resets[RKVENC_NUM_RESETS];
	int num_resets;

	const struct rkvenc_variant *variant;

	void *img;		/* backend register image, from ops->init() */
	struct rkvenc_dvfs dvfs;

	struct mutex vdev_lock;		/* serialises the video node ioctls */
	int irq;
	spinlock_t irq_lock;
	struct completion sclr_done;
	u32 irq_sta;
	struct delayed_work watchdog;
	bool job_running;
	struct rkvenc_ctx *job_ctx;
	u32 max_width;
	u32 max_height;
};

/* Snapshot of the codec controls, taken at device_run() time. */
struct rkvenc_ctrls {
	u32 bitrate_mode;
	u32 bitrate;
	u32 vbv_size;
	bool frame_rc_enable;
	u32 gop_size;
	u32 i_period;
	u32 header_mode;
	bool prepend_spspps;
	bool force_keyframe;

	u8 profile;
	u8 level;
	u8 tier;
	bool cabac;
	bool transform_8x8;
	u8 lf_mode;
	s8 lf_alpha;
	s8 lf_beta;
	s8 hevc_beta_offset;
	s8 hevc_tc_offset;
	s8 chroma_qp_offset;
	u8 min_qp;
	u8 max_qp;
	u8 i_frame_qp;
	u8 p_frame_qp;

	u8 hevc_max_merge;
	bool hevc_sao;
	bool hevc_strong_intra;
	bool hevc_tmv;
	bool hevc_cabac_init;

	u32 framerate;

	/* JPEG (baseline): V4L2_CID_JPEG_COMPRESSION_QUALITY, 1..100. */
	u8 jpeg_quality;
};

/* GOP / frame-number state machine (design/02 section 12.2). */
struct rkvenc_gop {
	u32 frames_since_idr;
	u32 idr_pic_id;
	u16 frame_num;
	u16 poc_lsb;
};

/**
 * struct rkvenc_ctx - per-file-handle (per-stream) state.
 */
struct rkvenc_ctx {
	struct v4l2_fh fh;
	struct rkvenc_dev *dev;
	struct v4l2_m2m_ctx *m2m_ctx;
	struct v4l2_ctrl_handler ctrl_hdl;
	struct mutex vlock;
	struct list_head dvfs_node;

	u32 src_fourcc;
	u32 coded_fourcc;
	enum rkvenc_codec codec;
	u32 width;
	u32 height;
	u32 bytesperline;
	u32 src_cfmt;

	/* Colour description of the source, passed on to CAPTURE */
	u32 colorspace;
	u32 ycbcr_enc;
	u32 quantization;
	u32 xfer_func;

	struct rkvenc_ctrls c;

	struct rkvenc_gop gop;
	struct rkvenc_slot slot[RKVENC_SLOTS];
	struct rkvenc_slot_sizes slot_sz;
	/* Allocation cookies (hdr, body, dsp, cmv) for freeing; the
	 * hardware addresses live in slot[]. */
	void *slot_cpu[RKVENC_SLOTS][4];
	bool slots_alloc;
	int cur;
	int last;
	bool last_good_valid;
	int last_good;
	u32 consecutive_errors;

	/* OUTPUT (raw) format details. */
	u32 src_num_planes;
	u8 src_packed_bpp;	/* nonzero for packed 4:2:2 sources */

	/* JOINED_WITH_1ST_FRAME header bookkeeping: once the first IDR
	 * has prepended its parameter sets, no later IDR in this stream
	 * does (PREPEND_SPSPPS_TO_IDR additionally forces it). */
	bool joined_header_done;

	/* Driver-side frame-level rate-control state. The hardware
	 * row-level RC is left disabled (the engine gets f->rc == NULL),
	 * so only the per-picture QP is varied, exactly as a fixed-QP
	 * stream with a software-chosen QP per frame.
	 */
	s32 rc_buf;		/* virtual buffer fullness, in bits */
	u32 rc_tavg;		/* target bits per frame */
	s8 rc_qp[2];		/* last chosen QP per type: 0=I, 1=P */
	u32 rc_x[2]; /* last measured complexity per type */
	s32 rc_buf_gop; /* buffer fullness at the last GOP boundary */
	u32 rc_p_qp_sum; /* P frame QPs since the last I frame */
	u32 rc_p_qp_cnt;
	bool rc_active;
	bool rc_first[2];	/* first frame of each type seen */
	u8 rc_floor[2];		/* lowest QP for the retry of an overflow */

	bool header_pending;
	u8 hdr[RKVENC_HDR_MAX];
	u32 hdr_len;

	u32 fps;		/* frame rate for RC and VUI timing */
	u32 blocks;		/* coding-block count of the current stream */
	u32 qp_blocks; /* blocks summed into the hardware QP sum */

	/* Per-job bookkeeping for the IRQ thread / watchdog. Set in
	 * rkvenc_device_run(), read in the completion path.
	 */
	bool cur_intra;		/* IDR (keyframe) vs P */
	u8 cur_qp;		/* QP chosen for the running frame */
	u32 cur_prepend;	/* header bytes prepended before this frame */

	struct rkvenc_h264_seq h264_seq;
	struct rkvenc_hevc_seq hevc_seq;

	/* Baseline JPEG quant tables (raster order, actual quant values
	 * 1..255) derived from jpeg_quality in rkvenc_jpeg_setup(). Shared by
	 * the JFIF DQT segment and the VEPU511A quant-table registers. */
	u8 jpeg_qtab_y[64];
	u8 jpeg_qtab_c[64];
	/* The same tables in VEPU511A quant-register form (3 x 64 u16,
	 * transposed 0x8000/q), handed to the backend through the frame. */
	u16 jpeg_qtab_regs[192];
};

/* rkvenc.c */
int rkvenc_hw_run(struct rkvenc_dev *dev, const struct rkvenc_frame *f);
void rkvenc_hw_status_read(struct rkvenc_dev *dev, u32 *int_sta, u32 *bytes,
			   u32 *qp_sum);
void rkvenc_hw_recover(struct rkvenc_dev *dev);
int rkvenc_v4l2_init(struct rkvenc_dev *dev);
void rkvenc_v4l2_cleanup(struct rkvenc_dev *dev);

/* rkvenc-dvfs.c */
int rkvenc_dvfs_init(struct rkvenc_dev *dev);
void rkvenc_dvfs_exit(struct rkvenc_dev *dev);
void rkvenc_dvfs_job_begin(struct rkvenc_dev *dev);
void rkvenc_dvfs_job_end(struct rkvenc_dev *dev, struct rkvenc_ctx *ctx);
bool rkvenc_dvfs_start_allowed(struct rkvenc_dev *dev);
void rkvenc_dvfs_ctx_add(struct rkvenc_dev *dev, struct rkvenc_ctx *ctx);
void rkvenc_dvfs_ctx_idle(struct rkvenc_dev *dev, struct rkvenc_ctx *ctx);
void rkvenc_dvfs_ctx_del(struct rkvenc_dev *dev, struct rkvenc_ctx *ctx);

/* rkvenc-v4l2.c */
extern const struct v4l2_m2m_ops rkvenc_m2m_ops;

/* rkvenc-gop.c */
void rkvenc_gop_init(struct rkvenc_ctx *ctx);
bool rkvenc_gop_is_idr(struct rkvenc_ctx *ctx);
void rkvenc_gop_commit(struct rkvenc_ctx *ctx);
void rkvenc_gop_rollback(struct rkvenc_ctx *ctx);
void rkvenc_gop_force_keyframe(struct rkvenc_ctx *ctx);

/* rkvenc-ref.c */
int rkvenc_ref_alloc(struct rkvenc_ctx *ctx);
void rkvenc_ref_free(struct rkvenc_ctx *ctx);

/* rkvenc-rc.c */
void rkvenc_rc_init(struct rkvenc_ctx *ctx);
void rkvenc_rc_pick(struct rkvenc_ctx *ctx, u8 *qp, u8 frame_type,
		    u32 cap_bytes);
void rkvenc_rc_update(struct rkvenc_ctx *ctx, u32 bytes, u32 qp_avg,
		      u8 frame_type);
bool rkvenc_rc_overflow(struct rkvenc_ctx *ctx, u32 bytes, u8 frame_type);

/* rkvenc-h264.c / rkvenc-hevc.c */
int rkvenc_h264_setup(struct rkvenc_ctx *ctx);
int rkvenc_h264_write_headers(struct rkvenc_ctx *ctx, u8 *buf, u32 size);
void rkvenc_h264_build_pic(struct rkvenc_ctx *ctx,
			    struct rkvenc_h264_pic *pic, bool idr);

int rkvenc_hevc_setup(struct rkvenc_ctx *ctx);
int rkvenc_hevc_write_headers(struct rkvenc_ctx *ctx, u8 *buf, u32 size);
void rkvenc_hevc_build_pic(struct rkvenc_ctx *ctx,
			    struct rkvenc_hevc_pic *pic, bool idr);

/* rkvenc-jpeg.c (baseline JPEG, VEPU511A format mode) */
int rkvenc_jpeg_setup(struct rkvenc_ctx *ctx);
int rkvenc_jpeg_write_headers(struct rkvenc_ctx *ctx, u8 *buf, u32 size);
/* Fill the VEPU511A quant-table registers (3 x 64 u16: Y, Cb, Cr) with the
 * transposed reciprocal (0x8000 / q) form the hardware expects. */
void rkvenc_jpeg_fill_quant_regs(const struct rkvenc_ctx *ctx, u16 tab[192]);

#endif /* RKVENC_H */
