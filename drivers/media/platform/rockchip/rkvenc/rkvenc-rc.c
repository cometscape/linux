// SPDX-License-Identifier: GPL-2.0-only
/*
 * Frame-level rate control of the RKVENC v1 encoder. The hardware row-level
 * rate control is off, every picture is coded at one QP picked here.
 */

#include <linux/math.h>
#include <linux/math64.h>

#include "rkvenc.h"

/* qs[q] = round(256 * 2^((q-4)/6)) in Q8, q = 0..51. */
#define RKVENC_QS_BASE	{ 256, 287, 323, 362, 406, 456 }

#define RKVENC_RC_DEFAULT_FPS 30u

/* I/P complexity ratio cap, Q8; static scenes reach 37 */
#define RKVENC_RC_W_CLAMP (64u * 256)
/* A larger step makes the P QP alternate between two values */
#define RKVENC_RC_QP_STEP 1
/* Q8 weight of the newest P frame in the P complexity */
#define RKVENC_RC_X_WEIGHT 32

/* I frame QP offset below the mean P frame QP */
#define RKVENC_RC_QP_DELTA_IP_HEVC 4
#define RKVENC_RC_QP_DELTA_IP_H264 2

/* qs[] doubles every 6 QP, so the retry halves the expected frame size */
#define RKVENC_RC_OFLW_QP_STEP 6

/* Share of the capture buffer an I frame is planned to fill at most */
#define RKVENC_RC_I_FIT_NUM 3
#define RKVENC_RC_I_FIT_DEN 4

static u32 rkvenc_qs[RKVENC_QP_MAX + 1];

static void rkvenc_qs_build(void)
{
	static const u32 base[6] = RKVENC_QS_BASE;
	unsigned int q;
	int k, sh, m;
	u64 v;

	for (q = 0; q <= RKVENC_QP_MAX; q++) {
		k = (int)q - 4;
		/* floor(k / 6), correct for negative k. */
		sh = (k - (k < 0 ? 5 : 0)) / 6;
		m = k - 6 * sh;
		if (sh >= 0)
			v = (u64)base[m] << sh;
		else
			v = (u64)base[m] >> (-sh);
		rkvenc_qs[q] = (u32)v;
	}
}

static u32 rkvenc_rc_capacity(struct rkvenc_ctx *ctx)
{
	if (ctx->c.vbv_size)
		return ctx->c.vbv_size;
	return ctx->rc_tavg * max_t(u32, ctx->c.gop_size, 1);
}

/* The plan budgets the I frame, so the bucket is on plan at GOP starts */
static u64 rkvenc_rc_correct(struct rkvenc_ctx *ctx, u64 t_t, u32 n)
{
	s64 c = div_s64(ctx->rc_buf_gop, n);

	if (c < 0)
		return t_t + (u64)-c;
	if ((u64)c >= t_t)
		return 1;
	return t_t - (u64)c;
}

static u32 rkvenc_rc_x(u64 s, u32 qp)
{
	u64 x = (s * rkvenc_qs[min(qp, RKVENC_QP_MAX)]) >> 8;

	return min_t(u64, x, U32_MAX);
}

static int rkvenc_rc_qp_for(u32 x, u64 bits)
{
	u64 target = div64_u64((u64)x * 256, max_t(u64, bits, 1));
	int q;

	for (q = 0; q < RKVENC_QP_MAX; q++)
		if (rkvenc_qs[q] >= target)
			break;
	return q;
}

static u32 rkvenc_rc_complexity(struct rkvenc_ctx *ctx, unsigned int t, u64 s,
				u32 qp_avg)
{
	u32 x = rkvenc_rc_x(s, qp_avg);

	/* a P frame below the skip threshold alone would swing the model */
	if (!t || ctx->rc_first[1])
		return x;
	return (u32)div_u64((u64)ctx->rc_x[1] * (256 - RKVENC_RC_X_WEIGHT) +
				    (u64)x * RKVENC_RC_X_WEIGHT,
			    256);
}

static int rkvenc_rc_p_qp_mean(struct rkvenc_ctx *ctx)
{
	int q = ctx->rc_qp[1];

	if (ctx->rc_p_qp_cnt)
		q = DIV_ROUND_CLOSEST(ctx->rc_p_qp_sum, ctx->rc_p_qp_cnt);
	ctx->rc_p_qp_sum = 0;
	ctx->rc_p_qp_cnt = 0;
	return q;
}

void rkvenc_rc_init(struct rkvenc_ctx *ctx)
{
	u32 bitrate = ctx->c.bitrate ?: 4000000;
	u32 fps = ctx->fps ?: RKVENC_RC_DEFAULT_FPS;

	rkvenc_qs_build();

	ctx->rc_tavg = div_u64((u64)bitrate, fps);
	if (!ctx->rc_tavg)
		ctx->rc_tavg = 1;
	ctx->rc_buf = 0;
	ctx->rc_buf_gop = 0;
	ctx->rc_p_qp_sum = 0;
	ctx->rc_p_qp_cnt = 0;
	ctx->rc_x[0] = ctx->rc_x[1] = 0;
	ctx->rc_qp[0] = ctx->c.i_frame_qp;
	ctx->rc_qp[1] = ctx->c.p_frame_qp;
	ctx->rc_first[0] = true;
	ctx->rc_first[1] = true;
	ctx->rc_floor[0] = 0;
	ctx->rc_floor[1] = 0;
}

static int rkvenc_rc_model_qp(struct rkvenc_ctx *ctx, unsigned int t)
{
	s32 prev = ctx->rc_qp[t];
	u8 lo = ctx->c.min_qp;
	u8 hi = ctx->c.max_qp;
	int q;

	/* An I frame coarser than the P frames of the GOP shows as a pulse */
	if (!t && !ctx->rc_first[1]) {
		q = rkvenc_rc_p_qp_mean(ctx);
		if (ctx->codec == RKVENC_CODEC_HEVC)
			return q - RKVENC_RC_QP_DELTA_IP_HEVC;
		return q - RKVENC_RC_QP_DELTA_IP_H264;
	}

	if (ctx->rc_x[0] && ctx->rc_x[1]) {
		u64 w = div_u64((u64)ctx->rc_x[0] * 256,
				ctx->rc_x[1] ?: 1);
		u32 n = max_t(u32, ctx->c.gop_size, 1);
		u64 t_p, t_t;

		w = min_t(u64, w, RKVENC_RC_W_CLAMP);
		t_p = div64_u64((u64)ctx->rc_tavg * n * 256,
				w + 256 * (n - 1));
		t_t = t ? t_p : t_p * w / 256;
		t_t = rkvenc_rc_correct(ctx, t_t, n);

		q = rkvenc_rc_qp_for(ctx->rc_x[t], t_t);
	} else {
		/* Only I frames so far: leave the QP of an overflow again */
		q = t ? prev : ctx->c.i_frame_qp;
	}

	q = clamp_t(int, q, lo, hi);
	if (q > prev + RKVENC_RC_QP_STEP)
		q = prev + RKVENC_RC_QP_STEP;
	if (q < prev - RKVENC_RC_QP_STEP)
		q = prev - RKVENC_RC_QP_STEP;
	return q;
}

/* The I model is one GOP old, the margin covers the scene change since */
static int rkvenc_rc_i_fit_qp(struct rkvenc_ctx *ctx, u32 cap_bytes)
{
	u64 bits = (u64)cap_bytes * 8;

	if (!ctx->rc_x[0])
		return 0;
	bits = div_u64(bits * RKVENC_RC_I_FIT_NUM, RKVENC_RC_I_FIT_DEN);
	return rkvenc_rc_qp_for(ctx->rc_x[0], bits);
}

static int rkvenc_rc_first_qp(struct rkvenc_ctx *ctx, unsigned int t)
{
	if (!t)
		return ctx->c.i_frame_qp;
	if (ctx->rc_first[0])
		return ctx->c.p_frame_qp;
	/* An I frame raised above its control QP found a harder scene */
	return ctx->c.p_frame_qp + max(ctx->rc_qp[0] - ctx->c.i_frame_qp, 0);
}

void rkvenc_rc_pick(struct rkvenc_ctx *ctx, u8 *qp, u8 frame_type,
		    u32 cap_bytes)
{
	unsigned int t = frame_type ? 1 : 0;
	int q;

	if (!ctx->rc_active) {
		*qp = frame_type ? ctx->c.p_frame_qp : ctx->c.i_frame_qp;
		return;
	}

	if (ctx->rc_first[t]) {
		q = rkvenc_rc_first_qp(ctx, t);
	} else {
		if (!t)
			ctx->rc_buf_gop = ctx->rc_buf;
		q = rkvenc_rc_model_qp(ctx, t);
	}

	if (!t)
		q = max(q, rkvenc_rc_i_fit_qp(ctx, cap_bytes));
	q = max_t(int, q, ctx->rc_floor[t]);
	*qp = clamp_t(int, q, ctx->c.min_qp, ctx->c.max_qp);
}

void rkvenc_rc_update(struct rkvenc_ctx *ctx, u32 bytes, u32 qp_avg,
		     u8 frame_type)
{
	unsigned int t = frame_type ? 1 : 0;
	u64 s = (u64)bytes * 8;
	s64 cap = max_t(u64, rkvenc_rc_capacity(ctx), 1);

	if (!ctx->rc_active)
		return;

	ctx->rc_x[t] = rkvenc_rc_complexity(ctx, t, s, qp_avg);

	ctx->rc_buf += (s32)s - (s32)ctx->rc_tavg;
	ctx->rc_buf = clamp_t(s64, ctx->rc_buf, -cap, cap);

	/* Only delivered frames: a retried pick would drag the P mean down */
	ctx->rc_qp[t] = ctx->cur_qp;
	if (t) {
		ctx->rc_p_qp_sum += ctx->cur_qp;
		ctx->rc_p_qp_cnt++;
	}

	ctx->rc_first[t] = false;
	ctx->rc_floor[t] = 0;
}

/*
 * The capture size at the overflowing QP is a lower bound of the frame,
 * which is discarded and so not charged to the bucket.
 */
bool rkvenc_rc_overflow(struct rkvenc_ctx *ctx, u32 bytes, u8 frame_type)
{
	unsigned int t = frame_type ? 1 : 0;
	int floor;
	u32 x;

	if (!ctx->rc_active || ctx->cur_qp >= ctx->c.max_qp)
		return false;

	x = rkvenc_rc_x((u64)bytes * 8, ctx->cur_qp);
	ctx->rc_x[t] = max(ctx->rc_x[t], x);
	floor = ctx->cur_qp + RKVENC_RC_OFLW_QP_STEP;
	ctx->rc_floor[t] = min_t(int, floor, ctx->c.max_qp);
	return true;
}
