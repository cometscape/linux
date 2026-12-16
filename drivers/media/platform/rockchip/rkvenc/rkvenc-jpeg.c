// SPDX-License-Identifier: GPL-2.0-only
/*
 * rkvenc baseline JPEG support.
 *
 * On RV1126B there is no discrete JPEG encoder: JPEG is picture-format mode 2
 * of the VEPU511A (the same core this driver already drives for H.264), using
 * the same uncompressed source path, IOMMU, clocks and power domain. The only
 * JPEG-specific work is (a) selecting the JPEG picture format in the backend,
 * (b) loading the quantization tables into the encoder's scaling/quant (SCL)
 * register class, and (c) emitting the JFIF/JPEG header in front of the
 * hardware-produced entropy-coded data (the core appends after the header,
 * exactly as it does for H.264 SPS/PPS).
 *
 * Increment 1 (this file) wires the V4L2-visible plumbing only. The quant
 * tables derived from the compression quality and the JFIF header generation
 * land in increment 2; until then rkvenc_start_streaming() refuses a JPEG
 * capture format with -EOPNOTSUPP, so these helpers are not yet exercised.
 */

#include "rkvenc.h"
#include "rkvenc-vepu541.h"

/* Baseline JPEG header is SOI + APP0/JFIF + 2*DQT + 4*DHT + SOF0 + SOS,
 * comfortably under RKVENC_HDR_MAX (1024). */

/*
 * Compute the per-stream JPEG header and cache its length in ctx->hdr_len.
 * TODO(increment 2): build the JFIF header from the quality-scaled quant
 * tables here (mirrors rkvenc_h264_setup()).
 */
int rkvenc_jpeg_setup(struct rkvenc_ctx *ctx)
{
	/* No header emitted yet; increment 2 fills ctx->hdr[] + returns len. */
	return 0;
}

/*
 * Copy the cached JPEG header into a CAPTURE buffer ahead of the entropy data.
 * TODO(increment 2): emit SOI/APP0/DQT/DHT/SOF0/SOS.
 */
int rkvenc_jpeg_write_headers(struct rkvenc_ctx *ctx, u8 *buf, u32 size)
{
	return 0;
}
