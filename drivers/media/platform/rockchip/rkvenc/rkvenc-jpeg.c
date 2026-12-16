// SPDX-License-Identifier: GPL-2.0-only
/*
 * rkvenc baseline JPEG support.
 *
 * On RV1126B there is no discrete JPEG encoder: JPEG is picture-format mode 2
 * of the VEPU511A (the same core this driver drives for H.264), using the same
 * uncompressed source path, IOMMU, clocks and power domain. The core emits
 * only the entropy-coded scan data; software supplies the JFIF header in front
 * of it (exactly as the H.264 path writes SPS/PPS and the core appends after).
 *
 * This file owns the codec-standard software: deriving the quantization tables
 * from the compression quality, emitting the JFIF/JPEG header, and presenting
 * the quant tables to the backend in the reciprocal/transposed form the
 * VEPU511A quant-table registers expect. The register programming itself lives
 * in rkvenc-vepu511a.c.
 *
 * Quant scaling and header layout mirror Rockchip's userspace MPP JPEG HAL
 * (hal_jpege_hdr.c / hal_jpege_vepu511.c), which is the ITU-T T.81 baseline.
 */

#include <linux/string.h>
#include <linux/videodev2.h>

#include "rkvenc.h"
#include "rkvenc-vepu541.h"

/* Zig-zag scan order (T.81 Figure A.6): natural index -> zig-zag position. */
static const u8 jpeg_zigzag[64] = {
	 0,  1,  8, 16,  9,  2,  3, 10,
	17, 24, 32, 25, 18, 11,  4,  5,
	12, 19, 26, 33, 40, 48, 41, 34,
	27, 20, 13,  6,  7, 14, 21, 28,
	35, 42, 49, 56, 57, 50, 43, 36,
	29, 22, 15, 23, 30, 37, 44, 51,
	58, 59, 52, 45, 38, 31, 39, 46,
	53, 60, 61, 54, 47, 55, 62, 63,
};

/* Base quantization tables, T.81 Annex K.1 (raster order), quality 50. */
static const u8 jpeg_luma_q[64] = {
	16, 11, 10, 16, 24, 40, 51, 61,
	12, 12, 14, 19, 26, 58, 60, 55,
	14, 13, 16, 24, 40, 57, 69, 56,
	14, 17, 22, 29, 51, 87, 80, 62,
	18, 22, 37, 56, 68, 109, 103, 77,
	24, 35, 55, 64, 81, 104, 113, 92,
	49, 64, 78, 87, 103, 121, 120, 101,
	72, 92, 95, 98, 112, 100, 103, 99,
};

static const u8 jpeg_chroma_q[64] = {
	17, 18, 24, 47, 99, 99, 99, 99,
	18, 21, 26, 66, 99, 99, 99, 99,
	24, 26, 56, 99, 99, 99, 99, 99,
	47, 66, 99, 99, 99, 99, 99, 99,
	99, 99, 99, 99, 99, 99, 99, 99,
	99, 99, 99, 99, 99, 99, 99, 99,
	99, 99, 99, 99, 99, 99, 99, 99,
	99, 99, 99, 99, 99, 99, 99, 99,
};

/*
 * Standard baseline Huffman tables, T.81 Annex K.3. Each is 16 code-length
 * counts (bits[]) followed by the symbol values (vals[]).
 */
static const u8 jpeg_dc_luma_bits[16] = {
	0, 1, 5, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0,
};
static const u8 jpeg_dc_luma_vals[12] = {
	0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11,
};
static const u8 jpeg_dc_chroma_bits[16] = {
	0, 3, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0,
};
static const u8 jpeg_dc_chroma_vals[12] = {
	0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11,
};
static const u8 jpeg_ac_luma_bits[16] = {
	0, 2, 1, 3, 3, 2, 4, 3, 5, 5, 4, 4, 0, 0, 1, 0x7d,
};
static const u8 jpeg_ac_luma_vals[162] = {
	0x01, 0x02, 0x03, 0x00, 0x04, 0x11, 0x05, 0x12,
	0x21, 0x31, 0x41, 0x06, 0x13, 0x51, 0x61, 0x07,
	0x22, 0x71, 0x14, 0x32, 0x81, 0x91, 0xa1, 0x08,
	0x23, 0x42, 0xb1, 0xc1, 0x15, 0x52, 0xd1, 0xf0,
	0x24, 0x33, 0x62, 0x72, 0x82, 0x09, 0x0a, 0x16,
	0x17, 0x18, 0x19, 0x1a, 0x25, 0x26, 0x27, 0x28,
	0x29, 0x2a, 0x34, 0x35, 0x36, 0x37, 0x38, 0x39,
	0x3a, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48, 0x49,
	0x4a, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59,
	0x5a, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68, 0x69,
	0x6a, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79,
	0x7a, 0x83, 0x84, 0x85, 0x86, 0x87, 0x88, 0x89,
	0x8a, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98,
	0x99, 0x9a, 0xa2, 0xa3, 0xa4, 0xa5, 0xa6, 0xa7,
	0xa8, 0xa9, 0xaa, 0xb2, 0xb3, 0xb4, 0xb5, 0xb6,
	0xb7, 0xb8, 0xb9, 0xba, 0xc2, 0xc3, 0xc4, 0xc5,
	0xc6, 0xc7, 0xc8, 0xc9, 0xca, 0xd2, 0xd3, 0xd4,
	0xd5, 0xd6, 0xd7, 0xd8, 0xd9, 0xda, 0xe1, 0xe2,
	0xe3, 0xe4, 0xe5, 0xe6, 0xe7, 0xe8, 0xe9, 0xea,
	0xf1, 0xf2, 0xf3, 0xf4, 0xf5, 0xf6, 0xf7, 0xf8,
	0xf9, 0xfa,
};
static const u8 jpeg_ac_chroma_bits[16] = {
	0, 2, 1, 2, 4, 4, 3, 4, 7, 5, 4, 4, 0, 1, 2, 0x77,
};
static const u8 jpeg_ac_chroma_vals[162] = {
	0x00, 0x01, 0x02, 0x03, 0x11, 0x04, 0x05, 0x21,
	0x31, 0x06, 0x12, 0x41, 0x51, 0x07, 0x61, 0x71,
	0x13, 0x22, 0x32, 0x81, 0x08, 0x14, 0x42, 0x91,
	0xa1, 0xb1, 0xc1, 0x09, 0x23, 0x33, 0x52, 0xf0,
	0x15, 0x62, 0x72, 0xd1, 0x0a, 0x16, 0x24, 0x34,
	0xe1, 0x25, 0xf1, 0x17, 0x18, 0x19, 0x1a, 0x26,
	0x27, 0x28, 0x29, 0x2a, 0x35, 0x36, 0x37, 0x38,
	0x39, 0x3a, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48,
	0x49, 0x4a, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58,
	0x59, 0x5a, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68,
	0x69, 0x6a, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78,
	0x79, 0x7a, 0x82, 0x83, 0x84, 0x85, 0x86, 0x87,
	0x88, 0x89, 0x8a, 0x92, 0x93, 0x94, 0x95, 0x96,
	0x97, 0x98, 0x99, 0x9a, 0xa2, 0xa3, 0xa4, 0xa5,
	0xa6, 0xa7, 0xa8, 0xa9, 0xaa, 0xb2, 0xb3, 0xb4,
	0xb5, 0xb6, 0xb7, 0xb8, 0xb9, 0xba, 0xc2, 0xc3,
	0xc4, 0xc5, 0xc6, 0xc7, 0xc8, 0xc9, 0xca, 0xd2,
	0xd3, 0xd4, 0xd5, 0xd6, 0xd7, 0xd8, 0xd9, 0xda,
	0xe2, 0xe3, 0xe4, 0xe5, 0xe6, 0xe7, 0xe8, 0xe9,
	0xea, 0xf2, 0xf3, 0xf4, 0xf5, 0xf6, 0xf7, 0xf8,
	0xf9, 0xfa,
};

/*
 * Scale the Annex-K base tables by the compression quality (1..100) into the
 * per-stream quant tables (raster order). Identical to the standard
 * libjpeg / MPP formula.
 */
static void jpeg_scale_quant(u8 quality, const u8 base[64], u8 out[64])
{
	int scale, i, v;

	quality = clamp_t(u8, quality, 1, 100);
	if (quality < 50)
		scale = 5000 / quality;
	else
		scale = 200 - quality * 2;

	for (i = 0; i < 64; i++) {
		v = (base[i] * scale + 50) / 100;
		out[i] = clamp(v, 1, 255);
	}
}

/* ----------------------------------------------------------------------- */
/* JFIF header writer                                                       */
/* ----------------------------------------------------------------------- */

struct jpeg_writer {
	u8 *buf;
	u32 size;
	u32 pos;
	bool overflow;
};

static void jw_u8(struct jpeg_writer *w, u8 v)
{
	if (w->pos < w->size)
		w->buf[w->pos] = v;
	else
		w->overflow = true;
	w->pos++;
}

static void jw_u16(struct jpeg_writer *w, u16 v)
{
	jw_u8(w, v >> 8);	/* JPEG markers are big-endian */
	jw_u8(w, v & 0xff);
}

static void jw_bytes(struct jpeg_writer *w, const u8 *p, u32 n)
{
	u32 i;

	for (i = 0; i < n; i++)
		jw_u8(w, p[i]);
}

/* FF Dn marker. */
#define JPEG_SOI	0xd8
#define JPEG_APP0	0xe0
#define JPEG_DQT	0xdb
#define JPEG_SOF0	0xc0
#define JPEG_DHT	0xc4
#define JPEG_SOS	0xda

static void jw_marker(struct jpeg_writer *w, u8 m)
{
	jw_u8(w, 0xff);
	jw_u8(w, m);
}

static void jw_dqt(struct jpeg_writer *w, u8 id, const u8 q[64])
{
	int i;

	jw_marker(w, JPEG_DQT);
	jw_u16(w, 2 + 1 + 64);		/* Lq */
	jw_u8(w, id);			/* Pq=0 (8-bit) << 4 | Tq=id */
	for (i = 0; i < 64; i++)	/* quant values in zig-zag order */
		jw_u8(w, q[jpeg_zigzag[i]]);
}

static void jw_dht(struct jpeg_writer *w, u8 tc_th,
		   const u8 bits[16], const u8 *vals, u32 nvals)
{
	jw_marker(w, JPEG_DHT);
	jw_u16(w, 2 + 1 + 16 + nvals);	/* Lh */
	jw_u8(w, tc_th);		/* Tc << 4 | Th */
	jw_bytes(w, bits, 16);
	jw_bytes(w, vals, nvals);
}

/*
 * Build the complete baseline 4:2:0 JFIF header into ctx->hdr. Component 1 is
 * luma (sampling 2x2, quant/Huffman table 0); components 2,3 are chroma
 * (1x1, table 1). Returns the header length in bytes.
 */
static u32 jpeg_build_header(struct rkvenc_ctx *ctx, u8 *buf, u32 size)
{
	struct jpeg_writer w = { .buf = buf, .size = size };

	/* SOI */
	jw_marker(&w, JPEG_SOI);

	/* APP0 / JFIF */
	jw_marker(&w, JPEG_APP0);
	jw_u16(&w, 16);			/* Lp */
	jw_bytes(&w, "JFIF", 5);	/* includes the NUL */
	jw_u8(&w, 1);			/* version major */
	jw_u8(&w, 2);			/* version minor */
	jw_u8(&w, 0);			/* units: none */
	jw_u16(&w, 1);			/* Xdensity */
	jw_u16(&w, 1);			/* Ydensity */
	jw_u8(&w, 0);			/* Xthumbnail */
	jw_u8(&w, 0);			/* Ythumbnail */

	/* Quant tables: 0 = luma, 1 = chroma. */
	jw_dqt(&w, 0, ctx->jpeg_qtab_y);
	jw_dqt(&w, 1, ctx->jpeg_qtab_c);

	/* SOF0 (baseline), 3 components, 4:2:0. */
	jw_marker(&w, JPEG_SOF0);
	jw_u16(&w, 8 + 3 * 3);		/* Lf */
	jw_u8(&w, 8);			/* precision */
	jw_u16(&w, ctx->height);
	jw_u16(&w, ctx->width);
	jw_u8(&w, 3);			/* Nf */
	jw_u8(&w, 1); jw_u8(&w, 0x22); jw_u8(&w, 0);	/* Y:  2x2, q0 */
	jw_u8(&w, 2); jw_u8(&w, 0x11); jw_u8(&w, 1);	/* Cb: 1x1, q1 */
	jw_u8(&w, 3); jw_u8(&w, 0x11); jw_u8(&w, 1);	/* Cr: 1x1, q1 */

	/* Huffman tables: Tc(0=DC,1=AC) << 4 | Th(0=luma,1=chroma). */
	jw_dht(&w, 0x00, jpeg_dc_luma_bits, jpeg_dc_luma_vals,
	       sizeof(jpeg_dc_luma_vals));
	jw_dht(&w, 0x10, jpeg_ac_luma_bits, jpeg_ac_luma_vals,
	       sizeof(jpeg_ac_luma_vals));
	jw_dht(&w, 0x01, jpeg_dc_chroma_bits, jpeg_dc_chroma_vals,
	       sizeof(jpeg_dc_chroma_vals));
	jw_dht(&w, 0x11, jpeg_ac_chroma_bits, jpeg_ac_chroma_vals,
	       sizeof(jpeg_ac_chroma_vals));

	/* SOS: 3 components, baseline spectral selection. */
	jw_marker(&w, JPEG_SOS);
	jw_u16(&w, 6 + 2 * 3);		/* Ls */
	jw_u8(&w, 3);			/* Ns */
	jw_u8(&w, 1); jw_u8(&w, 0x00);	/* Y:  DC/AC table 0 */
	jw_u8(&w, 2); jw_u8(&w, 0x11);	/* Cb: DC/AC table 1 */
	jw_u8(&w, 3); jw_u8(&w, 0x11);	/* Cr: DC/AC table 1 */
	jw_u8(&w, 0);			/* Ss */
	jw_u8(&w, 63);			/* Se */
	jw_u8(&w, 0);			/* Ah/Al */

	if (w.overflow)
		return 0;
	return w.pos;
}

/* ----------------------------------------------------------------------- */
/* Driver entry points                                                      */
/* ----------------------------------------------------------------------- */

int rkvenc_jpeg_setup(struct rkvenc_ctx *ctx)
{
	u8 quality = ctx->c.jpeg_quality ?: 85;

	jpeg_scale_quant(quality, jpeg_luma_q, ctx->jpeg_qtab_y);
	jpeg_scale_quant(quality, jpeg_chroma_q, ctx->jpeg_qtab_c);
	rkvenc_jpeg_fill_quant_regs(ctx, ctx->jpeg_qtab_regs);

	return jpeg_build_header(ctx, ctx->hdr, RKVENC_HDR_MAX);
}

int rkvenc_jpeg_write_headers(struct rkvenc_ctx *ctx, u8 *buf, u32 size)
{
	if (size < ctx->hdr_len)
		return -ENOSPC;
	memcpy(buf, ctx->hdr, ctx->hdr_len);
	return ctx->hdr_len;
}

void rkvenc_jpeg_fill_quant_regs(const struct rkvenc_ctx *ctx, u16 tab[192])
{
	const u8 *src[3] = {
		ctx->jpeg_qtab_y, ctx->jpeg_qtab_c, ctx->jpeg_qtab_c,
	};
	unsigned int t, i, j;

	/*
	 * The VEPU511A quant-table registers hold the transposed reciprocal
	 * multiplier 0x8000 / q (see the vendor MPP HAL). Y goes to table 0,
	 * Cb and Cr share the chroma table (tables 1 and 2 are identical).
	 */
	for (t = 0; t < 3; t++)
		for (i = 0; i < 8; i++)
			for (j = 0; j < 8; j++)
				tab[t * 64 + i * 8 + j] =
					0x8000 / src[t][j * 8 + i];
}
