/* SPDX-License-Identifier: GPL-2.0 */
/* Copyright (c) 2019 Rockchip Electronics Co., Ltd. */
/*
 * Mainline port compat header.
 *
 * In the vendor 6.1 BSP these definitions came from the ISP uapi header
 * chain <linux/rk-isp1-config.h> -> rk-isp21-config.h -> rk-isp2-config.h,
 * which is not present in mainline (the rkisp driver is not ported here).
 * The rkcif driver only references the handful of luma-statistic and
 * thunderboot shared-memory definitions reproduced below, so provide just
 * those locally rather than importing the whole ISP uapi tree.
 */

#ifndef _RKCIF_ISP_COMPAT_H
#define _RKCIF_ISP_COMPAT_H

#include <linux/types.h>

/* mipi luma statistics (from rk-isp2-config.h) */
#ifndef ISP2X_MIPI_LUMA_MEAN_MAX
#define ISP2X_MIPI_LUMA_MEAN_MAX	16
#endif
#ifndef ISP2X_MIPI_RAW_MAX
#define ISP2X_MIPI_RAW_MAX		3
#endif

#define ISP2X_RAW0_Y_STATE		(1 << 0)
#define ISP2X_RAW1_Y_STATE		(1 << 1)
#define ISP2X_RAW2_Y_STATE		(1 << 2)

struct rkisp_mipi_luma {
	unsigned int exp_mean[ISP2X_MIPI_LUMA_MEAN_MAX];
} __attribute__ ((packed));

struct rkisp_isp2x_luma_buffer {
	unsigned int meas_type;
	unsigned int frame_id;
	struct rkisp_mipi_luma luma[ISP2X_MIPI_RAW_MAX];
} __attribute__ ((packed));

/* rtt (ready-to-transfer / thunderboot) mode (from rk-isp2-config.h) */
enum {
	RKISP_RTT_MODE_NORMAL = 0,
	RKISP_RTT_MODE_MULTI_FRAME,
	RKISP_RTT_MODE_ONE_FRAME,
};

/* thunderboot shared / reserved memory (from rk-isp2-config.h) */
#define MAX_PRE_BUF_NUM			(4)

struct rkisp_thunderboot_resmem_head {
	__u16 enable;
	__u16 complete;
	__u16 frm_total;
	__u16 hdr_mode;
	__u16 rtt_mode;
	__u16 width;
	__u16 height;
	__u16 camera_num;
	__u16 camera_index;
	__u16 md_flag;

	__u32 exp_time[3];
	__u32 exp_gain[3];
	__u32 exp_time_reg[3];
	__u32 exp_gain_reg[3];
	__u32 exp_isp_dgain[3];
	__u32 dcg_mode[3];
	__u32 nr_buf_size;
	__u32 share_mem_size;
	__u32 pre_buf_num;
	__u32 pre_buf_addr[MAX_PRE_BUF_NUM];
	__u32 pre_buf_timestamp[MAX_PRE_BUF_NUM];
	__u32 rkisp_tb_resmem_head_size;
} __attribute__ ((packed));

struct rkisp_thunderboot_shmem {
	__u32 shm_start;
	__u32 shm_size;
	__s32 shm_fd;
} __attribute__ ((packed));

/*
 * isp32 resmem head (from rk-isp32-config.h). The rkcif driver only reads
 * the embedded .head and uses sizeof() of the whole struct as the per-device
 * stride into the reserved-memory region. The trailing isp32_isp_params_cfg
 * (not touched by cif) is a large nested ISP uapi struct; replace it with a
 * byte placeholder sized exactly to the vendor 6.1 isp32_isp_params_cfg
 * (11145 bytes) so the struct size, and thus the stride, is preserved.
 */
struct rkisp32_thunderboot_resmem_head {
	struct rkisp_thunderboot_resmem_head head;
	__u8 cfg[11145];
} __attribute__ ((packed));

#endif /* _RKCIF_ISP_COMPAT_H */
