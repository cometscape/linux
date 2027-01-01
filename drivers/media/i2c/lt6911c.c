// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2024 Rockchip Electronics Co., Ltd.
 *
 * lt6911c HDMI to MIPI CSI-2 bridge driver.
 *
 * Author: Jianwei Fan <jianwei.fan@rock-chips.com>
 *
 * V0.0X01.0X00 first version.
 *
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/hdmi.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of_graph.h>
#include <linux/rk-camera-module.h>
#include <linux/rk_hdmirx_config.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/timer.h>
#include <linux/v4l2-dv-timings.h>
#include <linux/version.h>
#include <linux/videodev2.h>
#include <linux/workqueue.h>
#include <linux/compat.h>
#include <media/v4l2-controls_rockchip.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-dv-timings.h>
#include <media/v4l2-event.h>
#include <media/v4l2-fwnode.h>

#define DRIVER_VERSION			KERNEL_VERSION(0, 0x01, 0x00)

static int debug;
module_param(debug, int, 0644);
MODULE_PARM_DESC(debug, "debug level (0-3)");

#define I2C_MAX_XFER_SIZE	128
#define POLL_INTERVAL_MS	1000
/* The bridge's frequency meter jitters by a few kHz between reads. */
#define LT6911C_PCLK_TOLERANCE	250000
/*
 * The resolution line fires when the input changes. Read the timings once,
 * LT6911C_EDGE_DELAY after the edge, as GL's shipped driver does. Do not
 * re-read to let the bridge "settle": every read halts its MCU (0x80EE), and
 * halts during the bridge's own reconfiguration or while it streams corrupt
 * its MIPI output (CRC errors, truncated frames) until it is power-cycled.
 * With a settle loop of five reads, refresh-rate switches at 1080p stalled
 * capture for tens of seconds or for good; with one read they recover in
 * 1-7 s, like GL's firmware.
 *
 * The MCU pulses the resolution line when it resumes after a read: edges
 * within LT6911C_SELF_IRQ_MS of our own read are ignored, or every read
 * would trigger the next one.
 */
#define LT6911C_EDGE_DELAY	(HZ / 20)
/* at most one read per this long when user space asks for the timings */
#define LT6911C_QUERY_READ_GAP	(3 * HZ)
/* the MIPI output is disturbed for up to 200 ms after a read */
#define LT6911C_SETTLE		msecs_to_jiffies(300)
#define LT6911C_SELF_IRQ_MS	300

static unsigned int self_irq_ms = LT6911C_SELF_IRQ_MS;
module_param(self_irq_ms, uint, 0644);
MODULE_PARM_DESC(self_irq_ms, "ignore resolution edges this long after a timing read (ms)");

#define LT6911C_LINK_FREQ	400000000
#define LT6911C_PIXEL_RATE	400000000

#define LT6911C_CHIPID	0x0516
#define CHIPID_REGH	0xA001
#define CHIPID_REGL	0xA000
#define I2C_EN_REG	0x80EE
#define I2C_ENABLE	0x1
#define I2C_DISABLE	0x0

#define AD_HALF_PIX_CLK         0x21
#define SOURCE_DP_RX            0x10
#define RECEIVED_INT		1

#define HTOTAL_H		0xd289
#define HTOTAL_L		0xd28a
#define HACT_H			0xd28b
#define HACT_L			0xd28c
#define HFP_H			0xd29c
#define HFP_L			0xd29d
#define HS_H			0xd294
#define HS_L			0xd295
#define HBP_H			0xd298
#define HBP_L			0xd299

#define VTOTAL_H		0xd29e
#define VTOTAL_L		0xd29f
#define VACT_H			0xd296
#define VACT_L			0xd297
#define VBP			0xd287
#define VFP			0xd288
#define VS			0xd286

#define FM_CLK_SEL              0xa034
#define FREQ_METER_H		0xb8b1
#define FREQ_METER_M		0xb8b2
#define FREQ_METER_L		0xb8b3
#define RG_MK_PRESET_SEL        0xd283
#define LOCK_STATUS             0xd211
/* AVI InfoFrame of the source, from data byte 1 on */
#define AVI_INFOFRAME		0xc071

#define STREAM_CTL		0x900a
#define ENABLE_STREAM		0xbf
#define DISABLE_STREAM		0xbe

/*
 * The bridge boots from SPI flash, which its I2C interface can access while
 * the MCU is halted. The flash also holds the bridge firmware (from 0) and an
 * HDCP key (0x006000): only ever erase or program the EDID's own sector.
 */
#define FLASH_EDID_ADDR		0x018000
#define FLASH_PAGE_SIZE		16
#define FLASH_CTL		0x805a
#define FLASH_CTL_IDLE		0x80
#define FLASH_CTL_ERASE		0x81
#define FLASH_CTL_WREN		0x84
#define FLASH_CTL_WRDI		0x88
#define FLASH_CTL_COMMIT	0x90
#define FLASH_CTL_FIFO		0xa0
#define FLASH_CTL_RD		0x02	/* or'ed in throughout a read */
#define FLASH_CFG		0x8058
#define FLASH_WDATA		0x8059
#define FLASH_ADDR_H		0x805b
#define FLASH_ADDR_M		0x805c
#define FLASH_ADDR_L		0x805d
#define FLASH_LEN		0x805e
#define FLASH_RDATA		0x805f
#define FLASH_FIFO_RST		0x9002

#define EDID_BLOCK_SIZE		128
#define EDID_NUM_BLOCKS		2
#define EDID_SIZE		(EDID_NUM_BLOCKS * EDID_BLOCK_SIZE)

#define LT6911C_NAME			"LT6911C"

struct lt6911c_state {
	struct v4l2_mbus_config_mipi_csi2 bus;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct v4l2_ctrl_handler hdl;
	struct i2c_client *i2c_client;
	struct mutex confctl_mutex;
	/* Held across each I2C_EN_REG enable ... disable window. */
	struct mutex i2c_en_lock;
	/* These three are protected by confctl_mutex. */
	bool streaming;
	bool edid_valid;		/* edid[] holds what the flash holds */
	u8 edid[EDID_SIZE];
	u8 avi[5];			/* AVI InfoFrame, see AVI_INFOFRAME */
	bool attrs_added;
	struct v4l2_ctrl *detect_tx_5v_ctrl;
	struct v4l2_ctrl *audio_sampling_rate_ctrl;
	struct v4l2_ctrl *audio_present_ctrl;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *pixel_rate;
	struct delayed_work delayed_work_enable_hotplug;
	struct delayed_work delayed_work_res_change;
	struct work_struct work_unstick;
	unsigned int stuck_reads;	/* consecutive reads without a clock */
	s64 link_freq_menu[1];		/* DT link-frequencies, else LT6911C_LINK_FREQ */
	unsigned long quiet_until;	/* ignore self-inflicted res IRQs until */
	unsigned long last_read;	/* jiffies at the end of the last timing read */
	struct v4l2_dv_timings timings;
	struct clk *xvclk;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *plugin_det_gpio;
	struct gpio_desc *hpd_ctl_gpio;
	struct gpio_desc *power_gpio;
	struct gpio_desc *res_change_gpio;	/* resolution-change interrupt */
	int res_irq;
	bool res_irq_requested;
	bool poll_mode;
	struct regulator *avdd;		/* vcc3v3_lt6911 (3.3V) */
	struct regulator *dvdd;		/* vcc1v2_lt6911 (1.2V analog core, HDMI-RX PLL) */
	struct regulator *dovdd;	/* vcc_1v8 (I/O, usually always-on) */
	struct work_struct work_i2c_poll;
	struct timer_list timer;
	const char *module_facing;
	const char *module_name;
	const char *len_name;
	const struct lt6911c_mode *cur_mode;
	bool nosignal;
	bool enable_hdcp;
	bool is_audio_present;
	int plugin_irq;
	bool plugin_irq_requested;
	u32 mbus_fmt_code;
	u8 csi_lanes_in_use;
	u32 module_index;
	u32 audio_sampling_rate;
};

static const struct v4l2_dv_timings_cap lt6911c_timings_cap = {
	.type = V4L2_DV_BT_656_1120,
	.reserved = { 0 },
	V4L2_INIT_BT_TIMINGS(1, 10000, 1, 10000, 0, 400000000,
			V4L2_DV_BT_STD_CEA861 | V4L2_DV_BT_STD_DMT |
			V4L2_DV_BT_STD_GTF | V4L2_DV_BT_STD_CVT,
			V4L2_DV_BT_CAP_PROGRESSIVE | V4L2_DV_BT_CAP_INTERLACED |
			V4L2_DV_BT_CAP_REDUCED_BLANKING |
			V4L2_DV_BT_CAP_CUSTOM)
};

struct lt6911c_mode {
	u32 width;
	u32 height;
	struct v4l2_fract max_fps;
	u32 hts_def;
	u32 vts_def;
	u32 exp_def;
};

static struct rkmodule_csi_dphy_param rk3588_dcphy_param = {
	.vendor = PHY_VENDOR_SAMSUNG,
	.lp_vol_ref = 3,
	.lp_hys_sw = {3, 0, 3, 0},
	.lp_escclk_pol_sel = {1, 1, 0, 0},
	.skew_data_cal_clk = {0, 6, 0, 6},
	.clk_hs_term_sel = 2,
	.data_hs_term_sel = {2, 2, 2, 2},
	.reserved = {0},
};

/* hts/vts: the standard total timings, for reference */
#define LT6911C_MODE(w, h, hz, h_total, v_total)			\
	{								\
		.width = (w), .height = (h),				\
		.max_fps = { .numerator = 10000, .denominator = (hz) * 10000 }, \
		.hts_def = (h_total), .vts_def = (v_total),		\
	}

/*
 * The modes the bridge reports and capture handles; a detected resolution
 * not listed here is reported as no signal. The first entry is the default.
 * GL's shipped driver also lists 1368x768, and lacks 640x480, 720x576 and
 * the last eight modes here (its published source stops at 1080p). 1366x768
 * sources are left out: the bridge sends 1364-pixel lines for them, a width
 * rkcif pads and the encoder rejects.
 */
static const struct lt6911c_mode supported_modes[] = {
	LT6911C_MODE(1920, 1080, 60, 2200, 1125),	/* CEA VIC 16 */
	LT6911C_MODE(1280,  720, 60, 1650,  750),	/* CEA VIC 4 */
	LT6911C_MODE( 720,  576, 50,  864,  625),	/* CEA VIC 17 */
	LT6911C_MODE( 720,  480, 60,  858,  525),	/* CEA VIC 2 */
	LT6911C_MODE(2560, 1440, 60, 2720, 1481),	/* CVT-RB, GL's 2k60 EDID */
	LT6911C_MODE(3840, 2160, 30, 4400, 2250),	/* CEA VIC 95 */
	LT6911C_MODE( 640,  480, 60,  800,  525),	/* VGA: BIOS, boot screens */
	LT6911C_MODE(2560, 1600, 60, 2720, 1646),	/* CVT-RB */
	LT6911C_MODE(1920, 1440, 60, 2600, 1500),	/* DMT */
	LT6911C_MODE(1920, 1200, 60, 2080, 1235),	/* CVT-RB */
	LT6911C_MODE(1600, 1200, 60, 2160, 1250),	/* DMT */
	LT6911C_MODE(1440,  900, 60, 1904,  934),	/* DMT */
	LT6911C_MODE(1280, 1024, 60, 1688, 1066),	/* DMT */
	LT6911C_MODE(1280,  800, 60, 1680,  831),	/* DMT */
	LT6911C_MODE(1024,  768, 60, 1344,  806),	/* DMT */
	LT6911C_MODE( 800,  600, 60, 1056,  628),	/* DMT */
	LT6911C_MODE( 720,  400, 70,  900,  449),	/* VGA text: BIOS, DOS */
	LT6911C_MODE(1152,  864, 75, 1600,  900),	/* DMT */
	LT6911C_MODE(1280,  960, 60, 1800, 1000),	/* DMT */
	LT6911C_MODE(1360,  768, 60, 1792,  795),	/* DMT */
	LT6911C_MODE(1440,  810, 60, 1888,  841),	/* CVT, in GL's 2k60 EDID */
	LT6911C_MODE(1600,  900, 60, 1800, 1000),	/* DMT, reduced blanking */
	LT6911C_MODE(1680, 1050, 60, 2240, 1089),	/* DMT */
	LT6911C_MODE(2048, 1080, 60, 2208, 1111),	/* 2K DCI, CVT-RB */
};

static void lt6911c_format_change(struct v4l2_subdev *sd);
static int lt6911c_s_ctrl_detect_tx_5v(struct v4l2_subdev *sd);
static int lt6911c_reset(struct lt6911c_state *lt6911c);
static int lt6911c_s_dv_timings(struct v4l2_subdev *sd, unsigned int pad,
				struct v4l2_dv_timings *timings);

static inline struct lt6911c_state *to_state(struct v4l2_subdev *sd)
{
	return container_of(sd, struct lt6911c_state, sd);
}

static void i2c_rd(struct v4l2_subdev *sd, u16 reg, u8 *values, u32 n)
{
	struct lt6911c_state *lt6911c = to_state(sd);
	struct i2c_client *client = lt6911c->i2c_client;
	int err;
	u8 buf[2] = { 0xFF, reg >> 8};
	u8 reg_addr = reg & 0xFF;
	struct i2c_msg msgs[3];

	msgs[0].addr = client->addr;
	msgs[0].flags = 0;
	msgs[0].len = 2;
	msgs[0].buf = buf;

	msgs[1].addr = client->addr;
	msgs[1].flags = 0;
	msgs[1].len = 1;
	msgs[1].buf = &reg_addr;

	msgs[2].addr = client->addr;
	msgs[2].flags = I2C_M_RD;
	msgs[2].len = n;
	msgs[2].buf = values;

	err = i2c_transfer(client->adapter, msgs, ARRAY_SIZE(msgs));
	if (err != ARRAY_SIZE(msgs)) {
		v4l2_err(sd, "%s: reading register 0x%x from 0x%x failed\n",
				__func__, reg, client->addr);
	}

	if (!debug)
		return;

	switch (n) {
	case 1:
		v4l2_info(sd, "I2C read 0x%04x = 0x%02x\n",
			reg, values[0]);
		break;
	case 2:
		v4l2_info(sd, "I2C read 0x%04x = 0x%02x%02x\n",
			reg, values[1], values[0]);
		break;
	case 4:
		v4l2_info(sd, "I2C read 0x%04x = 0x%02x%02x%02x%02x\n",
			reg, values[3], values[2], values[1], values[0]);
		break;
	default:
		v4l2_info(sd, "I2C read %d bytes from address 0x%04x\n",
			n, reg);
	}
}

static void i2c_wr(struct v4l2_subdev *sd, u16 reg, u8 *values, u32 n)
{
	struct lt6911c_state *lt6911c = to_state(sd);
	struct i2c_client *client = lt6911c->i2c_client;
	int err, i;
	struct i2c_msg msgs[2];
	u8 data[I2C_MAX_XFER_SIZE];
	u8 buf[2] = { 0xFF, reg >> 8};

	if ((1 + n) > I2C_MAX_XFER_SIZE) {
		n = I2C_MAX_XFER_SIZE - 1;
		v4l2_warn(sd, "i2c wr reg=%04x: len=%d is too big!\n",
			  reg, 1 + n);
	}

	msgs[0].addr = client->addr;
	msgs[0].flags = 0;
	msgs[0].len = 2;
	msgs[0].buf = buf;

	msgs[1].addr = client->addr;
	msgs[1].flags = 0;
	msgs[1].len = 1 + n;
	msgs[1].buf = data;

	data[0] = reg & 0xff;
	for (i = 0; i < n; i++)
		data[1 + i] = values[i];

	err = i2c_transfer(client->adapter, msgs, ARRAY_SIZE(msgs));
	if (err < 0) {
		v4l2_err(sd, "%s: writing register 0x%x from 0x%x failed\n",
				__func__, reg, client->addr);
		return;
	}

	if (!debug)
		return;

	switch (n) {
	case 1:
		v4l2_info(sd, "I2C write 0x%04x = 0x%02x\n",
				reg, data[1]);
		break;
	case 2:
		v4l2_info(sd, "I2C write 0x%04x = 0x%02x%02x\n",
				reg, data[2], data[1]);
		break;
	case 4:
		v4l2_info(sd, "I2C write 0x%04x = 0x%02x%02x%02x%02x\n",
				reg, data[4], data[3], data[2], data[1]);
		break;
	default:
		v4l2_info(sd, "I2C write %d bytes from address 0x%04x\n",
				n, reg);
	}
}

static u8 i2c_rd8(struct v4l2_subdev *sd, u16 reg)
{
	u8 val = 0;	/* what a failed transfer reads */

	i2c_rd(sd, reg, &val, 1);
	return val;
}

static void i2c_wr8(struct v4l2_subdev *sd, u16 reg, u8 val)
{
	i2c_wr(sd, reg, &val, 1);
}

static void lt6911c_i2c_enable(struct v4l2_subdev *sd)
{
	i2c_wr8(sd, I2C_EN_REG, I2C_ENABLE);
}

static void lt6911c_i2c_disable(struct v4l2_subdev *sd)
{
	i2c_wr8(sd, I2C_EN_REG, I2C_DISABLE);
}

static inline bool tx_5v_power_present(struct v4l2_subdev *sd)
{
	bool ret;
	int val, i, cnt;
	struct lt6911c_state *lt6911c = to_state(sd);

	/* if not use plugin det gpio */
	if (!lt6911c->plugin_det_gpio)
		return true;

	cnt = 0;
	for (i = 0; i < 5; i++) {
		val = gpiod_get_value(lt6911c->plugin_det_gpio);
		if (val > 0)
			cnt++;
		usleep_range(500, 600);
	}

	ret = (cnt >= 3) ? true : false;
	v4l2_dbg(1, debug, sd, "%s: %d\n", __func__, ret);

	return ret;
}

static inline bool no_signal(struct v4l2_subdev *sd)
{
	struct lt6911c_state *lt6911c = to_state(sd);

	v4l2_dbg(1, debug, sd, "%s no signal:%d\n", __func__,
			lt6911c->nosignal);

	return lt6911c->nosignal;
}

static inline bool audio_present(struct v4l2_subdev *sd)
{
	struct lt6911c_state *lt6911c = to_state(sd);

	return lt6911c->is_audio_present;
}

static int get_audio_sampling_rate(struct v4l2_subdev *sd)
{
	static const int code_to_rate[] = {
		44100, 0, 48000, 32000, 22050, 384000, 24000, 352800,
		88200, 768000, 96000, 705600, 176400, 0, 192000, 0
	};

	if (no_signal(sd))
		return 0;

	return code_to_rate[2];
}

static inline unsigned int fps_calc(const struct v4l2_bt_timings *t)
{
	if (!V4L2_DV_BT_FRAME_HEIGHT(t) || !V4L2_DV_BT_FRAME_WIDTH(t))
		return 0;

	return DIV_ROUND_CLOSEST((unsigned int)t->pixelclock,
			V4L2_DV_BT_FRAME_HEIGHT(t) * V4L2_DV_BT_FRAME_WIDTH(t));
}

static bool lt6911c_rcv_supported_res(struct v4l2_subdev *sd, u32 width,
		u32 height)
{
	u32 i;

	for (i = 0; i < ARRAY_SIZE(supported_modes); i++) {
		if ((supported_modes[i].width == width) &&
		    (supported_modes[i].height == height)) {
			break;
		}
	}

	if (i == ARRAY_SIZE(supported_modes)) {
		v4l2_err(sd, "%s do not support res wxh: %dx%d\n", __func__,
				width, height);
		return false;
	} else {
		return true;
	}
}

static int lt6911c_get_detected_timings(struct v4l2_subdev *sd,
				     struct v4l2_dv_timings *timings)
{
	struct lt6911c_state *lt6911c = to_state(sd);
	struct v4l2_bt_timings *bt = &timings->bt;
	u32 hact, vact, htotal, vtotal;
	u32 hbp, hs, hfp, vbp, vs, vfp;
	u32 pixel_clock, fps, halt_pix_clk;
	u8 clk_h, clk_m, clk_l;
	u8 value, val_h, val_l, fm_sel;

	memset(timings, 0, sizeof(struct v4l2_dv_timings));

	mutex_lock(&lt6911c->i2c_en_lock);
	lt6911c_i2c_enable(sd);
	/*
	 * Lock-status gate (ported from stock 00.01.04): the timing registers
	 * (HTOTAL/HACT/...) are only valid once the HDMI-RX is locked. 0xD211
	 * reading 0x00/0xFF means no stable input; reading the timing regs
	 * before that returns garbage (e.g. htotal 0xFFFF) and makes the driver
	 * churn a Format_change event every poll. Gate on it first.
	 */
	value = i2c_rd8(sd, LOCK_STATUS);
	if (value == 0x00 || value == 0xFF) {
		lt6911c_i2c_disable(sd);
		mutex_unlock(&lt6911c->i2c_en_lock);
		lt6911c->nosignal = true;
		v4l2_dbg(1, debug, sd, "0xD211 is %x -> no signal\n", value);
		return -EINVAL;
	}
	/*
	 * The MCU uses the frequency meter too. If it resumes with the meter
	 * on our clock, it may take the input for lost about 0.5 s later and
	 * drop the MIPI output while it locks again, so put its clock back.
	 */
	fm_sel = i2c_rd8(sd, FM_CLK_SEL);
	i2c_wr8(sd, FM_CLK_SEL, AD_HALF_PIX_CLK);
	mdelay(10);
	clk_h = i2c_rd8(sd, FREQ_METER_H);
	clk_m = i2c_rd8(sd, FREQ_METER_M);
	clk_l = i2c_rd8(sd, FREQ_METER_L);
	i2c_wr8(sd, FM_CLK_SEL, fm_sel);
	halt_pix_clk = (((clk_h & 0xf) << 16) | (clk_m << 8) | clk_l);
	pixel_clock = halt_pix_clk * 2 * 1000;

	i2c_wr8(sd, RG_MK_PRESET_SEL, 0x11);	/* stock 00.01.04 value; public baseline writes 0x10 (SOURCE_DP_RX) */
	mdelay(10);
	val_h = i2c_rd8(sd, HTOTAL_H);
	val_l = i2c_rd8(sd, HTOTAL_L);
	htotal = ((val_h << 8) | val_l) * 2;
	val_h = i2c_rd8(sd, VTOTAL_H);
	val_l = i2c_rd8(sd, VTOTAL_L);
	vtotal = (val_h << 8) | val_l;
	val_h = i2c_rd8(sd, HACT_H);
	val_l = i2c_rd8(sd, HACT_L);
	hact = ((val_h << 8) | val_l) * 2;
	val_h = i2c_rd8(sd, VACT_H);
	val_l = i2c_rd8(sd, VACT_L);
	vact = (val_h << 8) | val_l;
	val_h = i2c_rd8(sd, HS_H);
	val_l = i2c_rd8(sd, HS_L);
	hs = ((val_h << 8) | val_l) * 2;
	value = i2c_rd8(sd, VS);
	vs = value;
	val_h = i2c_rd8(sd, HFP_H);
	val_l = i2c_rd8(sd, HFP_L);
	hfp = ((val_h << 8) | val_l) * 2;
	value = i2c_rd8(sd, VFP);
	vfp = value;
	val_h = i2c_rd8(sd, HBP_H);
	val_l = i2c_rd8(sd, HBP_L);
	hbp = ((val_h << 8) | val_l) * 2;
	value = i2c_rd8(sd, VBP);
	vbp = value;

	memset(lt6911c->avi, 0xff, sizeof(lt6911c->avi));
	i2c_rd(sd, AVI_INFOFRAME, lt6911c->avi, sizeof(lt6911c->avi));

	lt6911c_i2c_disable(sd);
	mutex_unlock(&lt6911c->i2c_en_lock);

	/*
	 * After some switches the bridge stays locked but measures no pixel
	 * clock, and keeps the size of the previous mode.
	 */
	if (!pixel_clock || htotal == 0xffff * 2) {
		lt6911c->nosignal = true;
		v4l2_dbg(1, debug, sd, "locked without a pixel clock\n");
		return -ENOLCK;
	}

	if (!lt6911c_rcv_supported_res(sd, hact, vact)) {
		lt6911c->nosignal = true;
		v4l2_err(sd, "%s: rcv err res, return no signal!\n", __func__);
		return -EINVAL;
	}

	lt6911c->nosignal = false;
	lt6911c->is_audio_present = true;
	timings->type = V4L2_DV_BT_656_1120;
	bt->interlaced = V4L2_DV_PROGRESSIVE;
	bt->width = hact;
	bt->height = vact;
	bt->vsync = vs;
	bt->hsync = hs;
	bt->pixelclock = pixel_clock;
	bt->hfrontporch = hfp;
	bt->vfrontporch = vfp;
	bt->hbackporch = hbp;
	bt->vbackporch = vbp;
	fps = fps_calc(bt);

	v4l2_dbg(1, debug, sd, "act:%dx%d, total:%dx%d, pixclk:%d, fps:%d\n",
			hact, vact, htotal, vtotal, pixel_clock, fps);
	v4l2_dbg(1, debug, sd, "hfp:%d, hs:%d, hbp:%d, vfp:%d, vs:%d, vbp:%d\n",
			bt->hfrontporch, bt->hsync, bt->hbackporch,
			bt->vfrontporch, bt->vsync, bt->vbackporch);
	v4l2_dbg(1, debug, sd, "interlaced:%d\n", bt->interlaced);

	return 0;
}

static void lt6911c_config_hpd(struct v4l2_subdev *sd)
{
	struct lt6911c_state *lt6911c = to_state(sd);
	bool plugin;

	plugin = tx_5v_power_present(sd);
	v4l2_dbg(2, debug, sd, "%s: plugin: %d\n", __func__, plugin);

	if (plugin) {
		gpiod_set_value(lt6911c->hpd_ctl_gpio, 1);
	} else {
		lt6911c->nosignal = true;
		gpiod_set_value(lt6911c->hpd_ctl_gpio, 0);
	}
}

static void lt6911c_delayed_work_enable_hotplug(struct work_struct *work)
{
	struct delayed_work *dwork = to_delayed_work(work);
	struct lt6911c_state *lt6911c = container_of(dwork,
			struct lt6911c_state, delayed_work_enable_hotplug);
	struct v4l2_subdev *sd = &lt6911c->sd;

	lt6911c_s_ctrl_detect_tx_5v(sd);
}

static void lt6911c_delayed_work_res_change(struct work_struct *work)
{
	struct delayed_work *dwork = to_delayed_work(work);
	struct lt6911c_state *lt6911c = container_of(dwork,
			struct lt6911c_state, delayed_work_res_change);

	lt6911c_format_change(&lt6911c->sd);
	lt6911c->last_read = jiffies;
	WRITE_ONCE(lt6911c->quiet_until,
		   jiffies + msecs_to_jiffies(READ_ONCE(self_irq_ms)));
}

static int lt6911c_s_ctrl_detect_tx_5v(struct v4l2_subdev *sd)
{
	struct lt6911c_state *lt6911c = to_state(sd);

	return v4l2_ctrl_s_ctrl(lt6911c->detect_tx_5v_ctrl,
			tx_5v_power_present(sd));
}

static int lt6911c_s_ctrl_audio_sampling_rate(struct v4l2_subdev *sd)
{
	struct lt6911c_state *lt6911c = to_state(sd);

	return v4l2_ctrl_s_ctrl(lt6911c->audio_sampling_rate_ctrl,
			get_audio_sampling_rate(sd));
}

static int lt6911c_s_ctrl_audio_present(struct v4l2_subdev *sd)
{
	struct lt6911c_state *lt6911c = to_state(sd);

	return v4l2_ctrl_s_ctrl(lt6911c->audio_present_ctrl,
			audio_present(sd));
}

static int lt6911c_update_controls(struct v4l2_subdev *sd)
{
	int ret = 0;

	ret |= lt6911c_s_ctrl_detect_tx_5v(sd);
	ret |= lt6911c_s_ctrl_audio_sampling_rate(sd);
	ret |= lt6911c_s_ctrl_audio_present(sd);

	return ret;
}

static inline void enable_stream(struct v4l2_subdev *sd, bool enable)
{
	v4l2_dbg(2, debug, sd, "%s: %sable\n",
			__func__, enable ? "en" : "dis");
}

/*
 * Look again a second after the first read without a pixel clock, and reset
 * the bridge if nothing changed, which also makes the source start over. Only
 * once: a source that sends no usable signal must not cause endless resets.
 */
static void lt6911c_check_stuck(struct lt6911c_state *lt6911c, bool stuck)
{
	if (!stuck) {
		lt6911c->stuck_reads = 0;
		return;
	}

	if (lt6911c->stuck_reads < 2)
		lt6911c->stuck_reads++;
	else
		return;

	if (lt6911c->stuck_reads == 1)
		schedule_delayed_work(&lt6911c->delayed_work_res_change, HZ);
	else
		schedule_work(&lt6911c->work_unstick);
}

static void lt6911c_format_change(struct v4l2_subdev *sd)
{
	struct lt6911c_state *lt6911c = to_state(sd);
	struct v4l2_dv_timings timings;
	int ret;
	const struct v4l2_event lt6911c_ev_fmt = {
		.type = V4L2_EVENT_SOURCE_CHANGE,
		.u.src_change.changes = V4L2_EVENT_SRC_CH_RESOLUTION,
	};

	ret = lt6911c_get_detected_timings(sd, &timings);
	lt6911c_check_stuck(lt6911c, ret == -ENOLCK);
	if (ret) {
		enable_stream(sd, false);
		/*
		 * Forget the last mode, so that the same mode coming back is
		 * reported as a change instead of being matched and dropped.
		 */
		memset(&lt6911c->timings, 0, sizeof(lt6911c->timings));

		v4l2_dbg(1, debug, sd, "%s: No signal\n", __func__);
	} else {
		if (v4l2_match_dv_timings(&lt6911c->timings, &timings,
					  LT6911C_PCLK_TOLERANCE, false))
			return;		/* unchanged: nothing to report */
		enable_stream(sd, false);
		/* automatically set timing rather than set by user */
		lt6911c_s_dv_timings(sd, 0, &timings);
		v4l2_print_dv_timings(sd->name,
				"Format_change: New format: ",
				&timings, false);
	}

	if (sd->devnode)
		v4l2_subdev_notify_event(sd, &lt6911c_ev_fmt);
}

static int lt6911c_isr(struct v4l2_subdev *sd, u32 status, bool *handled)
{
	struct lt6911c_state *lt6911c = to_state(sd);

	*handled = true;
	v4l2_dbg(1, debug, sd, "res edge %u ms after read%s\n",
		 jiffies_to_msecs(jiffies - READ_ONCE(lt6911c->last_read)),
		 time_before(jiffies, READ_ONCE(lt6911c->quiet_until)) ?
		 " (ignored)" : "");
	/* our own timing read makes the MCU pulse the line: not a change */
	if (time_before(jiffies, READ_ONCE(lt6911c->quiet_until)))
		return 0;

	mod_delayed_work(system_wq, &lt6911c->delayed_work_res_change,
			 LT6911C_EDGE_DELAY);

	return 0;
}

static irqreturn_t lt6911c_res_change_irq_handler(int irq, void *dev_id)
{
	struct lt6911c_state *lt6911c = dev_id;
	bool handled;

	lt6911c_isr(&lt6911c->sd, 0, &handled);

	return handled ? IRQ_HANDLED : IRQ_NONE;
}

static irqreturn_t plugin_detect_irq_handler(int irq, void *dev_id)
{
	struct lt6911c_state *lt6911c = dev_id;
	struct v4l2_subdev *sd = &lt6911c->sd;

	/* control hpd output level after 25ms */
	schedule_delayed_work(&lt6911c->delayed_work_enable_hotplug,
			HZ / 40);
	tx_5v_power_present(sd);

	return IRQ_HANDLED;
}

static void lt6911c_irq_poll_timer(struct timer_list *t)
{
	struct lt6911c_state *lt6911c = timer_container_of(lt6911c, t, timer);

	schedule_work(&lt6911c->work_i2c_poll);
	mod_timer(&lt6911c->timer, jiffies + msecs_to_jiffies(POLL_INTERVAL_MS));
}

static void lt6911c_work_i2c_poll(struct work_struct *work)
{
	struct lt6911c_state *lt6911c = container_of(work,
			struct lt6911c_state, work_i2c_poll);
	struct v4l2_subdev *sd = &lt6911c->sd;

	lt6911c_format_change(sd);
}

static int lt6911c_subscribe_event(struct v4l2_subdev *sd, struct v4l2_fh *fh,
				    struct v4l2_event_subscription *sub)
{
	switch (sub->type) {
	case V4L2_EVENT_SOURCE_CHANGE:
		return v4l2_src_change_event_subdev_subscribe(sd, fh, sub);
	case V4L2_EVENT_CTRL:
		return v4l2_ctrl_subdev_subscribe_event(sd, fh, sub);
	default:
		return -EINVAL;
	}
}

static int lt6911c_g_input_status(struct v4l2_subdev *sd, u32 *status)
{
	*status = 0;
	*status |= no_signal(sd) ? V4L2_IN_ST_NO_SIGNAL : 0;

	v4l2_dbg(1, debug, sd, "%s: status = 0x%x\n", __func__, *status);

	return 0;
}

static int lt6911c_s_dv_timings(struct v4l2_subdev *sd, unsigned int pad,
				 struct v4l2_dv_timings *timings)
{
	struct lt6911c_state *lt6911c = to_state(sd);

	if (!timings)
		return -EINVAL;

	if (debug)
		v4l2_print_dv_timings(sd->name, "s_dv_timings: ",
				timings, false);

	if (v4l2_match_dv_timings(&lt6911c->timings, timings,
				  LT6911C_PCLK_TOLERANCE, false)) {
		v4l2_dbg(1, debug, sd, "%s: no change\n", __func__);
		return 0;
	}

	if (!v4l2_valid_dv_timings(timings,
				&lt6911c_timings_cap, NULL, NULL)) {
		v4l2_dbg(1, debug, sd, "%s: timings out of range\n", __func__);
		return -ERANGE;
	}

	lt6911c->timings = *timings;

	enable_stream(sd, false);

	return 0;
}

static int lt6911c_g_dv_timings(struct v4l2_subdev *sd, unsigned int pad,
				struct v4l2_dv_timings *timings)
{
	struct lt6911c_state *lt6911c = to_state(sd);

	*timings = lt6911c->timings;

	return 0;
}

static int lt6911c_enum_dv_timings(struct v4l2_subdev *sd,
				struct v4l2_enum_dv_timings *timings)
{
	if (timings->pad != 0)
		return -EINVAL;

	return v4l2_enum_dv_timings_cap(timings,
			&lt6911c_timings_cap, NULL, NULL);
}

/*
 * Look at the input again, unless that was done just now. Not while streaming,
 * and let the bridge settle before the caller can start: a read disturbs the
 * MIPI output, and the RV1126's capture then stays shifted by part of a frame
 * until the next start.
 */
static void lt6911c_refresh(struct lt6911c_state *lt6911c)
{
	unsigned long settled;

	mutex_lock(&lt6911c->confctl_mutex);
	if (!lt6911c->streaming && !lt6911c->nosignal &&
	    lt6911c->res_irq_requested) {
		if (time_after(jiffies,
			       lt6911c->last_read + LT6911C_QUERY_READ_GAP)) {
			mod_delayed_work(system_wq,
					 &lt6911c->delayed_work_res_change, 0);
			flush_delayed_work(&lt6911c->delayed_work_res_change);
		}
		settled = lt6911c->last_read + LT6911C_SETTLE;
		if (time_before(jiffies, settled))
			msleep(jiffies_to_msecs(settled - jiffies));
	}
	mutex_unlock(&lt6911c->confctl_mutex);
}

static int lt6911c_query_dv_timings(struct v4l2_subdev *sd, unsigned int pad,
				struct v4l2_dv_timings *timings)
{
	struct lt6911c_state *lt6911c = to_state(sd);

	/*
	 * Some switches raise no edge at all (576p50 -> 480p60, or 480p60 ->
	 * 640x480 a few seconds after the previous change), leaving the old
	 * mode in place and capture without frames. The streamer then starts
	 * over, so look at the bridge when it asks for the timings.
	 */
	lt6911c_refresh(lt6911c);

	/* as tc358743: no signal is -ENOLINK, which streamers wait out */
	if (lt6911c->nosignal || !lt6911c->timings.bt.width)
		return -ENOLINK;

	*timings = lt6911c->timings;
	if (debug)
		v4l2_print_dv_timings(sd->name,
				"query_dv_timings: ", timings, false);

	if (!v4l2_valid_dv_timings(timings, &lt6911c_timings_cap, NULL,
				NULL)) {
		v4l2_dbg(1, debug, sd, "%s: timings out of range\n",
				__func__);

		return -ERANGE;
	}

	return 0;
}

static int lt6911c_dv_timings_cap(struct v4l2_subdev *sd,
				struct v4l2_dv_timings_cap *cap)
{
	if (cap->pad != 0)
		return -EINVAL;

	*cap = lt6911c_timings_cap;

	return 0;
}

static int lt6911c_g_mbus_config(struct v4l2_subdev *sd,
			unsigned int pad, struct v4l2_mbus_config *cfg)
{
	struct lt6911c_state *lt6911c = to_state(sd);

	cfg->type = V4L2_MBUS_CSI2_DPHY;
	cfg->bus.mipi_csi2 = lt6911c->bus;

	return 0;
}

static int lt6911c_s_stream(struct v4l2_subdev *sd, int enable)
{
	struct lt6911c_state *lt6911c = to_state(sd);

	/* Waits out an EDID access, which refuses to start while streaming. */
	mutex_lock(&lt6911c->confctl_mutex);
	lt6911c->streaming = enable;
	mutex_unlock(&lt6911c->confctl_mutex);

	enable_stream(sd, enable);

	return 0;
}

static int lt6911c_enum_mbus_code(struct v4l2_subdev *sd,
			struct v4l2_subdev_state *sd_state,
			struct v4l2_subdev_mbus_code_enum *code)
{
	switch (code->index) {
	case 0:
		code->code = MEDIA_BUS_FMT_UYVY8_2X8;
		break;

	default:
		return -EINVAL;
	}

	return 0;
}

static int lt6911c_enum_frame_sizes(struct v4l2_subdev *sd,
				   struct v4l2_subdev_state *sd_state,
				   struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index >= ARRAY_SIZE(supported_modes))
		return -EINVAL;

	if (fse->code != MEDIA_BUS_FMT_UYVY8_2X8)
		return -EINVAL;

	fse->min_width  = supported_modes[fse->index].width;
	fse->max_width  = supported_modes[fse->index].width;
	fse->max_height = supported_modes[fse->index].height;
	fse->min_height = supported_modes[fse->index].height;

	return 0;
}

static int lt6911c_get_fmt(struct v4l2_subdev *sd,
			struct v4l2_subdev_state *sd_state,
			struct v4l2_subdev_format *format)
{
	struct lt6911c_state *lt6911c = to_state(sd);

	mutex_lock(&lt6911c->confctl_mutex);
	format->format.code = lt6911c->mbus_fmt_code;
	format->format.width = lt6911c->timings.bt.width;
	format->format.height = lt6911c->timings.bt.height;
	format->format.field =
		lt6911c->timings.bt.interlaced ?
		V4L2_FIELD_INTERLACED : V4L2_FIELD_NONE;
	format->format.colorspace = V4L2_COLORSPACE_SRGB;
	mutex_unlock(&lt6911c->confctl_mutex);

	v4l2_dbg(1, debug, sd, "%s: fmt code:%d, w:%d, h:%d, field code:%d\n",
			__func__, format->format.code, format->format.width,
			format->format.height, format->format.field);

	return 0;
}

static int lt6911c_enum_frame_interval(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *sd_state,
				struct v4l2_subdev_frame_interval_enum *fie)
{
	if (fie->index >= ARRAY_SIZE(supported_modes))
		return -EINVAL;

	if (fie->code != MEDIA_BUS_FMT_UYVY8_2X8)
		return -EINVAL;

	fie->width = supported_modes[fie->index].width;
	fie->height = supported_modes[fie->index].height;
	fie->interval = supported_modes[fie->index].max_fps;

	return 0;
}

static int lt6911c_get_reso_dist(const struct lt6911c_mode *mode,
				struct v4l2_mbus_framefmt *framefmt)
{
	return abs(mode->width - framefmt->width) +
		abs(mode->height - framefmt->height);
}

static const struct lt6911c_mode *
lt6911c_find_best_fit(struct v4l2_subdev_format *fmt)
{
	struct v4l2_mbus_framefmt *framefmt = &fmt->format;
	int dist;
	int cur_best_fit = 0;
	int cur_best_fit_dist = -1;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(supported_modes); i++) {
		dist = lt6911c_get_reso_dist(&supported_modes[i], framefmt);
		if (cur_best_fit_dist == -1 || dist < cur_best_fit_dist) {
			cur_best_fit_dist = dist;
			cur_best_fit = i;
		}
	}

	return &supported_modes[cur_best_fit];
}

static int lt6911c_set_fmt(struct v4l2_subdev *sd,
			struct v4l2_subdev_state *sd_state,
			struct v4l2_subdev_format *format)
{
	struct lt6911c_state *lt6911c = to_state(sd);
	const struct lt6911c_mode *mode;

	/* is overwritten by get_fmt */
	u32 code = format->format.code;
	int ret = lt6911c_get_fmt(sd, sd_state, format);

	format->format.code = code;

	if (ret)
		return ret;

	switch (code) {
	case MEDIA_BUS_FMT_UYVY8_2X8:
		break;

	default:
		return -EINVAL;
	}

	if (format->which == V4L2_SUBDEV_FORMAT_TRY)
		return 0;

	lt6911c->mbus_fmt_code = format->format.code;
	mode = lt6911c_find_best_fit(format);
	lt6911c->cur_mode = mode;
	enable_stream(sd, false);

	return 0;
}

static int lt6911c_get_frame_interval(struct v4l2_subdev *sd,
			struct v4l2_subdev_state *sd_state,
			struct v4l2_subdev_frame_interval *fi)
{
	struct lt6911c_state *lt6911c = to_state(sd);
	const struct lt6911c_mode *mode = lt6911c->cur_mode;

	mutex_lock(&lt6911c->confctl_mutex);
	fi->interval = mode->max_fps;
	mutex_unlock(&lt6911c->confctl_mutex);

	return 0;
}

static void lt6911c_get_module_inf(struct lt6911c_state *lt6911c,
				  struct rkmodule_inf *inf)
{
	memset(inf, 0, sizeof(*inf));
	strscpy(inf->base.sensor, LT6911C_NAME, sizeof(inf->base.sensor));
	strscpy(inf->base.module, lt6911c->module_name, sizeof(inf->base.module));
	strscpy(inf->base.lens, lt6911c->len_name, sizeof(inf->base.lens));
}

static long lt6911c_ioctl(struct v4l2_subdev *sd, unsigned int cmd, void *arg)
{
	struct lt6911c_state *lt6911c = to_state(sd);
	struct rkmodule_csi_dphy_param *dphy_param;
	long ret = 0;

	switch (cmd) {
	case RKMODULE_GET_MODULE_INFO:
		lt6911c_get_module_inf(lt6911c, (struct rkmodule_inf *)arg);
		break;
	case RKMODULE_GET_HDMI_MODE:
		*(int *)arg = RKMODULE_HDMIIN_MODE;
		break;
		case RKMODULE_SET_CSI_DPHY_PARAM:
		dphy_param = (struct rkmodule_csi_dphy_param *)arg;
		if (dphy_param->vendor == PHY_VENDOR_SAMSUNG)
			rk3588_dcphy_param = *dphy_param;
		dev_dbg(&lt6911c->i2c_client->dev,
			"sensor set dphy param\n");
		break;
	case RKMODULE_GET_CSI_DPHY_PARAM:
		dphy_param = (struct rkmodule_csi_dphy_param *)arg;
		*dphy_param = rk3588_dcphy_param;
		dev_dbg(&lt6911c->i2c_client->dev,
			"sensor get dphy param\n");
		break;
	case RK_HDMIRX_CMD_GET_SIGNAL_STABLE_STATUS:
		*(int *)arg = !lt6911c->nosignal;
		break;
	default:
		ret = -ENOIOCTLCMD;
		break;
	}

	return ret;
}

#ifdef CONFIG_COMPAT
static long lt6911c_compat_ioctl32(struct v4l2_subdev *sd,
				  unsigned int cmd, unsigned long arg)
{
	void __user *up = compat_ptr(arg);
	struct rkmodule_inf *inf;
	struct rkmodule_csi_dphy_param *dphy_param;
	long ret;
	int *seq;

	switch (cmd) {
	case RKMODULE_GET_MODULE_INFO:
		inf = kzalloc(sizeof(*inf), GFP_KERNEL);
		if (!inf) {
			ret = -ENOMEM;
			return ret;
		}

		ret = lt6911c_ioctl(sd, cmd, inf);
		if (!ret) {
			ret = copy_to_user(up, inf, sizeof(*inf));
			if (ret)
				ret = -EFAULT;
		}
		kfree(inf);
		break;
	case RKMODULE_GET_HDMI_MODE:
		seq = kzalloc(sizeof(*seq), GFP_KERNEL);
		if (!seq) {
			ret = -ENOMEM;
			return ret;
		}

		ret = lt6911c_ioctl(sd, cmd, seq);
		if (!ret) {
			ret = copy_to_user(up, seq, sizeof(*seq));
			if (ret)
				ret = -EFAULT;
		}
		kfree(seq);
		break;
	case RKMODULE_SET_CSI_DPHY_PARAM:
		dphy_param = kzalloc(sizeof(*dphy_param), GFP_KERNEL);
		if (!dphy_param) {
			ret = -ENOMEM;
			return ret;
		}

		ret = copy_from_user(dphy_param, up, sizeof(*dphy_param));
		if (!ret)
			ret = lt6911c_ioctl(sd, cmd, dphy_param);
		else
			ret = -EFAULT;
		kfree(dphy_param);
		break;
	case RKMODULE_GET_CSI_DPHY_PARAM:
		dphy_param = kzalloc(sizeof(*dphy_param), GFP_KERNEL);
		if (!dphy_param) {
			ret = -ENOMEM;
			return ret;
		}

		ret = lt6911c_ioctl(sd, cmd, dphy_param);
		if (!ret) {
			ret = copy_to_user(up, dphy_param, sizeof(*dphy_param));
			if (ret)
				ret = -EFAULT;
		}
		kfree(dphy_param);
		break;
	case RK_HDMIRX_CMD_GET_SIGNAL_STABLE_STATUS:
		seq = kzalloc(sizeof(*seq), GFP_KERNEL);
		if (!seq) {
			ret = -ENOMEM;
			return ret;
		}
		ret = lt6911c_ioctl(sd, cmd, seq);
		if (!ret) {
			ret = copy_to_user(up, seq, sizeof(*seq));
			if (ret)
				ret = -EFAULT;
		}
		kfree(seq);
		break;
	default:
		ret = -ENOIOCTLCMD;
		break;
	}

	return ret;
}
#endif

static const struct v4l2_subdev_core_ops lt6911c_core_ops = {
	.interrupt_service_routine = lt6911c_isr,
	.subscribe_event = lt6911c_subscribe_event,
	.unsubscribe_event = v4l2_event_subdev_unsubscribe,
	.ioctl = lt6911c_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl32 = lt6911c_compat_ioctl32,
#endif
};

/*
 * Around a bridge reset or flash access: keep the resolution line (which
 * floats while the bridge is off) and the detection work away from a chip that
 * cannot answer, then look again once it has re-locked.
 */
static void lt6911c_pause_detection(struct lt6911c_state *lt6911c)
{
	if (lt6911c->res_irq_requested)
		disable_irq(lt6911c->res_irq);
	cancel_delayed_work_sync(&lt6911c->delayed_work_res_change);
}

static void lt6911c_resume_detection(struct lt6911c_state *lt6911c)
{
	if (lt6911c->res_irq_requested) {
		lt6911c->last_read = jiffies;	/* let the bridge boot first */
		enable_irq(lt6911c->res_irq);
		schedule_delayed_work(&lt6911c->delayed_work_res_change, HZ);
	}
}

static void lt6911c_work_unstick(struct work_struct *work)
{
	struct lt6911c_state *lt6911c = container_of(work, struct lt6911c_state,
						     work_unstick);

	v4l2_warn(&lt6911c->sd, "locked without a pixel clock, resetting\n");
	mutex_lock(&lt6911c->confctl_mutex);
	lt6911c_pause_detection(lt6911c);
	lt6911c_reset(lt6911c);
	lt6911c_resume_detection(lt6911c);
	mutex_unlock(&lt6911c->confctl_mutex);
}

/*
 * Access to the bridge's flash. Unlike elsewhere in the driver every transfer
 * is checked, as an erase or program command following a lost address write
 * could hit the bridge firmware. After an error the rest are skipped.
 */
static void lt6911c_flash_wr(struct lt6911c_state *lt6911c, u16 reg, u8 val,
			     int *err)
{
	struct i2c_client *client = lt6911c->i2c_client;
	u8 bank[2] = { 0xff, reg >> 8 };
	u8 data[2] = { reg & 0xff, val };
	struct i2c_msg msgs[2] = {
		{ .addr = client->addr, .len = 2, .buf = bank },
		{ .addr = client->addr, .len = 2, .buf = data },
	};
	int ret;

	if (*err)
		return;
	ret = i2c_transfer(client->adapter, msgs, ARRAY_SIZE(msgs));
	if (ret != ARRAY_SIZE(msgs))
		*err = ret < 0 ? ret : -EIO;
}

static u8 lt6911c_flash_rd(struct lt6911c_state *lt6911c, u16 reg, int *err)
{
	struct i2c_client *client = lt6911c->i2c_client;
	u8 bank[2] = { 0xff, reg >> 8 };
	u8 addr = reg & 0xff, val = 0;
	struct i2c_msg msgs[3] = {
		{ .addr = client->addr, .len = 2, .buf = bank },
		{ .addr = client->addr, .len = 1, .buf = &addr },
		{ .addr = client->addr, .flags = I2C_M_RD, .len = 1, .buf = &val },
	};
	int ret;

	if (*err)
		return 0;
	ret = i2c_transfer(client->adapter, msgs, ARRAY_SIZE(msgs));
	if (ret != ARRAY_SIZE(msgs))
		*err = ret < 0 ? ret : -EIO;
	return val;
}

/* Issue a flash command: the bits in cmd are pulsed. */
static void lt6911c_flash_cmd(struct lt6911c_state *lt6911c, u8 cmd, int *err)
{
	lt6911c_flash_wr(lt6911c, FLASH_CTL, cmd, err);
	usleep_range(1000, 1500);
	lt6911c_flash_wr(lt6911c, FLASH_CTL,
			 FLASH_CTL_IDLE | (cmd & FLASH_CTL_RD), err);
}

/* Set the address within the EDID, and check that the bridge has it. */
static void lt6911c_flash_edid_addr(struct lt6911c_state *lt6911c,
				    unsigned int offset, int *err)
{
	u32 addr = FLASH_EDID_ADDR + offset;
	u32 val;

	lt6911c_flash_wr(lt6911c, FLASH_ADDR_H, addr >> 16, err);
	lt6911c_flash_wr(lt6911c, FLASH_ADDR_M, addr >> 8, err);
	lt6911c_flash_wr(lt6911c, FLASH_ADDR_L, addr, err);

	val = lt6911c_flash_rd(lt6911c, FLASH_ADDR_H, err) << 16;
	val |= lt6911c_flash_rd(lt6911c, FLASH_ADDR_M, err) << 8;
	val |= lt6911c_flash_rd(lt6911c, FLASH_ADDR_L, err);
	if (!*err && val != addr) {
		v4l2_err(&lt6911c->sd, "flash address reads 0x%06x, not 0x%06x\n",
			 val, addr);
		*err = -EIO;
	}
}

static void lt6911c_flash_fifo_reset(struct lt6911c_state *lt6911c, int *err)
{
	lt6911c_flash_wr(lt6911c, FLASH_FIFO_RST, 0xdf, err);
	usleep_range(1000, 1500);
	lt6911c_flash_wr(lt6911c, FLASH_FIFO_RST, 0xff, err);
}

/* The bridge's MCU must be halted for these two, see I2C_EN_REG. */
static int lt6911c_flash_read_edid(struct lt6911c_state *lt6911c, u8 *edid)
{
	unsigned int page, i;
	int err = 0;

	lt6911c_flash_fifo_reset(lt6911c, &err);
	lt6911c_flash_cmd(lt6911c, FLASH_CTL_WREN | FLASH_CTL_RD, &err);
	for (page = 0; page < EDID_SIZE; page += FLASH_PAGE_SIZE) {
		lt6911c_flash_wr(lt6911c, FLASH_LEN,
				 0x60 | (FLASH_PAGE_SIZE - 1), &err);
		lt6911c_flash_cmd(lt6911c, FLASH_CTL_FIFO | FLASH_CTL_RD, &err);
		lt6911c_flash_edid_addr(lt6911c, page, &err);
		lt6911c_flash_cmd(lt6911c, FLASH_CTL_COMMIT | FLASH_CTL_RD, &err);
		lt6911c_flash_wr(lt6911c, FLASH_CFG, 0x01, &err);
		for (i = 0; i < FLASH_PAGE_SIZE; i++)
			edid[page + i] = lt6911c_flash_rd(lt6911c, FLASH_RDATA,
							  &err);
	}
	lt6911c_flash_cmd(lt6911c, FLASH_CTL_WRDI | FLASH_CTL_RD, &err);

	return err;
}

static int lt6911c_flash_write_edid(struct lt6911c_state *lt6911c,
				    const u8 *edid)
{
	unsigned int page, i;
	int err = 0;

	lt6911c_flash_wr(lt6911c, FLASH_CTL, FLASH_CTL_IDLE, &err);
	lt6911c_flash_wr(lt6911c, FLASH_LEN, 0xc0, &err);
	lt6911c_flash_wr(lt6911c, FLASH_CFG, 0x00, &err);
	lt6911c_flash_wr(lt6911c, FLASH_WDATA, 0x51, &err);
	lt6911c_flash_cmd(lt6911c, FLASH_CTL_COMMIT, &err);

	/* The address first: no write is enabled until it is known good. */
	lt6911c_flash_edid_addr(lt6911c, 0, &err);
	lt6911c_flash_cmd(lt6911c, FLASH_CTL_WREN, &err);
	lt6911c_flash_edid_addr(lt6911c, 0, &err);
	if (err)
		return err;
	lt6911c_flash_wr(lt6911c, FLASH_CTL, FLASH_CTL_ERASE, &err);
	usleep_range(1000, 1500);
	lt6911c_flash_wr(lt6911c, FLASH_CTL, 0x00, &err);
	msleep(600);

	for (page = 0; page < EDID_SIZE; page += FLASH_PAGE_SIZE) {
		lt6911c_flash_fifo_reset(lt6911c, &err);
		lt6911c_flash_cmd(lt6911c, FLASH_CTL_WREN, &err);
		lt6911c_flash_wr(lt6911c, FLASH_LEN,
				 0xe0 | (FLASH_PAGE_SIZE - 1), &err);
		lt6911c_flash_cmd(lt6911c, FLASH_CTL_FIFO, &err);
		lt6911c_flash_wr(lt6911c, FLASH_CFG, 0x01, &err);
		for (i = 0; i < FLASH_PAGE_SIZE; i++)
			lt6911c_flash_wr(lt6911c, FLASH_WDATA, edid[page + i],
					 &err);
		lt6911c_flash_edid_addr(lt6911c, page, &err);
		lt6911c_flash_wr(lt6911c, FLASH_LEN, 0xe0, &err);
		lt6911c_flash_cmd(lt6911c, FLASH_CTL_COMMIT, &err);
		usleep_range(10000, 11000);
	}
	lt6911c_flash_cmd(lt6911c, FLASH_CTL_WRDI, &err);

	return err;
}

/* Fill the cached copy from the flash. Called with confctl_mutex held. */
static int lt6911c_load_edid(struct lt6911c_state *lt6911c)
{
	struct v4l2_subdev *sd = &lt6911c->sd;
	int ret;

	if (lt6911c->edid_valid)
		return 0;
	/* Halting the MCU for this long would break the stream. */
	if (lt6911c->streaming)
		return -EBUSY;

	mutex_lock(&lt6911c->i2c_en_lock);
	lt6911c_i2c_enable(sd);
	ret = lt6911c_flash_read_edid(lt6911c, lt6911c->edid);
	lt6911c_i2c_disable(sd);
	mutex_unlock(&lt6911c->i2c_en_lock);

	lt6911c->edid_valid = !ret;
	return ret;
}

static int lt6911c_get_edid(struct v4l2_subdev *sd, struct v4l2_edid *edid)
{
	struct lt6911c_state *lt6911c = to_state(sd);
	int ret;

	if (edid->pad != 0)
		return -EINVAL;
	if (edid->start_block == 0 && edid->blocks == 0) {
		edid->blocks = EDID_NUM_BLOCKS;	/* query */
		return 0;
	}
	if (edid->start_block >= EDID_NUM_BLOCKS)
		return -EINVAL;
	if (edid->blocks > EDID_NUM_BLOCKS - edid->start_block)
		edid->blocks = EDID_NUM_BLOCKS - edid->start_block;

	mutex_lock(&lt6911c->confctl_mutex);
	ret = lt6911c_load_edid(lt6911c);
	if (!ret)
		memcpy(edid->edid,
		       lt6911c->edid + edid->start_block * EDID_BLOCK_SIZE,
		       edid->blocks * EDID_BLOCK_SIZE);
	mutex_unlock(&lt6911c->confctl_mutex);

	return ret;
}

static bool lt6911c_edid_is_valid(const u8 *edid, unsigned int blocks)
{
	static const u8 header[] = {
		0x00, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x00
	};
	unsigned int block, i;

	/* byte 126 is the number of extension blocks */
	if (memcmp(edid, header, sizeof(header)) || edid[126] != blocks - 1)
		return false;

	for (block = 0; block < blocks; block++) {
		u8 sum = 0;

		for (i = 0; i < EDID_BLOCK_SIZE; i++)
			sum += edid[block * EDID_BLOCK_SIZE + i];
		if (sum)
			return false;
	}
	return true;
}

/*
 * Store an EDID in the bridge's flash, where it survives a power cycle, and
 * restart the bridge to have the source read it. The flash wears, so nothing
 * is written when the EDID is there already.
 */
static int lt6911c_set_edid(struct v4l2_subdev *sd, struct v4l2_edid *edid)
{
	struct lt6911c_state *lt6911c = to_state(sd);
	u8 *new, *check;
	int ret, reset_ret, tries;

	if (edid->pad != 0 || edid->start_block != 0)
		return -EINVAL;
	if (edid->blocks > EDID_NUM_BLOCKS) {
		edid->blocks = EDID_NUM_BLOCKS;	/* our limit */
		return -E2BIG;
	}
	/* no support for running without an EDID */
	if (edid->blocks == 0 || !lt6911c_edid_is_valid(edid->edid, edid->blocks))
		return -EINVAL;

	new = kzalloc(2 * EDID_SIZE, GFP_KERNEL);
	if (!new)
		return -ENOMEM;
	check = new + EDID_SIZE;
	memcpy(new, edid->edid, edid->blocks * EDID_BLOCK_SIZE);

	lt6911c_pause_detection(lt6911c);
	mutex_lock(&lt6911c->confctl_mutex);

	if (lt6911c->streaming) {
		ret = -EBUSY;
		goto unlock;
	}
	ret = lt6911c_load_edid(lt6911c);
	if (ret || !memcmp(lt6911c->edid, new, EDID_SIZE))
		goto unlock;

	lt6911c->edid_valid = false;
	mutex_lock(&lt6911c->i2c_en_lock);
	lt6911c_i2c_enable(sd);
	for (tries = 0; tries < 2; tries++) {
		ret = lt6911c_flash_write_edid(lt6911c, new);
		if (!ret)
			ret = lt6911c_flash_read_edid(lt6911c, check);
		if (!ret && memcmp(check, new, EDID_SIZE))
			ret = -EIO;
		if (!ret)
			break;
		v4l2_err(sd, "writing the EDID failed: %d\n", ret);
	}
	lt6911c_i2c_disable(sd);
	mutex_unlock(&lt6911c->i2c_en_lock);

	if (!ret) {
		memcpy(lt6911c->edid, new, EDID_SIZE);
		lt6911c->edid_valid = true;
	}
	reset_ret = lt6911c_reset(lt6911c);
	if (!ret)
		ret = reset_ret;
unlock:
	mutex_unlock(&lt6911c->confctl_mutex);
	lt6911c_resume_detection(lt6911c);
	kfree(new);

	return ret;
}

static const struct v4l2_subdev_video_ops lt6911c_video_ops = {
	.g_input_status = lt6911c_g_input_status,
	.s_stream = lt6911c_s_stream,
};

static const struct v4l2_subdev_pad_ops lt6911c_pad_ops = {
	.enum_mbus_code = lt6911c_enum_mbus_code,
	.enum_frame_size = lt6911c_enum_frame_sizes,
	.enum_frame_interval = lt6911c_enum_frame_interval,
	.get_frame_interval = lt6911c_get_frame_interval,
	.set_fmt = lt6911c_set_fmt,
	.get_fmt = lt6911c_get_fmt,
	.s_dv_timings = lt6911c_s_dv_timings,
	.g_dv_timings = lt6911c_g_dv_timings,
	.query_dv_timings = lt6911c_query_dv_timings,
	.enum_dv_timings = lt6911c_enum_dv_timings,
	.dv_timings_cap = lt6911c_dv_timings_cap,
	.get_edid = lt6911c_get_edid,
	.set_edid = lt6911c_set_edid,
	.get_mbus_config = lt6911c_g_mbus_config,
};

static const struct v4l2_subdev_ops lt6911c_ops = {
	.core = &lt6911c_core_ops,
	.video = &lt6911c_video_ops,
	.pad = &lt6911c_pad_ops,
};

static const struct v4l2_ctrl_config lt6911c_ctrl_audio_sampling_rate = {
	.id = RK_V4L2_CID_AUDIO_SAMPLING_RATE,
	.name = "Audio sampling rate",
	.type = V4L2_CTRL_TYPE_INTEGER,
	.min = 0,
	.max = 768000,
	.step = 1,
	.def = 0,
	.flags = V4L2_CTRL_FLAG_READ_ONLY,
};

static const struct v4l2_ctrl_config lt6911c_ctrl_audio_present = {
	.id = RK_V4L2_CID_AUDIO_PRESENT,
	.name = "Audio present",
	.type = V4L2_CTRL_TYPE_BOOLEAN,
	.min = 0,
	.max = 1,
	.step = 1,
	.def = 0,
	.flags = V4L2_CTRL_FLAG_READ_ONLY,
};

static int lt6911c_power_on(struct lt6911c_state *lt6911c)
{
	struct device *dev = &lt6911c->i2c_client->dev;
	int ret;

	/*
	 * Power-up sequence recovered from GL.iNet's lt6911c v00.01.04:
	 * bring up the analog rails (3.3V, then the 1.2V core that feeds the
	 * HDMI-RX PLL) with settle delays. The public v00.01.00 never enabled
	 * these regulators, so the 1.2V core stayed off and the RX PLL could
	 * not lock -> freq meter / pixel clock read 0.
	 */
	ret = regulator_enable(lt6911c->avdd);
	if (ret) {
		dev_err(dev, "failed to enable avdd (3.3V): %d\n", ret);
		return ret;
	}
	usleep_range(2000, 3000);

	ret = regulator_enable(lt6911c->dvdd);
	if (ret) {
		dev_err(dev, "failed to enable dvdd (1.2V core): %d\n", ret);
		regulator_disable(lt6911c->avdd);
		return ret;
	}
	usleep_range(5000, 6000);

	if (lt6911c->dovdd) {
		ret = regulator_enable(lt6911c->dovdd);
		if (ret) {
			dev_err(dev, "failed to enable dovdd: %d\n", ret);
			regulator_disable(lt6911c->dvdd);
			regulator_disable(lt6911c->avdd);
			return ret;
		}
	}

	usleep_range(50000, 60000);	/* let the rails / RX PLL settle */
	return 0;
}

static void lt6911c_power_off(void *data)
{
	struct lt6911c_state *lt6911c = data;

	if (lt6911c->dovdd)
		regulator_disable(lt6911c->dovdd);
	regulator_disable(lt6911c->dvdd);
	regulator_disable(lt6911c->avdd);
}

/*
 * Full power cycle of the bridge, as GL.iNet's shipped driver (v00.01.04)
 * does at probe and on a write to "reset": hold reset, drop both rails for
 * two seconds, bring them back in order and release reset. A reset pulse
 * alone does not clear every bad state of the bridge MCU's MIPI output, and
 * an SoC reboot does not cut the bridge's GPIO-switched rails, so without
 * this a corrupted bridge only recovered by unplugging the board.
 *
 * The bridge is powered off by its regulators where they are switchable
 * (RM1PE) and by the optional "power" GPIO where the board has a supply
 * switch instead (RM1: GPIO3_D6, GL's "pwdn", a power GPIO per the
 * schematic); at least one must exist for this to be a real power cycle.
 */
static int lt6911c_reset(struct lt6911c_state *lt6911c)
{
	struct device *dev = &lt6911c->i2c_client->dev;
	int ret;

	gpiod_set_value_cansleep(lt6911c->reset_gpio, 1);
	gpiod_set_value_cansleep(lt6911c->power_gpio, 0);
	regulator_disable(lt6911c->dvdd);
	regulator_disable(lt6911c->avdd);
	msleep(2000);

	gpiod_set_value_cansleep(lt6911c->power_gpio, 1);
	usleep_range(2000, 3000);
	ret = regulator_enable(lt6911c->avdd);
	if (ret) {
		dev_err(dev, "failed to re-enable avdd (3.3V): %d\n", ret);
		goto err_avdd;
	}
	usleep_range(2000, 3000);
	ret = regulator_enable(lt6911c->dvdd);
	if (ret) {
		dev_err(dev, "failed to re-enable dvdd (1.2V core): %d\n", ret);
		goto err_dvdd;
	}
	usleep_range(5000, 6000);

	gpiod_set_value_cansleep(lt6911c->reset_gpio, 0);
	usleep_range(50000, 60000);
	return 0;

err_dvdd:
	regulator_disable(lt6911c->avdd);
err_avdd:
	/*
	 * Restore the enable counts the devm power-off action expects, so
	 * teardown stays balanced; the bridge is unusable either way.
	 */
	WARN_ON(regulator_enable(lt6911c->avdd) || regulator_enable(lt6911c->dvdd));
	return ret;
}

static int lt6911c_init_v4l2_ctrls(struct lt6911c_state *lt6911c)
{
	struct v4l2_subdev *sd;
	int ret;

	sd = &lt6911c->sd;
	ret = v4l2_ctrl_handler_init(&lt6911c->hdl, 5);
	if (ret)
		return ret;

	lt6911c->link_freq = v4l2_ctrl_new_int_menu(&lt6911c->hdl, NULL,
			V4L2_CID_LINK_FREQ,
			ARRAY_SIZE(lt6911c->link_freq_menu) - 1, 0,
			lt6911c->link_freq_menu);
	lt6911c->pixel_rate = v4l2_ctrl_new_std(&lt6911c->hdl, NULL,
			V4L2_CID_PIXEL_RATE,
			0, LT6911C_PIXEL_RATE, 1, LT6911C_PIXEL_RATE);

	lt6911c->detect_tx_5v_ctrl = v4l2_ctrl_new_std(&lt6911c->hdl,
			NULL, V4L2_CID_DV_RX_POWER_PRESENT,
			0, 1, 0, 0);

	lt6911c->audio_sampling_rate_ctrl =
		v4l2_ctrl_new_custom(&lt6911c->hdl,
				&lt6911c_ctrl_audio_sampling_rate, NULL);
	lt6911c->audio_present_ctrl = v4l2_ctrl_new_custom(&lt6911c->hdl,
			&lt6911c_ctrl_audio_present, NULL);

	sd->ctrl_handler = &lt6911c->hdl;
	if (lt6911c->hdl.error) {
		ret = lt6911c->hdl.error;
		v4l2_err(sd, "cfg v4l2 ctrls failed! ret:%d\n", ret);
		return ret;
	}

	__v4l2_ctrl_s_ctrl(lt6911c->link_freq, 0);
	__v4l2_ctrl_s_ctrl_int64(lt6911c->pixel_rate, LT6911C_PIXEL_RATE);

	if (lt6911c_update_controls(sd)) {
		ret = -ENODEV;
		v4l2_err(sd, "update v4l2 ctrls failed! ret:%d\n", ret);
		return ret;
	}

	return 0;
}

#ifdef CONFIG_OF
static int lt6911c_probe_of(struct lt6911c_state *lt6911c)
{
	struct device *dev = &lt6911c->i2c_client->dev;
	struct device_node *node = dev->of_node;
	struct v4l2_fwnode_endpoint endpoint = { .bus_type = 0 };
	struct device_node *ep;
	int ret;

	ret = of_property_read_u32(node, RKMODULE_CAMERA_MODULE_INDEX,
			&lt6911c->module_index);
	ret |= of_property_read_string(node, RKMODULE_CAMERA_MODULE_FACING,
			&lt6911c->module_facing);
	ret |= of_property_read_string(node, RKMODULE_CAMERA_MODULE_NAME,
			&lt6911c->module_name);
	ret |= of_property_read_string(node, RKMODULE_CAMERA_LENS_NAME,
			&lt6911c->len_name);
	if (ret) {
		dev_err(dev, "could not get module information!\n");
		return -EINVAL;
	}

	lt6911c->power_gpio = devm_gpiod_get_optional(dev, "power",
			GPIOD_OUT_LOW);
	if (IS_ERR(lt6911c->power_gpio)) {
		dev_err(dev, "failed to get power gpio\n");
		ret = PTR_ERR(lt6911c->power_gpio);
		return ret;
	}

	lt6911c->reset_gpio = devm_gpiod_get_optional(dev, "reset",
			GPIOD_OUT_HIGH);
	if (IS_ERR(lt6911c->reset_gpio)) {
		dev_err(dev, "failed to get reset gpio\n");
		ret = PTR_ERR(lt6911c->reset_gpio);
		return ret;
	}

	lt6911c->plugin_det_gpio = devm_gpiod_get_optional(dev, "plugin-det",
			GPIOD_IN);
	/* GL's device trees call the 5V/plug detect line "hotplug". */
	if (!lt6911c->plugin_det_gpio)
		lt6911c->plugin_det_gpio = devm_gpiod_get_optional(dev,
				"hotplug", GPIOD_IN);
	if (IS_ERR(lt6911c->plugin_det_gpio)) {
		dev_err(dev, "failed to get plugin det gpio\n");
		ret = PTR_ERR(lt6911c->plugin_det_gpio);
		return ret;
	}

	/* Rises when the input format changes (GL: "resolution-gpios"). */
	lt6911c->res_change_gpio = devm_gpiod_get_optional(dev, "resolution",
			GPIOD_IN);
	if (IS_ERR(lt6911c->res_change_gpio)) {
		dev_err(dev, "failed to get resolution gpio\n");
		return PTR_ERR(lt6911c->res_change_gpio);
	}

	lt6911c->hpd_ctl_gpio = devm_gpiod_get_optional(dev, "hpd-ctl",
			GPIOD_OUT_HIGH);
	if (IS_ERR(lt6911c->hpd_ctl_gpio)) {
		dev_err(dev, "failed to get hpd ctl gpio\n");
		ret = PTR_ERR(lt6911c->hpd_ctl_gpio);
		return ret;
	}

	lt6911c->avdd = devm_regulator_get(dev, "avdd");	/* vcc3v3 */
	if (IS_ERR(lt6911c->avdd)) {
		dev_err(dev, "failed to get avdd regulator\n");
		return PTR_ERR(lt6911c->avdd);
	}
	lt6911c->dvdd = devm_regulator_get(dev, "dvdd");	/* vcc1v2 core */
	if (IS_ERR(lt6911c->dvdd)) {
		dev_err(dev, "failed to get dvdd regulator\n");
		return PTR_ERR(lt6911c->dvdd);
	}
	lt6911c->dovdd = devm_regulator_get_optional(dev, "dovdd");
	if (IS_ERR(lt6911c->dovdd))
		lt6911c->dovdd = NULL;	/* vcc_1v8 often always-on */

	ep = of_graph_get_next_endpoint(dev->of_node, NULL);
	if (!ep) {
		dev_err(dev, "missing endpoint node\n");
		return -EINVAL;
	}

	ret = v4l2_fwnode_endpoint_alloc_parse(of_fwnode_handle(ep), &endpoint);
	if (ret) {
		dev_err(dev, "failed to parse endpoint\n");
		goto put_node;
	}

	if (endpoint.bus_type != V4L2_MBUS_CSI2_DPHY ||
			endpoint.bus.mipi_csi2.num_data_lanes == 0) {
		dev_err(dev, "missing CSI-2 properties in endpoint\n");
		ret = -EINVAL;
		goto free_endpoint;
	}

	lt6911c->xvclk = devm_clk_get_enabled(dev, "xvclk");
	if (IS_ERR(lt6911c->xvclk)) {
		ret = dev_err_probe(dev, PTR_ERR(lt6911c->xvclk),
				    "failed to get/enable xvclk\n");
		goto free_endpoint;
	}

	lt6911c->csi_lanes_in_use = endpoint.bus.mipi_csi2.num_data_lanes;
	lt6911c->bus = endpoint.bus.mipi_csi2;
	/*
	 * The MIPI clock the bridge firmware runs differs between boards (GL's
	 * RM1PE driver uses 500 MHz); the D-PHY receiver is tuned from this.
	 */
	lt6911c->link_freq_menu[0] = endpoint.nr_of_link_frequencies ?
				     endpoint.link_frequencies[0] : LT6911C_LINK_FREQ;
	lt6911c->enable_hdcp = false;

	gpiod_set_value(lt6911c->hpd_ctl_gpio, 0);
	gpiod_set_value(lt6911c->power_gpio, 1);
	ret = lt6911c_power_on(lt6911c);
	if (ret)
		goto free_endpoint;
	ret = devm_add_action_or_reset(dev, lt6911c_power_off, lt6911c);
	if (ret)
		goto free_endpoint;
	ret = lt6911c_reset(lt6911c);
	if (ret)
		goto free_endpoint;
	usleep_range(500000, 600000);	/* as GL's driver, before the chip id */

	ret = 0;

free_endpoint:
	v4l2_fwnode_endpoint_free(&endpoint);
put_node:
	of_node_put(ep);
	return ret;
}
#else
static inline int lt6911c_probe_of(struct lt6911c_state *state)
{
	return -ENODEV;
}
#endif
static int lt6911c_check_chip_id(struct lt6911c_state *lt6911c)
{
	struct device *dev = &lt6911c->i2c_client->dev;
	struct v4l2_subdev *sd = &lt6911c->sd;
	u8 id_h, id_l;
	u32 chipid;
	int ret = 0;

	lt6911c_i2c_enable(sd);
	id_l  = i2c_rd8(sd, CHIPID_REGL);
	id_h  = i2c_rd8(sd, CHIPID_REGH);
	lt6911c_i2c_disable(sd);

	chipid = (id_h << 8) | id_l;
	if (chipid != LT6911C_CHIPID) {
		dev_err(dev, "chipid err, read:%#x, expect:%#x\n",
				chipid, LT6911C_CHIPID);
		return -EINVAL;
	}
	dev_info(dev, "check chipid ok, id:%#x", chipid);

	return ret;
}

/*
 * GL-compatible sysfs nodes, ported from the stock lt6911c 00.01.04 surface
 * that our public 00.01.00 baseline lacks:
 *   resolution (RO) - "<W>x<H>" when locked, else "no signal". GL's ustreamer
 *                     polls this for input signal/online detection; kvmd video
 *                     does not come up without it.
 *   version    (RO) - MCU firmware version "%x.%x.%x.%x.%x" (read at 0xD20C).
 *                     /etc/init.d/S23hdmi compares this to decide whether to
 *                     (re)flash the chip; with no node the compare is empty so
 *                     it reflashes on every boot (and that collided with the
 *                     driver's i2c poll, corrupting the firmware flash).
 *   reset      (WO) - pulse the chip reset (re-boot MCU / re-latch a new EDID);
 *                     S23hdmi writes it after loading EDID.
 */
static ssize_t resolution_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct lt6911c_state *lt6911c = to_state(sd);
	const struct v4l2_bt_timings *bt = &lt6911c->timings.bt;
	u64 total = (u64)V4L2_DV_BT_FRAME_WIDTH(bt) * V4L2_DV_BT_FRAME_HEIGHT(bt);
	u32 fps;

	/* The live detected timings, not the last format userspace set. */
	if (lt6911c->nosignal || !bt->width || !total)
		return sprintf(buf, "no signal\n");
	/* GL's ustreamer parses "%dx%d@%d" */
	fps = (u32)div64_u64(bt->pixelclock + total / 2, total);
	return sprintf(buf, "%ux%u@%u\n", bt->width, bt->height, fps);
}
static DEVICE_ATTR_RO(resolution);

/*
 * input_format (RO) - what the source says it is sending, for example
 * "RGB default VIC 16" or "YCbCr444 BT.709 limited VIC 0": the encoding, the
 * quantization range and the CTA-861 mode (0 for others). "default" leaves
 * the range to the mode: limited for CTA-861 modes except 640x480, else full.
 * While streaming, this is what the source sent at the last timing read.
 */
static ssize_t input_format_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	static const char * const encodings[] = {
		"RGB", "YCbCr422", "YCbCr444", "YCbCr420"
	};
	static const char * const matrices[] = {
		"default", "BT.601", "BT.709", "extended"
	};
	static const char * const rgb_ranges[] = {
		"default", "limited", "full", "reserved"
	};
	static const char * const ycc_ranges[] = {
		"limited", "full", "reserved", "reserved"
	};
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct lt6911c_state *lt6911c = to_state(sd);
	u8 avi[sizeof(lt6911c->avi)];
	u8 encoding;

	lt6911c_refresh(lt6911c);
	if (lt6911c->nosignal)
		return sysfs_emit(buf, "no signal\n");

	mutex_lock(&lt6911c->i2c_en_lock);
	memcpy(avi, lt6911c->avi, sizeof(avi));
	mutex_unlock(&lt6911c->i2c_en_lock);

	if (avi[0] == 0xff)
		return -EIO;

	encoding = (avi[0] >> 5) & 3;
	if (!encoding)
		return sysfs_emit(buf, "RGB %s VIC %u\n",
				  rgb_ranges[(avi[2] >> 2) & 3], avi[3]);

	return sysfs_emit(buf, "%s %s %s VIC %u\n", encodings[encoding],
			  matrices[avi[1] >> 6], ycc_ranges[avi[4] >> 6],
			  avi[3]);
}
static DEVICE_ATTR_RO(input_format);

static ssize_t version_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct lt6911c_state *lt6911c = to_state(sd);
	u8 v[5];
	int i;

	mutex_lock(&lt6911c->i2c_en_lock);
	i2c_wr8(sd, I2C_EN_REG, I2C_ENABLE);
	for (i = 0; i < 5; i++)
		v[i] = i2c_rd8(sd, 0xD20C + i);
	i2c_wr8(sd, I2C_EN_REG, I2C_DISABLE);
	mutex_unlock(&lt6911c->i2c_en_lock);

	return sprintf(buf, "%x.%x.%x.%x.%x\n", v[0], v[1], v[2], v[3], v[4]);
}
static DEVICE_ATTR_RO(version);

/*
 * audio_sampling_rate (RO) - the HDMI audio rate in Hz, 0 without a signal.
 * GL's janus plugin reads it to set up the HDMI audio capture. The bridge
 * sends I2S at 48 kHz, as GL's driver reports.
 */
static ssize_t audio_sampling_rate_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	return sprintf(buf, "%d\n",
		       get_audio_sampling_rate(dev_get_drvdata(dev)));
}
static DEVICE_ATTR_RO(audio_sampling_rate);

static ssize_t reset_store(struct device *dev, struct device_attribute *attr,
		const char *buf, size_t count)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct lt6911c_state *lt6911c = to_state(sd);

	int val, ret;

	if (kstrtoint(buf, 0, &val))
		return -EINVAL;
	if (val != 1)
		return count;

	lt6911c_pause_detection(lt6911c);
	mutex_lock(&lt6911c->confctl_mutex);
	ret = lt6911c_reset(lt6911c);
	mutex_unlock(&lt6911c->confctl_mutex);

	lt6911c_resume_detection(lt6911c);
	return ret ? ret : count;
}
static DEVICE_ATTR_WO(reset);

static struct attribute *lt6911c_attrs[] = {
	&dev_attr_resolution.attr,
	&dev_attr_input_format.attr,
	&dev_attr_version.attr,
	&dev_attr_reset.attr,
	&dev_attr_audio_sampling_rate.attr,
	NULL,
};
static const struct attribute_group lt6911c_attr_group = {
	.attrs = lt6911c_attrs,
};

/*
 * Stop everything that can (re)queue the detection works, then wait for
 * them: the devm IRQs outlive remove() and the probe error path, so a late
 * interrupt would otherwise queue work on freed state.
 */
static void lt6911c_stop_events(struct lt6911c_state *lt6911c)
{
	if (lt6911c->res_irq_requested)
		disable_irq(lt6911c->res_irq);
	if (lt6911c->plugin_irq_requested)
		disable_irq(lt6911c->plugin_irq);
	if (lt6911c->poll_mode) {
		timer_delete_sync(&lt6911c->timer);
		cancel_work_sync(&lt6911c->work_i2c_poll);
	}
	cancel_delayed_work_sync(&lt6911c->delayed_work_enable_hotplug);
	cancel_delayed_work_sync(&lt6911c->delayed_work_res_change);
	cancel_work_sync(&lt6911c->work_unstick);
	/* the reset ends by queueing another read */
	cancel_delayed_work_sync(&lt6911c->delayed_work_res_change);
}

static int lt6911c_probe(struct i2c_client *client)
{
	struct lt6911c_state *lt6911c;
	struct v4l2_subdev *sd;
	struct device *dev = &client->dev;
	char facing[2];
	int err;

	dev_info(dev, "driver version: %02x.%02x.%02x",
		DRIVER_VERSION >> 16,
		(DRIVER_VERSION & 0xff00) >> 8,
		DRIVER_VERSION & 0x00ff);

	lt6911c = devm_kzalloc(dev, sizeof(struct lt6911c_state), GFP_KERNEL);
	if (!lt6911c)
		return -ENOMEM;

	sd = &lt6911c->sd;
	lt6911c->i2c_client = client;
	lt6911c->cur_mode = &supported_modes[0];
	lt6911c->mbus_fmt_code = MEDIA_BUS_FMT_UYVY8_2X8;

	err = lt6911c_probe_of(lt6911c);
	if (err) {
		v4l2_err(sd, "lt6911c_parse_of failed! err:%d\n", err);
		return err;
	}

	err = lt6911c_check_chip_id(lt6911c);
	if (err < 0)
		return err;

	err = lt6911c_reset(lt6911c);
	if (err)
		return err;

	mutex_init(&lt6911c->confctl_mutex);
	mutex_init(&lt6911c->i2c_en_lock);
	err = lt6911c_init_v4l2_ctrls(lt6911c);
	if (err)
		goto err_free_hdl;

	client->flags |= I2C_CLIENT_SCCB;
#ifdef CONFIG_VIDEO_V4L2_SUBDEV_API
	v4l2_i2c_subdev_init(sd, client, &lt6911c_ops);
	sd->flags |= V4L2_SUBDEV_FL_HAS_DEVNODE | V4L2_SUBDEV_FL_HAS_EVENTS;
#endif

#if defined(CONFIG_MEDIA_CONTROLLER)
	lt6911c->pad.flags = MEDIA_PAD_FL_SOURCE;
	sd->entity.function = MEDIA_ENT_F_CAM_SENSOR;
	err = media_entity_pads_init(&sd->entity, 1, &lt6911c->pad);
	if (err < 0) {
		v4l2_err(sd, "media entity init failed! err:%d\n", err);
		goto err_free_hdl;
	}
#endif
	memset(facing, 0, sizeof(facing));
	if (strcmp(lt6911c->module_facing, "back") == 0)
		facing[0] = 'b';
	else
		facing[0] = 'f';

	snprintf(sd->name, sizeof(sd->name), "m%02d_%s_%s %s",
		 lt6911c->module_index, facing,
		 LT6911C_NAME, dev_name(sd->dev));
	err = v4l2_async_register_subdev_sensor(sd);
	if (err < 0) {
		v4l2_err(sd, "v4l2 register subdev failed! err:%d\n", err);
		goto err_clean_entity;
	}

	/* Before the attributes exist: writing "reset" cancels the works. */
	INIT_DELAYED_WORK(&lt6911c->delayed_work_enable_hotplug,
			lt6911c_delayed_work_enable_hotplug);
	INIT_DELAYED_WORK(&lt6911c->delayed_work_res_change,
			lt6911c_delayed_work_res_change);
	INIT_WORK(&lt6911c->work_unstick, lt6911c_work_unstick);

	err = device_add_group(&client->dev, &lt6911c_attr_group);
	if (err)
		v4l2_warn(sd, "add sysfs (resolution/version/reset) failed: %d\n",
				err);
	lt6911c->attrs_added = !err;

	/*
	 * Prefer an interrupt: polling halts the bridge's MCU over I2C every
	 * POLL_INTERVAL_MS to read the timing registers, which truncates the
	 * MIPI frame in flight (rkcif "size err", capture stalls).
	 */
	lt6911c->res_irq = lt6911c->i2c_client->irq;
	if (!lt6911c->res_irq && lt6911c->res_change_gpio) {
		int irq = gpiod_to_irq(lt6911c->res_change_gpio);

		if (irq > 0)
			lt6911c->res_irq = irq;
		else
			dev_warn(dev, "resolution gpio has no irq (%d), polling\n", irq);
	}

	if (lt6911c->res_irq) {
		v4l2_dbg(1, debug, sd, "cfg lt6911c irq!\n");
		err = devm_request_threaded_irq(dev,
				lt6911c->res_irq,
				NULL, lt6911c_res_change_irq_handler,
				IRQF_TRIGGER_RISING | IRQF_ONESHOT,
				"lt6911c", lt6911c);
		if (err) {
			v4l2_err(sd, "request irq failed! err:%d\n", err);
			goto err_work_queues;
		}
		lt6911c->res_irq_requested = true;
		/* Nothing will fire until the format changes: detect it now. */
		schedule_delayed_work(&lt6911c->delayed_work_res_change,
				      LT6911C_EDGE_DELAY);
	} else {
		v4l2_dbg(1, debug, sd, "no irq, cfg poll!\n");
		lt6911c->poll_mode = true;
		INIT_WORK(&lt6911c->work_i2c_poll, lt6911c_work_i2c_poll);
		timer_setup(&lt6911c->timer, lt6911c_irq_poll_timer, 0);
		lt6911c->timer.expires = jiffies +
				       msecs_to_jiffies(POLL_INTERVAL_MS);
		add_timer(&lt6911c->timer);
	}

	if (lt6911c->plugin_det_gpio) {
		lt6911c->plugin_irq = gpiod_to_irq(lt6911c->plugin_det_gpio);
		if (lt6911c->plugin_irq < 0) {
			dev_err(dev, "failed to get plugin det irq, maybe no use\n");
		} else {
			err = devm_request_threaded_irq(dev, lt6911c->plugin_irq,
					NULL, plugin_detect_irq_handler,
					IRQF_TRIGGER_FALLING | IRQF_TRIGGER_RISING |
					IRQF_ONESHOT, "lt6911c", lt6911c);
			if (err)
				dev_err(dev, "failed to register plugin det irq (%d), maybe no use\n",
					err);
			else
				lt6911c->plugin_irq_requested = true;
		}
	}

	err = v4l2_ctrl_handler_setup(sd->ctrl_handler);
	if (err) {
		v4l2_err(sd, "v4l2 ctrl handler setup failed! err:%d\n", err);
		goto err_work_queues;
	}

	lt6911c_config_hpd(sd);
	v4l2_info(sd, "%s found @ 0x%x (%s)\n", client->name,
			client->addr << 1, client->adapter->name);

	return 0;

err_work_queues:
	if (lt6911c->attrs_added)
		device_remove_group(&client->dev, &lt6911c_attr_group);
	lt6911c_stop_events(lt6911c);
	v4l2_async_unregister_subdev(sd);
	cancel_delayed_work_sync(&lt6911c->delayed_work_res_change);
err_clean_entity:
#if defined(CONFIG_MEDIA_CONTROLLER)
	media_entity_cleanup(&sd->entity);
#endif
err_free_hdl:
	v4l2_ctrl_handler_free(&lt6911c->hdl);
	mutex_destroy(&lt6911c->confctl_mutex);
	mutex_destroy(&lt6911c->i2c_en_lock);
	return err;
}

static void lt6911c_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct lt6911c_state *lt6911c = to_state(sd);

	/*
	 * Remove the "reset" attribute, which can queue the detection work,
	 * then stop the work before unregistering the subdev: a detection in
	 * flight ends with an event on the subdev's device node. A query of
	 * the timings can still queue a read until the subdev is
	 * unregistered, so cancel that once more afterwards.
	 */
	if (lt6911c->attrs_added)
		device_remove_group(&client->dev, &lt6911c_attr_group);
	lt6911c_stop_events(lt6911c);
	v4l2_async_unregister_subdev(sd);
	cancel_delayed_work_sync(&lt6911c->delayed_work_res_change);
	cancel_work_sync(&lt6911c->work_unstick);
	cancel_delayed_work_sync(&lt6911c->delayed_work_res_change);
	v4l2_device_unregister_subdev(sd);
#if defined(CONFIG_MEDIA_CONTROLLER)
	media_entity_cleanup(&sd->entity);
#endif
	v4l2_ctrl_handler_free(&lt6911c->hdl);
	mutex_destroy(&lt6911c->confctl_mutex);
	mutex_destroy(&lt6911c->i2c_en_lock);
}

#if IS_ENABLED(CONFIG_OF)
static const struct of_device_id lt6911c_of_match[] = {
	{ .compatible = "lontium,lt6911c" },
	{ .compatible = "lontium, lt6911" },	/* GL stock DT (rm1/rm1pe) */
	{},
};
MODULE_DEVICE_TABLE(of, lt6911c_of_match);
#endif

static struct i2c_driver lt6911c_driver = {
	.driver = {
		.name = LT6911C_NAME,
		.of_match_table = of_match_ptr(lt6911c_of_match),
	},
	.probe = lt6911c_probe,
	.remove = lt6911c_remove,
};

static int __init lt6911c_driver_init(void)
{
	return i2c_add_driver(&lt6911c_driver);
}

static void __exit lt6911c_driver_exit(void)
{
	i2c_del_driver(&lt6911c_driver);
}

device_initcall_sync(lt6911c_driver_init);
module_exit(lt6911c_driver_exit);

MODULE_DESCRIPTION("Lontium lt6911c HDMI to CSI-2 bridge driver");
MODULE_AUTHOR("Jianwei Fan <jianwei.fan@rock-chips.com>");
MODULE_LICENSE("GPL");
