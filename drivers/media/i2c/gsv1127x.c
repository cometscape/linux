// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright 2025 GL ©Technologies (HK) Ltd.
 *
 * GScoolink gsv1127x HDMI to CSI-2 bridge driver.
 *
 * Author: Michael <zixin.li@gl-inet.com>
 *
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
#include "gsv1127x.h"

#define DRIVER_VERSION			KERNEL_VERSION(0, 0x01, 0x03)
#define GET_BIT(val, bit)       (((val) >> (bit)) & 0x01)

static int debug;
module_param(debug, int, 0644);
MODULE_PARM_DESC(debug, "debug level (0-3)");

#define I2C_MAX_XFER_SIZE	128
#define POLL_INTERVAL_MS	1000

#define GSV1127X_LINK_FREQ	600000000
#define GSV1127X_PIXEL_RATE	400000000

#define MIPI_FREQ_4K        GSV1127X_LINK_FREQ // 360000000
#define MIPI_FREQ_584		584000000//360000000
#define MIPI_FREQ_610		610000000//360000000
#define PIXEL_RATE_WITH_4K  (MIPI_FREQ_4K * 2 / 8 * 4)

#ifdef GSV1127X_OUT_RGB
#define GSV1127X_MEDIA_BUS_FMT		MEDIA_BUS_FMT_BGR888_1X24
#else
#define GSV1127X_MEDIA_BUS_FMT		MEDIA_BUS_FMT_UYVY8_2X8
#endif

static const s64 link_freq_menu_items[] = {
    MIPI_FREQ_4K,
	MIPI_FREQ_584,
	MIPI_FREQ_610
};

struct gsv1127x_state {
	struct v4l2_mbus_config_mipi_csi2 bus;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct v4l2_ctrl_handler hdl;
	struct i2c_client *i2c_client;
	struct mutex confctl_mutex;
	struct v4l2_ctrl *detect_tx_5v_ctrl;
	struct v4l2_ctrl *audio_sampling_rate_ctrl;
	struct v4l2_ctrl *audio_present_ctrl;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *pixel_rate;
	struct delayed_work delayed_work_enable_hotplug;
	struct delayed_work delayed_work_res_change;
	struct v4l2_dv_timings timings;
	struct clk *xvclk;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *plugin_det_gpio;
	struct gpio_desc *power_gpio;
    struct gpio_desc *vcc1v2_gpio;
	struct work_struct work_i2c_poll;
	struct timer_list timer;
	const char *module_facing;
	const char *module_name;
	const char *len_name;
	const struct gsv1127x_mode *cur_mode;
    bool has_init_exp;
    bool streaming;
	bool nosignal;
	bool enable_hdcp;
	bool is_audio_present;
	int plugin_irq;
	u32 mbus_fmt_code;
	u8 csi_lanes_in_use;
	u32 module_index;
	u32 audio_sampling_rate;
    u8 firmware_version[2]; /* 存储固件版本号*/
	u8 edid[256];		/* cached source-facing EDID (last written) */
};

static const struct v4l2_dv_timings_cap gsv1127x_timings_cap = {
	.type = V4L2_DV_BT_656_1120,
	.reserved = { 0 },
	V4L2_INIT_BT_TIMINGS(1, 10000, 1, 10000, 0, 400000000,
			V4L2_DV_BT_STD_CEA861 | V4L2_DV_BT_STD_DMT |
			V4L2_DV_BT_STD_GTF | V4L2_DV_BT_STD_CVT,
			V4L2_DV_BT_CAP_PROGRESSIVE | V4L2_DV_BT_CAP_INTERLACED |
			V4L2_DV_BT_CAP_REDUCED_BLANKING |
			V4L2_DV_BT_CAP_CUSTOM)
};

struct gsv1127x_mode {
	u32 width;
	u32 height;
	struct v4l2_fract max_fps;
	u32 hts_def;
	u32 vts_def;
	u32 exp_def;
};

static const struct gsv1127x_mode supported_modes[] = {
	{
		.width = 3840,
		.height = 2160,
		.max_fps = {
			.numerator = 10000,
			.denominator = 300000,
		},
		.hts_def = 4400,
		.vts_def = 2250,
	}, {
		.width = 1920,
		.height = 1080,
		.max_fps = {
			.numerator = 10000,
			.denominator = 600000,
		},
		.hts_def = 2200,
		.vts_def = 1125,
	}, {
		.width = 1280,
		.height = 720,
		.max_fps = {
			.numerator = 10000,
			.denominator = 600000,
		},
		.hts_def = 1650,
		.vts_def = 750,
	}, {
		.width = 720,
		.height = 576,
		.max_fps = {
			.numerator = 10000,
			.denominator = 500000,
		},
		.hts_def = 864,
		.vts_def = 625,
	}, {
		.width = 720,
		.height = 480,
		.max_fps = {
			.numerator = 10000,
			.denominator = 600000,
		},
		.hts_def = 858,
		.vts_def = 525,
	},
};

static void gsv1127x_format_change(struct v4l2_subdev *sd);
static int gsv1127x_s_ctrl_detect_tx_5v(struct v4l2_subdev *sd);
static int gsv1127x_s_dv_timings(struct v4l2_subdev *sd, unsigned int pad,
				struct v4l2_dv_timings *timings);

static inline struct gsv1127x_state *to_state(struct v4l2_subdev *sd)
{
	return container_of(sd, struct gsv1127x_state, sd);
}

static void i2c_rd(struct v4l2_subdev *sd, u16 reg, u8 *values, u32 n)
{
	struct gsv1127x_state *gsv1127x = to_state(sd);
	struct i2c_client *client = gsv1127x->i2c_client;
    struct i2c_adapter *adapt = client->adapter;
	int err;
	u8 buf[2] = { GSV1127X_MAILBOX_PAGE, reg };
	struct i2c_msg msgs[2];

	msgs[0].addr = client->addr;
	msgs[0].flags = 0; // Write
	msgs[0].len = 2;
	msgs[0].buf = buf;

	msgs[1].addr = client->addr;
	msgs[1].flags = I2C_M_RD;
	msgs[1].len = n;
	msgs[1].buf = values;

	err = i2c_transfer(adapt, msgs, ARRAY_SIZE(msgs));
	if (err != ARRAY_SIZE(msgs)) {
		v4l2_err(sd, "%s: reading register 0x%x from 0x%x failed %d\n",
				__func__, reg, client->addr, err);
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
	struct gsv1127x_state *gsv1127x = to_state(sd);
	struct i2c_client *client = gsv1127x->i2c_client;
	int err, i;
	struct i2c_msg msgs[1];
	// u8 data[I2C_MAX_XFER_SIZE];
	u8 buf[I2C_MAX_XFER_SIZE] = { GSV1127X_MAILBOX_PAGE, reg };

	if ((2 + n) > I2C_MAX_XFER_SIZE) {
		n = I2C_MAX_XFER_SIZE - 1;
		v4l2_warn(sd, "i2c wr reg=%04x: len=%d is too big!\n",
			  reg, 1 + n);
	}

	msgs[0].addr = client->addr;
	msgs[0].flags = 0;
	msgs[0].len = 2 + n;
	msgs[0].buf = buf;

	for (i = 0; i < n; i++)
		buf[i + 2] = values[i];

    dev_info(&client->dev, "I2C write 0x%02x 0x%02x = 0x%02x",buf[0], buf[1], values[0]);
    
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
				reg, values[1]);
		break;
	case 2:
		v4l2_info(sd, "I2C write 0x%04x = 0x%02x%02x\n",
				reg, values[2], values[1]);
		break;
	case 4:
		v4l2_info(sd, "I2C write 0x%04x = 0x%02x%02x%02x%02x\n",
				reg, values[4], values[3], values[2], values[1]);
		break;
	default:
		v4l2_info(sd, "I2C write %d bytes from address 0x%04x\n",
				n, reg);
	}
}

static u8 i2c_rd8(struct v4l2_subdev *sd, u16 reg)
{
	u32 val;

	i2c_rd(sd, reg, (u8 __force *)&val, 1);
	return val;
}

static void i2c_wr8(struct v4l2_subdev *sd, u16 reg, u8 val)
{
	i2c_wr(sd, reg, &val, 1);
}

/*
 * Generic default EDID presented to the HDMI *source*.
 *
 * The GSV1127X has no persistent EDID: a source sees nothing to read until one
 * is loaded, so the driver programs this at probe (GL's stock firmware instead
 * loads one from userspace every boot with its out-of-tree gsv1127x_upgrade
 * tool; our userland ships no such tool). Independently generated from the
 * VESA E-EDID spec by drivers/media/i2c/lt86102sxe/gen_default_edid.py (shared
 * with the lt86102sxe driver, whose source-facing EDID is identical) so it
 * carries no third-party blob or trademark: manufacturer "LNX", monitor name
 * "KVM", preferred 1080p60 with 1080p50 + 720p60 fallbacks, HDMI VSDB + basic
 * LPCM audio.
 */
static const u8 comet_default_edid[256] = {
	0x00, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x00, 0x31, 0xd8, 0x01, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x24, 0x01, 0x03, 0x80, 0x00, 0x00, 0x78,
	0x02, 0xee, 0x91, 0xa3, 0x54, 0x4c, 0x99, 0x26, 0x0f, 0x50, 0x54, 0x21,
	0x08, 0x00, 0xd1, 0xc0, 0x81, 0xc0, 0x81, 0x80, 0x95, 0x00, 0x01, 0x01,
	0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x02, 0x3a, 0x80, 0x18, 0x71, 0x38,
	0x2d, 0x40, 0x58, 0x2c, 0x45, 0x00, 0x08, 0x22, 0x21, 0x00, 0x00, 0x1e,
	0x02, 0x3a, 0x80, 0xd0, 0x72, 0x38, 0x2d, 0x40, 0x10, 0x2c, 0x45, 0x80,
	0x08, 0x22, 0x21, 0x00, 0x00, 0x1e, 0x00, 0x00, 0x00, 0xfd, 0x00, 0x18,
	0x4b, 0x0f, 0x51, 0x12, 0x00, 0x0a, 0x20, 0x20, 0x20, 0x20, 0x20, 0x20,
	0x00, 0x00, 0x00, 0xfc, 0x00, 0x4b, 0x56, 0x4d, 0x0a, 0x20, 0x20, 0x20,
	0x20, 0x20, 0x20, 0x20, 0x20, 0x20, 0x01, 0x33, 0x02, 0x03, 0x16, 0x41,
	0x44, 0x90, 0x1f, 0x04, 0x03, 0x23, 0x09, 0x07, 0x07, 0x65, 0x03, 0x0c,
	0x00, 0x10, 0x00, 0xe2, 0x00, 0x40, 0x01, 0x1d, 0x00, 0x72, 0x51, 0xd0,
	0x1e, 0x20, 0x6e, 0x28, 0x55, 0x00, 0x08, 0x22, 0x21, 0x00, 0x00, 0x1e,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x87,
};

/*
 * EDID programming for the source-facing (HDMI-RX) port. Sequence reverse-
 * engineered from the stock gsv1127x_upgrade -e tool (i2c trace, all to the
 * chip address; reg 0xFF = page select): identify on page 0x3c, then per
 * 64-byte block write a load-command (0x90+n) to page 0x19, push 64 bytes to
 * the EDID-RAM page 0x40, and poll page 0x19 until it reads GSV_EDID_ACK;
 * finish with 0x98/0x01/0x00, which commits the EDID and pulses HPD so the
 * source re-reads it. Block 0 is bracketed by 0x90 (enter / commit); blocks
 * 1..3 are data-then-commit. This mirrors the tool's byte sequence exactly.
 */
#define GSV_PAGE_CHIPID		0x3c
#define GSV_EDID_CMD		0x19
#define GSV_EDID_RAM		0x40
#define GSV_EDID_ACK		0x02
#define GSV_EDID_FINALIZE	0x98

static int gsv1127x_edid_wait_ack(struct v4l2_subdev *sd)
{
	int i;

	/* stock polls a handful of times; the busy value echoes the command */
	for (i = 0; i < 50; i++) {
		if (i2c_rd8(sd, GSV_EDID_CMD) == GSV_EDID_ACK)
			return 0;
		usleep_range(2000, 3000);
	}
	v4l2_warn(sd, "EDID block load did not ack\n");
	return -ETIMEDOUT;
}

static void gsv1127x_write_edid(struct v4l2_subdev *sd, const u8 *edid)
{
	int n;

	/* identify (matches the stock tool's opening transaction) */
	i2c_rd8(sd, GSV_PAGE_CHIPID);

	/* block 0: 0x90 enters EDID-write mode, data, 0x90 commits block 0 */
	i2c_wr8(sd, GSV_EDID_CMD, 0x90);
	i2c_wr(sd, GSV_EDID_RAM, (u8 *)&edid[0], 64);
	i2c_wr8(sd, GSV_EDID_CMD, 0x90);
	gsv1127x_edid_wait_ack(sd);

	/* blocks 1..3: data then commit (0x91/0x92/0x93) */
	for (n = 1; n < 4; n++) {
		i2c_wr(sd, GSV_EDID_RAM, (u8 *)&edid[n * 64], 64);
		i2c_wr8(sd, GSV_EDID_CMD, 0x90 + n);
		gsv1127x_edid_wait_ack(sd);
	}

	/*
	 * Commit + HPD pulse so the source re-reads the new EDID. The chip's
	 * firmware polls this register: a command that is overwritten before
	 * it was seen is lost, and the chip then keeps its loop-out and its
	 * CSI output switched off until it is reset.
	 */
	i2c_wr8(sd, GSV_EDID_CMD, GSV_EDID_FINALIZE);
	msleep(50);
	i2c_wr8(sd, GSV_EDID_CMD, 0x01);
	msleep(100);
	i2c_wr8(sd, GSV_EDID_CMD, 0x00);
}

static void gsv1127x_program_default_edid(struct gsv1127x_state *gsv1127x)
{
	memcpy(gsv1127x->edid, comet_default_edid, sizeof(gsv1127x->edid));
	gsv1127x_write_edid(&gsv1127x->sd, gsv1127x->edid);
}

static ssize_t set_conversion_gain_status(struct device *dev,
	struct device_attribute *attr,
	const char *buf,
	size_t count)
{
	struct i2c_client *client = to_i2c_client(dev);
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	// struct lt6911c *lt6911c = to_lt6911c(sd);
	// int status = 0;
	// int ret = 0;

	// ret = kstrtoint(buf, 0, &status);
	// if (!ret && status >= 0 && status < 2)
	// 	lt6911c_set_conversion_gain(lt6911c, &status);
	// else
	// 	dev_err(dev, "input 0 for LCG, 1 for HCG, cur %d\n", status);
	return count;
}

static ssize_t show_resolution_info(struct device *dev,
    struct device_attribute *attr,
    char *buf)
{
	struct i2c_client *client = to_i2c_client(dev);
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
    struct gsv1127x_state *gsv1127x = to_state(sd);

	if (gsv1127x->nosignal)
		return sprintf(buf, "no signal\n");
	else
		return sprintf(buf, "%dx%d@%d\n", gsv1127x->timings.bt.width, gsv1127x->timings.bt.height, gsv1127x->timings.bt.reserved[0]);
}

// 实测无用
static ssize_t show_audio_present(struct device *dev,
    struct device_attribute *attr,
    char *buf)
{
	struct i2c_client *client = to_i2c_client(dev);
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	// struct lt6911c *lt6911c = to_lt6911c(sd);
	// if (lt6911c->audio.audio_present)
	// 	return sprintf(buf, "1\n");
	// else
		return sprintf(buf, "0\n");
}

// 实测无用
static ssize_t show_audio_mute(struct device *dev,
    struct device_attribute *attr,
    char *buf)
{
	struct i2c_client *client = to_i2c_client(dev);
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	// struct lt6911c *lt6911c = to_lt6911c(sd);
	// if (lt6911c->audio.audio_mute_status)
	// 	return sprintf(buf, "1\n");
	// else
		return sprintf(buf, "0\n");
}

static ssize_t show_audio_sampling_rate(struct device *dev,
    struct device_attribute *attr,
    char *buf)
{
	struct i2c_client *client = to_i2c_client(dev);
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
    struct gsv1127x_state *gsv1127x = to_state(sd);

    mutex_lock(&gsv1127x->confctl_mutex);
    gsv1127x->audio_sampling_rate = i2c_rd8(sd, AUDIO_SAMPLE_RATE); // 读取音频采样率寄存器，触发更新
    mutex_unlock(&gsv1127x->confctl_mutex);
    return sprintf(buf, "%d\n", gsv1127x->audio_sampling_rate*1000);
}

static ssize_t show_hdmi_state(struct device *dev,
    struct device_attribute *attr,
    char *buf)
{
    struct i2c_client *client = to_i2c_client(dev);
    struct v4l2_subdev *sd = i2c_get_clientdata(client);
    struct gsv1127x_state *gsv1127x = to_state(sd);
    int value;

    value = gpiod_get_value(gsv1127x->plugin_det_gpio);
    return sprintf(buf, "%s\n", value ? HDMI_STATE_DISCONNECTED : HDMI_STATE_CONNECTED);
}

/*
 * What the source says it is sending, for example "RGB default VIC 16" or
 * "YCbCr444 VIC 16": the encoding, for RGB the quantization range, and the
 * CTA-861 mode (0 for others). "default" leaves the range to the mode:
 * limited for CTA-861 modes except 640x480, else full.
 */
static ssize_t input_format_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	static const char * const encodings[] = {
		"RGB", "YCbCr422", "YCbCr444", "YCbCr420"
	};
	static const char * const ranges[] = {
		"default", "limited", "full", "reserved"
	};
	struct v4l2_subdev *sd = i2c_get_clientdata(to_i2c_client(dev));
	struct gsv1127x_state *gsv1127x = to_state(sd);
	u8 encoding, range, vic;

	if (gsv1127x->nosignal)
		return sysfs_emit(buf, "no signal\n");

	mutex_lock(&gsv1127x->confctl_mutex);
	encoding = (i2c_rd8(sd, RX_COLOR_FORMAT) >> 3) & 3;
	range = i2c_rd8(sd, RX_COLORIMETRY) >> 6;
	vic = i2c_rd8(sd, RX_VIC);
	mutex_unlock(&gsv1127x->confctl_mutex);

	if (encoding)
		return sysfs_emit(buf, "%s VIC %u\n", encodings[encoding], vic);

	return sysfs_emit(buf, "RGB %s VIC %u\n", ranges[range], vic);
}

static ssize_t show_hdmi_out(struct device *dev,
    struct device_attribute *attr,
    char *buf)
{
    struct i2c_client *client = to_i2c_client(dev);
    struct v4l2_subdev *sd = i2c_get_clientdata(client);
    struct gsv1127x_state *gsv1127x = to_state(sd);
    int value;

    mutex_lock(&gsv1127x->confctl_mutex);
    value = i2c_rd8(sd, HDMI_TX_HPD_STATUS);
    mutex_unlock(&gsv1127x->confctl_mutex);
    return sprintf(buf, "%s\n", value ? HDMI_STATE_CONNECTED : HDMI_STATE_DISCONNECTED);
}

static int gsv1127x_reset(struct gsv1127x_state *gsv1127x)
{
    if (!IS_ERR(gsv1127x->reset_gpio)) {
        gpiod_set_value_cansleep(gsv1127x->reset_gpio, 1);
        usleep_range(500000, 600000);
        gpiod_set_value_cansleep(gsv1127x->reset_gpio, 0);
        usleep_range(50000, 60000);
    }
    return 0;
}

static ssize_t set_reset_status(struct device *dev,
	struct device_attribute *attr,
	const char *buf,
	size_t count)
{
	struct i2c_client *client = to_i2c_client(dev);
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
    struct gsv1127x_state *gsv1127x = to_state(sd);
	int status = 0;
	int ret = 0;

	ret = kstrtoint(buf, 0, &status);
	if (!ret && status == 1)
	{
        gsv1127x_reset(gsv1127x);
    }
	return count;
}

static ssize_t show_firmware_version(struct device *dev,
    struct device_attribute *attr,
    char *buf)
{
    struct i2c_client *client = to_i2c_client(dev);
    struct v4l2_subdev *sd = i2c_get_clientdata(client);
    struct gsv1127x_state *gsv1127x = to_state(sd);

    return sprintf(buf, "%x.%x\n", gsv1127x->firmware_version[0], gsv1127x->firmware_version[1]);
}

static ssize_t poll_interval_enable_show(struct device *dev,
    struct device_attribute *attr,
    char *buf)
{
    struct i2c_client *client = to_i2c_client(dev);
    struct v4l2_subdev *sd = i2c_get_clientdata(client);
    struct gsv1127x_state *gsv1127x = to_state(sd);

    // 返回定时器当前是否激活（1=开启，0=关闭）
    int is_active = timer_pending(&gsv1127x->timer); // 检查定时器是否在等待队列中
    return sysfs_emit(buf, "%d\n", is_active); // 安全地输出到缓冲区
}

static ssize_t poll_interval_enable_store(struct device *dev,
	struct device_attribute *attr,
	const char *buf,
	size_t count)
{
	struct i2c_client *client = to_i2c_client(dev);
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
    struct gsv1127x_state *gsv1127x = to_state(sd);
    unsigned int enable = 0;
    int ret = 0;

    ret = kstrtouint(buf, 10, &enable);
    if (ret < 0) {
        dev_err(dev, "Invalid value: must be 0 or 1\n");
        return ret; // 返回错误码
    }

    if (enable != 0 && enable != 1) {
        dev_err(dev, "Invalid value: %u. Must be 0 (disable) or 1 (enable).\n", enable);
        return -EINVAL; // 无效参数错误
    }

    if (enable) {
        /* 用户写入1：启用或重新激活定时器 */
        if (!timer_pending(&gsv1127x->timer)) {
            // 如果定时器未激活，设置到期时间并添加
            gsv1127x->timer.expires = jiffies + msecs_to_jiffies(POLL_INTERVAL_MS);
            add_timer(&gsv1127x->timer);
            dev_info(dev, "Timer enabled, interval: %u ms\n", POLL_INTERVAL_MS);
        } else {
            dev_info(dev, "Timer is already active\n");
        }
    } else {
		i2c_wr8(sd, STREAM_CTL_REG, DISABLE_STREAM);
		gsv1127x->nosignal = true;
        /* 用户写入0：禁用定时器 */
        if (timer_pending(&gsv1127x->timer)) {
            timer_delete(&gsv1127x->timer);
            dev_info(dev, "Timer disabled\n");
        } else {
            dev_info(dev, "Timer is already inactive\n");
        }
    }

	return count;
}

static struct device_attribute attributes[] = {
    __ATTR(cam_s_cg, S_IWUSR, NULL, set_conversion_gain_status),
    __ATTR(resolution, S_IRUGO, show_resolution_info, NULL),
    __ATTR_RO(input_format),
    __ATTR(audio_present, S_IRUGO, show_audio_present, NULL),
    __ATTR(audio_mute, S_IRUGO, show_audio_mute, NULL),
    __ATTR(audio_sampling_rate, S_IRUGO, show_audio_sampling_rate, NULL),
    __ATTR(hdmi_state, S_IRUGO, show_hdmi_state, NULL),
    __ATTR(hdmi_out, S_IRUGO, show_hdmi_out, NULL),
    __ATTR(version, S_IRUGO, show_firmware_version, NULL),
    __ATTR(reset, S_IWUSR, NULL, set_reset_status),
    __ATTR(poll_interval_enable, S_IWUSR | S_IRUGO, poll_interval_enable_show, poll_interval_enable_store),
};

static int add_sysfs_interfaces(struct device *dev)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(attributes); i++)
		if (device_create_file(dev, attributes + i))
			goto undo;
	return 0;
undo:
	for (i--; i >= 0 ; i--)
		device_remove_file(dev, attributes + i);
	dev_err(dev, "%s: failed to create sysfs interface\n", __func__);
	return -ENODEV;
}

static inline bool tx_5v_power_present(struct v4l2_subdev *sd)
{
	bool ret;
	int val, i, cnt;
	struct gsv1127x_state *gsv1127x = to_state(sd);

	/* if not use plugin det gpio */
	if (!gsv1127x->plugin_det_gpio)
		return true;

	cnt = 0;
	for (i = 0; i < 5; i++) {
		val = gpiod_get_value(gsv1127x->plugin_det_gpio);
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
	struct gsv1127x_state *gsv1127x = to_state(sd);

	v4l2_dbg(1, debug, sd, "%s no signal:%d\n", __func__,
			gsv1127x->nosignal);

	return gsv1127x->nosignal;
}

static inline bool audio_present(struct v4l2_subdev *sd)
{
	struct gsv1127x_state *gsv1127x = to_state(sd);

	return gsv1127x->is_audio_present;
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

static bool gsv1127x_rcv_supported_res(struct v4l2_subdev *sd, u32 width,
		u32 height, u32 fps)
{
	// 计算最大公约数
	int gcd = 1;
	int a = width;
	int b = height;
	int temp;
	int ratio_w,ratio_h;
	bool is_16_9,is_16_10,is_3_2,is_4_3,is_5_4,is_special,is_enough;
	bool is_valid_fps;
	
	// 检查长宽是否能被4整除
	// 这个要求是从RK FAE那里得到的,如果无法满足,则VENC无法工作
	// RK FAE原话是16位对齐...但是整除16的分辨率太少了,实测能整除4就可以
	// 视频无论如何还是需要检查下字节对齐,如果不做分辨率匹配,最起码也要检测下是否是字节对齐的
	if (width % 4 != 0 || height % 4 != 0) {
		dev_err(sd->dev, "%s: width and height must be divisible by 4\n",
				__func__);
		return false;
	}

	// 使用辗转相除法计算最大公约数
	while (b != 0) {
		temp = a % b;
		a = b;
		b = temp;
	}
	gcd = a;

	// 计算宽高比
	ratio_w = width / gcd;
	ratio_h = height / gcd;

	is_16_9 = (ratio_w == 16 && ratio_h == 9);
	is_16_10 = (ratio_w == 8 && ratio_h == 5);
	is_3_2 = (ratio_w == 3 && ratio_h == 2);
	is_4_3 = (ratio_w == 4 && ratio_h == 3);
	is_5_4 = (ratio_w == 5 && ratio_h == 4);
	is_special = (width == 1368 && height == 768); //这个分辨率很变态,只能特殊处理
	is_enough = (width > 120 && height > 120);	//分辨率长宽大于100,不进行比例分配了

                            //多一帧不影响
	/*
	 * Accept every rate from 24 to 75 Hz, not only the TV ones: BIOS text
	 * mode is 720x400 at 70 Hz and monitors offer the VESA 75 Hz modes.
	 * The bridge rounds the frame rate (60.317 Hz reads as 61, 75.025 as
	 * 76), so allow one either side.
	 */
	is_valid_fps = fps >= 23 && fps <= 76;

	// 分辨率比例必须是16:9、16:10、4:3、5:4之一,且帧率必须合法
	// if ((is_16_9 || is_16_10 || is_3_2 || is_4_3 || is_5_4 || is_special) && is_valid_fps) {

	// 保留FPS的逻辑 + 要求分辨率长宽大于100
	if (is_enough && is_valid_fps) {
		dev_dbg(sd->dev, "%s: supported resolution %dx%d@%d\n",
				__func__, width, height, fps);
		return true;
	}

	dev_err(sd->dev, "%s: unsupported resolution %dx%d@%d\n",
			__func__, width, height, fps);
	return false;
}

static int gsv1127x_get_detected_timings(struct v4l2_subdev *sd,
				     struct v4l2_dv_timings *timings)
{
	struct gsv1127x_state *gsv1127x = to_state(sd);
	struct v4l2_bt_timings *bt = &timings->bt;
	u32 hact, vact, htotal, vtotal;
	u32 hbp, hs, hfp, vbp, vs, vfp;
	u32 pixel_clock, fps, halt_pix_clk;
	u8 clk_h, clk_m, clk_l, frame_rate;
	u8 vs_h, vs_l, val_h, val_l;

	memset(timings, 0, sizeof(struct v4l2_dv_timings));

	// mdelay(10);
	// clk_h = i2c_rd8(sd, FREQ_METER_H);
	// clk_m = i2c_rd8(sd, FREQ_METER_M);
	// clk_l = i2c_rd8(sd, FREQ_METER_L);
	// halt_pix_clk = (((clk_h & 0xf) << 16) | (clk_m << 8) | clk_l);
	// pixel_clock = halt_pix_clk * 2 * 1000;

	mdelay(10);
	// val_h = i2c_rd8(sd, HTOTAL_H);
	// val_l = i2c_rd8(sd, HTOTAL_L);
	// htotal = ((val_h << 8) | val_l);
	// val_h = i2c_rd8(sd, VTOTAL_H);
	// val_l = i2c_rd8(sd, VTOTAL_L);
	// vtotal = (val_h << 8) | val_l;
	val_h = i2c_rd8(sd, HACT_H);
	val_l = i2c_rd8(sd, HACT_L);
	hact = ((val_h << 8) | val_l);
	val_h = i2c_rd8(sd, VACT_H);
	val_l = i2c_rd8(sd, VACT_L);
	vact = (val_h << 8) | val_l;

    frame_rate = i2c_rd8(sd, RX_FPS);
	val_h = i2c_rd8(sd, HS_H);
	val_l = i2c_rd8(sd, HS_L);
	hs = ((val_h << 8) | val_l);
	val_h = i2c_rd8(sd, VS_H);
	val_l = i2c_rd8(sd, VS_L);
    vs = ((val_h << 8) | val_l);
	val_h = i2c_rd8(sd, HFP_H);
	val_l = i2c_rd8(sd, HFP_L);
	hfp = ((val_h << 8) | val_l);
	val_h = i2c_rd8(sd, VFP_H);
    val_l = i2c_rd8(sd, VFP_L);
    vfp = ((val_h << 8) | val_l);
    val_h = i2c_rd8(sd, HBP_H);
    val_l = i2c_rd8(sd, HBP_L);
    hbp = ((val_h << 8) | val_l);
    val_h = i2c_rd8(sd, VBP_H);
    val_l = i2c_rd8(sd, VBP_L);
    vbp = ((val_h << 8) | val_l);

    if (!gsv1127x_rcv_supported_res(sd, hact, vact, frame_rate)) {
    //   gsv1127x->nosignal = true;
      v4l2_err(sd, "%s: rcv err res, return no signal!\n", __func__);
      return -EINVAL;
	}

	if (!GET_BIT(i2c_rd8(sd, TMDS_CLK_STATUS), BIT_4) && !GET_BIT(i2c_rd8(sd, 0x73), BIT_0)) {
		gsv1127x->nosignal = true;
	} else {
		gsv1127x->nosignal = false;
	}

	// gsv1127x->nosignal = false;
	gsv1127x->is_audio_present = true;
	timings->type = V4L2_DV_BT_656_1120;
	bt->interlaced = V4L2_DV_PROGRESSIVE;
	bt->width = hact;
	bt->height = vact;
	bt->vsync = vs;
	bt->hsync = hs;
	/*
	 * The frequency-meter reads above are disabled in GL's driver, which
	 * left pixel_clock uninitialised: every comparison of timings then
	 * saw a change. Derive it from the measured totals and frame rate.
	 */
	pixel_clock = (hact + hfp + hs + hbp) * (vact + vfp + vs + vbp) * frame_rate;
	bt->pixelclock = pixel_clock;
	bt->hfrontporch = hfp;
	bt->vfrontporch = vfp;
	bt->hbackporch = hbp;
	bt->vbackporch = vbp;
	// fps = fps_calc(bt);
    fps = frame_rate;
    bt->reserved[0] = fps;// 直接把fps放在reserved[0]里,反正计算不了

	// v4l2_info(sd, "act:%dx%d, total:%dx%d, pixclk:%d, fps:%d\n",
	// 		hact, vact, htotal, vtotal, pixel_clock, fps);
	// v4l2_info(sd, "hfp:%d, hs:%d, hbp:%d, vfp:%d, vs:%d, vbp:%d\n",
	// 		bt->hfrontporch, bt->hsync, bt->hbackporch,
	// 		bt->vfrontporch, bt->vsync, bt->vbackporch);
	// v4l2_info(sd, "inerlaced:%d,\n", bt->interlaced);

	return 0;
}

static void gsv1127x_delayed_work_enable_hotplug(struct work_struct *work)
{
	struct delayed_work *dwork = to_delayed_work(work);
	struct gsv1127x_state *gsv1127x = container_of(dwork,
			struct gsv1127x_state, delayed_work_enable_hotplug);
	struct v4l2_subdev *sd = &gsv1127x->sd;

    // gsv1127x = gpiod_get_value(gsv1127x->plugin_det_gpio);
	// v4l2_ctrl_s_ctrl(gsv1127x->detect_tx_5v_ctrl, tx_5v_power_present(sd));
}

static void gsv1127x_delayed_work_res_change(struct work_struct *work)
{
	struct delayed_work *dwork = to_delayed_work(work);
	struct gsv1127x_state *gsv1127x = container_of(dwork,
			struct gsv1127x_state, delayed_work_res_change);
	struct v4l2_subdev *sd = &gsv1127x->sd;

	gsv1127x_format_change(sd);
}

static int gsv1127x_s_ctrl_detect_tx_5v(struct v4l2_subdev *sd)
{
	struct gsv1127x_state *gsv1127x = to_state(sd);

	return v4l2_ctrl_s_ctrl(gsv1127x->detect_tx_5v_ctrl,
			tx_5v_power_present(sd));
}

static int gsv1127x_s_ctrl_audio_sampling_rate(struct v4l2_subdev *sd)
{
	struct gsv1127x_state *gsv1127x = to_state(sd);

	return v4l2_ctrl_s_ctrl(gsv1127x->audio_sampling_rate_ctrl,
			get_audio_sampling_rate(sd));
}

static int gsv1127x_s_ctrl_audio_present(struct v4l2_subdev *sd)
{
	struct gsv1127x_state *gsv1127x = to_state(sd);

	return v4l2_ctrl_s_ctrl(gsv1127x->audio_present_ctrl,
			audio_present(sd));
}

static int gsv1127x_update_controls(struct v4l2_subdev *sd)
{
	int ret = 0;

	ret |= gsv1127x_s_ctrl_detect_tx_5v(sd);
	ret |= gsv1127x_s_ctrl_audio_sampling_rate(sd);
	ret |= gsv1127x_s_ctrl_audio_present(sd);

	return ret;
}

static inline void enable_stream(struct v4l2_subdev *sd, bool enable)
{
    if (enable)
    {
        i2c_wr8(sd, STREAM_CTL_REG, ENABLE_STREAM);
    }
    else
    {
        i2c_wr8(sd, STREAM_CTL_REG, DISABLE_STREAM);
    }
	
    v4l2_dbg(2, debug, sd, "%s: %sable\n",
			__func__, enable ? "en" : "dis");
}

static void gsv1127x_format_change(struct v4l2_subdev *sd)
{
	struct gsv1127x_state *gsv1127x = to_state(sd);
	struct v4l2_dv_timings timings;
	const struct v4l2_event gsv1127x_ev_fmt = {
		.type = V4L2_EVENT_SOURCE_CHANGE,
		.u.src_change.changes = V4L2_EVENT_SRC_CH_RESOLUTION,
	};
    
	bool was_nosignal = gsv1127x->nosignal;
	bool changed = false;

	if (gsv1127x_get_detected_timings(sd, &timings)) {
		/* unsupported or unreadable timings: report no signal */
		gsv1127x->nosignal = true;
		enable_stream(sd, false);

		v4l2_dbg(1, debug, sd, "%s: No signal\n", __func__);
	} else {
		if (!v4l2_match_dv_timings(&gsv1127x->timings, &timings, 0, false)) {
			enable_stream(sd, false);
			/* automatically set timing rather than set by user */
			gsv1127x_s_dv_timings(sd, 0, &timings);
			v4l2_print_dv_timings(sd->name,
					"Format_change: New format: ",
					&timings, false);
			changed = true;
		}
	}

	/*
	 * GL's driver sent SOURCE_CHANGE on every poll, once a second, and a
	 * streamer that follows the source restarts capture on each one: send
	 * it only when the timings or the signal state changed.
	 */
	if (gsv1127x->nosignal != was_nosignal)
		changed = true;
	if (changed && sd->devnode)
		v4l2_subdev_notify_event(sd, &gsv1127x_ev_fmt);
}

static int gsv1127x_isr(struct v4l2_subdev *sd, u32 status, bool *handled)
{
	struct gsv1127x_state *gsv1127x = to_state(sd);

	schedule_delayed_work(&gsv1127x->delayed_work_res_change, HZ / 20);
	*handled = true;

	return 0;
}

static irqreturn_t gsv1127x_res_change_irq_handler(int irq, void *dev_id)
{
	/*
	 * GL's handler returned an uninitialised flag; its ISR call is
	 * disabled and the work it would queue is never set up. No Comet
	 * board wires this interrupt, so the driver polls instead.
	 */
	return IRQ_NONE;
}

static irqreturn_t plugin_detect_irq_handler(int irq, void *dev_id)
{
	struct gsv1127x_state *gsv1127x = dev_id;

    // 取消之前的延时工作（如果有）
    cancel_delayed_work(&gsv1127x->delayed_work_enable_hotplug);
	/* control hpd output level after 500ms */
	schedule_delayed_work(&gsv1127x->delayed_work_enable_hotplug,
			500);

	return IRQ_HANDLED;
}

static void gsv1127x_irq_poll_timer(struct timer_list *t)
{
	struct gsv1127x_state *gsv1127x = timer_container_of(gsv1127x, t, timer);

	schedule_work(&gsv1127x->work_i2c_poll);
	mod_timer(&gsv1127x->timer, jiffies + msecs_to_jiffies(POLL_INTERVAL_MS));
}

static void gsv1127x_work_i2c_poll(struct work_struct *work)
{
	struct gsv1127x_state *gsv1127x = container_of(work,
			struct gsv1127x_state, work_i2c_poll);
	struct v4l2_subdev *sd = &gsv1127x->sd;

    if(!gpiod_get_value(gsv1127x->plugin_det_gpio))
	    gsv1127x_format_change(sd);
}

static int gsv1127x_subscribe_event(struct v4l2_subdev *sd, struct v4l2_fh *fh,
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

static int gsv1127x_g_input_status(struct v4l2_subdev *sd, u32 *status)
{
	*status = 0;
	*status |= no_signal(sd) ? V4L2_IN_ST_NO_SIGNAL : 0;

	v4l2_dbg(1, debug, sd, "%s: status = 0x%x\n", __func__, *status);

	return 0;
}

static int gsv1127x_s_dv_timings(struct v4l2_subdev *sd, unsigned int pad,
				 struct v4l2_dv_timings *timings)
{
	struct gsv1127x_state *gsv1127x = to_state(sd);

	dev_dbg(&gsv1127x->i2c_client->dev, "%s\n", __func__);
	if (!timings)
		return -EINVAL;

	if (debug)
		v4l2_print_dv_timings(sd->name, "s_dv_timings: ",
				timings, false);

	if (v4l2_match_dv_timings(&gsv1127x->timings, timings, 0, false)) {
		v4l2_dbg(1, debug, sd, "%s: no change\n", __func__);
		return 0;
	}

	gsv1127x->timings = *timings;

	// enable_stream(sd, false);

	return 0;
}

static int gsv1127x_g_dv_timings(struct v4l2_subdev *sd, unsigned int pad,
				struct v4l2_dv_timings *timings)
{
	struct gsv1127x_state *gsv1127x = to_state(sd);

	*timings = gsv1127x->timings;

	return 0;
}

static int gsv1127x_enum_dv_timings(struct v4l2_subdev *sd,
				struct v4l2_enum_dv_timings *timings)
{
	if (timings->pad != 0)
		return -EINVAL;

	return v4l2_enum_dv_timings_cap(timings,
			&gsv1127x_timings_cap, NULL, NULL);
}

static int gsv1127x_query_dv_timings(struct v4l2_subdev *sd, unsigned int pad,
				struct v4l2_dv_timings *timings)
{
	struct gsv1127x_state *gsv1127x = to_state(sd);

	/* as tc358743: no signal is -ENOLINK, which streamers wait out */
	if (gsv1127x->nosignal)
		return -ENOLINK;

	*timings = gsv1127x->timings;
	if (debug)
		v4l2_print_dv_timings(sd->name,
				"query_dv_timings: ", timings, false);

	if (!v4l2_valid_dv_timings(timings, &gsv1127x_timings_cap, NULL,
				NULL)) {
		v4l2_dbg(1, debug, sd, "%s: timings out of range\n",
				__func__);

		return -ERANGE;
	}

	return 0;
}

static int gsv1127x_dv_timings_cap(struct v4l2_subdev *sd,
				struct v4l2_dv_timings_cap *cap)
{
	if (cap->pad != 0)
		return -EINVAL;

	*cap = gsv1127x_timings_cap;

	return 0;
}

static int gsv1127x_g_mbus_config(struct v4l2_subdev *sd,
			unsigned int pad, struct v4l2_mbus_config *cfg)
{
	struct gsv1127x_state *gsv1127x = to_state(sd);

	cfg->type = V4L2_MBUS_CSI2_DPHY;
	cfg->bus.mipi_csi2 = gsv1127x->bus;

	return 0;
}

static int __gsv1127x_start_stream(struct gsv1127x_state *gsv1127x)
{
	int ret;

	/* In case these controls are set before streaming */
	ret = __v4l2_ctrl_handler_setup(&gsv1127x->hdl);

	if (ret)
		return ret;
	// if (gsv1127x->has_init_exp) {
	// 	ret = gsv1127x_ioctl(&gsv1127x->sd, PREISP_CMD_SET_HDRAE_EXP, &gsv1127x->init_hdrae_exp);
	// 	if (ret) {
	// 		dev_err(&lt6911c->client->dev,
	// 			"init exp fail in hdr mode\n");
	// 		return ret;
	// 	}
	// }
	return 0;
}

static int __gsv1127x_stop_stream(struct gsv1127x_state *gsv1127x)
{
	gsv1127x->has_init_exp = false;
    dev_info(&gsv1127x->i2c_client->dev,
        "%s: stop stream\n", __func__);
	return 0;
}

static int gsv1127x_s_stream(struct v4l2_subdev *sd, int on)
{
	struct gsv1127x_state *gsv1127x = to_state(sd);
	struct i2c_client *client = gsv1127x->i2c_client;
	int ret = 0;

	mutex_lock(&gsv1127x->confctl_mutex);
	on = !!on;
	if (on == gsv1127x->streaming)
		goto unlock_and_return;

	if (on) {
		// ret = pm_runtime_get_sync(&client->dev);
		// if (ret < 0) {
		// 	pm_runtime_put_noidle(&client->dev);
		// 	goto unlock_and_return;
		// }

        enable_stream(sd, true);

		ret = __gsv1127x_start_stream(gsv1127x);
		if (ret) {
			v4l2_err(sd, "start stream failed while write regs\n");
			// pm_runtime_put(&client->dev);
			goto unlock_and_return;
		}
	} else {
        enable_stream(sd, false);

		__gsv1127x_stop_stream(gsv1127x);
		// pm_runtime_put(&client->dev);
	}

	gsv1127x->streaming = on;

unlock_and_return:
	mutex_unlock(&gsv1127x->confctl_mutex);

	return ret;
}

static int gsv1127x_enum_mbus_code(struct v4l2_subdev *sd,
			struct v4l2_subdev_state *sd_state,
			struct v4l2_subdev_mbus_code_enum *code)
{
	switch (code->index) {
	case 0:
		code->code = GSV1127X_MEDIA_BUS_FMT;
		break;

	default:
		return -EINVAL;
	}

	return 0;
}

static int gsv1127x_enum_frame_sizes(struct v4l2_subdev *sd,
				   struct v4l2_subdev_state *sd_state,
				   struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index >= ARRAY_SIZE(supported_modes))
		return -EINVAL;

	if (fse->code != GSV1127X_MEDIA_BUS_FMT)
		return -EINVAL;

	fse->min_width  = supported_modes[fse->index].width;
	fse->max_width  = supported_modes[fse->index].width;
	fse->max_height = supported_modes[fse->index].height;
	fse->min_height = supported_modes[fse->index].height;

	return 0;
}

static int gsv1127x_get_fmt(struct v4l2_subdev *sd,
			struct v4l2_subdev_state *sd_state,
			struct v4l2_subdev_format *format)
{
	struct gsv1127x_state *gsv1127x = to_state(sd);

    mutex_lock(&gsv1127x->confctl_mutex);
    if (format->which == V4L2_SUBDEV_FORMAT_TRY) {//V4L2_SUBDEV_FORMAT_TRY:0
#ifdef CONFIG_VIDEO_V4L2_SUBDEV_API
        format->format = *v4l2_subdev_state_get_format(sd_state, format->pad);
#else
	    mutex_unlock(&gsv1127x->confctl_mutex);
	    return -ENOTTY;
#endif
	} else {
    	format->format.code = gsv1127x->mbus_fmt_code;
	    format->format.width = gsv1127x->timings.bt.width;
	    format->format.height = gsv1127x->timings.bt.height;
	    format->format.field =
		gsv1127x->timings.bt.interlaced ?
		V4L2_FIELD_INTERLACED : V4L2_FIELD_NONE;
    	format->format.colorspace = V4L2_COLORSPACE_REC709;
    }
	mutex_unlock(&gsv1127x->confctl_mutex);

	v4l2_dbg(1, debug, sd, "%s: fmt code:%d, w:%d, h:%d, field code:%d\n",
			__func__, format->format.code, format->format.width,
			format->format.height, format->format.field);

	return 0;
}

static int gsv1127x_enum_frame_interval(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *sd_state,
				struct v4l2_subdev_frame_interval_enum *fie)
{
	if (fie->index >= ARRAY_SIZE(supported_modes))
		return -EINVAL;

	fie->code = GSV1127X_MEDIA_BUS_FMT;

	fie->width = supported_modes[fie->index].width;
	fie->height = supported_modes[fie->index].height;
	fie->interval = supported_modes[fie->index].max_fps;

	return 0;
}

static int gsv1127x_get_reso_dist(const struct gsv1127x_mode *mode,
				struct v4l2_mbus_framefmt *framefmt)
{
	return abs(mode->width - framefmt->width) +
		abs(mode->height - framefmt->height);
}

static const struct gsv1127x_mode *
gsv1127x_find_best_fit(struct v4l2_subdev_format *fmt)
{
	struct v4l2_mbus_framefmt *framefmt = &fmt->format;
	int dist;
	int cur_best_fit = 0;
	int cur_best_fit_dist = -1;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(supported_modes); i++) {
		dist = gsv1127x_get_reso_dist(&supported_modes[i], framefmt);
		if (cur_best_fit_dist == -1 || dist < cur_best_fit_dist) {
			cur_best_fit_dist = dist;
			cur_best_fit = i;
		}
	}

	return &supported_modes[cur_best_fit];
}

static int gsv1127x_set_fmt(struct v4l2_subdev *sd,
			struct v4l2_subdev_state *sd_state,
			struct v4l2_subdev_format *format)
{
	struct gsv1127x_state *gsv1127x = to_state(sd);
	const struct gsv1127x_mode *mode;

	/* is overwritten by get_fmt */
	u32 code = format->format.code;
	int ret = gsv1127x_get_fmt(sd, sd_state, format);

	format->format.code = code;

	if (ret)
		return ret;

	switch (code) {
	case GSV1127X_MEDIA_BUS_FMT:
		break;

	default:
		return -EINVAL;
	}

	if (format->which == V4L2_SUBDEV_FORMAT_TRY)
		return 0;

	gsv1127x->mbus_fmt_code = format->format.code;
	mode = gsv1127x_find_best_fit(format);
	gsv1127x->cur_mode = mode;
    /* 设置像素时钟和链路频率 */
    // __v4l2_ctrl_s_ctrl_int64(lt6911c->pixel_rate, dst_pixel_rate);
    // __v4l2_ctrl_s_ctrl(lt6911c->link_freq, dst_link_freq);
    // enable_stream(sd, false);

	return 0;
}

static int gsv1127x_get_frame_interval(struct v4l2_subdev *sd,
			struct v4l2_subdev_state *sd_state,
			struct v4l2_subdev_frame_interval *fi)
{
	struct gsv1127x_state *gsv1127x = to_state(sd);
	const struct gsv1127x_mode *mode = gsv1127x->cur_mode;

	mutex_lock(&gsv1127x->confctl_mutex);
	fi->interval = mode->max_fps;
	mutex_unlock(&gsv1127x->confctl_mutex);

	return 0;
}

static void gsv1127x_get_module_inf(struct gsv1127x_state *gsv1127x,
				  struct rkmodule_inf *inf)
{
	memset(inf, 0, sizeof(*inf));
	strscpy(inf->base.sensor, GSV1127X_NAME, sizeof(inf->base.sensor));
	strscpy(inf->base.module, gsv1127x->module_name, sizeof(inf->base.module));
	strscpy(inf->base.lens, gsv1127x->len_name, sizeof(inf->base.lens));
}

static long gsv1127x_ioctl(struct v4l2_subdev *sd, unsigned int cmd, void *arg)
{
	struct gsv1127x_state *gsv1127x = to_state(sd);
	long ret = 0;

	switch (cmd) {
	case RKMODULE_GET_MODULE_INFO:
		gsv1127x_get_module_inf(gsv1127x, (struct rkmodule_inf *)arg);
		break;
	case RKMODULE_GET_HDMI_MODE:
		*(int *)arg = RKMODULE_HDMIIN_MODE;
		break;
	default:
		ret = -ENOIOCTLCMD;
		break;
	}

	return ret;
}

#ifdef CONFIG_COMPAT
static long gsv1127x_compat_ioctl32(struct v4l2_subdev *sd,
				  unsigned int cmd, unsigned long arg)
{
	void __user *up = compat_ptr(arg);
	struct rkmodule_inf *inf;
	long ret;
	int *seq;

	switch (cmd) {
	case RKMODULE_GET_MODULE_INFO:
		inf = kzalloc(sizeof(*inf), GFP_KERNEL);
		if (!inf) {
			ret = -ENOMEM;
			return ret;
		}

		ret = gsv1127x_ioctl(sd, cmd, inf);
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

		ret = gsv1127x_ioctl(sd, cmd, seq);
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

static const struct v4l2_subdev_core_ops gsv1127x_core_ops = {
	.interrupt_service_routine = gsv1127x_isr,
	.subscribe_event = gsv1127x_subscribe_event,
	.unsubscribe_event = v4l2_event_subdev_unsubscribe,
	.ioctl = gsv1127x_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl32 = gsv1127x_compat_ioctl32,
#endif
};

static const struct v4l2_subdev_video_ops gsv1127x_video_ops = {
	.g_input_status = gsv1127x_g_input_status,
	.s_stream = gsv1127x_s_stream,
};

/*
 * Source-facing EDID over V4L2 (VIDIOC_G/S_EDID). The driver programs a
 * generic default at probe so capture works with no userspace tool; userspace
 * (kvmd) can override it here (force a resolution, or mirror a display's EDID)
 * or read it back. The chip's EDID RAM is write-oriented, so G_EDID returns
 * the cached copy.
 */
static int gsv1127x_get_edid(struct v4l2_subdev *sd, struct v4l2_edid *edid)
{
	struct gsv1127x_state *gsv1127x = to_state(sd);

	if (edid->pad != 0)
		return -EINVAL;
	if (edid->start_block == 0 && edid->blocks == 0) {
		edid->blocks = 2;	/* query: report how many blocks exist */
		return 0;
	}
	if (edid->start_block >= 2)
		return -EINVAL;
	if (edid->start_block + edid->blocks > 2)
		edid->blocks = 2 - edid->start_block;
	memcpy(edid->edid, &gsv1127x->edid[edid->start_block * 128],
	       edid->blocks * 128);
	return 0;
}

static int gsv1127x_set_edid(struct v4l2_subdev *sd, struct v4l2_edid *edid)
{
	struct gsv1127x_state *gsv1127x = to_state(sd);
	bool polling = !gsv1127x->i2c_client->irq;
	bool was_pending = false;

	if (edid->pad != 0 || edid->start_block != 0)
		return -EINVAL;
	if (edid->blocks > 2) {
		edid->blocks = 2;	/* report our limit to userspace */
		return -E2BIG;
	}
	if (edid->blocks == 0)
		return -EINVAL;		/* no HPD-disable path; refuse empty */

	/* two-block chip RAM; zero-pad a single-block EDID */
	memset(gsv1127x->edid, 0, sizeof(gsv1127x->edid));
	memcpy(gsv1127x->edid, edid->edid, edid->blocks * 128);

	/*
	 * Pause the input-lock poll so it can't interleave i2c with the paged
	 * EDID write (the in-kernel equivalent of stock userspace clearing
	 * poll_interval_enable). The finalize pulses HPD, so the poll re-detects
	 * the format once restarted.
	 */
	if (polling) {
		was_pending = timer_pending(&gsv1127x->timer);
		if (was_pending)
			timer_delete_sync(&gsv1127x->timer);
		flush_work(&gsv1127x->work_i2c_poll);
	}

	mutex_lock(&gsv1127x->confctl_mutex);
	gsv1127x_write_edid(sd, gsv1127x->edid);
	mutex_unlock(&gsv1127x->confctl_mutex);

	if (polling && was_pending) {
		gsv1127x->timer.expires = jiffies +
				msecs_to_jiffies(POLL_INTERVAL_MS);
		add_timer(&gsv1127x->timer);
	}
	return 0;
}

static const struct v4l2_subdev_pad_ops gsv1127x_pad_ops = {
	.enum_mbus_code = gsv1127x_enum_mbus_code,
	.enum_frame_size = gsv1127x_enum_frame_sizes,
	.enum_frame_interval = gsv1127x_enum_frame_interval,
	.get_frame_interval = gsv1127x_get_frame_interval,
	.set_fmt = gsv1127x_set_fmt,
	.get_fmt = gsv1127x_get_fmt,
	.s_dv_timings = gsv1127x_s_dv_timings,
	.g_dv_timings = gsv1127x_g_dv_timings,
	.query_dv_timings = gsv1127x_query_dv_timings,
	.enum_dv_timings = gsv1127x_enum_dv_timings,
	.dv_timings_cap = gsv1127x_dv_timings_cap,
	.get_mbus_config = gsv1127x_g_mbus_config,
	.get_edid = gsv1127x_get_edid,
	.set_edid = gsv1127x_set_edid,
};

static const struct v4l2_subdev_ops gsv1127x_ops = {
	.core = &gsv1127x_core_ops,
	.video = &gsv1127x_video_ops,
	.pad = &gsv1127x_pad_ops,
};

static const struct v4l2_ctrl_config gsv1127x_ctrl_audio_sampling_rate = {
	.id = RK_V4L2_CID_AUDIO_SAMPLING_RATE,
	.name = "Audio sampling rate",
	.type = V4L2_CTRL_TYPE_INTEGER,
	.min = 0,
	.max = 768000,
	.step = 1,
	.def = 0,
	.flags = V4L2_CTRL_FLAG_READ_ONLY,
};

static const struct v4l2_ctrl_config gsv1127x_ctrl_audio_present = {
	.id = RK_V4L2_CID_AUDIO_PRESENT,
	.name = "Audio present",
	.type = V4L2_CTRL_TYPE_BOOLEAN,
	.min = 0,
	.max = 1,
	.step = 1,
	.def = 0,
	.flags = V4L2_CTRL_FLAG_READ_ONLY,
};

static int gsv1127x_init_v4l2_ctrls(struct gsv1127x_state *gsv1127x)
{
	struct v4l2_subdev *sd;
	int ret;

	sd = &gsv1127x->sd;
	ret = v4l2_ctrl_handler_init(&gsv1127x->hdl, 9);
	if (ret)
		return ret;

	gsv1127x->link_freq = v4l2_ctrl_new_int_menu(&gsv1127x->hdl, NULL,
			V4L2_CID_LINK_FREQ,
			ARRAY_SIZE(link_freq_menu_items) - 1, 0,
			link_freq_menu_items);
	gsv1127x->pixel_rate = v4l2_ctrl_new_std(&gsv1127x->hdl, NULL,
			V4L2_CID_PIXEL_RATE,
			0, PIXEL_RATE_WITH_4K, 1, PIXEL_RATE_WITH_4K);

	// gsv1127x->detect_tx_5v_ctrl = v4l2_ctrl_new_std(&gsv1127x->hdl,
	// 		NULL, V4L2_CID_DV_RX_POWER_PRESENT,
	// 		0, 1, 0, 0);

	// gsv1127x->audio_sampling_rate_ctrl =
	// 	v4l2_ctrl_new_custom(&gsv1127x->hdl,
	// 			&gsv1127x_ctrl_audio_sampling_rate, NULL);
	// gsv1127x->audio_present_ctrl = v4l2_ctrl_new_custom(&gsv1127x->hdl,
	// 		&gsv1127x_ctrl_audio_present, NULL);

	sd->ctrl_handler = &gsv1127x->hdl;
	if (gsv1127x->hdl.error) {
		ret = gsv1127x->hdl.error;
		v4l2_err(sd, "cfg v4l2 ctrls failed! ret:%d\n", ret);
		return ret;
	}

    v4l2_ctrl_s_ctrl(gsv1127x->link_freq, 0);
	// __v4l2_ctrl_s_ctrl(gsv1127x->link_freq, link_freq_menu_items[0]);
	// __v4l2_ctrl_s_ctrl_int64(gsv1127x->pixel_rate, GSV1127X_PIXEL_RATE);

	// if (gsv1127x_update_controls(sd)) {
	// 	ret = -ENODEV;
	// 	v4l2_err(sd, "update v4l2 ctrls failed! ret:%d\n", ret);
	// 	return ret;
	// }

	return 0;
}

#ifdef CONFIG_OF
static int gsv1127x_probe_of(struct gsv1127x_state *gsv1127x)
{
	struct device *dev = &gsv1127x->i2c_client->dev;
	struct device_node *node = dev->of_node;
	struct v4l2_fwnode_endpoint endpoint = { .bus_type = 0 };
	struct device_node *ep;
	int ret;

	ret = of_property_read_u32(node, RKMODULE_CAMERA_MODULE_INDEX,
			&gsv1127x->module_index);
	ret |= of_property_read_string(node, RKMODULE_CAMERA_MODULE_FACING,
			&gsv1127x->module_facing);
	ret |= of_property_read_string(node, RKMODULE_CAMERA_MODULE_NAME,
			&gsv1127x->module_name);
	ret |= of_property_read_string(node, RKMODULE_CAMERA_LENS_NAME,
			&gsv1127x->len_name);
	if (ret) {
		dev_err(dev, "could not get module information!\n");
		return -EINVAL;
	}

	gsv1127x->power_gpio = devm_gpiod_get_optional(dev, "pwdn",
			GPIOD_OUT_LOW);
	if (IS_ERR(gsv1127x->power_gpio)) {
		dev_err(dev, "failed to get 3.3 power gpio\n");
		ret = PTR_ERR(gsv1127x->power_gpio);
		return ret;
	}

	gsv1127x->vcc1v2_gpio = devm_gpiod_get_optional(dev, "pwdnn",
			GPIOD_OUT_LOW);
	if (IS_ERR(gsv1127x->vcc1v2_gpio)) {
		dev_err(dev, "failed to get 1.2 power gpio\n");
		ret = PTR_ERR(gsv1127x->vcc1v2_gpio);
		return ret;
	}

    gsv1127x->reset_gpio = devm_gpiod_get_optional(dev, "reset",
			GPIOD_OUT_HIGH);
	if (IS_ERR(gsv1127x->reset_gpio)) {
		dev_err(dev, "failed to get reset gpio\n");
		ret = PTR_ERR(gsv1127x->reset_gpio);
		return ret;
	}

	gsv1127x->plugin_det_gpio = devm_gpiod_get_optional(dev, "hotplug",
			GPIOD_IN);
	if (IS_ERR(gsv1127x->plugin_det_gpio)) {
		dev_err(dev, "failed to get plugin det gpio\n");
		ret = PTR_ERR(gsv1127x->plugin_det_gpio);
		return ret;
	}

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

	gsv1127x->xvclk = devm_clk_get(dev, "xvclk");
	if (IS_ERR(gsv1127x->xvclk)) {
		dev_err(dev, "failed to get xvclk\n");
		ret = -EINVAL;
		goto free_endpoint;
	}

	ret = clk_prepare_enable(gsv1127x->xvclk);
	if (ret) {
		dev_err(dev, "Failed! to enable xvclk\n");
		goto free_endpoint;
	}

	gsv1127x->csi_lanes_in_use = endpoint.bus.mipi_csi2.num_data_lanes;
	gsv1127x->bus = endpoint.bus.mipi_csi2;
	gsv1127x->enable_hdcp = false;

    msleep(2500);//3.3V存在漏电台阶，dcdc放电需要时间
    //3.3V should be supplied no earier than 1.2V power supply
    gpiod_set_value(gsv1127x->vcc1v2_gpio, 1);
    usleep_range(1000, 2000);
    gpiod_set_value(gsv1127x->power_gpio, 1);
    usleep_range(1000, 2000);
    gpiod_set_value(gsv1127x->reset_gpio, 0);
    usleep_range(1000*1000, 1500*1000);

	ret = 0;

free_endpoint:
	v4l2_fwnode_endpoint_free(&endpoint);
put_node:
	of_node_put(ep);
	return ret;
}
#else
static inline int gsv1127x_probe_of(struct gsv1127x_state *state)
{
    struct device *dev = &state->i2c_client->dev;
    dev_err(dev, "Device tree support is required for this driver.\n");
	return -ENODEV;
}
#endif
static int gsv1127x_check_chip_id(struct gsv1127x_state *gsv1127x)
{
	struct device *dev = &gsv1127x->i2c_client->dev;
	struct v4l2_subdev *sd = &gsv1127x->sd;
	u8 id_h, id_l;
	u32 chipid;
	int ret = 0;

	id_l  = i2c_rd8(sd, CHIPID_REGL);
	id_h  = i2c_rd8(sd, CHIPID_REGH);

	chipid = (id_h << 8) | id_l;
	if (chipid != GSV1127X_CHIPID) {
		dev_err(dev, "chipid err, read:%#x, expect:%#x\n",
				chipid, GSV1127X_CHIPID);
		return -EINVAL;
	}

	dev_info(dev, "check chipid ok, id:%#x", chipid);

	return ret;
}

static int gsv1127x_read_firmware_version(struct gsv1127x_state *gsv1127x)
{
	struct device *dev = &gsv1127x->i2c_client->dev;
	struct v4l2_subdev *sd = &gsv1127x->sd;
	u8 version[5];
	int i;

	/* 读取寄存器BINVER固件版本号 */
	for (i = 0; i < sizeof(gsv1127x->firmware_version); i++) {
		version[i] = i2c_rd8(sd, BINVER + i);
	}

	/* 存储版本号 */
	memcpy(gsv1127x->firmware_version, version, sizeof(gsv1127x->firmware_version));

	dev_info(dev, "Firmware Version: %x.%x\n", gsv1127x->firmware_version[0], gsv1127x->firmware_version[1]);

	return 0;
}

static int gsv1127x_probe(struct i2c_client *client)
{
	struct gsv1127x_state *gsv1127x;
	struct v4l2_subdev *sd;
	struct device *dev = &client->dev;
	char facing[2];
	int err;

	dev_info(dev, "driver version: %02x.%02x.%02x",
		DRIVER_VERSION >> 16,
		(DRIVER_VERSION & 0xff00) >> 8,
		DRIVER_VERSION & 0x00ff);

	gsv1127x = devm_kzalloc(dev, sizeof(struct gsv1127x_state), GFP_KERNEL);
	if (!gsv1127x)
		return -ENOMEM;

	sd = &gsv1127x->sd;
	gsv1127x->i2c_client = client;
	gsv1127x->cur_mode = &supported_modes[0];
	gsv1127x->mbus_fmt_code = GSV1127X_MEDIA_BUS_FMT;

	err = gsv1127x_probe_of(gsv1127x);
	if (err) {
		v4l2_err(sd, "gsv1127x_parse_of failed! err:%d\n", err);
		return err;
	}

	err = gsv1127x_check_chip_id(gsv1127x);
	if (err < 0)
		return err;

    gsv1127x_read_firmware_version(gsv1127x);

	mutex_init(&gsv1127x->confctl_mutex);
	err = gsv1127x_init_v4l2_ctrls(gsv1127x);
	if (err)
		goto err_free_hdl;

	client->flags |= I2C_CLIENT_SCCB;
#ifdef CONFIG_VIDEO_V4L2_SUBDEV_API
	v4l2_i2c_subdev_init(sd, client, &gsv1127x_ops);
	sd->flags |= V4L2_SUBDEV_FL_HAS_DEVNODE | V4L2_SUBDEV_FL_HAS_EVENTS;
#endif

#if defined(CONFIG_MEDIA_CONTROLLER)
	gsv1127x->pad.flags = MEDIA_PAD_FL_SOURCE;
	sd->entity.function = MEDIA_ENT_F_CAM_SENSOR;
	err = media_entity_pads_init(&sd->entity, 1, &gsv1127x->pad);
	if (err < 0) {
		v4l2_err(sd, "media entity init failed! err:%d\n", err);
		goto err_free_hdl;
	}
#endif
	memset(facing, 0, sizeof(facing));
	if (strcmp(gsv1127x->module_facing, "back") == 0)
		facing[0] = 'b';
	else
		facing[0] = 'f';

	snprintf(sd->name, sizeof(sd->name), "m%02d_%s_%s %s",
		 gsv1127x->module_index, facing,
		 GSV1127X_NAME, dev_name(sd->dev));
	err = v4l2_async_register_subdev_sensor(sd);
	if (err < 0) {
		v4l2_err(sd, "v4l2 register subdev failed! err:%d\n", err);
		goto err_clean_entity;
	}

    add_sysfs_interfaces(dev);

	// INIT_DELAYED_WORK(&gsv1127x->delayed_work_enable_hotplug,
	// 		gsv1127x_delayed_work_enable_hotplug);
	// INIT_DELAYED_WORK(&gsv1127x->delayed_work_res_change,
	// 		gsv1127x_delayed_work_res_change);

	/*
	 * Load the default EDID now, before the detection poll starts, so a
	 * source attached at boot has something to read and capture can lock
	 * with no userspace help. The chip is already responding (chip-id and
	 * firmware reads above succeeded).
	 */
	mutex_lock(&gsv1127x->confctl_mutex);
	gsv1127x_program_default_edid(gsv1127x);
	mutex_unlock(&gsv1127x->confctl_mutex);

	if (gsv1127x->i2c_client->irq) {
		v4l2_dbg(1, debug, sd, "cfg gsv1127x irq!\n");
		err = devm_request_threaded_irq(dev,
				gsv1127x->i2c_client->irq,
				NULL, gsv1127x_res_change_irq_handler,
				IRQF_TRIGGER_RISING | IRQF_ONESHOT,
				"gsv1127x", gsv1127x);
		if (err) {
			v4l2_err(sd, "request irq failed! err:%d\n", err);
			goto err_work_queues;
		}
	} else {
		v4l2_dbg(1, debug, sd, "no irq, cfg poll!\n");
		INIT_WORK(&gsv1127x->work_i2c_poll, gsv1127x_work_i2c_poll);
		timer_setup(&gsv1127x->timer, gsv1127x_irq_poll_timer, 0);
		gsv1127x->timer.expires = jiffies +
				       msecs_to_jiffies(POLL_INTERVAL_MS*2);//上电慢启动,等待芯片运行再拿
		add_timer(&gsv1127x->timer);
	}

	// gsv1127x->plugin_irq = gpiod_to_irq(gsv1127x->plugin_det_gpio);
	// if (gsv1127x->plugin_irq < 0)
	// 	dev_err(dev, "failed to get plugin det irq, maybe no use\n");

	// err = devm_request_threaded_irq(dev, gsv1127x->plugin_irq, NULL,
	// 		plugin_detect_irq_handler, IRQF_TRIGGER_FALLING |
	// 		IRQF_TRIGGER_RISING | IRQF_ONESHOT, "gsv1127x",
	// 		gsv1127x);
	// if (err)
	// 	dev_err(dev, "failed to register plugin det irq (%d), maybe no use\n", err);

	// err = v4l2_ctrl_handler_setup(sd->ctrl_handler);
	// if (err) {
	// 	v4l2_err(sd, "v4l2 ctrl handler setup failed! err:%d\n", err);
	// 	goto err_work_queues;
	// }

    gsv1127x->has_init_exp = false;
	v4l2_info(sd, "%s found @ 0x%x (%s)\n", client->name,
			client->addr << 1, client->adapter->name);

	return 0;

err_work_queues:
	if (!gsv1127x->i2c_client->irq)
		flush_work(&gsv1127x->work_i2c_poll);
	cancel_delayed_work(&gsv1127x->delayed_work_enable_hotplug);
	cancel_delayed_work(&gsv1127x->delayed_work_res_change);
err_clean_entity:
#if defined(CONFIG_MEDIA_CONTROLLER)
	media_entity_cleanup(&sd->entity);
#endif
err_free_hdl:
	v4l2_ctrl_handler_free(&gsv1127x->hdl);
	mutex_destroy(&gsv1127x->confctl_mutex);
	return err;
}

static void gsv1127x_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct gsv1127x_state *gsv1127x = to_state(sd);

	if (!gsv1127x->i2c_client->irq) {
		timer_delete_sync(&gsv1127x->timer);
		flush_work(&gsv1127x->work_i2c_poll);
	}
	cancel_delayed_work_sync(&gsv1127x->delayed_work_enable_hotplug);
	cancel_delayed_work_sync(&gsv1127x->delayed_work_res_change);
	v4l2_async_unregister_subdev(sd);
	v4l2_device_unregister_subdev(sd);
#if defined(CONFIG_MEDIA_CONTROLLER)
	media_entity_cleanup(&sd->entity);
#endif
	v4l2_ctrl_handler_free(&gsv1127x->hdl);
	mutex_destroy(&gsv1127x->confctl_mutex);
	clk_disable_unprepare(gsv1127x->xvclk);
}

#if IS_ENABLED(CONFIG_OF)
static const struct of_device_id gsv1127x_of_match[] = {
	{ .compatible = "GScoolink,gsv1127x" },
	{},
};
MODULE_DEVICE_TABLE(of, gsv1127x_of_match);
#endif

static struct i2c_driver gsv1127x_driver = {
	.driver = {
		.name = GSV1127X_NAME,
		.of_match_table = of_match_ptr(gsv1127x_of_match),
	},
	.probe = gsv1127x_probe,
	.remove = gsv1127x_remove,
};

static int __init gsv1127x_driver_init(void)
{
	return i2c_add_driver(&gsv1127x_driver);
}

static void __exit gsv1127x_driver_exit(void)
{
	i2c_del_driver(&gsv1127x_driver);
}

device_initcall_sync(gsv1127x_driver_init);
module_exit(gsv1127x_driver_exit);

MODULE_DESCRIPTION("GScoolink GSV1127X HDMI to CSI-2 bridge driver");
MODULE_AUTHOR("Michael <zixin.li@gl-inet.com>");
MODULE_LICENSE("GPL v2");
