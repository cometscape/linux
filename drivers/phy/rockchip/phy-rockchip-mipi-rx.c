// SPDX-License-Identifier: (GPL-2.0 OR Linux-OpenIB)
/*
 * Rockchip MIPI RX Synopsys/Innosilicon DPHY driver
 *
 * Copyright (C) 2017 Fuzhou Rockchip Electronics Co., Ltd.
 *
 * Reduced to the RV1126 CSI D-PHY ("rockchip,rv1126-csi-dphy") and adapted
 * to the mainline 6.18 V4L2 async/subdev APIs; the other SoCs supported by
 * the vendor driver (RK1808/RK3288/RK3326/RK3368/RK3399) have been dropped.
 *
 * This software is available to you under a choice of one of two
 * licenses.  You may choose to be licensed under the terms of the GNU
 * General Public License (GPL) Version 2, available from the file
 * COPYING in the main directory of this source tree, or the
 * OpenIB.org BSD license below:
 *
 *     Redistribution and use in source and binary forms, with or
 *     without modification, are permitted provided that the following
 *     conditions are met:
 *
 *      - Redistributions of source code must retain the above
 *        copyright notice, this list of conditions and the following
 *        disclaimer.
 *
 *      - Redistributions in binary form must reproduce the above
 *        copyright notice, this list of conditions and the following
 *        disclaimer in the documentation and/or other materials
 *        provided with the distribution.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND,
 * EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND
 * NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS
 * BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN
 * ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN
 * CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_graph.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <media/media-entity.h>
#include <media/v4l2-async.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

/* GRF */
#define RV1126_GRF_CSIPHY0_CON		0x10200
#define RV1126_GRF_CSIPHY1_CON		0x10210
#define RV1126_GRF_IOFUNC_CON3		0x1026c
#define RV1126_GRF_PHY1_SEL_CIFLITE	BIT(2)
#define RV1126_GRF_PHY1_SEL_ISP		BIT(1)
#define RV1126_GRF_PHY1_SEL_CIF		BIT(0)

/* Second D-PHY instance; used to derive the index when no alias exists */
#define RV1126_CSI_DPHY1_BASE		0xff4b8000

/* LOW POWER MODE SET */
#define MIPI_CSI_DPHY_CTRL_INVALID_OFFSET	0xFFFF

#define RV1126_CSI_DPHY_CTRL_LANE_ENABLE	0x00
#define RV1126_CSI_DPHY_CTRL_PWRCTL	\
		MIPI_CSI_DPHY_CTRL_INVALID_OFFSET
#define RV1126_CSI_DPHY_CTRL_DIG_RST		0x80

#define MIPI_CSI_DPHY_CTRL_DATALANE_ENABLE_OFFSET_BIT	2
#define MIPI_CSI_DPHY_CTRL_CLKLANE_ENABLE_OFFSET_BIT	6

/* Configure the count time of the THS-SETTLE by protocol. */
#define RV1126_CSI_DPHY_CLK_WR_THS_SETTLE	0x160
#define RV1126_CSI_DPHY_LANE0_WR_THS_SETTLE	0x1e0
#define RV1126_CSI_DPHY_LANE1_WR_THS_SETTLE	0x260
#define RV1126_CSI_DPHY_LANE2_WR_THS_SETTLE	0x2e0
#define RV1126_CSI_DPHY_LANE3_WR_THS_SETTLE	0x360

/* Calibration reception enable */
#define RV1126_CSI_DPHY_CLK_CALIB_EN		0x168
#define RV1126_CSI_DPHY_LANE0_CALIB_EN		0x1e8
#define RV1126_CSI_DPHY_LANE1_CALIB_EN		0x268
#define RV1126_CSI_DPHY_LANE2_CALIB_EN		0x2e8
#define RV1126_CSI_DPHY_LANE3_CALIB_EN		0x368

#define RV1126_CSI_DPHY_MIPI_LVDS_MODEL		0x2cc
#define RV1126_CSI_DPHY_LVDS_MODE		0x300

#define HIWORD_UPDATE(val, mask, shift) \
	((val) << (shift) | (mask) << ((shift) + 16))

enum mipi_dphy_rx_pads {
	MIPI_DPHY_RX_PAD_SINK = 0,
	MIPI_DPHY_RX_PAD_SOURCE,
	MIPI_DPHY_RX_PADS_NUM,
};

enum dphy_reg_id {
	GRF_DPHY_CSIPHY_FORCERXMODE = 0,
	GRF_DPHY_CSIPHY_CLKLANE_EN,
	GRF_DPHY_CSIPHY_DATALANE_EN,
	GRF_DPHY_CLK_INV_SEL,
	GRF_DPHY_SEL,
	GRF_DPHY_REG_NUM,
};

enum csiphy_reg_id {
	CSIPHY_CTRL_LANE_ENABLE = 0,
	CSIPHY_CTRL_PWRCTL,
	CSIPHY_CTRL_DIG_RST,
	CSIPHY_CLK_THS_SETTLE,
	CSIPHY_LANE0_THS_SETTLE,
	CSIPHY_LANE1_THS_SETTLE,
	CSIPHY_LANE2_THS_SETTLE,
	CSIPHY_LANE3_THS_SETTLE,
	CSIPHY_CLK_CALIB_ENABLE,
	CSIPHY_LANE0_CALIB_ENABLE,
	CSIPHY_LANE1_CALIB_ENABLE,
	CSIPHY_LANE2_CALIB_ENABLE,
	CSIPHY_LANE3_CALIB_ENABLE,
	CSIPHY_MIPI_LVDS_MODEL,
	CSIPHY_LVDS_MODE,
	CSIPHY_REG_NUM,
};

enum mipi_dphy_lane {
	MIPI_DPHY_LANE_CLOCK = 0,
	MIPI_DPHY_LANE_DATA0,
	MIPI_DPHY_LANE_DATA1,
	MIPI_DPHY_LANE_DATA2,
	MIPI_DPHY_LANE_DATA3
};

struct dphy_reg {
	u32 offset;
	u32 mask;
	u32 shift;
};

struct csiphy_reg {
	u32 offset;
};

#define PHY_REG(_offset, _width, _shift) \
	{ .offset = _offset, .mask = BIT(_width) - 1, .shift = _shift, }

#define CSIPHY_REG(_offset) \
	{ .offset = _offset, }

static const struct dphy_reg rv1126_grf_dphy0_regs[GRF_DPHY_REG_NUM] = {
	[GRF_DPHY_CSIPHY_FORCERXMODE] = PHY_REG(RV1126_GRF_CSIPHY0_CON, 4, 0),
	[GRF_DPHY_CSIPHY_DATALANE_EN] = PHY_REG(RV1126_GRF_CSIPHY0_CON, 4, 4),
	[GRF_DPHY_CSIPHY_CLKLANE_EN] = PHY_REG(RV1126_GRF_CSIPHY0_CON, 1, 8),
	[GRF_DPHY_CLK_INV_SEL] = PHY_REG(RV1126_GRF_CSIPHY0_CON, 1, 9),
	[GRF_DPHY_SEL] = PHY_REG(RV1126_GRF_IOFUNC_CON3, 3, 9),
};

static const struct dphy_reg rv1126_grf_dphy1_regs[GRF_DPHY_REG_NUM] = {
	[GRF_DPHY_CSIPHY_FORCERXMODE] = PHY_REG(RV1126_GRF_CSIPHY1_CON, 4, 0),
	[GRF_DPHY_CSIPHY_DATALANE_EN] = PHY_REG(RV1126_GRF_CSIPHY1_CON, 4, 4),
	[GRF_DPHY_CSIPHY_CLKLANE_EN] = PHY_REG(RV1126_GRF_CSIPHY1_CON, 1, 8),
	[GRF_DPHY_CLK_INV_SEL] = PHY_REG(RV1126_GRF_CSIPHY1_CON, 1, 9),
	[GRF_DPHY_SEL] = PHY_REG(RV1126_GRF_IOFUNC_CON3, 3, 9),
};

static const struct csiphy_reg rv1126_csiphy_regs[CSIPHY_REG_NUM] = {
	[CSIPHY_CTRL_LANE_ENABLE] = CSIPHY_REG(RV1126_CSI_DPHY_CTRL_LANE_ENABLE),
	[CSIPHY_CTRL_PWRCTL] = CSIPHY_REG(RV1126_CSI_DPHY_CTRL_PWRCTL),
	[CSIPHY_CTRL_DIG_RST] = CSIPHY_REG(RV1126_CSI_DPHY_CTRL_DIG_RST),
	[CSIPHY_CLK_THS_SETTLE] = CSIPHY_REG(RV1126_CSI_DPHY_CLK_WR_THS_SETTLE),
	[CSIPHY_LANE0_THS_SETTLE] = CSIPHY_REG(RV1126_CSI_DPHY_LANE0_WR_THS_SETTLE),
	[CSIPHY_LANE1_THS_SETTLE] = CSIPHY_REG(RV1126_CSI_DPHY_LANE1_WR_THS_SETTLE),
	[CSIPHY_LANE2_THS_SETTLE] = CSIPHY_REG(RV1126_CSI_DPHY_LANE2_WR_THS_SETTLE),
	[CSIPHY_LANE3_THS_SETTLE] = CSIPHY_REG(RV1126_CSI_DPHY_LANE3_WR_THS_SETTLE),
	[CSIPHY_CLK_CALIB_ENABLE] = CSIPHY_REG(RV1126_CSI_DPHY_CLK_CALIB_EN),
	[CSIPHY_LANE0_CALIB_ENABLE] = CSIPHY_REG(RV1126_CSI_DPHY_LANE0_CALIB_EN),
	[CSIPHY_LANE1_CALIB_ENABLE] = CSIPHY_REG(RV1126_CSI_DPHY_LANE1_CALIB_EN),
	[CSIPHY_LANE2_CALIB_ENABLE] = CSIPHY_REG(RV1126_CSI_DPHY_LANE2_CALIB_EN),
	[CSIPHY_LANE3_CALIB_ENABLE] = CSIPHY_REG(RV1126_CSI_DPHY_LANE3_CALIB_EN),
	[CSIPHY_MIPI_LVDS_MODEL] = CSIPHY_REG(RV1126_CSI_DPHY_MIPI_LVDS_MODEL),
	[CSIPHY_LVDS_MODE] = CSIPHY_REG(RV1126_CSI_DPHY_LVDS_MODE),
};

struct hsfreq_range {
	u32 range_h;
	u8 cfg_bit;
};

/* This table must be sorted by .range_h ascending. */
static const struct hsfreq_range rk1808_rv1126_mipidphy_hsfreq_ranges[] = {
	{ 109, 0x02}, { 149, 0x03}, { 199, 0x06}, { 249, 0x06},
	{ 299, 0x06}, { 399, 0x08}, { 499, 0x0b}, { 599, 0x0e},
	{ 699, 0x10}, { 799, 0x12}, { 999, 0x16}, {1199, 0x1e},
	{1399, 0x23}, {1599, 0x2d}, {1799, 0x32}, {1999, 0x37},
	{2199, 0x3c}, {2399, 0x41}, {2499, 0x46}
};

static const char * const rv1126_mipidphy_clks[] = {
	"pclk",
};

#define MAX_DPHY_CLK		ARRAY_SIZE(rv1126_mipidphy_clks)
#define MAX_DPHY_SENSORS	2

struct sensor_async_subdev {
	struct v4l2_async_connection asd;
	struct v4l2_mbus_config mbus;
	int lanes;
};

struct mipidphy_sensor {
	struct v4l2_subdev *sd;
	struct v4l2_mbus_config mbus;
	struct v4l2_mbus_framefmt format;
	int lanes;
};

struct mipidphy_priv {
	struct device *dev;
	struct regmap *regmap_grf;
	const struct dphy_reg *grf_regs;
	const struct csiphy_reg *csiphy_regs;
	void __iomem *csihost_base_addr;
	struct clk_bulk_data clks[MAX_DPHY_CLK];
	u64 data_rate_mbps;
	struct v4l2_async_notifier notifier;
	struct v4l2_subdev sd;
	struct mutex mutex; /* lock for updating protection */
	struct media_pad pads[MIPI_DPHY_RX_PADS_NUM];
	struct mipidphy_sensor sensors[MAX_DPHY_SENSORS];
	int num_sensors;
	int phy_index;
	bool is_streaming;
};

static inline struct mipidphy_priv *to_dphy_priv(struct v4l2_subdev *subdev)
{
	return container_of(subdev, struct mipidphy_priv, sd);
}

static inline void write_grf_reg(struct mipidphy_priv *priv,
				 int index, u8 value)
{
	const struct dphy_reg *reg = &priv->grf_regs[index];
	unsigned int val = HIWORD_UPDATE(value, reg->mask, reg->shift);

	if (reg->offset)
		regmap_write(priv->regmap_grf, reg->offset, val);
}

static inline u32 read_grf_reg(struct mipidphy_priv *priv, int index)
{
	const struct dphy_reg *reg = &priv->grf_regs[index];
	unsigned int val = 0;

	if (reg->offset) {
		regmap_read(priv->regmap_grf, reg->offset, &val);
		val = (val >> reg->shift) & reg->mask;
	}
	return val;
}

static inline void write_csiphy_reg(struct mipidphy_priv *priv,
				    int index, u32 value)
{
	const struct csiphy_reg *reg = &priv->csiphy_regs[index];

	if (reg->offset != MIPI_CSI_DPHY_CTRL_INVALID_OFFSET)
		writel(value, priv->csihost_base_addr + reg->offset);
}

static inline void read_csiphy_reg(struct mipidphy_priv *priv,
				   int index, u32 *value)
{
	const struct csiphy_reg *reg = &priv->csiphy_regs[index];

	if (reg->offset != MIPI_CSI_DPHY_CTRL_INVALID_OFFSET)
		*value = readl(priv->csihost_base_addr + reg->offset);
}

static void csi_mipidphy_wr_ths_settle(struct mipidphy_priv *priv, int hsfreq,
				       enum mipi_dphy_lane lane)
{
	unsigned int offset;
	u32 val = 0;

	switch (lane) {
	case MIPI_DPHY_LANE_CLOCK:
		offset = CSIPHY_CLK_THS_SETTLE;
		break;
	case MIPI_DPHY_LANE_DATA0:
		offset = CSIPHY_LANE0_THS_SETTLE;
		break;
	case MIPI_DPHY_LANE_DATA1:
		offset = CSIPHY_LANE1_THS_SETTLE;
		break;
	case MIPI_DPHY_LANE_DATA2:
		offset = CSIPHY_LANE2_THS_SETTLE;
		break;
	case MIPI_DPHY_LANE_DATA3:
		offset = CSIPHY_LANE3_THS_SETTLE;
		break;
	default:
		return;
	}

	read_csiphy_reg(priv, offset, &val);
	val = (val & ~0x7f) | hsfreq;
	write_csiphy_reg(priv, offset, val);
}

static struct v4l2_subdev *get_remote_sensor(struct v4l2_subdev *sd)
{
	struct mipidphy_priv *priv = to_dphy_priv(sd);
	struct media_pad *local, *remote;

	if (priv->num_sensors == 0)
		return NULL;

	local = &sd->entity.pads[MIPI_DPHY_RX_PAD_SINK];
	remote = media_pad_remote_pad_first(local);
	if (!remote) {
		v4l2_warn(sd, "No link between dphy and sensor\n");
		return NULL;
	}

	return media_entity_to_v4l2_subdev(remote->entity);
}

static struct mipidphy_sensor *sd_to_sensor(struct mipidphy_priv *priv,
					    struct v4l2_subdev *sd)
{
	int i;

	for (i = 0; i < priv->num_sensors; ++i)
		if (priv->sensors[i].sd == sd)
			return &priv->sensors[i];

	return NULL;
}

static int mipidphy_get_sensor_data_rate(struct v4l2_subdev *sd)
{
	struct mipidphy_priv *priv = to_dphy_priv(sd);
	struct v4l2_subdev *sensor_sd = get_remote_sensor(sd);
	struct v4l2_ctrl *link_freq;
	struct v4l2_querymenu qm = { .id = V4L2_CID_LINK_FREQ, };
	int ret;

	if (!sensor_sd)
		return -ENODEV;

	link_freq = v4l2_ctrl_find(sensor_sd->ctrl_handler, V4L2_CID_LINK_FREQ);
	if (!link_freq) {
		v4l2_warn(sd, "No link frequency control in subdev\n");
		return -EPIPE;
	}

	qm.index = v4l2_ctrl_g_ctrl(link_freq);
	ret = v4l2_querymenu(sensor_sd->ctrl_handler, &qm);
	if (ret < 0) {
		v4l2_err(sd, "Failed to get menu item\n");
		return ret;
	}

	if (!qm.value) {
		v4l2_err(sd, "Invalid link_freq\n");
		return -EINVAL;
	}
	priv->data_rate_mbps = qm.value * 2;
	do_div(priv->data_rate_mbps, 1000 * 1000);
	v4l2_info(sd, "dphy%d, data_rate_mbps %llu\n",
		  priv->phy_index, priv->data_rate_mbps);
	return 0;
}

static int mipidphy_update_sensor_mbus(struct v4l2_subdev *sd)
{
	struct mipidphy_priv *priv = to_dphy_priv(sd);
	struct v4l2_subdev *sensor_sd = get_remote_sensor(sd);
	struct mipidphy_sensor *sensor;
	struct v4l2_mbus_config mbus = {};
	int ret;

	if (!sensor_sd)
		return -ENODEV;
	sensor = sd_to_sensor(priv, sensor_sd);
	if (!sensor)
		return -ENODEV;
	ret = v4l2_subdev_call(sensor_sd, pad, get_mbus_config, 0, &mbus);
	if (ret)
		return ret;

	sensor->mbus = mbus;
	if (mbus.type == V4L2_MBUS_CSI2_DPHY ||
	    mbus.type == V4L2_MBUS_CSI2_CPHY) {
		/* keep the DT lane count if the sensor doesn't report one */
		if (mbus.bus.mipi_csi2.num_data_lanes)
			sensor->lanes = mbus.bus.mipi_csi2.num_data_lanes;
		else
			sensor->mbus.bus.mipi_csi2.num_data_lanes = sensor->lanes;
	} else if (mbus.type == V4L2_MBUS_CCP2) {
		sensor->lanes = mbus.bus.mipi_csi1.data_lane;
	}

	return 0;
}

/*
 * Route D-PHY1 to the consumer (CIF / CIF-lite / ISP) via GRF_IOFUNC_CON3.
 * The vendor driver matched the media device model against the vendor DT node
 * names ("rkcif_mipi_lvds", "rkcif_lite_mipi_lvds"); rkcif uses dev_name() as
 * the model, so also accept the '-' spelled node names.
 */
static void rv1126_mipidphy_dphy_sel(struct v4l2_subdev *sd)
{
	struct mipidphy_priv *priv = to_dphy_priv(sd);
	const char *model = "";
	u8 oldval, newval, bit;

	if (sd->v4l2_dev && sd->v4l2_dev->mdev)
		model = sd->v4l2_dev->mdev->model;

	if (strstr(model, "rkcif_lite_mipi_lvds") ||
	    strstr(model, "rkcif-lite-mipi-lvds"))
		bit = RV1126_GRF_PHY1_SEL_CIFLITE;
	else if (strstr(model, "rkcif_mipi_lvds") ||
		 strstr(model, "rkcif-mipi-lvds"))
		bit = RV1126_GRF_PHY1_SEL_CIF;
	else
		bit = RV1126_GRF_PHY1_SEL_ISP;

	oldval = read_grf_reg(priv, GRF_DPHY_SEL);
	if (priv->phy_index == 0)
		newval = oldval & ~bit;
	else
		newval = oldval | bit;

	if (newval != oldval)
		write_grf_reg(priv, GRF_DPHY_SEL, newval);
}

static int csi_mipidphy_stream_on(struct mipidphy_priv *priv,
				  struct v4l2_subdev *sd)
{
	struct v4l2_subdev *sensor_sd = get_remote_sensor(sd);
	const struct hsfreq_range *hsfreq_ranges =
		rk1808_rv1126_mipidphy_hsfreq_ranges;
	int num_hsfreq_ranges =
		ARRAY_SIZE(rk1808_rv1126_mipidphy_hsfreq_ranges);
	struct mipidphy_sensor *sensor;
	int i, hsfreq = 0;
	u32 val = 0;

	if (!sensor_sd)
		return -ENODEV;
	sensor = sd_to_sensor(priv, sensor_sd);
	if (!sensor)
		return -ENODEV;
	if (sensor->lanes < 1 || sensor->lanes > 4) {
		dev_err(priv->dev, "invalid number of data lanes: %d\n",
			sensor->lanes);
		return -EINVAL;
	}

	/* phy start (PWRCTL is not present on RV1126, write is skipped) */
	write_csiphy_reg(priv, CSIPHY_CTRL_PWRCTL, 0xe4);

	/* set data lane num and enable clock lane */
	write_csiphy_reg(priv, CSIPHY_CTRL_LANE_ENABLE,
		((GENMASK(sensor->lanes - 1, 0) << MIPI_CSI_DPHY_CTRL_DATALANE_ENABLE_OFFSET_BIT) |
		(0x1 << MIPI_CSI_DPHY_CTRL_CLKLANE_ENABLE_OFFSET_BIT) | 0x1));

	/* Reset dphy analog part */
	write_csiphy_reg(priv, CSIPHY_CTRL_PWRCTL, 0xe0);
	usleep_range(500, 1000);

	if (sensor->mbus.type == V4L2_MBUS_CSI2_DPHY) {
		/* Reset dphy digital part */
		write_csiphy_reg(priv, CSIPHY_CTRL_DIG_RST, 0x1e);
		write_csiphy_reg(priv, CSIPHY_CTRL_DIG_RST, 0x1f);
	} else {
		/* Disable MIPI internal logical and switch to LVDS bank */
		write_csiphy_reg(priv, CSIPHY_CTRL_DIG_RST, 0x3e);
		/* Enable LVDS mode */
		write_csiphy_reg(priv, CSIPHY_MIPI_LVDS_MODEL, 0x4);
		switch (sensor->format.code) {
		case MEDIA_BUS_FMT_Y12_1X12:
		case MEDIA_BUS_FMT_SRGGB12_1X12:
		case MEDIA_BUS_FMT_SBGGR12_1X12:
		case MEDIA_BUS_FMT_SGBRG12_1X12:
		case MEDIA_BUS_FMT_SGRBG12_1X12:
			val = 0x1f; /* 12bit */
			break;
		case MEDIA_BUS_FMT_Y10_1X10:
		case MEDIA_BUS_FMT_SBGGR10_1X10:
		case MEDIA_BUS_FMT_SRGGB10_1X10:
		case MEDIA_BUS_FMT_SGBRG10_1X10:
		case MEDIA_BUS_FMT_SGRBG10_1X10:
			val = 0xf; /* 10bit */
			break;
		default:
			val = 0x2f; /* 8bit */
		}
		/* Enable LVDS internal logical and select bit mode */
		write_csiphy_reg(priv, CSIPHY_LVDS_MODE, val);
	}

	/* not into receive mode/wait stopstate */
	write_grf_reg(priv, GRF_DPHY_CSIPHY_FORCERXMODE, 0x0);

	/* enable calibration */
	if (priv->data_rate_mbps > 1500) {
		write_csiphy_reg(priv, CSIPHY_CLK_CALIB_ENABLE, 0x80);
		if (sensor->lanes > 0x00)
			write_csiphy_reg(priv, CSIPHY_LANE0_CALIB_ENABLE, 0x80);
		if (sensor->lanes > 0x01)
			write_csiphy_reg(priv, CSIPHY_LANE1_CALIB_ENABLE, 0x80);
		if (sensor->lanes > 0x02)
			write_csiphy_reg(priv, CSIPHY_LANE2_CALIB_ENABLE, 0x80);
		if (sensor->lanes > 0x03)
			write_csiphy_reg(priv, CSIPHY_LANE3_CALIB_ENABLE, 0x80);
	}

	/* set clock lane and data lane */
	for (i = 0; i < num_hsfreq_ranges; i++) {
		if (hsfreq_ranges[i].range_h >= priv->data_rate_mbps) {
			hsfreq = hsfreq_ranges[i].cfg_bit;
			break;
		}
	}

	if (i == num_hsfreq_ranges) {
		i = num_hsfreq_ranges - 1;
		dev_warn(priv->dev, "data rate: %llu mbps, max support %u mbps\n",
			 priv->data_rate_mbps, hsfreq_ranges[i].range_h + 1);
		hsfreq = hsfreq_ranges[i].cfg_bit;
	}

	csi_mipidphy_wr_ths_settle(priv, hsfreq, MIPI_DPHY_LANE_CLOCK);
	if (sensor->lanes > 0x00)
		csi_mipidphy_wr_ths_settle(priv, hsfreq, MIPI_DPHY_LANE_DATA0);
	if (sensor->lanes > 0x01)
		csi_mipidphy_wr_ths_settle(priv, hsfreq, MIPI_DPHY_LANE_DATA1);
	if (sensor->lanes > 0x02)
		csi_mipidphy_wr_ths_settle(priv, hsfreq, MIPI_DPHY_LANE_DATA2);
	if (sensor->lanes > 0x03)
		csi_mipidphy_wr_ths_settle(priv, hsfreq, MIPI_DPHY_LANE_DATA3);

	write_grf_reg(priv, GRF_DPHY_CLK_INV_SEL, 0x1);
	write_grf_reg(priv, GRF_DPHY_CSIPHY_CLKLANE_EN, 0x1);
	write_grf_reg(priv, GRF_DPHY_CSIPHY_DATALANE_EN,
		      GENMASK(sensor->lanes - 1, 0));
	return 0;
}

static int csi_mipidphy_stream_off(struct mipidphy_priv *priv,
				   struct v4l2_subdev *sd)
{
	/* disable all lanes */
	write_csiphy_reg(priv, CSIPHY_CTRL_LANE_ENABLE, 0x01);
	/* disable pll and ldo (PWRCTL is not present on RV1126) */
	write_csiphy_reg(priv, CSIPHY_CTRL_PWRCTL, 0xe3);
	usleep_range(500, 1000);

	return 0;
}

static int mipidphy_s_stream_start(struct v4l2_subdev *sd)
{
	struct mipidphy_priv *priv = to_dphy_priv(sd);
	int ret;

	if (priv->is_streaming)
		return 0;

	ret = mipidphy_get_sensor_data_rate(sd);
	if (ret < 0)
		return ret;

	rv1126_mipidphy_dphy_sel(sd);
	mipidphy_update_sensor_mbus(sd);

	/*
	 * Nothing in the rkcif pipeline calls .s_power on this subdev, so
	 * make sure pclk (and the power domain, if any) is up while the
	 * PHY registers are touched and for as long as we stream.
	 */
	ret = pm_runtime_resume_and_get(priv->dev);
	if (ret < 0)
		return ret;

	ret = csi_mipidphy_stream_on(priv, sd);
	if (ret) {
		pm_runtime_put(priv->dev);
		return ret;
	}

	priv->is_streaming = true;

	return 0;
}

static int mipidphy_s_stream_stop(struct v4l2_subdev *sd)
{
	struct mipidphy_priv *priv = to_dphy_priv(sd);

	if (!priv->is_streaming)
		return 0;

	csi_mipidphy_stream_off(priv, sd);
	pm_runtime_put(priv->dev);
	priv->is_streaming = false;

	return 0;
}

static int mipidphy_s_stream(struct v4l2_subdev *sd, int on)
{
	struct mipidphy_priv *priv = to_dphy_priv(sd);
	int ret;

	mutex_lock(&priv->mutex);
	if (on)
		ret = mipidphy_s_stream_start(sd);
	else
		ret = mipidphy_s_stream_stop(sd);
	mutex_unlock(&priv->mutex);

	dev_info(priv->dev, "stream on:%d, dphy%d, ret %d\n",
		 on, priv->phy_index, ret);

	return ret;
}

static int mipidphy_get_frame_interval(struct v4l2_subdev *sd,
				       struct v4l2_subdev_state *sd_state,
				       struct v4l2_subdev_frame_interval *fi)
{
	struct v4l2_subdev *sensor = get_remote_sensor(sd);

	if (sensor)
		return v4l2_subdev_call(sensor, pad, get_frame_interval,
					NULL, fi);

	return -EINVAL;
}

static int mipidphy_g_mbus_config(struct v4l2_subdev *sd, unsigned int pad_id,
				  struct v4l2_mbus_config *config)
{
	struct mipidphy_priv *priv = to_dphy_priv(sd);
	struct v4l2_subdev *sensor_sd = get_remote_sensor(sd);
	struct mipidphy_sensor *sensor;
	int ret;

	if (!sensor_sd)
		return -ENODEV;
	sensor = sd_to_sensor(priv, sensor_sd);
	if (!sensor)
		return -ENODEV;
	ret = mipidphy_update_sensor_mbus(sd);
	*config = sensor->mbus;

	return ret;
}

static int mipidphy_s_power(struct v4l2_subdev *sd, int on)
{
	struct mipidphy_priv *priv = to_dphy_priv(sd);

	if (on)
		return pm_runtime_resume_and_get(priv->dev);

	pm_runtime_put(priv->dev);
	return 0;
}

static int mipidphy_runtime_suspend(struct device *dev)
{
	struct media_entity *me = dev_get_drvdata(dev);
	struct v4l2_subdev *sd = media_entity_to_v4l2_subdev(me);
	struct mipidphy_priv *priv = to_dphy_priv(sd);

	clk_bulk_disable_unprepare(ARRAY_SIZE(priv->clks), priv->clks);

	return 0;
}

static int mipidphy_runtime_resume(struct device *dev)
{
	struct media_entity *me = dev_get_drvdata(dev);
	struct v4l2_subdev *sd = media_entity_to_v4l2_subdev(me);
	struct mipidphy_priv *priv = to_dphy_priv(sd);

	return clk_bulk_prepare_enable(ARRAY_SIZE(priv->clks), priv->clks);
}

/* dphy accepts all fmt/size from sensor */
static int mipidphy_get_set_fmt(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *sd_state,
				struct v4l2_subdev_format *fmt)
{
	struct mipidphy_priv *priv = to_dphy_priv(sd);
	struct v4l2_subdev *sensor_sd = get_remote_sensor(sd);
	struct mipidphy_sensor *sensor;
	u32 pad = fmt->pad, which = fmt->which;
	int ret;

	/*
	 * Do not allow format changes and just relay whatever
	 * set currently in the sensor (its source pad 0, active format).
	 */
	if (!sensor_sd)
		return -ENODEV;
	sensor = sd_to_sensor(priv, sensor_sd);
	if (!sensor)
		return -ENODEV;

	fmt->pad = 0;
	fmt->which = V4L2_SUBDEV_FORMAT_ACTIVE;
	ret = v4l2_subdev_call(sensor_sd, pad, get_fmt, NULL, fmt);
	if (!ret)
		sensor->format = fmt->format;
	fmt->pad = pad;
	fmt->which = which;

	return ret;
}

static int mipidphy_get_selection(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *sd_state,
				  struct v4l2_subdev_selection *sel)
{
	struct v4l2_subdev *sensor = get_remote_sensor(sd);

	return v4l2_subdev_call(sensor, pad, get_selection, NULL, sel);
}

static const struct v4l2_subdev_pad_ops mipidphy_subdev_pad_ops = {
	.get_frame_interval = mipidphy_get_frame_interval,
	.set_fmt = mipidphy_get_set_fmt,
	.get_fmt = mipidphy_get_set_fmt,
	.get_selection = mipidphy_get_selection,
	.get_mbus_config = mipidphy_g_mbus_config,
};

static const struct v4l2_subdev_core_ops mipidphy_core_ops = {
	.s_power = mipidphy_s_power,
};

static const struct v4l2_subdev_video_ops mipidphy_video_ops = {
	.s_stream = mipidphy_s_stream,
};

static const struct v4l2_subdev_ops mipidphy_subdev_ops = {
	.core = &mipidphy_core_ops,
	.video = &mipidphy_video_ops,
	.pad = &mipidphy_subdev_pad_ops,
};

static void rv1126_mipidphy_individual_init(struct mipidphy_priv *priv)
{
	struct device *dev = priv->dev;
	struct device_node *remote;
	u8 val, sel;

	priv->grf_regs = priv->phy_index ?
		rv1126_grf_dphy1_regs : rv1126_grf_dphy0_regs;
	val = read_grf_reg(priv, GRF_DPHY_SEL);
	/* get port1 remote endpoint info */
	remote = of_graph_get_remote_node(dev->of_node, 1, 0);
	if (remote) {
		if (strstr(remote->name, "isp"))
			sel = !priv->phy_index ? 0 : RV1126_GRF_PHY1_SEL_ISP;
		else
			sel = !priv->phy_index ? 0 :
				RV1126_GRF_PHY1_SEL_CIF | RV1126_GRF_PHY1_SEL_CIFLITE;
		of_node_put(remote);
		write_grf_reg(priv, GRF_DPHY_SEL, val | sel);
	}
}

/* The .bound() notifier callback when a match is found */
static int
rockchip_mipidphy_notifier_bound(struct v4l2_async_notifier *notifier,
				 struct v4l2_subdev *sd,
				 struct v4l2_async_connection *asd)
{
	struct mipidphy_priv *priv = container_of(notifier,
						  struct mipidphy_priv,
						  notifier);
	struct sensor_async_subdev *s_asd = container_of(asd,
					struct sensor_async_subdev, asd);
	struct mipidphy_sensor *sensor;
	unsigned int pad;
	int ret;

	if (priv->num_sensors == ARRAY_SIZE(priv->sensors))
		return -EBUSY;

	sensor = &priv->sensors[priv->num_sensors++];
	sensor->lanes = s_asd->lanes;
	sensor->mbus = s_asd->mbus;
	sensor->sd = sd;
	dev_info(priv->dev, "dphy%d matches %s:bus type %d\n",
		 priv->phy_index, sd->name, s_asd->mbus.type);

	for (pad = 0; pad < sensor->sd->entity.num_pads; pad++)
		if (sensor->sd->entity.pads[pad].flags & MEDIA_PAD_FL_SOURCE)
			break;

	if (pad == sensor->sd->entity.num_pads) {
		dev_err(priv->dev,
			"failed to find src pad for %s\n",
			sensor->sd->name);

		return -ENXIO;
	}

	ret = media_create_pad_link(&sensor->sd->entity, pad,
				    &priv->sd.entity, MIPI_DPHY_RX_PAD_SINK,
				    priv->num_sensors != 1 ? 0 : MEDIA_LNK_FL_ENABLED);
	if (ret) {
		dev_err(priv->dev,
			"failed to create link for %s\n",
			sensor->sd->name);
		return ret;
	}

	return 0;
}

/* The .unbind callback */
static void
rockchip_mipidphy_notifier_unbind(struct v4l2_async_notifier *notifier,
				  struct v4l2_subdev *sd,
				  struct v4l2_async_connection *asd)
{
	struct mipidphy_priv *priv = container_of(notifier,
						  struct mipidphy_priv,
						  notifier);
	struct mipidphy_sensor *sensor = sd_to_sensor(priv, sd);
	unsigned int idx;

	if (!sensor)
		return;

	/*
	 * Drop the sensor's slot. Only clearing its sd left num_sensors
	 * counting it, so a rebound sensor took a second slot and its link
	 * was created disabled: no remote sensor, no capture. The media
	 * core removes the old link with the sensor's entity.
	 */
	idx = sensor - priv->sensors;
	memmove(&priv->sensors[idx], &priv->sensors[idx + 1],
		(priv->num_sensors - idx - 1) * sizeof(*sensor));
	priv->num_sensors--;
}

static const struct
v4l2_async_notifier_operations rockchip_mipidphy_async_ops = {
	.bound = rockchip_mipidphy_notifier_bound,
	.unbind = rockchip_mipidphy_notifier_unbind,
};

/*
 * Parse fwnode with port0, if an empty function is used, each node will parse
 * all ports, causing the device to repeatedly join the link and unable to
 * complete the link
 */
static int rockchip_mipidphy_fwnode_parse(struct mipidphy_priv *priv)
{
	struct device *dev = priv->dev;
	struct fwnode_handle *ep = NULL;
	struct sensor_async_subdev *s_asd;
	struct fwnode_handle *remote;
	struct v4l2_mbus_config *config;
	int ret;

	fwnode_graph_for_each_endpoint(dev_fwnode(dev), ep) {
		struct v4l2_fwnode_endpoint vep = {
			.bus_type = V4L2_MBUS_CSI2_DPHY
		};

		ret = v4l2_fwnode_endpoint_parse(ep, &vep);
		if (ret)
			goto err_parse;

		/* only add fwnode form port 0 to notifier list */
		if (vep.base.port != 0)
			continue;

		remote = fwnode_graph_get_remote_port_parent(ep);

		/* skip device dts status is disabled */
		if (!fwnode_device_is_available(remote)) {
			fwnode_handle_put(remote);
			continue;
		}

		/*
		 * The vendor GKI build skipped sensors whose i2c/spi driver was
		 * not bound yet at this point; the async notifier already waits
		 * for late sensors, so always register the connection.
		 */
		fwnode_handle_put(remote);

		s_asd = v4l2_async_nf_add_fwnode_remote(&priv->notifier, ep,
							struct
							sensor_async_subdev);
		if (IS_ERR(s_asd)) {
			ret = PTR_ERR(s_asd);
			goto err_parse;
		}

		config = &s_asd->mbus;
		if (vep.bus_type == V4L2_MBUS_CSI2_DPHY ||
		    vep.bus_type == V4L2_MBUS_CSI2_CPHY) {
			config->type = vep.bus_type;
			config->bus.mipi_csi2 = vep.bus.mipi_csi2;
			s_asd->lanes = vep.bus.mipi_csi2.num_data_lanes;
		} else if (vep.bus_type == V4L2_MBUS_CCP2) {
			/* V4L2_MBUS_CCP2 for lvds */
			config->type = V4L2_MBUS_CCP2;
			config->bus.mipi_csi1 = vep.bus.mipi_csi1;
			s_asd->lanes = vep.bus.mipi_csi1.data_lane;
		} else {
			dev_err(dev, "Only CSI2 and CCP2 bus type is currently supported\n");
			ret = -EINVAL;
			goto err_parse;
		}
	}
	return 0;

err_parse:
	fwnode_handle_put(ep);
	return ret;
}

static int rockchip_mipidphy_media_init(struct mipidphy_priv *priv)
{
	int ret;

	priv->pads[MIPI_DPHY_RX_PAD_SOURCE].flags =
		MEDIA_PAD_FL_SOURCE | MEDIA_PAD_FL_MUST_CONNECT;
	priv->pads[MIPI_DPHY_RX_PAD_SINK].flags =
		MEDIA_PAD_FL_SINK | MEDIA_PAD_FL_MUST_CONNECT;
	priv->sd.entity.function = MEDIA_ENT_F_VID_IF_BRIDGE;
	ret = media_entity_pads_init(&priv->sd.entity,
				     MIPI_DPHY_RX_PADS_NUM, priv->pads);
	if (ret < 0)
		return ret;

	v4l2_async_subdev_nf_init(&priv->notifier, &priv->sd);

	ret = rockchip_mipidphy_fwnode_parse(priv);
	if (ret < 0)
		goto err_nf_cleanup;

	priv->notifier.ops = &rockchip_mipidphy_async_ops;
	ret = v4l2_async_nf_register(&priv->notifier);
	if (ret) {
		dev_err(priv->dev,
			"failed to register async notifier : %d\n", ret);
		goto err_nf_cleanup;
	}

	ret = v4l2_async_register_subdev(&priv->sd);
	if (ret) {
		dev_err(priv->dev, "failed to register subdev : %d\n", ret);
		goto err_nf_unregister;
	}

	return 0;

err_nf_unregister:
	v4l2_async_nf_unregister(&priv->notifier);
err_nf_cleanup:
	v4l2_async_nf_cleanup(&priv->notifier);
	media_entity_cleanup(&priv->sd.entity);
	return ret;
}

static int rockchip_mipidphy_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mipidphy_priv *priv;
	struct v4l2_subdev *sd;
	struct resource *res;
	struct regmap *grf;
	int i, ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;
	priv->dev = dev;

	grf = syscon_regmap_lookup_by_phandle(dev->of_node, "rockchip,grf");
	if (IS_ERR(grf))
		grf = syscon_node_to_regmap(dev->parent->of_node);
	if (IS_ERR(grf))
		return dev_err_probe(dev, PTR_ERR(grf),
				     "Can't find GRF syscon\n");
	priv->regmap_grf = grf;

	priv->csihost_base_addr = devm_platform_get_and_ioremap_resource(pdev, 0,
									 &res);
	if (IS_ERR(priv->csihost_base_addr))
		return PTR_ERR(priv->csihost_base_addr);

	priv->phy_index = of_alias_get_id(dev->of_node, "dphy");
	if (priv->phy_index < 0 || priv->phy_index > 1)
		priv->phy_index = res->start == RV1126_CSI_DPHY1_BASE ? 1 : 0;

	for (i = 0; i < ARRAY_SIZE(priv->clks); i++)
		priv->clks[i].id = rv1126_mipidphy_clks[i];
	ret = devm_clk_bulk_get(dev, ARRAY_SIZE(priv->clks), priv->clks);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get clocks\n");

	priv->csiphy_regs = rv1126_csiphy_regs;
	rv1126_mipidphy_individual_init(priv);

	sd = &priv->sd;
	mutex_init(&priv->mutex);
	v4l2_subdev_init(sd, &mipidphy_subdev_ops);
	sd->flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	sd->owner = THIS_MODULE;
	snprintf(sd->name, sizeof(sd->name),
		 "rockchip-mipi-dphy-rx%d", priv->phy_index);
	sd->dev = dev;

	platform_set_drvdata(pdev, &sd->entity);

	pm_runtime_enable(dev);

	ret = rockchip_mipidphy_media_init(priv);
	if (ret < 0)
		goto err_pm_disable;

	dev_info(dev, "csi dphy%d probed\n", priv->phy_index);

	return 0;

err_pm_disable:
	pm_runtime_disable(dev);
	mutex_destroy(&priv->mutex);
	return ret;
}

static void rockchip_mipidphy_remove(struct platform_device *pdev)
{
	struct media_entity *me = platform_get_drvdata(pdev);
	struct v4l2_subdev *sd = media_entity_to_v4l2_subdev(me);
	struct mipidphy_priv *priv = to_dphy_priv(sd);

	v4l2_async_nf_unregister(&priv->notifier);
	v4l2_async_nf_cleanup(&priv->notifier);
	v4l2_async_unregister_subdev(sd);
	media_entity_cleanup(&sd->entity);

	pm_runtime_disable(&pdev->dev);
	mutex_destroy(&priv->mutex);
}

static const struct dev_pm_ops rockchip_mipidphy_pm_ops = {
	RUNTIME_PM_OPS(mipidphy_runtime_suspend,
		       mipidphy_runtime_resume, NULL)
};

static const struct of_device_id rockchip_mipidphy_match_id[] = {
	{ .compatible = "rockchip,rv1126-csi-dphy", },
	{}
};
MODULE_DEVICE_TABLE(of, rockchip_mipidphy_match_id);

static struct platform_driver rockchip_isp_mipidphy_driver = {
	.probe = rockchip_mipidphy_probe,
	.remove = rockchip_mipidphy_remove,
	.driver = {
		.name = "rockchip-mipi-dphy-rx",
		.pm = pm_ptr(&rockchip_mipidphy_pm_ops),
		.of_match_table = rockchip_mipidphy_match_id,
	},
};
module_platform_driver(rockchip_isp_mipidphy_driver);

MODULE_AUTHOR("Rockchip Camera/ISP team");
MODULE_DESCRIPTION("Rockchip RV1126 MIPI CSI RX DPHY driver");
MODULE_LICENSE("Dual BSD/GPL");
