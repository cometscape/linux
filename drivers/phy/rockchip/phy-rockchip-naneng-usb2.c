// SPDX-License-Identifier: GPL-2.0+
/*
 * Rockchip RV1126 USB 2.0 PHY (Naneng IP) driver.
 *
 * Based on the Rockchip BSP driver (phy-rockchip-naneng-usb2.c,
 * Copyright (C) 2020 Fuzhou Rockchip Electronics Co., Ltd), reduced to what
 * the controllers need: reset, clocks, Rterm calibration, per-port suspend
 * control and the 480 MHz clock output. The BSP's charger detection, OTG
 * state machine, extcon and wakeup handling are left out; the OTG port's
 * role comes from the controller's dr_mode.
 */

#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/reset.h>

#define BIT_WRITEABLE_SHIFT	16

enum naneng_usb2phy_port_id {
	USB2PHY_PORT_OTG,
	USB2PHY_PORT_HOST,
	USB2PHY_NUM_PORTS,
};

struct usb2phy_reg {
	unsigned int	offset;
	unsigned int	bitend;
	unsigned int	bitstart;
	unsigned int	disable;
	unsigned int	enable;
};

struct naneng_usb2phy_port_cfg {
	struct usb2phy_reg	bypass_otgsuspendm;
	struct usb2phy_reg	phy_sus;
};

struct naneng_usb2phy;

struct naneng_usb2phy_cfg {
	unsigned int	reg;
	int		(*phy_tuning)(struct naneng_usb2phy *rphy);
	struct usb2phy_reg clkout_ctl;
	struct naneng_usb2phy_port_cfg port_cfgs[USB2PHY_NUM_PORTS];
};

struct naneng_usb2phy_port {
	struct phy	*phy;
	unsigned int	port_id;
	bool		suspended;
	struct mutex	mutex; /* protects phy_sus */
	const struct naneng_usb2phy_port_cfg *port_cfg;
};

struct naneng_usb2phy {
	struct device		*dev;
	struct regmap		*grf;
	void __iomem		*base;
	struct clk_hw		clk480m_hw;
	const struct naneng_usb2phy_cfg *phy_cfg;
	struct naneng_usb2phy_port ports[USB2PHY_NUM_PORTS];
};

static int property_enable(struct regmap *base, const struct usb2phy_reg *reg,
			   bool en)
{
	unsigned int tmp = en ? reg->enable : reg->disable;
	unsigned int mask = GENMASK(reg->bitend, reg->bitstart);

	return regmap_write(base, reg->offset,
			    (tmp << reg->bitstart) | (mask << BIT_WRITEABLE_SHIFT));
}

static bool property_enabled(struct regmap *base, const struct usb2phy_reg *reg)
{
	unsigned int mask = GENMASK(reg->bitend, reg->bitstart);
	unsigned int orig;

	if (regmap_read(base, reg->offset, &orig))
		return false;

	return ((orig & mask) >> reg->bitstart) == reg->enable;
}

static int naneng_usb2phy_clk480m_prepare(struct clk_hw *hw)
{
	struct naneng_usb2phy *rphy =
		container_of(hw, struct naneng_usb2phy, clk480m_hw);
	int ret;

	if (property_enabled(rphy->grf, &rphy->phy_cfg->clkout_ctl))
		return 0;

	ret = property_enable(rphy->grf, &rphy->phy_cfg->clkout_ctl, true);
	if (ret)
		return ret;

	/* waiting for the clk to become stable */
	usleep_range(500, 600);
	return 0;
}

static void naneng_usb2phy_clk480m_unprepare(struct clk_hw *hw)
{
	struct naneng_usb2phy *rphy =
		container_of(hw, struct naneng_usb2phy, clk480m_hw);

	property_enable(rphy->grf, &rphy->phy_cfg->clkout_ctl, false);
}

static int naneng_usb2phy_clk480m_prepared(struct clk_hw *hw)
{
	struct naneng_usb2phy *rphy =
		container_of(hw, struct naneng_usb2phy, clk480m_hw);

	return property_enabled(rphy->grf, &rphy->phy_cfg->clkout_ctl);
}

static unsigned long naneng_usb2phy_clk480m_recalc_rate(struct clk_hw *hw,
							unsigned long parent_rate)
{
	return 480000000;
}

static const struct clk_ops naneng_usb2phy_clkout_ops = {
	.prepare = naneng_usb2phy_clk480m_prepare,
	.unprepare = naneng_usb2phy_clk480m_unprepare,
	.is_prepared = naneng_usb2phy_clk480m_prepared,
	.recalc_rate = naneng_usb2phy_clk480m_recalc_rate,
};

static int naneng_usb2phy_clk480m_register(struct naneng_usb2phy *rphy)
{
	struct device_node *node = rphy->dev->of_node;
	struct clk_init_data init = {};
	struct clk *refclk;
	const char *parent;
	int ret;

	/* Unique by default: each PHY instance registers one. */
	init.name = devm_kasprintf(rphy->dev, GFP_KERNEL, "%s_480m",
				   dev_name(rphy->dev));
	if (!init.name)
		return -ENOMEM;
	init.ops = &naneng_usb2phy_clkout_ops;
	of_property_read_string(node, "clock-output-names", &init.name);

	refclk = devm_clk_get(rphy->dev, "phyclk");
	if (IS_ERR(refclk))
		return PTR_ERR(refclk);
	parent = __clk_get_name(refclk);
	init.parent_names = &parent;
	init.num_parents = 1;

	rphy->clk480m_hw.init = &init;
	ret = devm_clk_hw_register(rphy->dev, &rphy->clk480m_hw);
	if (ret)
		return ret;

	return devm_of_clk_add_hw_provider(rphy->dev, of_clk_hw_simple_get,
					   &rphy->clk480m_hw);
}

static int naneng_usb2phy_power_on(struct phy *phy)
{
	struct naneng_usb2phy_port *rport = phy_get_drvdata(phy);
	struct naneng_usb2phy *rphy = dev_get_drvdata(phy->dev.parent);
	int ret = 0;

	mutex_lock(&rport->mutex);
	if (rport->suspended) {
		ret = property_enable(rphy->grf, &rport->port_cfg->phy_sus,
				      false);
		if (!ret) {
			/* waiting for the utmi_clk to become stable */
			usleep_range(2500, 3000);
			rport->suspended = false;
		}
	}
	mutex_unlock(&rport->mutex);

	return ret;
}

static int naneng_usb2phy_power_off(struct phy *phy)
{
	struct naneng_usb2phy_port *rport = phy_get_drvdata(phy);
	struct naneng_usb2phy *rphy = dev_get_drvdata(phy->dev.parent);
	int ret = 0;

	mutex_lock(&rport->mutex);
	if (!rport->suspended) {
		ret = property_enable(rphy->grf, &rport->port_cfg->phy_sus,
				      true);
		if (!ret)
			rport->suspended = true;
	}
	mutex_unlock(&rport->mutex);

	return ret;
}

static const struct phy_ops naneng_usb2phy_ops = {
	.power_on	= naneng_usb2phy_power_on,
	.power_off	= naneng_usb2phy_power_off,
	.owner		= THIS_MODULE,
};

static int naneng_usb2phy_port_init(struct naneng_usb2phy *rphy,
				    struct device_node *child_np,
				    unsigned int port_id)
{
	struct naneng_usb2phy_port *rport = &rphy->ports[port_id];
	struct phy *phy;
	int ret;

	rport->port_cfg = &rphy->phy_cfg->port_cfgs[port_id];
	/* Each instance has one port; an unset config would write GRF 0. */
	if (!rport->port_cfg->phy_sus.offset)
		return dev_err_probe(rphy->dev, -EINVAL,
				     "%pOFn is not a port of this PHY\n",
				     child_np);

	mutex_init(&rport->mutex);
	rport->port_id = port_id;

	phy = devm_phy_create(rphy->dev, child_np, &naneng_usb2phy_ops);
	if (IS_ERR(phy))
		return dev_err_probe(rphy->dev, PTR_ERR(phy),
				     "failed to create phy\n");
	rport->phy = phy;
	phy_set_drvdata(phy, rport);

	/*
	 * bypass_otgsuspendm resets to 1, which leaves otg_suspendm and
	 * LS_PAR_EN to software; clear it so the PHY follows the
	 * controller's role.
	 */
	if (port_id == USB2PHY_PORT_OTG) {
		ret = property_enable(rphy->grf,
				      &rport->port_cfg->bypass_otgsuspendm,
				      false);
		if (ret)
			return ret;
	}

	/* Suspend the port; the controller resumes it via power_on. */
	ret = property_enable(rphy->grf, &rport->port_cfg->phy_sus, true);
	if (ret)
		return ret;
	rport->suspended = true;

	return 0;
}

static int naneng_usb2phy_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	const struct naneng_usb2phy_cfg *cfgs;
	struct phy_provider *provider;
	struct naneng_usb2phy *rphy;
	struct reset_control *reset;
	struct resource *res;
	struct clk_bulk_data *clks;
	int ret, i;

	rphy = devm_kzalloc(dev, sizeof(*rphy), GFP_KERNEL);
	if (!rphy)
		return -ENOMEM;
	rphy->dev = dev;

	rphy->base = devm_platform_get_and_ioremap_resource(pdev, 0, &res);
	if (IS_ERR(rphy->base))
		return PTR_ERR(rphy->base);

	cfgs = device_get_match_data(dev);
	for (i = 0; cfgs && cfgs[i].reg; i++) {
		if (cfgs[i].reg == res->start) {
			rphy->phy_cfg = &cfgs[i];
			break;
		}
	}
	if (!rphy->phy_cfg)
		return dev_err_probe(dev, -EINVAL, "no phy config for %pa\n",
				     &res->start);

	rphy->grf = syscon_regmap_lookup_by_phandle(np, "rockchip,grf");
	if (IS_ERR(rphy->grf))
		return dev_err_probe(dev, PTR_ERR(rphy->grf), "no grf\n");

	reset = devm_reset_control_get_exclusive(dev, "u2phy");
	if (IS_ERR(reset))
		return dev_err_probe(dev, PTR_ERR(reset), "no u2phy reset\n");

	reset_control_assert(reset);
	udelay(1);
	reset_control_deassert(reset);

	ret = devm_clk_bulk_get_all_enabled(dev, &clks);
	if (ret < 0)
		return dev_err_probe(dev, ret, "failed to enable clocks\n");

	platform_set_drvdata(pdev, rphy);

	if (rphy->phy_cfg->phy_tuning) {
		ret = rphy->phy_cfg->phy_tuning(rphy);
		if (ret)
			return ret;
	}

	for_each_available_child_of_node_scoped(np, child_np) {
		if (of_node_name_eq(child_np, "otg-port"))
			ret = naneng_usb2phy_port_init(rphy, child_np,
						       USB2PHY_PORT_OTG);
		else if (of_node_name_eq(child_np, "host-port"))
			ret = naneng_usb2phy_port_init(rphy, child_np,
						       USB2PHY_PORT_HOST);
		else
			continue;
		if (ret)
			return ret;
	}

	provider = devm_of_phy_provider_register(dev, of_phy_simple_xlate);
	if (IS_ERR(provider))
		return PTR_ERR(provider);

	ret = naneng_usb2phy_clk480m_register(rphy);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to register 480m output clock\n");

	return 0;
}

static int rv1126_usb2phy_tuning(struct naneng_usb2phy *rphy)
{
	u32 rcal, reg;
	int ret;

	if (rphy->phy_cfg->reg == 0xff4c0000) {
		/* set iddig interrupt filter time to 10ms */
		ret = regmap_write(rphy->grf, 0x1031c, 0x000f4240);
		if (ret)
			return ret;
		/* set pready_cnt to 1 and rden_cnt to 0 */
		ret = regmap_write(rphy->grf, 0x1027c, 0x0f0f0100);
		if (ret)
			return ret;

		/* Rterm self calibration */
		reg = readl(rphy->base + 0x10);
		writel(reg & ~BIT(2), rphy->base + 0x10);
		/*
		 * With Rterm disconnected the calibration fails and "rcal trim
		 * done" is set after ~3.5 us.
		 */
		udelay(10);
		if (readl(rphy->base + 0x34) & BIT(4)) {
			dev_dbg(rphy->dev, "Rterm disconnected\n");
		} else {
			ret = readl_poll_timeout(rphy->base + 0x34, rcal,
						 rcal & BIT(4), 100, 600);
			if (ret)
				dev_err(rphy->dev, "Rterm calibration timeout\n");
			else
				reg = (reg & ~(0x0f << 3)) | ((rcal & 0x0f) << 3);
		}
		writel(reg | BIT(2), rphy->base + 0x10);
	} else if (rphy->phy_cfg->reg == 0xff4c8000) {
		/* set pready_cnt to 1 and rden_cnt to 0 */
		ret = regmap_write(rphy->grf, 0x1028c, 0x0f0f0100);
		if (ret)
			return ret;
	}

	return 0;
}

static const struct naneng_usb2phy_cfg rv1126_phy_cfgs[] = {
	{
		.reg		= 0xff4c0000,
		.phy_tuning	= rv1126_usb2phy_tuning,
		.clkout_ctl	= { 0x10230, 14, 14, 0, 1 },
		.port_cfgs	= {
			[USB2PHY_PORT_OTG] = {
				.bypass_otgsuspendm = { 0x10234, 12, 12, 0, 1 },
				.phy_sus = { 0x10230, 8, 0, 0x052, 0x1d5 },
			},
		},
	},
	{
		.reg		= 0xff4c8000,
		.phy_tuning	= rv1126_usb2phy_tuning,
		.clkout_ctl	= { 0x10238, 9, 9, 0, 1 },
		.port_cfgs	= {
			[USB2PHY_PORT_HOST] = {
				.phy_sus = { 0x10238, 3, 0, 0x2, 0x5 },
			},
		},
	},
	{ /* sentinel */ }
};

static const struct of_device_id naneng_usb2phy_dt_match[] = {
	{ .compatible = "rockchip,rv1126-usb2phy", .data = rv1126_phy_cfgs },
	{ }
};
MODULE_DEVICE_TABLE(of, naneng_usb2phy_dt_match);

static struct platform_driver naneng_usb2phy_driver = {
	.probe = naneng_usb2phy_probe,
	.driver = {
		.name = "rockchip-naneng-usb2phy",
		.of_match_table = naneng_usb2phy_dt_match,
	},
};
module_platform_driver(naneng_usb2phy_driver);

MODULE_AUTHOR("Jianing Ren <jianing.ren@rock-chips.com>");
MODULE_DESCRIPTION("Rockchip RV1126 USB 2.0 (Naneng) PHY driver");
MODULE_LICENSE("GPL");
