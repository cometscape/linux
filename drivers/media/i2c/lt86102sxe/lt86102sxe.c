#include "lt86102sxe.h"
#include "lt86102sxe_regs.h"

#define LT86102SXE_VERSION "v1.0.4"

struct lt86102sxe_priv {
    struct i2c_client *client;
    struct gpio_desc *hotplug_gpio;
    struct gpio_desc *reset_gpio;
    struct gpio_desc *pwdn_gpio;
    struct regulator *vcc1v8; // 添加电源管理
    struct regulator *vcc3v3; // 添加电源管理
    struct delayed_work dwork;// 添加延迟工作队列
    struct device_attribute hdmi_state_attr;  // 添加设备属性
    bool hpd_status;
    bool hdmi_out_status;
    int irq;

    /* V4L2 subdev exposing the source-facing EDID via VIDIOC_G/S_EDID */
    struct v4l2_device v4l2_dev;
    struct v4l2_subdev sd;
    struct media_pad pad;
    u8 edid[2 * 128];

    /* Input-lock monitor: enable the output path once HDMI-IN locks. */
    struct delayed_work lock_work;
    struct mutex i2c_lock;	/* serialises paged register access */
    bool output_locked;		/* post-lock output-enable applied */
    u8 last_clk[4];		/* last input-clock (p60 0x35-38) for format-change detect */
};

static ssize_t version_show(struct device *dev,
                                struct device_attribute *attr,
                                char *buf)
{
    return sprintf(buf, "%s\n", LT86102SXE_VERSION);
}

static DEVICE_ATTR_RO(version); // 只读属性

// 添加 sysfs 属性读取函数
static ssize_t hdmi_state_show(struct device *dev,
                                struct device_attribute *attr,
                                char *buf)
{
    struct lt86102sxe_priv *priv = dev_get_drvdata(dev);//0.3版本board开始,HDMI IN默认上拉
    return sprintf(buf, "%s\n", !gpiod_get_value(priv->hotplug_gpio) ? HDMI_STATE_CONNECTED : HDMI_STATE_DISCONNECTED);
}

static DEVICE_ATTR_RO(hdmi_state);  // 只读属性

static ssize_t hdmi_out_show(struct device *dev,
                                struct device_attribute *attr,
                                char *buf) 
{
    struct lt86102sxe_priv *priv = dev_get_drvdata(dev);
    return sprintf(buf, "%s\n", priv->hdmi_out_status ? HDMI_STATE_CONNECTED : HDMI_STATE_DISCONNECTED);
}

//hdmi_out属性状态依赖用户层lt86102sxe_setup写入
static ssize_t hdmi_out_store(struct device *dev,
                               struct device_attribute *attr, const char *buf,
                               size_t count)
{
    struct lt86102sxe_priv *priv = dev_get_drvdata(dev);

    if (0 == strncmp(buf, HDMI_STATE_CONNECTED, count))
    {
        priv->hdmi_out_status = true;
    }
    else if(0 == strncmp(buf, HDMI_STATE_DISCONNECTED, count))
    {
        priv->hdmi_out_status = false;
    }
    else
    {
        priv->hdmi_out_status = false;//默认断开
    }

    return count;
}

static DEVICE_ATTR(hdmi_out, 0664, hdmi_out_show, hdmi_out_store); //可读写属性

static void lt86102sxe_power(struct i2c_client *client, int on)
{
    int ret;

    if (on) {
		ret = pm_runtime_get_sync(&client->dev);
		if (ret < 0) {
			pm_runtime_put_noidle(&client->dev);
		}
	} else {
		pm_runtime_put(&client->dev);
	}
}

/*
 * HDMI splitter bring-up over I2C.
 *
 * Reverse-engineered from the stock userspace tool (/usr/sbin/lt86102sxe_setup)
 * by logging its i2c traffic on an RM10 (2026-12-26). Without this the chip
 * powers up in a default state that routes no video to either output, so HDMI
 * capture (and the loop-out) stay dark. Register/EDID tables live in
 * lt86102sxe_regs.h; reg 0xff selects a page (0x60/0x70).
 */
static int lt86102sxe_write_reg(struct i2c_client *client, u8 reg, u8 val)
{
	u8 buf[2] = { reg, val };
	int ret = i2c_master_send(client, buf, sizeof(buf));

	return ret < 0 ? ret : 0;
}

static int lt86102sxe_write_table(struct i2c_client *client,
				  const struct lt86102sxe_reg *tbl, size_t n)
{
	size_t i;
	int ret;

	for (i = 0; i < n; i++) {
		ret = lt86102sxe_write_reg(client, tbl[i].reg, tbl[i].val);
		if (ret)
			return ret;
	}
	return 0;
}

/* Write one 128-byte EDID block to the chip's EDID RAM (reg base 0x60, auto-inc). */
static int lt86102sxe_write_edid_block(struct i2c_client *client, const u8 *block)
{
	u8 buf[1 + 128];
	int ret;

	buf[0] = 0x60;
	memcpy(&buf[1], block, 128);
	ret = i2c_master_send(client, buf, sizeof(buf));
	return ret < 0 ? ret : 0;
}

#define LT86102SXE_RX_HPD	0x47	/* page 0x60 */
#define LT86102SXE_RX_HPD_ON	0x70
#define LT86102SXE_RX_HPD_OFF	0x30

/* Pulse the control line, as the stock tool does at the end of the setup. */
static void lt86102sxe_hpd_relatch(struct lt86102sxe_priv *priv)
{
	if (!priv->reset_gpio)
		return;
	gpiod_set_value_cansleep(priv->reset_gpio, 0);
	msleep(12);
	gpiod_set_value_cansleep(priv->reset_gpio, 1);
}

/* Drive the hotplug signal to the HDMI source. Called with i2c_lock held. */
static int lt86102sxe_set_hpd(struct lt86102sxe_priv *priv, bool on)
{
	int ret = lt86102sxe_write_reg(priv->client, 0xff, 0x60);	/* page */

	return ret ?: lt86102sxe_write_reg(priv->client, LT86102SXE_RX_HPD,
					   on ? LT86102SXE_RX_HPD_ON :
						LT86102SXE_RX_HPD_OFF);
}

/* Write priv->edid (two 128-byte blocks) into the chip's EDID RAM. */
static int lt86102sxe_program_edid(struct lt86102sxe_priv *priv)
{
	struct i2c_client *client = priv->client;
	int ret;

	ret = lt86102sxe_write_reg(client, 0xff, 0x60);		/* page */
	if (!ret)
		ret = lt86102sxe_write_reg(client, 0x66, 0x07);	/* EDID write enable */
	if (!ret)
		ret = lt86102sxe_write_reg(client, 0x65, 0x00);	/* block 0 offset */
	if (!ret)
		ret = lt86102sxe_write_edid_block(client, &priv->edid[0]);
	if (!ret)
		ret = lt86102sxe_write_reg(client, 0x65, 0x80);	/* block 1 offset */
	if (!ret)
		ret = lt86102sxe_write_edid_block(client, &priv->edid[128]);
	if (!ret)
		ret = lt86102sxe_write_reg(client, 0x66, 0x04);	/* EDID write done: re-enable read-serving to the source */
	return ret;
}

/* Read n bytes starting at reg on the given page. */
static int lt86102sxe_read(struct i2c_client *client, u8 page, u8 reg,
			   u8 *buf, int n)
{
	u8 pg[2] = { 0xff, page };
	int ret;

	ret = i2c_master_send(client, pg, sizeof(pg));
	if (ret < 0)
		return ret;
	ret = i2c_master_send(client, &reg, 1);
	if (ret < 0)
		return ret;
	ret = i2c_master_recv(client, buf, n);
	return ret < 0 ? ret : 0;
}

/*
 * Output-enable sequence applied AFTER the HDMI input locks. The stock
 * userspace daemon only enables the splitter's output path (to the capture
 * bridge and the loop-out) once it polls a non-zero input clock; without this
 * the chip is configured but routes no video to either output. Values are
 * reverse-engineered from the stock tool's I2C trace on a 1080p input.
 *
 * NOTE: the p70 0x28/0x29/0x2a PLL values are for a ~1080p input clock; other
 * input rates may need different values (the stock tool recomputes them). This
 * covers the common 1080p source; extend per-mode if needed.
 */
static const struct lt86102sxe_reg lt86102sxe_output_enable[] = {
	{ 0xff, 0x60 }, { 0x97, 0x5b }, { 0xa7, 0x3b }, { 0xc7, 0x3b },
	{ 0xff, 0x70 }, { 0x28, 0x31 }, { 0x29, 0x18 }, { 0x2a, 0x03 },
			{ 0x2d, 0x00 }, { 0x2e, 0x00 }, { 0x2f, 0x00 },
			{ 0x26, 0x08 }, { 0x26, 0x88 },	/* output enable strobe */
	{ 0xff, 0x60 }, { 0x0b, 0xdf },
};

/*
 * The measured horizontal total moves by one or two from one read to the next.
 * That is not a new format, and the output must not be disturbed for it.
 */
#define LT86102SXE_TOTAL_TOLERANCE	4

static bool lt86102sxe_same_format(const u8 *a, const u8 *b)
{
	int dh = ((a[0] << 8) | a[1]) - ((b[0] << 8) | b[1]);
	int dv = ((a[2] << 8) | a[3]) - ((b[2] << 8) | b[3]);

	return abs(dh) <= LT86102SXE_TOTAL_TOLERANCE &&
	       abs(dv) <= LT86102SXE_TOTAL_TOLERANCE;
}

/*
 * Poll the input timing registers (p60 0x35-0x38: the horizontal and vertical
 * totals, zero without a signal) and (re)enable the output path
 * whenever the input timing starts or changes. The same output-enable block
 * works across all tested input rates (720p..1440p); the chip just needs it
 * re-applied each time the input FORMAT changes, otherwise the output stays
 * configured for the previous resolution and the downstream (capture bridge +
 * loop-out) sees no signal. A format change keeps the clock non-zero (no
 * unlock edge), so we track the totals, not just lock/no-lock. Matches the
 * stock daemon, which polls (a source mode-switch or reboot keeps HPD asserted,
 * so no hotplug IRQ fires) and reconfigures on "vtotal change".
 */
static void lt86102sxe_lock_work(struct work_struct *work)
{
	struct lt86102sxe_priv *priv =
		container_of(to_delayed_work(work), struct lt86102sxe_priv, lock_work);
	u8 clk[4];
	bool locked = false, changed;

	mutex_lock(&priv->i2c_lock);
	if (lt86102sxe_read(priv->client, 0x60, 0x35, clk, sizeof(clk)) == 0) {
		locked = clk[0] || clk[1] || clk[2] || clk[3];
		changed = !lt86102sxe_same_format(clk, priv->last_clk);

		if (locked && (!priv->output_locked || changed)) {
			if (!lt86102sxe_write_table(priv->client,
						    lt86102sxe_output_enable,
						    ARRAY_SIZE(lt86102sxe_output_enable))) {
				dev_info(&priv->client->dev,
					 "HDMI input %s (total %ux%u); output path enabled\n",
					 priv->output_locked ? "format changed" : "locked",
					 (clk[0] << 8) | clk[1],
					 (clk[2] << 8) | clk[3]);
				priv->output_locked = true;
				memcpy(priv->last_clk, clk, sizeof(clk));
			}
		} else if (!locked && priv->output_locked) {
			priv->output_locked = false;
			memset(priv->last_clk, 0, sizeof(priv->last_clk));
			dev_info(&priv->client->dev,
				 "HDMI input lost; will re-enable output on next lock\n");
		}
	}
	mutex_unlock(&priv->i2c_lock);

	schedule_delayed_work(&priv->lock_work,
			      msecs_to_jiffies(locked ? 1000 : 500));
}

static int lt86102sxe_configure(struct lt86102sxe_priv *priv)
{
	struct i2c_client *client = priv->client;
	struct device *dev = &client->dev;
	int ret;

	/*
	 * gpio136/PA7 control line (reset/HPD-gate): held low while we (re)write
	 * the config, raised so the HDMI source re-reads the EDID. Timing mirrors
	 * the stock tool's observed sequence.
	 */
	if (priv->reset_gpio) {
		gpiod_set_value_cansleep(priv->reset_gpio, 1);
		usleep_range(1000, 2000);
		gpiod_set_value_cansleep(priv->reset_gpio, 0);	/* assert */
		msleep(110);
		gpiod_set_value_cansleep(priv->reset_gpio, 1);	/* release */
		usleep_range(5000, 8000);
	}

	ret = lt86102sxe_write_table(client, lt86102sxe_init_pre,
				     ARRAY_SIZE(lt86102sxe_init_pre));
	if (ret)
		goto err;

	/* EDID: block 0 at offset 0x00, block 1 at offset 0x80 (reg 0x65). */
	ret = lt86102sxe_write_edid_block(client, &priv->edid[0]);
	if (ret)
		goto err;
	ret = lt86102sxe_write_reg(client, 0x65, 0x80);
	if (ret)
		goto err;
	ret = lt86102sxe_write_edid_block(client, &priv->edid[128]);
	if (ret)
		goto err;

	ret = lt86102sxe_write_table(client, lt86102sxe_init_post,
				     ARRAY_SIZE(lt86102sxe_init_post));
	if (ret)
		goto err;

	/* Final re-latch pulse so the source picks up the freshly-written EDID. */
	lt86102sxe_hpd_relatch(priv);

	/* Pre-lock config restored; let the poll re-enable the output on lock. */
	priv->output_locked = false;
	priv->hdmi_out_status = true;
	dev_info(dev, "LT86102SXE configured (%zu+%zu regs + 256B EDID)\n",
		 ARRAY_SIZE(lt86102sxe_init_pre), ARRAY_SIZE(lt86102sxe_init_post));
	return 0;

err:
	dev_err(dev, "LT86102SXE i2c config failed: %d\n", ret);
	return ret;
}

/*
 * V4L2 EDID interface.
 *
 * The splitter owns the EDID the HDMI *source* reads, so userspace (kvmd)
 * drives the policy via the standard VIDIOC_G/S_EDID ioctls on this subdev's
 * node: S_EDID to override (e.g. force a resolution) or to re-apply a display's
 * EDID for "inherit" mode, G_EDID to read back the current EDID. G_EDID returns
 * the driver's cached copy (the chip's EDID RAM is write-oriented).
 */
static int lt86102sxe_get_edid(struct v4l2_subdev *sd, struct v4l2_edid *edid)
{
	struct lt86102sxe_priv *priv =
		container_of(sd, struct lt86102sxe_priv, sd);

	if (edid->pad != 0)
		return -EINVAL;
	if (edid->start_block == 0 && edid->blocks == 0) {
		edid->blocks = 2;	/* query: number of blocks available */
		return 0;
	}
	if (edid->start_block >= 2)
		return -EINVAL;
	if (edid->start_block + edid->blocks > 2)
		edid->blocks = 2 - edid->start_block;
	memcpy(edid->edid, &priv->edid[edid->start_block * 128],
	       edid->blocks * 128);
	return 0;
}

static int lt86102sxe_set_edid(struct v4l2_subdev *sd, struct v4l2_edid *edid)
{
	struct lt86102sxe_priv *priv =
		container_of(sd, struct lt86102sxe_priv, sd);
	int ret;

	if (edid->pad != 0 || edid->start_block != 0)
		return -EINVAL;
	if (edid->blocks > 2) {
		edid->blocks = 2;	/* report our limit to userspace */
		return -E2BIG;
	}
	if (edid->blocks == 0) {
		/* Disable: drop HPD so the source sees an unplug. */
		mutex_lock(&priv->i2c_lock);
		ret = lt86102sxe_set_hpd(priv, false);
		mutex_unlock(&priv->i2c_lock);
		return ret;
	}

	/* Chip RAM is two blocks; zero-pad a single-block EDID. */
	memset(priv->edid, 0, sizeof(priv->edid));
	memcpy(priv->edid, edid->edid, edid->blocks * 128);

	/* Serialise paged I2C against the input-lock poll work. */
	mutex_lock(&priv->i2c_lock);
	ret = lt86102sxe_set_hpd(priv, false);
	if (!ret)
		ret = lt86102sxe_program_edid(priv);
	/* A source may ignore HPD being low for less than 100 ms. */
	msleep(150);
	if (!ret)
		ret = lt86102sxe_set_hpd(priv, true);
	/* The input re-locks after this; enable the output again then. */
	priv->output_locked = false;
	mutex_unlock(&priv->i2c_lock);
	return ret;
}

static const struct v4l2_subdev_pad_ops lt86102sxe_pad_ops = {
	.get_edid = lt86102sxe_get_edid,
	.set_edid = lt86102sxe_set_edid,
};

static const struct v4l2_subdev_ops lt86102sxe_subdev_ops = {
	.pad = &lt86102sxe_pad_ops,
};

static int lt86102sxe_register_subdev(struct lt86102sxe_priv *priv)
{
	struct i2c_client *client = priv->client;
	struct v4l2_subdev *sd = &priv->sd;
	int ret;

	ret = v4l2_device_register(&client->dev, &priv->v4l2_dev);
	if (ret)
		return ret;

	v4l2_subdev_init(sd, &lt86102sxe_subdev_ops);
	sd->dev = &client->dev;
	sd->owner = THIS_MODULE;
	v4l2_set_subdevdata(sd, client);
	sd->flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	snprintf(sd->name, sizeof(sd->name), "lt86102sxe %s",
		 dev_name(&client->dev));

	priv->pad.flags = MEDIA_PAD_FL_SINK;
	sd->entity.function = MEDIA_ENT_F_IF_VID_DECODER;
	ret = media_entity_pads_init(&sd->entity, 1, &priv->pad);
	if (ret)
		goto err_dev;

	ret = v4l2_device_register_subdev(&priv->v4l2_dev, sd);
	if (ret)
		goto err_entity;

	ret = v4l2_device_register_subdev_nodes(&priv->v4l2_dev);
	if (ret)
		goto err_subdev;

	return 0;

err_subdev:
	v4l2_device_unregister_subdev(sd);
err_entity:
	media_entity_cleanup(&sd->entity);
err_dev:
	v4l2_device_unregister(&priv->v4l2_dev);
	return ret;
}

static void lt86102sxe_unregister_subdev(struct lt86102sxe_priv *priv)
{
	v4l2_device_unregister_subdev(&priv->sd);
	media_entity_cleanup(&priv->sd.entity);
	v4l2_device_unregister(&priv->v4l2_dev);
}

static void trigger_uevent(struct i2c_client *client, bool connected) {
    // char *envp[] = {
    //     connected ? "HDMI_STATE=connected" : "HDMI_STATE=disconnected",
    //     NULL
    // };

    // kobject_uevent_env(&client->dev.kobj, connected ? KOBJ_ADD : KOBJ_REMOVE, envp);
    kobject_uevent(&client->dev.kobj, connected ? KOBJ_ADD : KOBJ_REMOVE);
    dev_info(&client->dev, "Sending HDMI %s event\n",
             connected ? "connect" : "disconnect");
}

//防抖工作队列处理函数
static void lt86102sxe_hotplug_work_func(struct work_struct *work)
{
    struct lt86102sxe_priv *priv = container_of(work, struct lt86102sxe_priv, 
                                               dwork.work);
    bool hotplug = gpiod_get_value(priv->hotplug_gpio);

    if (hotplug != priv->hpd_status) {
        trigger_uevent(priv->client, !hotplug);//0.3版本board开始,HDMI IN默认上拉
        priv->hpd_status = hotplug;
        lt86102sxe_power(priv->client, !priv->hpd_status);
    }
}

/* HPD中断处理 */
static irqreturn_t plugin_detect_irq_handler(int irq, void *dev_id)
{
    struct lt86102sxe_priv *priv = dev_id;

    bool current_state = gpiod_get_value(priv->hotplug_gpio);

    // 取消之前的延时工作（如果有）
    cancel_delayed_work(&priv->dwork);
    // 延时执行防抖处理
    schedule_delayed_work(&priv->dwork, 
        msecs_to_jiffies(current_state ? HPD_PLUG_IN_DEBOUNCE_MS : 
                                       HPD_PLUG_OUT_DEBOUNCE_MS));

    // if(!priv->hpd_status)
    // {
    //     trigger_uevent(priv->client, gpiod_get_value(priv->hotplug_gpio));
    //     priv->hpd_status = true;
    // }

    return IRQ_HANDLED;
}

/* Probe函数 */
static int lt86102sxe_probe(struct i2c_client *client)
{
    struct device *dev = &client->dev;
    struct lt86102sxe_priv *priv;
    bool hotplug;
    int ret;

    dev_info(dev, "LT86102SXE probe\n");
    dev_info(dev, "version: %s", LT86102SXE_VERSION);

    priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
    if (!priv)
        return -ENOMEM;

    priv->client = client;
    i2c_set_clientdata(client, priv);

    // 获取 pwdn-gpios
    // priv->pwdn_gpio = devm_gpiod_get_optional(dev, "pwdn", GPIOD_OUT_HIGH);
    // if (IS_ERR(priv->pwdn_gpio)) {
    //     ret = PTR_ERR(priv->pwdn_gpio);
    //     dev_err(dev, "Failed to get pwdn GPIO: %d\n", ret);
    //     return ret;
    // }

    //0.3版本board开始使用gpio电源管理
    priv->vcc1v8 = devm_regulator_get(&client->dev, "vcc18");
    if (IS_ERR(priv->vcc1v8)) {
      ret = PTR_ERR(priv->vcc1v8);
      dev_err(dev, "Failed to get vcc1v8 regulator: %d\n", ret);
      return ret;
    }

    if (regulator_enable(priv->vcc1v8)) {
        dev_err(&client->dev, "Failed to enable 1.8V supply");
        return -EIO;
    }

    ret = regulator_set_voltage(priv->vcc1v8, 1800000, 1800000);
    if (ret)
        dev_warn(dev, "vcc1v8 voltage set failed: %d\n", ret);
    dev_info(dev, "vcc1v8 regulator enabled successfully\n");

    msleep(1); // 3.3V启动比1.8晚1ms

    priv->vcc3v3 = devm_regulator_get(&client->dev, "vcc33");
    if (IS_ERR(priv->vcc3v3)) {
        ret = PTR_ERR(priv->vcc3v3);
        dev_err(dev, "Failed to get vcc3v3 regulator: %d\n", ret);
        return ret;
    }

    if (regulator_enable(priv->vcc3v3)) {
        dev_err(&client->dev, "Failed to enable 3.3V supply");
        return -EIO;
    }
    ret = regulator_set_voltage(priv->vcc3v3, 3300000, 3300000);
    if (ret)
        dev_warn(dev, "vcc3v3 voltage set failed: %d\n", ret);
    dev_info(dev, "vcc3v3 regulator enabled successfully\n");

    priv->hotplug_gpio = devm_gpiod_get(dev, "hotplug", GPIOD_IN); // ACTIVE_HIGH
    if (IS_ERR(priv->hotplug_gpio)) {
        ret = PTR_ERR(priv->hotplug_gpio);
        dev_err(dev, "Failed to get hotplug GPIO: %d\n", ret);
        return ret;
    }

    /* reset/HPD-gate control line (gpio4 PA7); optional for boards without it */
    priv->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
    if (IS_ERR(priv->reset_gpio)) {
        ret = PTR_ERR(priv->reset_gpio);
        dev_err(dev, "Failed to get reset GPIO: %d\n", ret);
        return ret;
    }

    /*
     * Always seed a valid default (1080p) EDID and program the splitter at
     * probe, regardless of whether a sink is attached to the HDMI loop-out.
     * We own the source-facing EDID, so the HDMI source always sees a usable
     * EDID and capture works even with nothing plugged into the output.
     * Userspace "inherit" policy (copying an attached display's EDID) layers
     * on top via S_EDID; it must fall back to this default when no sink is
     * present rather than leaving the source-facing EDID cleared.
     * (RE'd from the stock userspace tool.)
     */
    mutex_init(&priv->i2c_lock);
    memcpy(priv->edid, lt86102sxe_edid, sizeof(priv->edid));
    lt86102sxe_configure(priv);

    /* Expose the source-facing EDID over V4L2 (VIDIOC_G/S_EDID). */
    ret = lt86102sxe_register_subdev(priv);
    if (ret)
        dev_err(dev, "Failed to register EDID subdev: %d\n", ret);

    // 初始化延迟工作队列
    INIT_DELAYED_WORK(&priv->dwork, lt86102sxe_hotplug_work_func);

    /* Monitor for HDMI-IN lock and enable the output path when it locks. */
    INIT_DELAYED_WORK(&priv->lock_work, lt86102sxe_lock_work);
    schedule_delayed_work(&priv->lock_work, msecs_to_jiffies(500));

    hotplug = gpiod_get_value(priv->hotplug_gpio);
    dev_info(dev, "hotplug Status: %s[%d]\n",
             !hotplug ? "Connected" : "Disconnected", hotplug);
    trigger_uevent(client, !hotplug); // 0.3版本board开始,HDMI IN默认上拉
    priv->hpd_status = hotplug;

    // 创建持久化的 sysfs 属性
    if(device_create_file(&client->dev, &dev_attr_version))
    {
        dev_err(dev, "Failed to create version sysfs file\n");
    }

    if(device_create_file(&client->dev, &dev_attr_hdmi_state))
    {
        dev_err(dev, "Failed to create hdmi_state sysfs file\n");
    }

    if(device_create_file(&client->dev, &dev_attr_hdmi_out))
    {
        dev_err(dev, "Failed to create hdmi_out sysfs file\n");
    }
    
    /* 注册中断 */
    priv->irq = gpiod_to_irq(priv->hotplug_gpio);
    ret = devm_request_threaded_irq(dev, priv->irq, NULL,
                                    plugin_detect_irq_handler,
                                    IRQF_ONESHOT | IRQF_TRIGGER_RISING | IRQF_TRIGGER_FALLING,
                                    DRIVER_NAME, priv);

    // 使能设备的电源管理运行时
    pm_runtime_set_active(dev);
    pm_runtime_enable(dev);
    pm_runtime_idle(dev);

    if(!priv->hpd_status)
        lt86102sxe_power(client, !priv->hpd_status);
    dev_info(dev, "LT86102SXE probed successfully\n");

    return 0;
}

/* Remove函数 */
static void lt86102sxe_remove(struct i2c_client *client)
{
    struct lt86102sxe_priv *priv = i2c_get_clientdata(client);
    struct device *dev = &client->dev;

    lt86102sxe_unregister_subdev(priv);

    cancel_delayed_work_sync(&priv->lock_work);
    cancel_delayed_work_sync(&priv->dwork);
    mutex_destroy(&priv->i2c_lock);

    device_remove_file(dev, &dev_attr_version);

    device_remove_file(dev, &dev_attr_hdmi_state);

    device_remove_file(dev, &dev_attr_hdmi_out);

    pm_runtime_get_sync(dev);
    // 禁用设备的电源管理运行时
    pm_runtime_disable(dev);

    regulator_disable(priv->vcc1v8);
    regulator_disable(priv->vcc3v3);
    dev_info(dev, "vcc1v8 and vcc3v3 regulators disabled successfully\n");
    
    dev_info(dev, "LT86102SXE remove successfully\n");
}

/* 设备树匹配表 */
static const struct of_device_id lt86102sxe_of_match[] = {
    { .compatible = "lontium,lt86102sxe" },
    { }
};
MODULE_DEVICE_TABLE(of, lt86102sxe_of_match);

/* I2C设备ID表 */
static const struct i2c_device_id lt86102sxe_id[] = {
    { "lt86102sxe", 0 },
    { }
};
MODULE_DEVICE_TABLE(i2c, lt86102sxe_id);

static struct i2c_driver lt86102sxe_driver = {
    .driver = {
        .name = DRIVER_NAME,
        .of_match_table = lt86102sxe_of_match,
    },
    .probe = lt86102sxe_probe,
    .remove = lt86102sxe_remove,
    .id_table = lt86102sxe_id,
};

module_i2c_driver(lt86102sxe_driver);

MODULE_DESCRIPTION("lontium, lt86102sxe HDMI Controller Driver");
MODULE_LICENSE("GPL v2");
