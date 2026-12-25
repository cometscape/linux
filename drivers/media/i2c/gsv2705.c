// SPDX-License-Identifier: GPL-2.0
/*
 * GScoolink GSV2705 4-in/1-out HDMI 2.0 switch driver.
 *
 * The GSV2705 is a 4:1 HDMI 2.0 switch with an embedded RISC-V MCU, used as
 * the input selector on the GL.iNet Comet RM4PE ("Comet X") 4-port KVM.  The
 * host selects an input and reads status over I2C using a simple fixed-page
 * "mailbox" protocol; a companion RS2274 USB 2:1/4:1 mux (driven by this
 * driver's SEL/OE GPIOs) and per-port USB power/detect GPIOs route the USB
 * peripheral path to follow the selected HDMI input.
 *
 * The I2C register protocol implemented here is hardware-interface
 * documentation, independently reverse-engineered and published under the MIT
 * license by Elias Puurunen / Tractus Events
 * (https://github.com/tractusevents/cometx-hdmi-persistence).  This is an
 * original, clean-room implementation written from that documented protocol.
 *
 * Wire protocol (I2C, 7-bit address from DT, typically 0x58):
 *   write: single message [0xff, reg_lo, data]
 *   read:  write [0xff, reg_lo], repeated START, read one byte
 * Only the 0xffXX mailbox page is used.
 */

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/property.h>
#include <linux/slab.h>
#include <linux/sysfs.h>

#define GSV2705_NUM_INPUTS		4

/* Mailbox registers (low byte of the 0xffXX page). */
#define GSV2705_REG_HEARTBEAT		0x04	/* 0x5a: pause; 0x00: resume */
#define GSV2705_REG_CHANNEL		0x05	/* write input+1 (1=A..4=D) */
#define GSV2705_REG_STATUS		0x07	/* lo nibble: present; hi: feedback */
#define GSV2705_REG_CHIP_ID_HI		0x3c
#define GSV2705_REG_CHIP_ID_LO		0x3d
#define GSV2705_REG_VERSION_MAJOR	0x3e
#define GSV2705_REG_VERSION_MINOR	0x3f

#define GSV2705_CHIP_ID			0x2705

/* ff07 status bits, per input i (0..3). */
#define GSV2705_STATUS_PRESENT(i)	BIT(i)		/* RX 5V detected */
#define GSV2705_STATUS_SELECTED(i)	BIT((i) + 4)	/* HPD-related feedback */

struct gsv2705 {
	struct i2c_client *client;
	struct mutex lock;		/* serializes I2C mailbox access */

	/* HDMI switch control. */
	struct gpio_descs *sel;		/* RS2274 USB-mux select (2 lines) */
	struct gpio_desc *oe;		/* RS2274 output enable */
	struct gpio_desc *hdmi_en;	/* HDMI 5V enable */
	struct gpio_desc *reset;	/* GSV2705 reset (active low in DT) */
	struct gpio_desc *pwdn;
	struct gpio_desc *pwdnn;

	/* USB routing. */
	struct gpio_descs *usb_host;		/* per-port host power (4) */
	struct gpio_descs *usb_otg_detect;	/* per-port OTG detect (4) */
	struct gpio_descs *usb_local_host;
	struct gpio_desc *usb_host_hub_reset;
	struct gpio_desc *usb_otg_hub_reset;

	int channel;			/* cached selected input, 0..3 */
	u8 version_major;
	u8 version_minor;
};

/* --- I2C mailbox helpers ------------------------------------------------- */

static int gsv2705_write(struct gsv2705 *gsv, u8 reg, u8 val)
{
	struct i2c_client *client = gsv->client;
	u8 buf[3] = { 0xff, reg, val };
	int ret;

	ret = i2c_master_send(client, buf, sizeof(buf));
	if (ret < 0) {
		dev_err(&client->dev, "write reg ff%02x failed: %d\n", reg, ret);
		return ret;
	}
	if (ret != sizeof(buf))
		return -EIO;
	return 0;
}

static int gsv2705_read(struct gsv2705 *gsv, u8 reg, u8 *val)
{
	struct i2c_client *client = gsv->client;
	u8 addr[2] = { 0xff, reg };
	struct i2c_msg msgs[2] = {
		{
			.addr = client->addr,
			.flags = 0,
			.len = sizeof(addr),
			.buf = addr,
		}, {
			.addr = client->addr,
			.flags = I2C_M_RD,
			.len = 1,
			.buf = val,
		},
	};
	int ret;

	ret = i2c_transfer(client->adapter, msgs, ARRAY_SIZE(msgs));
	if (ret < 0) {
		dev_err(&client->dev, "read reg ff%02x failed: %d\n", reg, ret);
		return ret;
	}
	if (ret != ARRAY_SIZE(msgs))
		return -EIO;
	return 0;
}

/* Program the RS2274 USB mux select lines to match input n (0..3). */
static void gsv2705_set_sel(struct gsv2705 *gsv, int n)
{
	if (!gsv->sel || gsv->sel->ndescs < 2)
		return;
	gpiod_set_value_cansleep(gsv->sel->desc[0], n & 1);		/* SEL0 = LSB */
	gpiod_set_value_cansleep(gsv->sel->desc[1], (n >> 1) & 1);	/* SEL1 = MSB */
}

/* Power the back-port USB host for input n only; disable the other ports. */
static void gsv2705_set_usb_host(struct gsv2705 *gsv, int n)
{
	int i;

	if (!gsv->usb_host)
		return;
	for (i = 0; i < gsv->usb_host->ndescs; i++)
		gpiod_set_value_cansleep(gsv->usb_host->desc[i], i == n);
}

/*
 * Select HDMI input n (0..3): move every per-port peripheral (USB data-path
 * mux and back-port host power) to follow the input, then issue the MCU
 * request.  This is the single atomic "switch the KVM to target n" primitive;
 * callers (sysfs, and in turn kvmd / the panel / the side button) only pick n.
 */
static int gsv2705_switch_channel(struct gsv2705 *gsv, int n)
{
	int ret;

	if (n < 0 || n >= GSV2705_NUM_INPUTS)
		return -EINVAL;

	gsv2705_set_sel(gsv, n);
	gsv2705_set_usb_host(gsv, n);

	mutex_lock(&gsv->lock);
	ret = gsv2705_write(gsv, GSV2705_REG_CHANNEL, n + 1);
	gsv->channel = n;	/* cached like the vendor driver, even on error */
	mutex_unlock(&gsv->lock);

	return ret;
}

static int gsv2705_check_chip_id(struct gsv2705 *gsv)
{
	u8 hi, lo;
	int ret;
	u16 id;

	ret = gsv2705_read(gsv, GSV2705_REG_CHIP_ID_LO, &lo);
	if (ret)
		return ret;
	ret = gsv2705_read(gsv, GSV2705_REG_CHIP_ID_HI, &hi);
	if (ret)
		return ret;

	id = (hi << 8) | lo;
	if (id != GSV2705_CHIP_ID) {
		dev_err(&gsv->client->dev, "bad chip id 0x%04x (expected 0x%04x)\n",
			id, GSV2705_CHIP_ID);
		return -ENODEV;
	}
	return 0;
}

static int gsv2705_read_version(struct gsv2705 *gsv)
{
	u8 major, minor;
	int ret;

	ret = gsv2705_read(gsv, GSV2705_REG_VERSION_MAJOR, &major);
	if (ret)
		return ret;
	ret = gsv2705_read(gsv, GSV2705_REG_VERSION_MINOR, &minor);
	if (ret)
		return ret;

	/* 0000 and ffff both mean the MCU firmware is not running. */
	if ((major == 0x00 && minor == 0x00) ||
	    (major == 0xff && minor == 0xff)) {
		dev_err(&gsv->client->dev, "invalid firmware version %u.%u\n",
			major, minor);
		return -ENODEV;
	}

	gsv->version_major = major;
	gsv->version_minor = minor;
	return 0;
}

static void gsv2705_hw_reset(struct gsv2705 *gsv)
{
	if (!gsv->reset)
		return;
	gpiod_set_value_cansleep(gsv->reset, 1);	/* assert (active low) */
	usleep_range(10000, 11000);
	gpiod_set_value_cansleep(gsv->reset, 0);	/* deassert */
	msleep(50);
}

/* --- sysfs: HDMI switch -------------------------------------------------- */

static ssize_t channel_show(struct device *dev,
			    struct device_attribute *attr, char *buf)
{
	struct gsv2705 *gsv = dev_get_drvdata(dev);

	return sysfs_emit(buf, "Current Channel : %d\n", gsv->channel);
}

static ssize_t channel_store(struct device *dev, struct device_attribute *attr,
			     const char *buf, size_t count)
{
	struct gsv2705 *gsv = dev_get_drvdata(dev);
	int n, ret;

	ret = kstrtoint(buf, 0, &n);
	if (ret)
		return ret;
	ret = gsv2705_switch_channel(gsv, n);
	if (ret)
		return ret;
	/* Wake pollers (kvmd / panel / LED) watching the active target. */
	sysfs_notify(&dev->kobj, NULL, "channel");
	dev_dbg(dev, "switch to channel %d\n", n);
	return count;
}
static DEVICE_ATTR_RW(channel);

static ssize_t version_show(struct device *dev,
			    struct device_attribute *attr, char *buf)
{
	struct gsv2705 *gsv = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u.%u\n", gsv->version_major, gsv->version_minor);
}
static DEVICE_ATTR_RO(version);

static ssize_t hdmi_status_show(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	struct gsv2705 *gsv = dev_get_drvdata(dev);
	int ret, i, len = 0;
	u8 status;

	mutex_lock(&gsv->lock);
	ret = gsv2705_read(gsv, GSV2705_REG_STATUS, &status);
	mutex_unlock(&gsv->lock);
	if (ret)
		return ret;

	for (i = 0; i < GSV2705_NUM_INPUTS; i++) {
		bool present = status & GSV2705_STATUS_PRESENT(i);
		bool selected = status & GSV2705_STATUS_SELECTED(i);

		len += sysfs_emit_at(buf, len, "HDMI_%c : %s%s\n",
				     'A' + i,
				     present ? "Connected" : "Disconnected",
				     selected ? " [SELECTED]" : "");
	}
	return len;
}
static DEVICE_ATTR_RO(hdmi_status);

static ssize_t hdmi_enable_show(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	struct gsv2705 *gsv = dev_get_drvdata(dev);
	int val = gsv->hdmi_en ? gpiod_get_value_cansleep(gsv->hdmi_en) : 0;

	return sysfs_emit(buf, "%s\n", val ? "Enable" : "Disable");
}

static ssize_t hdmi_enable_store(struct device *dev,
				 struct device_attribute *attr,
				 const char *buf, size_t count)
{
	struct gsv2705 *gsv = dev_get_drvdata(dev);
	bool enable;
	int ret;

	ret = kstrtobool(buf, &enable);
	if (ret)
		return ret;
	if (gsv->hdmi_en)
		gpiod_set_value_cansleep(gsv->hdmi_en, enable);
	return count;
}
static DEVICE_ATTR_RW(hdmi_enable);

static ssize_t gsv2705_reset_store(struct device *dev,
				   struct device_attribute *attr,
				   const char *buf, size_t count)
{
	struct gsv2705 *gsv = dev_get_drvdata(dev);
	bool do_reset;
	int ret;

	ret = kstrtobool(buf, &do_reset);
	if (ret)
		return ret;
	if (do_reset)
		gsv2705_hw_reset(gsv);
	return count;
}
static DEVICE_ATTR_WO(gsv2705_reset);

/* --- sysfs: USB routing -------------------------------------------------- */

static void gsv2705_pulse_reset(struct gpio_desc *gpio)
{
	if (!gpio)
		return;
	gpiod_set_value_cansleep(gpio, 1);
	usleep_range(10000, 11000);
	gpiod_set_value_cansleep(gpio, 0);
}

static ssize_t host_hub_reset_store(struct device *dev,
				    struct device_attribute *attr,
				    const char *buf, size_t count)
{
	struct gsv2705 *gsv = dev_get_drvdata(dev);
	bool v;

	if (kstrtobool(buf, &v))
		return -EINVAL;
	if (v)
		gsv2705_pulse_reset(gsv->usb_host_hub_reset);
	return count;
}
static DEVICE_ATTR_WO(host_hub_reset);

static ssize_t otg_hub_reset_store(struct device *dev,
				   struct device_attribute *attr,
				   const char *buf, size_t count)
{
	struct gsv2705 *gsv = dev_get_drvdata(dev);
	bool v;

	if (kstrtobool(buf, &v))
		return -EINVAL;
	if (v)
		gsv2705_pulse_reset(gsv->usb_otg_hub_reset);
	return count;
}
static DEVICE_ATTR_WO(otg_hub_reset);

static ssize_t usb_host_channel_show(struct device *dev,
				     struct device_attribute *attr, char *buf)
{
	struct gsv2705 *gsv = dev_get_drvdata(dev);

	return sysfs_emit(buf, "Current Channel : %d\n", gsv->channel);
}
static DEVICE_ATTR_RO(usb_host_channel);

static ssize_t usb_host_power_show(struct device *dev,
				   struct device_attribute *attr, char *buf)
{
	struct gsv2705 *gsv = dev_get_drvdata(dev);
	int i, len = 0;

	for (i = 0; i < GSV2705_NUM_INPUTS; i++) {
		int on = (gsv->usb_host && i < gsv->usb_host->ndescs) ?
			gpiod_get_value_cansleep(gsv->usb_host->desc[i]) : 0;

		len += sysfs_emit_at(buf, len, "USB_HOST_%d : %s\n",
				     i, on ? "poweron" : "poweroff");
	}
	return len;
}
static DEVICE_ATTR_RO(usb_host_power);

static ssize_t usb_host_status_show(struct device *dev,
				    struct device_attribute *attr, char *buf)
{
	struct gsv2705 *gsv = dev_get_drvdata(dev);
	int i, len = 0;

	for (i = 0; i < GSV2705_NUM_INPUTS; i++) {
		int on = (gsv->usb_host && i < gsv->usb_host->ndescs) ?
			gpiod_get_value_cansleep(gsv->usb_host->desc[i]) : 0;

		len += sysfs_emit_at(buf, len, "USB_HOST_%c : %s\n",
				     'A' + i, on ? "Enable" : "Disable");
	}
	return len;
}
static DEVICE_ATTR_RO(usb_host_status);

static ssize_t usb_local_host_show(struct device *dev,
				   struct device_attribute *attr, char *buf)
{
	struct gsv2705 *gsv = dev_get_drvdata(dev);
	int i, len = 0;

	if (!gsv->usb_local_host)
		return sysfs_emit(buf, "\n");

	for (i = 0; i < gsv->usb_local_host->ndescs; i++) {
		if (gpiod_get_value_cansleep(gsv->usb_local_host->desc[i]))
			len += sysfs_emit_at(buf, len,
					     "USB_LOCAL_HOST%d : Enable\n", i);
	}
	return len;
}
static DEVICE_ATTR_RO(usb_local_host);

static ssize_t usb_otg_status_show(struct device *dev,
				   struct device_attribute *attr, char *buf)
{
	struct gsv2705 *gsv = dev_get_drvdata(dev);
	int i, len = 0;

	for (i = 0; i < GSV2705_NUM_INPUTS; i++) {
		int det = (gsv->usb_otg_detect && i < gsv->usb_otg_detect->ndescs) ?
			gpiod_get_value_cansleep(gsv->usb_otg_detect->desc[i]) : 0;

		len += sysfs_emit_at(buf, len, "USB_OTG_%c : %s\n",
				     'A' + i, det ? "Connected" : "Disconnected");
	}
	return len;
}
static DEVICE_ATTR_RO(usb_otg_status);

static ssize_t rs2274_status_show(struct device *dev,
				  struct device_attribute *attr, char *buf)
{
	struct gsv2705 *gsv = dev_get_drvdata(dev);
	int oe = gsv->oe ? gpiod_get_value_cansleep(gsv->oe) : 0;
	int sel0 = 0, sel1 = 0;

	if (gsv->sel && gsv->sel->ndescs >= 2) {
		sel0 = gpiod_get_value_cansleep(gsv->sel->desc[0]);
		sel1 = gpiod_get_value_cansleep(gsv->sel->desc[1]);
	}
	return sysfs_emit(buf, "OE: %s\nSEL1: %d\nSEL0: %d\n",
			  oe ? "Enable" : "Disable", sel1, sel0);
}
static DEVICE_ATTR_RO(rs2274_status);

static struct attribute *gsv2705_attrs[] = {
	&dev_attr_channel.attr,
	&dev_attr_version.attr,
	&dev_attr_hdmi_status.attr,
	&dev_attr_hdmi_enable.attr,
	&dev_attr_gsv2705_reset.attr,
	&dev_attr_host_hub_reset.attr,
	&dev_attr_otg_hub_reset.attr,
	&dev_attr_usb_host_channel.attr,
	&dev_attr_usb_host_power.attr,
	&dev_attr_usb_host_status.attr,
	&dev_attr_usb_local_host.attr,
	&dev_attr_usb_otg_status.attr,
	&dev_attr_rs2274_status.attr,
	NULL,
};
ATTRIBUTE_GROUPS(gsv2705);

/* --- probe --------------------------------------------------------------- */

static int gsv2705_acquire_gpios(struct gsv2705 *gsv)
{
	struct device *dev = &gsv->client->dev;

	gsv->reset = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(gsv->reset))
		return dev_err_probe(dev, PTR_ERR(gsv->reset), "reset gpio\n");

	/* Both PWDN lines asserted high to enable the MCU (see gsv2705_probe). */
	gsv->pwdn = devm_gpiod_get_optional(dev, "pwdn", GPIOD_OUT_HIGH);
	if (IS_ERR(gsv->pwdn))
		return dev_err_probe(dev, PTR_ERR(gsv->pwdn), "pwdn gpio\n");

	gsv->pwdnn = devm_gpiod_get_optional(dev, "pwdnn", GPIOD_OUT_HIGH);
	if (IS_ERR(gsv->pwdnn))
		return dev_err_probe(dev, PTR_ERR(gsv->pwdnn), "pwdnn gpio\n");

	gsv->hdmi_en = devm_gpiod_get_optional(dev, "hdmi_en", GPIOD_OUT_LOW);
	if (IS_ERR(gsv->hdmi_en))
		return dev_err_probe(dev, PTR_ERR(gsv->hdmi_en), "hdmi_en gpio\n");

	gsv->oe = devm_gpiod_get_optional(dev, "oe", GPIOD_OUT_LOW);
	if (IS_ERR(gsv->oe))
		return dev_err_probe(dev, PTR_ERR(gsv->oe), "oe gpio\n");

	gsv->sel = devm_gpiod_get_array_optional(dev, "sel", GPIOD_OUT_LOW);
	if (IS_ERR(gsv->sel))
		return dev_err_probe(dev, PTR_ERR(gsv->sel), "sel gpios\n");

	gsv->usb_host = devm_gpiod_get_array_optional(dev, "usb_host",
						      GPIOD_OUT_LOW);
	if (IS_ERR(gsv->usb_host))
		return dev_err_probe(dev, PTR_ERR(gsv->usb_host), "usb_host gpios\n");

	gsv->usb_otg_detect = devm_gpiod_get_array_optional(dev, "usb_otg_detect",
							    GPIOD_IN);
	if (IS_ERR(gsv->usb_otg_detect))
		return dev_err_probe(dev, PTR_ERR(gsv->usb_otg_detect),
				     "usb_otg_detect gpios\n");

	gsv->usb_local_host = devm_gpiod_get_array_optional(dev, "usb_local_host",
							    GPIOD_OUT_LOW);
	if (IS_ERR(gsv->usb_local_host))
		return dev_err_probe(dev, PTR_ERR(gsv->usb_local_host),
				     "usb_local_host gpios\n");

	gsv->usb_host_hub_reset = devm_gpiod_get_optional(dev, "usb_host_hub_reset",
							  GPIOD_OUT_LOW);
	if (IS_ERR(gsv->usb_host_hub_reset))
		return dev_err_probe(dev, PTR_ERR(gsv->usb_host_hub_reset),
				     "usb_host_hub_reset gpio\n");

	gsv->usb_otg_hub_reset = devm_gpiod_get_optional(dev, "usb_otg_hub_reset",
							 GPIOD_OUT_LOW);
	if (IS_ERR(gsv->usb_otg_hub_reset))
		return dev_err_probe(dev, PTR_ERR(gsv->usb_otg_hub_reset),
				     "usb_otg_hub_reset gpio\n");

	return 0;
}

static int gsv2705_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct gsv2705 *gsv;
	int ret, tries;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C))
		return -EOPNOTSUPP;

	gsv = devm_kzalloc(dev, sizeof(*gsv), GFP_KERNEL);
	if (!gsv)
		return -ENOMEM;

	gsv->client = client;
	mutex_init(&gsv->lock);
	i2c_set_clientdata(client, gsv);
	dev_set_drvdata(dev, gsv);

	ret = gsv2705_acquire_gpios(gsv);
	if (ret)
		return ret;

	/*
	 * Power up the switch before probing the MCU.  Both PWDN lines must be
	 * driven high (asserted) to enable the embedded RISC-V MCU; driving them
	 * low powers the chip down and I2C does not ACK (-110).  They are claimed
	 * GPIOD_OUT_HIGH in gsv2705_acquire_gpios(), so this is their state here;
	 * assert it explicitly for clarity and in case of a prior reset.
	 */
	if (gsv->pwdn)
		gpiod_set_value_cansleep(gsv->pwdn, 1);
	if (gsv->pwdnn)
		gpiod_set_value_cansleep(gsv->pwdnn, 1);
	gsv2705_hw_reset(gsv);

	/*
	 * After reset the MCU firmware takes ~0.5s to come up; poll chip-id and
	 * version until both read valid (the chip ACKs sooner than the firmware
	 * version latches, so check the version, not just the ACK).
	 */
	for (tries = 0; tries < 20; tries++) {
		ret = gsv2705_check_chip_id(gsv);
		if (!ret)
			ret = gsv2705_read_version(gsv);
		if (!ret)
			break;
		msleep(100);
	}
	if (ret)
		return dev_err_probe(dev, ret, "GSV2705 did not come up\n");

	dev_info(dev, "GSV2705 HDMI switch, firmware %u.%u\n",
		 gsv->version_major, gsv->version_minor);

	/* Initial state: select input A (port 0); switch_channel moves the USB
	 * mux and back-port host power with it. */
	ret = gsv2705_switch_channel(gsv, 0);
	if (ret)
		return ret;
	msleep(2000);

	/*
	 * Enable the RS2274 output: this connects the KVM's USB peripheral (HID
	 * gadget) through the mux to the selected target.  Without it the mux is
	 * tri-stated and no target ever enumerates the gadget.
	 */
	if (gsv->oe)
		gpiod_set_value_cansleep(gsv->oe, 1);

	if (gsv->hdmi_en)
		gpiod_set_value_cansleep(gsv->hdmi_en, 1);

	return 0;
}

static const struct of_device_id gsv2705_of_match[] = {
	{ .compatible = "GScoolink,gsv2705" },
	{ }
};
MODULE_DEVICE_TABLE(of, gsv2705_of_match);

static struct i2c_driver gsv2705_driver = {
	.driver = {
		.name = "gsv2705",
		.of_match_table = gsv2705_of_match,
		.dev_groups = gsv2705_groups,
	},
	.probe = gsv2705_probe,
};
module_i2c_driver(gsv2705_driver);

MODULE_DESCRIPTION("GScoolink GSV2705 4:1 HDMI switch driver");
MODULE_LICENSE("GPL");
