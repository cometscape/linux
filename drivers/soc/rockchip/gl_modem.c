// SPDX-License-Identifier: GPL-2.0
/*
 * Cellular modem power sequencing for the GL.iNet Comet RM10RC.
 *
 * Same behaviour and interface as GL.iNet's gl-modem-driver: at probe the
 * modem is powered (enable high, reset released, then the card line high
 * 50 ms later), and /sys/class/modem/modem_timing reads "on" or "off" and
 * takes "on" or "off" to power the modem up or down. GL's GUI reads it.
 */

#include <linux/delay.h>
#include <linux/device.h>
#include <linux/gpio/consumer.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/string.h>

struct gl_modem {
	struct gpio_desc *en;
	struct gpio_desc *reset;
	struct gpio_desc *card;
	struct mutex lock;
};

/* GL's interface is a class attribute, so there is a single instance. */
static struct gl_modem *gl_modem;

static void gl_modem_power(struct gl_modem *m, bool on)
{
	if (on) {
		gpiod_set_value_cansleep(m->en, 1);
		gpiod_set_value_cansleep(m->reset, 0);
		msleep(50);
		gpiod_set_value_cansleep(m->card, 1);
	} else {
		gpiod_set_value_cansleep(m->en, 0);
		gpiod_set_value_cansleep(m->reset, 1);
		gpiod_set_value_cansleep(m->card, 0);
		msleep(50);
	}
}

static ssize_t modem_timing_show(const struct class *class,
				 const struct class_attribute *attr, char *buf)
{
	struct gl_modem *m = gl_modem;
	int en, reset, card;

	mutex_lock(&m->lock);
	en = gpiod_get_value_cansleep(m->en);
	reset = gpiod_get_value_cansleep(m->reset);
	card = gpiod_get_value_cansleep(m->card);
	mutex_unlock(&m->lock);

	if (en == 1 && reset == 0 && card == 1)
		return sysfs_emit(buf, "on\n");
	if (en == 0 && reset == 1 && card == 0)
		return sysfs_emit(buf, "off\n");
	return -EINVAL;
}

static ssize_t modem_timing_store(const struct class *class,
				  const struct class_attribute *attr,
				  const char *buf, size_t count)
{
	struct gl_modem *m = gl_modem;
	bool on;

	if (sysfs_streq(buf, "on"))
		on = true;
	else if (sysfs_streq(buf, "off"))
		on = false;
	else
		return -EINVAL;

	mutex_lock(&m->lock);
	gl_modem_power(m, on);
	mutex_unlock(&m->lock);

	return count;
}
static CLASS_ATTR_RW(modem_timing);

static struct attribute *modem_class_attrs[] = {
	&class_attr_modem_timing.attr,
	NULL,
};
ATTRIBUTE_GROUPS(modem_class);

static const struct class modem_class = {
	.name = "modem",
	.class_groups = modem_class_groups,
};

static int gl_modem_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct gl_modem *m;
	int ret;

	if (gl_modem)
		return dev_err_probe(dev, -EBUSY, "only one modem supported\n");

	m = devm_kzalloc(dev, sizeof(*m), GFP_KERNEL);
	if (!m)
		return -ENOMEM;
	mutex_init(&m->lock);

	m->en = devm_gpiod_get(dev, "en", GPIOD_OUT_LOW);
	if (IS_ERR(m->en))
		return dev_err_probe(dev, PTR_ERR(m->en), "no en GPIO\n");
	m->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(m->reset))
		return dev_err_probe(dev, PTR_ERR(m->reset), "no reset GPIO\n");
	m->card = devm_gpiod_get(dev, "card", GPIOD_OUT_LOW);
	if (IS_ERR(m->card))
		return dev_err_probe(dev, PTR_ERR(m->card), "no card GPIO\n");

	gl_modem_power(m, true);

	gl_modem = m;
	ret = class_register(&modem_class);
	if (ret) {
		gl_modem = NULL;
		gl_modem_power(m, false);
		return ret;
	}

	platform_set_drvdata(pdev, m);
	return 0;
}

static void gl_modem_remove(struct platform_device *pdev)
{
	struct gl_modem *m = platform_get_drvdata(pdev);

	class_unregister(&modem_class);
	gl_modem = NULL;
	gl_modem_power(m, false);
}

static const struct of_device_id gl_modem_of_match[] = {
	{ .compatible = "rockchip,modem-timing" },	/* GL.iNet's name */
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, gl_modem_of_match);

static struct platform_driver gl_modem_driver = {
	.probe = gl_modem_probe,
	.remove = gl_modem_remove,
	.driver = {
		.name = "gl-modem",
		.of_match_table = gl_modem_of_match,
	},
};
module_platform_driver(gl_modem_driver);

MODULE_DESCRIPTION("GL.iNet Comet RM10RC modem power sequencing");
MODULE_LICENSE("GPL");
