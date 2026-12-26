#ifndef __LT86102SXE_H__
#define __LT86102SXE_H__

#include <linux/module.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/gpio/consumer.h>
#include <linux/regulator/consumer.h>
#include <linux/delay.h>
#include <linux/of.h>
#include <linux/slab.h>
#include <linux/kobject.h>
#include <linux/pm_runtime.h>
#include <media/v4l2-device.h>
#include <media/v4l2-subdev.h>
#include <media/media-entity.h>

#define DRIVER_NAME "lt86102sxe"

#define HDMI_STATE_CONNECTED    "connected"
#define HDMI_STATE_DISCONNECTED "disconnected"

#define HPD_PLUG_IN_DEBOUNCE_MS   500  /* 插入防抖延时 */
#define HPD_PLUG_OUT_DEBOUNCE_MS  150  /* 拔出防抖延时 */

#endif /* __LT86102SXE_H__ */