/* SPDX-License-Identifier: (GPL-2.0+ OR MIT) */
/*
 * Mainline port stub: Rockchip system-status (QoS/perf monitor) is a
 * vendor-only feature. The rkcif driver only toggles SYS_STATUS_CIF0,
 * which is a performance hint. Stub everything to no-ops.
 */

#ifndef __SOC_ROCKCHIP_SYSTEM_STATUS_H
#define __SOC_ROCKCHIP_SYSTEM_STATUS_H

#include <linux/notifier.h>

/* Normally from <dt-bindings/soc/rockchip-system-status.h>; only CIF0 used. */
#ifndef SYS_STATUS_CIF0
#define SYS_STATUS_CIF0		(1 << 10)
#endif

static inline int
rockchip_register_system_status_notifier(struct notifier_block *nb)
{
	return -ENOTSUPP;
}

static inline int
rockchip_unregister_system_status_notifier(struct notifier_block *nb)
{
	return -ENOTSUPP;
}

static inline void rockchip_set_system_status(unsigned long status)
{
}

static inline void rockchip_clear_system_status(unsigned long status)
{
}

static inline unsigned long rockchip_get_system_status(void)
{
	return 0;
}

static inline int rockchip_add_system_status_interface(struct device *dev)
{
	return -ENOTSUPP;
}

static inline void rockchip_update_system_status(const char *buf)
{
}

#endif
