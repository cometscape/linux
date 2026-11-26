/* SPDX-License-Identifier: GPL-2.0+ */
/*
 * Mainline port stub: Rockchip thunder-boot service is vendor-only. The
 * rkcif driver registers a "boot done" callback; in a mainline build boot
 * is always already done, so invoke the callback immediately and report
 * done.
 */
#ifndef _ROCKCHIP_THUNDERBOOT_SERVICE_H
#define _ROCKCHIP_THUNDERBOOT_SERVICE_H

#include <linux/list.h>

struct rk_tb_client {
	struct list_head node;
	void *data;
	void (*cb)(void *data);
};

static inline bool rk_tb_mcu_is_done(void)
{
	return true;
}

static inline int rk_tb_client_register_cb(struct rk_tb_client *client)
{
	if (client && client->cb)
		client->cb(client->data);

	return 0;
}

static inline int rk_tb_client_register_cb_head(struct rk_tb_client *client)
{
	if (client && client->cb)
		client->cb(client->data);

	return 0;
}

#endif
