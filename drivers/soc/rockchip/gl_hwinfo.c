// SPDX-License-Identifier: GPL-2.0
/*
 * gl-hw-info shim -- minimal GPL reimplementation of GL.iNet's proprietary
 * gl-hw-info driver for the Comet KVM (RV1126 / RV1126B).
 *
 * Exposes only the HARDWARE fields under /proc/gl-hw-info/ that the stock
 * userspace reads:
 *   - device_mac / device_sn : read from the GL "factory" eMMC partition,
 *       where stock gl-hw-info gets them. Layout (observed on rm1pe):
 *         off 10 : MAC, 6 raw bytes
 *         off 16 : device_ddns (string, cloud -- not exposed)
 *         off 32 : device_sn_bak (16 ASCII)
 *         off 48 : device_sn (16 ASCII)
 *       NB: Rockchip vendor-storage LAN_MAC holds only U-Boot's synthetic MAC,
 *       not the provisioned one -- so we must read the factory partition.
 *   - model / hdmipatch / usb_pid / wan / flash_size : static (module params)
 *
 * Deliberately omits the GL-cloud identity (device_cert / device_key /
 * device_token / device_ddns).
 *
 * model/usb_pid/hdmipatch follow the board's DT compatible (glinet,rm1,
 * glinet,rm1pe, glinet,rm10, glinet,rm10rc);
 * they can still be overridden on the kernel cmdline, e.g.
 *   gl_hwinfo.model=rm1 gl_hwinfo.usb_pid=1
 */
#include <linux/module.h>
#include <linux/init.h>
#include <linux/proc_fs.h>
#include <linux/seq_file.h>
#include <linux/string.h>
#include <linux/fs.h>
#include <linux/if_ether.h>
#include <linux/etherdevice.h>
#include <linux/of.h>

#define FACTORY_DEV		"/dev/block/by-name/factory"
#define FACTORY_MAC_OFF		10	/* 6 raw bytes */
#define FACTORY_SN_OFF		48	/* 16 ASCII bytes */

static char *model;
module_param(model, charp, 0444);
MODULE_PARM_DESC(model, "device model string (default: from the DT compatible)");

static char *usb_pid;
module_param(usb_pid, charp, 0444);
MODULE_PARM_DESC(usb_pid, "USB-OTG product id string (rm1=1, rm1pe=2, rm10=3, rm10rc=4; default: from the DT compatible)");

static const struct {
	const char *compatible, *model, *usb_pid, *hdmipatch;
} gl_boards[] = {
	{ "glinet,rm10rc", "rm10rc", "4", "1-0058" },	/* GSV1127X */
	{ "glinet,rm10", "rm10", "3", "1-002b" },	/* LT6911C */
	{ "glinet,rm1pe", "rm1pe", "2", "1-002b" },
	{ "glinet,rm1", "rm1", "1", "1-002b" },
};

static char *hdmipatch;
module_param(hdmipatch, charp, 0444);
MODULE_PARM_DESC(hdmipatch, "HDMI capture-bridge i2c path (LT6911C = 1-002b, GSV1127X = 1-0058; default: from the DT compatible)");

enum gl_field {
	F_MODEL, F_MAC, F_SN, F_HDMIPATCH, F_USB_PID, F_WAN, F_FLASH,
	F_COUNTRY, F_CAP,
};

/* Read len bytes at off from the GL factory provisioning partition. */
static int factory_read(loff_t off, void *buf, size_t len)
{
	struct file *f;
	loff_t pos = off;
	ssize_t n;

	f = filp_open(FACTORY_DEV, O_RDONLY, 0);
	if (IS_ERR(f))
		return PTR_ERR(f);
	n = kernel_read(f, buf, len, &pos);
	filp_close(f, NULL);
	return (n == (ssize_t)len) ? 0 : -EIO;
}

static int gl_show(struct seq_file *m, void *v)
{
	long id = (long)m->private;
	u8 mac[ETH_ALEN];
	char sn[17];
	int i;

	switch (id) {
	case F_MODEL:
		seq_printf(m, "%s\n", model);
		break;
	case F_MAC:
		if (factory_read(FACTORY_MAC_OFF, mac, ETH_ALEN) == 0 &&
		    !is_zero_ether_addr(mac))
			seq_printf(m, "%pM\n", mac);
		break;
	case F_SN:
		if (factory_read(FACTORY_SN_OFF, sn, 16) == 0) {
			sn[16] = '\0';
			for (i = 15; i >= 0 && (sn[i] == '\0' ||
			     sn[i] == ' ' || sn[i] == '\n'); i--)
				sn[i] = '\0';
			if (sn[0])
				seq_printf(m, "%s\n", sn);
		}
		break;
	case F_HDMIPATCH:
		seq_printf(m, "%s\n", hdmipatch);
		break;
	case F_USB_PID:
		seq_printf(m, "%s\n", usb_pid);
		break;
	case F_WAN:
		seq_puts(m, "eth0\n");
		break;
	case F_FLASH:
		seq_puts(m, "8192 MiB\n");
		break;
	case F_COUNTRY:
	case F_CAP:
		/* present but empty (stock country_code is 1 byte; capability
		 * is a subdir -- add contents if a consumer requires them) */
		break;
	}
	return 0;
}

static int gl_open(struct inode *inode, struct file *file)
{
	return single_open(file, gl_show, pde_data(inode));
}

static const struct proc_ops gl_proc_ops = {
	.proc_open	= gl_open,
	.proc_read	= seq_read,
	.proc_lseek	= seq_lseek,
	.proc_release	= single_release,
};

static struct proc_dir_entry *gl_dir;

static int __init gl_hwinfo_init(void)
{
	unsigned int i;

	/* GL's userland picks LED pins and features by model: get it right. */
	for (i = 0; i < ARRAY_SIZE(gl_boards); i++) {
		if (!of_machine_is_compatible(gl_boards[i].compatible))
			continue;
		if (!model)
			model = (char *)gl_boards[i].model;
		if (!usb_pid)
			usb_pid = (char *)gl_boards[i].usb_pid;
		if (!hdmipatch)
			hdmipatch = (char *)gl_boards[i].hdmipatch;
		break;
	}
	if (!model || !usb_pid || !hdmipatch)
		return 0;	/* not a GL board this shim knows */

	gl_dir = proc_mkdir("gl-hw-info", NULL);
	if (!gl_dir)
		return -ENOMEM;

#define MK(nm, id) \
	proc_create_data(nm, 0444, gl_dir, &gl_proc_ops, (void *)(long)(id))
	MK("model", F_MODEL);
	MK("device_mac", F_MAC);
	MK("device_sn", F_SN);
	MK("hdmipatch", F_HDMIPATCH);
	MK("usb_pid", F_USB_PID);
	MK("wan", F_WAN);
	MK("flash_size", F_FLASH);
	MK("country_code", F_COUNTRY);
	MK("capability", F_CAP);
#undef MK

	pr_info("gl-hw-info shim: /proc/gl-hw-info populated (model=%s)\n", model);
	return 0;
}
late_initcall(gl_hwinfo_init);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("glkvm (cometscape)");
MODULE_DESCRIPTION("GPL shim for GL.iNet gl-hw-info /proc interface (hardware fields only)");
