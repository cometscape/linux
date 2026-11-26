# SPDX-License-Identifier: GPL-2.0
# The vendor driver gates its per-SoC of_match entries behind BSP-only
# CONFIG_CPU_* symbols that mainline doesn't have. Define the two this tree
# supports (RV1126B: rm1pe; RV1126: rm1) so their match entries compile in.
ccflags-y += -DCONFIG_CPU_RV1126B
ccflags-y += -DCONFIG_CPU_RV1126
obj-$(CONFIG_VIDEO_ROCKCHIP_CIF) += video_rkcif.o
video_rkcif-objs += dev.o \
			capture.o \
			mipi-csi2.o \
			cif-luma.o \
			hw.o \
			subdev-itf.o \
			procfs.o \
			cif-scale.o \
			common.o \
			cif-tools.o
