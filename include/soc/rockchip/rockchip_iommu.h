/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Mainline port stub: the vendor rockchip_iommu helpers do not exist in
 * mainline. The rkcif driver uses dma-contig and only calls enable/disable
 * around resets; stub them. is_enabled() returns false so no special
 * (vendor) buffer path is taken.
 */
#ifndef __SOC_ROCKCHIP_IOMMU_H
#define __SOC_ROCKCHIP_IOMMU_H

struct device;

static inline int rockchip_iommu_enable(struct device *dev)
{
	return 0;
}

static inline int rockchip_iommu_disable(struct device *dev)
{
	return 0;
}

static inline bool rockchip_iommu_is_enabled(struct device *dev)
{
	return false;
}

static inline int rockchip_pagefault_done(struct device *master_dev)
{
	return 0;
}

static inline void rockchip_iommu_mask_irq(struct device *dev)
{
}

static inline void rockchip_iommu_unmask_irq(struct device *dev)
{
}

static inline int rockchip_iommu_force_reset(struct device *dev)
{
	return 0;
}

#endif
