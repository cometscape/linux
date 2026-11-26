/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Mainline port stub: the RV1106 sdmmc lock is a vendor cross-driver
 * arbitration hack unused on this SoC; stub to no-ops.
 */
#ifndef __RK_SDMMC_H
#define __RK_SDMMC_H

static inline void rv1106_sdmmc_get_lock(void) {}
static inline void rv1106_sdmmc_put_lock(void) {}

#endif
