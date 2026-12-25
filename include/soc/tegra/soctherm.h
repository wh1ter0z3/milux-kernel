/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __SOC_TEGRA_SOCTHERM_H__
#define __SOC_TEGRA_SOCTHERM_H__

#include <linux/errno.h>
#include <linux/kconfig.h>
#include <linux/types.h>

#if IS_REACHABLE(CONFIG_TEGRA_SOCTHERM)
int tegra_soctherm_gpu_hold(bool hold);
#else
static inline int tegra_soctherm_gpu_hold(bool hold)
{
	return -ENODEV;
}
#endif

#endif /* __SOC_TEGRA_SOCTHERM_H__ */
