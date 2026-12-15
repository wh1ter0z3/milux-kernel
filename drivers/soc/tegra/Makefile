# SPDX-License-Identifier: GPL-2.0
obj-y += fuse/
obj-y += cbb/

obj-y += bootdata.o
obj-y += common.o
obj-$(CONFIG_SOC_TEGRA_FLOWCTRL) += flowctrl.o
obj-$(CONFIG_SOC_TEGRA_PMC) += pmc.o
ifdef CONFIG_PM_SLEEP
obj-$(CONFIG_ARCH_TEGRA_124_SOC) += tegra124-se-lp0.o
endif
obj-$(CONFIG_SOC_TEGRA20_VOLTAGE_COUPLER) += regulators-tegra20.o
obj-$(CONFIG_SOC_TEGRA30_VOLTAGE_COUPLER) += regulators-tegra30.o
obj-$(CONFIG_ARCH_TEGRA_186_SOC) += ari-tegra186.o
