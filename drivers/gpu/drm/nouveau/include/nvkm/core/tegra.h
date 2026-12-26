/* SPDX-License-Identifier: MIT */
#ifndef __NVKM_DEVICE_TEGRA_H__
#define __NVKM_DEVICE_TEGRA_H__
#include <core/device.h>
#include <core/mm.h>

struct nvkm_device_tegra {
	const struct nvkm_device_tegra_func *func;
	struct nvkm_device device;
	struct platform_device *pdev;

	void __iomem *regs;

	struct reset_control *rst;
	struct clk *clk;
	struct clk *clk_ref;
	struct clk *clk_pwr;
	struct clk *clk_fuse;

	struct regulator *vdd;
	bool vdd_on;		/* our enable of vdd held */
	bool clks_on;		/* gpu, ref and pwr clocks enabled by power_up */
	bool rail_off;		/* vdd released for rail gating, soctherm GPU sensor held */
	bool ring_cold;		/* GPU lost power: priv ring and PMC_ENABLE start from reset */
	bool mc_blocked;	/* GPU memory client flushed and blocked (MC hot reset) */
	struct reset_control *mc_rst;	/* optional "mc": MC_CLIENT_HOTRESET_CTRL_1.GPU */
	u32 boot0;		/* PMC_BOOT_0 of the running GPU, for the power-up self-test */
	int vdd_boot_uv;	/* vdd_gpu as the bootloader left it: the cold power-up voltage */
	bool gr_cold;		/* first GR init after a rail power-up still pending */

	struct tegra_pmc *pmc;

	struct {
		/*
		 * Protects accesses to mm from subsystems
		 */
		struct mutex mutex;

		struct nvkm_mm mm;
		struct iommu_domain *domain;
		unsigned long pgshift;
	} iommu;

	int gpu_speedo;
	int gpu_speedo_id;
};

struct nvkm_device_tegra_func {
	/*
	 * If an IOMMU is used, indicates which address bit will trigger a
	 * IOMMU translation when set (when this bit is not set, IOMMU is
	 * bypassed). A value of 0 means an IOMMU is never used.
	 */
	u8 iommu_bit;
	/*
	 * Whether the chip requires a reference clock
	 */
	bool require_ref_clk;
	/*
	 * Whether the chip requires the VDD regulator
	 */
	bool require_vdd;
};

int nvkm_device_tegra_railgate(struct nvkm_device *, bool gate);
int nvkm_device_tegra_rail_off(struct nvkm_device *);
bool nvkm_device_tegra_rail_is_off(struct nvkm_device *);
int nvkm_device_tegra_power_off(struct nvkm_device *);
void nvkm_device_tegra_ring_reinit(struct nvkm_device *);
bool nvkm_device_tegra_take_gr_cold(struct nvkm_device *);
int nvkm_device_tegra_boot_voltage(struct nvkm_device *);
int nvkm_device_tegra_cold_cycle(struct nvkm_device *);
void nvkm_device_tegra_give_up(struct nvkm_device *);
int nvkm_device_tegra_new(const struct nvkm_device_tegra_func *,
			  struct platform_device *,
			  const char *cfg, const char *dbg,
			  struct nvkm_device **);
#endif
