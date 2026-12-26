/*
 * Copyright (c) 2014, NVIDIA CORPORATION. All rights reserved.
 *
 * Permission is hereby granted, free of charge, to any person obtaining a
 * copy of this software and associated documentation files (the "Software"),
 * to deal in the Software without restriction, including without limitation
 * the rights to use, copy, modify, merge, publish, distribute, sublicense,
 * and/or sell copies of the Software, and to permit persons to whom the
 * Software is furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT.  IN NO EVENT SHALL
 * THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING
 * FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER
 * DEALINGS IN THE SOFTWARE.
 */
#include <core/tegra.h>
#ifdef CONFIG_NOUVEAU_PLATFORM_DRIVER
#include "priv.h"

#include <soc/tegra/soctherm.h>
#include <subdev/ltc.h>

static int nvkm_device_tegra_ring_up(struct nvkm_device_tegra *tdev);

#if IS_ENABLED(CONFIG_ARM_DMA_USE_IOMMU)
#include <asm/dma-iommu.h>
#include <linux/interrupt.h>
#endif

static int
nvkm_device_tegra_power_up(struct nvkm_device_tegra *tdev)
{
	bool vdd_enabled = false;
	int ret;

	/*
	 * vdd_gpu is only enabled here at probe and after a rail power-off: rail gating
	 * without it (stage A, LP0 state save) keeps our enable. The regulator core waits
	 * the rail's enable ramp (regulator-enable-ramp-delay) before returning.
	 */
	if (tdev->vdd && !tdev->vdd_on) {
		if (!tdev->vdd_boot_uv) {
			/* probe: the voltage the GPU first powered up at (1.1 V on the Mi Pad 1) */
			int uv = regulator_get_voltage(tdev->vdd);

			tdev->vdd_boot_uv = uv > 0 ? clamp(uv, 900000, 1200000) : 1000000;
		} else if (tdev->rail_off) {
			/*
			 * The rail keeps the voltage of the last pstate (0.7 V at idle). The GPC does
			 * not come up from a cold power-on there (r212: GPC0 priv registers fault
			 * after every rail cycle); power up at the boot voltage, devfreq lowers it
			 * again from the first pstate change on.
			 */
			ret = regulator_set_voltage(tdev->vdd, tdev->vdd_boot_uv, 1200000);
			if (ret)
				dev_warn(&tdev->pdev->dev, "vdd_gpu %d uV for power-up: %d\n",
					 tdev->vdd_boot_uv, ret);
		}
		ret = regulator_enable(tdev->vdd);
		if (ret)
			goto err_power;
		tdev->vdd_on = true;
		vdd_enabled = true;
		/*
		 * Rail back from off: TRM 5.5.1.2 / Figure 11 wants the virtual VDD up before the
		 * clocks start; on top of the DT enable ramp give the GPU's power-on logic time.
		 */
		if (tdev->rail_off)
			usleep_range(2000, 3000);
	}

	ret = clk_prepare_enable(tdev->clk);
	if (ret)
		goto err_clk;
	ret = clk_prepare_enable(tdev->clk_ref);
	if (ret)
		goto err_clk_ref;
	ret = clk_prepare_enable(tdev->clk_pwr);
	if (ret)
		goto err_clk_pwr;
	clk_set_rate(tdev->clk_pwr, 204000000);
	udelay(10);

	if (!tdev->pdev->dev.pm_domain) {
		reset_control_assert(tdev->rst);
		udelay(10);

		ret = tegra_pmc_powergate_remove_clamping(tdev->pmc,
							  TEGRA_POWERGATE_3D);
		if (ret)
			goto err_clamp;
		udelay(10);

		reset_control_deassert(tdev->rst);
		udelay(10);
	}
	tdev->clks_on = true;

	/* TRM 5.6.6.1 (ungating step 4): enable the MC client after the reset is released */
	if (tdev->mc_blocked) {
		reset_control_deassert(tdev->mc_rst);
		tdev->mc_blocked = false;
		udelay(10);
	}

	if (tdev->ring_cold) {
		ret = nvkm_device_tegra_ring_up(tdev);
		if (ret) {
			/* once more after a CAR reset cycle, rail on */
			reset_control_assert(tdev->rst);
			udelay(10);
			reset_control_deassert(tdev->rst);
			udelay(10);
			ret = nvkm_device_tegra_ring_up(tdev);
		}
		if (ret) {
			/* leave it in reset and clamped, clocks off, rail on: nothing may touch it */
			reset_control_assert(tdev->rst);
			udelay(10);
			tegra_pmc_powergate_clamp(tdev->pmc, TEGRA_POWERGATE_3D);
			udelay(10);
			clk_disable_unprepare(tdev->clk_pwr);
			clk_disable_unprepare(tdev->clk_ref);
			clk_disable_unprepare(tdev->clk);
			tdev->clks_on = false;
			if (tdev->rail_off) {
				tdev->rail_off = false;
				tegra_soctherm_gpu_hold(false);
			}
			return ret;
		}
		tdev->ring_cold = false;
	}

	if (tdev->rail_off) {
		/* rail back and the partition running: let soctherm read the GPU sensor again */
		tdev->rail_off = false;
		ret = tegra_soctherm_gpu_hold(false);
		if (ret)
			dev_warn(&tdev->pdev->dev, "GPU sensor release: %d\n", ret);
	}

	return 0;

err_clamp:
	clk_disable_unprepare(tdev->clk_pwr);
err_clk_pwr:
	clk_disable_unprepare(tdev->clk_ref);
err_clk_ref:
	clk_disable_unprepare(tdev->clk);
err_clk:
	if (vdd_enabled) {
		regulator_disable(tdev->vdd);
		tdev->vdd_on = false;
	}
err_power:
	return ret;
}

static void
nvkm_device_tegra_clocks_off(struct nvkm_device_tegra *tdev)
{
	if (!tdev->clks_on)
		return;
	clk_disable_unprepare(tdev->clk_pwr);
	clk_disable_unprepare(tdev->clk_ref);
	clk_disable_unprepare(tdev->clk);
	udelay(10);
	tdev->clks_on = false;
}

/* teardown: clocks off, our vdd_gpu enable released (soctherm keeps the rail on) */
static int
nvkm_device_tegra_power_down(struct nvkm_device_tegra *tdev)
{
	int ret;

	nvkm_device_tegra_clocks_off(tdev);

	if (tdev->vdd && tdev->vdd_on) {
		ret = regulator_disable(tdev->vdd);
		if (ret)
			return ret;
		tdev->vdd_on = false;
	}
	if (tdev->rail_off) {
		tdev->rail_off = false;
		tegra_soctherm_gpu_hold(false);
	}

	return 0;
}

static void
nvkm_device_tegra_probe_iommu(struct nvkm_device_tegra *tdev)
{
#if IS_ENABLED(CONFIG_IOMMU_API)
	struct device *dev = &tdev->pdev->dev;
	unsigned long pgsize_bitmap;
	int ret;

#if IS_ENABLED(CONFIG_ARM_DMA_USE_IOMMU)
	if (dev->archdata.mapping) {
		struct dma_iommu_mapping *mapping = to_dma_iommu_mapping(dev);

		arm_iommu_detach_device(dev);
		arm_iommu_release_mapping(mapping);
	}
#endif

	if (!tdev->func->iommu_bit)
		return;

	mutex_init(&tdev->iommu.mutex);

	if (device_iommu_mapped(dev)) {
		tdev->iommu.domain = iommu_paging_domain_alloc(dev);
		if (IS_ERR(tdev->iommu.domain))
			goto error;

		/*
		 * A IOMMU is only usable if it supports page sizes smaller
		 * or equal to the system's PAGE_SIZE, with a preference if
		 * both are equal.
		 */
		pgsize_bitmap = tdev->iommu.domain->pgsize_bitmap;
		if (pgsize_bitmap & PAGE_SIZE) {
			tdev->iommu.pgshift = PAGE_SHIFT;
		} else {
			tdev->iommu.pgshift = fls(pgsize_bitmap & ~PAGE_MASK);
			if (tdev->iommu.pgshift == 0) {
				dev_warn(dev, "unsupported IOMMU page size\n");
				goto free_domain;
			}
			tdev->iommu.pgshift -= 1;
		}

		ret = iommu_attach_device(tdev->iommu.domain, dev);
		if (ret)
			goto free_domain;

		ret = nvkm_mm_init(&tdev->iommu.mm, 0, 0,
				   (1ULL << tdev->func->iommu_bit) >>
				   tdev->iommu.pgshift, 1);
		if (ret)
			goto detach_device;
	}

	return;

detach_device:
	iommu_detach_device(tdev->iommu.domain, dev);

free_domain:
	iommu_domain_free(tdev->iommu.domain);

error:
	tdev->iommu.domain = NULL;
	tdev->iommu.pgshift = 0;
	dev_err(dev, "cannot initialize IOMMU MM\n");
#endif
}

static void
nvkm_device_tegra_remove_iommu(struct nvkm_device_tegra *tdev)
{
#if IS_ENABLED(CONFIG_IOMMU_API)
	if (tdev->iommu.domain) {
		nvkm_mm_fini(&tdev->iommu.mm);
		iommu_detach_device(tdev->iommu.domain, tdev->device.dev);
		iommu_domain_free(tdev->iommu.domain);
	}
#endif
}

static struct nvkm_device_tegra *
nvkm_device_tegra(struct nvkm_device *device)
{
	return container_of(device, struct nvkm_device_tegra, device);
}

static struct resource *
nvkm_device_tegra_resource(struct nvkm_device *device, enum nvkm_bar_id bar)
{
	struct nvkm_device_tegra *tdev = nvkm_device_tegra(device);
	int idx;

	switch (bar) {
	case NVKM_BAR0_PRI: idx = 0; break;
	case NVKM_BAR1_FB : idx = 1; break;
	default:
		WARN_ON(1);
		return NULL;
	}

	return platform_get_resource(tdev->pdev, IORESOURCE_MEM, idx);
}

static resource_size_t
nvkm_device_tegra_resource_addr(struct nvkm_device *device, enum nvkm_bar_id bar)
{
	struct resource *res = nvkm_device_tegra_resource(device, bar);
	return res ? res->start : 0;
}

static resource_size_t
nvkm_device_tegra_resource_size(struct nvkm_device *device, enum nvkm_bar_id bar)
{
	struct resource *res = nvkm_device_tegra_resource(device, bar);
	return res ? resource_size(res) : 0;
}

static int
nvkm_device_tegra_irq(struct nvkm_device *device)
{
	struct nvkm_device_tegra *tdev = nvkm_device_tegra(device);

	return platform_get_irq_byname(tdev->pdev, "stall");
}

/*
 * Rail gating (nouveau.tegra_railgate): with the GPU idle and its state saved by
 * nouveau, nvkm_device_tegra_railgate(true) holds it in reset, clamps its outputs
 * (PMC GPU_RG_CNTRL) and stops its clocks; vdd_gpu stays on. power_up undoes it.
 *
 * nvkm_device_tegra_rail_off() then also releases vdd_gpu (stage B, rail really off):
 * soctherm first holds the GPU tsensor (it sits in the GPU rail) and drops its own
 * enable of the rail, then ours goes. The next power_up enables the rail (the
 * regulator core waits its enable ramp), runs the clocks, removes the clamps with
 * the reset held, releases the reset, and lets soctherm read the sensor again;
 * nouveau then re-initialises every engine as after the reset of stage A (FECS/GPCCS
 * firmware reloaded by gr init, MMU and instmem set up again; nothing of GK20A's
 * state survives a GPU reset either).
 *
 * Reference: NVIDIA nvgpu gk20a_tegra_railgate()/gk20a_tegra_unrailgate() (L4T 3.10)
 * for the order: clamp the partition, assert the reset, stop the clocks, then the
 * rail; on the way up rail, clocks, reset asserted, clamps removed, reset released.
 * nvgpu also flushes the GPU memory client first; the GPU is idle here (nouveau
 * suspended every engine), as for stage A, which runs without that flush.
 *
 * Return: 0 with the rail off; 1 if our enable was released but the rail stays on
 * (another vote, e.g. regulator-always-on in an old DTB); negative if refused (no
 * soctherm sensor hold, regulator error): the rail and our enable stay as they were.
 */
int
nvkm_device_tegra_rail_off(struct nvkm_device *device)
{
	struct nvkm_device_tegra *tdev;
	int ret;

	if (!device->func->tegra)
		return -ENODEV;
	tdev = device->func->tegra(device);
	if (!tdev->vdd)
		return -ENODEV;
	if (!tdev->vdd_on)
		return 0;		/* already released */
	if (tdev->clks_on)
		return -EBUSY;		/* not gated */

	ret = tegra_soctherm_gpu_hold(true);
	if (ret) {
		if (ret != -ENODEV)
			tegra_soctherm_gpu_hold(false);
		return ret;
	}

	ret = regulator_disable(tdev->vdd);
	if (ret) {
		tegra_soctherm_gpu_hold(false);
		return ret;
	}
	tdev->vdd_on = false;
	tdev->rail_off = true;

	if (regulator_is_enabled(tdev->vdd) > 0) {
		/* still powered by someone else: the sensor is valid, no hold needed */
		tdev->rail_off = false;
		tegra_soctherm_gpu_hold(false);
		return 1;
	}

	return 0;
}

bool
nvkm_device_tegra_rail_is_off(struct nvkm_device *device)
{
	if (!device->func->tegra)
		return false;
	return device->func->tegra(device)->rail_off;
}

static bool
nvkm_device_tegra_pri_bad(u32 v)
{
	/* reads that the priv ring could not complete return 0xbadf.... / 0xbad0.... */
	return (v >> 16) == 0xbadf || (v >> 20) == 0xbad;
}

/*
 * After the GPU had no power, its priv ring and PMC_ENABLE come up from their reset
 * state; a GPU reset (CAR SWR_GPU_RST) alone, as in stage A, leaves them running. Until
 * the ring is enumerated, priv register reads fault (seen: "MMIO read of 00000000 FAULT at
 * 137000 [ PRIVRING ]" at the first wake), and nouveau's re-init starts with a fini pass
 * that reads GPCPLL before its own privring init runs. Bring the ring up first, as
 * nouveau's gk20a privring init does, then check the GPU answers: PMC_BOOT_0 as before
 * the power-off, a SYS priv register (GPCPLL_CFG) readable, no ring master error.
 *
 * Reference: nvgpu gk20a_reset_priv_ring() (L4T 3.10), called from
 * gk20a_pm_finalize_poweron() right after the unrailgate. The GPU internals (ring master
 * 0x12004c, ring station decode 0x122204) are not in the public Tegra K1 TRM.
 */
static int
nvkm_device_tegra_ring_up(struct nvkm_device_tegra *tdev)
{
	struct nvkm_device *device = &tdev->device;
	u32 boot0, cfg, stat;

	if (!device->pri)
		return 0;

	/* every unit on, as nouveau's MC init does next anyway */
	nvkm_wr32(device, 0x000200, 0xffffffff);
	nvkm_rd32(device, 0x000200);
	/* priv ring unit reset, enumerate and start the ring, SYS station decode */
	nvkm_mask(device, 0x000200, 0x20, 0);
	udelay(20);
	nvkm_mask(device, 0x000200, 0x20, 0x20);
	nvkm_wr32(device, 0x12004c, 0x4);
	nvkm_wr32(device, 0x122204, 0x2);
	nvkm_rd32(device, 0x122204);
	nvkm_usec(device, 10000,
		if (!(nvkm_rd32(device, 0x12004c) & 0x3f))
			break;
		NVKM_DELAY
	);
	/* acknowledge what the enumeration latched */
	nvkm_mask(device, 0x12004c, 0x2, 0x2);
	nvkm_usec(device, 10000,
		if (!(nvkm_rd32(device, 0x12004c) & 0x3f))
			break;
		NVKM_DELAY
	);
	/* GPC2CLK_OUT: no slowdown-on-boot divider on the bypass path; priv timeouts */
	nvkm_mask(device, 0x137250, 0x3f, 0);
	nvkm_wr32(device, 0x122354, 0x800);
	nvkm_wr32(device, 0x128328, 0x800);
	nvkm_wr32(device, 0x124320, 0x800);

	boot0 = nvkm_rd32(device, 0x000000);
	cfg = nvkm_rd32(device, 0x137000);
	stat = nvkm_rd32(device, 0x120058);
	if ((tdev->boot0 && boot0 != tdev->boot0) || nvkm_device_tegra_pri_bad(cfg) ||
	    (stat & 0x7)) {
		dev_warn(&tdev->pdev->dev,
			 "GPU power-up self-test failed: boot0 %08x (want %08x) gpcpll_cfg %08x ring %08x\n",
			 boot0, tdev->boot0, cfg, stat);
		nvkm_mask(device, 0x12004c, 0x2, 0x2);
		return -EIO;
	}
	return 0;
}

/* the next power-up brings the priv ring up again (fail-safe after a failed re-init) */
void
nvkm_device_tegra_ring_reinit(struct nvkm_device *device)
{
	if (device->func->tegra)
		device->func->tegra(device)->ring_cold = true;
}

/*
 * Stage B power-off of an idle GPU whose state nouveau has saved (runtime suspend), in the
 * order of TRM 5.6.6.1 (procedure summary) and 5.5.1.1 / Figure 10:
 *  - its L2 cleaned and invalidated (write-back, and it loses its contents with the rail;
 *    nvgpu gk20a_mm_suspend() does the same),
 *  - MC client flushed and blocked: MC_CLIENT_HOTRESET_CTRL_1.GPU_FLUSH_ENABLE, waiting for
 *    MC_CLIENT_HOTRESET_STATUS_1.GPU_HOTRESET_STATUS (TRM 16.7.1.98/16.7.1.99), through the
 *    MC reset controller,
 *  - clamps on (PMC GPU_RG_CNTRL.RAIL_CLAMP, TRM 9.2.180) before the reset,
 *  - reset (CAR RST_DEVICES_X.SWR_GPU_RST, TRM 5.7.89), clocks off (CLK_OUT_ENB_X.CLK_ENB_GPU,
 *    TRM 5.7.86),
 *  - rail off (nvkm_device_tegra_rail_off(): soctherm sensor hold, vdd_gpu released).
 * Always leaves the GPU gated. Return: 0 with the rail off, else the reason it stays on.
 */
int
nvkm_device_tegra_power_off(struct nvkm_device *device)
{
	struct nvkm_device_tegra *tdev;
	int ret;

	if (!device->func->tegra)
		return -ENODEV;
	tdev = device->func->tegra(device);
	if (!tdev->clks_on)
		return -EBUSY;
	if (!tdev->vdd || !tdev->vdd_on || tdev->pdev->dev.pm_domain) {
		nvkm_device_tegra_railgate(device, true);
		return -ENODEV;
	}

	tdev->boot0 = nvkm_rd32(device, 0x000000);

	if (device->ltc) {
		nvkm_ltc_flush(device->ltc);
		nvkm_ltc_invalidate(device->ltc);
	}

	if (tdev->mc_rst) {
		ret = reset_control_assert(tdev->mc_rst);
		if (ret)
			dev_warn(&tdev->pdev->dev, "GPU MC client flush: %d\n", ret);
		else
			tdev->mc_blocked = true;
		udelay(10);
	}

	tegra_pmc_powergate_clamp(tdev->pmc, TEGRA_POWERGATE_3D);
	udelay(10);
	reset_control_assert(tdev->rst);
	udelay(10);
	nvkm_device_tegra_clocks_off(tdev);

	ret = nvkm_device_tegra_rail_off(device);
	if (ret == 0) {
		tdev->ring_cold = true;
		tdev->gr_cold = true;
	}
	return ret > 0 ? -EBUSY : ret;
}

/* GR init after a rail power-up: check the GPC answers first (gk20a_gr_init) */
bool
nvkm_device_tegra_take_gr_cold(struct nvkm_device *device)
{
	struct nvkm_device_tegra *tdev;
	bool cold;

	if (!device->func->tegra)
		return false;
	tdev = device->func->tegra(device);
	cold = tdev->gr_cold;
	tdev->gr_cold = false;
	return cold;
}

/* fail-safe recovery with the rail on: back to the boot voltage first */
int
nvkm_device_tegra_boot_voltage(struct nvkm_device *device)
{
	struct nvkm_device_tegra *tdev;

	if (!device->func->tegra)
		return -ENODEV;
	tdev = device->func->tegra(device);
	if (!tdev->vdd || !tdev->vdd_boot_uv)
		return -ENODEV;
	tdev->gr_cold = true;
	return regulator_set_voltage(tdev->vdd, tdev->vdd_boot_uv, 1200000);
}

/*
 * Last recovery attempt before giving up: a full rail cycle as at a cold boot. With the GPU
 * gated (reset, clamped, clocks off), vdd_gpu is released (soctherm holds the GPU sensor) and
 * stays off long enough for the partition to lose all state; the next power_up brings it back at
 * the boot voltage with the priv ring enumerated from reset and the first GR init doing the cold
 * GPC check, exactly the path a rail-gating wake takes. Return: 0 if the rail went off (or was
 * already off), 1 if another vote keeps it on (then it is a CAR reset cycle only), else an error.
 */
int
nvkm_device_tegra_cold_cycle(struct nvkm_device *device)
{
	struct nvkm_device_tegra *tdev;
	int ret;

	if (!device->func->tegra)
		return -ENODEV;
	tdev = device->func->tegra(device);
	if (tdev->clks_on)
		nvkm_device_tegra_railgate(device, true);

	ret = nvkm_device_tegra_rail_off(device);
	if (ret < 0)
		return ret;
	/* TRM 5.5.1.1: rail off after clamp/reset/clocks; let it discharge fully */
	msleep(20);
	tdev->ring_cold = true;
	tdev->gr_cold = true;
	return ret;
}

/*
 * The GPU could not be brought back: stop every access to it for the rest of the boot.
 *
 * nvkm_device.gone first (all nvkm register accessors and polls become no-ops), its interrupt
 * masked at the GIC, then the partition is left powered, clocked and out of reset with the
 * clamps removed. That last part is deliberate: on Tegra a CPU access to the GPU aperture
 * (BAR0 registers, BAR1 USERD) while the GPU is in reset or unclocked never completes and
 * hangs the bus until the watchdog resets the SoC (r213/r214: a client's teardown after the
 * give-up, ~25 s, hard hang). A powered GPU answers every access, at worst with a priv ring
 * error value, so an access that slips past the software guards cannot hang the SoC.
 * vdd_gpu stays on (it is needed for that) until the reboot. Called again after LP0 (which
 * resets the GPU's CAR clock and reset behind our back) to put it back into that state.
 */
void
nvkm_device_tegra_give_up(struct nvkm_device *device)
{
	struct nvkm_device_tegra *tdev;
	bool first = !device->gone;

	WRITE_ONCE(device->gone, true);
	if (!device->func->tegra)
		return;
	tdev = device->func->tegra(device);

	if (first && device->intr.alloc && device->intr.irq >= 0)
		disable_irq(device->intr.irq);

	if (tdev->vdd && !tdev->vdd_on) {
		if (tdev->vdd_boot_uv)
			regulator_set_voltage(tdev->vdd, tdev->vdd_boot_uv, 1200000);
		if (!regulator_enable(tdev->vdd)) {
			tdev->vdd_on = true;
			usleep_range(2000, 3000);
		}
	}
	if (tdev->rail_off) {
		tdev->rail_off = false;
		tegra_soctherm_gpu_hold(false);
	}
	if (!tdev->clks_on && tdev->vdd_on) {
		if (clk_prepare_enable(tdev->clk))
			return;
		if (clk_prepare_enable(tdev->clk_ref)) {
			clk_disable_unprepare(tdev->clk);
			return;
		}
		if (clk_prepare_enable(tdev->clk_pwr)) {
			clk_disable_unprepare(tdev->clk_ref);
			clk_disable_unprepare(tdev->clk);
			return;
		}
		udelay(10);
		if (!tdev->pdev->dev.pm_domain) {
			reset_control_assert(tdev->rst);
			udelay(10);
			tegra_pmc_powergate_remove_clamping(tdev->pmc, TEGRA_POWERGATE_3D);
			udelay(10);
			reset_control_deassert(tdev->rst);
			udelay(10);
		}
		tdev->clks_on = true;
	}
	if (tdev->mc_blocked) {
		reset_control_deassert(tdev->mc_rst);
		tdev->mc_blocked = false;
	}
	if (first)
		dev_err(&tdev->pdev->dev,
		"GPU given up: no further register access, left powered (%s) until reboot\n",
		tdev->clks_on ? "clocked, out of reset" : "clocks could not be enabled");
}

int
nvkm_device_tegra_railgate(struct nvkm_device *device, bool gate)
{
	struct nvkm_device_tegra *tdev;

	if (!device->func->tegra)
		return -ENODEV;
	tdev = device->func->tegra(device);

	if (!gate)
		return nvkm_device_tegra_power_up(tdev);

	if (!tdev->pdev->dev.pm_domain) {
		reset_control_assert(tdev->rst);
		udelay(10);
		tegra_pmc_powergate_clamp(tdev->pmc, TEGRA_POWERGATE_3D);
		udelay(10);
	}

	nvkm_device_tegra_clocks_off(tdev);
	return 0;
}

static void *
nvkm_device_tegra_dtor(struct nvkm_device *device)
{
	struct nvkm_device_tegra *tdev = nvkm_device_tegra(device);
	nvkm_device_tegra_power_down(tdev);
	nvkm_device_tegra_remove_iommu(tdev);
	return tdev;
}

static const struct nvkm_device_func
nvkm_device_tegra_func = {
	.tegra = nvkm_device_tegra,
	.dtor = nvkm_device_tegra_dtor,
	.irq = nvkm_device_tegra_irq,
	.resource_addr = nvkm_device_tegra_resource_addr,
	.resource_size = nvkm_device_tegra_resource_size,
	.cpu_coherent = false,
};

int
nvkm_device_tegra_new(const struct nvkm_device_tegra_func *func,
		      struct platform_device *pdev,
		      const char *cfg, const char *dbg,
		      struct nvkm_device **pdevice)
{
	struct nvkm_device_tegra *tdev;
	unsigned long rate;
	int ret;

	if (!(tdev = kzalloc_obj(*tdev)))
		return -ENOMEM;

	tdev->func = func;
	tdev->pdev = pdev;

	tdev->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(tdev->regs))
		return PTR_ERR(tdev->regs);

	if (func->require_vdd) {
		tdev->vdd = devm_regulator_get(&pdev->dev, "vdd");
		if (IS_ERR(tdev->vdd)) {
			ret = PTR_ERR(tdev->vdd);
			goto free;
		}
	}

	tdev->rst = devm_reset_control_get(&pdev->dev, "gpu");
	if (IS_ERR(tdev->rst)) {
		ret = PTR_ERR(tdev->rst);
		goto free;
	}

	/* optional: the GPU's MC client hot reset (flush/block around a rail power-off) */
	tdev->mc_rst = devm_reset_control_get_optional_exclusive(&pdev->dev, "mc");
	if (IS_ERR(tdev->mc_rst)) {
		dev_warn(&pdev->dev, "no MC client reset: %ld\n", PTR_ERR(tdev->mc_rst));
		tdev->mc_rst = NULL;
	}

	tdev->clk = devm_clk_get(&pdev->dev, "gpu");
	if (IS_ERR(tdev->clk)) {
		ret = PTR_ERR(tdev->clk);
		goto free;
	}

	rate = clk_get_rate(tdev->clk);
	if (rate == 0) {
		ret = clk_set_rate(tdev->clk, ULONG_MAX);
		if (ret < 0)
			goto free;

		rate = clk_get_rate(tdev->clk);

		dev_dbg(&pdev->dev, "GPU clock set to %lu\n", rate);
	}

	if (func->require_ref_clk)
		tdev->clk_ref = devm_clk_get(&pdev->dev, "ref");
	if (IS_ERR(tdev->clk_ref)) {
		ret = PTR_ERR(tdev->clk_ref);
		goto free;
	}

	tdev->clk_pwr = devm_clk_get(&pdev->dev, "pwr");
	if (IS_ERR(tdev->clk_pwr)) {
		ret = PTR_ERR(tdev->clk_pwr);
		goto free;
	}

	/*
	 * The GPU reads its floorsweeping/TPC configuration from the fuse block
	 * when it comes out of reset after a power-up. With the fuse clock gated
	 * those reads return garbage (GPC0 TPC count 0x00030000 instead of 1 after
	 * a vdd_gpu cycle) and GR init times out. Keep it running for as long as
	 * the driver is bound. Optional: old device trees have no "fuse" clock.
	 */
	tdev->clk_fuse = devm_clk_get_optional_enabled(&pdev->dev, "fuse");
	if (IS_ERR(tdev->clk_fuse)) {
		ret = PTR_ERR(tdev->clk_fuse);
		goto free;
	}

	tdev->pmc = devm_tegra_pmc_get(&pdev->dev);
	if (IS_ERR(tdev->pmc)) {
		ret = PTR_ERR(tdev->pmc);
		goto free;
	}

	/**
	 * The IOMMU bit defines the upper limit of the GPU-addressable space.
	 */
	ret = dma_set_mask(&pdev->dev, DMA_BIT_MASK(tdev->func->iommu_bit));
	if (ret)
		goto free;

	nvkm_device_tegra_probe_iommu(tdev);

	ret = nvkm_device_tegra_power_up(tdev);
	if (ret)
		goto remove;

	tdev->gpu_speedo = tegra_sku_info.gpu_speedo_value;
	tdev->gpu_speedo_id = tegra_sku_info.gpu_speedo_id;
	ret = nvkm_device_ctor(&nvkm_device_tegra_func, NULL, &pdev->dev,
			       NVKM_DEVICE_TEGRA, pdev->id, NULL,
			       cfg, dbg, &tdev->device);
	if (ret)
		goto powerdown;

	*pdevice = &tdev->device;

	return 0;

powerdown:
	nvkm_device_tegra_power_down(tdev);
remove:
	nvkm_device_tegra_remove_iommu(tdev);
free:
	kfree(tdev);
	return ret;
}
#else
int
nvkm_device_tegra_railgate(struct nvkm_device *device, bool gate)
{
	return -ENOSYS;
}

int
nvkm_device_tegra_cold_cycle(struct nvkm_device *device)
{
	return -ENOSYS;
}

void
nvkm_device_tegra_give_up(struct nvkm_device *device)
{
	WRITE_ONCE(device->gone, true);
}

int
nvkm_device_tegra_rail_off(struct nvkm_device *device)
{
	return -ENOSYS;
}

bool
nvkm_device_tegra_rail_is_off(struct nvkm_device *device)
{
	return false;
}

int
nvkm_device_tegra_power_off(struct nvkm_device *device)
{
	return -ENOSYS;
}

void
nvkm_device_tegra_ring_reinit(struct nvkm_device *device)
{
}

bool
nvkm_device_tegra_take_gr_cold(struct nvkm_device *device)
{
	return false;
}

int
nvkm_device_tegra_boot_voltage(struct nvkm_device *device)
{
	return -ENOSYS;
}

int
nvkm_device_tegra_new(const struct nvkm_device_tegra_func *func,
		      struct platform_device *pdev,
		      const char *cfg, const char *dbg,
		      struct nvkm_device **pdevice)
{
	return -ENOSYS;
}
#endif
