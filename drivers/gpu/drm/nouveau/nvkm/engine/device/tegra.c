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

#if IS_ENABLED(CONFIG_ARM_DMA_USE_IOMMU)
#include <asm/dma-iommu.h>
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
		ret = regulator_enable(tdev->vdd);
		if (ret)
			goto err_power;
		tdev->vdd_on = true;
		vdd_enabled = true;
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
nvkm_device_tegra_new(const struct nvkm_device_tegra_func *func,
		      struct platform_device *pdev,
		      const char *cfg, const char *dbg,
		      struct nvkm_device **pdevice)
{
	return -ENOSYS;
}
#endif
