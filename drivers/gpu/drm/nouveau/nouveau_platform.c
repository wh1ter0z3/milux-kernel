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
#include "nouveau_platform.h"

#include <linux/pm_runtime.h>
#include <linux/moduleparam.h>
#include <soc/tegra/pmc.h>

#include <nvkm/subdev/clk/gk20a_devfreq.h>

static int nouveau_platform_probe(struct platform_device *pdev)
{
	const struct nvkm_device_tegra_func *func;
	struct nvkm_device *device = NULL;
	struct drm_device *drm;

	func = of_device_get_match_data(&pdev->dev);

	drm = nouveau_platform_device_create(func, pdev, &device);
	return PTR_ERR_OR_ZERO(drm);
}

static void nouveau_platform_remove(struct platform_device *pdev)
{
	struct nouveau_drm *drm = platform_get_drvdata(pdev);

	/*
	 * The gk20a devfreq device is devm-managed on this platform device and outlives the nvkm
	 * teardown below: stop its monitor first, or its next poll reads a freed GPU (panic on
	 * "modprobe -r nouveau" in devfreq_simple_ondemand_func -> gk20a_devfreq_get_dev_status).
	 */
	gk20a_devfreq_suspend(&pdev->dev);
	nouveau_drm_device_remove(drm);
}

#ifdef CONFIG_PM
/*
 * Rail gated (runtime suspended with runtime PM in use): devfreq is already stopped. Without
 * nouveau.tegra_railgate runtime PM is never enabled for the platform device, whose status
 * then reads "suspended" all the time: check both.
 */
static bool nouveau_platform_rail_gated(struct device *dev)
{
	return pm_runtime_enabled(dev) && pm_runtime_status_suspended(dev);
}

/*
 * Tegra124 LP0 (Mi Pad): the vendor kernel and NVIDIA's deep-sleep rail table have vdd_gpu off and
 * the GPU clamped in LP0. When LP0 is armed, save the GPU state as for a runtime suspend, reset,
 * clamp and stop it, and switch vdd_gpu off for the transition even though the DT keeps it
 * always-on (nouveau hangs if the rail drops while it runs); resume powers it up and restores.
 */
static bool nouveau_tegra_lp0_railgate;
module_param_named(tegra_lp0_railgate, nouveau_tegra_lp0_railgate, bool, 0644);
MODULE_PARM_DESC(tegra_lp0_railgate, "Tegra GPU: rail-gate and clamp across LP0 (default off; hangs LP1 on the Mi Pad)");
static bool nouveau_platform_lp0_gated;
/*
 * Without rail gating the GPU stays powered through LP0, but its clock and reset in the core-domain
 * CAR are lost and come back reset: the GPU loses its state (GPCPLL included), and nouveau's next
 * pstate change times out sliding a GPCPLL it believes is running, then hangs the bus. Save the GPU
 * state as for a system suspend and re-initialise it on resume, as on a PCI GPU after D3cold.
 */
static bool nouveau_platform_lp0_saved;

static int __maybe_unused nouveau_platform_suspend(struct device *dev)
{
	struct nouveau_drm *drm = dev_get_drvdata(dev);
	int ret;

	/*
	 * GPU given up: gate it through the clock framework for LP0, which resets its CAR clock
	 * and reset; resume parks it powered again (nvkm_device_tegra_give_up()).
	 */
	if (drm && nouveau_platform_gpu_dead()) {
		nvkm_device_tegra_railgate(drm->nvkm, true);
		return 0;
	}
	if (nouveau_platform_rail_gated(dev))
		return 0;
	ret = gk20a_devfreq_suspend(dev);
	if (ret || !drm || !tegra_pmc_lp0_armed())
		return ret;

	if (!nouveau_tegra_lp0_railgate) {
		ret = nouveau_platform_lp0_suspend(drm);
		if (ret) {
			dev_warn(dev, "LP0: GPU state save failed: %d\n", ret);
			gk20a_devfreq_resume(dev);
			return ret;
		}
		nouveau_platform_lp0_saved = true;
		dev_info(dev, "LP0: GPU state saved\n");
		return 0;
	}

	ret = nouveau_platform_railgate_suspend(drm);
	if (ret) {
		dev_warn(dev, "LP0: GPU rail gating failed: %d, keeping it powered\n", ret);
		gk20a_devfreq_resume(dev);
		return 0;
	}
	ret = nvkm_device_tegra_rail_off(drm->nvkm);
	nouveau_platform_lp0_gated = true;
	dev_info(dev, "LP0: GPU rail-gated and clamped, vdd_gpu %s (%d)\n",
		 ret ? "on" : "off", ret);
	return 0;
}

/*
 * nouveau.tegra_railgate_vdd=1: a GPU gated with vdd_gpu off is powered up again before a
 * system suspend, so suspend and LP0 take the same path as with the rail on (the runtime PM
 * core holds a reference from here to complete, so it is not gated again meanwhile).
 */
static int nouveau_platform_prepare(struct device *dev)
{
	struct nouveau_drm *drm = dev_get_drvdata(dev);

	if (drm && nouveau_platform_rail_gated(dev) &&
	    nvkm_device_tegra_rail_is_off(drm->nvkm) &&
	    nouveau_platform_railgate_vdd() < 2)
		pm_runtime_resume(dev);
	return 0;
}

static int __maybe_unused nouveau_platform_resume(struct device *dev)
{
	struct nouveau_drm *drm = dev_get_drvdata(dev);

	if (drm && nouveau_platform_gpu_dead()) {
		nouveau_platform_lp0_saved = false;
		nouveau_platform_lp0_gated = false;
		nvkm_device_tegra_give_up(drm->nvkm);
		return 0;
	}

	if (nouveau_platform_lp0_saved) {
		int ret;

		nouveau_platform_lp0_saved = false;
		ret = nouveau_platform_lp0_resume(drm);
		if (ret) {
			/* keep a GPU that did not come back idle: no devfreq polling, no pstate work */
			dev_err(dev, "LP0: GPU re-init failed: %d, GPU left idle\n", ret);
			return 0;
		}
	} else if (nouveau_platform_lp0_gated) {
		int ret;

		nouveau_platform_lp0_gated = false;
		ret = nouveau_platform_railgate_resume(drm);
		if (ret)
			dev_err(dev, "LP0: GPU power-up failed: %d\n", ret);
	} else if (nouveau_platform_rail_gated(dev)) {
		return 0;
	}
	return gk20a_devfreq_resume(dev);
}

/* rail gating (nouveau.tegra_railgate=1): devfreq must not touch a powered-down GPU */
static int nouveau_platform_rpm_suspend(struct device *dev)
{
	struct nouveau_drm *drm = dev_get_drvdata(dev);
	int ret;

	if (!drm)
		return -EBUSY;
	gk20a_devfreq_suspend(dev);
	ret = nouveau_platform_runtime_suspend(drm);
	if (ret)
		gk20a_devfreq_resume(dev);
	return ret;
}

static int nouveau_platform_rpm_resume(struct device *dev)
{
	struct nouveau_drm *drm = dev_get_drvdata(dev);
	int ret;

	if (!drm)
		return 0;
	ret = nouveau_platform_runtime_resume(drm);
	/* devfreq reads the GPCPLL: keep it away from a GPU that did not come back */
	if (!ret)
		gk20a_devfreq_resume(dev);
	return ret;
}

static const struct dev_pm_ops nouveau_pm_ops = {
	.prepare = nouveau_platform_prepare,
	SET_SYSTEM_SLEEP_PM_OPS(nouveau_platform_suspend, nouveau_platform_resume)
	SET_RUNTIME_PM_OPS(nouveau_platform_rpm_suspend, nouveau_platform_rpm_resume, NULL)
};
#endif

#if IS_ENABLED(CONFIG_OF)
static const struct nvkm_device_tegra_func gk20a_platform_data = {
	.iommu_bit = 34,
	.require_vdd = true,
};

static const struct nvkm_device_tegra_func gm20b_platform_data = {
	.iommu_bit = 34,
	.require_vdd = true,
	.require_ref_clk = true,
};

static const struct nvkm_device_tegra_func gp10b_platform_data = {
	.iommu_bit = 36,
	/* power provided by generic PM domains */
	.require_vdd = false,
};

static const struct of_device_id nouveau_platform_match[] = {
	{
		.compatible = "nvidia,gk20a",
		.data = &gk20a_platform_data,
	},
	{
		.compatible = "nvidia,gm20b",
		.data = &gm20b_platform_data,
	},
	{
		.compatible = "nvidia,gp10b",
		.data = &gp10b_platform_data,
	},
	{ }
};

MODULE_DEVICE_TABLE(of, nouveau_platform_match);
#endif

struct platform_driver nouveau_platform_driver = {
	.driver = {
		.name = "nouveau",
		.of_match_table = of_match_ptr(nouveau_platform_match),
#ifdef CONFIG_PM
		.pm = &nouveau_pm_ops,
#endif
	},
	.probe = nouveau_platform_probe,
	.remove = nouveau_platform_remove,
};
