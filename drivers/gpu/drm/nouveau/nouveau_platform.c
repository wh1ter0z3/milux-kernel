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

static int __maybe_unused nouveau_platform_suspend(struct device *dev)
{
	if (nouveau_platform_rail_gated(dev))
		return 0;
	return gk20a_devfreq_suspend(dev);
}

static int __maybe_unused nouveau_platform_resume(struct device *dev)
{
	if (nouveau_platform_rail_gated(dev))
		return 0;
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
	gk20a_devfreq_resume(dev);
	return ret;
}

static const struct dev_pm_ops nouveau_pm_ops = {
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
