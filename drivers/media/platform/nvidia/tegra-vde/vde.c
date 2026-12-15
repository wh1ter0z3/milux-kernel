// SPDX-License-Identifier: GPL-2.0+
/*
 * NVIDIA Tegra Video decoder driver
 *
 * Copyright (C) 2016-2017 Dmitry Osipenko <digetx@gmail.com>
 *
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/dma-buf.h>
#include <linux/genalloc.h>
#include <linux/interrupt.h>
#include <linux/list.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_opp.h>
#include <linux/pm_runtime.h>
#include <linux/reset.h>
#include <linux/slab.h>
#include <linux/uaccess.h>

#include <soc/tegra/common.h>
#include <soc/tegra/pmc.h>

#include "vde.h"

#define CREATE_TRACE_POINTS
#include "trace.h"

void tegra_vde_writel(struct tegra_vde *vde, u32 value,
		      void __iomem *base, u32 offset)
{
	trace_vde_writel(vde, base, offset, value);

	writel_relaxed(value, base + offset);
}

u32 tegra_vde_readl(struct tegra_vde *vde, void __iomem *base, u32 offset)
{
	u32 value = readl_relaxed(base + offset);

	trace_vde_readl(vde, base, offset, value);

	return value;
}

void tegra_vde_set_bits(struct tegra_vde *vde, u32 mask,
			void __iomem *base, u32 offset)
{
	u32 value = tegra_vde_readl(vde, base, offset);

	tegra_vde_writel(vde, value | mask, base, offset);
}

int tegra_vde_alloc_bo(struct tegra_vde *vde,
		       struct tegra_vde_bo **ret_bo,
		       enum dma_data_direction dma_dir,
		       size_t size)
{
	struct device *dev = vde->dev;
	struct tegra_vde_bo *bo;
	int err;

	bo = kzalloc_obj(*bo);
	if (!bo)
		return -ENOMEM;

	bo->vde = vde;
	bo->size = size;
	bo->dma_dir = dma_dir;
	bo->dma_attrs = DMA_ATTR_WRITE_COMBINE |
			DMA_ATTR_NO_KERNEL_MAPPING;

	if (!vde->domain)
		bo->dma_attrs |= DMA_ATTR_FORCE_CONTIGUOUS;

	bo->dma_cookie = dma_alloc_attrs(dev, bo->size, &bo->dma_handle,
					 GFP_KERNEL, bo->dma_attrs);
	if (!bo->dma_cookie) {
		dev_err(dev, "Failed to allocate DMA buffer of size: %zu\n",
			bo->size);
		err = -ENOMEM;
		goto free_bo;
	}

	err = dma_get_sgtable_attrs(dev, &bo->sgt, bo->dma_cookie,
				    bo->dma_handle, bo->size, bo->dma_attrs);
	if (err) {
		dev_err(dev, "Failed to get DMA buffer SG table: %d\n", err);
		goto free_attrs;
	}

	err = dma_map_sgtable(dev, &bo->sgt, bo->dma_dir, bo->dma_attrs);
	if (err) {
		dev_err(dev, "Failed to map DMA buffer SG table: %d\n", err);
		goto free_table;
	}

	if (vde->domain) {
		err = tegra_vde_iommu_map(vde, &bo->sgt, &bo->iova, bo->size);
		if (err) {
			dev_err(dev, "Failed to map DMA buffer IOVA: %d\n", err);
			goto unmap_sgtable;
		}

		bo->dma_addr = iova_dma_addr(&vde->iova, bo->iova);
	} else {
		bo->dma_addr = sg_dma_address(bo->sgt.sgl);
	}

	*ret_bo = bo;

	return 0;

unmap_sgtable:
	dma_unmap_sgtable(dev, &bo->sgt, bo->dma_dir, bo->dma_attrs);
free_table:
	sg_free_table(&bo->sgt);
free_attrs:
	dma_free_attrs(dev, bo->size, bo->dma_cookie, bo->dma_handle,
		       bo->dma_attrs);
free_bo:
	kfree(bo);

	return err;
}

void tegra_vde_free_bo(struct tegra_vde_bo *bo)
{
	struct tegra_vde *vde = bo->vde;
	struct device *dev = vde->dev;

	if (vde->domain)
		tegra_vde_iommu_unmap(vde, bo->iova);

	dma_unmap_sgtable(dev, &bo->sgt, bo->dma_dir, bo->dma_attrs);

	sg_free_table(&bo->sgt);

	dma_free_attrs(dev, bo->size, bo->dma_cookie, bo->dma_handle,
		       bo->dma_attrs);
	kfree(bo);
}

static irqreturn_t tegra_vde_isr(int irq, void *data)
{
	struct tegra_vde *vde = data;

	if (completion_done(&vde->decode_completion))
		return IRQ_NONE;

	tegra_vde_set_bits(vde, 0, vde->frameid, 0x208);
	complete(&vde->decode_completion);

	return IRQ_HANDLED;
}

static __maybe_unused int tegra_vde_runtime_suspend(struct device *dev)
{
	struct tegra_vde *vde = dev_get_drvdata(dev);
	int err;

	if (!dev->pm_domain) {
		err = tegra_pmc_powergate_power_off(vde->pmc,
						    TEGRA_POWERGATE_VDEC);
		if (err) {
			dev_err(dev, "Failed to power down HW: %d\n", err);
			return err;
		}
	}

	clk_disable_unprepare(vde->clk);

	reset_control_assert(vde->rst_bsev);
	clk_disable_unprepare(vde->clk_bsev);

	reset_control_release(vde->rst);
	reset_control_release(vde->rst_mc);

	return 0;
}

/*
 * Clock scaling (opt-in, tegra_vde.clk_scale=1).
 *
 * The VDE runs at its boot rate (assigned-clock-rates, 408 MHz on the Mi Pad), which in
 * the core DVFS table needs 1050 mV while decoding. The stock Android stack decodes
 * 1080p30 H.264 and VP8 at 120 MHz ("VDE LowCorner Freq"), bursting to its maximum only
 * at stream start; this VDE decodes 1080p High at about 110 fps at 408 MHz, so 30 fps
 * needs roughly a third of it.
 *
 * Busy-time governor: the first frame after an idle gap (> 1 s) or after a failed frame
 * runs at the full rate. Then, every window of at least 250 ms, the decode time in the
 * window gives the load at the current rate; the next rate is the lowest step that keeps
 * the load at or below clk_scale_target percent, the full rate as soon as the load is
 * above 90 %. Steps are the clock rates nearest below the VDE's core voltage levels
 * (120, 216, 276 MHz: 800, 850, 900 mV) plus the full rate; the rate is set through the
 * OPP table, so the core voltage vote follows. clk_scale_min_hz sets a floor.
 */
static bool clk_scale;
module_param(clk_scale, bool, 0644);
MODULE_PARM_DESC(clk_scale, "scale the VDE clock with the decode load (default off: fixed boot rate)");

static uint clk_scale_target = 70;
module_param(clk_scale_target, uint, 0644);
MODULE_PARM_DESC(clk_scale_target, "clock scaling: target load in percent (default 70)");

static uint clk_scale_min_hz;
module_param(clk_scale_min_hz, uint, 0644);
MODULE_PARM_DESC(clk_scale_min_hz, "clock scaling: lowest rate in Hz (default 0 = lowest step, about 120 MHz)");

#define TEGRA_VDE_SCALE_WINDOW_NS	(250 * NSEC_PER_MSEC)
#define TEGRA_VDE_SCALE_IDLE_MS		1000

void tegra_vde_clk_scale_init(struct tegra_vde *vde)
{
	static const unsigned long levels[] = { 120000000, 216000000, 276000000 };
	unsigned int i;
	long r;

	vde->scale_max = clk_get_rate(vde->clk);
	vde->scale_rate = vde->scale_max;
	vde->scale_nsteps = 0;

	for (i = 0; i < ARRAY_SIZE(levels); i++) {
		r = clk_round_rate(vde->clk, levels[i]);
		if (r <= 0 || r > levels[i] || r >= vde->scale_max)
			continue;
		if (vde->scale_nsteps &&
		    vde->scale_steps[vde->scale_nsteps - 1] == r)
			continue;
		vde->scale_steps[vde->scale_nsteps++] = r;
	}
}

static void tegra_vde_clk_scale_set(struct tegra_vde *vde, unsigned long rate)
{
	int err;

	if (rate == vde->scale_rate)
		return;

	if (dev_pm_opp_get_opp_count(vde->dev) > 0)
		err = dev_pm_opp_set_rate(vde->dev, rate);
	else
		err = clk_set_rate(vde->clk, rate);
	if (err) {
		dev_warn_ratelimited(vde->dev, "clock %lu Hz: %d\n", rate, err);
		return;
	}

	dev_dbg(vde->dev, "clock %lu -> %lu Hz\n", vde->scale_rate, rate);
	vde->scale_rate = rate;
}

/* before a frame is started: the hardware lock is held and the VDE is powered */
void tegra_vde_clk_scale_begin(struct tegra_vde *vde)
{
	ktime_t now = ktime_get();
	unsigned long rate = vde->scale_max;

	if (!READ_ONCE(clk_scale) || !vde->scale_nsteps) {
		vde->scale_active = false;
		tegra_vde_clk_scale_set(vde, rate);
		return;
	}

	if (!vde->scale_active ||
	    ktime_ms_delta(now, vde->scale_last_end) > TEGRA_VDE_SCALE_IDLE_MS) {
		/* stream (re)start: full rate, new window */
		vde->scale_active = true;
		vde->scale_win_start = now;
		vde->scale_busy_ns = 0;
	} else {
		s64 win = ktime_to_ns(ktime_sub(now, vde->scale_win_start));

		rate = vde->scale_rate;
		if (win >= TEGRA_VDE_SCALE_WINDOW_NS) {
			u64 load = div64_u64(vde->scale_busy_ns * 100, win);
			u64 need = div64_u64((u64)vde->scale_rate * load,
					     max(clk_scale_target, 10U));
			unsigned int i;

			rate = vde->scale_max;
			if (load <= 90) {
				for (i = 0; i < vde->scale_nsteps; i++) {
					if (vde->scale_steps[i] >= need &&
					    vde->scale_steps[i] >= clk_scale_min_hz) {
						rate = vde->scale_steps[i];
						break;
					}
				}
			}
			vde->scale_win_start = now;
			vde->scale_busy_ns = 0;
		}
	}

	tegra_vde_clk_scale_set(vde, rate);
	vde->scale_start = ktime_get();
}

/* after the frame completed (@err = 0) or failed */
void tegra_vde_clk_scale_end(struct tegra_vde *vde, int err)
{
	ktime_t now = ktime_get();

	vde->scale_busy_ns += ktime_to_ns(ktime_sub(now, vde->scale_start));
	vde->scale_last_end = now;
	if (err)
		vde->scale_active = false;	/* next frame at the full rate */
}

static __maybe_unused int tegra_vde_runtime_resume(struct device *dev)
{
	struct tegra_vde *vde = dev_get_drvdata(dev);
	int err;

	err = reset_control_acquire(vde->rst_mc);
	if (err) {
		dev_err(dev, "Failed to acquire mc reset: %d\n", err);
		return err;
	}

	err = reset_control_acquire(vde->rst);
	if (err) {
		dev_err(dev, "Failed to acquire reset: %d\n", err);
		goto release_mc_reset;
	}

	/*
	 * Tegra114+ gate the bitstream engine (BSEV) separately: its clock
	 * must run and its reset be cycled with the partition, otherwise any
	 * BSEV register access hangs the CPU.
	 */
	err = clk_prepare_enable(vde->clk_bsev);
	if (err) {
		dev_err(dev, "Failed to enable BSEV clock: %d\n", err);
		goto release_reset;
	}

	err = reset_control_assert(vde->rst_bsev);
	if (err) {
		dev_err(dev, "Failed to assert BSEV reset: %d\n", err);
		goto disable_bsev_clk;
	}

	if (!dev->pm_domain) {
		err = tegra_pmc_powergate_sequence_power_up(vde->pmc,
							    TEGRA_POWERGATE_VDEC,
							    vde->clk, vde->rst);
		if (err) {
			dev_err(dev, "Failed to power up HW : %d\n", err);
			goto disable_bsev_clk;
		}
	} else {
		/*
		 * tegra_pmc_powergate_sequence_power_up() leaves clocks enabled,
		 * while GENPD not.
		 */
		err = clk_prepare_enable(vde->clk);
		if (err) {
			dev_err(dev, "Failed to enable clock: %d\n", err);
			goto disable_bsev_clk;
		}
	}

	if (vde->rst_bsev) {
		usleep_range(10, 20);

		err = reset_control_deassert(vde->rst_bsev);
		if (err) {
			dev_err(dev, "Failed to deassert BSEV reset: %d\n", err);
			goto power_off;
		}
	}

	return 0;

power_off:
	if (!dev->pm_domain)
		tegra_pmc_powergate_power_off(vde->pmc, TEGRA_POWERGATE_VDEC);
	clk_disable_unprepare(vde->clk);
disable_bsev_clk:
	clk_disable_unprepare(vde->clk_bsev);
release_reset:
	reset_control_release(vde->rst);
release_mc_reset:
	reset_control_release(vde->rst_mc);

	return err;
}

static int tegra_vde_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct tegra_vde *vde;
	int irq, err;

	vde = devm_kzalloc(dev, sizeof(*vde), GFP_KERNEL);
	if (!vde)
		return -ENOMEM;

	platform_set_drvdata(pdev, vde);

	vde->soc = of_device_get_match_data(&pdev->dev);
	vde->dev = dev;

	vde->sxe = devm_platform_ioremap_resource_byname(pdev, "sxe");
	if (IS_ERR(vde->sxe))
		return PTR_ERR(vde->sxe);

	vde->bsev = devm_platform_ioremap_resource_byname(pdev, "bsev");
	if (IS_ERR(vde->bsev))
		return PTR_ERR(vde->bsev);

	vde->mbe = devm_platform_ioremap_resource_byname(pdev, "mbe");
	if (IS_ERR(vde->mbe))
		return PTR_ERR(vde->mbe);

	/*
	 * Tegra124: a unit at VDE + 0x2E00, between the VDMA and FRAMEID
	 * blocks, holds the internal SRAM address of the CABAC working area
	 * in its register 0. It is not part of the "sxe".."frameid" register
	 * ranges, so map it from the base of the decoder.
	 */
	if (vde->soc->supports_high_profile) {
		struct resource *res;

		res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "sxe");
		if (!res)
			return -EINVAL;

		vde->cabac = devm_ioremap(dev, res->start + 0x2E00, 0x100);
		if (!vde->cabac)
			return -ENOMEM;
	}

	vde->ppe = devm_platform_ioremap_resource_byname(pdev, "ppe");
	if (IS_ERR(vde->ppe))
		return PTR_ERR(vde->ppe);

	vde->mce = devm_platform_ioremap_resource_byname(pdev, "mce");
	if (IS_ERR(vde->mce))
		return PTR_ERR(vde->mce);

	vde->tfe = devm_platform_ioremap_resource_byname(pdev, "tfe");
	if (IS_ERR(vde->tfe))
		return PTR_ERR(vde->tfe);

	vde->ppb = devm_platform_ioremap_resource_byname(pdev, "ppb");
	if (IS_ERR(vde->ppb))
		return PTR_ERR(vde->ppb);

	vde->vdma = devm_platform_ioremap_resource_byname(pdev, "vdma");
	if (IS_ERR(vde->vdma))
		return PTR_ERR(vde->vdma);

	vde->frameid = devm_platform_ioremap_resource_byname(pdev, "frameid");
	if (IS_ERR(vde->frameid))
		return PTR_ERR(vde->frameid);

	vde->clk = devm_clk_get(dev, NULL);
	if (IS_ERR(vde->clk)) {
		err = PTR_ERR(vde->clk);
		dev_err(dev, "Could not get VDE clk %d\n", err);
		return err;
	}

	vde->rst = devm_reset_control_get_exclusive_released(dev, NULL);
	if (IS_ERR(vde->rst)) {
		err = PTR_ERR(vde->rst);
		dev_err(dev, "Could not get VDE reset %d\n", err);
		return err;
	}

	vde->rst_mc = devm_reset_control_get_optional_exclusive_released(dev, "mc");
	if (IS_ERR(vde->rst_mc)) {
		err = PTR_ERR(vde->rst_mc);
		dev_err(dev, "Could not get MC reset %d\n", err);
		return err;
	}

	vde->clk_bsev = devm_clk_get_optional(dev, "bsev");
	if (IS_ERR(vde->clk_bsev))
		return dev_err_probe(dev, PTR_ERR(vde->clk_bsev),
				     "Could not get BSEV clk\n");

	vde->rst_bsev = devm_reset_control_get_optional_exclusive(dev, "bsev");
	if (IS_ERR(vde->rst_bsev))
		return dev_err_probe(dev, PTR_ERR(vde->rst_bsev),
				     "Could not get BSEV reset\n");

	/* without its own clock and reset the T124 BSEV hangs the CPU */
	if (vde->soc->supports_block_linear && (!vde->clk_bsev || !vde->rst_bsev))
		return dev_err_probe(dev, -EINVAL,
				     "BSEV clock and reset are required\n");

	vde->pmc = devm_tegra_pmc_get(dev);
	if (IS_ERR(vde->pmc))
		return dev_err_probe(dev, PTR_ERR(vde->pmc),
				     "failed to get PMC\n");

	irq = platform_get_irq_byname(pdev, "sync-token");
	if (irq < 0)
		return irq;

	err = devm_request_irq(dev, irq, tegra_vde_isr, 0,
			       dev_name(dev), vde);
	if (err) {
		dev_err(dev, "Could not request IRQ %d\n", err);
		return err;
	}

	err = devm_tegra_core_dev_init_opp_table_common(dev);
	if (err) {
		dev_err(dev, "Could initialize OPP table %d\n", err);
		return err;
	}

	vde->iram_pool = of_gen_pool_get(dev->of_node, "iram", 0);
	if (!vde->iram_pool) {
		dev_err(dev, "Could not get IRAM pool\n");
		return -EPROBE_DEFER;
	}

	vde->iram = gen_pool_dma_alloc(vde->iram_pool,
				       gen_pool_size(vde->iram_pool),
				       &vde->iram_lists_addr);
	if (!vde->iram) {
		dev_err(dev, "Could not reserve IRAM\n");
		return -ENOMEM;
	}

	INIT_LIST_HEAD(&vde->map_list);
	mutex_init(&vde->map_lock);
	sema_init(&vde->lock, 1);
	init_completion(&vde->decode_completion);
	tegra_vde_clk_scale_init(vde);

	err = tegra_vde_iommu_init(vde);
	if (err) {
		dev_err(dev, "Failed to initialize IOMMU: %d\n", err);
		goto err_gen_free;
	}

	pm_runtime_enable(dev);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_set_autosuspend_delay(dev, 300);

	/*
	 * VDE partition may be left ON after bootloader, hence let's
	 * power-cycle it in order to put hardware into a predictable lower
	 * power state.
	 */
	err = pm_runtime_resume_and_get(dev);
	if (err)
		goto err_pm_runtime;

	pm_runtime_put(dev);

	err = tegra_vde_alloc_bo(vde, &vde->secure_bo, DMA_FROM_DEVICE, 4096);
	if (err) {
		dev_err(dev, "Failed to allocate secure BO: %d\n", err);
		goto err_pm_runtime;
	}

	/* MPEG-2: MBE working buffer, 2 x 0x60 bytes per macroblock (MP@HL) */
	if (vde->soc->supports_high_profile) {
		err = tegra_vde_alloc_bo(vde, &vde->mpeg2_bo, DMA_BIDIRECTIONAL,
					 8160 * 0x60 * 2);
		if (err)
			goto err_free_secure_bo;
	}

	err = tegra_vde_v4l2_init(vde);
	if (err) {
		dev_err(dev, "Failed to initialize V4L2: %d\n", err);
		goto err_free_secure_bo;
	}

	return 0;

err_free_secure_bo:
	if (vde->mpeg2_bo)
		tegra_vde_free_bo(vde->mpeg2_bo);
	tegra_vde_free_bo(vde->secure_bo);
err_pm_runtime:
	pm_runtime_dont_use_autosuspend(dev);
	pm_runtime_disable(dev);

	tegra_vde_iommu_deinit(vde);

err_gen_free:
	gen_pool_free(vde->iram_pool, (unsigned long)vde->iram,
		      gen_pool_size(vde->iram_pool));

	return err;
}

static void tegra_vde_remove(struct platform_device *pdev)
{
	struct tegra_vde *vde = platform_get_drvdata(pdev);
	struct device *dev = &pdev->dev;

	tegra_vde_v4l2_deinit(vde);
	if (vde->mpeg2_bo)
		tegra_vde_free_bo(vde->mpeg2_bo);
	tegra_vde_free_bo(vde->secure_bo);

	/*
	 * As it increments RPM usage_count even on errors, we don't need to
	 * check the returned code here.
	 */
	pm_runtime_get_sync(dev);

	pm_runtime_dont_use_autosuspend(dev);
	pm_runtime_disable(dev);

	/*
	 * Balance RPM state, the VDE power domain is left ON and hardware
	 * is clock-gated. It's safe to reboot machine now.
	 */
	pm_runtime_put_noidle(dev);
	clk_disable_unprepare(vde->clk);

	tegra_vde_dmabuf_cache_unmap_all(vde);
	tegra_vde_iommu_deinit(vde);

	gen_pool_free(vde->iram_pool, (unsigned long)vde->iram,
		      gen_pool_size(vde->iram_pool));
}

static void tegra_vde_shutdown(struct platform_device *pdev)
{
	/*
	 * On some devices bootloader isn't ready to a power-gated VDE on
	 * a warm-reboot, machine will hang in that case.
	 */
	pm_runtime_get_sync(&pdev->dev);
}

static __maybe_unused int tegra_vde_pm_suspend(struct device *dev)
{
	struct tegra_vde *vde = dev_get_drvdata(dev);
	int err;

	down(&vde->lock);

	err = pm_runtime_force_suspend(dev);
	if (err < 0) {
		up(&vde->lock);
		return err;
	}

	return 0;
}

static __maybe_unused int tegra_vde_pm_resume(struct device *dev)
{
	struct tegra_vde *vde = dev_get_drvdata(dev);
	int err;

	err = pm_runtime_force_resume(dev);
	if (err < 0)
		return err;

	up(&vde->lock);

	return 0;
}

static const struct dev_pm_ops tegra_vde_pm_ops = {
	SET_RUNTIME_PM_OPS(tegra_vde_runtime_suspend,
			   tegra_vde_runtime_resume,
			   NULL)
	SET_SYSTEM_SLEEP_PM_OPS(tegra_vde_pm_suspend,
				tegra_vde_pm_resume)
};

static const u32 tegra124_decoded_fmts[] = {
	/* T124 has no pitch-linear output, only the GPU's block-linear one */
	V4L2_PIX_FMT_YUV420M_NVBL,
};

static const struct tegra_coded_fmt_desc tegra124_coded_fmts[] = {
	{
		.fourcc = V4L2_PIX_FMT_H264_SLICE,
		/* up to 32768 macroblocks, e.g. 3840x2160 or 4096x2048 */
		.frmsize = {
			.min_width = 16,
			.max_width = 4096,
			.step_width = 16,
			.min_height = 16,
			.max_height = 4096,
			.step_height = 16,
		},
		.num_decoded_fmts = ARRAY_SIZE(tegra124_decoded_fmts),
		.decoded_fmts = tegra124_decoded_fmts,
		.decode_run = tegra_vde_h264_decode_run,
		.decode_wait = tegra_vde_h264_decode_wait,
	},
	{
		.fourcc = V4L2_PIX_FMT_MPEG2_SLICE,
		/* MP@HL; progressive frames */
		.frmsize = {
			.min_width = 16,
			.max_width = 1920,
			.step_width = 16,
			.min_height = 16,
			.max_height = 1088,
			.step_height = 16,
		},
		.num_decoded_fmts = ARRAY_SIZE(tegra124_decoded_fmts),
		.decoded_fmts = tegra124_decoded_fmts,
		.decode_run = tegra_vde_mpeg2_decode_run,
		.decode_wait = tegra_vde_mpeg2_decode_wait,
	},
};

static const u32 tegra20_decoded_fmts[] = {
	V4L2_PIX_FMT_YUV420M,
	V4L2_PIX_FMT_YVU420M,
};

static const struct tegra_coded_fmt_desc tegra20_coded_fmts[] = {
	{
		.fourcc = V4L2_PIX_FMT_H264_SLICE,
		.frmsize = {
			.min_width = 16,
			.max_width = 1920,
			.step_width = 16,
			.min_height = 16,
			.max_height = 2032,
			.step_height = 16,
		},
		.num_decoded_fmts = ARRAY_SIZE(tegra20_decoded_fmts),
		.decoded_fmts = tegra20_decoded_fmts,
		.decode_run = tegra_vde_h264_decode_run,
		.decode_wait = tegra_vde_h264_decode_wait,
	},
};

static const struct tegra_vde_soc tegra124_vde_soc = {
	.supports_ref_pic_marking = true,
	.supports_block_linear = true,
	.supports_high_profile = true,
	.max_mbs_per_dim = 256,
	.max_mbs = 32768,
	.coded_fmts = tegra124_coded_fmts,
	.num_coded_fmts = ARRAY_SIZE(tegra124_coded_fmts),
};

static const struct tegra_vde_soc tegra114_vde_soc = {
	.supports_ref_pic_marking = true,
	.coded_fmts = tegra20_coded_fmts,
	.num_coded_fmts = ARRAY_SIZE(tegra20_coded_fmts),
};

static const struct tegra_vde_soc tegra30_vde_soc = {
	.supports_ref_pic_marking = false,
	.coded_fmts = tegra20_coded_fmts,
	.num_coded_fmts = ARRAY_SIZE(tegra20_coded_fmts),
};

static const struct tegra_vde_soc tegra20_vde_soc = {
	.supports_ref_pic_marking = false,
	.coded_fmts = tegra20_coded_fmts,
	.num_coded_fmts = ARRAY_SIZE(tegra20_coded_fmts),
};

static const struct of_device_id tegra_vde_of_match[] = {
	{ .compatible = "nvidia,tegra124-vde", .data = &tegra124_vde_soc },
	{ .compatible = "nvidia,tegra114-vde", .data = &tegra114_vde_soc },
	{ .compatible = "nvidia,tegra30-vde", .data = &tegra30_vde_soc },
	{ .compatible = "nvidia,tegra20-vde", .data = &tegra20_vde_soc },
	{ },
};
MODULE_DEVICE_TABLE(of, tegra_vde_of_match);

static struct platform_driver tegra_vde_driver = {
	.probe		= tegra_vde_probe,
	.remove		= tegra_vde_remove,
	.shutdown	= tegra_vde_shutdown,
	.driver		= {
		.name		= "tegra-vde",
		.of_match_table = tegra_vde_of_match,
		.pm		= &tegra_vde_pm_ops,
	},
};
module_platform_driver(tegra_vde_driver);

MODULE_DESCRIPTION("NVIDIA Tegra Video Decoder driver");
MODULE_AUTHOR("Dmitry Osipenko <digetx@gmail.com>");
MODULE_LICENSE("GPL");
