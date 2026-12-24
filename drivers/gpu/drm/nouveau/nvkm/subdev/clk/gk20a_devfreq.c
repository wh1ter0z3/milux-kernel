// SPDX-License-Identifier: MIT
#include <linux/clk.h>
#include <linux/devfreq_cooling.h>
#include <linux/interconnect.h>
#include <linux/math64.h>
#include <linux/platform_device.h>
#include <linux/pm_opp.h>

#include <drm/drm_managed.h>

#include <subdev/clk.h>

#include "nouveau_drv.h"
#include "nouveau_chan.h"
#include "priv.h"
#include "gk20a_devfreq.h"
#include "gk20a.h"
#include "gp10b.h"

#define PMU_BUSY_CYCLES_NORM_MAX		1000U

#define PWR_PMU_IDLE_COUNTER_TOTAL		0U
#define PWR_PMU_IDLE_COUNTER_BUSY		4U

#define PWR_PMU_IDLE_COUNT_REG_OFFSET		0x0010A508U
#define PWR_PMU_IDLE_COUNT_REG_SIZE		16U
#define PWR_PMU_IDLE_COUNT_MASK			0x7FFFFFFFU
#define PWR_PMU_IDLE_COUNT_RESET_VALUE		(0x1U << 31U)

#define PWR_PMU_IDLE_INTR_REG_OFFSET		0x0010A9E8U
#define PWR_PMU_IDLE_INTR_ENABLE_VALUE		0U

#define PWR_PMU_IDLE_INTR_STATUS_REG_OFFSET	0x0010A9ECU
#define PWR_PMU_IDLE_INTR_STATUS_MASK		0x00000001U
#define PWR_PMU_IDLE_INTR_STATUS_RESET_VALUE	0x1U

#define PWR_PMU_IDLE_THRESHOLD_REG_OFFSET	0x0010A8A0U
#define PWR_PMU_IDLE_THRESHOLD_REG_SIZE		4U
#define PWR_PMU_IDLE_THRESHOLD_MAX_VALUE	0x7FFFFFFFU

#define PWR_PMU_IDLE_CTRL_REG_OFFSET		0x0010A50CU
#define PWR_PMU_IDLE_CTRL_REG_SIZE		16U
#define PWR_PMU_IDLE_CTRL_VALUE_MASK		0x3U
#define PWR_PMU_IDLE_CTRL_VALUE_BUSY		0x2U
#define PWR_PMU_IDLE_CTRL_VALUE_ALWAYS		0x3U
#define PWR_PMU_IDLE_CTRL_FILTER_MASK		(0x1U << 2)
#define PWR_PMU_IDLE_CTRL_FILTER_DISABLED	0x0U

#define PWR_PMU_IDLE_MASK_REG_OFFSET		0x0010A504U
#define PWR_PMU_IDLE_MASK_REG_SIZE		16U
#define PWM_PMU_IDLE_MASK_GR_ENABLED		0x1U
#define PWM_PMU_IDLE_MASK_CE_2_ENABLED		0x200000U

/*
 * Memory bandwidth to ask the EMC for, as NVIDIA's driver does: GK20A moves up to 32 bytes per GPU clock, and its
 * emc3d ratio requests 75 % of that. Scaled by how busy the GPU was over the last poll, so an idle GPU at a high clock
 * does not hold the memory clock up.
 */
#define GK20A_EMC_BYTES_PER_CLK			32U
#define GK20A_EMC_RATIO_MAX			750U	/* per mille */

/**
 * struct gk20a_devfreq - Device frequency management
 */
struct gk20a_devfreq {
	/** @devfreq: devfreq device. */
	struct devfreq *devfreq;

	/** @regs: Device registers. */
	void __iomem *regs;

	/** @gov_data: Governor data. */
	struct devfreq_simple_ondemand_data gov_data;

	/** @busy_time: Busy time. */
	ktime_t busy_time;

	/** @total_time: Total time. */
	ktime_t total_time;

	/** @time_last_update: Last update time. */
	ktime_t time_last_update;

	/** @cooling: Cooling device, so thermal zones can cap the GPU clock. */
	struct thermal_cooling_device *cooling;

	/** @icc_read: Memory interconnect path for GPU reads (NULL without "interconnects" in the DT). */
	struct icc_path *icc_read;

	/** @icc_write: Memory interconnect path for GPU writes. */
	struct icc_path *icc_write;

	/** @load: Busy share of the last sampling period, in per mille. */
	u32 load;

	/** @pstate: pstate last requested from the clk subdev (0: none yet). */
	int pstate;

	/** @kbps: EMC bandwidth last requested, in kB/s. */
	u32 kbps;

	/**
	 * @gated: set by gk20a_devfreq_suspend() until gk20a_devfreq_resume(). The GPU may be in
	 * reset with its clocks off: a devfreq update that still runs (a thermal cooling state
	 * change goes through PM QoS even with the monitor suspended, and a read of cur_freq)
	 * must not touch its registers, or the bus hangs.
	 */
	bool gated;

	/** @cur_freq: GPC clock last set, reported while gated. */
	unsigned long cur_freq;
};

static struct gk20a_devfreq *dev_to_gk20a_devfreq(struct device *dev)
{
	struct nouveau_drm *drm = dev_get_drvdata(dev);
	struct nvkm_subdev *subdev = nvkm_device_subdev(drm->nvkm, NVKM_SUBDEV_CLK, 0);
	struct nvkm_clk *base = nvkm_clk(subdev);

	switch (drm->nvkm->chipset) {
	case 0x13b: return gp10b_clk(base)->devfreq; break;
	default: return gk20a_clk(base)->devfreq; break;
	}
}

static void gk20a_pmu_init_perfmon_counter(struct gk20a_devfreq *gdevfreq)
{
	u32 data;

	// Set pmu idle intr status bit on total counter overflow
	writel(PWR_PMU_IDLE_INTR_ENABLE_VALUE,
	       gdevfreq->regs + PWR_PMU_IDLE_INTR_REG_OFFSET);

	writel(PWR_PMU_IDLE_THRESHOLD_MAX_VALUE,
	       gdevfreq->regs + PWR_PMU_IDLE_THRESHOLD_REG_OFFSET +
	       (PWR_PMU_IDLE_COUNTER_TOTAL * PWR_PMU_IDLE_THRESHOLD_REG_SIZE));

	// Setup counter for total cycles
	data = readl(gdevfreq->regs + PWR_PMU_IDLE_CTRL_REG_OFFSET +
		     (PWR_PMU_IDLE_COUNTER_TOTAL * PWR_PMU_IDLE_CTRL_REG_SIZE));
	data &= ~(PWR_PMU_IDLE_CTRL_VALUE_MASK | PWR_PMU_IDLE_CTRL_FILTER_MASK);
	data |= PWR_PMU_IDLE_CTRL_VALUE_ALWAYS | PWR_PMU_IDLE_CTRL_FILTER_DISABLED;
	writel(data, gdevfreq->regs + PWR_PMU_IDLE_CTRL_REG_OFFSET +
		     (PWR_PMU_IDLE_COUNTER_TOTAL * PWR_PMU_IDLE_CTRL_REG_SIZE));

	// Setup counter for busy cycles
	writel(PWM_PMU_IDLE_MASK_GR_ENABLED | PWM_PMU_IDLE_MASK_CE_2_ENABLED,
	       gdevfreq->regs + PWR_PMU_IDLE_MASK_REG_OFFSET +
	       (PWR_PMU_IDLE_COUNTER_BUSY * PWR_PMU_IDLE_MASK_REG_SIZE));

	data = readl(gdevfreq->regs + PWR_PMU_IDLE_CTRL_REG_OFFSET +
		     (PWR_PMU_IDLE_COUNTER_BUSY * PWR_PMU_IDLE_CTRL_REG_SIZE));
	data &= ~(PWR_PMU_IDLE_CTRL_VALUE_MASK | PWR_PMU_IDLE_CTRL_FILTER_MASK);
	data |= PWR_PMU_IDLE_CTRL_VALUE_BUSY | PWR_PMU_IDLE_CTRL_FILTER_DISABLED;
	writel(data, gdevfreq->regs + PWR_PMU_IDLE_CTRL_REG_OFFSET +
		     (PWR_PMU_IDLE_COUNTER_BUSY * PWR_PMU_IDLE_CTRL_REG_SIZE));
}

static u32 gk20a_pmu_read_idle_counter(struct gk20a_devfreq *gdevfreq, u32 counter_id)
{
	u32 ret;

	ret = readl(gdevfreq->regs + PWR_PMU_IDLE_COUNT_REG_OFFSET +
		    (counter_id * PWR_PMU_IDLE_COUNT_REG_SIZE));

	return ret & PWR_PMU_IDLE_COUNT_MASK;
}

static void gk20a_pmu_reset_idle_counter(struct gk20a_devfreq *gdevfreq, u32 counter_id)
{
	writel(PWR_PMU_IDLE_COUNT_RESET_VALUE, gdevfreq->regs + PWR_PMU_IDLE_COUNT_REG_OFFSET +
					       (counter_id * PWR_PMU_IDLE_COUNT_REG_SIZE));
}

static u32 gk20a_pmu_read_idle_intr_status(struct gk20a_devfreq *gdevfreq)
{
	u32 ret;

	ret = readl(gdevfreq->regs + PWR_PMU_IDLE_INTR_STATUS_REG_OFFSET);

	return ret & PWR_PMU_IDLE_INTR_STATUS_MASK;
}

static void gk20a_pmu_clear_idle_intr_status(struct gk20a_devfreq *gdevfreq)
{
	writel(PWR_PMU_IDLE_INTR_STATUS_RESET_VALUE,
	       gdevfreq->regs + PWR_PMU_IDLE_INTR_STATUS_REG_OFFSET);
}

static void gk20a_devfreq_update_utilization(struct gk20a_devfreq *gdevfreq)
{
	ktime_t now, last;
	u64 busy_cycles, total_cycles;
	u32 norm, intr_status;

	now = ktime_get();
	last = gdevfreq->time_last_update;
	gdevfreq->total_time = ktime_us_delta(now, last);

	busy_cycles = gk20a_pmu_read_idle_counter(gdevfreq, PWR_PMU_IDLE_COUNTER_BUSY);
	total_cycles = gk20a_pmu_read_idle_counter(gdevfreq, PWR_PMU_IDLE_COUNTER_TOTAL);
	intr_status = gk20a_pmu_read_idle_intr_status(gdevfreq);

	gk20a_pmu_reset_idle_counter(gdevfreq, PWR_PMU_IDLE_COUNTER_BUSY);
	gk20a_pmu_reset_idle_counter(gdevfreq, PWR_PMU_IDLE_COUNTER_TOTAL);

	if (intr_status != 0UL) {
		norm = PMU_BUSY_CYCLES_NORM_MAX;
		gk20a_pmu_clear_idle_intr_status(gdevfreq);
	} else if (total_cycles == 0ULL || busy_cycles > total_cycles) {
		norm = PMU_BUSY_CYCLES_NORM_MAX;
	} else {
		norm = (u32)div64_u64(busy_cycles * PMU_BUSY_CYCLES_NORM_MAX,
				total_cycles);
	}

	gdevfreq->busy_time = div_u64(gdevfreq->total_time * norm, PMU_BUSY_CYCLES_NORM_MAX);
	gdevfreq->time_last_update = now;
	gdevfreq->load = norm;
}

static void gk20a_devfreq_set_bw(struct gk20a_devfreq *gdevfreq, unsigned long freq)
{
	u32 ratio = min(gdevfreq->load, GK20A_EMC_RATIO_MAX);
	u32 kbps = div_u64((u64)freq * GK20A_EMC_BYTES_PER_CLK * ratio, 1000 * 1000);

	/* ignore changes under 1/16: they would only re-run the EMC request aggregation */
	if (abs((int)kbps - (int)gdevfreq->kbps) <= gdevfreq->kbps / 16 && (kbps || !gdevfreq->kbps))
		return;
	gdevfreq->kbps = kbps;

	/* average bandwidth: it adds up with the display's and the other clients' on the EMC */
	icc_set_bw(gdevfreq->icc_read, kBps_to_icc(kbps / 4 * 3), 0);
	icc_set_bw(gdevfreq->icc_write, kBps_to_icc(kbps / 4), 0);
}

static int gk20a_devfreq_target(struct device *dev, unsigned long *freq,
				u32 flags)
{
	struct nouveau_drm *drm = dev_get_drvdata(dev);
	struct nvkm_subdev *subdev = nvkm_device_subdev(drm->nvkm, NVKM_SUBDEV_CLK, 0);
	struct nvkm_clk *base = nvkm_clk(subdev);
	struct nvkm_pstate *pstates = base->func->pstates;
	int nr_pstates = base->func->nr_pstates;
	struct gk20a_devfreq *gdevfreq;
	int i, ret;

	for (i = 0; i < nr_pstates - 1; i++)
		if (pstates[i].base.domain[nv_clk_src_gpc] * GK20A_CLK_GPC_MDIV >= *freq)
			break;

	/*
	 * devfreq calls this on every poll (50 ms) even when the frequency does not change. Each nvkm_clk_ustate()
	 * queues the pstate work, which asks power_supply_is_system_supplied() for AC power: on the Mi Pad 1 that
	 * runtime-resumed the I2C charger ~65 times a second with an idle GPU. Only ask for a different pstate.
	 */
	gdevfreq = dev_to_gk20a_devfreq(dev);
	if (gdevfreq && READ_ONCE(gdevfreq->gated)) {
		/* powered down: request the clock again at resume (pstate 0 = none yet) */
		*freq = pstates[i].base.domain[nv_clk_src_gpc] * GK20A_CLK_GPC_MDIV;
		gdevfreq->pstate = 0;
		return 0;
	}
	if (!gdevfreq || gdevfreq->pstate != pstates[i].pstate) {
		ret = nvkm_clk_ustate(base, pstates[i].pstate, 0);
		ret |= nvkm_clk_ustate(base, pstates[i].pstate, 1);
		if (ret) {
			nvkm_error(subdev, "cannot update clock\n");
			return ret;
		}
		if (gdevfreq)
			gdevfreq->pstate = pstates[i].pstate;
	}

	*freq = pstates[i].base.domain[nv_clk_src_gpc] * GK20A_CLK_GPC_MDIV;

	if (gdevfreq) {
		gdevfreq->cur_freq = *freq;
		gk20a_devfreq_set_bw(gdevfreq, *freq);
	}

	return 0;
}

static int gk20a_devfreq_get_cur_freq(struct device *dev, unsigned long *freq)
{
	struct nouveau_drm *drm = dev_get_drvdata(dev);
	struct nvkm_subdev *subdev = nvkm_device_subdev(drm->nvkm, NVKM_SUBDEV_CLK, 0);
	struct nvkm_clk *base = nvkm_clk(subdev);
	struct gk20a_devfreq *gdevfreq = dev_to_gk20a_devfreq(dev);

	if (gdevfreq && READ_ONCE(gdevfreq->gated)) {
		*freq = gdevfreq->cur_freq;
		return 0;
	}

	*freq = nvkm_clk_read(base, nv_clk_src_gpc) * GK20A_CLK_GPC_MDIV;

	return 0;
}

static void gk20a_devfreq_reset(struct gk20a_devfreq *gdevfreq)
{
	gk20a_pmu_reset_idle_counter(gdevfreq, PWR_PMU_IDLE_COUNTER_BUSY);
	gk20a_pmu_reset_idle_counter(gdevfreq, PWR_PMU_IDLE_COUNTER_TOTAL);
	gk20a_pmu_clear_idle_intr_status(gdevfreq);

	gdevfreq->busy_time = 0;
	gdevfreq->total_time = 0;
	gdevfreq->time_last_update = ktime_get();
}

static int gk20a_devfreq_get_dev_status(struct device *dev,
					struct devfreq_dev_status *status)
{
	struct nouveau_drm *drm = dev_get_drvdata(dev);
	struct gk20a_devfreq *gdevfreq = dev_to_gk20a_devfreq(dev);

	gk20a_devfreq_get_cur_freq(dev, &status->current_frequency);

	if (READ_ONCE(gdevfreq->gated)) {
		/* powered down: idle, and the PMU counters must not be read */
		status->busy_time = 0;
		status->total_time = 1;
		return 0;
	}

	gk20a_devfreq_update_utilization(gdevfreq);

	status->busy_time = ktime_to_ns(gdevfreq->busy_time);
	status->total_time = ktime_to_ns(gdevfreq->total_time);

	gk20a_devfreq_reset(gdevfreq);

	NV_DEBUG(drm, "busy %lu total %lu %lu %% freq %lu MHz\n",
		 status->busy_time, status->total_time,
		 status->busy_time / (status->total_time / 100),
		 status->current_frequency / 1000 / 1000);

	return 0;
}

/* GPU load for monitors (htop-style tools read it; the driver has no per-client engine statistics) */
static ssize_t gpu_load_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct gk20a_devfreq *gdevfreq = dev_to_gk20a_devfreq(dev);

	return sysfs_emit(buf, "%u\n", gdevfreq ? READ_ONCE(gdevfreq->load) / 10 : 0);
}
static DEVICE_ATTR_RO(gpu_load);

static void gk20a_devfreq_remove_load(void *dev)
{
	device_remove_file(dev, &dev_attr_gpu_load);
}

static struct devfreq_dev_profile gk20a_devfreq_profile = {
	.timer = DEVFREQ_TIMER_DELAYED,
	.polling_ms = 50,
	.target = gk20a_devfreq_target,
	.get_cur_freq = gk20a_devfreq_get_cur_freq,
	.get_dev_status = gk20a_devfreq_get_dev_status,
};

static void gk20a_devfreq_cooling_release(struct drm_device *dev, void *cooling)
{
	devfreq_cooling_unregister(cooling);
}

int gk20a_devfreq_init(struct nvkm_clk *base, struct gk20a_devfreq **gdevfreq)
{
	struct nvkm_device *device = base->subdev.device;
	struct nouveau_drm *drm = dev_get_drvdata(device->dev);
	struct nvkm_device_tegra *tdev = device->func->tegra(device);
	struct nvkm_pstate *pstates = base->func->pstates;
	int nr_pstates = base->func->nr_pstates;
	struct gk20a_devfreq *new_gdevfreq;
	int i;

	new_gdevfreq = drmm_kzalloc(drm->dev, sizeof(struct gk20a_devfreq), GFP_KERNEL);
	if (!new_gdevfreq)
		return -ENOMEM;

	new_gdevfreq->regs = tdev->regs;

	new_gdevfreq->icc_read = devm_of_icc_get(device->dev, "read");
	new_gdevfreq->icc_write = devm_of_icc_get(device->dev, "write");
	if (IS_ERR(new_gdevfreq->icc_read) || IS_ERR(new_gdevfreq->icc_write)) {
		nvkm_warn(&base->subdev, "no EMC bandwidth requests: %ld\n",
			  PTR_ERR(IS_ERR(new_gdevfreq->icc_read) ? new_gdevfreq->icc_read : new_gdevfreq->icc_write));
		new_gdevfreq->icc_read = NULL;
		new_gdevfreq->icc_write = NULL;
	}

	for (i = 0; i < nr_pstates; i++)
		dev_pm_opp_add(base->subdev.device->dev,
			       pstates[i].base.domain[nv_clk_src_gpc] * GK20A_CLK_GPC_MDIV, 0);

	gk20a_pmu_init_perfmon_counter(new_gdevfreq);
	gk20a_devfreq_reset(new_gdevfreq);

	gk20a_devfreq_profile.initial_freq =
		nvkm_clk_read(base, nv_clk_src_gpc) * GK20A_CLK_GPC_MDIV;

	new_gdevfreq->gov_data.upthreshold = 45;
	new_gdevfreq->gov_data.downdifferential = 5;

	/*
	 * Publish before the devfreq device exists: its callbacks look the state up through the clk subdev, and
	 * they can run as soon as it is added (first poll) or the cooling device below is bound to a thermal
	 * zone that is already past a trip point (immediate update).
	 */
	*gdevfreq = new_gdevfreq;

	new_gdevfreq->devfreq = devm_devfreq_add_device(device->dev,
							&gk20a_devfreq_profile,
							DEVFREQ_GOV_SIMPLE_ONDEMAND,
							&new_gdevfreq->gov_data);
	if (IS_ERR(new_gdevfreq->devfreq)) {
		int ret = PTR_ERR(new_gdevfreq->devfreq);

		new_gdevfreq->devfreq = NULL;
		*gdevfreq = NULL;
		return ret;
	}

	/*
	 * Let thermal zones cap the clock (the GPU node needs #cooling-cells): at its top clocks a passively
	 * cooled GK20A heats up by more than 10 C/s under load.
	 */
	new_gdevfreq->cooling = of_devfreq_cooling_register(device->dev->of_node, new_gdevfreq->devfreq);
	if (IS_ERR(new_gdevfreq->cooling)) {
		nvkm_warn(&base->subdev, "no devfreq cooling device: %ld\n", PTR_ERR(new_gdevfreq->cooling));
		new_gdevfreq->cooling = NULL;
	} else if (drmm_add_action_or_reset(drm->dev, gk20a_devfreq_cooling_release, new_gdevfreq->cooling)) {
		new_gdevfreq->cooling = NULL;
	}

	if (!device_create_file(device->dev, &dev_attr_gpu_load))
		devm_add_action_or_reset(device->dev, gk20a_devfreq_remove_load, device->dev);

	return 0;
}

int gk20a_devfreq_resume(struct device *dev)
{
	struct gk20a_devfreq *gdevfreq = dev_to_gk20a_devfreq(dev);

	if (!gdevfreq || !gdevfreq->devfreq)
		return 0;

	gdevfreq->pstate = 0;	/* the clock was re-initialised: request it again */
	WRITE_ONCE(gdevfreq->gated, false);
	return devfreq_resume_device(gdevfreq->devfreq);
}

int gk20a_devfreq_suspend(struct device *dev)
{
	struct gk20a_devfreq *gdevfreq = dev_to_gk20a_devfreq(dev);

	int ret;

	if (!gdevfreq || !gdevfreq->devfreq)
		return 0;

	ret = devfreq_suspend_device(gdevfreq->devfreq);
	WRITE_ONCE(gdevfreq->gated, true);

	/* the GPU is powered down: drop its memory bandwidth request until devfreq polls again */
	icc_set_bw(gdevfreq->icc_read, 0, 0);
	icc_set_bw(gdevfreq->icc_write, 0, 0);
	gdevfreq->kbps = 0;

	return ret;
}
