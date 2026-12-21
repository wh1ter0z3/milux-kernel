// SPDX-License-Identifier: GPL-2.0-only
/*
 * CPU complex suspend & resume functions for Tegra SoCs
 *
 * Copyright (c) 2009-2012, NVIDIA Corporation. All rights reserved.
 */

#include <linux/clk/tegra.h>
#include <linux/cpumask.h>
#include <linux/cpu_pm.h>
#include <trace/events/power.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/suspend.h>
#include <linux/moduleparam.h>
#include <linux/vmalloc.h>

#include <linux/firmware/trusted_foundations.h>

#include <soc/tegra/flowctrl.h>
#include <soc/tegra/fuse.h>
#include <soc/tegra/pm.h>
#include <soc/tegra/pmc.h>

#include <asm/cacheflush.h>
#include <asm/firmware.h>
#include <asm/idmap.h>
#include <asm/proc-fns.h>
#include <asm/smp_plat.h>
#include <asm/suspend.h>
#include <asm/tlbflush.h>

#include "iomap.h"
#include "pm.h"
#include "reset.h"
#include "sleep.h"

#ifdef CONFIG_PM_SLEEP
static DEFINE_SPINLOCK(tegra_lp2_lock);
static u32 iram_save_size;
static void *iram_save_addr;
struct tegra_lp1_iram tegra_lp1_iram;
void (*tegra_tear_down_cpu)(void);
void (*tegra_sleep_core_finish)(unsigned long v2p);
static int (*tegra_sleep_func)(unsigned long v2p);

static void tegra_tear_down_cpu_init(void)
{
	switch (tegra_get_chip_id()) {
	case TEGRA20:
		if (IS_ENABLED(CONFIG_ARCH_TEGRA_2x_SOC))
			tegra_tear_down_cpu = tegra20_tear_down_cpu;
		break;
	case TEGRA30:
	case TEGRA114:
	case TEGRA124:
		if (IS_ENABLED(CONFIG_ARCH_TEGRA_3x_SOC) ||
		    IS_ENABLED(CONFIG_ARCH_TEGRA_114_SOC) ||
		    IS_ENABLED(CONFIG_ARCH_TEGRA_124_SOC))
			tegra_tear_down_cpu = tegra30_tear_down_cpu;
		break;
	}
}

/*
 * restore_cpu_complex
 *
 * restores cpu clock setting, clears flow controller
 *
 * Always called on CPU 0.
 */
static void restore_cpu_complex(void)
{
	int cpu = smp_processor_id();

	BUG_ON(cpu != 0);

#ifdef CONFIG_SMP
	cpu = cpu_logical_map(cpu);
#endif

	/* Restore the CPU clock settings */
	tegra_cpu_clock_resume();

	flowctrl_cpu_suspend_exit(cpu);
}

/*
 * suspend_cpu_complex
 *
 * saves pll state for use by restart_plls, prepares flow controller for
 * transition to suspend state
 *
 * Must always be called on cpu 0.
 */
static void suspend_cpu_complex(void)
{
	int cpu = smp_processor_id();

	BUG_ON(cpu != 0);

#ifdef CONFIG_SMP
	cpu = cpu_logical_map(cpu);
#endif

	/* Save the CPU clock settings */
	tegra_cpu_clock_suspend();

	flowctrl_cpu_suspend_enter(cpu);
}

void tegra_pm_clear_cpu_in_lp2(void)
{
	int phy_cpu_id = cpu_logical_map(smp_processor_id());
	u32 *cpu_in_lp2 = tegra_cpu_lp2_mask;

	spin_lock(&tegra_lp2_lock);

	BUG_ON(!(*cpu_in_lp2 & BIT(phy_cpu_id)));
	*cpu_in_lp2 &= ~BIT(phy_cpu_id);

	spin_unlock(&tegra_lp2_lock);
}

void tegra_pm_set_cpu_in_lp2(void)
{
	int phy_cpu_id = cpu_logical_map(smp_processor_id());
	u32 *cpu_in_lp2 = tegra_cpu_lp2_mask;

	spin_lock(&tegra_lp2_lock);

	BUG_ON((*cpu_in_lp2 & BIT(phy_cpu_id)));
	*cpu_in_lp2 |= BIT(phy_cpu_id);

	spin_unlock(&tegra_lp2_lock);
}

static int tegra_sleep_cpu(unsigned long v2p)
{
	if (tegra_cpu_car_ops->rail_off_ready &&
	    WARN_ON(!tegra_cpu_rail_off_ready()))
		return -EBUSY;

	/*
	 * L2 cache disabling using kernel API only allowed when all
	 * secondary CPU's are offline. Cache have to be disabled with
	 * MMU-on if cache maintenance is done via Trusted Foundations
	 * firmware. Note that CPUIDLE won't ever enter powergate on Tegra30
	 * if any of secondary CPU's is online and this is the LP2-idle
	 * code-path only for Tegra20/30.
	 */
#ifdef CONFIG_OUTER_CACHE
	if (trusted_foundations_registered() && outer_cache.disable)
		outer_cache.disable();
#endif
	/*
	 * Note that besides of setting up CPU reset vector this firmware
	 * call may also do the following, depending on the FW version:
	 *  1) Disable L2. But this doesn't matter since we already
	 *     disabled the L2.
	 *  2) Disable D-cache. This need to be taken into account in
	 *     particular by the tegra_disable_clean_inv_dcache() which
	 *     shall avoid the re-disable.
	 */
	call_firmware_op(prepare_idle, TF_PM_MODE_LP2);

	setup_mm_for_reboot();
	tegra_sleep_cpu_finish(v2p);

	/* should never here */
	BUG();

	return 0;
}

static void tegra_pm_set(enum tegra_suspend_mode mode)
{
	u32 value;

	switch (tegra_get_chip_id()) {
	case TEGRA20:
	case TEGRA30:
		break;
	default:
		/* Turn off CRAIL */
		value = flowctrl_read_cpu_csr(0);
		value &= ~FLOW_CTRL_CSR_ENABLE_EXT_MASK;
		value |= FLOW_CTRL_CSR_ENABLE_EXT_CRAIL;
		flowctrl_write_cpu_csr(0, value);
		break;
	}

	tegra_pmc_enter_suspend_mode(mode);
}

int tegra_pm_enter_lp2(void)
{
	int err;

	tegra_pm_set(TEGRA_SUSPEND_LP2);

	cpu_cluster_pm_enter();
	suspend_cpu_complex();

	err = cpu_suspend(PHYS_OFFSET - PAGE_OFFSET, &tegra_sleep_cpu);

	/*
	 * Resume L2 cache if it wasn't re-enabled early during resume,
	 * which is the case for Tegra30 that has to re-enable the cache
	 * via firmware call. In other cases cache is already enabled and
	 * hence re-enabling is a no-op. This is always a no-op on Tegra114+.
	 */
	outer_resume();

	restore_cpu_complex();
	cpu_cluster_pm_exit();

	call_firmware_op(prepare_idle, TF_PM_MODE_NONE);

	return err;
}

enum tegra_suspend_mode tegra_pm_validate_suspend_mode(
				enum tegra_suspend_mode mode)
{
	/*
	 * The Tegra devices support suspending to LP1 or lower currently.
	 */
	if (mode > TEGRA_SUSPEND_LP1)
		return TEGRA_SUSPEND_LP1;

	return mode;
}

static int tegra_sleep_core(unsigned long v2p)
{
	/* Mi Pad: the TLK secure monitor owns the reset vector and enters LP1 itself */
	if (tegra_tlk_lp1_resume) {
		int err = tegra30_sleep_core_tlk(tegra_tlk_lp1_resume, TEGRA_TLK_PSCI_LP1);

		pr_err("TLK refused LP1: %d\n", err);
		return err ?: -EIO;
	}

	/*
	 * Cache have to be disabled with MMU-on if cache maintenance is done
	 * via Trusted Foundations firmware. This is a no-op on Tegra114+.
	 */
	if (trusted_foundations_registered())
		outer_disable();

	call_firmware_op(prepare_idle, TF_PM_MODE_LP1);

	setup_mm_for_reboot();
	tegra_sleep_core_finish(v2p);

	/* should never here */
	BUG();

	return 0;
}

/*
 * tegra_lp1_iram_hook
 *
 * Hooking the address of LP1 reset vector and SDRAM self-refresh code in
 * SDRAM. These codes not be copied to IRAM in this fuction. We need to
 * copy these code to IRAM before LP0/LP1 suspend and restore the content
 * of IRAM after resume.
 */
static bool tegra_lp1_iram_hook(void)
{
	switch (tegra_get_chip_id()) {
	case TEGRA20:
		if (IS_ENABLED(CONFIG_ARCH_TEGRA_2x_SOC))
			tegra20_lp1_iram_hook();
		break;
	case TEGRA30:
	case TEGRA114:
	case TEGRA124:
		if (IS_ENABLED(CONFIG_ARCH_TEGRA_3x_SOC) ||
		    IS_ENABLED(CONFIG_ARCH_TEGRA_114_SOC) ||
		    IS_ENABLED(CONFIG_ARCH_TEGRA_124_SOC))
			tegra30_lp1_iram_hook();
		break;
	default:
		break;
	}

	if (!tegra_lp1_iram.start_addr || !tegra_lp1_iram.end_addr)
		return false;

	iram_save_size = tegra_lp1_iram.end_addr - tegra_lp1_iram.start_addr;
	iram_save_addr = kmalloc(iram_save_size, GFP_KERNEL);
	if (!iram_save_addr)
		return false;

	return true;
}

static bool tegra_sleep_core_init(void)
{
	switch (tegra_get_chip_id()) {
	case TEGRA20:
		if (IS_ENABLED(CONFIG_ARCH_TEGRA_2x_SOC))
			tegra20_sleep_core_init();
		break;
	case TEGRA30:
	case TEGRA114:
	case TEGRA124:
		if (IS_ENABLED(CONFIG_ARCH_TEGRA_3x_SOC) ||
		    IS_ENABLED(CONFIG_ARCH_TEGRA_114_SOC) ||
		    IS_ENABLED(CONFIG_ARCH_TEGRA_124_SOC))
			tegra30_sleep_core_init();
		break;
	default:
		break;
	}

	if (!tegra_sleep_core_finish)
		return false;

	return true;
}

static void tegra_suspend_enter_lp1(void)
{
	/* copy the reset vector & SDRAM shutdown code into IRAM */
	memcpy(iram_save_addr, IO_ADDRESS(TEGRA_IRAM_LPx_RESUME_AREA),
		iram_save_size);
	memcpy(IO_ADDRESS(TEGRA_IRAM_LPx_RESUME_AREA),
		tegra_lp1_iram.start_addr, iram_save_size);

	*((u32 *)tegra_cpu_lp1_mask) = 1;
}

static void tegra_suspend_exit_lp1(void)
{
	/* restore IRAM */
	memcpy(IO_ADDRESS(TEGRA_IRAM_LPx_RESUME_AREA), iram_save_addr,
		iram_save_size);

	*(u32 *)tegra_cpu_lp1_mask = 0;
}

/*
 * LP0 on the Mi Pad (tegra_pm.lp0=1, see tegra_pmc_lp0_prepare()): entered like LP1 through the
 * TLK secure monitor, with its LP0 power_state. The SoC's core power domain is off until the
 * wake, so IRAM (reset handler, LP1/LP0 code, VDE) and the clock controller are saved here and
 * restored before anything else runs; the PMC side, the EMC and the SMMU are handled by their
 * drivers (tegra_pmc_lp0_entered()).
 */
static void *tegra_lp0_iram;

/*
 * tegra_pm.lp0_debug (Mi Pad LP0 bring-up): bit 0 enters with TLK's LP1 power_state instead of the
 * LP0 one, bit 1 clears the PMC LP0 side effect right before the secure monitor call
 */
#define TEGRA_LP0_DEBUG_LP1_STATE	BIT(0)
#define TEGRA_LP0_DEBUG_NO_SIDE_EFFECT	BIT(1)
/*
 * bit 2: TLK's LP1 power_state with tegra_resume as the non-secure entry. TLK's LP0 branch does not
 * fill its TZRAM save block (0x7c011000: return address, 0x7c011010: stack), which its warm entry
 * (PMC 0x338, where the warm boot code starts the CPU) reads; its LP1 branch does, from this entry.
 */
#define TEGRA_LP0_DEBUG_LP1_STATE_RESUME	BIT(2)
static unsigned int tegra_lp0_debug;
static u32 __iomem *tegra_lp0_trace;

void tegra_lp0_trace_step(unsigned int step)
{
	if (!tegra_lp0_trace)
		return;

	writel(step, tegra_lp0_trace + 1);
	writel(readl(IO_ADDRESS(TEGRA_TMRUS_BASE)), tegra_lp0_trace + 16 + step);
	wmb();
}

/* watchdog 0 on timer 5, as tegra_wdt programs it: resets the SoC after @seconds */
static void tegra_lp0_wdt_arm(unsigned int seconds)
{
	void __iomem *tmr = IO_ADDRESS(TEGRA_TMR1_BASE);

	writel(BIT(31) | BIT(30) | 250000, tmr + 0x88);
	writel(5 | (seconds << 4) | BIT(15), tmr + 0x100);
	writel(1, tmr + 0x108);
}

static void tegra_lp0_trace_arm(void)
{
	unsigned int i;

	if (!tegra_lp0_trace)
		return;

	for (i = 1; i < 16 + 0x48; i++)
		writel(0, tegra_lp0_trace + i);
	for (i = TEGRA_LP0_TRACE_DEV / 4; i < (TEGRA_LP0_TRACE_DEV + 0x88) / 4; i++)
		writel(0, tegra_lp0_trace + i);
	writel(TEGRA_LP0_TRACE_MAGIC, tegra_lp0_trace);
	wmb();
}

/* after the whole system resumed: stop the resume watchdog unless tegra_wdt took it over */
static void tegra_lp0_dpm_probe(void *data, struct device *dev, const char *pm_ops, int event);

static u32 tegra_lp0_cop_start, tegra_lp0_cop_end, tegra_lp0_cop_wait_us;

static int tegra_lp0_pm_notify(struct notifier_block *nb, unsigned long event, void *data)
{
	static bool dpm_probe_registered;

	if (event == PM_SUSPEND_PREPARE && !dpm_probe_registered)
		dpm_probe_registered = !register_trace_device_pm_callback_start(tegra_lp0_dpm_probe,
										   NULL);
	void __iomem *tmr = IO_ADDRESS(TEGRA_TMR1_BASE);
	u32 cfg;

	if (event != PM_POST_SUSPEND || !tegra_lp0_trace ||
	    readl(tegra_lp0_trace) != TEGRA_LP0_TRACE_MAGIC)
		return NOTIFY_OK;

	tegra_lp0_trace_step(0x40);
	pr_info("LP0: AVP HALT_COP_EVENTS %#x -> %#x (waited %u us)\n",
		tegra_lp0_cop_start, tegra_lp0_cop_end, tegra_lp0_cop_wait_us);

	cfg = readl(tmr + 0x100);
	if ((((cfg >> 4) & 0xff) == TEGRA_LP0_WDT_SECONDS ||
	     ((cfg >> 4) & 0xff) == TEGRA_LP0_WDT_ENTRY_SECONDS) && (cfg & 0xf) == 5) {
		writel(0xc45a, tmr + 0x10c);
		writel(2, tmr + 0x108);
		writel(0, tmr + 0x88);
	}

	writel(0, tegra_lp0_trace);
	pr_info("LP0: trace complete, resume watchdog %s\n",
		(cfg & 0xf) == 5 && (((cfg >> 4) & 0xff) == TEGRA_LP0_WDT_SECONDS ||
				     ((cfg >> 4) & 0xff) == TEGRA_LP0_WDT_ENTRY_SECONDS) ?
		"stopped" : "left to tegra_wdt");

	return NOTIFY_OK;
}

static struct notifier_block tegra_lp0_pm_nb = {
	.notifier_call = tegra_lp0_pm_notify,
};

/*
 * Device PM callbacks during an LP0 transition: the last device, its PM op and the PM event go to the
 * trace page (0x400 name, 0x440 op, 0x480 event, 0x484 count), so a hang in device resume names the
 * device on the next boot.
 */
static void tegra_lp0_dpm_probe(void *data, struct device *dev, const char *pm_ops, int event)
{
	void __iomem *t = (void __iomem *)tegra_lp0_trace;
	char buf[64] = { };

	if (!t || readl(t) != TEGRA_LP0_TRACE_MAGIC)
		return;
	strscpy(buf, dev_name(dev), sizeof(buf));
	memcpy_toio(t + TEGRA_LP0_TRACE_DEV, buf, sizeof(buf));
	memset(buf, 0, sizeof(buf));
	strscpy(buf, pm_ops ?: "none", sizeof(buf));
	memcpy_toio(t + TEGRA_LP0_TRACE_DEV + 0x40, buf, sizeof(buf));
	writel(event, t + TEGRA_LP0_TRACE_DEV + 0x80);
	writel(readl(t + TEGRA_LP0_TRACE_DEV + 0x84) + 1, t + TEGRA_LP0_TRACE_DEV + 0x84);
	wmb();
}

/* an LP0 transition of the previous boot that never completed */
static void tegra_lp0_trace_report(void)
{
	unsigned int i;
	u32 v;

	if (readl(tegra_lp0_trace) != TEGRA_LP0_TRACE_MAGIC)
		return;

	pr_warn("LP0: previous boot stopped in LP0 at step %#x (0x01 armed, 0x02 secure monitor call, 0x10 tegra_resume, 0x20 back in the kernel, 0x21 IRAM, 0x22 clocks, 0x23 PMC, 0x24 CPU complex, 0x25 GIC/CPU PM, 0x40 all resumed)\n",
		readl(tegra_lp0_trace + 1));
	pr_warn("LP0:   detail word %#x (IRAM offset reached while saving)\n", readl(tegra_lp0_trace + 3));
	pr_warn("LP0:   lp0_debug %#x, warm boot code markers %#x (entry) %#x (end, watchdog armed)\n", readl(tegra_lp0_trace + 2),
		readl(tegra_lp0_trace + 4), readl(tegra_lp0_trace + 5));
	pr_warn("LP0:   at entry: wake mask %#x %#x level %#x %#x status %#x %#x, PMC_CNTRL %#x, SCRATCH1 %#x\n",
		readl(tegra_lp0_trace + 8), readl(tegra_lp0_trace + 11), readl(tegra_lp0_trace + 9),
		readl(tegra_lp0_trace + 12), readl(tegra_lp0_trace + 10), readl(tegra_lp0_trace + 13),
		readl(tegra_lp0_trace + 14), readl(tegra_lp0_trace + 15));
	for (i = 0; i < 0x48; i++) {
		v = readl(tegra_lp0_trace + 16 + i);
		if (v)
			pr_warn("LP0:   step %#04x at %u us\n", i, v);
	}
	{
		char name[64], ops[64];

		memcpy_fromio(name, (void __iomem *)tegra_lp0_trace + TEGRA_LP0_TRACE_DEV, sizeof(name));
		memcpy_fromio(ops, (void __iomem *)tegra_lp0_trace + TEGRA_LP0_TRACE_DEV + 0x40, sizeof(ops));
		name[63] = ops[63] = 0;
		pr_warn("LP0:   last device PM callback: %s %s event %#x (callback #%u)\n", name, ops,
			readl(tegra_lp0_trace + (TEGRA_LP0_TRACE_DEV + 0x80) / 4),
			readl(tegra_lp0_trace + (TEGRA_LP0_TRACE_DEV + 0x84) / 4));
	}
	writel(0, tegra_lp0_trace);
}

static int tegra_sleep_core_lp0(unsigned long v2p)
{
	int err;

	tegra_lp0_trace_step(0x02);
	if (tegra_lp0_trace) {
		static const u16 regs[] = { 0x0c, 0x10, 0x14, 0x160, 0x164, 0x168, 0x00, 0x54 };
		void __iomem *pmc = IO_ADDRESS(TEGRA_PMC_BASE);
		unsigned int i;

		/* wake mask/level/status, PMC_CNTRL, SCRATCH1 as the SoC goes down */
		for (i = 0; i < ARRAY_SIZE(regs); i++)
			writel(readl(pmc + regs[i]), tegra_lp0_trace + 8 + i);
	}
	tegra_lp0_wdt_arm(TEGRA_LP0_WDT_ENTRY_SECONDS);
	if (tegra_lp0_debug & TEGRA_LP0_DEBUG_NO_SIDE_EFFECT) {
		/* debug: the core stays on, so a hang in TLK's LP0 path ends in the watchdog */
		void __iomem *pmc = IO_ADDRESS(TEGRA_PMC_BASE);

		writel(readl(pmc) & ~BIT(14), pmc);
		readl(pmc);
		udelay(130);
	}
	if (tegra_lp0_trace)
		writel(tegra_lp0_debug, tegra_lp0_trace + 2);
	if (tegra_lp0_debug & TEGRA_LP0_DEBUG_LP1_STATE_RESUME)
		err = tegra30_sleep_core_tlk(__pa_symbol(tegra_resume), TEGRA_TLK_PSCI_LP1);
	else if (tegra_lp0_debug & TEGRA_LP0_DEBUG_LP1_STATE)
		/* debug: TLK's LP1 path with the PMC set up for LP0 (WB0 starts the CPU) */
		err = tegra30_sleep_core_tlk(tegra_tlk_lp1_resume, TEGRA_TLK_PSCI_LP1);
	else
		err = tegra30_sleep_core_tlk(__pa_symbol(tegra_resume), TEGRA_TLK_PSCI_LP0);

	pr_err("TLK refused LP0: %d\n", err);
	return err ?: -EIO;
}

static bool tegra_lp0_possible(void)
{
	return tegra_tlk_lp1_resume && tegra_lp0_iram && tegra_cpu_car_ops->lp0_suspend &&
	       tegra_cpu_car_ops->lp0_resume && tegra_pmc_lp0_armed();
}

static void tegra_suspend_enter_lp0(void)
{
	tegra_lp0_trace_arm();
	tegra_lp0_trace_step(0x01);
	tegra_cpu_car_ops->lp0_suspend();
	tegra_lp0_trace_step(0x03);

	/*
	 * all of IRAM, then the SDRAM self-refresh code that TLK enters into the LPx area; the IRAM
	 * copy goes in 4 KiB pieces with the offset in trace word 3, to find a stalling address
	 */
	{
		unsigned int off;

		for (off = 0; off < TEGRA_IRAM_SIZE; off += SZ_4K) {
			if (tegra_lp0_trace)
				writel(off, tegra_lp0_trace + 3);
			memcpy_fromio(tegra_lp0_iram + off, IO_ADDRESS(TEGRA_IRAM_BASE) + off, SZ_4K);
		}
		if (tegra_lp0_trace)
			writel(off, tegra_lp0_trace + 3);
	}
	tegra_lp0_trace_step(0x05);
	memcpy_toio(IO_ADDRESS(TEGRA_IRAM_LPx_RESUME_AREA), tegra_lp1_iram.start_addr,
		    iram_save_size);
	tegra_lp0_trace_step(0x06);

	tegra_pmc_lp0_prepare(__pa_symbol(tegra_resume));
	tegra_lp0_trace_step(0x0f);
}

static void tegra_lp0_wait_avp_halt(void)
{
	void __iomem *cop = IO_ADDRESS(TEGRA_FLOW_CTRL_BASE) + 0x4;
	unsigned int us;
	u32 val;

	val = readl_relaxed(cop);
	tegra_lp0_cop_start = val;
	for (us = 0; us < 10000; us += 10) {
		if ((val & GENMASK(31, 29)) == FLOW_CTRL_WAITEVENT)
			break;
		udelay(10);
		val = readl_relaxed(cop);
	}
	tegra_lp0_cop_end = val;
	tegra_lp0_cop_wait_us = us;
}

static void tegra_suspend_exit_lp0(int err)
{
	bool entered = !err;
	bool emc_ok = true;

	tegra_lp0_trace_step(entered ? 0x20 : 0x2f);
	/* the arch timer counter back on the oscillator before anything uses udelay() */
	tegra_pmc_lp0_tsc_restore();
	/* TRM 15.2.2: WB0 runs on the AVP; wait until it halts before rewriting IRAM/CAR */
	if (entered)
		tegra_lp0_wait_avp_halt();
	memcpy_toio(IO_ADDRESS(TEGRA_IRAM_BASE), tegra_lp0_iram, TEGRA_IRAM_SIZE);
	tegra_lp0_trace_step(0x21);

	if (entered)
		emc_ok = tegra_cpu_car_ops->lp0_resume();
	tegra_lp0_trace_step(0x22);

	tegra_pmc_lp0_finish(entered);
	tegra_pmc_lp0_set_result(entered, emc_ok);
	tegra_lp0_trace_step(0x23);
}

static const char *lp_state[TEGRA_MAX_SUSPEND_MODE] = {
	[TEGRA_SUSPEND_NONE] = "none",
	[TEGRA_SUSPEND_LP2] = "LP2",
	[TEGRA_SUSPEND_LP1] = "LP1",
	[TEGRA_SUSPEND_LP0] = "LP0",
};

static int tegra_suspend_enter(suspend_state_t state)
{
	enum tegra_suspend_mode mode = tegra_pmc_get_suspend_mode();
	int (*sleep_func)(unsigned long v2p) = tegra_sleep_func;
	int err;

	if (WARN_ON(mode < TEGRA_SUSPEND_NONE ||
		    mode >= TEGRA_MAX_SUSPEND_MODE))
		return -EINVAL;

	tegra_pmc_lp0_set_result(false, true);

	if (mode == TEGRA_SUSPEND_LP1 && tegra_lp0_possible()) {
		mode = TEGRA_SUSPEND_LP0;
		sleep_func = tegra_sleep_core_lp0;
	}

	/*
	 * LP0 powers off the core domain, which on Tegra124 includes the GIC (0x50041000, outside the CPU
	 * complex): save and restore it (and the other CPU PM users: arch timer, VFP) as the LP2 idle
	 * path does, or no interrupt is delivered after the warm boot. LP1 keeps it powered.
	 */
	if (mode == TEGRA_SUSPEND_LP0) {
		err = cpu_pm_enter();
		if (!err) {
			err = cpu_cluster_pm_enter();
			if (err)
				cpu_pm_exit();
		}
		if (err) {
			pr_warn("LP0: CPU PM notifier refused (%d), suspending in LP1\n", err);
			mode = TEGRA_SUSPEND_LP1;
			sleep_func = tegra_sleep_func;
		}
	}

	pr_info("Entering suspend state %s\n", lp_state[mode]);

	tegra_pm_set(mode);

	local_fiq_disable();

	suspend_cpu_complex();
	switch (mode) {
	case TEGRA_SUSPEND_LP0:
		tegra_suspend_enter_lp0();
		break;
	case TEGRA_SUSPEND_LP1:
		tegra_suspend_enter_lp1();
		break;
	case TEGRA_SUSPEND_LP2:
		tegra_pm_set_cpu_in_lp2();
		break;
	default:
		break;
	}

	err = cpu_suspend(PHYS_OFFSET - PAGE_OFFSET, sleep_func);

	/* clocks and IRAM first: nothing else works without them after LP0 */
	if (mode == TEGRA_SUSPEND_LP0)
		tegra_suspend_exit_lp0(err);

	/*
	 * Resume L2 cache if it wasn't re-enabled early during resume,
	 * which is the case for Tegra30 that has to re-enable the cache
	 * via firmware call. In other cases cache is already enabled and
	 * hence re-enabling is a no-op.
	 */
	outer_resume();

	switch (mode) {
	case TEGRA_SUSPEND_LP1:
		tegra_suspend_exit_lp1();
		break;
	case TEGRA_SUSPEND_LP2:
		tegra_pm_clear_cpu_in_lp2();
		break;
	default:
		break;
	}
	restore_cpu_complex();

	if (mode == TEGRA_SUSPEND_LP0) {
		tegra_lp0_trace_step(0x24);
		cpu_cluster_pm_exit();
		cpu_pm_exit();
		tegra_lp0_trace_step(0x25);
	}

	local_fiq_enable();

	call_firmware_op(prepare_idle, TF_PM_MODE_NONE);

	return 0;
}

static const struct platform_suspend_ops tegra_suspend_ops = {
	.valid		= suspend_valid_only_mem,
	.enter		= tegra_suspend_enter,
};

void tegra_pm_init_suspend(void)
{
	enum tegra_suspend_mode mode = tegra_pmc_get_suspend_mode();

	if (mode == TEGRA_SUSPEND_NONE)
		return;

	tegra_tear_down_cpu_init();

	if (mode >= TEGRA_SUSPEND_LP1) {
		if (!tegra_lp1_iram_hook() || !tegra_sleep_core_init()) {
			pr_err("%s: unable to allocate memory for SDRAM"
			       "self-refresh -- LP0/LP1 unavailable\n",
			       __func__);
			tegra_pmc_set_suspend_mode(TEGRA_SUSPEND_LP2);
			mode = TEGRA_SUSPEND_LP2;
		}
	}

	/* set up sleep function for cpu_suspend */
	switch (mode) {
	case TEGRA_SUSPEND_LP1:
		tegra_sleep_func = tegra_sleep_core;
		break;
	case TEGRA_SUSPEND_LP2:
		tegra_sleep_func = tegra_sleep_cpu;
		break;
	default:
		break;
	}

	/* Mi Pad: LP0 through TLK on request (tegra_pm.lp0), LP1 otherwise */
	if (mode == TEGRA_SUSPEND_LP1 && tegra_tlk_lp1_resume) {
		tegra_lp0_iram = vmalloc(TEGRA_IRAM_SIZE);
		if (!tegra_lp0_iram)
			pr_warn("LP0: no memory for the IRAM copy, LP0 unavailable\n");

		tegra_lp0_trace = ioremap(TEGRA_LP0_TRACE_PHYS, PAGE_SIZE);
		if (tegra_lp0_trace) {
			tegra_lp0_trace_report();
			register_pm_notifier(&tegra_lp0_pm_nb);
		}
	}

	suspend_set_ops(&tegra_suspend_ops);
}

int tegra_pm_park_secondary_cpu(unsigned long cpu)
{
	if (cpu > 0) {
		tegra_disable_clean_inv_dcache(TEGRA_FLUSH_CACHE_LOUIS);

		if (tegra_get_chip_id() == TEGRA20)
			tegra20_hotplug_shutdown();
		else
			tegra30_hotplug_shutdown();
	}

	return -EINVAL;
}
#endif

#undef MODULE_PARAM_PREFIX
#define MODULE_PARAM_PREFIX "tegra_pm."
module_param_named(lp0_debug, tegra_lp0_debug, uint, 0644);
MODULE_PARM_DESC(lp0_debug, "Mi Pad LP0 debug: bit 0 TLK LP1 power_state, bit 1 no PMC LP0 side effect");
