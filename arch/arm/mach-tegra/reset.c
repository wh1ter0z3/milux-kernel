// SPDX-License-Identifier: GPL-2.0-only
/*
 * arch/arm/mach-tegra/reset.c
 *
 * Copyright (C) 2011,2012 NVIDIA Corporation.
 */

#include <linux/arm-smccc.h>
#include <linux/bitops.h>
#include <linux/of.h>
#include <linux/cpumask.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/psci.h>

#include <linux/firmware/trusted_foundations.h>

#include <soc/tegra/fuse.h>

#include <asm/cacheflush.h>
#include <asm/firmware.h>
#include <asm/psci.h>
#include <asm/smp.h>
#include <asm/hardware/cache-l2x0.h>

#include "common.h"
#include "iomap.h"
#include "irammap.h"
#include "reset.h"
#include "sleep.h"

#define TEGRA_IRAM_RESET_BASE (TEGRA_IRAM_BASE + \
				TEGRA_IRAM_RESET_HANDLER_OFFSET)

static bool is_enabled;

/* IRAM address TLK resumes LP1 at (the reset handler); 0 unless LP1 goes through TLK */
u32 tegra_tlk_lp1_resume;

static void __init tegra_cpu_reset_handler_set(const u32 reset_address)
{
	void __iomem *evp_cpu_reset =
		IO_ADDRESS(TEGRA_EXCEPTION_VECTORS_BASE + 0x100);
	void __iomem *sb_ctrl = IO_ADDRESS(TEGRA_SB_BASE);
	u32 reg;

	/*
	 * NOTE: This must be the one and only write to the EVP CPU reset
	 *       vector in the entire system.
	 */
	writel(reset_address, evp_cpu_reset);
	wmb();
	reg = readl(evp_cpu_reset);

	/*
	 * Prevent further modifications to the physical reset vector.
	 *  NOTE: Has no effect on chips prior to Tegra30.
	 */
	reg = readl(sb_ctrl);
	reg |= 2;
	writel(reg, sb_ctrl);
	wmb();
}

static void __init tegra_cpu_reset_handler_enable(void)
{
	void __iomem *iram_base = IO_ADDRESS(TEGRA_IRAM_RESET_BASE);
	const u32 reset_address = TEGRA_IRAM_RESET_BASE +
						tegra_cpu_reset_handler_offset;
	int err;

	BUG_ON(is_enabled);
	BUG_ON(tegra_cpu_reset_handler_size > TEGRA_IRAM_RESET_HANDLER_SIZE);

	memcpy_toio(iram_base, (void *)__tegra_cpu_reset_handler_start,
			tegra_cpu_reset_handler_size);

	/*
	 * Xiaomi Mi Pad (mocha): NVIDIA's TLK locks EVP_CPU_RESET_VECTOR before Linux runs. Like the vendor
	 * kernel (and mocha-moze), hand it the reset handler through TLK's SIP call, then the usual PMC/flow
	 * controller SMP path works. Opt-in from the DT; a refusal leaves us on one CPU instead of BUG().
	 */
	if (of_property_read_bool(of_root, "nvidia,mocha-secure-reset-vector")) {
		u32 lp1_vector = reset_address;
		struct arm_smccc_res res;

		arm_smccc_smc(0x82000001, reset_address, 0, 0, 0, 0, 0, 0, &res);
		err = (s32)res.a0;
		pr_info("mocha: TLK reset vector %#x -> %d\n", reset_address, err);
		if (err) {
			/* newer TLK: no SIP call, the cores start and idle through standard PSCI 0.2 */
			if (!psci_smp_available()) {
				pr_err("mocha: TLK refused the reset vector and has no PSCI, secondary CPUs stay off\n");
				return;
			}
			/*
			 * Its CPU_SUSPEND only powers a core down (C7, power_state 0x10005) once the kernel has
			 * registered the IRAM entry points of its LP1 and LP0 code (SIP 0x82000013, which the
			 * vendor kernel issues in tegra_init_suspend()); until then it returns at once.
			 * x1 is entered for LP1 with the memory clock stopped in idle (0x00010003, unused
			 * here: the IRAM reset handler stands in), x2 for LP1 (0x01010002) and LP0: TLK jumps
			 * there non-secure with the MMU off, so it is the IRAM copy of tegra30_tear_down_core
			 * that pm.c puts in place for LP1 (tegra30_sleep_core_tlk()).
			 */
			if (IS_ENABLED(CONFIG_PM_SLEEP))
				lp1_vector = TEGRA_IRAM_LPx_RESUME_AREA +
					     ((u32)tegra30_tear_down_core - (u32)&tegra30_iram_start);
			arm_smccc_smc(0x82000013, reset_address, lp1_vector, 0, 0, 0, 0, 0, &res);
			pr_info("mocha: TLK suspend vectors %#x %#x -> %#lx\n", reset_address, lp1_vector,
				res.a0);
			if (IS_ENABLED(CONFIG_PM_SLEEP))
				tegra_tlk_lp1_resume = reset_address;
			return;
		}
		/*
		 * 2015 TLK: the SIP call works and PSCI does not (whatever it answered to PSCI_VERSION), so
		 * keep the Tegra SMP and cpuidle paths.
		 */
		if (psci_smp_available()) {
			pr_info("mocha: TLK took the reset vector, not using PSCI\n");
			memset(&psci_ops, 0, sizeof(psci_ops));
			smp_set_ops(&tegra_smp_ops);
		}
	} else {
		err = call_firmware_op(set_cpu_boot_addr, 0, reset_address);
	}
	switch (err) {
	case -ENOSYS:
		tegra_cpu_reset_handler_set(reset_address);
		fallthrough;
	case 0:
		is_enabled = true;
		break;
	default:
		pr_crit("Cannot set CPU reset handler: %d\n", err);
		BUG();
	}
}

void __init tegra_cpu_reset_handler_init(void)
{
	__tegra_cpu_reset_handler_data[TEGRA_RESET_TF_PRESENT] =
		trusted_foundations_registered();

#ifdef CONFIG_SMP
	__tegra_cpu_reset_handler_data[TEGRA_RESET_MASK_PRESENT] =
		*((u32 *)cpu_possible_mask);
	__tegra_cpu_reset_handler_data[TEGRA_RESET_STARTUP_SECONDARY] =
		__pa_symbol((void *)secondary_startup);
#endif

#ifdef CONFIG_PM_SLEEP
	__tegra_cpu_reset_handler_data[TEGRA_RESET_STARTUP_LP1] =
		TEGRA_IRAM_LPx_RESUME_AREA;
	__tegra_cpu_reset_handler_data[TEGRA_RESET_STARTUP_LP2] =
		__pa_symbol((void *)tegra_resume);
#endif

	tegra_cpu_reset_handler_enable();
}
