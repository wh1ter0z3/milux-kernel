// SPDX-License-Identifier: GPL-2.0-only
/*
 * NVIDIA Tegra124 MSENC video encoder
 *
 * MSENC 3.1 is a falcon microcontroller fronting the H.264/VP8 encoder in
 * the MPE power partition. Its firmware (nvidia/tegra124/nvenc.bin in
 * linux-firmware) uses the same unsigned falcon image format and boot
 * sequence as the Tegra124 VIC.
 *
 * This driver currently brings the engine up and provides a self test:
 * it powers the partition, boots the firmware, sends one class method
 * through the falcon's MMIO method window and reports the falcon state.
 *
 * For bringing up encoding, debugfs (tegra-msenc/) offers a raw job path:
 * a DMA work area the test program fills and reads back ("mem", supports
 * read/write and mmap; base address in "iova"), a list of class methods
 * ("methods", one "method value" pair per line, both hex; a value
 * "m+OFFSET" is the work area address plus OFFSET in the 256-byte units
 * the buffer methods take), and "run", which sends the methods through
 * the method window, waits for the engine to go idle and leaves the
 * falcon state in "run". "reset" forces a hardware reset and firmware
 * reboot.
 *
 * The engine is only powered when the "enable" module parameter is set.
 */

#include <linux/clk.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/firmware.h>
#include <linux/highmem.h>
#include <linux/iommu.h>
#include <linux/iopoll.h>
#include <linux/miscdevice.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pci_ids.h>
#include <linux/platform_device.h>
#include <linux/pm_opp.h>
#include <linux/pm_runtime.h>
#include <linux/reset.h>
#include <linux/scatterlist.h>
#include <linux/slab.h>
#include <linux/seq_file.h>
#include <linux/sizes.h>
#include <linux/string.h>
#include <linux/sysfs.h>
#include <linux/uaccess.h>

#include "tegra-msenc-uapi.h"
#include <linux/vmalloc.h>

#include <soc/tegra/common.h>
#include <soc/tegra/pmc.h>

#define MSENC_FIRMWARE			"nvidia/tegra124/nvenc.bin"
#define MSENC_CLK_RATE_DEFAULT		300000000UL
#define MSENC_CLK_RATE_MIN		120000000UL
#define MSENC_CLK_RATE_NOM_MAX		348000000UL
#define MSENC_CLK_RATE_ABS_MAX		528000000UL
#define MSENC_AUTOSUSPEND_MS		500
#define MSENC_TIMEOUT_US		100000

/* falcon registers */
#define FALCON_UCLASS_METHOD_OFFSET	0x0040
#define FALCON_UCLASS_METHOD_DATA	0x0044
#define FALCON_IRQSCLR			0x1004
#define FALCON_IRQSTAT			0x1008
#define FALCON_IRQMSET			0x1010
#define FALCON_IRQDEST			0x101c
#define FALCON_MAILBOX0			0x1040
#define FALCON_MAILBOX1			0x1044
#define FALCON_ITFEN			0x1048
#define  FALCON_ITFEN_CTXEN		BIT(0)
#define  FALCON_ITFEN_MTHDEN		BIT(1)
#define FALCON_IDLESTATE		0x104c
#define FALCON_OS			0x1080
#define FALCON_CPUCTL			0x1100
#define  FALCON_CPUCTL_STARTCPU		BIT(1)
#define  FALCON_CPUCTL_HALTED		BIT(4)
#define FALCON_BOOTVEC			0x1104
#define FALCON_HWCFG			0x1108
#define  FALCON_HWCFG_IMEM_SIZE(x)	(((x) & 0x1ff) << 8)
#define  FALCON_HWCFG_DMEM_SIZE(x)	((((x) >> 9) & 0x1ff) << 8)
#define FALCON_DMACTL			0x110c
#define  FALCON_DMACTL_IMEM_SCRUBBING	BIT(1)
#define  FALCON_DMACTL_DMEM_SCRUBBING	BIT(2)
#define FALCON_DMATRFBASE		0x1110
#define FALCON_DMATRFMOFFS		0x1114
#define FALCON_DMATRFCMD		0x1118
#define  FALCON_DMATRFCMD_IDLE		BIT(1)
#define  FALCON_DMATRFCMD_IMEM		BIT(4)
#define  FALCON_DMATRFCMD_SIZE_256B	(6 << 8)
#define FALCON_DMATRFFBOFFS		0x111c

/* interrupt bits, common to IRQSTAT, IRQSCLR, IRQMSET and IRQDEST */
#define FALCON_IRQ_WDTMR		BIT(1)
#define FALCON_IRQ_HALT			BIT(4)
#define FALCON_IRQ_EXTERR		BIT(5)
#define FALCON_IRQ_SWGEN0		BIT(6)
#define FALCON_IRQ_SWGEN1		BIT(7)
#define FALCON_IRQ_EXT(x)		(((x) & 0xff) << 8)
#define FALCON_IRQ_ERRORS		(FALCON_IRQ_WDTMR | FALCON_IRQ_HALT | \
					 FALCON_IRQ_EXTERR)

/* NVENC class (0x21 on host1x) methods */
#define NVENC_SET_APPLICATION_ID	0x200
#define  NVENC_APPLICATION_ID_H264	1

/* debugfs job path */
#define MSENC_JOB_MAX_METHODS		64
#define MSENC_JOB_TIMEOUT_US		2000000
#define MSENC_WORK_SIZE_MAX		SZ_128M

/* Fixed 16 MiB-aligned IOVAs inside our dedicated SMMU paging domain */
#define MSENC_FW_IOVA			0x10000000UL
#define MSENC_WORK_IOVA			0x20000000UL

static unsigned int msenc_work_size = SZ_4M;
module_param_named(work_size, msenc_work_size, uint, 0444);
MODULE_PARM_DESC(work_size, "Size of the debugfs DMA work area (bytes)");

static bool msenc_enable;
module_param_named(enable, msenc_enable, bool, 0644);
MODULE_PARM_DESC(enable, "Allow powering up the engine (default: off)");

static unsigned long msenc_clk_rate = MSENC_CLK_RATE_DEFAULT;
module_param_named(clk_rate, msenc_clk_rate, ulong, 0644);
MODULE_PARM_DESC(clk_rate, "Target MSENC clock rate in Hz (default: 300000000)");

static bool msenc_allow_oc;
module_param_named(allow_oc, msenc_allow_oc, bool, 0644);
MODULE_PARM_DESC(allow_oc, "Allow clk_rate > 348 MHz when no OPP table is present");

static unsigned int msenc_irqdest = FALCON_IRQ_EXT(0xff) | FALCON_IRQ_SWGEN1 |
				    FALCON_IRQ_SWGEN0 | FALCON_IRQ_EXTERR |
				    FALCON_IRQ_HALT;
module_param_named(irqdest, msenc_irqdest, uint, 0644);
MODULE_PARM_DESC(irqdest, "FALCON_IRQDEST value (default: 0xfff0, host gets EXT)");

static unsigned int msenc_irqmset = FALCON_IRQ_EXT(0xff) | FALCON_IRQ_SWGEN1 |
				    FALCON_IRQ_SWGEN0 | FALCON_IRQ_EXTERR |
				    FALCON_IRQ_HALT | FALCON_IRQ_WDTMR;
module_param_named(irqmset, msenc_irqmset, uint, 0644);

/*
 * THI INCR_SYNCPT (offset 0x000) armed before the methods, as stock's job
 * does (0x114: increment syncpoint 20 on OP_DONE). 0 = off. Test value
 * 0x11f: OP_DONE on syncpoint 31.
 */
static unsigned int msenc_thi_incr;
module_param_named(thi_incr, msenc_thi_incr, uint, 0644);
MODULE_PARM_DESC(irqmset, "FALCON_IRQMSET value");

struct msenc_fw_bin_header {
	__le32 magic;
	__le32 version;
	__le32 size;
	__le32 os_header_offset;
	__le32 os_data_offset;
	__le32 os_size;
};

struct msenc_fw_os_header {
	__le32 code_offset;
	__le32 code_size;
	__le32 data_offset;
	__le32 data_size;
	__le32 num_apps;
};

struct msenc_fw_segment {
	u32 offset;
	u32 size;
};

struct tegra_msenc {
	struct device *dev;
	void __iomem *regs;
	struct clk *clk;
	struct reset_control *rst;
	struct reset_control *rst_mc;
	struct tegra_pmc *pmc;
	struct iommu_group *iommu_group;
	struct iommu_domain *iommu_domain;
	bool has_opp;
	unsigned long cur_rate;

	/* serialises self tests, firmware load, reset and jobs */
	struct mutex lock;

	/* firmware image, copied for the falcon's DMA engine */
	void *fw_virt;
	dma_addr_t fw_phys;
	dma_addr_t fw_iova;
	size_t fw_size;
	bool fw_iommu_mapped;
	u32 fw_bin_data;
	struct msenc_fw_segment fw_code;
	struct msenc_fw_segment fw_data;

	char result[256];

	/* debugfs job path, under the lock */
	struct dentry *debugfs;
	struct page **work_pages;
	unsigned long work_nr_pages;
	struct sg_table work_sgt;
	bool work_is_sg;
	void *work_virt;	/* coherent fallback only */
	dma_addr_t work_iova;
	size_t work_size;
	unsigned int num_methods;
	u32 method[MSENC_JOB_MAX_METHODS];
	u32 value[MSENC_JOB_MAX_METHODS];
	u32 value_offset[MSENC_JOB_MAX_METHODS];	/* ~0: literal */
	char job_result[512];
	s64 last_hw_us;
	const struct tegra_msenc_job *cur_job;
	struct miscdevice misc;
	atomic_t misc_open;
	bool needs_reset;
};

static u32 msenc_readl(struct tegra_msenc *msenc, unsigned int offset)
{
	return readl(msenc->regs + offset);
}

static void msenc_writel(struct tegra_msenc *msenc, u32 value,
			 unsigned int offset)
{
	writel(value, msenc->regs + offset);
}

static int msenc_wait_idle(struct tegra_msenc *msenc)
{
	u32 value;

	return readl_poll_timeout(msenc->regs + FALCON_IDLESTATE, value,
				  value == 0, 10, MSENC_TIMEOUT_US);
}

static unsigned long msenc_target_rate(struct tegra_msenc *msenc)
{
	unsigned long rate = clamp(msenc_clk_rate, MSENC_CLK_RATE_MIN,
				   MSENC_CLK_RATE_ABS_MAX);

	if (!msenc->has_opp && !msenc_allow_oc && rate > MSENC_CLK_RATE_NOM_MAX)
		rate = MSENC_CLK_RATE_NOM_MAX;

	return rate;
}

static int msenc_apply_rate(struct tegra_msenc *msenc)
{
	unsigned long rate = msenc_target_rate(msenc);
	struct clk *parent = clk_get_parent(msenc->clk);
	bool scaling_up = rate > msenc->cur_rate;
	int err;

	/*
	 * When scaling up with an OPP table (pd_core), vote voltage before
	 * raising pll_c3; when scaling down, lower pll_c3 before dropping
	 * voltage. tegra_clk_msenc lacks CLK_SET_RATE_PARENT, and pll_c3 has
	 * no other consumers on Tegra124.
	 */
	if (msenc->has_opp && scaling_up) {
		err = dev_pm_opp_set_rate(msenc->dev, rate);
		if (err < 0)
			goto out_err;
	}

	if (parent) {
		err = clk_set_rate(parent, rate);
		if (err < 0)
			dev_warn(msenc->dev,
				 "parent clk_set_rate(%lu) failed: %d\n",
				 rate, err);
	}

	if (msenc->has_opp && !scaling_up)
		err = dev_pm_opp_set_rate(msenc->dev, rate);
	else
		err = clk_set_rate(msenc->clk, rate);

out_err:
	if (err < 0) {
		dev_err(msenc->dev, "failed to set rate %lu Hz: %d\n", rate, err);
		return err;
	}

	msenc->cur_rate = clk_get_rate(msenc->clk);
	return 0;
}

static bool msenc_fw_range_ok(size_t fw_size, u32 base,
			      const struct msenc_fw_segment *seg)
{
	u64 start = (u64)base + seg->offset;

	/* the DMA engine moves 256-byte blocks from 256-byte aligned offsets */
	return IS_ALIGNED(start, 256) && seg->size > 0 &&
	       start + seg->size <= fw_size;
}

static int msenc_load_firmware(struct tegra_msenc *msenc)
{
	const struct msenc_fw_bin_header *bin;
	const struct msenc_fw_os_header *os;
	const struct firmware *fw;
	size_t os_offset, i;
	__le32 *src;
	u32 *dst;
	int err;

	if (msenc->fw_virt)
		return 0;

	err = request_firmware(&fw, MSENC_FIRMWARE, msenc->dev);
	if (err < 0) {
		dev_err(msenc->dev, "failed to load %s: %d\n", MSENC_FIRMWARE,
			err);
		return err;
	}

	err = -EINVAL;

	if (fw->size < sizeof(*bin) || !IS_ALIGNED(fw->size, 4))
		goto invalid;

	bin = (const void *)fw->data;
	if (le32_to_cpu(bin->magic) != PCI_VENDOR_ID_NVIDIA ||
	    le32_to_cpu(bin->version) != 1)
		goto invalid;

	os_offset = le32_to_cpu(bin->os_header_offset);
	if (os_offset > fw->size - sizeof(*os))
		goto invalid;

	os = (const void *)fw->data + os_offset;

	msenc->fw_bin_data = le32_to_cpu(bin->os_data_offset);
	msenc->fw_code.offset = le32_to_cpu(os->code_offset);
	msenc->fw_code.size = le32_to_cpu(os->code_size);
	msenc->fw_data.offset = le32_to_cpu(os->data_offset);
	msenc->fw_data.size = le32_to_cpu(os->data_size);

	if (!msenc_fw_range_ok(fw->size, msenc->fw_bin_data, &msenc->fw_code) ||
	    !msenc_fw_range_ok(fw->size, msenc->fw_bin_data, &msenc->fw_data))
		goto invalid;

	/* whole 256-byte blocks are read past the end of each segment */
	msenc->fw_size = PAGE_ALIGN(ALIGN(fw->size, 256));
	msenc->fw_virt = dma_alloc_coherent(msenc->dev, msenc->fw_size,
					    &msenc->fw_phys, GFP_KERNEL);
	if (!msenc->fw_virt) {
		err = -ENOMEM;
		goto release;
	}

	if (msenc->iommu_domain) {
		err = iommu_map(msenc->iommu_domain, MSENC_FW_IOVA,
				msenc->fw_phys, msenc->fw_size,
				IOMMU_READ | IOMMU_WRITE, GFP_KERNEL);
		if (err < 0) {
			dma_free_coherent(msenc->dev, msenc->fw_size,
					  msenc->fw_virt, msenc->fw_phys);
			msenc->fw_virt = NULL;
			goto release;
		}
		msenc->fw_iova = MSENC_FW_IOVA;
		msenc->fw_iommu_mapped = true;
	} else {
		msenc->fw_iova = msenc->fw_phys;
	}

	/* the falcon reads the image as little-endian words */
	src = (__le32 *)fw->data;
	dst = msenc->fw_virt;
	for (i = 0; i < fw->size / 4; i++)
		dst[i] = le32_to_cpu(src[i]);

	dev_info(msenc->dev,
		 "firmware: %zu bytes, OS code %#x data %#x, %u apps\n",
		 fw->size, msenc->fw_code.size, msenc->fw_data.size,
		 le32_to_cpu(os->num_apps));

	err = 0;
	goto release;

invalid:
	dev_err(msenc->dev, "invalid firmware image %s\n", MSENC_FIRMWARE);
release:
	release_firmware(fw);
	return err;
}

static void msenc_free_firmware(struct tegra_msenc *msenc)
{
	if (!msenc->fw_virt)
		return;

	if (msenc->fw_iommu_mapped) {
		iommu_unmap(msenc->iommu_domain, msenc->fw_iova,
			    msenc->fw_size);
		msenc->fw_iommu_mapped = false;
	}

	dma_free_coherent(msenc->dev, msenc->fw_size, msenc->fw_virt,
			  msenc->fw_phys);
	msenc->fw_virt = NULL;
}

static int msenc_copy_segment(struct tegra_msenc *msenc,
			      const struct msenc_fw_segment *seg, bool imem)
{
	u32 cmd = FALCON_DMATRFCMD_SIZE_256B, offset, value;
	int err;

	if (imem)
		cmd |= FALCON_DMATRFCMD_IMEM;

	for (offset = 0; offset < seg->size; offset += 256) {
		msenc_writel(msenc, offset, FALCON_DMATRFMOFFS);
		msenc_writel(msenc, seg->offset + offset, FALCON_DMATRFFBOFFS);
		msenc_writel(msenc, cmd, FALCON_DMATRFCMD);

		err = readl_poll_timeout(msenc->regs + FALCON_DMATRFCMD, value,
					 value & FALCON_DMATRFCMD_IDLE, 10,
					 MSENC_TIMEOUT_US);
		if (err < 0)
			return err;
	}

	return 0;
}

/* the sequence of host1x falcon_boot(), with an IMEM/DMEM size check */
static int msenc_boot(struct tegra_msenc *msenc)
{
	u32 hwcfg, value;
	int err;

	err = readl_poll_timeout(msenc->regs + FALCON_DMACTL, value,
				 !(value & (FALCON_DMACTL_IMEM_SCRUBBING |
					    FALCON_DMACTL_DMEM_SCRUBBING)),
				 10, MSENC_TIMEOUT_US);
	if (err < 0) {
		dev_err(msenc->dev, "falcon memory scrubbing timed out\n");
		return err;
	}

	hwcfg = msenc_readl(msenc, FALCON_HWCFG);
	if (msenc->fw_code.size > FALCON_HWCFG_IMEM_SIZE(hwcfg) ||
	    msenc->fw_data.size > FALCON_HWCFG_DMEM_SIZE(hwcfg)) {
		dev_err(msenc->dev, "firmware does not fit, HWCFG %#x\n", hwcfg);
		return -EINVAL;
	}

	msenc_writel(msenc, 0, FALCON_DMACTL);
	msenc_writel(msenc, (msenc->fw_iova + msenc->fw_bin_data) >> 8,
		     FALCON_DMATRFBASE);

	err = msenc_copy_segment(msenc, &msenc->fw_data, false);
	if (!err)
		err = msenc_copy_segment(msenc, &msenc->fw_code, true);
	if (err < 0) {
		dev_err(msenc->dev, "firmware DMA timed out\n");
		return err;
	}

	msenc_writel(msenc, msenc_irqmset, FALCON_IRQMSET);
	msenc_writel(msenc, msenc_irqdest, FALCON_IRQDEST);
	msenc_writel(msenc, FALCON_ITFEN_MTHDEN | FALCON_ITFEN_CTXEN,
		     FALCON_ITFEN);

	msenc_writel(msenc, 0, FALCON_BOOTVEC);
	msenc_writel(msenc, FALCON_CPUCTL_STARTCPU, FALCON_CPUCTL);

	err = msenc_wait_idle(msenc);
	value = msenc_readl(msenc, FALCON_CPUCTL);
	if (err < 0 || (value & FALCON_CPUCTL_HALTED)) {
		dev_err(msenc->dev, "falcon boot failed: CPUCTL %#x IDLESTATE %#x\n",
			value, msenc_readl(msenc, FALCON_IDLESTATE));
		return err < 0 ? err : -EIO;
	}

	msenc->needs_reset = false;
	dev_info(msenc->dev, "falcon booted, HWCFG %#x OS %#x clk %lu Hz\n",
		 hwcfg, msenc_readl(msenc, FALCON_OS),
		 clk_get_rate(msenc->clk));

	return 0;
}

static int msenc_reset_and_reboot(struct tegra_msenc *msenc)
{
	int err;

	dev_info(msenc->dev, "resetting MSENC falcon\n");

	/* flush and block the memory client before asserting engine reset */
	if (msenc->rst_mc) {
		err = reset_control_assert(msenc->rst_mc);
		if (err < 0)
			return err;
	}
	err = reset_control_assert(msenc->rst);
	if (err < 0)
		goto deassert_mc;

	usleep_range(20, 40);

	err = reset_control_deassert(msenc->rst);
	if (err < 0)
		goto deassert_mc;

	usleep_range(20, 40);

deassert_mc:
	if (msenc->rst_mc)
		reset_control_deassert(msenc->rst_mc);
	if (err < 0)
		return err;

	usleep_range(20, 40);

	return msenc_boot(msenc);
}

static void msenc_power_off(struct tegra_msenc *msenc)
{
	/* flush and block the memory client before the partition goes */
	if (msenc->rst_mc)
		reset_control_assert(msenc->rst_mc);
	reset_control_assert(msenc->rst);
	usleep_range(10, 20);

	/*
	 * Always powergate MPE via PMC directly: if DT attaches pd_core for
	 * vdd_core voltage DVFS, dev->pm_domain is a voltage-only genpd and
	 * does not control the MPE power partition.
	 */
	tegra_pmc_powergate_power_off(msenc->pmc, TEGRA_POWERGATE_MPE);

	clk_disable_unprepare(msenc->clk);

	reset_control_release(msenc->rst);
	if (msenc->rst_mc)
		reset_control_release(msenc->rst_mc);
}

static int msenc_runtime_suspend(struct device *dev)
{
	struct tegra_msenc *msenc = dev_get_drvdata(dev);

	msenc_power_off(msenc);
	dev_dbg(dev, "powered off\n");

	return 0;
}

static int msenc_runtime_resume(struct device *dev)
{
	struct tegra_msenc *msenc = dev_get_drvdata(dev);
	int err;

	if (!msenc_enable || !msenc->fw_virt)
		return -EPERM;

	if (msenc->rst_mc) {
		err = reset_control_acquire(msenc->rst_mc);
		if (err < 0)
			return err;
	}

	err = reset_control_acquire(msenc->rst);
	if (err < 0)
		goto release_mc;

	if (msenc->rst_mc) {
		err = reset_control_assert(msenc->rst_mc);
		if (err < 0)
			goto release;
	}

	err = msenc_apply_rate(msenc);
	if (err < 0)
		goto release;

	/*
	 * Always power-up MPE via PMC (pd_core, if attached, only manages
	 * vdd_core voltage). Returns with clock enabled and reset deasserted.
	 */
	err = tegra_pmc_powergate_sequence_power_up(msenc->pmc,
						    TEGRA_POWERGATE_MPE,
						    msenc->clk,
						    msenc->rst);
	if (err < 0)
		goto release;

	if (msenc->rst_mc) {
		err = reset_control_deassert(msenc->rst_mc);
		if (err < 0)
			goto power_off;
	}

	usleep_range(10, 20);

	dev_info(dev, "MPE partition on, clock %lu Hz\n",
		 clk_get_rate(msenc->clk));

	err = msenc_boot(msenc);
	if (err < 0)
		goto power_off;

	return 0;

power_off:
	msenc_power_off(msenc);
	return err;

release:
	reset_control_release(msenc->rst);
release_mc:
	if (msenc->rst_mc)
		reset_control_release(msenc->rst_mc);
	return err;
}

static void msenc_report(struct tegra_msenc *msenc, const char *tag,
			 size_t *len)
{
	u32 cpuctl = msenc_readl(msenc, FALCON_CPUCTL);
	u32 idle = msenc_readl(msenc, FALCON_IDLESTATE);
	u32 irqstat = msenc_readl(msenc, FALCON_IRQSTAT);
	u32 mbox0 = msenc_readl(msenc, FALCON_MAILBOX0);
	u32 mbox1 = msenc_readl(msenc, FALCON_MAILBOX1);
	u32 os = msenc_readl(msenc, FALCON_OS);

	dev_info(msenc->dev,
		 "%s: CPUCTL %#x IDLESTATE %#x IRQSTAT %#x MAILBOX %#x %#x OS %#x\n",
		 tag, cpuctl, idle, irqstat, mbox0, mbox1, os);

	*len += scnprintf(msenc->result + *len, sizeof(msenc->result) - *len,
			  "%s: cpuctl %#x idle %#x irqstat %#x mbox %#x %#x os %#x\n",
			  tag, cpuctl, idle, irqstat, mbox0, mbox1, os);
}

static int msenc_selftest(struct tegra_msenc *msenc)
{
	struct device *dev = msenc->dev;
	u32 cpuctl, irqstat;
	size_t len = 0;
	int err;

	msenc->result[0] = '\0';

	if (!msenc_enable) {
		dev_warn(dev, "power-up disabled, set tegra_msenc.enable=1\n");
		scnprintf(msenc->result, sizeof(msenc->result),
			  "FAIL: power-up disabled (enable=0)\n");
		return -EPERM;
	}

	err = msenc_load_firmware(msenc);
	if (err < 0)
		goto fail;

	err = pm_runtime_resume_and_get(dev);
	if (err < 0) {
		/* clear the runtime PM error so that the test can be retried */
		pm_runtime_set_suspended(dev);
		goto fail;
	}

	if (msenc->needs_reset || msenc_readl(msenc, FALCON_IDLESTATE) != 0) {
		err = msenc_reset_and_reboot(msenc);
		if (err < 0) {
			pm_runtime_mark_last_busy(dev);
			pm_runtime_put_autosuspend(dev);
			goto fail;
		}
	}

	msenc_report(msenc, "booted", &len);

	/* start from a clean interrupt status, nothing services it */
	msenc_writel(msenc, msenc_readl(msenc, FALCON_IRQSTAT), FALCON_IRQSCLR);

	msenc_writel(msenc, NVENC_SET_APPLICATION_ID >> 2,
		     FALCON_UCLASS_METHOD_OFFSET);
	msenc_writel(msenc, NVENC_APPLICATION_ID_H264,
		     FALCON_UCLASS_METHOD_DATA);

	err = msenc_wait_idle(msenc);

	msenc_report(msenc, "app-id", &len);

	cpuctl = msenc_readl(msenc, FALCON_CPUCTL);
	irqstat = msenc_readl(msenc, FALCON_IRQSTAT);

	if (!err && ((cpuctl & FALCON_CPUCTL_HALTED) ||
		     (irqstat & FALCON_IRQ_ERRORS)))
		err = -EIO;

	if (err < 0)
		msenc->needs_reset = true;

	pm_runtime_mark_last_busy(dev);
	pm_runtime_put_autosuspend(dev);

	if (err < 0)
		goto fail;

	scnprintf(msenc->result + len, sizeof(msenc->result) - len, "OK\n");
	dev_info(dev, "self test passed\n");

	return 0;

fail:
	scnprintf(msenc->result + len, sizeof(msenc->result) - len,
		  "FAIL: %d\n", err);
	dev_err(dev, "self test failed: %d\n", err);

	return err;
}

static void msenc_work_free(struct tegra_msenc *msenc)
{
	unsigned long i;

	if (msenc->work_is_sg) {
		iommu_unmap(msenc->iommu_domain, msenc->work_iova,
			    msenc->work_size);
		dma_unmap_sgtable(msenc->dev, &msenc->work_sgt,
				  DMA_BIDIRECTIONAL, 0);
		sg_free_table(&msenc->work_sgt);
		for (i = 0; i < msenc->work_nr_pages; i++)
			__free_page(msenc->work_pages[i]);
		kvfree(msenc->work_pages);
		msenc->work_pages = NULL;
		msenc->work_nr_pages = 0;
		msenc->work_is_sg = false;
	} else if (msenc->work_virt) {
		dma_free_coherent(msenc->dev, msenc->work_size,
				  msenc->work_virt, msenc->work_iova);
		msenc->work_virt = NULL;
	}

	msenc->work_iova = 0;
	msenc->work_size = 0;
}

static int msenc_work_alloc(struct tegra_msenc *msenc)
{
	unsigned long nr_pages, i;
	size_t size, mapped;
	int err;

	if (msenc->work_is_sg || msenc->work_virt)
		return 0;

	size = PAGE_ALIGN(clamp_t(size_t, msenc_work_size, PAGE_SIZE,
				  MSENC_WORK_SIZE_MAX));
	nr_pages = size >> PAGE_SHIFT;

	/*
	 * tegra-smmu defaults every device to IOMMU_DOMAIN_IDENTITY. When we
	 * have a dedicated paging domain, allocate scattered pages (HighMem
	 * friendly, zero CMA, zero vmalloc) and map them at one contiguous
	 * 16 MiB-aligned IOVA (MSENC_WORK_IOVA).
	 */
	if (msenc->iommu_domain) {
		msenc->work_pages = kvcalloc(nr_pages, sizeof(struct page *),
					     GFP_KERNEL);
		if (!msenc->work_pages)
			return -ENOMEM;

		for (i = 0; i < nr_pages; i++) {
			msenc->work_pages[i] = alloc_page(GFP_HIGHUSER |
							  __GFP_ZERO);
			if (!msenc->work_pages[i]) {
				err = -ENOMEM;
				goto err_pages;
			}
		}

		err = sg_alloc_table_from_pages(&msenc->work_sgt,
						msenc->work_pages, nr_pages,
						0, size, GFP_KERNEL);
		if (err < 0)
			goto err_pages;

		/*
		 * Unmanaged domain + dma_direct cache maintenance contract:
		 * On Tegra124 (CONFIG_ARM_DMA_USE_IOMMU off, tegra-smmu default
		 * IDENTITY), dma_map_sgtable() only fills sg->dma_address via
		 * phys_to_dma() and performs CPU cache maintenance — it does
		 * NOT create a second IOMMU mapping. Our paging domain owns
		 * the SMMU mapping (MSENC_WORK_IOVA), and sync_sgtable calls
		 * maintain CPU<->RAM coherency on that table.
		 */
		err = dma_map_sgtable(msenc->dev, &msenc->work_sgt,
				      DMA_BIDIRECTIONAL, 0);
		if (err < 0) {
			sg_free_table(&msenc->work_sgt);
			goto err_pages;
		}

		mapped = iommu_map_sg(msenc->iommu_domain, MSENC_WORK_IOVA,
				      msenc->work_sgt.sgl,
				      msenc->work_sgt.orig_nents,
				      IOMMU_READ | IOMMU_WRITE, GFP_KERNEL);
		if (mapped < size) {
			if (mapped)
				iommu_unmap(msenc->iommu_domain,
					    MSENC_WORK_IOVA, mapped);
			dma_unmap_sgtable(msenc->dev, &msenc->work_sgt,
					  DMA_BIDIRECTIONAL, 0);
			sg_free_table(&msenc->work_sgt);
			err = -ENOMEM;
			goto err_pages;
		}

		msenc->work_nr_pages = nr_pages;
		msenc->work_size = size;
		msenc->work_iova = MSENC_WORK_IOVA;
		msenc->work_is_sg = true;

		dev_info(msenc->dev,
			 "work buffer (SMMU SG): %zu bytes (%lu pages, %u sgl) @ iova %pad\n",
			 msenc->work_size, nr_pages,
			 msenc->work_sgt.orig_nents, &msenc->work_iova);
		return 0;

err_pages:
		while (i--)
			__free_page(msenc->work_pages[i]);
		kvfree(msenc->work_pages);
		msenc->work_pages = NULL;
		return err;
	}

	/* Fallback for non-SMMU devices */
	msenc->work_size = size;
	msenc->work_virt = dma_alloc_coherent(msenc->dev, msenc->work_size,
					      &msenc->work_iova, GFP_KERNEL);
	if (!msenc->work_virt) {
		msenc->work_size = 0;
		return -ENOMEM;
	}

	dev_info(msenc->dev, "work buffer (coherent): %zu bytes @ iova %pad\n",
		 msenc->work_size, &msenc->work_iova);
	return 0;
}

static void msenc_work_sync_for_device(struct tegra_msenc *msenc)
{
	if (msenc->work_is_sg)
		dma_sync_sgtable_for_device(msenc->dev, &msenc->work_sgt,
					    DMA_BIDIRECTIONAL);
}

static void msenc_work_sync_for_cpu(struct tegra_msenc *msenc)
{
	if (msenc->work_is_sg)
		dma_sync_sgtable_for_cpu(msenc->dev, &msenc->work_sgt,
					 DMA_BIDIRECTIONAL);
}

/* send the method list, wait for idle; the falcon state goes to job_result */
/* cache maintenance for part of the SG work area */
static void msenc_work_sync_range(struct tegra_msenc *msenc, u32 offset,
				  u32 size, bool to_device)
{
	struct scatterlist *sg;
	u64 pos = 0, end = (u64)offset + size;
	unsigned int i;

	if (!msenc->work_is_sg || !size)
		return;

	for_each_sgtable_dma_sg(&msenc->work_sgt, sg, i) {
		u64 s0 = pos, s1 = pos + sg_dma_len(sg);
		u64 a = max_t(u64, s0, offset), b = min_t(u64, s1, end);

		if (a < b) {
			if (to_device)
				dma_sync_single_range_for_device(msenc->dev,
					sg_dma_address(sg), a - s0, b - a,
					DMA_BIDIRECTIONAL);
			else
				dma_sync_single_range_for_cpu(msenc->dev,
					sg_dma_address(sg), a - s0, b - a,
					DMA_BIDIRECTIONAL);
		}
		pos = s1;
		if (pos >= end)
			break;
	}
}

static void msenc_job_sync(struct tegra_msenc *msenc, bool to_device)
{
	const struct tegra_msenc_job *job = msenc->cur_job;
	unsigned int i, n;

	n = job ? (to_device ? job->num_to_device : job->num_from_device) : 0;
	if (!job || (!job->num_to_device && !job->num_from_device)) {
		if (to_device)
			msenc_work_sync_for_device(msenc);
		else
			msenc_work_sync_for_cpu(msenc);
		return;
	}
	for (i = 0; i < n; i++) {
		const struct tegra_msenc_range *r = to_device ?
			&job->to_device[i] : &job->from_device[i];

		msenc_work_sync_range(msenc, r->offset, r->size, to_device);
	}
}

static int msenc_job_run(struct tegra_msenc *msenc)
{
	struct device *dev = msenc->dev;
	u32 cpuctl, irqstat, value;
	ktime_t t0, t1, t2, t3;
	s64 sync_dev_us, hw_us, sync_cpu_us;
	unsigned int i;
	size_t len = 0;
	int err;

	msenc->job_result[0] = '\0';

	if (!msenc_enable)
		return -EPERM;

	err = msenc_load_firmware(msenc);
	if (err < 0)
		return err;

	err = msenc_work_alloc(msenc);
	if (err < 0)
		return err;

	err = pm_runtime_resume_and_get(dev);
	if (err < 0) {
		pm_runtime_set_suspended(dev);
		return err;
	}

	/* update clock if user changed clk_rate while active */
	if (msenc->cur_rate != msenc_target_rate(msenc)) {
		err = msenc_apply_rate(msenc);
		if (err < 0)
			goto put;
	}

	/* recover cleanly if a previous run wedged or halted the falcon */
	cpuctl = msenc_readl(msenc, FALCON_CPUCTL);
	if (msenc->needs_reset ||
	    (cpuctl & FALCON_CPUCTL_HALTED) ||
	    msenc_readl(msenc, FALCON_IDLESTATE) != 0) {
		err = msenc_reset_and_reboot(msenc);
		if (err < 0)
			goto put;
	}

	t0 = ktime_get();
	msenc_job_sync(msenc, true);
	t1 = ktime_get();

	msenc_writel(msenc, msenc_readl(msenc, FALCON_IRQSTAT), FALCON_IRQSCLR);

	if (msenc_thi_incr)
		msenc_writel(msenc, msenc_thi_incr, 0x000);	/* THI INCR_SYNCPT */

	for (i = 0; i < msenc->num_methods; i++) {
		value = msenc->value[i];
		if (msenc->value_offset[i] != ~0u)
			value = (msenc->work_iova + msenc->value_offset[i]) >> 8;

		msenc_writel(msenc, msenc->method[i] >> 2,
			     FALCON_UCLASS_METHOD_OFFSET);
		msenc_writel(msenc, value, FALCON_UCLASS_METHOD_DATA);

		/*
		 * The firmware signals the end of EXECUTE with SWGEN0 (the
		 * interrupt that increments the syncpoint) and stays busy
		 * until the interrupt is cleared.
		 */
		err = readl_poll_timeout(msenc->regs + FALCON_IDLESTATE, value,
					 value == 0 ||
					 (msenc_readl(msenc, FALCON_IRQSTAT) &
					  (FALCON_IRQ_SWGEN0 | FALCON_IRQ_ERRORS)),
					 10, MSENC_JOB_TIMEOUT_US);
		if (err < 0)
			break;

		irqstat = msenc_readl(msenc, FALCON_IRQSTAT);
		if (irqstat & FALCON_IRQ_ERRORS)
			break;
	}

	t2 = ktime_get();
	cpuctl = msenc_readl(msenc, FALCON_CPUCTL);
	irqstat = msenc_readl(msenc, FALCON_IRQSTAT);
	msenc_writel(msenc, irqstat, FALCON_IRQSCLR);
	usleep_range(100, 200);
	if (!err && ((cpuctl & FALCON_CPUCTL_HALTED) ||
		     (irqstat & FALCON_IRQ_ERRORS)))
		err = -EIO;

	msenc_job_sync(msenc, false);
	t3 = ktime_get();

	sync_dev_us = ktime_us_delta(t1, t0);
	hw_us = ktime_us_delta(t2, t1);
	msenc->last_hw_us = hw_us;
	sync_cpu_us = ktime_us_delta(t3, t2);

	len += scnprintf(msenc->job_result + len,
			 sizeof(msenc->job_result) - len,
			 "methods %u/%u, %lld us, err %d (clk %lu sync_d %lld sync_c %lld)\n",
			 i, msenc->num_methods, hw_us, err,
			 clk_get_rate(msenc->clk), sync_dev_us, sync_cpu_us);
	len += scnprintf(msenc->job_result + len,
			 sizeof(msenc->job_result) - len,
			 "cpuctl %#x idle (after irq clear) %#x irqstat %#x mbox %#x %#x os %#x\n",
			 cpuctl, msenc_readl(msenc, FALCON_IDLESTATE), irqstat,
			 msenc_readl(msenc, FALCON_MAILBOX0),
			 msenc_readl(msenc, FALCON_MAILBOX1),
			 msenc_readl(msenc, FALCON_OS));
	if (err < 0)
		dev_warn(dev, "job: %s", msenc->job_result);
	else if (msenc->cur_job)
		dev_dbg(dev, "job: %s", msenc->job_result);	/* one per frame */
	else
		dev_info(dev, "job: %s", msenc->job_result);

	/*
	 * Reset immediately on timeout, halt, or falcon error so the engine
	 * never stays wedged in IDLESTATE=0x2001 across jobs.
	 */
	if (err < 0 || msenc_readl(msenc, FALCON_IDLESTATE) != 0) {
		int rerr = msenc_reset_and_reboot(msenc);

		if (rerr < 0)
			msenc->needs_reset = true;
	}

put:
	pm_runtime_mark_last_busy(dev);
	pm_runtime_put_autosuspend(dev);

	return err;
}

static ssize_t msenc_methods_write(struct file *file, const char __user *ubuf,
				   size_t count, loff_t *ppos)
{
	struct tegra_msenc *msenc = file->private_data;
	char *buf, *line, *cur;
	unsigned int n = 0;
	int err = 0;

	if (count > PAGE_SIZE)
		return -E2BIG;

	buf = memdup_user_nul(ubuf, count);
	if (IS_ERR(buf))
		return PTR_ERR(buf);

	mutex_lock(&msenc->lock);

	cur = buf;
	while ((line = strsep(&cur, "\n")) != NULL) {
		char *mthd, *val;
		u32 m, v, off = ~0u;

		mthd = strsep(&line, " \t");
		if (!mthd || !*mthd || *mthd == '#')
			continue;

		val = line ? skip_spaces(line) : NULL;
		if (!val || !*val || n == MSENC_JOB_MAX_METHODS) {
			err = -EINVAL;
			break;
		}

		err = kstrtou32(mthd, 16, &m);
		if (err)
			break;

		if (!strncmp(val, "m+", 2)) {
			err = kstrtou32(strim(val + 2), 16, &off);
			v = 0;
		} else {
			err = kstrtou32(strim(val), 16, &v);
		}
		if (err)
			break;

		if (m & 3 || m > 0xffc ||
		    (off != ~0u && (off & 0xff || off >= msenc_work_size))) {
			err = -EINVAL;
			break;
		}

		msenc->method[n] = m;
		msenc->value[n] = v;
		msenc->value_offset[n] = off;
		n++;
	}

	if (!err)
		msenc->num_methods = n;

	mutex_unlock(&msenc->lock);
	kfree(buf);

	return err ? err : count;
}

static ssize_t msenc_methods_read(struct file *file, char __user *ubuf,
				  size_t count, loff_t *ppos)
{
	struct tegra_msenc *msenc = file->private_data;
	size_t len = 0, size = MSENC_JOB_MAX_METHODS * 24;
	unsigned int i;
	ssize_t ret;
	char *buf;

	buf = kmalloc(size, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;

	mutex_lock(&msenc->lock);
	for (i = 0; i < msenc->num_methods; i++) {
		if (msenc->value_offset[i] != ~0u)
			len += scnprintf(buf + len, size - len, "%03x m+%x\n",
					 msenc->method[i],
					 msenc->value_offset[i]);
		else
			len += scnprintf(buf + len, size - len, "%03x %x\n",
					 msenc->method[i], msenc->value[i]);
	}
	mutex_unlock(&msenc->lock);

	ret = simple_read_from_buffer(ubuf, count, ppos, buf, len);
	kfree(buf);

	return ret;
}

static const struct file_operations msenc_methods_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.read = msenc_methods_read,
	.write = msenc_methods_write,
	.llseek = default_llseek,
};

static ssize_t msenc_mem_rw_sg(struct tegra_msenc *msenc, char __user *ubuf,
			       size_t count, loff_t *ppos, bool write)
{
	size_t done = 0;
	char *tmp;

	if (*ppos < 0 || *ppos >= msenc->work_size)
		return write && count ? -ENOSPC : 0;

	count = min_t(size_t, count, msenc->work_size - *ppos);
	if (!count)
		return 0;

	tmp = (char *)__get_free_page(GFP_KERNEL);
	if (!tmp)
		return -ENOMEM;

	while (done < count) {
		loff_t pos = *ppos + done;
		unsigned long idx = pos >> PAGE_SHIFT;
		unsigned int off = pos & ~PAGE_MASK;
		size_t chunk = min_t(size_t, count - done, PAGE_SIZE - off);

		if (write) {
			if (copy_from_user(tmp, ubuf + done, chunk)) {
				free_page((unsigned long)tmp);
				return done ? done : -EFAULT;
			}
			memcpy_to_page(msenc->work_pages[idx], off, tmp, chunk);
		} else {
			memcpy_from_page(tmp, msenc->work_pages[idx], off, chunk);
			if (copy_to_user(ubuf + done, tmp, chunk)) {
				free_page((unsigned long)tmp);
				return done ? done : -EFAULT;
			}
		}
		done += chunk;
	}

	free_page((unsigned long)tmp);
	*ppos += done;
	return done;
}

static ssize_t msenc_mem_rw(struct file *file, char __user *ubuf,
			    size_t count, loff_t *ppos, bool write)
{
	struct tegra_msenc *msenc = file->private_data;
	ssize_t ret;

	mutex_lock(&msenc->lock);

	ret = msenc_work_alloc(msenc);
	if (ret < 0)
		goto unlock;

	if (msenc->work_is_sg) {
		ret = msenc_mem_rw_sg(msenc, ubuf, count, ppos, write);
	} else if (write) {
		if (*ppos < 0 || *ppos >= msenc->work_size) {
			ret = count ? -ENOSPC : 0;
			goto unlock;
		}

		count = min_t(size_t, count, msenc->work_size - *ppos);
		if (copy_from_user(msenc->work_virt + *ppos, ubuf, count)) {
			ret = -EFAULT;
			goto unlock;
		}

		*ppos += count;
		ret = count;
	} else {
		ret = simple_read_from_buffer(ubuf, count, ppos,
					      msenc->work_virt,
					      msenc->work_size);
	}
unlock:
	mutex_unlock(&msenc->lock);

	return ret;
}

static ssize_t msenc_mem_read(struct file *file, char __user *ubuf,
			      size_t count, loff_t *ppos)
{
	return msenc_mem_rw(file, ubuf, count, ppos, false);
}

static ssize_t msenc_mem_write(struct file *file, const char __user *ubuf,
			       size_t count, loff_t *ppos)
{
	return msenc_mem_rw(file, (char __user *)ubuf, count, ppos, true);
}

static int msenc_mem_mmap(struct file *file, struct vm_area_struct *vma)
{
	struct tegra_msenc *msenc = file->private_data;
	unsigned long size = vma->vm_end - vma->vm_start;
	unsigned long off = vma->vm_pgoff << PAGE_SHIFT;
	int err;

	if (off >= SIZE_MAX || size == 0)
		return -EINVAL;

	mutex_lock(&msenc->lock);
	err = msenc_work_alloc(msenc);
	if (err < 0)
		goto unlock;

	if (off > msenc->work_size || size > msenc->work_size - off) {
		err = -EINVAL;
		goto unlock;
	}

	if (msenc->work_is_sg)
		err = vm_map_pages(vma, msenc->work_pages,
				   msenc->work_nr_pages);
	else
		err = dma_mmap_coherent(msenc->dev, vma, msenc->work_virt,
					msenc->work_iova, msenc->work_size);

unlock:
	mutex_unlock(&msenc->lock);
	return err;
}

static int msenc_mem_open(struct inode *inode, struct file *file)
{
	struct tegra_msenc *msenc = inode->i_private;
	int err;

	file->private_data = msenc;

	mutex_lock(&msenc->lock);
	err = msenc_work_alloc(msenc);
	if (!err)
		i_size_write(inode, msenc->work_size);
	mutex_unlock(&msenc->lock);

	return err;
}

static const struct file_operations msenc_mem_fops = {
	.owner = THIS_MODULE,
	.open = msenc_mem_open,
	.read = msenc_mem_read,
	.write = msenc_mem_write,
	.mmap = msenc_mem_mmap,
	.llseek = default_llseek,
};

static int msenc_iova_show(struct seq_file *s, void *data)
{
	struct tegra_msenc *msenc = s->private;
	int err;

	mutex_lock(&msenc->lock);
	err = msenc_work_alloc(msenc);
	if (!err)
		seq_printf(s, "%pad %zu\n", &msenc->work_iova,
			   msenc->work_size);
	mutex_unlock(&msenc->lock);

	return err;
}
DEFINE_SHOW_ATTRIBUTE(msenc_iova);

static ssize_t msenc_run_write(struct file *file, const char __user *ubuf,
			       size_t count, loff_t *ppos)
{
	struct tegra_msenc *msenc = file->private_data;
	bool run;
	int err;

	err = kstrtobool_from_user(ubuf, count, &run);
	if (err)
		return err;

	if (!run)
		return count;

	mutex_lock(&msenc->lock);
	err = msenc_job_run(msenc);
	mutex_unlock(&msenc->lock);

	return err < 0 ? err : count;
}

static ssize_t msenc_run_read(struct file *file, char __user *ubuf,
			      size_t count, loff_t *ppos)
{
	struct tegra_msenc *msenc = file->private_data;
	ssize_t ret;

	mutex_lock(&msenc->lock);
	ret = simple_read_from_buffer(ubuf, count, ppos, msenc->job_result,
				      strlen(msenc->job_result));
	mutex_unlock(&msenc->lock);

	return ret;
}

static const struct file_operations msenc_run_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.read = msenc_run_read,
	.write = msenc_run_write,
	.llseek = default_llseek,
};

static ssize_t msenc_reset_write(struct file *file, const char __user *ubuf,
				 size_t count, loff_t *ppos)
{
	struct tegra_msenc *msenc = file->private_data;
	bool do_reset;
	int err;

	err = kstrtobool_from_user(ubuf, count, &do_reset);
	if (err)
		return err;
	if (!do_reset)
		return count;
	if (!msenc_enable)
		return -EPERM;

	mutex_lock(&msenc->lock);
	err = msenc_load_firmware(msenc);
	if (err < 0)
		goto unlock;

	err = pm_runtime_resume_and_get(msenc->dev);
	if (err < 0) {
		pm_runtime_set_suspended(msenc->dev);
		goto unlock;
	}

	err = msenc_reset_and_reboot(msenc);
	pm_runtime_mark_last_busy(msenc->dev);
	pm_runtime_put_autosuspend(msenc->dev);

unlock:
	mutex_unlock(&msenc->lock);
	return err < 0 ? err : count;
}

static const struct file_operations msenc_reset_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.write = msenc_reset_write,
	.llseek = default_llseek,
};

/*
 * /dev/tegra-msenc: the job path for unprivileged userspace. One opener at a
 * time; mmap() maps the work area, TEGRA_MSENC_IOC_RUN sends a method list
 * whose buffer arguments are work area offsets. Jobs still need enable=1.
 */
static struct tegra_msenc *msenc_from_file(struct file *file)
{
	return container_of(file->private_data, struct tegra_msenc, misc);
}

static int msenc_misc_open(struct inode *inode, struct file *file)
{
	struct tegra_msenc *msenc = msenc_from_file(file);
	int err;

	if (atomic_cmpxchg(&msenc->misc_open, 0, 1))
		return -EBUSY;

	mutex_lock(&msenc->lock);
	err = msenc_work_alloc(msenc);
	mutex_unlock(&msenc->lock);
	if (err)
		atomic_set(&msenc->misc_open, 0);

	return err;
}

static int msenc_misc_release(struct inode *inode, struct file *file)
{
	struct tegra_msenc *msenc = msenc_from_file(file);

	/*
	 * Give the (large) work area back. Pages still mapped by userspace
	 * keep their own reference until munmap.
	 */
	mutex_lock(&msenc->lock);
	msenc_work_free(msenc);
	mutex_unlock(&msenc->lock);
	atomic_set(&msenc->misc_open, 0);
	return 0;
}

/*
 * Work area ranges as dma-bufs. Each buffer holds its own reference on its
 * pages, so they stay valid after the work area is given back (close); the
 * importer maps them through its own device, the engine keeps reaching them
 * at their work area offset while the area exists.
 */
struct msenc_dmabuf {
	struct page **pages;
	unsigned long nr_pages;
};

static struct sg_table *msenc_dmabuf_map(struct dma_buf_attachment *attach,
					 enum dma_data_direction dir)
{
	struct msenc_dmabuf *buf = attach->dmabuf->priv;
	struct sg_table *sgt;
	int err;

	sgt = kzalloc(sizeof(*sgt), GFP_KERNEL);
	if (!sgt)
		return ERR_PTR(-ENOMEM);

	err = sg_alloc_table_from_pages(sgt, buf->pages, buf->nr_pages, 0,
					buf->nr_pages << PAGE_SHIFT, GFP_KERNEL);
	if (!err) {
		err = dma_map_sgtable(attach->dev, sgt, dir, 0);
		if (err)
			sg_free_table(sgt);
	}
	if (err) {
		kfree(sgt);
		return ERR_PTR(err);
	}

	return sgt;
}

static void msenc_dmabuf_unmap(struct dma_buf_attachment *attach,
			       struct sg_table *sgt,
			       enum dma_data_direction dir)
{
	dma_unmap_sgtable(attach->dev, sgt, dir, 0);
	sg_free_table(sgt);
	kfree(sgt);
}

static void msenc_dmabuf_free(struct msenc_dmabuf *buf)
{
	unsigned long i;

	for (i = 0; i < buf->nr_pages; i++)
		put_page(buf->pages[i]);
	kvfree(buf->pages);
	kfree(buf);
}

static void msenc_dmabuf_release(struct dma_buf *dmabuf)
{
	msenc_dmabuf_free(dmabuf->priv);
}

static int msenc_dmabuf_mmap(struct dma_buf *dmabuf, struct vm_area_struct *vma)
{
	struct msenc_dmabuf *buf = dmabuf->priv;

	return vm_map_pages(vma, buf->pages, buf->nr_pages);
}

static const struct dma_buf_ops msenc_dmabuf_ops = {
	.map_dma_buf = msenc_dmabuf_map,
	.unmap_dma_buf = msenc_dmabuf_unmap,
	.release = msenc_dmabuf_release,
	.mmap = msenc_dmabuf_mmap,
};

/* under msenc->lock */
static int msenc_work_export(struct tegra_msenc *msenc,
			     struct tegra_msenc_export *ex)
{
	DEFINE_DMA_BUF_EXPORT_INFO(info);
	struct msenc_dmabuf *buf;
	struct dma_buf *dmabuf;
	unsigned long first, i;
	int fd;

	if (!msenc->work_is_sg)
		return -ENODEV;
	if (!ex->size || !PAGE_ALIGNED(ex->offset) || !PAGE_ALIGNED(ex->size) ||
	    ex->offset > msenc->work_size ||
	    ex->size > msenc->work_size - ex->offset ||
	    ex->flags & ~(O_CLOEXEC | O_ACCMODE))
		return -EINVAL;

	buf = kzalloc(sizeof(*buf), GFP_KERNEL);
	if (!buf)
		return -ENOMEM;
	buf->nr_pages = ex->size >> PAGE_SHIFT;
	buf->pages = kvcalloc(buf->nr_pages, sizeof(*buf->pages), GFP_KERNEL);
	if (!buf->pages) {
		kfree(buf);
		return -ENOMEM;
	}
	first = ex->offset >> PAGE_SHIFT;
	for (i = 0; i < buf->nr_pages; i++) {
		buf->pages[i] = msenc->work_pages[first + i];
		get_page(buf->pages[i]);
	}

	info.ops = &msenc_dmabuf_ops;
	info.size = ex->size;
	info.flags = O_RDWR;
	info.priv = buf;
	dmabuf = dma_buf_export(&info);
	if (IS_ERR(dmabuf)) {
		msenc_dmabuf_free(buf);
		return PTR_ERR(dmabuf);
	}

	fd = dma_buf_fd(dmabuf, ex->flags & O_CLOEXEC);
	if (fd < 0) {
		dma_buf_put(dmabuf);	/* releases the pages */
		return fd;
	}
	ex->fd = fd;

	return 0;
}

static int msenc_misc_mmap(struct file *file, struct vm_area_struct *vma)
{
	struct tegra_msenc *msenc = msenc_from_file(file);
	struct file fake = { .private_data = msenc };

	return msenc_mem_mmap(&fake, vma);
}

static long msenc_misc_ioctl(struct file *file, unsigned int cmd,
			     unsigned long arg)
{
	struct tegra_msenc *msenc = msenc_from_file(file);
	void __user *uarg = (void __user *)arg;

	switch (cmd) {
	case TEGRA_MSENC_IOC_INFO: {
		struct tegra_msenc_info info = {
			.work_size = msenc->work_size,
			.work_iova = (u32)msenc->work_iova,
			.clk_rate = (u32)msenc->cur_rate,
		};

		return copy_to_user(uarg, &info, sizeof(info)) ? -EFAULT : 0;
	}
	case TEGRA_MSENC_IOC_RUN: {
		struct tegra_msenc_job *job;
		unsigned int i;
		long ret = 0;

		job = memdup_user(uarg, sizeof(*job));
		if (IS_ERR(job))
			return PTR_ERR(job);
		if (job->flags || !job->num_methods ||
		    job->num_methods > TEGRA_MSENC_MAX_METHODS ||
		    job->num_to_device > TEGRA_MSENC_MAX_RANGES ||
		    job->num_from_device > TEGRA_MSENC_MAX_RANGES) {
			kfree(job);
			return -EINVAL;
		}

		mutex_lock(&msenc->lock);
		for (i = 0; i < job->num_methods; i++) {
			u32 m = job->method[i], off = job->offset[i];

			if (m & 3 || m > 0xffc ||
			    (off != TEGRA_MSENC_LITERAL &&
			     (off & 0xff || off >= msenc->work_size))) {
				ret = -EINVAL;
				break;
			}
			msenc->method[i] = m;
			msenc->value[i] = job->value[i];
			msenc->value_offset[i] = off;
		}
		if (!ret) {
			for (i = 0; i < job->num_to_device + job->num_from_device; i++) {
				const struct tegra_msenc_range *r = i < job->num_to_device ?
					&job->to_device[i] :
					&job->from_device[i - job->num_to_device];

				if (r->offset > msenc->work_size ||
				    r->size > msenc->work_size - r->offset)
					ret = -EINVAL;
			}
		}
		if (!ret) {
			msenc->num_methods = job->num_methods;
			msenc->cur_job = job;
			job->result = msenc_job_run(msenc);
			msenc->cur_job = NULL;
			job->hw_us = (u32)msenc->last_hw_us;
		}
		mutex_unlock(&msenc->lock);

		if (!ret && copy_to_user(uarg, job, sizeof(*job)))
			ret = -EFAULT;
		kfree(job);
		return ret;
	}
	case TEGRA_MSENC_IOC_EXPORT: {
		struct tegra_msenc_export ex;
		long ret;

		if (copy_from_user(&ex, uarg, sizeof(ex)))
			return -EFAULT;
		mutex_lock(&msenc->lock);
		ret = msenc_work_export(msenc, &ex);
		mutex_unlock(&msenc->lock);
		if (!ret && copy_to_user(uarg, &ex, sizeof(ex)))
			ret = -EFAULT;	/* the fd stays open; nothing to undo safely */
		return ret;
	}
	case TEGRA_MSENC_IOC_SYNC: {
		struct tegra_msenc_sync sy;

		if (copy_from_user(&sy, uarg, sizeof(sy)))
			return -EFAULT;
		if (sy.offset > msenc->work_size ||
		    sy.size > msenc->work_size - sy.offset)
			return -EINVAL;
		mutex_lock(&msenc->lock);
		msenc_work_sync_range(msenc, sy.offset, sy.size, sy.to_device);
		mutex_unlock(&msenc->lock);
		return 0;
	}
	default:
		return -ENOTTY;
	}
}

static const struct file_operations msenc_misc_fops = {
	.owner = THIS_MODULE,
	.open = msenc_misc_open,
	.release = msenc_misc_release,
	.mmap = msenc_misc_mmap,
	.unlocked_ioctl = msenc_misc_ioctl,
	.llseek = noop_llseek,
};

/*
 * Lockless register and DMEM peek for watching a job in flight from a
 * second process: write "<offset> <count>" (hex), read back the words.
 * "peek" reads the MMIO aperture, "dmem" reads falcon DMEM through port 0.
 * Nothing is read while the engine is runtime-suspended.
 */
static u32 msenc_peek_off, msenc_peek_cnt = 1;
static u32 msenc_dmem_off, msenc_dmem_cnt = 1;

static ssize_t msenc_peek_common(struct tegra_msenc *msenc, char __user *ubuf,
				 size_t count, loff_t *ppos, bool dmem)
{
	u32 off = dmem ? msenc_dmem_off : msenc_peek_off;
	u32 cnt = dmem ? msenc_dmem_cnt : msenc_peek_cnt;
	size_t len = 0, size = cnt * 20 + 16;
	char *buf;
	ssize_t ret;
	u32 i;

	if (*ppos)
		return 0;
	buf = kzalloc(size, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;
	if (pm_runtime_get_if_active(msenc->dev) <= 0) {
		len = scnprintf(buf, size, "off\n");
	} else {
		if (dmem)
			msenc_writel(msenc, BIT(25) | off, 0x11c0);
		for (i = 0; i < cnt; i++) {
			u32 v = dmem ? msenc_readl(msenc, 0x11c4) :
				       msenc_readl(msenc, off + i * 4);

			len += scnprintf(buf + len, size - len, "%05x %08x\n",
					 off + i * 4, v);
		}
		pm_runtime_put_autosuspend(msenc->dev);
	}
	ret = simple_read_from_buffer(ubuf, count, ppos, buf, len);
	kfree(buf);
	return ret;
}

static ssize_t msenc_peek_set(const char __user *ubuf, size_t count,
			      u32 *off, u32 *cnt, u32 limit)
{
	char kbuf[64];
	u32 o, c = 1;

	if (count >= sizeof(kbuf))
		return -EINVAL;
	if (copy_from_user(kbuf, ubuf, count))
		return -EFAULT;
	kbuf[count] = 0;
	if (sscanf(kbuf, "%x %x", &o, &c) < 1)
		return -EINVAL;
	if ((o & 3) || !c || c > 1024 || o >= limit || c * 4 > limit - o)
		return -EINVAL;
	*off = o;
	*cnt = c;
	return count;
}

static ssize_t msenc_peek_read(struct file *file, char __user *ubuf,
			       size_t count, loff_t *ppos)
{
	return msenc_peek_common(file->private_data, ubuf, count, ppos, false);
}

static ssize_t msenc_peek_write(struct file *file, const char __user *ubuf,
				size_t count, loff_t *ppos)
{
	return msenc_peek_set(ubuf, count, &msenc_peek_off, &msenc_peek_cnt,
			      0x40000);
}

static ssize_t msenc_dmem_read(struct file *file, char __user *ubuf,
			       size_t count, loff_t *ppos)
{
	return msenc_peek_common(file->private_data, ubuf, count, ppos, true);
}

static ssize_t msenc_dmem_write(struct file *file, const char __user *ubuf,
				size_t count, loff_t *ppos)
{
	return msenc_peek_set(ubuf, count, &msenc_dmem_off, &msenc_dmem_cnt,
			      0x10000);
}

static const struct file_operations msenc_peek_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.read = msenc_peek_read,
	.write = msenc_peek_write,
	.llseek = default_llseek,
};

static const struct file_operations msenc_dmem_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.read = msenc_dmem_read,
	.write = msenc_dmem_write,
	.llseek = default_llseek,
};

static void msenc_debugfs_init(struct tegra_msenc *msenc)
{
	msenc->debugfs = debugfs_create_dir("tegra-msenc", NULL);
	debugfs_create_file("methods", 0600, msenc->debugfs, msenc,
			    &msenc_methods_fops);
	debugfs_create_file_unsafe("mem", 0600, msenc->debugfs, msenc,
				   &msenc_mem_fops);
	debugfs_create_file("iova", 0400, msenc->debugfs, msenc,
			    &msenc_iova_fops);
	debugfs_create_file("run", 0600, msenc->debugfs, msenc,
			    &msenc_run_fops);
	debugfs_create_file("reset", 0200, msenc->debugfs, msenc,
			    &msenc_reset_fops);
	debugfs_create_file_unsafe("peek", 0600, msenc->debugfs, msenc,
				   &msenc_peek_fops);
	debugfs_create_file_unsafe("dmem", 0600, msenc->debugfs, msenc,
				   &msenc_dmem_fops);
}

static ssize_t selftest_store(struct device *dev,
			      struct device_attribute *attr,
			      const char *buf, size_t count)
{
	struct tegra_msenc *msenc = dev_get_drvdata(dev);
	bool run;
	int err;

	err = kstrtobool(buf, &run);
	if (err < 0)
		return err;

	if (!run)
		return count;

	mutex_lock(&msenc->lock);
	err = msenc_selftest(msenc);
	mutex_unlock(&msenc->lock);

	return err < 0 ? err : count;
}

static ssize_t selftest_show(struct device *dev,
			     struct device_attribute *attr, char *buf)
{
	struct tegra_msenc *msenc = dev_get_drvdata(dev);
	ssize_t ret;

	mutex_lock(&msenc->lock);
	ret = sysfs_emit(buf, "%s", msenc->result[0] ? msenc->result :
			 "not run\n");
	mutex_unlock(&msenc->lock);

	return ret;
}
static DEVICE_ATTR_RW(selftest);

static struct attribute *tegra_msenc_attrs[] = {
	&dev_attr_selftest.attr,
	NULL
};
ATTRIBUTE_GROUPS(tegra_msenc);

static void msenc_iommu_deinit(struct tegra_msenc *msenc)
{
	if (!msenc->iommu_domain)
		return;

	iommu_detach_group(msenc->iommu_domain, msenc->iommu_group);
	iommu_domain_free(msenc->iommu_domain);
	iommu_group_put(msenc->iommu_group);
	msenc->iommu_domain = NULL;
	msenc->iommu_group = NULL;
}

static int msenc_iommu_init(struct tegra_msenc *msenc)
{
	struct device *dev = msenc->dev;
	struct iommu_group *group;
	struct iommu_domain *domain;
	int err;

	group = iommu_group_get(dev);
	if (!group)
		return 0;

	domain = iommu_paging_domain_alloc(dev);
	if (IS_ERR(domain)) {
		err = PTR_ERR(domain);
		dev_warn(dev, "IOMMU paging domain alloc failed: %d\n", err);
		iommu_group_put(group);
		return 0;
	}

	err = iommu_attach_group(domain, group);
	if (err < 0) {
		dev_warn(dev, "IOMMU attach group failed: %d\n", err);
		iommu_domain_free(domain);
		iommu_group_put(group);
		return 0;
	}

	msenc->iommu_group = group;
	msenc->iommu_domain = domain;
	dev_info(dev, "SMMU paging domain attached (fw %#lx, work %#lx)\n",
		 MSENC_FW_IOVA, MSENC_WORK_IOVA);
	return 0;
}

static int tegra_msenc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct reset_control *rst;
	struct tegra_msenc *msenc;
	int err;

	msenc = devm_kzalloc(dev, sizeof(*msenc), GFP_KERNEL);
	if (!msenc)
		return -ENOMEM;

	msenc->dev = dev;

	err = devm_mutex_init(dev, &msenc->lock);
	if (err < 0)
		return err;

	/* no register may be touched until the partition is powered */
	msenc->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(msenc->regs))
		return PTR_ERR(msenc->regs);

	msenc->clk = devm_clk_get(dev, NULL);
	if (IS_ERR(msenc->clk))
		return dev_err_probe(dev, PTR_ERR(msenc->clk),
				     "failed to get clock\n");

	msenc->rst = devm_reset_control_get_exclusive_released(dev, "mpe");
	if (IS_ERR(msenc->rst))
		return dev_err_probe(dev, PTR_ERR(msenc->rst),
				     "failed to get reset\n");

	/* optional: flushes the engine's memory traffic around power-off */
	rst = devm_reset_control_get_optional_exclusive_released(dev, "mc");
	if (IS_ERR(rst))
		return dev_err_probe(dev, PTR_ERR(rst),
				     "failed to get MC reset\n");

	msenc->rst_mc = rst;

	msenc->pmc = devm_tegra_pmc_get(dev);
	if (IS_ERR(msenc->pmc))
		return dev_err_probe(dev, PTR_ERR(msenc->pmc),
				     "failed to get PMC\n");

	msenc_iommu_init(msenc);

	/*
	 * Core DVFS (pd_core): the Tegra helper registers the SoC speedo and
	 * process IDs for opp-supported-hw (a plain OPP table would drop every
	 * entry of the Tegra124 table) and syncs the vote with the current
	 * clock. Without an OPP table the clock stays at or below 348 MHz.
	 * The vote is dropped by genpd whenever the encoder runtime-suspends.
	 */
	err = devm_tegra_core_dev_init_opp_table_common(dev);
	if (err)
		return dev_err_probe(dev, err, "failed to set up the OPP table\n");
	if (dev_pm_opp_get_opp_count(dev) > 0) {
		msenc->has_opp = true;
		dev_info(dev, "OPP table loaded (%d entries)\n",
			 dev_pm_opp_get_opp_count(dev));
	}

	platform_set_drvdata(pdev, msenc);

	pm_runtime_set_autosuspend_delay(dev, MSENC_AUTOSUSPEND_MS);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_enable(dev);

	msenc_debugfs_init(msenc);

	msenc->misc.minor = MISC_DYNAMIC_MINOR;
	msenc->misc.name = "tegra-msenc";
	msenc->misc.fops = &msenc_misc_fops;
	msenc->misc.parent = &pdev->dev;
	msenc->misc.mode = 0660;
	if (misc_register(&msenc->misc))
		dev_warn(&pdev->dev, "no /dev/tegra-msenc\n");

	dev_info(dev, "MSENC registered, power-up %s\n",
		 msenc_enable ? "enabled" : "disabled (tegra_msenc.enable=0)");

	return 0;
}

static void tegra_msenc_remove(struct platform_device *pdev)
{
	struct tegra_msenc *msenc = platform_get_drvdata(pdev);
	struct device *dev = &pdev->dev;

	if (msenc->misc.this_device)
		misc_deregister(&msenc->misc);
	debugfs_remove_recursive(msenc->debugfs);

	pm_runtime_dont_use_autosuspend(dev);
	pm_runtime_disable(dev);

	if (!pm_runtime_status_suspended(dev)) {
		msenc_runtime_suspend(dev);
		pm_runtime_set_suspended(dev);
	}

	msenc_work_free(msenc);
	msenc_free_firmware(msenc);
	msenc_iommu_deinit(msenc);
}

static const struct dev_pm_ops tegra_msenc_pm_ops = {
	RUNTIME_PM_OPS(msenc_runtime_suspend, msenc_runtime_resume, NULL)
	SYSTEM_SLEEP_PM_OPS(pm_runtime_force_suspend, pm_runtime_force_resume)
};

static const struct of_device_id tegra_msenc_of_match[] = {
	{ .compatible = "nvidia,tegra124-msenc" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, tegra_msenc_of_match);

static struct platform_driver tegra_msenc_driver = {
	.driver = {
		.name = "tegra-msenc",
		.of_match_table = tegra_msenc_of_match,
		.dev_groups = tegra_msenc_groups,
		.pm = pm_ptr(&tegra_msenc_pm_ops),
	},
	.probe = tegra_msenc_probe,
	.remove = tegra_msenc_remove,
};
module_platform_driver(tegra_msenc_driver);

MODULE_DESCRIPTION("NVIDIA Tegra124 MSENC video encoder");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("DMA_BUF");
MODULE_FIRMWARE(MSENC_FIRMWARE);
