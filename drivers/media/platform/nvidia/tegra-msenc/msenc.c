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
 * Job submission will be added on top.
 *
 * The engine is only powered when the "enable" module parameter is set.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/firmware.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pci_ids.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/reset.h>
#include <linux/sysfs.h>

#include <soc/tegra/pmc.h>

#define MSENC_FIRMWARE			"nvidia/tegra124/nvenc.bin"
#define MSENC_CLK_RATE			300000000UL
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

static bool msenc_enable;
module_param_named(enable, msenc_enable, bool, 0644);
MODULE_PARM_DESC(enable, "Allow powering up the engine (default: off)");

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

	/* serialises self tests and the firmware load */
	struct mutex lock;

	/* firmware image, copied for the falcon's DMA engine */
	void *fw_virt;
	dma_addr_t fw_iova;
	size_t fw_size;
	u32 fw_bin_data;
	struct msenc_fw_segment fw_code;
	struct msenc_fw_segment fw_data;

	char result[256];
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
	msenc->fw_size = ALIGN(fw->size, 256);
	msenc->fw_virt = dma_alloc_coherent(msenc->dev, msenc->fw_size,
					    &msenc->fw_iova, GFP_KERNEL);
	if (!msenc->fw_virt) {
		err = -ENOMEM;
		goto release;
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

	dma_free_coherent(msenc->dev, msenc->fw_size, msenc->fw_virt,
			  msenc->fw_iova);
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

	msenc_writel(msenc, FALCON_IRQ_EXT(0xff) | FALCON_IRQ_SWGEN1 |
		     FALCON_IRQ_SWGEN0 | FALCON_IRQ_EXTERR | FALCON_IRQ_HALT |
		     FALCON_IRQ_WDTMR, FALCON_IRQMSET);
	msenc_writel(msenc, FALCON_IRQ_EXT(0xff) | FALCON_IRQ_SWGEN1 |
		     FALCON_IRQ_SWGEN0 | FALCON_IRQ_EXTERR | FALCON_IRQ_HALT,
		     FALCON_IRQDEST);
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

	dev_info(msenc->dev, "falcon booted, HWCFG %#x OS %#x\n", hwcfg,
		 msenc_readl(msenc, FALCON_OS));

	return 0;
}

static void msenc_power_off(struct tegra_msenc *msenc)
{
	/* flush and block the memory client before the partition goes */
	reset_control_assert(msenc->rst_mc);
	reset_control_assert(msenc->rst);
	usleep_range(10, 20);

	if (!msenc->dev->pm_domain)
		tegra_pmc_powergate_power_off(msenc->pmc, TEGRA_POWERGATE_MPE);

	clk_disable_unprepare(msenc->clk);

	reset_control_release(msenc->rst);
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

	/* nothing but the self test resumes us; it checks this first */
	if (!msenc_enable || !msenc->fw_virt)
		return -EPERM;

	err = reset_control_acquire(msenc->rst_mc);
	if (err < 0)
		return err;

	err = reset_control_acquire(msenc->rst);
	if (err < 0)
		goto release_mc;

	err = reset_control_assert(msenc->rst_mc);
	if (err < 0)
		goto release;

	err = clk_set_rate(msenc->clk, MSENC_CLK_RATE);
	if (err < 0)
		goto release;

	if (!dev->pm_domain) {
		/* returns with the clock enabled and the reset deasserted */
		err = tegra_pmc_powergate_sequence_power_up(msenc->pmc,
							    TEGRA_POWERGATE_MPE,
							    msenc->clk,
							    msenc->rst);
		if (err < 0)
			goto release;
	} else {
		err = clk_prepare_enable(msenc->clk);
		if (err < 0)
			goto release;

		usleep_range(10, 20);
		reset_control_deassert(msenc->rst);
	}

	err = reset_control_deassert(msenc->rst_mc);
	if (err < 0)
		goto power_off;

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

	platform_set_drvdata(pdev, msenc);

	pm_runtime_set_autosuspend_delay(dev, MSENC_AUTOSUSPEND_MS);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_enable(dev);

	dev_info(dev, "MSENC registered, power-up %s\n",
		 msenc_enable ? "enabled" : "disabled (tegra_msenc.enable=0)");

	return 0;
}

static void tegra_msenc_remove(struct platform_device *pdev)
{
	struct tegra_msenc *msenc = platform_get_drvdata(pdev);
	struct device *dev = &pdev->dev;

	pm_runtime_dont_use_autosuspend(dev);
	pm_runtime_disable(dev);

	if (!pm_runtime_status_suspended(dev)) {
		msenc_runtime_suspend(dev);
		pm_runtime_set_suspended(dev);
	}

	msenc_free_firmware(msenc);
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
MODULE_FIRMWARE(MSENC_FIRMWARE);
