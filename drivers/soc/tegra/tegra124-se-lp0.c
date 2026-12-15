// SPDX-License-Identifier: GPL-2.0-only
/*
 * Tegra124 Security Engine context save for LP0
 *
 * On LP0 exit the Tegra124 boot ROM restores the Security Engine (SE) from a context that
 * software saved before the SoC powered down, before it loads the warm boot code:
 *
 *  - the SE encrypts its state (key slots, IVs, RSA key slots, sticky bits) with a fresh secure
 *    resume key (SRK) into a buffer in SDRAM, framed by a random block and a known pattern
 *    (00 01 .. 0f) that the boot ROM decrypts to check the context;
 *  - PMC_SCRATCH43 holds the physical address of that buffer;
 *  - the SE itself writes the SRK into the PMC secure scratch registers (context save with the
 *    SRK as source), where only the boot ROM reads it back.
 *
 * NVIDIA's downstream 3.10 kernel (tegra-se.c, GPL) does this on every suspend for Tegra124,
 * and Trusted Firmware-A does the same for Tegra210 ("Saves SRK to PMC secure scratch registers
 * for BootROM, which verifies and restores the security engine context on warm boot").
 * Mainline has no Tegra124 SE driver, so PMC_SCRATCH43 keeps whatever the bootloader left there
 * and the boot ROM cannot get past the context restore.
 *
 * This driver only does the context save, only for a suspend that will enter LP0
 * (tegra_pm.lp0=1, see drivers/soc/tegra/pmc.c), and does not touch the SE otherwise. The SE is
 * driven by polling; the context buffer and the DMA linked lists live in one coherent page.
 * If the save fails, LP0 is vetoed for this suspend (LP1 instead).
 *
 * tegra_pm.lp0_se: 0 no context save (PMC_SCRATCH43 keeps the bootloader's value),
 *                  1 save before every LP0 (default),
 *                  2 save, then veto LP0 for this suspend: a dry run of the SE sequence that
 *                    resumes from LP1, to check the save on its own.
 */

#include <linux/clk.h>
#include <linux/dma-mapping.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>

#include <soc/tegra/pmc.h>

#define SE_OPERATION			0x008
#define  SE_OP_START			1
#define  SE_OP_CTX_SAVE			3
#define SE_INT_ENABLE			0x00c
#define SE_INT_STATUS			0x010
#define  SE_INT_OP_DONE			BIT(4)
#define  SE_INT_ERROR			BIT(16)
#define SE_CONFIG			0x014
#define  SE_CONFIG_ENC_MODE(x)		((x) << 24)
#define  SE_CONFIG_ENC_ALG_RNG		(2 << 12)
#define  SE_CONFIG_DEC_ALG_NOP		(0 << 8)
#define  SE_CONFIG_DST_MEMORY		(0 << 2)
#define  SE_CONFIG_DST_KEYTAB		(2 << 2)
#define  SE_CONFIG_DST_SRK		(3 << 2)
#define  SE_MODE_KEY128			0
#define  SE_MODE_KEY192			1
#define SE_IN_LL_ADDR			0x018
#define SE_OUT_LL_ADDR			0x024
#define SE_CTX_SAVE_CONFIG		0x070
#define  SE_CTX_SRC_STICKY_BITS		(0U << 29)
#define  SE_CTX_SRC_RSA_KEYTABLE	(1U << 29)
#define  SE_CTX_SRC_KEYTABLE		(2U << 29)
#define  SE_CTX_SRC_MEM			(4U << 29)
#define  SE_CTX_SRC_SRK			(6U << 29)
#define  SE_CTX_STICKY_WORD_QUAD(x)	((x) << 24)
#define  SE_CTX_RSA_KEY_INDEX(x)	((x) << 16)
#define  SE_CTX_RSA_WORD_QUAD(x)	((x) << 12)
#define  SE_CTX_KEY_INDEX(x)		((x) << 8)
#define  SE_CTX_WORD_QUAD(x)		((x) << 0)
#define  SE_CTX_QUAD_ORIG_IV		2
#define  SE_CTX_QUAD_UPD_IV		3
#define SE_CRYPTO			0x304
#define  SE_CRYPTO_KEY_INDEX(x)		((x) << 24)
#define  SE_CRYPTO_CORE_ENCRYPT		BIT(8)
#define  SE_CRYPTO_IV_UPDATED		BIT(7)
#define  SE_CRYPTO_INPUT_RANDOM		(1 << 3)
#define SE_BLOCK_COUNT			0x318
#define SE_CRYPTO_KEYTABLE_DST		0x330
#define  SE_KEYTABLE_DST_KEY_INDEX(x)	((x) << 8)
#define SE_RNG_CONFIG			0x340
#define  SE_RNG_MODE_FORCE_RESEED	(2 << 0)
#define  SE_RNG_SRC_ENTROPY		(1 << 2)
#define SE_RNG_SRC_CONFIG		0x344
#define  SE_RNG_SRC_RO_ENT_ENABLE	BIT(1)
#define  SE_RNG_SRC_RO_ENT_LOCK		BIT(0)
#define SE_RNG_RESEED_INTERVAL		0x348
#define  SE_RNG_RESEED_DEFAULT		0x00773594
#define SE_ERR_STATUS			0x804

#define SE_KEYSLOTS			16
#define SE_SRK_SLOT			0	/* key slot that seeds the SRK (as downstream) */
#define SE_SSK_SLOT			15
#define SE_BLOCK			16

/* context layout of the Tegra124 SE (DRBG variant), 2112 bytes */
#define SE_CTX_RANDOM			0
#define SE_CTX_STICKY			(SE_CTX_RANDOM + SE_BLOCK)		/* 2 blocks */
#define SE_CTX_KEYS			(SE_CTX_STICKY + 2 * SE_BLOCK)		/* 16 x 2 */
#define SE_CTX_ORIG_IV			(SE_CTX_KEYS + SE_KEYSLOTS * 2 * SE_BLOCK)
#define SE_CTX_UPD_IV			(SE_CTX_ORIG_IV + SE_KEYSLOTS * SE_BLOCK)
#define SE_CTX_RSA_KEYS			(SE_CTX_UPD_IV + SE_KEYSLOTS * SE_BLOCK)	/* 2 x 2 x 16 */
#define SE_CTX_KNOWN_PATTERN		(SE_CTX_RSA_KEYS + 64 * SE_BLOCK)
#define SE_CTX_SIZE			(SE_CTX_KNOWN_PATTERN + SE_BLOCK)

/* the SE's DMA linked lists: number of entries - 1, then address/length pairs */
#define SE_LL_IN			0xc00
#define SE_LL_OUT			0xc40
#define SE_DMA_SIZE			PAGE_SIZE

static unsigned int tegra124_se_lp0_mode = 1;

struct tegra124_se_lp0 {
	struct device *dev;
	void __iomem *regs;
	struct clk *clk;
	struct clk *entropy;
	u8 *buf;
	dma_addr_t buf_dma;
};

static int tegra124_se_op(struct tegra124_se_lp0 *se, u32 op, u32 src, u32 dst, u32 len)
{
	u32 *in = (u32 *)(se->buf + SE_LL_IN);
	u32 *out = (u32 *)(se->buf + SE_LL_OUT);
	u32 status;
	int err;

	in[0] = 0;
	in[1] = src;
	in[2] = len;
	out[0] = 0;
	out[1] = dst;
	out[2] = len;

	writel(readl(se->regs + SE_INT_STATUS), se->regs + SE_INT_STATUS);
	writel(se->buf_dma + SE_LL_IN, se->regs + SE_IN_LL_ADDR);
	writel(se->buf_dma + SE_LL_OUT, se->regs + SE_OUT_LL_ADDR);
	if (len)
		writel(len / SE_BLOCK - 1, se->regs + SE_BLOCK_COUNT);
	writel(op, se->regs + SE_OPERATION);

	err = readl_poll_timeout_atomic(se->regs + SE_INT_STATUS, status,
					status & (SE_INT_OP_DONE | SE_INT_ERROR), 1, 100000);
	writel(status, se->regs + SE_INT_STATUS);
	if (!err && (status & SE_INT_ERROR))
		err = -EIO;
	if (err)
		dev_err(se->dev, "LP0: SE operation %u failed: %d, status %#x, error %#x\n", op, err,
			status, readl(se->regs + SE_ERR_STATUS));

	return err;
}

/* SE context save of @len bytes from the source selected by @config to @offset in the buffer */
static int tegra124_se_ctx_save(struct tegra124_se_lp0 *se, u32 config, unsigned int offset,
				u32 len)
{
	u32 addr = se->buf_dma + offset;

	writel(config, se->regs + SE_CTX_SAVE_CONFIG);
	return tegra124_se_op(se, SE_OP_CTX_SAVE, addr, addr, len);
}

static void tegra124_se_rng_setup(struct tegra124_se_lp0 *se, u32 config, u32 key_index)
{
	writel(config, se->regs + SE_CONFIG);
	writel(SE_CRYPTO_INPUT_RANDOM | SE_CRYPTO_CORE_ENCRYPT | SE_CRYPTO_KEY_INDEX(key_index),
	       se->regs + SE_CRYPTO);
	writel(SE_RNG_MODE_FORCE_RESEED | SE_RNG_SRC_ENTROPY, se->regs + SE_RNG_CONFIG);
	writel(SE_RNG_RESEED_DEFAULT, se->regs + SE_RNG_RESEED_INTERVAL);
}

static int tegra124_se_lp0_save(struct tegra124_se_lp0 *se)
{
	static const u8 known_pattern[SE_BLOCK] = {
		0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07,
		0x08, 0x09, 0x0a, 0x0b, 0x0c, 0x0d, 0x0e, 0x0f,
	};
	unsigned int i, j, w, offset;
	int err;

	writel(0, se->regs + SE_INT_ENABLE);
	writel(SE_RNG_SRC_RO_ENT_ENABLE | SE_RNG_SRC_RO_ENT_LOCK, se->regs + SE_RNG_SRC_CONFIG);

	/* a random key into the SRK seed slot, then the SRK itself */
	tegra124_se_rng_setup(se, SE_CONFIG_ENC_ALG_RNG | SE_CONFIG_ENC_MODE(SE_MODE_KEY128) |
			      SE_CONFIG_DST_KEYTAB, SE_SSK_SLOT);
	writel(SE_KEYTABLE_DST_KEY_INDEX(SE_SRK_SLOT), se->regs + SE_CRYPTO_KEYTABLE_DST);
	err = tegra124_se_op(se, SE_OP_START, se->buf_dma, se->buf_dma, SE_BLOCK);
	if (err)
		return err;

	tegra124_se_rng_setup(se, SE_CONFIG_ENC_ALG_RNG | SE_CONFIG_ENC_MODE(SE_MODE_KEY128) |
			      SE_CONFIG_DEC_ALG_NOP | SE_CONFIG_DST_SRK, SE_SRK_SLOT);
	writel(readl(se->regs + SE_CRYPTO) | SE_CRYPTO_IV_UPDATED, se->regs + SE_CRYPTO);
	err = tegra124_se_op(se, SE_OP_START, se->buf_dma, se->buf_dma, SE_BLOCK);
	if (err)
		return err;

	/* random block, encrypted in place with the SRK */
	tegra124_se_rng_setup(se, SE_CONFIG_ENC_ALG_RNG | SE_CONFIG_ENC_MODE(SE_MODE_KEY192) |
			      SE_CONFIG_DST_MEMORY, SE_SRK_SLOT);
	err = tegra124_se_op(se, SE_OP_START, se->buf_dma + SE_CTX_RANDOM,
			     se->buf_dma + SE_CTX_RANDOM, SE_BLOCK);
	if (!err)
		err = tegra124_se_ctx_save(se, SE_CTX_SRC_MEM, SE_CTX_RANDOM, SE_BLOCK);

	/* sticky bits */
	for (i = 0; !err && i < 2; i++)
		err = tegra124_se_ctx_save(se, SE_CTX_SRC_STICKY_BITS | SE_CTX_STICKY_WORD_QUAD(i),
					   SE_CTX_STICKY + i * SE_BLOCK, SE_BLOCK);

	/* AES key slots (two quads each), original and updated IVs */
	offset = SE_CTX_KEYS;
	for (i = 0; !err && i < SE_KEYSLOTS; i++) {
		for (j = 0; !err && j < 2; j++, offset += SE_BLOCK)
			err = tegra124_se_ctx_save(se, SE_CTX_SRC_KEYTABLE | SE_CTX_KEY_INDEX(i) |
						   SE_CTX_WORD_QUAD(j), offset, SE_BLOCK);
	}
	for (i = 0; !err && i < SE_KEYSLOTS; i++)
		err = tegra124_se_ctx_save(se, SE_CTX_SRC_KEYTABLE | SE_CTX_KEY_INDEX(i) |
					   SE_CTX_WORD_QUAD(SE_CTX_QUAD_ORIG_IV),
					   SE_CTX_ORIG_IV + i * SE_BLOCK, SE_BLOCK);
	for (i = 0; !err && i < SE_KEYSLOTS; i++)
		err = tegra124_se_ctx_save(se, SE_CTX_SRC_KEYTABLE | SE_CTX_KEY_INDEX(i) |
					   SE_CTX_WORD_QUAD(SE_CTX_QUAD_UPD_IV),
					   SE_CTX_UPD_IV + i * SE_BLOCK, SE_BLOCK);

	/* RSA key slots 0 and 1: modulus (index 1/3), then exponent (0/2), 16 quads each */
	offset = SE_CTX_RSA_KEYS;
	for (i = 0; !err && i < 2; i++) {
		for (j = 0; !err && j < 2; j++) {
			u32 index = 2 * i + 1 - j;

			for (w = 0; !err && w < 16; w++, offset += SE_BLOCK)
				err = tegra124_se_ctx_save(se, SE_CTX_SRC_RSA_KEYTABLE |
							   SE_CTX_RSA_KEY_INDEX(index) |
							   SE_CTX_RSA_WORD_QUAD(w), offset, SE_BLOCK);
		}
	}

	/* known pattern, encrypted in place with the SRK */
	if (!err) {
		memcpy(se->buf + SE_CTX_KNOWN_PATTERN, known_pattern, SE_BLOCK);
		err = tegra124_se_ctx_save(se, SE_CTX_SRC_MEM, SE_CTX_KNOWN_PATTERN, SE_BLOCK);
	}
	if (err)
		return err;

	/* where the boot ROM finds the context; then the SRK into the PMC secure scratch */
	tegra_pmc_lp0_set_se_context(se->buf_dma);

	writel(SE_CTX_SRC_SRK, se->regs + SE_CTX_SAVE_CONFIG);
	return tegra124_se_op(se, SE_OP_CTX_SAVE, se->buf_dma, se->buf_dma, 0);
}

static int tegra124_se_lp0_suspend_noirq(struct device *dev)
{
	struct tegra124_se_lp0 *se = dev_get_drvdata(dev);
	unsigned int mode = READ_ONCE(tegra124_se_lp0_mode);
	unsigned int i, nonzero = 0;
	const u32 *words;
	int err;

	if (!mode || !tegra_pmc_lp0_armed())
		return 0;

	err = clk_prepare_enable(se->clk);
	if (err)
		goto veto;

	err = clk_prepare_enable(se->entropy);
	if (err) {
		clk_disable_unprepare(se->clk);
		goto veto;
	}

	memset(se->buf, 0, SE_DMA_SIZE);
	err = tegra124_se_lp0_save(se);

	clk_disable_unprepare(se->entropy);
	clk_disable_unprepare(se->clk);

	if (!err) {
		/* the known pattern still reading 03020100 would mean the SE did not encrypt it */
		words = (const u32 *)se->buf;
		for (i = 0; i < SE_CTX_SIZE / 4; i++)
			nonzero += words[i] != 0;
		dev_info(dev, "LP0: SE context saved at %pad, %u/%u words set, pattern %08x%s\n",
			 &se->buf_dma, nonzero, SE_CTX_SIZE / 4, words[SE_CTX_KNOWN_PATTERN / 4],
			 mode == 2 ? " (lp0_se=2: dry run, suspending in LP1)" : "");
		if (mode == 2)
			tegra_pmc_lp0_veto(true);
		return 0;
	}

veto:
	dev_err(dev, "LP0: SE context save failed (%d), suspending in LP1\n", err);
	tegra_pmc_lp0_veto(true);
	return 0;
}

static const struct dev_pm_ops tegra124_se_lp0_pm_ops = {
	NOIRQ_SYSTEM_SLEEP_PM_OPS(tegra124_se_lp0_suspend_noirq, NULL)
};

static int tegra124_se_lp0_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct tegra124_se_lp0 *se;

	BUILD_BUG_ON(SE_CTX_SIZE != 2112 || SE_CTX_SIZE > SE_LL_IN);

	se = devm_kzalloc(dev, sizeof(*se), GFP_KERNEL);
	if (!se)
		return -ENOMEM;

	se->dev = dev;
	se->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(se->regs))
		return PTR_ERR(se->regs);

	se->clk = devm_clk_get(dev, "se");
	if (IS_ERR(se->clk))
		return dev_err_probe(dev, PTR_ERR(se->clk), "no SE clock\n");

	se->entropy = devm_clk_get(dev, "entropy");
	if (IS_ERR(se->entropy))
		return dev_err_probe(dev, PTR_ERR(se->entropy), "no entropy clock\n");

	/* the boot ROM reads the context through a 32-bit address */
	dma_set_coherent_mask(dev, DMA_BIT_MASK(32));
	se->buf = dmam_alloc_coherent(dev, SE_DMA_SIZE, &se->buf_dma, GFP_KERNEL);
	if (!se->buf)
		return -ENOMEM;

	platform_set_drvdata(pdev, se);

	return 0;
}

static const struct of_device_id tegra124_se_lp0_match[] = {
	{ .compatible = "nvidia,tegra124-se" },
	{ }
};
MODULE_DEVICE_TABLE(of, tegra124_se_lp0_match);

static struct platform_driver tegra124_se_lp0_driver = {
	.driver = {
		.name = "tegra124-se-lp0",
		.of_match_table = tegra124_se_lp0_match,
		.pm = pm_sleep_ptr(&tegra124_se_lp0_pm_ops),
		.suppress_bind_attrs = true,
	},
	.probe = tegra124_se_lp0_probe,
};
builtin_platform_driver(tegra124_se_lp0_driver);

#undef MODULE_PARAM_PREFIX
#define MODULE_PARAM_PREFIX "tegra_pm."
module_param_named(lp0_se, tegra124_se_lp0_mode, uint, 0644);
MODULE_PARM_DESC(lp0_se, "SE context save before LP0: 0 off, 1 on (default), 2 dry run in LP1");
