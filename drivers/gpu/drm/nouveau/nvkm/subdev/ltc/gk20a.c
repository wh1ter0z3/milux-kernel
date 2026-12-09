// SPDX-License-Identifier: MIT
/*
 * GK20A (Tegra K1) has no VRAM, so gf100_ltc_oneinit_tag_ram() gives it no compression tag store and the GPU
 * never compresses anything. NVIDIA's driver keeps the store in system memory (nvgpu ltc_gk20a.c): one tag line
 * per 128 KiB of compressible memory, sized from LTC_CBC_PARAM, base address / (2 KiB * LTCs) in LTC_CBC_BASE.
 * Blending and clears are bandwidth bound on this chip (an alpha-blended fill moves ~13 GB/s of the ~15 GB/s
 * the LPDDR3 can do); NVIDIA's driver blends about twice as fast with compression.
 */
#include "priv.h"

#include <core/mm.h>
#include <subdev/fb.h>

#include <linux/dma-mapping.h>
#include <linux/moduleparam.h>
#include <linux/sysfs.h>

static int gk20a_ltc_comp_mib = 1024;
MODULE_PARM_DESC(tegra_comp_mib, "GK20A: MiB of memory that can be compressed (tag store ~3 KiB per MiB; 0: none)");
module_param_named(tegra_comp_mib, gk20a_ltc_comp_mib, int, 0400);

/*
 * The store sits between two guard zones filled with a pattern. nvgpu's size formula (~146 bytes per tag line
 * here) proved too small or misplaced: with compression in use something outside the store was overwritten
 * (corrupted page tables and struct pages). Sized like gf100_ltc_oneinit_tag_ram() instead (384 bytes per tag
 * line), and nouveau.tegra_comp_check reports whether the GPU ever wrote into a guard and how far into the
 * store it got.
 */
#define GK20A_LTC_GUARD		SZ_64K
#define GK20A_LTC_GUARD_FILL	0xa5
static struct nvkm_ltc *gk20a_ltc_checked;

static int
gk20a_ltc_check_get(char *buf, const struct kernel_param *kp)
{
	struct nvkm_ltc *ltc = READ_ONCE(gk20a_ltc_checked);
	const u8 *p, *store;
	u32 lo = 0, hi = 0, top = 0, i, size;

	if (!ltc || !ltc->tag_cpu)
		return sysfs_emit(buf, "no tag store\n");

	p = ltc->tag_cpu;
	size = ltc->tag_size - 2 * GK20A_LTC_GUARD;
	store = p + GK20A_LTC_GUARD;
	for (i = 0; i < GK20A_LTC_GUARD; i++) {
		lo += p[i] != GK20A_LTC_GUARD_FILL;
		hi += store[size + i] != GK20A_LTC_GUARD_FILL;
	}
	for (i = size; i; i--) {
		if (store[i - 1]) {
			top = i;
			break;
		}
	}
	return sysfs_emit(buf, "guard bytes changed: below %u above %u; store %u KiB for %u lines, written up to 0x%x\n",
			  lo, hi, size >> 10, ltc->num_tags, top);
}

static const struct kernel_param_ops gk20a_ltc_check_ops = {
	.get = gk20a_ltc_check_get,
};
module_param_cb(tegra_comp_check, &gk20a_ltc_check_ops, NULL, 0444);
MODULE_PARM_DESC(tegra_comp_check, "GK20A: compression tag store guard check (read)");

static int
gk20a_ltc_oneinit(struct nvkm_ltc *ltc)
{
	struct nvkm_device *device = ltc->subdev.device;
	struct nvkm_fb *fb = device->fb;
	const u32 param = nvkm_rd32(device, 0x17e8dc);
	const u32 per_line = param & 0xffff;		/* comptags per cache line */
	const u32 line = 512 << ((param >> 24) & 0xf);	/* cache line size */
	const u32 slices = param >> 28;			/* slices per FBP */
	u32 tags, size, align;
	u64 base;
	int ret;

	ret = gf100_ltc_oneinit(ltc);	/* counts the LTCs */
	if (ret || gk20a_ltc_comp_mib <= 0 || !per_line || !slices || !ltc->ltc_nr)
		return ret;
	align = ltc->ltc_nr * 0x800;	/* LTC_CBC_BASE unit: 2 KiB per LTC */

	tags = min(gk20a_ltc_comp_mib << 3, 0x1ffff);	/* one tag line per 128 KiB */
	tags = ALIGN(tags, 64);
	/* nvgpu: DIV_ROUND_UP(tags, per_line) * line * slices * LTCs; gf100: 0x6000 bytes per 64 tags */
	size = max(DIV_ROUND_UP(tags, per_line) * line * slices * ltc->ltc_nr, (tags / 64) * 0x6000);
	size = ALIGN(size + align, SZ_64K);

	ltc->tag_cpu = dma_alloc_coherent(device->dev, size + 2 * GK20A_LTC_GUARD, &ltc->tag_dma, GFP_KERNEL);
	if (!ltc->tag_cpu) {
		nvkm_warn(&ltc->subdev, "no memory for compression tags\n");
		return 0;
	}
	ltc->tag_size = size + 2 * GK20A_LTC_GUARD;
	memset(ltc->tag_cpu, GK20A_LTC_GUARD_FILL, GK20A_LTC_GUARD);
	memset(ltc->tag_cpu + GK20A_LTC_GUARD + size, GK20A_LTC_GUARD_FILL, GK20A_LTC_GUARD);
	base = DIV_ROUND_UP_ULL((u64)ltc->tag_dma + GK20A_LTC_GUARD, align);
	if (!base || upper_32_bits(base)) {
		/* a zero base would point the tag store at physical address 0 */
		nvkm_error(&ltc->subdev, "compression tag store at %pad unusable\n", &ltc->tag_dma);
		dma_free_coherent(device->dev, ltc->tag_size, ltc->tag_cpu, ltc->tag_dma);
		ltc->tag_cpu = NULL;
		return 0;
	}
	ltc->tag_base = base;
	ltc->num_tags = tags;
	WRITE_ONCE(gk20a_ltc_checked, ltc);

	/* tag line 0 stays unused, as in nvgpu */
	nvkm_mm_fini(&fb->tags.mm);
	ret = nvkm_mm_init(&fb->tags.mm, 0, 1, tags - 1, 1);
	nvkm_info(&ltc->subdev, "%u compression tag lines, %u KiB store at %pad + 64 KiB guard (base %08x)\n",
		  tags, size >> 10, &ltc->tag_dma, ltc->tag_base);
	return ret;
}

static void
gk20a_ltc_init(struct nvkm_ltc *ltc)
{
	struct nvkm_device *device = ltc->subdev.device;

	gk104_ltc_init(ltc);
	if (!ltc->num_tags)
		return;

	/* as nvgpu: no EVICTED_CB / ILLEGAL_COMPSTAT interrupts with compression on */
	nvkm_mask(device, 0x17e820, 0x00300000, 0x00000000);

	/* drop any cached tags (the store itself starts zeroed: uncompressed) */
	nvkm_wr32(device, 0x17e8cc, 0);
	nvkm_wr32(device, 0x17e8d0, ltc->num_tags - 1);
	nvkm_wr32(device, 0x17e8c8, 0x00000002);
	gf100_ltc_cbc_wait(ltc);
}

static const struct nvkm_ltc_func
gk20a_ltc = {
	.oneinit = gk20a_ltc_oneinit,
	.init = gk20a_ltc_init,
	.intr = gf100_ltc_intr,
	.cbc_clear = gf100_ltc_cbc_clear,
	.cbc_wait = gf100_ltc_cbc_wait,
	.zbc_color = 16,
	.zbc_depth = 16,
	.zbc_clear_color = gf100_ltc_zbc_clear_color,
	.zbc_clear_depth = gf100_ltc_zbc_clear_depth,
	.invalidate = gf100_ltc_invalidate,
	.flush = gf100_ltc_flush,
};

int
gk20a_ltc_new(struct nvkm_device *device, enum nvkm_subdev_type type, int inst, struct nvkm_ltc **pltc)
{
	return nvkm_ltc_new_(&gk20a_ltc, device, type, inst, pltc);
}
