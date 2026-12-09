/*
 * Copyright 2017 Red Hat Inc.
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
 * THE COPYRIGHT HOLDER(S) OR AUTHOR(S) BE LIABLE FOR ANY CLAIM, DAMAGES OR
 * OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE,
 * ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR
 * OTHER DEALINGS IN THE SOFTWARE.
 */
#include "vmm.h"

#include <core/memory.h>

#include <linux/moduleparam.h>

int
gk20a_vmm_aper(enum nvkm_memory_target target)
{
	switch (target) {
	case NVKM_MEM_TARGET_NCOH: return 0;
	default:
		return -EINVAL;
	}
}

/*
 * GK20A has no VRAM. Its video-memory aperture reaches system memory through the FB unit, which is how NVIDIA's
 * driver maps every buffer and the only aperture compression works with; GM20B and GP10B already map
 * non-coherent memory this way (gk20a_vmm_aper()). nouveau.tegra_vidmem=0 goes back to the system-memory
 * aperture for mappings made after it is set.
 */
static int gk20a_vmm_vidmem = 1;
MODULE_PARM_DESC(tegra_vidmem, "GK20A: map non-coherent system memory through the video-memory aperture (default 1, needed for compression; new mappings)");
module_param_named(tegra_vidmem, gk20a_vmm_vidmem, int, 0644);

static int
gk20a_vmm_aper_sel(enum nvkm_memory_target target)
{
	if (READ_ONCE(gk20a_vmm_vidmem) && target == NVKM_MEM_TARGET_NCOH)
		return gk20a_vmm_aper(target);
	return gf100_vmm_aper(target);
}

static const struct nvkm_vmm_func
gk20a_vmm_17 = {
	.join = gf100_vmm_join,
	.part = gf100_vmm_part,
	.aper = gk20a_vmm_aper_sel,
	.valid = gf100_vmm_valid,
	.flush = gf100_vmm_flush,
	.invalidate_pdb = gf100_vmm_invalidate_pdb,
	.page = {
		{ 17, &gk104_vmm_desc_17_17[0], NVKM_VMM_PAGE_xxHC },
		{ 12, &gk104_vmm_desc_17_12[0], NVKM_VMM_PAGE_xxHx },
		{}
	}
};

static const struct nvkm_vmm_func
gk20a_vmm_16 = {
	.join = gf100_vmm_join,
	.part = gf100_vmm_part,
	.aper = gk20a_vmm_aper_sel,
	.valid = gf100_vmm_valid,
	.flush = gf100_vmm_flush,
	.invalidate_pdb = gf100_vmm_invalidate_pdb,
	.page = {
		{ 16, &gk104_vmm_desc_16_16[0], NVKM_VMM_PAGE_xxHC },
		{ 12, &gk104_vmm_desc_16_12[0], NVKM_VMM_PAGE_xxHx },
		{}
	}
};

int
gk20a_vmm_new(struct nvkm_mmu *mmu, bool managed, u64 addr, u64 size,
	      void *argv, u32 argc, struct lock_class_key *key,
	      const char *name, struct nvkm_vmm **pvmm)
{
	return gf100_vmm_new_(&gk20a_vmm_16, &gk20a_vmm_17, mmu, managed, addr,
			      size, argv, argc, key, name, pvmm);
}
