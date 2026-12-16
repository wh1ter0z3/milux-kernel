// SPDX-License-Identifier: GPL-2.0+
/*
 * NVIDIA Tegra Video decoder driver
 *
 * Copyright (C) 2016-2022 Dmitry Osipenko <digetx@gmail.com>
 *
 */

#include <linux/iopoll.h>
#include <linux/pm_runtime.h>
#include <linux/reset.h>
#include <linux/slab.h>

#include <media/v4l2-h264.h>

#include "trace.h"
#include "vde.h"

#define FLAG_B_FRAME		0x1
#define FLAG_REFERENCE		0x2

struct tegra_vde_h264_decoder_ctx {
	unsigned int dpb_frames_nb;
	unsigned int dpb_ref_frames_with_earlier_poc_nb;
	unsigned int baseline_profile;
	unsigned int level_idc;
	unsigned int log2_max_pic_order_cnt_lsb;
	unsigned int log2_max_frame_num;
	unsigned int pic_order_cnt_type;
	unsigned int direct_8x8_inference_flag;
	unsigned int pic_width_in_mbs;
	unsigned int pic_height_in_mbs;
	unsigned int pic_init_qp;
	unsigned int deblocking_filter_control_present_flag;
	unsigned int constrained_intra_pred_flag;
	unsigned int chroma_qp_index_offset;
	unsigned int pic_order_present_flag;
	unsigned int num_ref_idx_l0_active_minus1;
	unsigned int num_ref_idx_l1_active_minus1;
	/* Tegra124 Main/High profile coding tools */
	unsigned int entropy_coding_mode_flag;
	unsigned int transform_8x8_mode_flag;
	unsigned int weighted_pred_flag;
	unsigned int weighted_bipred_idc;
	unsigned int second_chroma_qp_index_offset;
	unsigned int monochrome;
	unsigned int tool_mode;
	unsigned int frame_mbs_only_flag;
	unsigned int delta_pic_order_always_zero_flag;
	unsigned int redundant_pic_cnt_present_flag;
};

struct h264_reflists {
	struct v4l2_h264_reference p[V4L2_H264_NUM_DPB_ENTRIES];
	struct v4l2_h264_reference b0[V4L2_H264_NUM_DPB_ENTRIES];
	struct v4l2_h264_reference b1[V4L2_H264_NUM_DPB_ENTRIES];
};

int tegra_vde_wait_mbe(struct tegra_vde *vde)
{
	u32 tmp;

	return readl_relaxed_poll_timeout(vde->mbe + 0x8C, tmp,
					  tmp >= 0x10, 1, 100);
}

static int tegra_vde_setup_mbe_frame_idx(struct tegra_vde *vde,
					 struct tegra_video_frame *frames,
					 unsigned int refs_nb,
					 bool setup_refs)
{
	u32 value, frame_idx_enb_mask = 0;
	unsigned int frame_idx;
	unsigned int idx;
	int err;

	tegra_vde_writel(vde, 0xD0000000 | (frames[0].hw_id << 23),
			 vde->mbe, 0x80);
	tegra_vde_writel(vde, 0xD0200000 | (frames[0].hw_id << 23),
			 vde->mbe, 0x80);

	err = tegra_vde_wait_mbe(vde);
	if (err)
		return err;

	if (!setup_refs)
		return 0;

	for (idx = 0; idx < refs_nb; idx++) {
		frame_idx = frames[idx + 1].hw_id;

		tegra_vde_writel(vde, 0xD0000000 | (frame_idx << 23),
				 vde->mbe, 0x80);
		tegra_vde_writel(vde, 0xD0200000 | (frame_idx << 23),
				 vde->mbe, 0x80);

		frame_idx_enb_mask |= frame_idx << (6 * (idx % 4));

		if (idx % 4 == 3 || idx == refs_nb - 1) {
			value = 0xC0000000;
			value |= (idx >> 2) << 24;
			value |= frame_idx_enb_mask;

			tegra_vde_writel(vde, value, vde->mbe, 0x80);

			err = tegra_vde_wait_mbe(vde);
			if (err)
				return err;

			frame_idx_enb_mask = 0;
		}
	}

	return 0;
}

/*
 * Tegra124: give the MBE the picture order counts of the current frame and
 * of the references. It needs them for implicit weighted bi-prediction and
 * for temporal direct prediction and gets them from nowhere else; without
 * them both decode as if the POC distances were zero.
 *
 * Command 0xD with bits 18 and 16 set is followed by the top and bottom
 * field POC of the frame id; bits 22:21 and 20:19 mark the top and bottom
 * field as used for short-term reference.
 */
static int tegra124_vde_setup_mbe_pocs(struct tegra_vde *vde,
				       struct tegra_video_frame *frames,
				       unsigned int frames_nb)
{
	unsigned int i;
	u32 value;
	int err;

	for (i = 0; i < frames_nb; i++) {
		value = 0xD0000000 | frames[i].hw_id << 23 | BIT(18) | BIT(16);
		if (i)
			value |= 1 << 21 | 1 << 19;

		tegra_vde_writel(vde, value, vde->mbe, 0x80);
		tegra_vde_writel(vde, frames[i].top_poc, vde->mbe, 0x80);
		tegra_vde_writel(vde, frames[i].bottom_poc, vde->mbe, 0x80);

		err = tegra_vde_wait_mbe(vde);
		if (err)
			return err;
	}

	return 0;
}

void tegra_vde_mbe_set_0xa_reg(struct tegra_vde *vde, int reg, u32 val)
{
	tegra_vde_writel(vde, 0xA0000000 | (reg << 24) | (val & 0xFFFF),
			 vde->mbe, 0x80);
	tegra_vde_writel(vde, 0xA0000000 | ((reg + 1) << 24) | (val >> 16),
			 vde->mbe, 0x80);
}

static int tegra_vde_wait_bsev(struct tegra_vde *vde, bool wait_dma)
{
	struct device *dev = vde->dev;
	u32 value;
	int err;

	err = readl_relaxed_poll_timeout(vde->bsev + INTR_STATUS, value,
					 !(value & BIT(2)), 1, 100);
	if (err) {
		dev_err(dev, "BSEV unknown bit timeout\n");
		return err;
	}

	err = readl_relaxed_poll_timeout(vde->bsev + INTR_STATUS, value,
					 (value & BSE_ICMDQUE_EMPTY), 1, 100);
	if (err) {
		dev_err(dev, "BSEV ICMDQUE flush timeout\n");
		return err;
	}

	if (!wait_dma)
		return 0;

	err = readl_relaxed_poll_timeout(vde->bsev + INTR_STATUS, value,
					 !(value & BSE_DMA_BUSY), 1, 1000);
	if (err) {
		dev_err(dev, "BSEV DMA timeout\n");
		return err;
	}

	return 0;
}

int tegra_vde_push_to_bsev_icmdqueue(struct tegra_vde *vde,
					    u32 value, bool wait_dma)
{
	tegra_vde_writel(vde, value, vde->bsev, ICMDQUE_WR);

	return tegra_vde_wait_bsev(vde, wait_dma);
}

static void tegra_vde_setup_frameid(struct tegra_vde *vde,
				    struct tegra_video_frame *frame,
				    unsigned int frameid,
				    u32 mbs_width, u32 mbs_height)
{
	u32 y_addr  = frame ? frame->y_addr  : 0x6CDEAD00;
	u32 cb_addr = frame ? frame->cb_addr : 0x6CDEAD00;
	u32 cr_addr = frame ? frame->cr_addr : 0x6CDEAD00;
	u32 value1 = frame ? ((frame->luma_atoms_pitch << 16) | mbs_height) : 0;
	u32 value2 = frame ? ((frame->chroma_atoms_pitch << 6) | 1) : 0;
	u32 value = y_addr >> 8;

	/* Tegra124: frame is laid out block-linear */
	if (vde->soc->supports_block_linear)
		value |= BIT(31);

	tegra_vde_writel(vde, value,        vde->frameid, 0x000 + frameid * 4);
	tegra_vde_writel(vde, cb_addr >> 8, vde->frameid, 0x100 + frameid * 4);
	tegra_vde_writel(vde, cr_addr >> 8, vde->frameid, 0x180 + frameid * 4);
	tegra_vde_writel(vde, value1,       vde->frameid, 0x080 + frameid * 4);
	tegra_vde_writel(vde, value2,       vde->frameid, 0x280 + frameid * 4);
}

static void tegra_setup_frameidx(struct tegra_vde *vde,
				 struct tegra_video_frame *frames,
				 unsigned int frames_nb,
				 u32 mbs_width, u32 mbs_height)
{
	unsigned int idx;
	u32 used = 0;

	for (idx = 0; idx < frames_nb; idx++) {
		tegra_vde_setup_frameid(vde, &frames[idx], frames[idx].hw_id,
					mbs_width, mbs_height);
		used |= BIT(frames[idx].hw_id);
	}

	for (idx = 0; idx < TEGRA_VDE_H264_SLOTS; idx++)
		if (!(used & BIT(idx)))
			tegra_vde_setup_frameid(vde, NULL, idx, 0, 0);
}

static void tegra_vde_setup_iram_entry(struct tegra_vde *vde,
				       unsigned int table,
				       unsigned int row,
				       u32 value1, u32 value2)
{
	u32 *iram_tables = vde->iram;

	trace_vde_setup_iram_entry(table, row, value1, value2);

	iram_tables[0x20 * table + row * 2 + 0] = value1;
	iram_tables[0x20 * table + row * 2 + 1] = value2;
}

/*
 * Bit 25 of a reference list entry: Tegra20/30 clear it for B frames.
 * Tegra124 needs it set for every reference frame, otherwise prediction
 * from a B frame used as reference (B-pyramid) goes wrong.
 */
static u32 tegra_vde_ref_flag(struct tegra_vde *vde,
			      struct tegra_video_frame *frame)
{
	if (vde->soc->supports_high_profile)
		return 1;

	return !(frame->flags & FLAG_B_FRAME);
}

static void tegra_vde_setup_iram_tables(struct tegra_vde *vde,
					struct tegra_video_frame *dpb_frames,
					unsigned int ref_frames_nb,
					unsigned int with_earlier_poc_nb)
{
	struct tegra_video_frame *frame;
	int with_later_poc_nb;
	u32 value, aux_addr;
	unsigned int i, k;

	trace_vde_ref_l0(dpb_frames[0].frame_num);

	for (i = 0; i < 16; i++) {
		if (i < ref_frames_nb) {
			frame = &dpb_frames[i + 1];

			aux_addr = frame->aux_addr;

			value  = frame->hw_id << 26;
			value |= tegra_vde_ref_flag(vde, frame) << 25;
			value |= 1 << 24;
			value |= frame->frame_num;
		} else {
			aux_addr = 0x6ADEAD00;
			value = 0x3f;
		}

		tegra_vde_setup_iram_entry(vde, 0, i, value, aux_addr);
		tegra_vde_setup_iram_entry(vde, 1, i, value, aux_addr);
		tegra_vde_setup_iram_entry(vde, 2, i, value, aux_addr);
		tegra_vde_setup_iram_entry(vde, 3, i, value, aux_addr);
	}

	if (!(dpb_frames[0].flags & FLAG_B_FRAME))
		return;

	if (with_earlier_poc_nb >= ref_frames_nb)
		return;

	with_later_poc_nb = ref_frames_nb - with_earlier_poc_nb;

	trace_vde_ref_l1(with_later_poc_nb, with_earlier_poc_nb);

	for (i = 0, k = with_earlier_poc_nb; i < with_later_poc_nb; i++, k++) {
		frame = &dpb_frames[k + 1];

		aux_addr = frame->aux_addr;

		value  = frame->hw_id << 26;
		value |= tegra_vde_ref_flag(vde, frame) << 25;
		value |= 1 << 24;
		value |= frame->frame_num;

		tegra_vde_setup_iram_entry(vde, 2, i, value, aux_addr);
	}

	for (k = 0; i < ref_frames_nb; i++, k++) {
		frame = &dpb_frames[k + 1];

		aux_addr = frame->aux_addr;

		value  = frame->hw_id << 26;
		value |= tegra_vde_ref_flag(vde, frame) << 25;
		value |= 1 << 24;
		value |= frame->frame_num;

		tegra_vde_setup_iram_entry(vde, 2, i, value, aux_addr);
	}
}

static bool tegra124_large_frame(struct tegra_vde_h264_decoder_ctx *ctx)
{
	return ctx->pic_width_in_mbs > 128 || ctx->pic_height_in_mbs > 128;
}

/* frame size in macroblocks as SXE 0x10 and BSEV 0x88 take it */
static u32 tegra_vde_mbs_size(struct tegra_vde *vde,
			      struct tegra_vde_h264_decoder_ctx *ctx)
{
	u32 value;

	value = (ctx->pic_width_in_mbs & 0xff) << 11;
	value |= (ctx->pic_height_in_mbs & 0xff) << 3;

	/* Tegra124: bit 8 of the width and height */
	if (vde->soc->supports_high_profile) {
		value |= (ctx->pic_width_in_mbs >> 8 & 1) << 28;
		value |= (ctx->pic_height_in_mbs >> 8 & 1) << 27;
	}

	return value;
}

static u32 tegra124_mb_map_base(unsigned int macroblocks_nb)
{
	return (0x1000 - DIV_ROUND_UP(macroblocks_nb, 8)) & ~3u;
}

static int tegra_vde_setup_sram(struct tegra_vde *vde)
{
	u32 value;
	int err;

	err = tegra_vde_push_to_bsev_icmdqueue(vde, 0x800003FC, false);
	if (err)
		return err;

	value = 0x01500000;
	value |= ((vde->iram_lists_addr + 512) >> 2) & 0xFFFF;

	err = tegra_vde_push_to_bsev_icmdqueue(vde, value, true);
	if (err)
		return err;

	err = tegra_vde_push_to_bsev_icmdqueue(vde, 0x840F054C, false);
	if (err)
		return err;

	err = tegra_vde_push_to_bsev_icmdqueue(vde, 0x80000080, false);
	if (err)
		return err;

	value = 0x0E340000 | ((vde->iram_lists_addr >> 2) & 0xFFFF);

	return tegra_vde_push_to_bsev_icmdqueue(vde, value, true);
}

/*
 * Tegra124: clear the macroblock map below 0x1000 and the 0x400-word MCE
 * area at 0x1820 (ICMDQUE 0x84 command: count, start, then the full start
 * address), then copy the reference lists from IRAM to 0x3620.
 */
static int tegra124_vde_setup_sram(struct tegra_vde *vde,
				   unsigned int macroblocks_nb)
{
	unsigned int n = DIV_ROUND_UP(macroblocks_nb, 8);
	u32 base = tegra124_mb_map_base(macroblocks_nb);
	int err;

	err = tegra_vde_push_to_bsev_icmdqueue(vde, 0x84000000 | n << 12 |
					       (base & 0xfff), false);
	if (err)
		return err;

	err = tegra_vde_push_to_bsev_icmdqueue(vde, base, true);
	if (err)
		return err;

	err = tegra_vde_push_to_bsev_icmdqueue(vde, 0x84000000 | 0x400 << 12 |
					       0x820, false);
	if (err)
		return err;

	err = tegra_vde_push_to_bsev_icmdqueue(vde, 0x1820, true);
	if (err)
		return err;

	err = tegra_vde_push_to_bsev_icmdqueue(vde, 0x80000080, false);
	if (err)
		return err;

	return tegra_vde_push_to_bsev_icmdqueue(vde, 0x36200000 |
			((vde->iram_lists_addr >> 2) & 0xFFFF), true);
}

static int tegra_vde_setup_hw_context(struct tegra_vde *vde,
				      struct tegra_vde_h264_decoder_ctx *ctx,
				      struct tegra_video_frame *dpb_frames,
				      dma_addr_t bitstream_data_addr,
				      size_t bitstream_data_size,
				      unsigned int macroblocks_nb)
{
	struct device *dev = vde->dev;
	u32 value;
	int err;

	tegra_vde_set_bits(vde, 0x000A, vde->sxe, 0xF0);
	tegra_vde_set_bits(vde, 0x000B, vde->bsev, CMDQUE_CONTROL);
	tegra_vde_set_bits(vde, 0x8002, vde->mbe, 0x50);
	tegra_vde_set_bits(vde, 0x000A, vde->mbe, 0xA0);
	tegra_vde_set_bits(vde, 0x000A, vde->ppe, 0x14);
	tegra_vde_set_bits(vde, 0x000A, vde->ppe, 0x28);
	tegra_vde_set_bits(vde, 0x0A00, vde->mce, 0x08);
	tegra_vde_set_bits(vde, 0x000A, vde->tfe, 0x00);
	tegra_vde_set_bits(vde, 0x0005, vde->vdma, 0x04);

	tegra_vde_writel(vde, 0x00000000, vde->vdma, 0x1C);

	/* Tegra124: log2 of the block height in GOBs */
	value = 0;
	if (vde->soc->supports_block_linear)
		value |= VDE_BL_BLOCK_HEIGHT_LOG2 << 10;

	tegra_vde_writel(vde, value, vde->vdma, 0x00);
	tegra_vde_writel(vde, 0x00000007, vde->vdma, 0x04);
	tegra_vde_writel(vde, 0x00000007, vde->frameid, 0x200);
	tegra_vde_writel(vde, 0x00000005, vde->tfe, 0x04);
	tegra_vde_writel(vde, 0x00000000, vde->mbe, 0x84);
	tegra_vde_writel(vde, 0x00000010, vde->sxe, 0x08);
	if (vde->soc->supports_high_profile) {
		/*
		 * Tegra124 internal SRAM layout, as NVIDIA's firmware uses it:
		 * the per-macroblock map ends at 0x1000 and has room for
		 * 32768 macroblocks (the Tegra20/30 layout below only for
		 * 8160, i.e. 1920x1088), then the MCE area at 0x1820..0x1C20
		 * and the reference lists at 0x3620.
		 */
		tegra_vde_writel(vde, tegra124_mb_map_base(macroblocks_nb),
				 vde->sxe, 0x54);
		tegra_vde_writel(vde, 0x00001820, vde->sxe, 0x58);
		tegra_vde_writel(vde, 0x00003620, vde->sxe, 0x5C);
		tegra_vde_writel(vde, 0x00001000, vde->sxe, 0x70);
		tegra_vde_writel(vde, 0x00003720, vde->sxe, 0x74);
		tegra_vde_writel(vde, 0x1C201C20, vde->mce, 0x10);
		tegra_vde_writel(vde, 0x0003FC00, vde->bsev, INTR_STATUS);
		tegra_vde_writel(vde, 0x0000150D, vde->bsev, BSE_CONFIG);
		tegra_vde_writel(vde, 0x00000100, vde->bsev, BSE_INT_ENB);
		tegra_vde_writel(vde, 0x00001020, vde->bsev, 0x98);
		tegra_vde_writel(vde, 0x00001020, vde->bsev, 0x9C);

		/*
		 * CABAC working area at the same SRAM address. Its reset value
		 * only fits frames narrower than 128 macroblocks: wider CABAC
		 * frames decode garbage from the second macroblock row on
		 * unless this is set.
		 */
		tegra_vde_writel(vde, 0x00001020, vde->cabac, 0x00);

		/* frames wider or taller than 128 macroblocks */
		if (tegra124_large_frame(ctx)) {
			tegra_vde_writel(vde, 3, vde->bsev, 0x28);
			tegra_vde_writel(vde, 3, vde->mbe, 0x3C);
			tegra_vde_writel(vde, 3, vde->mce, 0x64);
			tegra_vde_writel(vde, 3, vde->ppe, 0x40);
		}
	} else {
		tegra_vde_writel(vde, 0x00000150, vde->sxe, 0x54);
		tegra_vde_writel(vde, 0x0000054C, vde->sxe, 0x58);
		tegra_vde_writel(vde, 0x00000E34, vde->sxe, 0x5C);
		tegra_vde_writel(vde, 0x063C063C, vde->mce, 0x10);
		tegra_vde_writel(vde, 0x0003FC00, vde->bsev, INTR_STATUS);
		tegra_vde_writel(vde, 0x0000150D, vde->bsev, BSE_CONFIG);
		tegra_vde_writel(vde, 0x00000100, vde->bsev, BSE_INT_ENB);
		tegra_vde_writel(vde, 0x00000000, vde->bsev, 0x98);
		tegra_vde_writel(vde, 0x00000060, vde->bsev, 0x9C);

		memset(vde->iram + 128, 0, macroblocks_nb / 2);
	}

	tegra_setup_frameidx(vde, dpb_frames, ctx->dpb_frames_nb,
			     ctx->pic_width_in_mbs, ctx->pic_height_in_mbs);

	tegra_vde_setup_iram_tables(vde, dpb_frames,
				    ctx->dpb_frames_nb - 1,
				    ctx->dpb_ref_frames_with_earlier_poc_nb);

	/*
	 * The IRAM mapping is write-combine, ensure that CPU buffers have
	 * been flushed at this point.
	 */
	wmb();

	tegra_vde_writel(vde, 0x00000000, vde->bsev, 0x8C);
	tegra_vde_writel(vde, bitstream_data_addr + bitstream_data_size,
			 vde->bsev, 0x54);

	vde->bitstream_data_addr = bitstream_data_addr;

	value = tegra_vde_mbs_size(vde, ctx);

	if (vde->soc->supports_high_profile) {
		value |= ctx->tool_mode << 25;

		tegra_vde_writel(vde,
				 !!ctx->entropy_coding_mode_flag << 0 |
				 !!ctx->monochrome << 1 |
				 !!ctx->transform_8x8_mode_flag << 3,
				 vde->bsev, BSE_CODING_TOOLS);
	}

	tegra_vde_writel(vde, value, vde->bsev, 0x88);

	err = tegra_vde_wait_bsev(vde, false);
	if (err)
		return err;

	if (vde->soc->supports_high_profile)
		err = tegra124_vde_setup_sram(vde, macroblocks_nb);
	else
		err = tegra_vde_setup_sram(vde);
	if (err)
		return err;

	value = 0x00800005;
	value |= tegra_vde_mbs_size(vde, ctx);

	if (vde->soc->supports_high_profile && tegra124_large_frame(ctx))
		value |= BIT(29);

	tegra_vde_writel(vde, value, vde->sxe, 0x10);

	/*
	 * Coding tool mode: 0 baseline, 1 main, 2 high (8x8 transform or
	 * separate Cr QP offset); the older SoCs only know 0 and 1.
	 */
	if (vde->soc->supports_high_profile) {
		/*
		 * As NVIDIA's T124 firmware programs it: level index fixed
		 * at 12, bit 26 set, direct_8x8_inference, !frame_mbs_only
		 * and delta_pic_order_always_zero.
		 */
		value = ctx->tool_mode << 17;
		value |= 12 << 13;
		value |= BIT(26);
		value |= !!ctx->direct_8x8_inference_flag << 23;
		value |= !ctx->frame_mbs_only_flag << 21;
		value |= !!ctx->delta_pic_order_always_zero_flag << 12;
	} else {
		value = !ctx->baseline_profile << 17;
		value |= ctx->level_idc << 13;
	}
	value |= ctx->log2_max_pic_order_cnt_lsb << 7;
	value |= ctx->pic_order_cnt_type << 5;
	value |= ctx->log2_max_frame_num;

	tegra_vde_writel(vde, value, vde->sxe, 0x40);

	value = ctx->pic_init_qp << 25;
	value |= !!(ctx->deblocking_filter_control_present_flag) << 2;
	value |= !!ctx->pic_order_present_flag;
	value |= !!ctx->redundant_pic_cnt_present_flag << 1;

	tegra_vde_writel(vde, value, vde->sxe, 0x44);

	value = ctx->chroma_qp_index_offset;
	value |= ctx->num_ref_idx_l0_active_minus1 << 5;
	value |= ctx->num_ref_idx_l1_active_minus1 << 10;
	value |= !!ctx->constrained_intra_pred_flag << 15;

	if (vde->soc->supports_high_profile) {
		value |= !!ctx->weighted_pred_flag << 17;
		value |= ctx->weighted_bipred_idc << 18;
		value |= !!ctx->entropy_coding_mode_flag << 20;
		value |= !!ctx->transform_8x8_mode_flag << 21;
		value |= ctx->second_chroma_qp_index_offset << 22;
	}

	tegra_vde_writel(vde, value, vde->sxe, 0x48);

	value = 0x0C000000;
	value |= !!(dpb_frames[0].flags & FLAG_B_FRAME) << 24;

	tegra_vde_writel(vde, value, vde->sxe, 0x4C);

	value = 0x03800000;
	value |= bitstream_data_size & tegra_vde_sxe_size_mask(vde);

	tegra_vde_writel(vde, value, vde->sxe, 0x68);

	tegra_vde_writel(vde, bitstream_data_addr, vde->sxe, 0x6C);

	if (vde->soc->supports_ref_pic_marking)
		tegra_vde_writel(vde, vde->secure_bo->dma_addr, vde->sxe, 0x7c);

	value = 0x10000005;
	value |= (ctx->pic_width_in_mbs & 0xff) << 11;
	value |= (ctx->pic_height_in_mbs & 0xff) << 3;

	tegra_vde_writel(vde, value, vde->mbe, 0x80);

	/* Tegra124: the full 9-bit sizes follow for large frames */
	if (vde->soc->supports_high_profile && tegra124_large_frame(ctx))
		tegra_vde_writel(vde, (ctx->pic_width_in_mbs & 0x1ff) << 12 |
				 (ctx->pic_height_in_mbs & 0x1ff), vde->mbe, 0x80);

	value = 0x26800000;
	value |= ctx->level_idc << 4;
	value |= !ctx->baseline_profile << 1;
	value |= !!ctx->direct_8x8_inference_flag;

	/* Tegra124: the frame id of the current picture, as the firmware */
	if (vde->soc->supports_high_profile) {
		value |= !!ctx->weighted_pred_flag << 15;
		value |= ctx->weighted_bipred_idc << 13;
		value |= (dpb_frames[0].hw_id & 0x1f) << 8;
	}

	tegra_vde_writel(vde, value, vde->mbe, 0x80);

	tegra_vde_writel(vde, 0xF4000001, vde->mbe, 0x80);
	tegra_vde_writel(vde, 0x20000000 | dpb_frames[0].hw_id, vde->mbe, 0x80);
	tegra_vde_writel(vde, 0xF4000101, vde->mbe, 0x80);

	value = 0x20000000;
	value |= ctx->chroma_qp_index_offset << 8;

	if (vde->soc->supports_high_profile) {
		value |= ctx->second_chroma_qp_index_offset << 22;
		value |= dpb_frames[0].hw_id << 16 | dpb_frames[0].hw_id;
	}

	tegra_vde_writel(vde, value, vde->mbe, 0x80);

	err = tegra_vde_setup_mbe_frame_idx(vde, dpb_frames,
					    ctx->dpb_frames_nb - 1,
					    ctx->pic_order_cnt_type == 0);
	if (!err && vde->soc->supports_high_profile)
		err = tegra124_vde_setup_mbe_pocs(vde, dpb_frames,
						  ctx->dpb_frames_nb);
	if (err) {
		dev_err(dev, "MBE frames setup failed %d\n", err);
		return err;
	}

	/*
	 * MBE working area in the internal SRAM; on Tegra124 it lives after
	 * the MCE area, 0x9FC would overlap the macroblock map of frames
	 * larger than 1080p.
	 */
	if (vde->soc->supports_high_profile)
		tegra_vde_mbe_set_0xa_reg(vde, 0, 0x00002420);
	else
		tegra_vde_mbe_set_0xa_reg(vde, 0, 0x000009FC);
	tegra_vde_mbe_set_0xa_reg(vde, 2, 0x61DEAD00);
	tegra_vde_mbe_set_0xa_reg(vde, 4, 0x62DEAD00);
	tegra_vde_mbe_set_0xa_reg(vde, 6, 0x63DEAD00);
	tegra_vde_mbe_set_0xa_reg(vde, 8, dpb_frames[0].aux_addr);

	value = 0xFC000000;
	value |= !!(dpb_frames[0].flags & FLAG_B_FRAME) << 2;

	if (!ctx->baseline_profile)
		value |= !!(dpb_frames[0].flags & FLAG_REFERENCE) << 1;

	tegra_vde_writel(vde, value, vde->mbe, 0x80);

	err = tegra_vde_wait_mbe(vde);
	if (err) {
		dev_err(dev, "MBE programming failed %d\n", err);
		return err;
	}

	return 0;
}

static void tegra_vde_decode_frame(struct tegra_vde *vde,
				   unsigned int macroblocks_nb)
{
	reinit_completion(&vde->decode_completion);

	tegra_vde_writel(vde, 0x00000001, vde->bsev, 0x8C);
	tegra_vde_writel(vde, 0x20000000 | (macroblocks_nb - 1),
			 vde->sxe, 0x00);
}

static int tegra_vde_validate_h264_ctx(struct tegra_vde *vde,
				       struct tegra_vde_h264_decoder_ctx *ctx)
{
	struct device *dev = vde->dev;
	if (ctx->dpb_frames_nb == 0 || ctx->dpb_frames_nb > 17) {
		dev_err(dev, "Bad DPB size %u\n", ctx->dpb_frames_nb);
		return -EINVAL;
	}

	if (ctx->level_idc > 15) {
		dev_err(dev, "Bad level value %u\n", ctx->level_idc);
		return -EINVAL;
	}

	if (ctx->pic_init_qp > 52) {
		dev_err(dev, "Bad pic_init_qp value %u\n", ctx->pic_init_qp);
		return -EINVAL;
	}

	if (ctx->log2_max_pic_order_cnt_lsb > 16) {
		dev_err(dev, "Bad log2_max_pic_order_cnt_lsb value %u\n",
			ctx->log2_max_pic_order_cnt_lsb);
		return -EINVAL;
	}

	if (ctx->log2_max_frame_num > 16) {
		dev_err(dev, "Bad log2_max_frame_num value %u\n",
			ctx->log2_max_frame_num);
		return -EINVAL;
	}

	if (ctx->chroma_qp_index_offset > 31) {
		dev_err(dev, "Bad chroma_qp_index_offset value %u\n",
			ctx->chroma_qp_index_offset);
		return -EINVAL;
	}

	if (ctx->pic_order_cnt_type > 2) {
		dev_err(dev, "Bad pic_order_cnt_type value %u\n",
			ctx->pic_order_cnt_type);
		return -EINVAL;
	}

	if (ctx->num_ref_idx_l0_active_minus1 > 15) {
		dev_err(dev, "Bad num_ref_idx_l0_active_minus1 value %u\n",
			ctx->num_ref_idx_l0_active_minus1);
		return -EINVAL;
	}

	if (ctx->num_ref_idx_l1_active_minus1 > 15) {
		dev_err(dev, "Bad num_ref_idx_l1_active_minus1 value %u\n",
			ctx->num_ref_idx_l1_active_minus1);
		return -EINVAL;
	}

	unsigned int max_dim = 127, max_mbs = 8160;

	if (vde->soc->max_mbs_per_dim) {
		max_dim = vde->soc->max_mbs_per_dim;
		max_mbs = vde->soc->max_mbs;
	}

	if (!ctx->pic_width_in_mbs || ctx->pic_width_in_mbs > max_dim) {
		dev_err(dev, "Bad pic_width_in_mbs value %u\n",
			ctx->pic_width_in_mbs);
		return -EINVAL;
	}

	if (!ctx->pic_height_in_mbs || ctx->pic_height_in_mbs > max_dim) {
		dev_err(dev, "Bad pic_height_in_mbs value %u\n",
			ctx->pic_height_in_mbs);
		return -EINVAL;
	}

	if (ctx->pic_width_in_mbs * ctx->pic_height_in_mbs > max_mbs) {
		dev_err(dev, "Too many macroblocks: %ux%u\n",
			ctx->pic_width_in_mbs, ctx->pic_height_in_mbs);
		return -EINVAL;
	}

	return 0;
}

static int tegra_vde_decode_begin(struct tegra_vde *vde,
				  struct tegra_vde_h264_decoder_ctx *ctx,
				  struct tegra_video_frame *dpb_frames,
				  dma_addr_t bitstream_data_addr,
				  size_t bitstream_data_size)
{
	struct device *dev = vde->dev;
	unsigned int macroblocks_nb;
	int err;

	err = down_interruptible(&vde->lock);
	if (err)
		return err;

	err = pm_runtime_resume_and_get(dev);
	if (err < 0)
		goto unlock;

	/*
	 * We rely on the VDE registers reset value, otherwise VDE
	 * causes bus lockup.
	 */
	err = reset_control_assert(vde->rst_mc);
	if (err) {
		dev_err(dev, "DEC start: Failed to assert MC reset: %d\n",
			err);
		goto put_runtime_pm;
	}

	err = reset_control_reset(vde->rst);
	if (err) {
		dev_err(dev, "DEC start: Failed to reset HW: %d\n", err);
		goto put_runtime_pm;
	}

	err = reset_control_deassert(vde->rst_mc);
	if (err) {
		dev_err(dev, "DEC start: Failed to deassert MC reset: %d\n",
			err);
		goto put_runtime_pm;
	}

	macroblocks_nb = ctx->pic_width_in_mbs * ctx->pic_height_in_mbs;

	tegra_vde_clk_scale_begin(vde);

	err = tegra_vde_setup_hw_context(vde, ctx, dpb_frames,
					 bitstream_data_addr,
					 bitstream_data_size,
					 macroblocks_nb);
	if (err)
		goto put_runtime_pm;

	tegra_vde_decode_frame(vde, macroblocks_nb);

	return 0;

put_runtime_pm:
	pm_runtime_put_autosuspend(dev);

unlock:
	up(&vde->lock);

	return err;
}

static void tegra_vde_decode_abort(struct tegra_vde *vde)
{
	struct device *dev = vde->dev;
	int err;

	/*
	 * At first reset memory client to avoid resetting VDE HW in the
	 * middle of DMA which could result into memory corruption or hang
	 * the whole system.
	 */
	err = reset_control_assert(vde->rst_mc);
	if (err)
		dev_err(dev, "DEC end: Failed to assert MC reset: %d\n", err);

	err = reset_control_assert(vde->rst);
	if (err)
		dev_err(dev, "DEC end: Failed to assert HW reset: %d\n", err);

	pm_runtime_put_autosuspend(dev);

	up(&vde->lock);
}

int tegra_vde_decode_end(struct tegra_vde *vde)
{
	unsigned int read_bytes, macroblocks_nb;
	struct device *dev = vde->dev;
	dma_addr_t bsev_ptr;
	long time_left;
	int ret;

	time_left = wait_for_completion_interruptible_timeout(
			&vde->decode_completion, msecs_to_jiffies(1000));
	if (time_left < 0) {
		ret = time_left;
	} else if (time_left == 0) {
		bsev_ptr = tegra_vde_readl(vde, vde->bsev, 0x10);
		macroblocks_nb = tegra_vde_readl(vde, vde->sxe, 0xC8) & 0x1FFF;
		read_bytes = bsev_ptr ? bsev_ptr - vde->bitstream_data_addr : 0;

		dev_err(dev, "Decoding failed: read 0x%X bytes, %u macroblocks parsed\n",
			read_bytes, macroblocks_nb);

		ret = -EIO;
	} else {
		ret = 0;
	}

	tegra_vde_clk_scale_end(vde, ret);
	tegra_vde_decode_abort(vde);

	return ret;
}

static struct vb2_buffer *get_ref_buf(struct tegra_ctx *ctx,
				      struct vb2_v4l2_buffer *dst,
				      unsigned int dpb_idx)
{
	const struct v4l2_h264_dpb_entry *dpb = ctx->h264.decode_params->dpb;
	struct vb2_queue *cap_q = &ctx->fh.m2m_ctx->cap_q_ctx.q;
	struct vb2_buffer *vb = NULL;

	if (dpb[dpb_idx].flags & V4L2_H264_DPB_ENTRY_FLAG_ACTIVE)
		vb = vb2_find_buffer(cap_q, dpb[dpb_idx].reference_ts);

	/*
	 * If a DPB entry is unused or invalid, address of current destination
	 * buffer is returned.
	 */
	if (!vb)
		return &dst->vb2_buf;

	return vb;
}

static int tegra_vde_validate_vb_size(struct tegra_ctx *ctx,
				      struct vb2_buffer *vb,
				      unsigned int plane_id,
				      size_t min_size)
{
	u64 offset = vb->planes[plane_id].data_offset;
	struct device *dev = ctx->vde->dev;

	if (offset + min_size > vb2_plane_size(vb, plane_id)) {
		dev_err(dev, "Too small plane[%u] size %lu @0x%llX, should be at least %zu\n",
			plane_id, vb2_plane_size(vb, plane_id), offset, min_size);
		return -EINVAL;
	}

	return 0;
}

static int tegra_vde_h264_setup_frame(struct tegra_ctx *ctx,
				      struct tegra_vde_h264_decoder_ctx *h264,
				      struct v4l2_h264_reflist_builder *b,
				      struct vb2_buffer *vb,
				      unsigned int ref_id,
				      unsigned int id)
{
	struct v4l2_pix_format_mplane *pixfmt = &ctx->decoded_fmt.fmt.pix_mp;
	struct tegra_m2m_buffer *tb = vb_to_tegra_buf(vb);
	struct tegra_ctx_h264 *h = &ctx->h264;
	struct tegra_vde *vde = ctx->vde;
	struct device *dev = vde->dev;
	unsigned int cstride, lstride;
	unsigned int flags = 0;
	size_t lsize, csize;
	int err, frame_num;

	lsize = h264->pic_width_in_mbs * 16 * h264->pic_height_in_mbs * 16;
	csize = h264->pic_width_in_mbs *  8 * h264->pic_height_in_mbs *  8;
	lstride = pixfmt->plane_fmt[0].bytesperline;
	cstride = pixfmt->plane_fmt[1].bytesperline;

	err = tegra_vde_validate_vb_size(ctx, vb, 0, lsize);
	if (err)
		return err;

	err = tegra_vde_validate_vb_size(ctx, vb, 1, csize);
	if (err)
		return err;

	err = tegra_vde_validate_vb_size(ctx, vb, 2, csize);
	if (err)
		return err;

	if (!tb->aux || tb->aux->size < csize) {
		dev_err(dev, "Too small aux size %zd, should be at least %zu\n",
			tb->aux ? tb->aux->size : -1, csize);
		return -EINVAL;
	}

	vde->frames[id].hw_id = id;

	if (id == 0) {
		frame_num = h->decode_params->frame_num;
		vde->frames[id].ts = vb->timestamp;
		vde->frames[id].top_poc = h->decode_params->top_field_order_cnt;
		vde->frames[id].bottom_poc = h->decode_params->bottom_field_order_cnt;

		if (h->decode_params->nal_ref_idc)
			flags |= FLAG_REFERENCE;
	} else {
		frame_num = b->refs[ref_id].frame_num;
		vde->frames[id].ts = h->decode_params->dpb[ref_id].reference_ts;
		vde->frames[id].top_poc = b->refs[ref_id].top_field_order_cnt;
		vde->frames[id].bottom_poc = b->refs[ref_id].bottom_field_order_cnt;
	}

	if (tb->b_frame)
		flags |= FLAG_B_FRAME;

	vde->frames[id].flags = flags;
	vde->frames[id].y_addr = tb->dma_addr[0];
	vde->frames[id].cb_addr = tb->dma_addr[1];
	vde->frames[id].cr_addr = tb->dma_addr[2];
	vde->frames[id].aux_addr = tb->aux->dma_addr;
	/*
	 * The reference builder gives FrameNumWrap, negative after frame_num
	 * wraps. On Tegra124 the list entry holds it in 18 bits (bit 22 and
	 * up are field flags), as in NVIDIA's firmware.
	 */
	if (vde->soc->supports_high_profile)
		vde->frames[id].frame_num = frame_num & 0x3ffff;
	else
		vde->frames[id].frame_num = frame_num & 0x7fffff;
	vde->frames[id].luma_atoms_pitch = lstride / VDE_ATOM;
	vde->frames[id].chroma_atoms_pitch = cstride / VDE_ATOM;

	return 0;
}

/*
 * Tegra124: give every picture a frame id that stays the same for as long
 * as the picture is in the DPB, as NVIDIA's firmware does with its DPB slot
 * numbers. The hardware records the references of a picture by frame id in
 * the picture's colocated (aux) data; temporal direct prediction from that
 * picture maps them to the current reference list by frame id again, so
 * renumbering the frames for every picture makes it predict from the wrong
 * reference whenever the order of the lists changes (B-pyramid with several
 * references).
 */
static int tegra_vde_h264_assign_slots(struct tegra_ctx *ctx,
				       struct tegra_vde_h264_decoder_ctx *h264)
{
	const struct v4l2_h264_dpb_entry *dpb = ctx->h264.decode_params->dpb;
	struct tegra_ctx_h264 *h = &ctx->h264;
	struct tegra_vde *vde = ctx->vde;
	struct tegra_video_frame *frame;
	unsigned int i, s;
	u32 keep = 0;

	/* keep the ids of the pictures still in the DPB */
	for (s = 0; s < TEGRA_VDE_H264_SLOTS; s++) {
		if (!(h->slot_used & BIT(s)) || h->slot_ts[s] == vde->frames[0].ts)
			continue;

		for (i = 0; i < ARRAY_SIZE(h->decode_params->dpb); i++) {
			if ((dpb[i].flags & V4L2_H264_DPB_ENTRY_FLAG_ACTIVE) &&
			    dpb[i].reference_ts == h->slot_ts[s]) {
				keep |= BIT(s);
				break;
			}
		}
	}

	h->slot_used = keep;

	for (i = 0; i < h264->dpb_frames_nb; i++) {
		frame = &vde->frames[i];

		/* the same picture twice in the list (missing reference) */
		for (s = 0; s < TEGRA_VDE_H264_SLOTS; s++)
			if (i && (h->slot_used & BIT(s)) &&
			    h->slot_ts[s] == frame->ts)
				break;

		if (s == TEGRA_VDE_H264_SLOTS) {
			s = ffz(h->slot_used);
			if (s >= TEGRA_VDE_H264_SLOTS)
				return -EINVAL;

			h->slot_used |= BIT(s);
			h->slot_ts[s] = frame->ts;
		}

		frame->hw_id = s;
	}

	return 0;
}

static int tegra_vde_h264_setup_frames(struct tegra_ctx *ctx,
				       struct tegra_vde_h264_decoder_ctx *h264)
{
	struct vb2_v4l2_buffer *src = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx);
	struct vb2_v4l2_buffer *dst = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);
	const struct v4l2_h264_dpb_entry *dpb = ctx->h264.decode_params->dpb;
	struct tegra_m2m_buffer *tb = vb_to_tegra_buf(&dst->vb2_buf);
	struct tegra_ctx_h264 *h = &ctx->h264;
	struct v4l2_h264_reflist_builder b;
	struct v4l2_h264_reference *dpb_id;
	struct h264_reflists reflists;
	struct vb2_buffer *ref;
	unsigned int i;
	int err;

	/*
	 * Tegra hardware requires information about frame's type, assuming
	 * that frame consists of the same type slices. Userspace must tag
	 * frame's type appropriately.
	 *
	 * Decoding of a non-uniform frames isn't supported by hardware and
	 * require software preprocessing that we don't implement. Decoding
	 * is expected to fail in this case. Such video streams are rare in
	 * practice, so not a big deal.
	 *
	 * If userspace doesn't tell us frame's type, then we will try decode
	 * as-is.
	 */
	v4l2_m2m_buf_copy_metadata(src, dst);

	if (h->decode_params->flags & V4L2_H264_DECODE_PARAM_FLAG_BFRAME)
		tb->b_frame = true;
	else
		tb->b_frame = false;

	err = tegra_vde_h264_setup_frame(ctx, h264, NULL, &dst->vb2_buf, 0,
					 h264->dpb_frames_nb++);
	if (err)
		return err;

	if (!(h->decode_params->flags & (V4L2_H264_DECODE_PARAM_FLAG_PFRAME |
					 V4L2_H264_DECODE_PARAM_FLAG_BFRAME)))
		goto assign_ids;

	v4l2_h264_init_reflist_builder(&b, h->decode_params, h->sps, dpb);

	if (h->decode_params->flags & V4L2_H264_DECODE_PARAM_FLAG_BFRAME) {
		v4l2_h264_build_b_ref_lists(&b, reflists.b0, reflists.b1);
		dpb_id = reflists.b0;
	} else {
		v4l2_h264_build_p_ref_list(&b, reflists.p);
		dpb_id = reflists.p;
	}

	for (i = 0; i < b.num_valid; i++) {
		int dpb_idx = dpb_id[i].index;

		ref = get_ref_buf(ctx, dst, dpb_idx);

		err = tegra_vde_h264_setup_frame(ctx, h264, &b, ref, dpb_idx,
						 h264->dpb_frames_nb++);
		if (err)
			return err;

		if (b.refs[dpb_idx].top_field_order_cnt < b.cur_pic_order_count)
			h264->dpb_ref_frames_with_earlier_poc_nb++;
	}

assign_ids:
	if (ctx->vde->soc->supports_high_profile)
		return tegra_vde_h264_assign_slots(ctx, h264);

	return 0;
}

static unsigned int to_tegra_vde_h264_level_idc(unsigned int level_idc)
{
	switch (level_idc) {
	case 11:
		return 2;
	case 12:
		return 3;
	case 13:
		return 4;
	case 20:
		return 5;
	case 21:
		return 6;
	case 22:
		return 7;
	case 30:
		return 8;
	case 31:
		return 9;
	case 32:
		return 10;
	case 40:
		return 11;
	case 41:
		return 12;
	case 42:
		return 13;
	case 50:
		return 14;
	default:
		break;
	}

	return 15;
}

static int tegra_vde_h264_setup_context(struct tegra_ctx *ctx,
					struct tegra_vde_h264_decoder_ctx *h264)
{
	struct tegra_ctx_h264 *h = &ctx->h264;
	struct tegra_vde *vde = ctx->vde;
	int err;

	memset(h264, 0, sizeof(*h264));
	memset(vde->frames, 0, sizeof(vde->frames));

	tegra_vde_prepare_control_data(ctx, V4L2_CID_STATELESS_H264_DECODE_PARAMS);
	tegra_vde_prepare_control_data(ctx, V4L2_CID_STATELESS_H264_SPS);
	tegra_vde_prepare_control_data(ctx, V4L2_CID_STATELESS_H264_PPS);

	/*
	 * Tegra20/30: CABAC unsupported by hardware, requires software
	 * preprocessing. Tegra124 decodes CABAC and the High profile tools,
	 * except custom scaling matrices (not implemented yet).
	 */
	if (!vde->soc->supports_high_profile) {
		if (h->pps->flags & V4L2_H264_PPS_FLAG_ENTROPY_CODING_MODE)
			return -EOPNOTSUPP;
	} else {
		if (h->pps->flags & V4L2_H264_PPS_FLAG_SCALING_MATRIX_PRESENT)
			return -EOPNOTSUPP;

		if (h->sps->chroma_format_idc > 1 ||
		    h->sps->bit_depth_luma_minus8 ||
		    h->sps->bit_depth_chroma_minus8)
			return -EOPNOTSUPP;

		if (h->pps->flags & V4L2_H264_PPS_FLAG_ENTROPY_CODING_MODE)
			h264->entropy_coding_mode_flag = 1;

		if (h->pps->flags & V4L2_H264_PPS_FLAG_TRANSFORM_8X8_MODE)
			h264->transform_8x8_mode_flag = 1;

		if (h->pps->flags & V4L2_H264_PPS_FLAG_WEIGHTED_PRED)
			h264->weighted_pred_flag = 1;

		h264->weighted_bipred_idc = h->pps->weighted_bipred_idc & 3;
		h264->second_chroma_qp_index_offset =
			h->pps->second_chroma_qp_index_offset & 0x1f;
		h264->monochrome = h->sps->chroma_format_idc == 0;

		if (h->sps->flags & V4L2_H264_SPS_FLAG_FRAME_MBS_ONLY)
			h264->frame_mbs_only_flag = 1;

		if (h->sps->flags & V4L2_H264_SPS_FLAG_DELTA_PIC_ORDER_ALWAYS_ZERO)
			h264->delta_pic_order_always_zero_flag = 1;

		if (h->pps->flags & V4L2_H264_PPS_FLAG_REDUNDANT_PIC_CNT_PRESENT)
			h264->redundant_pic_cnt_present_flag = 1;

		if (h->sps->profile_idc == 66)
			h264->tool_mode = 0;
		else if (h264->transform_8x8_mode_flag ||
			 h->pps->second_chroma_qp_index_offset !=
			 h->pps->chroma_qp_index_offset)
			h264->tool_mode = 2;
		else
			h264->tool_mode = 1;
	}

	if (h->decode_params->flags & V4L2_H264_DECODE_PARAM_FLAG_FIELD_PIC)
		return -EOPNOTSUPP;

	if (h->sps->profile_idc == 66)
		h264->baseline_profile = 1;

	if (h->sps->flags & V4L2_H264_SPS_FLAG_DIRECT_8X8_INFERENCE)
		h264->direct_8x8_inference_flag = 1;

	if (h->pps->flags & V4L2_H264_PPS_FLAG_CONSTRAINED_INTRA_PRED)
		h264->constrained_intra_pred_flag = 1;

	if (h->pps->flags & V4L2_H264_PPS_FLAG_DEBLOCKING_FILTER_CONTROL_PRESENT)
		h264->deblocking_filter_control_present_flag = 1;

	if (h->pps->flags & V4L2_H264_PPS_FLAG_BOTTOM_FIELD_PIC_ORDER_IN_FRAME_PRESENT)
		h264->pic_order_present_flag = 1;

	h264->level_idc				= to_tegra_vde_h264_level_idc(h->sps->level_idc);
	h264->log2_max_pic_order_cnt_lsb	= h->sps->log2_max_pic_order_cnt_lsb_minus4 + 4;
	h264->log2_max_frame_num		= h->sps->log2_max_frame_num_minus4 + 4;
	h264->pic_order_cnt_type		= h->sps->pic_order_cnt_type;
	h264->pic_width_in_mbs			= h->sps->pic_width_in_mbs_minus1 + 1;
	h264->pic_height_in_mbs			= h->sps->pic_height_in_map_units_minus1 + 1;

	h264->num_ref_idx_l0_active_minus1	= h->pps->num_ref_idx_l0_default_active_minus1;
	h264->num_ref_idx_l1_active_minus1	= h->pps->num_ref_idx_l1_default_active_minus1;
	h264->chroma_qp_index_offset		= h->pps->chroma_qp_index_offset & 0x1f;
	h264->pic_init_qp			= h->pps->pic_init_qp_minus26 + 26;

	err = tegra_vde_h264_setup_frames(ctx, h264);
	if (err)
		return err;

	err = tegra_vde_validate_h264_ctx(vde, h264);
	if (err)
		return err;

	return 0;
}

int tegra_vde_h264_decode_run(struct tegra_ctx *ctx)
{
	struct vb2_v4l2_buffer *src = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx);
	struct tegra_m2m_buffer *bitstream = vb_to_tegra_buf(&src->vb2_buf);
	size_t bitstream_size = vb2_get_plane_payload(&src->vb2_buf, 0);
	struct tegra_vde_h264_decoder_ctx h264;
	struct tegra_vde *vde = ctx->vde;
	int err;

	if (bitstream_size > tegra_vde_sxe_size_mask(vde)) {
		dev_err(vde->dev, "Too large coded frame: %zu bytes\n",
			bitstream_size);
		return -EINVAL;
	}

	err = tegra_vde_h264_setup_context(ctx, &h264);
	if (err)
		return err;

	err = tegra_vde_decode_begin(vde, &h264, vde->frames,
				     bitstream->dma_addr[0],
				     bitstream_size);
	if (err)
		return err;

	return 0;
}

int tegra_vde_h264_decode_wait(struct tegra_ctx *ctx)
{
	return tegra_vde_decode_end(ctx->vde);
}
