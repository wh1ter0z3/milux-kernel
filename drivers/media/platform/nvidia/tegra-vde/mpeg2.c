// SPDX-License-Identifier: GPL-2.0+
/*
 * NVIDIA Tegra124 Video decoder driver: MPEG-2
 *
 * The register sequence follows what NVIDIA's AVP firmware programs for a
 * whole-picture MPEG-2 decode on Tegra124: the hardware parses the slices
 * itself, the driver only sets up the sequence and picture parameters, the
 * quantiser matrices and the reference frames.
 */

#include <linux/iopoll.h>
#include <linux/pm_runtime.h>
#include <linux/reset.h>

#include "vde.h"

static const u8 mpeg2_zigzag[64] = {
	 0,  1,  8, 16,  9,  2,  3, 10, 17, 24, 32, 25, 18, 11,  4,  5,
	12, 19, 26, 33, 40, 48, 41, 34, 27, 20, 13,  6,  7, 14, 21, 28,
	35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23, 30, 37, 44, 51,
	58, 59, 52, 45, 38, 31, 39, 46, 53, 60, 61, 54, 47, 55, 62, 63,
};

struct tegra_mpeg2_frame {
	dma_addr_t y, cb, cr;
	u32 luma_atoms_pitch, chroma_atoms_pitch;
};

static void tegra_mpeg2_frame(struct tegra_ctx *ctx, struct vb2_buffer *vb,
			      struct tegra_mpeg2_frame *f)
{
	struct v4l2_pix_format_mplane *pixfmt = &ctx->decoded_fmt.fmt.pix_mp;
	struct tegra_m2m_buffer *tb = vb_to_tegra_buf(vb);

	f->y = tb->dma_addr[0];
	f->cb = tb->dma_addr[1];
	f->cr = tb->dma_addr[2];
	f->luma_atoms_pitch = pixfmt->plane_fmt[0].bytesperline / VDE_ATOM;
	f->chroma_atoms_pitch = pixfmt->plane_fmt[1].bytesperline / VDE_ATOM;
}

/* FRAMEID slot: 0 current, 1 forward, 2 backward reference */
static void tegra_mpeg2_frameid(struct tegra_vde *vde,
				const struct tegra_mpeg2_frame *f,
				unsigned int id, u32 mbs_height)
{
	tegra_vde_writel(vde, f->y >> 8 | BIT(31), vde->frameid, 0x000 + id * 4);
	tegra_vde_writel(vde, f->cb >> 8, vde->frameid, 0x100 + id * 4);
	tegra_vde_writel(vde, f->cr >> 8, vde->frameid, 0x180 + id * 4);
	tegra_vde_writel(vde, f->luma_atoms_pitch << 16 | mbs_height,
			 vde->frameid, 0x080 + id * 4);
	tegra_vde_writel(vde, f->chroma_atoms_pitch << 6 | 1,
			 vde->frameid, 0x280 + id * 4);
}

static struct vb2_buffer *tegra_mpeg2_ref(struct tegra_ctx *ctx,
					  struct vb2_v4l2_buffer *dst, u64 ts)
{
	struct vb2_queue *cap_q = &ctx->fh.m2m_ctx->cap_q_ctx.q;
	struct vb2_buffer *vb = vb2_find_buffer(cap_q, ts);

	return vb ? vb : &dst->vb2_buf;
}

static int tegra_mpeg2_setup(struct tegra_ctx *ctx, dma_addr_t bs_addr,
			     size_t bs_size)
{
	const struct v4l2_ctrl_mpeg2_sequence *seq = ctx->mpeg2.sequence;
	const struct v4l2_ctrl_mpeg2_picture *pic = ctx->mpeg2.picture;
	const struct v4l2_ctrl_mpeg2_quantisation *q = ctx->mpeg2.quantisation;
	struct vb2_v4l2_buffer *dst = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);
	struct tegra_vde *vde = ctx->vde;
	struct tegra_mpeg2_frame frames[3];
	unsigned int w = DIV_ROUND_UP(seq->horizontal_size, 16);
	unsigned int h = DIV_ROUND_UP(seq->vertical_size, 16);
	bool large = w > 128 || h > 128;
	u32 size, value, f00, f01, f10, f11, *qm;
	unsigned int i;
	int err;

	f00 = pic->f_code[0][0] & 0xf;
	f01 = pic->f_code[0][1] & 0xf;
	f10 = pic->f_code[1][0] & 0xf;
	f11 = pic->f_code[1][1] & 0xf;

	/* frames: current, forward and backward reference */
	tegra_mpeg2_frame(ctx, &dst->vb2_buf, &frames[0]);
	frames[1] = frames[0];
	frames[2] = frames[0];
	if (pic->picture_coding_type != V4L2_MPEG2_PIC_CODING_TYPE_I)
		tegra_mpeg2_frame(ctx, tegra_mpeg2_ref(ctx, dst,
				  pic->forward_ref_ts), &frames[1]);
	if (pic->picture_coding_type == V4L2_MPEG2_PIC_CODING_TYPE_B)
		tegra_mpeg2_frame(ctx, tegra_mpeg2_ref(ctx, dst,
				  pic->backward_ref_ts), &frames[2]);

	/* engine set-up for MPEG-2 */
	tegra_vde_set_bits(vde, 0x000A, vde->sxe, 0xF0);
	tegra_vde_set_bits(vde, 0x000B, vde->bsev, CMDQUE_CONTROL);
	tegra_vde_set_bits(vde, 0x8002, vde->mbe, 0x50);
	tegra_vde_set_bits(vde, 0x000A, vde->mbe, 0xA0);
	tegra_vde_set_bits(vde, 0x000A, vde->ppe, 0x14);
	tegra_vde_set_bits(vde, 0x000A, vde->ppe, 0x28);
	tegra_vde_set_bits(vde, 0x0A00, vde->mce, 0x08);
	tegra_vde_set_bits(vde, 0x000A, vde->tfe, 0x00);
	tegra_vde_set_bits(vde, 0x0005, vde->vdma, 0x04);

	tegra_vde_writel(vde, 0x00000100, vde->bsev, 0x40);
	tegra_vde_writel(vde, 0x00000075, vde->sxe, 0x08);
	tegra_vde_writel(vde, 0x00000002, vde->frameid, 0x200);
	tegra_vde_writel(vde, 0x00004010 | VDE_BL_BLOCK_HEIGHT_LOG2 << 10,
			 vde->vdma, 0x00);
	tegra_vde_writel(vde, 0x00000000, vde->bsev, 0x8C);
	value = tegra_vde_readl(vde, vde->bsev, CMDQUE_CONTROL) & 0xf00;
	tegra_vde_writel(vde, value | 2, vde->bsev, CMDQUE_CONTROL);
	tegra_vde_writel(vde, 0x00000000, vde->mbe, 0xB0);
	tegra_vde_writel(vde, 0x00000000, vde->bsev, 0x1A0);
	tegra_vde_writel(vde, 0x00000001, vde->bsev, 0x28);
	tegra_vde_writel(vde, 0x00000002, vde->tfe, 0x04);
	tegra_vde_writel(vde, 0x00000402, vde->mbe, 0x84);
	tegra_vde_set_bits(vde, 0x30001, vde->mce, 0x08);
	tegra_vde_writel(vde, 0x00000001, vde->vdma, 0x1C);

	/* sequence */
	size = (w & 0xff) << 11 | (h & 0xff) << 3 | (w >> 8 & 1) << 28 |
	       (h >> 8 & 1) << 27;
	tegra_vde_writel(vde, size, vde->bsev, 0x88);
	tegra_vde_writel(vde, size | large << 29 | 2, vde->sxe, 0x10);
	tegra_vde_writel(vde, 0x000000C0, vde->bsev, 0x1C0);

	/* bitstream */
	tegra_vde_writel(vde, 0x0000050A, vde->bsev, BSE_CONFIG);
	tegra_vde_writel(vde, bs_addr + bs_size, vde->bsev, 0x54);
	tegra_vde_set_bits(vde, 0x100, vde->bsev, 0x40);

	if (large) {
		tegra_vde_writel(vde, 3, vde->bsev, 0x28);
		tegra_vde_writel(vde, 3, vde->mbe, 0x3C);
		tegra_vde_writel(vde, 7, vde->mce, 0x64);
		tegra_vde_writel(vde, 3, vde->ppe, 0x40);
	}

	value = 0x10000000 | (w & 0xff) << 11 | (h & 0xff) << 3 | 2;
	tegra_vde_writel(vde, value, vde->mbe, 0x80);
	if (large)
		tegra_vde_writel(vde, (w & 0x1ff) << 12 | (h & 0x1ff),
				 vde->mbe, 0x80);
	tegra_vde_writel(vde, 0xF4000000 | (large + 1), vde->mbe, 0x80);
	tegra_vde_writel(vde, value, vde->mbe, 0x80);
	if (large)
		tegra_vde_writel(vde, (w & 0x1ff) << 12 | (h & 0x1ff),
				 vde->mbe, 0x80);

	/*
	 * intra and non-intra quantiser matrices to SRAM 0x1000, in raster
	 * order (the uAPI gives them in zigzag order)
	 */
	qm = vde->iram;
	for (i = 0; i < 64; i++) {
		u8 *b = (u8 *)qm;
		unsigned int k = mpeg2_zigzag[i];

		b[k] = q->intra_quantiser_matrix[i];
		b[64 + k] = q->non_intra_quantiser_matrix[i];
	}
	wmb();
	err = tegra_vde_push_to_bsev_icmdqueue(vde, 0x80000020, false);
	if (!err)
		err = tegra_vde_push_to_bsev_icmdqueue(vde, 0x10000000 |
				((vde->iram_lists_addr >> 2) & 0xFFFF), true);
	if (!err)
		err = tegra_vde_push_to_bsev_icmdqueue(vde, 0x56804000, false);
	if (err)
		return err;

	/*
	 * picture: the bitstream engine applies the coefficient scan and the
	 * quantiser scale mapping, so alternate_scan and q_scale_type go to
	 * BSEV 0xB4 next to the intra VLC table and DC precision
	 */
	value = (pic->intra_dc_precision & 3) |
		!!(pic->flags & V4L2_MPEG2_PIC_FLAG_INTRA_VLC) << 2 |
		!!(pic->flags & V4L2_MPEG2_PIC_FLAG_ALT_SCAN) << 3 |
		!!(pic->flags & V4L2_MPEG2_PIC_FLAG_Q_SCALE_TYPE) << 6 |
		0x30;
	tegra_vde_writel(vde, value, vde->bsev, 0xB4);
	tegra_vde_writel(vde, 0x00000002, vde->bsev, 0x1A0);
	tegra_vde_writel(vde, 0x00000000, vde->sxe, 0x104);

	value = (pic->picture_coding_type & 7) | f00 << 3 | f01 << 7 |
		f10 << 11 | f11 << 15 | (pic->picture_structure & 3) << 19 |
		!!(pic->flags & V4L2_MPEG2_PIC_FLAG_FRAME_PRED_DCT) << 21 |
		!!(pic->flags & V4L2_MPEG2_PIC_FLAG_CONCEALMENT_MV) << 22 |
		!large << 23 | 0x01000000;
	tegra_vde_writel(vde, value, vde->sxe, 0x100);

	tegra_vde_writel(vde, 0x03800000 |
			 (bs_size & tegra_vde_sxe_size_mask(vde)),
			 vde->sxe, 0x68);
	tegra_vde_writel(vde, bs_addr, vde->sxe, 0x6C);
	tegra_vde_writel(vde, 0x00000000, vde->sxe, 0xDC);

	value = 0x20200000 |
		f00 << 15 | f01 << 11 | f10 << 7 | f11 << 3 |
		(pic->picture_structure & 3) << 1 |
		!!(pic->flags & V4L2_MPEG2_PIC_FLAG_CONCEALMENT_MV);
	tegra_vde_writel(vde, value, vde->mbe, 0x80);
	tegra_vde_writel(vde, 0x00000000, vde->mbe, 0xB0);
	tegra_vde_writel(vde, 0x00000000, vde->mbe, 0xD4);
	tegra_vde_writel(vde, 0xFC000000, vde->mbe, 0x80);
	tegra_vde_mbe_set_0xa_reg(vde, 4, vde->mpeg2_bo->dma_addr);
	tegra_vde_mbe_set_0xa_reg(vde, 0, 0);
	tegra_vde_mbe_set_0xa_reg(vde, 2, 0x400);
	err = tegra_vde_wait_mbe(vde);
	if (err)
		return err;

	tegra_vde_writel(vde, 0xF4000001, vde->mbe, 0x80);
	tegra_vde_writel(vde, 0x20000000 | (pic->picture_structure & 3) << 6,
			 vde->mbe, 0x80);
	tegra_vde_writel(vde, 0x08000C00, vde->mce, 0x10);
	tegra_vde_writel(vde, 0xF4000000 | (large + 1), vde->mbe, 0x80);
	tegra_vde_writel(vde, 0x70800C00, vde->mbe, 0x80);

	for (i = 0; i < 3; i++)
		tegra_mpeg2_frameid(vde, &frames[i], i, h);

	value = 0x20008080 | (pic->picture_coding_type & 3) << 23;
	tegra_vde_writel(vde, value, vde->mbe, 0x80);
	tegra_vde_writel(vde, 0xFFFFFFFF, vde->sxe, 0x0C);

	return tegra_vde_wait_mbe(vde);
}

int tegra_vde_mpeg2_decode_run(struct tegra_ctx *ctx)
{
	struct vb2_v4l2_buffer *src = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx);
	struct vb2_v4l2_buffer *dst = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);
	struct tegra_m2m_buffer *bitstream = vb_to_tegra_buf(&src->vb2_buf);
	size_t bs_size = vb2_get_plane_payload(&src->vb2_buf, 0);
	struct tegra_vde *vde = ctx->vde;
	struct device *dev = vde->dev;
	int err;

	tegra_vde_prepare_control_data(ctx, V4L2_CID_STATELESS_MPEG2_SEQUENCE);
	tegra_vde_prepare_control_data(ctx, V4L2_CID_STATELESS_MPEG2_PICTURE);
	tegra_vde_prepare_control_data(ctx, V4L2_CID_STATELESS_MPEG2_QUANTISATION);

	if (!ctx->mpeg2.sequence || !ctx->mpeg2.picture ||
	    !ctx->mpeg2.quantisation)
		return -EINVAL;

	/* frame pictures only for now (progressive or interlaced) */
	if (ctx->mpeg2.picture->picture_structure != V4L2_MPEG2_PIC_FRAME)
		return -EOPNOTSUPP;

	if (ctx->mpeg2.sequence->chroma_format != 1)
		return -EOPNOTSUPP;

	if (bs_size > tegra_vde_sxe_size_mask(vde)) {
		dev_err(dev, "Too large coded frame: %zu bytes\n", bs_size);
		return -EINVAL;
	}

	v4l2_m2m_buf_copy_metadata(src, dst);

	err = down_interruptible(&vde->lock);
	if (err)
		return err;

	err = pm_runtime_resume_and_get(dev);
	if (err < 0)
		goto unlock;

	err = reset_control_assert(vde->rst_mc);
	if (!err)
		err = reset_control_reset(vde->rst);
	if (!err)
		err = reset_control_deassert(vde->rst_mc);
	if (err)
		goto put_runtime_pm;

	tegra_vde_clk_scale_begin(vde);

	err = tegra_mpeg2_setup(ctx, bitstream->dma_addr[0], bs_size);
	if (err)
		goto put_runtime_pm;

	vde->bitstream_data_addr = bitstream->dma_addr[0];
	reinit_completion(&vde->decode_completion);
	tegra_vde_writel(vde, 0x00000001, vde->bsev, 0x8C);
	tegra_vde_writel(vde, 0x2001FFFE, vde->sxe, 0x00);

	return 0;

put_runtime_pm:
	pm_runtime_put_autosuspend(dev);
unlock:
	up(&vde->lock);

	return err;
}

int tegra_vde_mpeg2_decode_wait(struct tegra_ctx *ctx)
{
	return tegra_vde_decode_end(ctx->vde);
}
