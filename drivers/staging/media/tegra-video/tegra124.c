// SPDX-License-Identifier: GPL-2.0-only
/*
 * Tegra124 VI ("VI2") and CSI SoC data and operations.
 *
 * Based on tegra210.c (Copyright (C) 2020 NVIDIA CORPORATION).
 *
 * The Tegra124 VI_CSI_n channel registers have the Tegra210 layout. The CSI
 * differs: one block at VI + 0x838 with two pixel parsers (PP A, PP B) and
 * five CIL bricks (A..E), fixed sync point condition numbers, and CIL E (the
 * one-lane port) feeding PP B and VI channel 1. Register offsets and the
 * receiver programming follow the Tegra K1 TRM (26.16 CSI, 28 VI), NVIDIA's
 * L4T Tegra124 VI2 driver (soc_camera/tegra_camera/vi2.c, GPL-2.0) and the
 * Mi Pad 1 VI2/CSI-E bring-up by Pisces-Moze (GPL-2.0).
 *
 * Optionally (module parameter "isp" and an "nvidia,isp" phandle on the VI
 * node) the channels capture through the Tegra124 ISP and deliver YUV 4:2:0.
 * The VI-side routing values are the stock camera's (our trace of the stock
 * MIUI camera: IMAGE_DEF, RGB2Y, ISPINTF_CONFIG, VI_CFG_DVFS by method).
 */
#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/kthread.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/slab.h>

#include <media/v4l2-mediabus.h>
#include <media/videobuf2-v4l2.h>

#include "host1x-compat.h"
#include "csi.h"
#include "vi.h"
#include "tegra124-isp.h"

#define TEGRA124_MIN_WIDTH	32U
#define TEGRA124_MAX_WIDTH	32768U
#define TEGRA124_MIN_HEIGHT	32U
#define TEGRA124_MAX_HEIGHT	32768U

#define SURFACE_ALIGN_BYTES	64

#define TEGRA_VI_SYNCPT_WAIT_TIMEOUT			msecs_to_jiffies(200)

/* VI registers */
#define TEGRA_VI_CFG_VI_INCR_SYNCPT			0x000
#define   VI_CFG_VI_INCR_SYNCPT_COND(x)			(((x) & 0xff) << 8)
/* fixed condition numbers on Tegra124 (Tegra210 uses a formula) */
#define   T124_VI_PP_FRAME_START(pp)			((pp) ? 10 : 9)
#define   T124_VI_MW_ACK_DONE(pp)			((pp) ? 7 : 6)
/* condition 15 (TRM 28.5.1: VI_ISPB_DONE), as the stock camera arms it on VI_CSI_1 (diagnostics only) */
#define   T124_VI_FRAME_END				0xf
#define TEGRA_VI_CFG_VI_INCR_SYNCPT_CNTRL		0x004
#define   VI_INCR_SYNCPT_NO_STALL			BIT(8)
#define TEGRA_VI_CFG_VI_INCR_SYNCPT_ERROR		0x008
#define TEGRA_VI_CFG_CG_CTRL				0x0b8
#define   VI_CG_2ND_LEVEL_EN				0x1
#define TEGRA_VI_CFG_DVFS				0x0f0
#define   T124_VI_DVFS_ISP				0x10100010 /* stock, ISP path */

/* VI_CSI_n registers (n = 0, 1), same layout as Tegra210 */
#define TEGRA124_VI_CSI_BASE(x)				(0x100 + (x) * 0x100)
#define TEGRA_VI_CSI_SW_RESET				0x000
#define TEGRA_VI_CSI_SINGLE_SHOT			0x004
#define   SINGLE_SHOT_CAPTURE				0x1
#define TEGRA_VI_CSI_SINGLE_SHOT_STATE_UPDATE		0x008
#define TEGRA_VI_CSI_IMAGE_DEF				0x00c
#define   BYPASS_PXL_TRANSFORM_OFFSET			24
#define   IMAGE_DEF_FORMAT_OFFSET			16
#define   IMAGE_DEF_DEST_MEM				0x1
#define TEGRA_VI_CSI_RGB2Y_CTRL				0x010
#define   T124_RGB2Y_ISP				0x001c984c /* stock, ISP path */
#define TEGRA_VI_CSI_MEM_TILING				0x014
#define TEGRA_VI_CSI_IMAGE_SIZE				0x018
#define   IMAGE_SIZE_HEIGHT_OFFSET			16
#define TEGRA_VI_CSI_IMAGE_SIZE_WC			0x01c
#define TEGRA_VI_CSI_IMAGE_DT				0x020
#define TEGRA_VI_CSI_SURFACE0_OFFSET_MSB		0x024
#define TEGRA_VI_CSI_SURFACE0_OFFSET_LSB		0x028
#define TEGRA_VI_CSI_SURFACE0_STRIDE			0x054
#define TEGRA_VI_CSI_ISPINTF_CONFIG			0x064
#define   ISPINTF_CONFIG_ENABLE				0x3
#define TEGRA_VI_CSI_ERROR_STATUS			0x084

/*
 * CSI registers, relative to the csi@838 node (VI + 0x838).
 * Pixel parser A at 0x000, B at 0x034.
 */
#define T124_CSI_PP_A					0x000
#define T124_CSI_PP_B					0x034
#define TEGRA_CSI_INPUT_STREAM_CONTROL			0x000
#define   CSI_SKIP_PACKET_THRESHOLD(x)			((x) << 16)
#define TEGRA_CSI_PIXEL_STREAM_CONTROL0			0x004
/*
 * header sent, data identifier, word count from header, CRC check, word
 * count check, output format "store", header EC disabled, frame pad "no pad";
 * bits 3:0 select the stream source (0 = CSI A, 1 = CSI B/E). The vendor
 * value has no line padding field set (Tegra210 sets PAD_LINE_NOPAD).
 */
#define   T124_PP_CONTROL0				0x280301f0
#define TEGRA_CSI_PIXEL_STREAM_CONTROL1			0x008
#define   T124_PP_CONTROL1				0x11
#define TEGRA_CSI_PIXEL_STREAM_GAP			0x00c
#define   PP_FRAME_MIN_GAP(x)				((x) << 16)
#define TEGRA_CSI_PIXEL_STREAM_PP_COMMAND		0x010
#define   CSI_PP_ENABLE					0x1
#define   CSI_PP_DISABLE				0x2
#define   CSI_PP_RST					0x3
#define   CSI_PP_SINGLE_SHOT_ENABLE			BIT(2)
#define   CSI_PP_START_MARKER_FRAME_MAX(x)		((x) << 12)
#define TEGRA_CSI_PIXEL_STREAM_EXPECTED_FRAME		0x014
#define TEGRA_CSI_PIXEL_PARSER_INTERRUPT_MASK		0x018
#define TEGRA_CSI_PIXEL_PARSER_STATUS			0x01c
#define TEGRA_CSI_PP_SW_SENSOR_RESET			0x020

/* VI + 0x908: one command register for all five CIL bricks */
#define T124_CSI_PHY_CIL_COMMAND			0x0d0
#define   T124_PHY_AB_MASK				GENMASK(15, 0)
#define   T124_PHY_CDE_MASK				GENMASK(31, 16)
#define   T124_PHY_A_ENABLE				0x0001
#define   T124_PHY_A_DISABLE				0x0002
#define   T124_PHY_B_ENABLE				0x0100
#define   T124_PHY_B_DISABLE				0x0200
/* CIL C and D disabled (2 << 16, 2 << 24), E enabled (1 << 28) / disabled */
#define   T124_PHY_E_ENABLE				0x12020000
#define   T124_PHY_E_DISABLE				0x22020000

/* CIL bricks, relative to VI + 0x838 */
#define T124_CSI_CIL_A					0x0f4
#define T124_CSI_CIL_B					0x128
#define T124_CSI_CIL_C					0x15c
#define T124_CSI_CIL_D					0x190
#define T124_CSI_CIL_E					0x1d0
#define TEGRA_CSI_CIL_PAD_CONFIG0			0x000
#define   BRICK_CLOCK_A_4X				BIT(16)
#define TEGRA_CSI_CIL_PHY_CONTROL			0x008
#define   T124_CIL_PHY_CONTROL				0x09 /* THS settle 9, vendor value */
#define TEGRA_CSI_CIL_INTERRUPT_MASK			0x00c
#define TEGRA_CSI_CIL_STATUS				0x010
#define TEGRA_CSI_CILX_STATUS				0x014 /* not on CIL E */
#define TEGRA_CSI_CIL_SW_SENSOR_RESET			0x020
#define TEGRA_CSI_CIL_E_SW_SENSOR_RESET			0x01c

/*
 * CSI port numbers used in DT (csi channel@N): 0 = CSI A (PP A, CIL A, plus
 * CIL B for four lanes), 1 = CSI B (PP B, CIL B, two lanes, untested),
 * 2 = CSI E (PP B, CIL E, one lane). VI channel 0 takes PP A, VI channel 1
 * PP B; the DT links the CSI channel to the matching VI port.
 */
enum {
	T124_CSI_PORT_A,
	T124_CSI_PORT_B,
	T124_CSI_PORT_E,
	T124_CSI_NUM_PORTS,
};

static bool isp;
module_param(isp, bool, 0444);
MODULE_PARM_DESC(isp,
		 "Tegra124: capture through the ISP named by the VI node's nvidia,isp (YUV 4:2:0)");

static bool isp_vi_mmio;
module_param(isp_vi_mmio, bool, 0644);
MODULE_PARM_DESC(isp_vi_mmio,
		 "Tegra124 ISP: arm and fire the VI shot by MMIO once the ISP has its job (routing stays by method)");

static uint isp_vi_dvfs = T124_VI_DVFS_ISP;
module_param(isp_vi_dvfs, uint, 0644);
MODULE_PARM_DESC(isp_vi_dvfs, "Tegra124 ISP: VI_CFG_DVFS while routing to the ISP (stock 0x10100010)");

static uint isp_vi_clk_hz;
module_param(isp_vi_clk_hz, uint, 0644);
MODULE_PARM_DESC(isp_vi_clk_hz,
		 "Tegra124 ISP: VI clock while streaming through the ISP (Hz, 0 = from the pixel rate)");

/*
 * Pixel parser words as the stock camera writes them (bit 0 CONTROL0 with
 * frame padding, bit 1 CONTROL1 = 0, bit 2 INPUT_STREAM_CONTROL 0x007f0014).
 */
static uint pp_stock;
module_param(pp_stock, uint, 0644);
MODULE_PARM_DESC(pp_stock,
		 "Tegra124: stock pixel parser words, bitmask: 1 CONTROL0, 2 CONTROL1, 4 INPUT_STREAM_CONTROL");

/*
 * The ISP takes each line from the VI as it arrives and drops the lines that
 * come in while it is still busy with the previous one (a squashed picture,
 * parser status 0xbc). Measured on a Mi Pad 1 at 1280 wide: the ISP needs
 * about 33 of its clocks per pixel of a line. Before streaming through the
 * ISP, stretch the sensor's line (HBLANK) to fit.
 */
static uint isp_clk_per_px = 40;
/*
 * The VI/ISP need some lines between frames: at 1280 wide 4 failed and 16
 * works, at 2592 16 failed and 40 works. 0 = max(16, width / 64).
 */
/*
 * Only the warm-up frames (opening configuration with 8x8 decimation) need
 * the stretched lines: the frames after them are clean with the sensor's own
 * line length (measured down to 7.5 ISP clocks per pixel at 2592 wide), and
 * the stock camera runs the sensor at its normal line length throughout. So
 * once the warm-ups are done, HBLANK goes back to the sensor's value
 * (isp_frame_clk_per_px = 0, default) or to a budget of N ISP clocks per
 * pixel (N > 0, at least the sensor's minimum line; N = isp_clk_per_px keeps
 * the warm-up pacing).
 */
static uint isp_frame_clk_per_px = 0;
module_param(isp_frame_clk_per_px, uint, 0644);
MODULE_PARM_DESC(isp_frame_clk_per_px,
		 "Tegra124 ISP: line budget after the warm-ups, ISP clocks per pixel (0 = the sensor's own line, default)");

static bool isp_min_vblank = true;
module_param(isp_min_vblank, bool, 0644);
MODULE_PARM_DESC(isp_min_vblank,
		 "Tegra124 ISP: short VBLANK (isp_vblank_lines) while the sensor lines are stretched (default on)");
static uint isp_vblank_lines;
module_param(isp_vblank_lines, uint, 0644);
MODULE_PARM_DESC(isp_vblank_lines, "Tegra124 ISP: VBLANK in lines with isp_min_vblank (default 0 = max(16, width / 64))");
module_param(isp_clk_per_px, uint, 0644);
MODULE_PARM_DESC(isp_clk_per_px,
		 "Tegra124 ISP: ISP clocks per pixel to leave in each sensor line (0 = leave HBLANK alone)");

static bool isp_pp_rearm;
module_param(isp_pp_rearm, bool, 0644);
MODULE_PARM_DESC(isp_pp_rearm,
		 "Tegra124 ISP: re-arm the CSI pixel parser (single shot) before every ISP shot");

/*
 * VI clock. 204 MHz (PLL_P / 2) is the default: the VI takes one pixel per
 * clock, which is too slow for the IMX179 at full width (3280 pixels in a
 * 13.27 us line = 247 Mpix/s on average, 259.2 Mpix/s within the line); the
 * memory writer then never acknowledges the frame (MW_ACK_DONE timeouts).
 * While a channel streams, the clock is raised to the source's pixel rate
 * plus 20 % (rounded up to what the divider can make), up to vi_clk_max_hz.
 *
 * Core voltage: NVIDIA's Tegra124 core DVFS table (L4T R21 tegra12_dvfs.c,
 * "vi") allows 408 MHz (speedo 0 process 0; 420 MHz otherwise) from 825 mV,
 * 480 MHz from 900 mV and 600 MHz from 950 mV. The VI has no core-domain
 * vote (it sits in the VENC partition domain), so it relies on the PMC floor
 * (tegra_pmc.core_floor_uv, 900 mV by default): the default cap of 408 MHz
 * (PLL_P / 1) needs 825 mV, inside the floor with 75 mV to spare. Do not
 * raise the cap above 480 MHz without a core-domain vote for the VI.
 */
static uint vi_clk_max_hz = 408000000;
module_param(vi_clk_max_hz, uint, 0644);
MODULE_PARM_DESC(vi_clk_max_hz,
		 "Tegra124: highest VI clock while streaming (Hz, default 408 MHz; 204 MHz = fixed)");

static bool vi_trace;
module_param(vi_trace, bool, 0644);
MODULE_PARM_DESC(vi_trace,
		 "Tegra124: log stream start/stop steps (KERN_NOTICE, for pstore/ramoops after a hang)");

#define vi_step(chan, fmt, ...)						\
	do {								\
		if (vi_trace)						\
			dev_notice(&(chan)->video.dev, "step: " fmt "\n",	\
				   ##__VA_ARGS__);			\
	} while (0)

/* serialises the VI clock changes of both channels */
static DEFINE_MUTEX(tegra124_vi_clk_lock);

/*
 * While a channel captures through the ISP on PLL_C4, the VI runs from
 * PLL_C4 at the ISP's rate, as the stock camera does (both at 420 MHz,
 * within the 480 MHz the PMC core floor covers for the VI). The VI's PLL_P
 * parent is restored at stop. isp_vi_pllc4=0 keeps the VI on PLL_P.
 */
static bool isp_vi_pllc4 = true;
module_param(isp_vi_pllc4, bool, 0644);
MODULE_PARM_DESC(isp_vi_pllc4,
		 "Tegra124 ISP: run the VI from PLL_C4 with the ISP while capturing through it (default on, as stock)");

/*
 * PLL_C4 is also the VI's clock while it joins the ISP: above this rate the
 * VI stays on PLL_P (NVIDIA's Tegra124 core DVFS table allows the VI 480 MHz
 * from 900 mV, the PMC core floor; 600 MHz needs 950 mV and the VI has no
 * core vote of its own). r156/r157 ran 5 MP with the ISP at 600 MHz and the
 * VI at 408 MHz from PLL_P.
 */
static uint isp_vi_pllc4_max_hz = 480000000;
module_param(isp_vi_pllc4_max_hz, uint, 0644);
MODULE_PARM_DESC(isp_vi_pllc4_max_hz,
		 "Tegra124 ISP: highest PLL_C4 rate the VI joins (Hz, default 480 MHz; above it the VI stays on PLL_P)");

/*
 * The warm-up frames need isp_clk_per_px ISP clocks per pixel of a line, and
 * the sensor's line can't be stretched beyond its HTS limit (OV5693: 32767
 * pixels). At 2592 wide and 420 MHz that limit is too short (r159: warm-up
 * timeout), so a mode whose warm-up line doesn't fit runs its session with
 * PLL_C4 at this rate instead (r159: 2592x1944 at 600 MHz, 14.99 fps).
 * 0 = never (the mode then fails as in r159).
 */
static uint isp_pllc4_fast_hz = 600000000;
module_param(isp_pllc4_fast_hz, uint, 0644);
MODULE_PARM_DESC(isp_pllc4_fast_hz,
		 "Tegra124 ISP: PLL_C4 rate for modes whose warm-up line exceeds the sensor's HBLANK range at isp_pllc4_hz (Hz, default 600 MHz, 0 = off)");

/* VI second-level clock gating (the stock MIUI front camera runs with 0) */
static bool vi_cg = true;
module_param(vi_cg, bool, 0644);
MODULE_PARM_DESC(vi_cg,
		 "Tegra124: VI second-level clock gating while streaming (default on; stock front camera: off)");

static struct tegra_vi_channel *tegra124_vi_pllc4_chan;
static struct clk *tegra124_vi_pllc4_saved;

static bool pp_single_shot;
module_param(pp_single_shot, bool, 0644);
MODULE_PARM_DESC(pp_single_shot,
		 "Tegra124: run the CSI pixel parser in single-shot mode (default: continuous)");

/* VI registers accessors */
static void tegra_vi_write(struct tegra_vi_channel *chan, unsigned int addr,
			   u32 val)
{
	writel_relaxed(val, chan->vi->iomem + addr);
}

static u32 tegra_vi_read(struct tegra_vi_channel *chan, unsigned int addr)
{
	return readl_relaxed(chan->vi->iomem + addr);
}

static void vi_csi_write(struct tegra_vi_channel *chan, u8 portno,
			 unsigned int addr, u32 val)
{
	writel_relaxed(val, chan->vi->iomem + TEGRA124_VI_CSI_BASE(portno) + addr);
}

static u32 vi_csi_read(struct tegra_vi_channel *chan, u8 portno,
		       unsigned int addr)
{
	return readl_relaxed(chan->vi->iomem + TEGRA124_VI_CSI_BASE(portno) + addr);
}

/*
 * VI channel capture operations
 */
static int tegra124_channel_host1x_syncpt_init(struct tegra_vi_channel *chan)
{
	struct tegra_vi *vi = chan->vi;
	unsigned long flags = HOST1X_SYNCPT_CLIENT_MANAGED;
	struct host1x_syncpt *fs_sp;
	struct host1x_syncpt *mw_sp;

	fs_sp = host1x_syncpt_request(&vi->client, flags);
	if (!fs_sp) {
		dev_err(vi->dev, "failed to request frame start syncpoint\n");
		return -ENOMEM;
	}

	mw_sp = host1x_syncpt_request(&vi->client, flags);
	if (!mw_sp) {
		dev_err(vi->dev, "failed to request memory ack syncpoint\n");
		host1x_syncpt_put(fs_sp);
		return -ENOMEM;
	}

	chan->frame_start_sp[0] = fs_sp;
	chan->mw_ack_sp[0] = mw_sp;
	spin_lock_init(&chan->sp_incr_lock[0]);

	return 0;
}

static void tegra124_channel_host1x_syncpt_free(struct tegra_vi_channel *chan)
{
	host1x_syncpt_put(chan->mw_ack_sp[0]);
	host1x_syncpt_put(chan->frame_start_sp[0]);
}

static void tegra124_fmt_align(struct v4l2_pix_format *pix, unsigned int bpp)
{
	unsigned int min_bpl;
	unsigned int max_bpl;
	unsigned int bpl;

	pix->width = clamp(pix->width, TEGRA124_MIN_WIDTH, TEGRA124_MAX_WIDTH);
	pix->height = clamp(pix->height, TEGRA124_MIN_HEIGHT, TEGRA124_MAX_HEIGHT);

	if (pix->pixelformat == V4L2_PIX_FMT_YUV420) {
		struct tegra_isp_layout lay;

		/* ISP output: the layout decides stride and size */
		pix->width = ALIGN(pix->width, 2);
		pix->height = ALIGN(pix->height, 2);
		tegra124_isp_layout(pix->width, pix->height, &lay);
		pix->bytesperline = lay.stride_y;
		pix->sizeimage = lay.size;
		return;
	}

	min_bpl = roundup(pix->width * bpp, SURFACE_ALIGN_BYTES);
	max_bpl = rounddown(TEGRA124_MAX_WIDTH, SURFACE_ALIGN_BYTES);
	bpl = roundup(pix->bytesperline, SURFACE_ALIGN_BYTES);

	pix->bytesperline = clamp(bpl, min_bpl, max_bpl);
	pix->sizeimage = pix->bytesperline * pix->height;
}

static void tegra124_channel_capture_setup(struct tegra_vi_channel *chan)
{
	u8 portno = chan->portnos[0];
	u32 height = chan->format.height;
	u32 width = chan->format.width;
	u32 format = chan->fmtinfo->img_fmt;
	u32 data_type = chan->fmtinfo->img_dt;
	u32 word_count = (width * chan->fmtinfo->bit_width) / 8;

	if (chan->isp) {
		/* to the ISP: pixel transformation on, ISP interface enabled */
		tegra_vi_write(chan, TEGRA_VI_CFG_DVFS, isp_vi_dvfs);
		vi_csi_write(chan, portno, TEGRA_VI_CSI_ERROR_STATUS, 0xffffffff);
		vi_csi_write(chan, portno, TEGRA_VI_CSI_SINGLE_SHOT_STATE_UPDATE, 1);
		vi_csi_write(chan, portno, TEGRA_VI_CSI_IMAGE_DEF,
			     (format << IMAGE_DEF_FORMAT_OFFSET) |
			     tegra124_isp_vi_dest(chan->isp));
		vi_csi_write(chan, portno, TEGRA_VI_CSI_RGB2Y_CTRL, T124_RGB2Y_ISP);
		vi_csi_write(chan, portno, TEGRA_VI_CSI_MEM_TILING, 0);
		vi_csi_write(chan, portno, TEGRA_VI_CSI_ISPINTF_CONFIG,
			     ISPINTF_CONFIG_ENABLE);
		vi_csi_write(chan, portno, TEGRA_VI_CSI_IMAGE_DT, data_type);
		vi_csi_write(chan, portno, TEGRA_VI_CSI_IMAGE_SIZE_WC, word_count);
		vi_csi_write(chan, portno, TEGRA_VI_CSI_IMAGE_SIZE,
			     (height << IMAGE_SIZE_HEIGHT_OFFSET) | width);
		return;
	}

	/* RAW formats only: bypass the pixel transformation, straight to memory */
	vi_csi_write(chan, portno, TEGRA_VI_CSI_ERROR_STATUS, 0xffffffff);
	vi_csi_write(chan, portno, TEGRA_VI_CSI_IMAGE_DEF,
		     BIT(BYPASS_PXL_TRANSFORM_OFFSET) |
		     (format << IMAGE_DEF_FORMAT_OFFSET) |
		     IMAGE_DEF_DEST_MEM);
	vi_csi_write(chan, portno, TEGRA_VI_CSI_IMAGE_DT, data_type);
	vi_csi_write(chan, portno, TEGRA_VI_CSI_IMAGE_SIZE_WC, word_count);
	vi_csi_write(chan, portno, TEGRA_VI_CSI_IMAGE_SIZE,
		     (height << IMAGE_SIZE_HEIGHT_OFFSET) | width);
}

static void tegra124_channel_vi_soft_reset(struct tegra_vi_channel *chan)
{
	u8 portno = chan->portnos[0];

	/* the vendor driver resets a channel with VI clock gating disabled */
	tegra_vi_write(chan, TEGRA_VI_CFG_CG_CTRL, 0);
	vi_csi_write(chan, portno, TEGRA_VI_CSI_SW_RESET, 0xf);
	usleep_range(100, 200);
	vi_csi_write(chan, portno, TEGRA_VI_CSI_SW_RESET, 0x0);
	tegra_vi_write(chan, TEGRA_VI_CFG_CG_CTRL, vi_cg ? VI_CG_2ND_LEVEL_EN : 0);
}

static void tegra124_channel_capture_error_recover(struct tegra_vi_channel *chan)
{
	u8 portno = chan->portnos[0];
	struct v4l2_subdev *subdev;
	u32 val;

	val = vi_csi_read(chan, portno, TEGRA_VI_CSI_ERROR_STATUS);
	dev_dbg(&chan->video.dev, "VI_CSI_%u_ERROR_STATUS 0x%08x\n", portno, val);
	vi_csi_write(chan, portno, TEGRA_VI_CSI_ERROR_STATUS, val);

	val = tegra_vi_read(chan, TEGRA_VI_CFG_VI_INCR_SYNCPT_ERROR);
	dev_dbg(&chan->video.dev, "VI_INCR_SYNCPT_ERROR 0x%08x\n", val);
	tegra_vi_write(chan, TEGRA_VI_CFG_VI_INCR_SYNCPT_ERROR, val);

	tegra124_channel_vi_soft_reset(chan);
	tegra124_channel_capture_setup(chan);

	subdev = tegra_channel_get_remote_csi_subdev(chan);
	if (subdev)
		tegra_csi_error_recover(subdev);
}

static struct tegra_channel_buffer *
dequeue_buf_done(struct tegra_vi_channel *chan)
{
	struct tegra_channel_buffer *buf = NULL;

	spin_lock(&chan->done_lock);
	if (list_empty(&chan->done)) {
		spin_unlock(&chan->done_lock);
		return NULL;
	}

	buf = list_first_entry(&chan->done, struct tegra_channel_buffer, queue);
	list_del_init(&buf->queue);
	spin_unlock(&chan->done_lock);

	return buf;
}

static void release_buffer(struct tegra_vi_channel *chan,
			   struct tegra_channel_buffer *buf,
			   enum vb2_buffer_state state)
{
	struct vb2_v4l2_buffer *vb = &buf->buf;

	vb->sequence = chan->sequence++;
	vb->field = V4L2_FIELD_NONE;
	vb->vb2_buf.timestamp = ktime_get_ns();
	vb2_buffer_done(&vb->vb2_buf, state);
}

/* the CSI block sits at VI + 0x838; VI_CSI_0 takes pixel parser A, 1 takes B */
#define T124_VI_CSI_OFFSET		0x838

static u32 tegra124_vi_pp(struct tegra_vi_channel *chan, unsigned int reg)
{
	return T124_VI_CSI_OFFSET + (chan->portnos[0] ? T124_CSI_PP_B : T124_CSI_PP_A) +
	       reg;
}

static int tegra124_isp_mmio_shot(void *priv, const u32 *arms,
				  unsigned int narms)
{
	struct tegra_vi_channel *chan = priv;
	unsigned int i;

	for (i = 0; i < narms; i++)
		tegra_vi_write(chan, TEGRA_VI_CFG_VI_INCR_SYNCPT, arms[i]);
	vi_csi_write(chan, chan->portnos[0], TEGRA_VI_CSI_SINGLE_SHOT,
		     SINGLE_SHOT_CAPTURE);

	return 0;
}

/* the parser in single-shot mode, armed for the next frame */
static void tegra124_isp_prepare(void *priv)
{
	struct tegra_vi_channel *chan = priv;

	tegra_vi_write(chan, tegra124_vi_pp(chan, TEGRA_CSI_PIXEL_STREAM_PP_COMMAND),
		       CSI_PP_START_MARKER_FRAME_MAX(0xf) |
		       CSI_PP_SINGLE_SHOT_ENABLE | CSI_PP_ENABLE);
}

static void tegra124_isp_dump(void *priv, const char *what)
{
	struct tegra_vi_channel *chan = priv;
	u8 portno = chan->portnos[0];

	dev_info(&chan->video.dev,
		 "%s: VI_CSI_%u error 0x%08x image_def 0x%08x ispintf 0x%08x size 0x%08x; syncpt error 0x%08x; PP status 0x%08x command 0x%08x\n",
		 what, portno,
		 vi_csi_read(chan, portno, TEGRA_VI_CSI_ERROR_STATUS),
		 vi_csi_read(chan, portno, TEGRA_VI_CSI_IMAGE_DEF),
		 vi_csi_read(chan, portno, TEGRA_VI_CSI_ISPINTF_CONFIG),
		 vi_csi_read(chan, portno, TEGRA_VI_CSI_IMAGE_SIZE),
		 tegra_vi_read(chan, TEGRA_VI_CFG_VI_INCR_SYNCPT_ERROR),
		 tegra_vi_read(chan, tegra124_vi_pp(chan, TEGRA_CSI_PIXEL_PARSER_STATUS)),
		 tegra_vi_read(chan, tegra124_vi_pp(chan, TEGRA_CSI_PIXEL_STREAM_PP_COMMAND)));
}

static void tegra124_isp_shot(struct tegra_vi_channel *chan,
			      struct tegra_isp_vi_shot *shot)
{
	u8 portno = chan->portnos[0];
	u32 width = chan->format.width, height = chan->format.height;

	shot->csi_base = TEGRA124_VI_CSI_BASE(portno);
	shot->image_def = (chan->fmtinfo->img_fmt << IMAGE_DEF_FORMAT_OFFSET) |
			  tegra124_isp_vi_dest(chan->isp);
	shot->rgb2y = T124_RGB2Y_ISP;
	shot->image_size = (height << IMAGE_SIZE_HEIGHT_OFFSET) | width;
	shot->word_count = (width * chan->fmtinfo->bit_width) / 8;
	shot->data_type = chan->fmtinfo->img_dt;
	shot->fs_cond = T124_VI_PP_FRAME_START(portno);
	shot->fe_cond = T124_VI_FRAME_END;
	shot->mmio_shot = isp_vi_mmio ? tegra124_isp_mmio_shot : NULL;
	shot->prepare = isp_pp_rearm ? tegra124_isp_prepare : NULL;
	shot->dump = tegra124_isp_dump;
	shot->priv = chan;
}

static s64 tegra124_source_pixel_rate(struct tegra_vi_channel *chan);

/*
 * The PLL_C4 rate for this mode's ISP session: the default one, unless the
 * warm-up line (width x isp_clk_per_px ISP clocks) is longer than the
 * source's HBLANK range allows at that rate; then isp_pllc4_fast_hz, if the
 * line fits there. 0 = the ISP driver's default.
 */
static unsigned long tegra124_isp_session_rate(struct tegra_vi_channel *chan)
{
	struct v4l2_subdev *src = tegra_channel_get_remote_source_subdev(chan);
	unsigned long rate = tegra124_isp_pllc4_rate();
	u32 width = chan->format.width;
	struct v4l2_ctrl *ctrl;
	s64 pixel_rate;
	u64 ppl, ppl_fast;

	if (!rate || !isp_clk_per_px || !isp_pllc4_fast_hz ||
	    isp_pllc4_fast_hz <= rate || !src || !src->ctrl_handler)
		return 0;

	pixel_rate = tegra124_source_pixel_rate(chan);
	ctrl = v4l2_ctrl_find(src->ctrl_handler, V4L2_CID_HBLANK);
	if (pixel_rate <= 0 || !ctrl || (ctrl->flags & V4L2_CTRL_FLAG_READ_ONLY))
		return 0;

	ppl = div_u64((u64)width * isp_clk_per_px * pixel_rate, rate);
	if (ppl <= (u64)width + ctrl->maximum)
		return 0;

	ppl_fast = div_u64((u64)width * isp_clk_per_px * pixel_rate,
			   isp_pllc4_fast_hz);
	dev_info(&chan->video.dev,
		 "%u wide: warm-up line %llu > %lld pixels at %lu Hz, ISP at %u Hz for this mode (line %llu)\n",
		 width, ppl, width + ctrl->maximum, rate, isp_pllc4_fast_hz,
		 ppl_fast);

	return isp_pllc4_fast_hz;
}

/*
 * Give the ISP time for every line: HBLANK of the source so that a line
 * lasts at least width x isp_clk_per_px ISP clocks. Returns the previous
 * HBLANK (to restore at stream stop), or -1 if nothing was changed.
 */
static s64 tegra124_isp_pace_source(struct tegra_vi_channel *chan)
{
	struct v4l2_subdev *src = tegra_channel_get_remote_source_subdev(chan);
	unsigned long isp_rate = tegra124_isp_clk_rate(chan->isp);
	u32 width = chan->format.width;
	struct v4l2_ctrl *ctrl;
	s64 pixel_rate, old, hblank;
	u64 ppl;

	if (!isp_clk_per_px || !src || !src->ctrl_handler || !isp_rate)
		return -1;

	pixel_rate = tegra124_source_pixel_rate(chan);
	ctrl = v4l2_ctrl_find(src->ctrl_handler, V4L2_CID_HBLANK);
	if (pixel_rate <= 0 || !ctrl || (ctrl->flags & V4L2_CTRL_FLAG_READ_ONLY))
		return -1;

	ppl = div_u64((u64)width * isp_clk_per_px * pixel_rate, isp_rate);
	if ((s64)ppl - width > ctrl->maximum)
		dev_warn(&chan->video.dev,
			 "ISP at %lu Hz: warm-up line %llu pixels exceeds the source's range, clamped to %lld\n",
			 isp_rate, ppl, width + ctrl->maximum);
	old = v4l2_ctrl_g_ctrl(ctrl);
	hblank = clamp_t(s64, (s64)ppl - width, ctrl->minimum, ctrl->maximum);
	if (hblank <= old)
		return -1;

	if (v4l2_ctrl_s_ctrl(ctrl, hblank))
		return -1;

	dev_info(&chan->video.dev,
		 "ISP at %lu Hz: sensor line %u -> %lld pixels (HBLANK %lld)\n",
		 isp_rate, width + (u32)old, width + hblank, hblank);

	/* with lines this long, the frame needs no more blanking than the minimum */
	ctrl = v4l2_ctrl_find(src->ctrl_handler, V4L2_CID_VBLANK);
	chan->isp_vblank = -1;
	if (isp_min_vblank && ctrl && !(ctrl->flags & V4L2_CTRL_FLAG_READ_ONLY)) {
		u32 vb = isp_vblank_lines ?: max(16U, DIV_ROUND_UP(width, 64));

		chan->isp_vblank = v4l2_ctrl_g_ctrl(ctrl);
		v4l2_ctrl_s_ctrl(ctrl, clamp_t(s64, vb, ctrl->minimum,
					       ctrl->maximum));
	}

	return old;
}

/*
 * After the warm-ups: the sensor's own HBLANK (k = 0) or a line of k ISP
 * clocks per pixel. The sensor takes the new line length at once (HTS).
 * The HBLANK saved by tegra124_isp_pace_source() is still restored at stop.
 */
static void tegra124_isp_repace_source(struct tegra_vi_channel *chan, u32 k)
{
	struct v4l2_subdev *src = tegra_channel_get_remote_source_subdev(chan);
	unsigned long isp_rate = tegra124_isp_clk_rate(chan->isp);
	u32 width = chan->format.width;
	struct v4l2_ctrl *ctrl;
	s64 pixel_rate, hblank;

	if (chan->isp_hblank < 0 || !src || !src->ctrl_handler || !isp_rate)
		return;
	ctrl = v4l2_ctrl_find(src->ctrl_handler, V4L2_CID_HBLANK);
	if (!ctrl || (ctrl->flags & V4L2_CTRL_FLAG_READ_ONLY))
		return;

	if (k) {
		pixel_rate = tegra124_source_pixel_rate(chan);
		if (pixel_rate <= 0)
			return;
		hblank = (s64)div_u64((u64)width * k * pixel_rate, isp_rate) - width;
	} else {
		hblank = chan->isp_hblank;
	}
	hblank = clamp_t(s64, hblank, ctrl->minimum, ctrl->maximum);
	if (!v4l2_ctrl_s_ctrl(ctrl, hblank))
		dev_info(&chan->video.dev, "frames: line %lld pixels (%s)\n",
			 width + hblank, k ? "isp_frame_clk_per_px" : "sensor default");
}

static void tegra124_isp_unpace_source(struct tegra_vi_channel *chan)
{
	struct v4l2_subdev *src = tegra_channel_get_remote_source_subdev(chan);
	struct v4l2_ctrl *ctrl;

	if (chan->isp_hblank < 0 || !src || !src->ctrl_handler)
		return;

	ctrl = v4l2_ctrl_find(src->ctrl_handler, V4L2_CID_HBLANK);
	if (ctrl)
		v4l2_ctrl_s_ctrl(ctrl, chan->isp_hblank);
	chan->isp_hblank = -1;

	ctrl = v4l2_ctrl_find(src->ctrl_handler, V4L2_CID_VBLANK);
	if (ctrl && chan->isp_vblank >= 0)
		v4l2_ctrl_s_ctrl(ctrl, chan->isp_vblank);
	chan->isp_vblank = -1;
}

/*
 * Auto exposure and auto white balance on the ISP path.
 *
 * The statistics are taken from the ISP's own output: a 64 x 48 grid of
 * pixels of every second frame (Y, Cb, Cr read from the written buffer,
 * block-linear or pitch layout as the ISP writes it). The layout of the
 * ISP's statistics buffer is not known yet (debugfs "stats" dumps it).
 *
 * AE: the centre-weighted mean luma, taken back to linear light through the
 * tone curve in effect, is driven to isp_ae_target, in this order: sensor
 * exposure time (up to the frame length; the frame grows down to
 * isp_ae_min_fps), then analogue gain (up to isp_ae_max_again), the rest
 * with the sensor's digital gain. Exposure changes show two frames later:
 * the loop waits for them.
 *
 * AWB: grey world over the near-grey pixels (linear R, G, B within 30 % of
 * each other under the current gains; all pixels when there are too few),
 * green fixed at 1.0; the ISP's red and blue gains move by the square root
 * of the remaining error (full steps for the first three updates).
 */
static bool isp_ae = true;
module_param(isp_ae, bool, 0644);
MODULE_PARM_DESC(isp_ae, "Tegra124 ISP: auto exposure (default on)");

static bool isp_awb = true;
module_param(isp_awb, bool, 0644);
MODULE_PARM_DESC(isp_awb, "Tegra124 ISP: auto white balance (default on)");

static uint isp_awb_margin = 12;
module_param(isp_awb_margin, uint, 0644);
MODULE_PARM_DESC(isp_awb_margin,
		 "Tegra124 ISP: AWB ignores pixels with a channel within this many codes of 0 or 255 (default 12)");

static uint isp_awb_settle = 2;
module_param(isp_awb_settle, uint, 0644);
MODULE_PARM_DESC(isp_awb_settle,
		 "Tegra124 ISP: analysed frames to skip after an AWB step while the new gains reach the output (default 2)");

static uint isp_ae_target = 110;
module_param(isp_ae_target, uint, 0644);
MODULE_PARM_DESC(isp_ae_target, "Tegra124 ISP: AE target, mean output luma 0-255 (default 110)");

static uint isp_ae_min_fps = 15;
module_param(isp_ae_min_fps, uint, 0644);
MODULE_PARM_DESC(isp_ae_min_fps,
		 "Tegra124 ISP: AE may lengthen the frame down to this rate (default 15, 0 = keep the frame length)");

static uint isp_ae_max_again = 8;
module_param(isp_ae_max_again, uint, 0644);
MODULE_PARM_DESC(isp_ae_max_again,
		 "Tegra124 ISP: AE analogue gain limit, x (default 8)");

static uint isp_ae_max_exp_us;
module_param(isp_ae_max_exp_us, uint, 0644);
MODULE_PARM_DESC(isp_ae_max_exp_us,
		 "Tegra124 ISP: AE exposure time limit in us, the rest by gain (default 0 = up to the frame length)");

static bool isp_3a_log;
module_param(isp_3a_log, bool, 0644);
MODULE_PARM_DESC(isp_3a_log, "Tegra124 ISP: log every AE/AWB update");

#define T124_3A_NX	64
#define T124_3A_NY	48

struct tegra124_3a {
	unsigned int frames;
	unsigned int ae_wait;
	unsigned int ae_updates;
	unsigned int awb_updates;
	unsigned int awb_wait;
	s32 vblank_floor;
};

static void tegra124_3a_start(struct tegra_vi_channel *chan)
{
	struct tegra124_3a *a;

	kfree(chan->isp_3a);
	a = kzalloc(sizeof(*a), GFP_KERNEL);
	if (a)
		a->vblank_floor = -1;
	chan->isp_3a = a;
}

static void tegra124_3a_stop(struct tegra_vi_channel *chan)
{
	kfree(chan->isp_3a);
	chan->isp_3a = NULL;
}

static s32 tegra124_3a_get(struct v4l2_ctrl *c, s32 def)
{
	return c ? v4l2_ctrl_g_ctrl(c) : def;
}

/*
 * Analogue gain of a sensor control value, Q8 (256 = 1x). OV5693: whole
 * steps (the driver writes the value as the integer part of 0x350a/b).
 * IMX179 (SMIA/CCS model, analogue_gain_m0 = 0, c0 = 256, m1 = -1,
 * c1 = 256 as in NVIDIA's GPL imx179.c): gain = 256 / (256 - code).
 */
static bool tegra124_3a_smia(struct v4l2_subdev *src)
{
	return strstr(src->name, "imx179");
}

static u32 tegra124_3a_again_q8(struct v4l2_subdev *src, s32 code, s32 unit)
{
	if (tegra124_3a_smia(src))
		return 65536 / (256 - clamp(code, 0, 255));

	return (u32)max(code, 1) * 256 / max(unit, 1);
}

/* the largest control value whose gain is at most g (Q8) */
static s32 tegra124_3a_again_code(struct v4l2_subdev *src, u32 g, s32 unit)
{
	if (tegra124_3a_smia(src))
		return 256 - DIV_ROUND_UP(65536, max_t(u32, g, 256));

	return max_t(s32, g * unit / 256, unit);
}

/* new exposure = old x ratio (Q10); returns true if anything was changed */
static bool tegra124_3a_expose(struct tegra_vi_channel *chan,
			       struct tegra124_3a *a, u32 ratio)
{
	struct v4l2_subdev *src = tegra_channel_get_remote_source_subdev(chan);
	struct v4l2_ctrl *c_exp, *c_ag, *c_dg, *c_vb, *c_hb, *c_pr;
	s32 exp, ag, dg, vb, ag_unit, dg_unit, ag_min, ag_hi, dg_max, height, margin;
	s32 new_exp, new_ag, new_dg, new_vb, vb_max;
	u32 ga, gmax;
	u64 e, need;

	if (!src || !src->ctrl_handler)
		return false;

	c_exp = v4l2_ctrl_find(src->ctrl_handler, V4L2_CID_EXPOSURE);
	c_ag = v4l2_ctrl_find(src->ctrl_handler, V4L2_CID_ANALOGUE_GAIN);
	c_dg = v4l2_ctrl_find(src->ctrl_handler, V4L2_CID_DIGITAL_GAIN);
	c_vb = v4l2_ctrl_find(src->ctrl_handler, V4L2_CID_VBLANK);
	c_hb = v4l2_ctrl_find(src->ctrl_handler, V4L2_CID_HBLANK);
	c_pr = v4l2_ctrl_find(src->ctrl_handler, V4L2_CID_PIXEL_RATE);
	if (!c_exp)
		return false;

	exp = v4l2_ctrl_g_ctrl(c_exp);
	vb = tegra124_3a_get(c_vb, 0);
	if (a->vblank_floor < 0)
		a->vblank_floor = vb;

	/* analogue: the control minimum is 1x; digital: the default is 1x */
	ag_unit = c_ag ? max_t(s32, c_ag->minimum, 1) : 1;
	ag_min = c_ag ? c_ag->minimum : 0;
	ag = tegra124_3a_get(c_ag, ag_min);
	dg_unit = c_dg ? max_t(s32, c_dg->default_value, 1) : 1;
	dg = tegra124_3a_get(c_dg, dg_unit);
	dg_max = c_dg ? min_t(s32, c_dg->maximum, 4 * dg_unit) : dg_unit;
	/* isp_ae_max_again is a gain (x), the same for every sensor */
	gmax = max_t(u32, isp_ae_max_again, 1) * 256;
	ag_hi = c_ag ? clamp_t(s32, tegra124_3a_again_code(src, gmax, ag_unit),
			       ag_min, c_ag->maximum) : ag_min;
	ga = c_ag ? tegra124_3a_again_q8(src, ag, ag_unit) : 256;

	/* exposure maximum = height + VBLANK - margin (sensor driver) */
	height = chan->format.height;
	margin = height + vb - c_exp->maximum;

	/* the longest frame allowed */
	vb_max = vb;
	if (c_vb && c_hb && c_pr && isp_ae_min_fps) {
		u64 hts = chan->format.width + v4l2_ctrl_g_ctrl(c_hb);
		u64 lines = div64_u64(v4l2_ctrl_g_ctrl_int64(c_pr),
				      hts * isp_ae_min_fps);

		vb_max = clamp_t(s64, (s64)lines - height, a->vblank_floor,
				 c_vb->maximum);
	}

	/* total exposure in lines at 1x gains, Q10 */
	e = div64_u64((u64)exp * ga * dg * 4, (u64)dg_unit);
	e = div_u64(e * ratio, 1024);
	need = max_t(u64, div_u64(e, 1024), 1);

	/* shorter shutter (sharper motion): cap the exposure, gain makes up */
	if (isp_ae_max_exp_us && c_hb && c_pr) {
		u64 hts = chan->format.width + v4l2_ctrl_g_ctrl(c_hb);
		u64 cap = div64_u64((u64)v4l2_ctrl_g_ctrl_int64(c_pr) * isp_ae_max_exp_us,
				    hts * 1000000ULL);

		need = min_t(u64, need, max_t(u64, cap, c_exp->minimum));
	}

	/* the frame only grows when the exposure needs it, and shrinks back */
	new_vb = clamp_t(s64, (s64)need + margin - height, a->vblank_floor,
			 vb_max);
	new_exp = clamp_t(s64, need, c_exp->minimum, height + new_vb - margin);

	/* the rest by gain: analogue as far as it goes, digital for the remainder */
	new_ag = ag_min;
	ga = 256;
	if (c_ag) {
		u32 g = clamp_t(u64, div64_u64(e * 256, (u64)new_exp * 1024),
				256, gmax);

		new_ag = clamp_t(s32, tegra124_3a_again_code(src, g, ag_unit),
				 ag_min, ag_hi);
		ga = tegra124_3a_again_q8(src, new_ag, ag_unit);
	}
	new_dg = dg;
	if (c_dg)
		new_dg = clamp_t(s64, div64_u64(e * 256 * dg_unit,
						(u64)new_exp * ga * 1024),
				 dg_unit / 2, dg_max);

	if (new_exp == exp && new_ag == ag && new_dg == dg && new_vb == vb)
		return false;

	if (new_vb > vb && c_vb)
		v4l2_ctrl_s_ctrl(c_vb, new_vb);
	v4l2_ctrl_s_ctrl(c_exp, new_exp);
	if (c_ag && new_ag != ag)
		v4l2_ctrl_s_ctrl(c_ag, new_ag);
	if (c_dg && new_dg != dg)
		v4l2_ctrl_s_ctrl(c_dg, new_dg);
	if (new_vb < vb && c_vb)
		v4l2_ctrl_s_ctrl(c_vb, new_vb);

	if (isp_3a_log)
		dev_info(&chan->video.dev,
			 "AE x%u/1024: exposure %d -> %d, again %d -> %d (%u/256), dgain %d -> %d, vblank %d -> %d\n",
			 ratio, exp, new_exp, ag, new_ag, ga, dg, new_dg, vb, new_vb);

	return true;
}

static void tegra124_3a_frame(struct tegra_vi_channel *chan,
			      struct tegra_channel_buffer *buf)
{
	unsigned int w = chan->format.width, h = chan->format.height;
	struct tegra_isp *isp = chan->isp;
	struct tegra124_3a *a = chan->isp_3a;
	u64 ysum = 0, wsum = 0, ra = 0, ga = 0, ba = 0, rg = 0, gg = 0, bg = 0;
	unsigned int i, j, n = 0, nsat = 0, nall = 0, ngrey = 0, sat;
	struct tegra_isp_layout lay;
	const u16 *lin;
	const u8 *p;
	s32 ci[9];

	if (!a || (!isp_ae && !isp_awb))
		return;

	if (a->frames++ & 1)
		return;

	p = vb2_plane_vaddr(&buf->buf.vb2_buf, 0);
	lin = tegra124_isp_lin(isp);
	if (!p || !lin)
		return;

	tegra124_isp_layout(w, h, &lay);
	sat = tegra124_isp_saturation(isp) ?: 100;
	tegra124_isp_ccm_inv(isp, ci);

	for (j = 0; j < T124_3A_NY; j++) {
		unsigned int y = ((2 * j + 1) * h / (2 * T124_3A_NY)) & ~1u;
		bool cy = j >= T124_3A_NY / 4 && j < T124_3A_NY * 3 / 4;

		for (i = 0; i < T124_3A_NX; i++) {
			unsigned int x = ((2 * i + 1) * w / (2 * T124_3A_NX)) & ~1u;
			bool cx = i >= T124_3A_NX / 4 && i < T124_3A_NX * 3 / 4;
			int yy, u, v, r, g, b;
			u32 rl, gl, bl;

			yy = p[tegra124_isp_px_offset(&lay, 0, x, y)];
			u = (int)p[tegra124_isp_px_offset(&lay, 1, x / 2, y / 2)] - 128;
			v = (int)p[tegra124_isp_px_offset(&lay, 2, x / 2, y / 2)] - 128;

			/* centre-weighted luma */
			ysum += yy * ((cx && cy) ? 2 : 1);
			wsum += (cx && cy) ? 2 : 1;
			n++;
			if (yy >= 250)
				nsat++;

			/* back to R'G'B' (BT.601, full range), then linear */
			u = u * 100 / (int)sat;
			v = v * 100 / (int)sat;
			r = yy + 1436 * v / 1024;
			g = yy - (352 * u + 731 * v) / 1024;
			b = yy + 1815 * u / 1024;
			/*
			 * Pixels the colour matrix pushed near black or white
			 * can't be undone accurately; they would bias the AWB.
			 */
			if (yy < 16 || max3(r, g, b) >= 255 - (int)isp_awb_margin ||
			    min3(r, g, b) <= (int)isp_awb_margin)
				continue;

			rl = lin[r];
			gl = lin[g];
			bl = lin[b];
			/*
			 * The ISP applies the colour matrix after the white
			 * balance; undo it so the AWB sees white-balanced sensor
			 * colour and the matrix (chosen from the AWB gains) can't
			 * feed back into the AWB.
			 */
			{
				s64 r0 = ((s64)ci[0] * rl + (s64)ci[1] * gl + (s64)ci[2] * bl) >> 12;
				s64 g0 = ((s64)ci[3] * rl + (s64)ci[4] * gl + (s64)ci[5] * bl) >> 12;
				s64 b0 = ((s64)ci[6] * rl + (s64)ci[7] * gl + (s64)ci[8] * bl) >> 12;

				rl = clamp_t(s64, r0, 1, 8191);
				gl = clamp_t(s64, g0, 1, 8191);
				bl = clamp_t(s64, b0, 1, 8191);
			}
			ra += rl;
			ga += gl;
			ba += bl;
			nall++;
			if (abs((int)rl - (int)gl) * 10 < gl * 3 &&
			    abs((int)bl - (int)gl) * 10 < gl * 3) {
				rg += rl;
				gg += gl;
				bg += bl;
				ngrey++;
			}
		}
	}

	if (isp_awb && a->awb_wait) {
		/* the new gains reach the output a few frames later */
		a->awb_wait--;
	} else if (isp_awb && nall < n / 32 && n && (n - nsat) > n / 2) {
		/*
		 * Nothing usable although the frame isn't dark or blown out:
		 * the gains have collapsed (a channel reads 0 everywhere).
		 * Start again from the stock gains instead of staying stuck.
		 */
		u32 r, b;

		tegra124_isp_get_wb(isp, &r, &b);
		tegra124_isp_set_wb(isp, 0, 0);
		a->awb_updates = 0;
		a->awb_wait = 2;
		dev_info_ratelimited(&chan->video.dev,
			 "AWB: no usable pixels (%u/%u), back to the stock gains (were 0x%04x 0x%04x)\n",
			 nall, n, r, b);
	} else if (isp_awb) {
		if (ngrey < n / 16) {
			rg = ra;
			gg = ga;
			bg = ba;
		}

		if (rg && gg && bg && nall >= n / 32) {
			u64 kr = div64_u64(gg << 16, rg), kb = div64_u64(gg << 16, bg);
			u32 r, b;

			/*
			 * Move a quarter of the way, and at most ~10% per step:
			 * the gains reach the output a few frames late, and full
			 * steps overshoot into a pink/green flicker.
			 */
			kr = clamp_t(u64, (kr + 3 * 65536) / 4, 58982, 72090);
			kb = clamp_t(u64, (kb + 3 * 65536) / 4, 58982, 72090);

			tegra124_isp_get_wb(isp, &r, &b);
			/* settled: remember these gains for the next session of this sensor */
			if (r && b && abs((s64)kr - 65536) <= 328 && abs((s64)kb - 65536) <= 328)
				tegra124_isp_awb_settled(isp, r, b);
			if (r && b && (abs((s64)kr - 65536) > 328 ||
				       abs((s64)kb - 65536) > 328)) {
				u32 nr = clamp_t(u64, (r * kr) >> 16, 0x800, 0x4000);
				u32 nb = clamp_t(u64, (b * kb) >> 16, 0x800, 0x4000);

				tegra124_isp_set_wb(isp, nr, nb);
				a->awb_updates++;
				a->awb_wait = isp_awb_settle;
				if (isp_3a_log)
					dev_info(&chan->video.dev,
						 "AWB: %s %u/%u px, R:G:B %llu:%llu:%llu, red 0x%04x -> 0x%04x, blue 0x%04x -> 0x%04x\n",
						 ngrey >= n / 16 ? "grey" : "all",
						 ngrey >= n / 16 ? ngrey : nall, n,
						 div64_u64(rg * 1000, gg), 1000ull,
						 div64_u64(bg * 1000, gg), r, nr, b, nb);
			}
		}
	}

	if (isp_ae && wsum) {
		u32 ymean = div64_u64(ysum, wsum);
		u32 l = max_t(u32, lin[min(ymean, 255u)], 4);
		u32 t = lin[min(isp_ae_target, 250u)];
		u32 ratio;

		if (a->ae_wait) {
			a->ae_wait--;
			return;
		}

		/* more than 5 % clipped: aim lower */
		if (nsat * 20 > n)
			t = t * 3 / 4;

		ratio = clamp_t(u32, t * 1024 / l, 256, 4096);
		if (abs((int)ratio - 1024) <= 61)
			return;

		/* full steps at first, then three quarters of the way */
		if (a->ae_updates >= 3)
			ratio = 1024 + ((int)ratio - 1024) * 3 / 4;

		if (isp_3a_log)
			dev_info(&chan->video.dev,
				 "AE: luma %u (linear %u, target %u), %u/%u clipped\n",
				 ymean, l, t, nsat, n);

		if (tegra124_3a_expose(chan, a, ratio)) {
			a->ae_updates++;
			/* the change shows two frames later: skip one sample */
			a->ae_wait = 1;
		}
	}
}

/* the oldest frame in flight through the ISP is written (or failed) */
static int tegra124_isp_complete_prev(struct tegra_vi_channel *chan)
{
	struct tegra_channel_buffer *prev = chan->isp_prev;
	int err;

	if (!prev)
		return 0;

	chan->isp_prev = NULL;
	err = tegra124_isp_frame_complete(chan->isp);
	if (err)
		dev_err_ratelimited(&chan->video.dev, "ISP frame failed: %d\n",
				    err);
	else
		tegra124_3a_frame(chan, prev);
	release_buffer(chan, prev, err ? VB2_BUF_STATE_ERROR : VB2_BUF_STATE_DONE);

	return err;
}

/* one frame through the ISP: the ISP job carries the VI shot */
static int tegra124_channel_capture_frame_isp(struct tegra_vi_channel *chan,
					      struct tegra_channel_buffer *buf)
{
	struct tegra_isp_vi_shot shot;
	int err;

	tegra124_isp_shot(chan, &shot);

	if (tegra124_isp_can_pipeline(chan->isp, &shot)) {
		/* queue this frame behind the one in flight, then finish that */
		err = tegra124_isp_frame_queue(chan->isp, buf->addr, &shot);
		if (err) {
			dev_err_ratelimited(&chan->video.dev,
					    "ISP frame not queued: %d\n", err);
			release_buffer(chan, buf, VB2_BUF_STATE_ERROR);
			tegra124_isp_complete_prev(chan);
			return err;
		}

		err = tegra124_isp_complete_prev(chan);
		chan->isp_prev = buf;

		return err;
	}

	err = tegra124_isp_complete_prev(chan);
	if (!err)
		err = tegra124_isp_frame(chan->isp, buf->addr, &shot);
	if (err)
		dev_err_ratelimited(&chan->video.dev, "ISP frame failed: %d\n",
				    err);
	else
		tegra124_3a_frame(chan, buf);

	release_buffer(chan, buf, err ? VB2_BUF_STATE_ERROR : VB2_BUF_STATE_DONE);

	return err;
}

static int tegra124_channel_capture_frame(struct tegra_vi_channel *chan,
					  struct tegra_channel_buffer *buf)
{
	u8 portno = chan->portnos[0];
	u32 thresh, value, fs_thresh;
	int err;

	/*
	 * A frame whose memory write never completed leaves the writer stuck
	 * on it: reset the channel (and the CSI side) before the next shot,
	 * so that later frames and the stream stop find it idle.
	 */
	if (READ_ONCE(chan->mw_recover)) {
		WRITE_ONCE(chan->mw_recover, false);
		dev_warn_ratelimited(&chan->video.dev,
				     "VI_CSI_%u: resetting after a memory write timeout (error 0x%08x)\n",
				     portno,
				     vi_csi_read(chan, portno, TEGRA_VI_CSI_ERROR_STATUS));
		tegra124_channel_capture_error_recover(chan);
	}

	vi_csi_write(chan, portno, TEGRA_VI_CSI_SURFACE0_OFFSET_MSB,
		     upper_32_bits((u64)buf->addr));
	vi_csi_write(chan, portno, TEGRA_VI_CSI_SURFACE0_OFFSET_LSB,
		     lower_32_bits(buf->addr));
	vi_csi_write(chan, portno, TEGRA_VI_CSI_SURFACE0_STRIDE,
		     chan->format.bytesperline);

	/* FRAME_START of this channel's pixel parser */
	fs_thresh = host1x_syncpt_incr_max(chan->frame_start_sp[0], 1);
	value = VI_CFG_VI_INCR_SYNCPT_COND(T124_VI_PP_FRAME_START(portno)) |
		host1x_syncpt_id(chan->frame_start_sp[0]);
	tegra_vi_write(chan, TEGRA_VI_CFG_VI_INCR_SYNCPT, value);

	/* MW_ACK_DONE of this channel's memory writer */
	thresh = host1x_syncpt_incr_max(chan->mw_ack_sp[0], 1);
	buf->mw_ack_sp_thresh[0] = thresh;
	value = VI_CFG_VI_INCR_SYNCPT_COND(T124_VI_MW_ACK_DONE(portno)) |
		host1x_syncpt_id(chan->mw_ack_sp[0]);
	tegra_vi_write(chan, TEGRA_VI_CFG_VI_INCR_SYNCPT, value);

	vi_csi_write(chan, portno, TEGRA_VI_CSI_SINGLE_SHOT, SINGLE_SHOT_CAPTURE);

	err = host1x_syncpt_wait(chan->frame_start_sp[0], fs_thresh,
				 TEGRA_VI_SYNCPT_WAIT_TIMEOUT, &value);
	if (err) {
		dev_err_ratelimited(&chan->video.dev,
				    "frame start syncpt timeout: %d (VI_CSI_%u error 0x%08x, syncpt error 0x%08x)\n",
				    err, portno,
				    vi_csi_read(chan, portno, TEGRA_VI_CSI_ERROR_STATUS),
				    tegra_vi_read(chan, TEGRA_VI_CFG_VI_INCR_SYNCPT_ERROR));
		/* account for the events that did not happen */
		host1x_syncpt_incr(chan->frame_start_sp[0]);
		spin_lock(&chan->sp_incr_lock[0]);
		host1x_syncpt_incr(chan->mw_ack_sp[0]);
		spin_unlock(&chan->sp_incr_lock[0]);
		tegra124_channel_capture_error_recover(chan);
		release_buffer(chan, buf, VB2_BUF_STATE_ERROR);
		return err;
	}

	spin_lock(&chan->done_lock);
	list_add_tail(&buf->queue, &chan->done);
	spin_unlock(&chan->done_lock);

	wake_up_interruptible(&chan->done_wait);

	return 0;
}

static void tegra124_channel_capture_done(struct tegra_vi_channel *chan,
					  struct tegra_channel_buffer *buf)
{
	enum vb2_buffer_state state = VB2_BUF_STATE_DONE;
	u32 value;
	int ret;

	ret = host1x_syncpt_wait(chan->mw_ack_sp[0], buf->mw_ack_sp_thresh[0],
				 TEGRA_VI_SYNCPT_WAIT_TIMEOUT, &value);
	if (ret) {
		state = VB2_BUF_STATE_ERROR;
		spin_lock(&chan->sp_incr_lock[0]);
		host1x_syncpt_incr(chan->mw_ack_sp[0]);
		spin_unlock(&chan->sp_incr_lock[0]);
		dev_err_ratelimited(&chan->video.dev,
				    "MW_ACK_DONE syncpt timeout: %d\n", ret);
		/* the start thread resets the channel before its next shot */
		WRITE_ONCE(chan->mw_recover, true);
	}

	release_buffer(chan, buf, state);
}

static int chan_capture_kthread_start(void *data)
{
	struct tegra_vi_channel *chan = data;
	struct tegra_channel_buffer *buf;
	unsigned int retries = 0;
	int err = 0;

	while (1) {
		/*
		 * A frame in flight through the ISP is finished here when no new
		 * buffer arrives in time to be queued behind it.
		 */
		while (chan->isp_prev && !kthread_should_stop() &&
		       list_empty(&chan->capture)) {
			if (tegra124_isp_frame_ready(chan->isp)) {
				tegra124_isp_complete_prev(chan);
				break;
			}
			wait_event_interruptible_timeout(chan->start_wait,
							 kthread_should_stop() ||
							 !list_empty(&chan->capture),
							 msecs_to_jiffies(2));
		}

		wait_event_interruptible(chan->start_wait,
					 kthread_should_stop() ||
					 (!list_empty(&chan->capture) && !err));

		if (kthread_should_stop())
			break;

		spin_lock(&chan->start_lock);
		if (list_empty(&chan->capture)) {
			spin_unlock(&chan->start_lock);
			continue;
		}

		buf = list_first_entry(&chan->capture,
				       struct tegra_channel_buffer, queue);
		list_del_init(&buf->queue);
		spin_unlock(&chan->start_lock);

		if (chan->isp)
			err = tegra124_channel_capture_frame_isp(chan, buf);
		else
			err = tegra124_channel_capture_frame(chan, buf);
		if (!err) {
			retries = 0;
			continue;
		}

		if (retries++ > chan->syncpt_timeout_retry)
			vb2_queue_error(&chan->queue);
		else
			err = 0;
	}

	/* the sensor still streams: let the frame in flight finish */
	if (chan->isp_prev)
		tegra124_isp_complete_prev(chan);

	return 0;
}

static int chan_capture_kthread_finish(void *data)
{
	struct tegra_vi_channel *chan = data;
	struct tegra_channel_buffer *buf;

	while (1) {
		wait_event_interruptible(chan->done_wait,
					 !list_empty(&chan->done) ||
					 kthread_should_stop());

		buf = dequeue_buf_done(chan);
		while (buf) {
			tegra124_channel_capture_done(chan, buf);
			buf = dequeue_buf_done(chan);
		}

		if (kthread_should_stop())
			break;
	}

	return 0;
}

static s64 tegra124_source_pixel_rate(struct tegra_vi_channel *chan)
{
	struct v4l2_subdev *src = tegra_channel_get_remote_source_subdev(chan);
	struct v4l2_ctrl *ctrl;

	if (!src || !src->ctrl_handler)
		return 0;

	ctrl = v4l2_ctrl_find(src->ctrl_handler, V4L2_CID_PIXEL_RATE);

	return ctrl ? v4l2_ctrl_g_ctrl_int64(ctrl) : 0;
}

/*
 * Set the VI clock to what the streaming channels need: the default rate,
 * or above it the highest pixel rate + 20 %, capped at vi_clk_max_hz.
 */
static void tegra124_vi_update_clock(struct tegra_vi_channel *chan, bool on)
{
	struct tegra_vi *vi = chan->vi;
	unsigned long base = vi->soc->vi_max_clk_hz;
	unsigned long cap = max_t(unsigned long, vi_clk_max_hz, base);
	unsigned long need = 0, rate, old;
	struct tegra_vi_channel *c;
	s64 pixel_rate;
	int err;

	if (on) {
		pixel_rate = tegra124_source_pixel_rate(chan);
		if (chan->isp && isp_vi_clk_hz)
			pixel_rate = div_u64((u64)isp_vi_clk_hz * 5, 6);
		if (pixel_rate > 0)
			need = min_t(u64, div_u64(pixel_rate * 6, 5), ULONG_MAX);
		if (need > cap)
			dev_warn(&chan->video.dev,
				 "pixel rate %lld needs a %lu Hz VI clock, capped at %lu Hz: expect MW_ACK_DONE timeouts\n",
				 pixel_rate, need, cap);
	}

	mutex_lock(&tegra124_vi_clk_lock);

	chan->vi_clk_need = need;

	/* the VI follows the ISP on PLL_C4: leave its rate alone */
	if (tegra124_vi_pllc4_chan) {
		mutex_unlock(&tegra124_vi_clk_lock);
		return;
	}

	rate = base;
	list_for_each_entry(c, &vi->vi_chans, list)
		rate = max(rate, c->vi_clk_need);
	rate = min(rate, cap);

	/* the divider rounds down: if that falls short, take the cap */
	if (rate > base) {
		long r = clk_round_rate(vi->clk, rate);

		if (r > 0 && r < rate)
			rate = cap;
	}

	old = clk_get_rate(vi->clk);
	if (clk_round_rate(vi->clk, rate) != old) {
		err = clk_set_rate(vi->clk, rate);
		if (err)
			dev_err(&chan->video.dev, "VI clock %lu Hz: %d\n",
				rate, err);
		else
			dev_info(&chan->video.dev, "VI clock %lu -> %lu Hz\n",
				 old, clk_get_rate(vi->clk));
	}

	mutex_unlock(&tegra124_vi_clk_lock);
}

/* move the VI onto the ISP's PLL_C4 (on) or back to its saved parent */
static void tegra124_vi_isp_clock(struct tegra_vi_channel *chan, bool on)
{
	struct tegra_vi *vi = chan->vi;
	struct clk *pllc4, *old;
	int err;

	mutex_lock(&tegra124_vi_clk_lock);

	if (!on) {
		if (tegra124_vi_pllc4_chan == chan) {
			err = clk_set_parent(vi->clk, tegra124_vi_pllc4_saved);
			if (err)
				dev_err(&chan->video.dev, "VI clock parent restore: %d\n", err);
			tegra124_vi_pllc4_chan = NULL;
			tegra124_vi_pllc4_saved = NULL;
		}
		mutex_unlock(&tegra124_vi_clk_lock);
		return;
	}

	if (!isp_vi_pllc4 || tegra124_vi_pllc4_chan || !tegra124_isp_on_pllc4(chan->isp)) {
		mutex_unlock(&tegra124_vi_clk_lock);
		return;
	}

	pllc4 = clk_get_sys(NULL, "pll_c4");
	if (IS_ERR(pllc4)) {
		mutex_unlock(&tegra124_vi_clk_lock);
		return;
	}

	if (isp_vi_pllc4_max_hz && clk_get_rate(pllc4) > isp_vi_pllc4_max_hz) {
		dev_info(&chan->video.dev,
			 "PLL_C4 at %lu Hz is above isp_vi_pllc4_max_hz: VI stays at %lu Hz\n",
			 clk_get_rate(pllc4), clk_get_rate(vi->clk));
		clk_put(pllc4);
		mutex_unlock(&tegra124_vi_clk_lock);
		return;
	}

	old = clk_get_parent(vi->clk);
	err = clk_set_parent(vi->clk, pllc4);
	if (!err) {
		tegra124_vi_pllc4_chan = chan;
		tegra124_vi_pllc4_saved = old;
		err = clk_set_rate(vi->clk, clk_get_rate(pllc4));
	}
	if (err)
		dev_warn(&chan->video.dev, "VI clock on PLL_C4: %d\n", err);
	else
		dev_info(&chan->video.dev, "VI clock %lu Hz from PLL_C4 (with the ISP)\n",
			 clk_get_rate(vi->clk));
	clk_put(pllc4);

	mutex_unlock(&tegra124_vi_clk_lock);
}

static int tegra124_vi_start_streaming(struct vb2_queue *vq, u32 count)
{
	struct tegra_vi_channel *chan = vb2_get_drv_priv(vq);
	struct media_pipeline *pipe = &chan->video.pipe;
	u8 portno = chan->portnos[0];
	u32 val;
	int ret;

	tegra_vi_write(chan, TEGRA_VI_CFG_CG_CTRL, vi_cg ? VI_CG_2ND_LEVEL_EN : 0);

	val = tegra_vi_read(chan, TEGRA_VI_CFG_VI_INCR_SYNCPT_ERROR);
	tegra_vi_write(chan, TEGRA_VI_CFG_VI_INCR_SYNCPT_ERROR, val);

	/* drop INCR_SYNCPT methods instead of stalling when the FIFO is full */
	tegra_vi_write(chan, TEGRA_VI_CFG_VI_INCR_SYNCPT_CNTRL,
		       VI_INCR_SYNCPT_NO_STALL);

	ret = video_device_pipeline_start(&chan->video, pipe);
	if (ret < 0)
		goto error_pipeline_start;

	vi_step(chan, "start VI_CSI_%u %ux%u%s", portno, chan->format.width,
		chan->format.height, chan->isp ? " through the ISP" : "");
	tegra124_vi_update_clock(chan, true);

	chan->mw_recover = false;
	tegra124_channel_vi_soft_reset(chan);
	tegra124_channel_capture_setup(chan);
	vi_step(chan, "VI channel set up");

	if (chan->isp) {
		struct v4l2_subdev *src = tegra_channel_get_remote_source_subdev(chan);
		struct tegra_isp_vi_shot shot;

		/*
		 * Re-apply the video format to the sensor: another opener can
		 * leave the sensor in a different mode, and the ISP warm-up
		 * then fails with a CSI error.
		 */
		if (src && chan->fmtinfo) {
			struct v4l2_subdev_format sf = {
				.which = V4L2_SUBDEV_FORMAT_ACTIVE,
				.pad = 0,
			};

			v4l2_fill_mbus_format(&sf.format, &chan->format,
					      chan->fmtinfo->code);
			ret = v4l2_subdev_call(src, pad, set_fmt, NULL, &sf);
			if (ret < 0 && ret != -ENOIOCTLCMD)
				dev_warn(&chan->video.dev,
					 "sensor format %ux%u not re-applied: %d\n",
					 chan->format.width, chan->format.height, ret);
			else if (sf.format.width != chan->format.width ||
				 sf.format.height != chan->format.height)
				dev_warn(&chan->video.dev,
					 "sensor mode %ux%u differs from the video format %ux%u\n",
					 sf.format.width, sf.format.height,
					 chan->format.width, chan->format.height);
			ret = 0;
		}

		tegra124_isp_set_sensor(chan->isp,
					src && strstr(src->name, "imx179") ?
					"imx179" : "ov5693");
		tegra124_isp_shot(chan, &shot);
		ret = tegra124_isp_open(chan->isp, chan->format.width,
					chan->format.height,
					tegra124_isp_session_rate(chan), &shot);
		if (ret < 0)
			goto error_set_stream;
		tegra124_vi_isp_clock(chan, true);
	}

	chan->isp_hblank = -1;
	chan->isp_vblank = -1;
	chan->isp_prev = NULL;
	if (chan->isp) {
		chan->isp_hblank = tegra124_isp_pace_source(chan);
		tegra124_3a_start(chan);
	}

	vi_step(chan, "sensor on");
	ret = tegra_channel_set_stream(chan, true);
	if (ret < 0)
		goto error_isp;
	vi_step(chan, "sensor streaming");

	if (chan->isp) {
		struct tegra_isp_vi_shot shot;

		/* the warm-up frames need the sensor streaming */
		tegra124_isp_shot(chan, &shot);
		ret = tegra124_isp_warmup(chan->isp, &shot);
		if (ret < 0) {
			dev_err(&chan->video.dev, "ISP warm-up failed: %d\n", ret);
			goto error_kthread_start;
		}
		tegra124_isp_repace_source(chan, isp_frame_clk_per_px);
	}

	chan->sequence = 0;

	chan->kthread_start_capture = kthread_run(chan_capture_kthread_start,
						  chan, "%s:0",
						  chan->video.name);
	if (IS_ERR(chan->kthread_start_capture)) {
		ret = PTR_ERR(chan->kthread_start_capture);
		chan->kthread_start_capture = NULL;
		dev_err(&chan->video.dev,
			"failed to run capture start kthread: %d\n", ret);
		goto error_kthread_start;
	}

	chan->kthread_finish_capture = kthread_run(chan_capture_kthread_finish,
						   chan, "%s:1",
						   chan->video.name);
	if (IS_ERR(chan->kthread_finish_capture)) {
		ret = PTR_ERR(chan->kthread_finish_capture);
		chan->kthread_finish_capture = NULL;
		dev_err(&chan->video.dev,
			"failed to run capture finish kthread: %d\n", ret);
		goto error_kthread_done;
	}

	dev_dbg(&chan->video.dev, "VI_CSI_%u streaming %ux%u fmt %u dt 0x%x\n",
		portno, chan->format.width, chan->format.height,
		chan->fmtinfo->img_fmt, chan->fmtinfo->img_dt);

	return 0;

error_kthread_done:
	kthread_stop(chan->kthread_start_capture);
error_kthread_start:
	tegra_channel_set_stream(chan, false);
error_isp:
	if (chan->isp) {
		tegra124_vi_isp_clock(chan, false);
		tegra124_isp_close(chan->isp);
		tegra124_isp_unpace_source(chan);
		tegra124_3a_stop(chan);
	}
error_set_stream:
	video_device_pipeline_stop(&chan->video);
	tegra124_vi_update_clock(chan, false);
error_pipeline_start:
	tegra_channel_release_buffers(chan, VB2_BUF_STATE_QUEUED);
	return ret;
}

static void tegra124_vi_stop_streaming(struct vb2_queue *vq)
{
	struct tegra_vi_channel *chan = vb2_get_drv_priv(vq);

	if (chan->kthread_start_capture) {
		kthread_stop(chan->kthread_start_capture);
		chan->kthread_start_capture = NULL;
	}

	if (chan->kthread_finish_capture) {
		kthread_stop(chan->kthread_finish_capture);
		chan->kthread_finish_capture = NULL;
	}

	vi_step(chan, "stop: capture threads stopped, sensor off");
	tegra_channel_set_stream(chan, false);
	if (chan->isp) {
		tegra124_vi_isp_clock(chan, false);
		tegra124_isp_close(chan->isp);
		tegra124_isp_unpace_source(chan);
		tegra124_3a_stop(chan);
	}

	/*
	 * Leave the channel idle, as the vendor driver does after a capture,
	 * and reset it before the buffers go back: after a memory write
	 * timeout the writer may still own one of them.
	 */
	vi_csi_write(chan, chan->portnos[0], TEGRA_VI_CSI_IMAGE_DEF, 0);
	tegra124_channel_vi_soft_reset(chan);
	chan->mw_recover = false;

	tegra_channel_release_buffers(chan, VB2_BUF_STATE_ERROR);
	video_device_pipeline_stop(&chan->video);
	tegra124_vi_update_clock(chan, false);
	vi_step(chan, "stopped");
}

/* VI pixel memory formats used here (Tegra210 numbering) */
enum tegra124_image_format {
	TEGRA124_IMAGE_FORMAT_T_L8 = 16,
	TEGRA124_IMAGE_FORMAT_T_R16_I = 32,
};

#define TEGRA124_VIDEO_FMT(DATA_TYPE, BIT_WIDTH, MBUS_CODE, BPP,	\
			   FORMAT, FOURCC)				\
{									\
	TEGRA_IMAGE_DT_##DATA_TYPE,					\
	BIT_WIDTH,							\
	MEDIA_BUS_FMT_##MBUS_CODE,					\
	BPP,								\
	TEGRA124_IMAGE_FORMAT_##FORMAT,					\
	V4L2_PIX_FMT_##FOURCC,						\
}

/* RAW Bayer only: no YUV/RGB sensors on the supported boards yet */
static const struct tegra_video_format tegra124_video_formats[] = {
	/* RAW 8 */
	TEGRA124_VIDEO_FMT(RAW8, 8, SRGGB8_1X8, 1, T_L8, SRGGB8),
	TEGRA124_VIDEO_FMT(RAW8, 8, SGRBG8_1X8, 1, T_L8, SGRBG8),
	TEGRA124_VIDEO_FMT(RAW8, 8, SGBRG8_1X8, 1, T_L8, SGBRG8),
	TEGRA124_VIDEO_FMT(RAW8, 8, SBGGR8_1X8, 1, T_L8, SBGGR8),
	/* RAW 10, written as 16-bit little endian words */
	TEGRA124_VIDEO_FMT(RAW10, 10, SRGGB10_1X10, 2, T_R16_I, SRGGB10),
	TEGRA124_VIDEO_FMT(RAW10, 10, SGRBG10_1X10, 2, T_R16_I, SGRBG10),
	TEGRA124_VIDEO_FMT(RAW10, 10, SGBRG10_1X10, 2, T_R16_I, SGBRG10),
	TEGRA124_VIDEO_FMT(RAW10, 10, SBGGR10_1X10, 2, T_R16_I, SBGGR10),
	/* RAW 12 */
	TEGRA124_VIDEO_FMT(RAW12, 12, SRGGB12_1X12, 2, T_R16_I, SRGGB12),
	TEGRA124_VIDEO_FMT(RAW12, 12, SGRBG12_1X12, 2, T_R16_I, SGRBG12),
	TEGRA124_VIDEO_FMT(RAW12, 12, SGBRG12_1X12, 2, T_R16_I, SGBRG12),
	TEGRA124_VIDEO_FMT(RAW12, 12, SBGGR12_1X12, 2, T_R16_I, SBGGR12),
};

/* through the ISP: Bayer RAW10 on the wire, YUV 4:2:0 in memory */
static const struct tegra_video_format tegra124_isp_video_formats[] = {
	TEGRA124_VIDEO_FMT(RAW10, 10, SBGGR10_1X10, 1, T_R16_I, YUV420),
	TEGRA124_VIDEO_FMT(RAW10, 10, SRGGB10_1X10, 1, T_R16_I, YUV420),
	TEGRA124_VIDEO_FMT(RAW10, 10, SGRBG10_1X10, 1, T_R16_I, YUV420),
	TEGRA124_VIDEO_FMT(RAW10, 10, SGBRG10_1X10, 1, T_R16_I, YUV420),
};

static const struct tegra_vi_soc tegra124_vi_isp_soc;

static void tegra124_vi_put_isps(struct tegra_vi *vi)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(vi->port_isp); i++) {
		if (vi->port_isp[i] && vi->port_isp[i] != vi->isp)
			tegra124_isp_put(vi->port_isp[i]);
		vi->port_isp[i] = NULL;
		vi->port_dma_dev[i] = NULL;
	}
	if (vi->isp) {
		tegra124_isp_put(vi->isp);
		vi->isp = NULL;
		vi->dma_dev = NULL;
		vi->soc = &tegra124_vi_soc;
	}
}

/*
 * nvidia,isp: one ISP for every port, or one per port in port order (stock: ISP-A for the rear on
 * VI_CSI_0, ISP-B for the front on VI_CSI_1). A port whose ISP is missing or disabled captures through
 * the first one found.
 */
static int tegra124_vi_enable(struct tegra_vi *vi, bool on)
{
	struct device_node *np;
	struct tegra_isp *tisp;
	int i, n;

	if (!on) {
		tegra124_vi_put_isps(vi);
		return 0;
	}

	if (!isp)
		return 0;

	n = of_count_phandle_with_args(vi->dev->of_node, "nvidia,isp", NULL);
	if (n <= 0)
		return 0;
	n = min_t(int, n, ARRAY_SIZE(vi->port_isp));

	for (i = 0; i < n; i++) {
		np = of_parse_phandle(vi->dev->of_node, "nvidia,isp", i);
		if (!np)
			continue;
		if (!of_device_is_available(np)) {
			of_node_put(np);
			continue;
		}

		tisp = tegra124_isp_get(np);
		of_node_put(np);
		if (IS_ERR(tisp)) {
			if (PTR_ERR(tisp) == -EPROBE_DEFER) {
				tegra124_vi_put_isps(vi);
				return -EPROBE_DEFER;
			}
			dev_warn(vi->dev, "ISP %d unavailable (%pe)\n", i, tisp);
			continue;
		}

		if (!device_link_add(vi->dev, tegra124_isp_dev(tisp),
				     DL_FLAG_AUTOREMOVE_CONSUMER))
			dev_warn(vi->dev, "failed to link to the ISP\n");

		if (n > 1) {
			vi->port_isp[i] = tisp;
			vi->port_dma_dev[i] = tegra124_isp_dev(tisp);
		}
		if (!vi->isp) {
			vi->isp = tisp;
			vi->dma_dev = tegra124_isp_dev(tisp);
		}
		dev_info(vi->dev, "port %s captures through %s\n", n > 1 ? (i ? "1" : "0") : "0/1",
			 dev_name(tegra124_isp_dev(tisp)));
	}

	if (vi->isp)
		vi->soc = &tegra124_vi_isp_soc;
	else
		dev_warn(vi->dev, "no ISP available, raw capture\n");

	return 0;
}

static const struct tegra_vi_ops tegra124_vi_ops = {
	.vi_enable = tegra124_vi_enable,
	.channel_host1x_syncpt_init = tegra124_channel_host1x_syncpt_init,
	.channel_host1x_syncpt_free = tegra124_channel_host1x_syncpt_free,
	.vi_fmt_align = tegra124_fmt_align,
	.vi_start_streaming = tegra124_vi_start_streaming,
	.vi_stop_streaming = tegra124_vi_stop_streaming,
};

const struct tegra_vi_soc tegra124_vi_soc = {
	.video_formats = tegra124_video_formats,
	.nformats = ARRAY_SIZE(tegra124_video_formats),
	.default_video_format = &tegra124_video_formats[4],
	.ops = &tegra124_vi_ops,
	.hw_revision = 2,
	.vi_max_channels = 2,
	/* the rate the Mi Pad 1 bring-up captured with; no VI DVFS entry yet */
	.vi_max_clk_hz = 204000000,
};

static const struct tegra_vi_soc tegra124_vi_isp_soc = {
	.video_formats = tegra124_isp_video_formats,
	.nformats = ARRAY_SIZE(tegra124_isp_video_formats),
	.default_video_format = &tegra124_isp_video_formats[0],
	.ops = &tegra124_vi_ops,
	.hw_revision = 2,
	.vi_max_channels = 2,
	.vi_max_clk_hz = 204000000,
};

/*
 * CSI
 */
struct tegra124_csi_port {
	unsigned int pp;	/* pixel parser offset */
	unsigned int cil;	/* CIL brick offset */
	u32 source;		/* PIXEL_STREAM_CONTROL0 stream source */
};

static const struct tegra124_csi_port tegra124_csi_ports[T124_CSI_NUM_PORTS] = {
	[T124_CSI_PORT_A] = { T124_CSI_PP_A, T124_CSI_CIL_A, 0 },
	[T124_CSI_PORT_B] = { T124_CSI_PP_B, T124_CSI_CIL_B, 1 },
	[T124_CSI_PORT_E] = { T124_CSI_PP_B, T124_CSI_CIL_E, 1 },
};

static void csi_write(struct tegra_csi *csi, unsigned int addr, u32 val)
{
	writel_relaxed(val, csi->iomem + addr);
}

static u32 csi_read(struct tegra_csi *csi, unsigned int addr)
{
	return readl_relaxed(csi->iomem + addr);
}

static void pp_write(struct tegra_csi *csi, u8 portno, u32 addr, u32 val)
{
	csi_write(csi, tegra124_csi_ports[portno].pp + addr, val);
}

static u32 pp_read(struct tegra_csi *csi, u8 portno, u32 addr)
{
	return csi_read(csi, tegra124_csi_ports[portno].pp + addr);
}

static void cil_write(struct tegra_csi *csi, u8 portno, u32 addr, u32 val)
{
	csi_write(csi, tegra124_csi_ports[portno].cil + addr, val);
}

static u32 cil_read(struct tegra_csi *csi, u8 portno, u32 addr)
{
	return csi_read(csi, tegra124_csi_ports[portno].cil + addr);
}

static void tegra124_csi_phy_command(struct tegra_csi *csi, u8 portno,
				     unsigned int lanes, bool enable)
{
	u32 val = csi_read(csi, T124_CSI_PHY_CIL_COMMAND);

	/* the A/B and C/D/E halves are separate cameras: keep the other half */
	switch (portno) {
	case T124_CSI_PORT_E:
		val &= T124_PHY_AB_MASK;
		val |= enable ? T124_PHY_E_ENABLE : T124_PHY_E_DISABLE;
		break;
	case T124_CSI_PORT_A:
		val &= T124_PHY_CDE_MASK;
		if (lanes == 4)
			val |= enable ? T124_PHY_A_ENABLE | T124_PHY_B_ENABLE :
					T124_PHY_A_DISABLE | T124_PHY_B_DISABLE;
		else
			val |= (enable ? T124_PHY_A_ENABLE : T124_PHY_A_DISABLE) |
			       T124_PHY_B_DISABLE;
		break;
	case T124_CSI_PORT_B:
		val &= T124_PHY_CDE_MASK;
		val |= (enable ? T124_PHY_B_ENABLE : T124_PHY_B_DISABLE) |
		       T124_PHY_A_DISABLE;
		break;
	}

	csi_write(csi, T124_CSI_PHY_CIL_COMMAND, val);
}

static void tegra124_csi_cil_reset(struct tegra_csi *csi, u8 portno, u32 val)
{
	if (portno == T124_CSI_PORT_E)
		cil_write(csi, portno, TEGRA_CSI_CIL_E_SW_SENSOR_RESET, val);
	else
		cil_write(csi, portno, TEGRA_CSI_CIL_SW_SENSOR_RESET, val);
}

static void tegra124_csi_clear_status(struct tegra_csi *csi, u8 portno)
{
	pp_write(csi, portno, TEGRA_CSI_PIXEL_PARSER_STATUS, 0xffffffff);
	cil_write(csi, portno, TEGRA_CSI_CIL_STATUS, 0xffffffff);
	if (portno != T124_CSI_PORT_E)
		cil_write(csi, portno, TEGRA_CSI_CILX_STATUS, 0xffffffff);
}

static void tegra124_csi_log_status(struct tegra_csi *csi, u8 portno)
{
	dev_dbg(csi->dev, "port %u: PP status 0x%08x CIL status 0x%08x PHY command 0x%08x\n",
		portno, pp_read(csi, portno, TEGRA_CSI_PIXEL_PARSER_STATUS),
		cil_read(csi, portno, TEGRA_CSI_CIL_STATUS),
		csi_read(csi, T124_CSI_PHY_CIL_COMMAND));
}

static void tegra124_csi_error_recover(struct tegra_csi_channel *csi_chan)
{
	struct tegra_csi *csi = csi_chan->csi;
	u8 portno = csi_chan->csi_port_nums[0];

	tegra124_csi_log_status(csi, portno);

	pp_write(csi, portno, TEGRA_CSI_PP_SW_SENSOR_RESET, 0x1);
	tegra124_csi_cil_reset(csi, portno, 0x1);
	if (portno == T124_CSI_PORT_A && csi_chan->numlanes == 4)
		cil_write(csi, T124_CSI_PORT_B, TEGRA_CSI_CIL_SW_SENSOR_RESET, 0x1);
	usleep_range(10, 20);
	if (portno == T124_CSI_PORT_A && csi_chan->numlanes == 4)
		cil_write(csi, T124_CSI_PORT_B, TEGRA_CSI_CIL_SW_SENSOR_RESET, 0x0);
	tegra124_csi_cil_reset(csi, portno, 0x0);
	pp_write(csi, portno, TEGRA_CSI_PP_SW_SENSOR_RESET, 0x0);

	tegra124_csi_clear_status(csi, portno);
}

static int tegra124_csi_start_streaming(struct tegra_csi_channel *csi_chan)
{
	struct tegra_csi *csi = csi_chan->csi;
	u8 portno = csi_chan->csi_port_nums[0];
	unsigned int lanes = csi_chan->numlanes;
	u32 cmd;

	if (portno >= T124_CSI_NUM_PORTS ||
	    (portno == T124_CSI_PORT_E && lanes != 1) ||
	    (portno == T124_CSI_PORT_B && lanes > 2))
		return -EINVAL;

	if (csi_chan->pg_mode)
		return -EOPNOTSUPP;

	/* CIL brick pad setup, as the vendor driver programs it */
	switch (portno) {
	case T124_CSI_PORT_E:
		/* CIL E clocks from the C/D brick: C/D in the x4 clock mode */
		csi_write(csi, T124_CSI_CIL_C + TEGRA_CSI_CIL_PAD_CONFIG0,
			  BRICK_CLOCK_A_4X);
		csi_write(csi, T124_CSI_CIL_D + TEGRA_CSI_CIL_PAD_CONFIG0, 0);
		csi_write(csi, T124_CSI_CIL_C + TEGRA_CSI_CIL_INTERRUPT_MASK, 0);
		csi_write(csi, T124_CSI_CIL_D + TEGRA_CSI_CIL_INTERRUPT_MASK, 0);
		cil_write(csi, portno, TEGRA_CSI_CIL_PAD_CONFIG0, 0);
		break;
	case T124_CSI_PORT_A:
		if (lanes == 4) {
			cil_write(csi, portno, TEGRA_CSI_CIL_PAD_CONFIG0,
				  BRICK_CLOCK_A_4X);
			cil_write(csi, T124_CSI_PORT_B, TEGRA_CSI_CIL_PAD_CONFIG0, 0);
			cil_write(csi, T124_CSI_PORT_B, TEGRA_CSI_CIL_INTERRUPT_MASK, 0);
			cil_write(csi, T124_CSI_PORT_B, TEGRA_CSI_CIL_STATUS, 0xffffffff);
			cil_write(csi, T124_CSI_PORT_B, TEGRA_CSI_CILX_STATUS, 0xffffffff);
			cil_write(csi, T124_CSI_PORT_B, TEGRA_CSI_CIL_PHY_CONTROL,
				  T124_CIL_PHY_CONTROL);
		} else {
			cil_write(csi, portno, TEGRA_CSI_CIL_PAD_CONFIG0, 0);
		}
		break;
	case T124_CSI_PORT_B:
		cil_write(csi, portno, TEGRA_CSI_CIL_PAD_CONFIG0, 0);
		break;
	}

	tegra124_csi_clear_status(csi, portno);
	cil_write(csi, portno, TEGRA_CSI_CIL_INTERRUPT_MASK, 0);
	cil_write(csi, portno, TEGRA_CSI_CIL_PHY_CONTROL, T124_CIL_PHY_CONTROL);

	/* pixel parser setup */
	pp_write(csi, portno, TEGRA_CSI_PIXEL_STREAM_PP_COMMAND,
		 CSI_PP_START_MARKER_FRAME_MAX(0xf) |
		 CSI_PP_SINGLE_SHOT_ENABLE | CSI_PP_RST);
	pp_write(csi, portno, TEGRA_CSI_PIXEL_PARSER_INTERRUPT_MASK, 0);
	pp_write(csi, portno, TEGRA_CSI_PIXEL_STREAM_CONTROL0,
		 ((pp_stock & 1) ? 0x080301f0 : T124_PP_CONTROL0) |
		 tegra124_csi_ports[portno].source);
	pp_write(csi, portno, TEGRA_CSI_PIXEL_STREAM_CONTROL1,
		 (pp_stock & 2) ? 0 : T124_PP_CONTROL1);
	pp_write(csi, portno, TEGRA_CSI_PIXEL_STREAM_GAP, PP_FRAME_MIN_GAP(0x14));
	pp_write(csi, portno, TEGRA_CSI_PIXEL_STREAM_EXPECTED_FRAME, 0);
	pp_write(csi, portno, TEGRA_CSI_INPUT_STREAM_CONTROL,
		 (pp_stock & 4) ? 0x007f0014 | (lanes - 1) :
			    CSI_SKIP_PACKET_THRESHOLD(0x3f) | (lanes - 1));

	tegra124_csi_phy_command(csi, portno, lanes, true);

	/*
	 * Continuous parser by default: a parser in single-shot mode stops
	 * after one frame, and Tegra124 VI single shots do not re-arm it.
	 */
	pp_write(csi, portno, TEGRA_CSI_PIXEL_PARSER_STATUS, 0xffffffff);
	cmd = CSI_PP_START_MARKER_FRAME_MAX(0xf) | CSI_PP_ENABLE;
	if (pp_single_shot)
		cmd |= CSI_PP_SINGLE_SHOT_ENABLE;
	pp_write(csi, portno, TEGRA_CSI_PIXEL_STREAM_PP_COMMAND, cmd);

	dev_dbg(csi->dev, "port %u: %u lane(s), input 0x%08x CIL PHY 0x%08x PHY command 0x%08x\n",
		portno, lanes, pp_read(csi, portno, TEGRA_CSI_INPUT_STREAM_CONTROL),
		cil_read(csi, portno, TEGRA_CSI_CIL_PHY_CONTROL),
		csi_read(csi, T124_CSI_PHY_CIL_COMMAND));

	return 0;
}

static void tegra124_csi_stop_streaming(struct tegra_csi_channel *csi_chan)
{
	struct tegra_csi *csi = csi_chan->csi;
	u8 portno = csi_chan->csi_port_nums[0];

	if (portno >= T124_CSI_NUM_PORTS)
		return;

	tegra124_csi_log_status(csi, portno);
	tegra124_csi_clear_status(csi, portno);

	pp_write(csi, portno, TEGRA_CSI_PIXEL_STREAM_PP_COMMAND,
		 CSI_PP_START_MARKER_FRAME_MAX(0xf) | CSI_PP_DISABLE);
	tegra124_csi_phy_command(csi, portno, csi_chan->numlanes, false);
}

/*
 * All CIL clocks are enabled with the CSI: the vendor driver runs CIL E with
 * the C/D brick enabled. The order keeps tegra_csi_calc_settle_time()
 * (clks[port / 2 + 1]) meaningful should it be used: cilab for A/B, cile
 * for E. The receiver uses the fixed vendor settle value instead.
 */
static const char * const tegra124_csi_cil_clks[] = {
	"csi",
	"cilab",
	"cile",
	"cilcd",
};

static const struct tegra_csi_ops tegra124_csi_ops = {
	.csi_start_streaming = tegra124_csi_start_streaming,
	.csi_stop_streaming = tegra124_csi_stop_streaming,
	.csi_err_recover = tegra124_csi_error_recover,
};

const struct tegra_csi_soc tegra124_csi_soc = {
	.ops = &tegra124_csi_ops,
	.csi_max_channels = T124_CSI_NUM_PORTS,
	.clk_names = tegra124_csi_cil_clks,
	.num_clks = ARRAY_SIZE(tegra124_csi_cil_clks),
};
