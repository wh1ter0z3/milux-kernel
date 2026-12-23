// SPDX-License-Identifier: GPL-2.0-only
/*
 * Tegra124 camera ISP, used inline behind the VI (sensor -> CSI -> VI -> ISP
 * -> memory), on the grate host1x driver.
 *
 * The bring-up order (opening submits, two warm-up frames, the working
 * configuration), the layout of the per-frame job (output geometry, planes,
 * the 0x500 block, OP_DONE/STATS/RD sync point conditions, trigger
 * 0x00c = 5) and the VI-side routing are those of the stock Mi Pad 1 camera
 * as recorded in our nvhost trace of the stock MIUI camera.
 *
 * The ISP has no firmware: it is programmed only by host1x method streams.
 * The configuration words themselves (shading mesh, tone curves, demosaic,
 * colour, statistics windows, ...) are not part of this driver. They are
 * loaded with request_firmware() from a per-sensor container of method
 * streams; this driver only patches buffer addresses, sync point ids and
 * geometry into them by method number. Power, clock and clock gating follow
 * NVIDIA's GPL L4T kernel (ISP_CG_CTRL, VENC partition).
 *
 * Container ("TISP" v1, little endian u32): magic, version, record count;
 * each record: type, width, height, word count, words.
 */
#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/dma-fence.h>
#include <linux/dma-mapping.h>
#include <linux/firmware.h>
#include <linux/interconnect.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/reset.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/uaccess.h>

#include "host1x-compat.h"
#include "tegra124-isp.h"

#define ISP_FW_MAGIC		0x50534954	/* "TISP" */
#define ISP_FW_VERSION		1

enum {
	ISP_REC_OPEN = 1,	/* plain job before the sensor starts */
	ISP_REC_WARMUP,		/* warm-up capture, fed by one VI frame */
	ISP_REC_PLAIN,		/* plain job between the warm-ups */
	ISP_REC_REAL,		/* working configuration for a frame size */
	ISP_REC_CAL,		/* sent in front of every frame */
	ISP_REC_STEADY,		/* diagnostics: steady-state config after the working one */
};

#define ISP_CLASS_A		0x32
#define ISP_CLASS_B		0x34
#define VI_CLASS		0x30
#define HOST1X_CLASS		0x01
#define HOST1X_WAIT_SYNCPT	0x08

/* registers written directly (MMIO) */
#define ISP_CG_CTRL		0x074
#define  ISP_CG_2ND_LEVEL_EN	BIT(0)
#define ISP_PIO_0FC		0x0fc	/* the stock's only direct write */

/* methods (register byte offset / 4) */
#define ISP_INCR_SYNCPT		0x000
#define ISP_TRIGGER		0x00c
#define  ISP_TRIGGER_SENSOR	0x5
#define ISP_DMA_LAYOUT		0x018	/* 5 words */
#define ISP_WORK_BUF		0x054
#define ISP_WARM_STATS		0x100
#define ISP_PROC		0x500	/* 6 words */
#define ISP_LS_CTRL		0xd00	/* 10 words */
#define ISP_CSC			0x600	/* RGB -> YCbCr, 16 words */
#define  ISP_CSC_COEF		5	/* 6 words: Cr, Y, Cb rows, s3.12 pairs */
#define ISP_TONE		0x650	/* tone curve control */
#define ISP_TONE_LUT		0x651	/* 4 x {index, data port}, 257 entries */
#define  ISP_TONE_ENTRIES	257
#define  ISP_TONE_ON		1	/* stock steady state */
#define  ISP_TONE_OFF		3	/* stock opening state */
#define ISP_BLC_OFF		0x203	/* 2 words: black level subtraction */
#define ISP_WB			0x700
#define  ISP_WB_B		5
#define  ISP_WB_R		11
#define ISP_CCM			0x750	/* 3x3 linear-RGB matrix (0x755..0x75a, s4.12) */
#define  ISP_CCM_COEF		5
#define ISP_LS_BANK		0xd09	/* write bank + index (0xd0a) + mesh port (0xd0b) */
#define ISP_LS_WORDS		480

#define ISP_CAL_MAGIC		0x4c414354	/* "TCAL" */
#define ISP_CAL_VERSION		1
#define ISP_CAL_FLAG_BL		BIT(0)
#define ISP_CAL_FLAG_TONE	BIT(1)
#define ISP_CAL_FLAG_LSC	BIT(2)
#define ISP_CAL_FLAG_CCM	BIT(3)
#define ISP_CAL_MAX_CCMS	4
#define ISP_STATS_A		0x800
#define ISP_STATS_B		0x820
#define ISP_TILE		0xc00
#define ISP_OUT_WIDTH		0xe00
#define ISP_OUT_HEIGHT		0xe01
#define ISP_OUT_FORMAT		0xe02
#define ISP_OUT_E03		0xe03
#define ISP_OUT_Y		0xe04	/* address, 0, stride */
#define ISP_OUT_U		0xe07
#define ISP_OUT_V		0xe0a

#define ISP_SP_OP_DONE		4
#define ISP_SP_STATS_DONE	5
#define ISP_SP_RD_DONE		6

/* events with a sync point of their own in isp_split mode */
enum {
	ISP_EV_OP_DONE,
	ISP_EV_STATS_DONE,
	ISP_EV_RD_DONE,
	ISP_EV_VI_FS,
	ISP_EV_VI_FE,
	ISP_EV_NUM,
};

static const char * const isp_ev_names[ISP_EV_NUM] = {
	"op", "stats", "rd", "vi-fs", "vi-fe",
};

/*
 * Output format word 0xe02: the low half is the memory format in the VI's
 * numbering, 230 = T_Y8__U8__V8_N420 (TRM 28.6.4, VI_CSI_n_IMAGE_DEF
 * FORMAT), the third byte the surface layout, 254 = BLOCK_LINEAR or
 * 0 = PITCH_LINEAR (TRM 28.6.6, VI_CSI_n_MEM_TILING), the top byte the
 * block height (log2 GOBs, 4 = 16 GOBs = 128 rows, TRM 16.6.1). The stock
 * camera writes 0x04fe00e6: YUV420, three planes, block-linear.
 */
#define ISP_FMT_YUV420_BL	0x04fe00e6
#define ISP_FMT_YUV420_PL	0x000000e6

#define ISP_WORK_SIZE		SZ_512K
#define ISP_STATS_SIZE		SZ_512K
#define ISP_WARM_SIZE		SZ_64K
#define ISP_CMD_WORDS		8192
#define ISP_INJECT_WORDS	512

#define ISP_JOB_TIMEOUT_MS	500

#define OP_SETCLASS(c)		((c) << 6)
#define OP_INCR(m, n)		((1u << 28) | ((m) << 16) | (n))
#define OP_NONINCR(m, n)	((2u << 28) | ((m) << 16) | (n))
#define OP_IMM(m, v)		((4u << 28) | ((m) << 16) | ((v) & 0xffff))

static char *isp_firmware = "nvidia/tegra124/isp-ov5693.bin";
module_param_named(isp_firmware, isp_firmware, charp, 0644);
MODULE_PARM_DESC(isp_firmware, "Tegra124 ISP: configuration container");

static bool isp_pitch = true;
module_param(isp_pitch, bool, 0644);
MODULE_PARM_DESC(isp_pitch,
		 "Tegra124 ISP: pitch-linear YU12 output, readable by any application (experimental; default block-linear as stock)");

static bool isp_trace;
module_param(isp_trace, bool, 0644);
MODULE_PARM_DESC(isp_trace,
		 "Tegra124 ISP: log every bring-up step (KERN_NOTICE, for pstore/ramoops after a hang)");

/*
 * Progress markers. They go out at KERN_NOTICE so that, with the console
 * log level raised (dmesg -n 8), the ramoops console records each one
 * synchronously before the next step touches the hardware.
 */
#define isp_step(isp, fmt, ...)						\
	do {								\
		if (isp_trace && !(isp)->quiet)			\
			dev_notice((isp)->dev, "step: " fmt "\n",	\
				   ##__VA_ARGS__);			\
	} while (0)

/*
 * Diagnostics: every ISP condition (OP_DONE, STATS_DONE, RD_DONE) and the VI
 * frame start/end of a capture job go to a sync point of their own, so that
 * a job that does not complete says which events did arrive.
 */
static bool isp_split;
module_param(isp_split, bool, 0644);
MODULE_PARM_DESC(isp_split,
		 "Tegra124 ISP: diagnostics, one sync point per ISP/VI event, report which arrive");

/*
 * 408 MHz (PLL_P / 1) is the fastest rate on PLL_P and, per NVIDIA's Tegra124
 * core DVFS table (L4T R21 tegra12_dvfs.c, "isp"), needs only the lowest core
 * voltage level. The ISP is slow per pixel (see tegra124.c, isp_clk_per_px).
 */
static uint isp_clk_hz = 408000000;
module_param(isp_clk_hz, uint, 0644);
MODULE_PARM_DESC(isp_clk_hz, "Tegra124 ISP: clock rate at session start (Hz, default 408 MHz, 0 = keep)");

static bool isp_shot_full = true;
module_param(isp_shot_full, bool, 0644);
MODULE_PARM_DESC(isp_shot_full,
		 "Tegra124 ISP: the VI shot rewrites ISPINTF and IMAGE_DEF..IMAGE_DT by method (default on)");

/*
 * Method 0x054 (next to the 0x053 enable): the stock opening and warm-up
 * streams carry 0 there; its working and steady-state configurations carry
 * 0 or a per-mode constant, not an address. Default 0 = keep the recorded
 * value (what the stock sends up to its first working frame); 1 = a work
 * buffer in the working configuration (our first captures), 2 = everywhere.
 */
static uint isp_work;
#define ISP_WORK_STOCK		0x02016b4c	/* 0x054 in the stock steady-state stream */
module_param(isp_work, uint, 0644);
MODULE_PARM_DESC(isp_work,
		 "Tegra124 ISP: method 0x054: 0 as recorded (default; MIUI trace: 0 from the opening through the first working configuration), 1 work buffer in the working configuration, 2 work buffer always, 3 steady-state value 0x02016b4c");

static bool isp_cg = true;
module_param(isp_cg, bool, 0644);
MODULE_PARM_DESC(isp_cg, "Tegra124 ISP: second-level clock gating (ISP_CG_CTRL, default on)");

/* a capture job waits for the next frame start and a whole (slow) frame */
static uint isp_frame_timeout_ms = 2500;
module_param(isp_frame_timeout_ms, uint, 0644);
MODULE_PARM_DESC(isp_frame_timeout_ms, "Tegra124 ISP: timeout of a capture job (ms, default 2500)");

/*
 * Frames in flight: with 2 the next frame job is queued behind the current
 * one and waits for it in the command stream (host1x WAIT_SYNCPT), so its
 * VI shot fires in the blanking right after the current frame: the ISP then
 * keeps up with every sensor frame instead of every other one.
 */
static uint isp_pipeline = 2;
module_param(isp_pipeline, uint, 0644);
MODULE_PARM_DESC(isp_pipeline, "Tegra124 ISP: frame jobs in flight, 1 or 2 (default 2)");

/*
 * ISP clock source: 0 = keep (PLL_P, at most 408 MHz), 1 = PLL_C4 at
 * isp_pllc4_hz. PLL_C4 is otherwise unused on this board.
 *
 * The stock camera (MIUI) runs the ISP and the VI from PLL_C4 at 420 MHz in
 * every mode (VCO 840 MHz / 2), the lowest ISP/VI level of NVIDIA's Tegra124
 * core DVFS table (825 mV). With the sensor's own line after the warm-ups
 * that is enough for 2592 wide (5.4 ISP clocks per pixel at 15 fps, as the
 * stock does). 600 MHz (950 mV) stays available: isp_pllc4_hz=600000000.
 */
static uint isp_clk_src = 1;
module_param(isp_clk_src, uint, 0644);
MODULE_PARM_DESC(isp_clk_src, "Tegra124 ISP: clock source, 0 PLL_P (isp_clk_hz), 1 PLL_C4 at isp_pllc4_hz (default; falls back to 0)");

static uint isp_pllc4_hz = 420000000;
module_param(isp_pllc4_hz, uint, 0644);
MODULE_PARM_DESC(isp_pllc4_hz, "Tegra124 ISP: PLL_C4 rate with isp_clk_src=1 (Hz, default 420 MHz as stock; 600000000 = the r156 rate)");

/* the PLL_C4 rate a session runs at unless the VI side asks for another */
unsigned long tegra124_isp_pllc4_rate(void)
{
	return isp_clk_src == 1 ? isp_pllc4_hz : 0;
}

/*
 * Which event of a queued frame releases the next frame job: 4 OP_DONE (output written) or 5 STATS_DONE
 * (the stock camera's tick). With STATS_DONE the next job reprograms the output planes while the current
 * frame's last rows are still being written: those rows land in the next buffer and the current one keeps
 * rows of an older frame (a horizontal tear in moving pictures). OP_DONE keeps 30 fps at 1080p.
 */
static uint isp_chain_cond = 4;
module_param(isp_chain_cond, uint, 0644);
MODULE_PARM_DESC(isp_chain_cond, "Tegra124 ISP: event that releases the next queued frame, 4 OP_DONE (default) or 5 STATS_DONE");

/*
 * Diagnostics for the frame size work: isp_formula uses the size-independent
 * working configuration (recorded with width 0, geometry by formula) even when
 * the container has one recorded for the size; isp_steady sends the
 * container's steady-state records (type 5, the stock 3A updates) after the
 * working configuration.
 */
static bool isp_formula;
module_param(isp_formula, bool, 0644);
MODULE_PARM_DESC(isp_formula, "Tegra124 ISP: ignore recorded working configurations, use the size-independent one (diagnostics)");

static bool isp_steady;
module_param(isp_steady, bool, 0644);
MODULE_PARM_DESC(isp_steady, "Tegra124 ISP: send the container's steady-state records after the working configuration (diagnostics)");

/*
 * The stock MIUI camera, when it switches the sensor mode while streaming,
 * runs its two 8x8 warm-up jobs with a working configuration already loaded
 * (the previous mode's), and those complete within the frame on the sensor's
 * normal line (720p: 24 ms after frame start, 11 ISP clocks per pixel). Our
 * warm-ups follow the opening configuration, whose geometry words are
 * placeholders (tile engine 0xc00 = one row, 0xc02 width 0, statistics
 * windows 0x0), and need about 33 ISP clocks per pixel. isp_warmup_real sends
 * the working configuration for the frame size before the warm-ups too (and
 * again after them), so that the warm-ups may run on the sensor's own line
 * (with isp_clk_per_px=0 on the VI side).
 */
static bool isp_warmup_real;
module_param(isp_warmup_real, bool, 0644);
MODULE_PARM_DESC(isp_warmup_real,
		 "Tegra124 ISP: send the working configuration before the warm-ups as well (stock mode-switch order; experimental)");

static uint isp_ispintf = 3;
module_param(isp_ispintf, uint, 0644);
MODULE_PARM_DESC(isp_ispintf, "Tegra124 ISP: VI_CSI_n ISPINTF_CONFIG value written by method (stock 3)");

static int isp_pio_fc = -1;
module_param(isp_pio_fc, int, 0644);
MODULE_PARM_DESC(isp_pio_fc, "Tegra124 ISP: direct write to 0x0fc at session start (default <0 = none; the MIUI trace shows one direct write at open whose offset/value it does not record)");

static uint isp_wb_r, isp_wb_b;
module_param(isp_wb_r, uint, 0644);
MODULE_PARM_DESC(isp_wb_r, "Tegra124 ISP: red gain, 4.12 (0 = keep)");
module_param(isp_wb_b, uint, 0644);
MODULE_PARM_DESC(isp_wb_b, "Tegra124 ISP: blue gain, 4.12 (0 = keep)");

/*
 * Image controls applied while streaming. Like the stock camera's per-frame
 * 3A updates (our MIUI trace: tone curves 0x650-0x658, white balance 0x700,
 * then the 0x053 latch, then the frame job), they go into the configuration
 * part of the next frame job, and only when they change.
 *
 * Tone curve: four 257-entry tables (0x651/0x652, 0x653/0x654, ...), one
 * value per input step, 4.12 like the rest of the pixel path. In the stock
 * steady state, entry i holds 0x1000 + 0x2000 * ((i - 64) / 128)^(1 / 2.2),
 * clamped to 0x1000..0x3000 (fitted to the traced tables: rms 0.5 LSB), so
 * the pixel range is 0x1000 (black) .. 0x3000 (white). 0x650 = 1 uses the
 * tables, the opening value 3 leaves them out. We generate the table from
 * the gamma below; 0 keeps the opening state (no curve, linear output).
 *
 * Colour conversion: 0x605-0x60a carry the RGB -> YCbCr matrix as signed
 * 4.12 pairs, rows Cr, Y, Cb; the stock values are BT.601 truncated to
 * multiples of 16. Saturation scales the Cr and Cb rows.
 */
static uint isp_gamma = 220;
module_param(isp_gamma, uint, 0644);
MODULE_PARM_DESC(isp_gamma,
		 "Tegra124 ISP: tone curve gamma x100 (default 220 = the stock curve, 100-500; 0 = no curve, linear output)");

static uint isp_saturation = 100;
module_param(isp_saturation, uint, 0644);
MODULE_PARM_DESC(isp_saturation,
		 "Tegra124 ISP: colour saturation in percent of BT.601 (default 100, 0-200)");

static bool isp_wb_swap;
module_param(isp_wb_swap, bool, 0644);
MODULE_PARM_DESC(isp_wb_swap,
		 "Tegra124 ISP: the red gain is 0x705 and the blue gain 0x70b (default: blue 0x705, red 0x70b)");

static uint isp_ccm_pct_ov5693 = 100;
module_param(isp_ccm_pct_ov5693, uint, 0644);
MODULE_PARM_DESC(isp_ccm_pct_ov5693,
		 "Tegra124 ISP: strength of the front (OV5693) colour matrix, percent of the stock matrix (default 100)");

static uint isp_ccm_pct_imx179 = 100;
module_param(isp_ccm_pct_imx179, uint, 0644);
MODULE_PARM_DESC(isp_ccm_pct_imx179,
		 "Tegra124 ISP: strength of the rear (IMX179) colour matrix, percent of the stock matrix (default 100)");

static uint isp_ccm_hyst_k = 300;
module_param(isp_ccm_hyst_k, uint, 0644);
MODULE_PARM_DESC(isp_ccm_hyst_k,
		 "Tegra124 ISP: change the CCM only when the AWB colour temperature moves this far, K (default 300)");

static bool isp_ccm = true;
module_param(isp_ccm, bool, 0644);
MODULE_PARM_DESC(isp_ccm,
		 "Tegra124 ISP: apply per-sensor 3x3 CCM (0x755..0x75a) from .cal sidecar (default on)");

static bool isp_bl_cal = true;
module_param(isp_bl_cal, bool, 0644);
MODULE_PARM_DESC(isp_bl_cal,
		 "Tegra124 ISP: apply per-sensor black level (0x203/0x204) from .cal sidecar (default on)");

static bool isp_tone_cal = true;
module_param(isp_tone_cal, bool, 0644);
MODULE_PARM_DESC(isp_tone_cal,
		 "Tegra124 ISP: apply per-sensor tone curve (0x651..0x658) from .cal sidecar (default on)");

static bool isp_lsc_cal = true;
module_param(isp_lsc_cal, bool, 0644);
MODULE_PARM_DESC(isp_lsc_cal,
		 "Tegra124 ISP: apply per-sensor LSC mesh (0xd0b) from .cal sidecar (default on)");

struct isp_cal_ccm {
	u32 cct;
	s32 m[9];
};

struct isp_rec {
	u32 type;
	u32 width;
	u32 height;
	u32 nwords;
	const u32 *words;
};

struct tegra_isp {
	struct device *dev;
	void __iomem *regs;
	struct clk *clk;
	struct reset_control *rst;
	struct icc_path *icc;
	struct host1x *host;
	u32 class_id;
	u64 fence_context;

	/* serialises sessions and jobs */
	struct mutex lock;

	/* session state */
	bool open;
	bool broken;
	unsigned int width;
	unsigned int height;
	const struct firmware *fw;
	struct isp_rec *recs;
	unsigned int nrecs;
	const struct isp_rec *cal;
	struct host1x_channel *chan;
	struct host1x_syncpt *sp;
	struct host1x_syncpt *ev_sp[ISP_EV_NUM];
	u32 ev_base[ISP_EV_NUM];
	u32 ev_want[ISP_EV_NUM];
	/* arms the CPU writes for an MMIO shot */
	u32 vi_arms[2];
	unsigned int vi_narms;
	struct host1x_job job;
	/* pipelined frame jobs, oldest first */
	struct host1x_job fjob[2];
	struct dma_fence *ffence[2];
	unsigned int fhead, fcount;
	/*
	 * Pipelining: each queued frame's STATS_DONE goes to this sync point,
	 * and the next frame job waits for it at its start. It carries no
	 * jobs, so its value only moves with these increments.
	 */
	struct host1x_syncpt *chain_sp;
	/* one sync point per frame slot: grate reuses a job's sync point */
	struct host1x_syncpt *fsp[2];
	/* the sync point of the job being built */
	struct host1x_syncpt *cur;
	u32 chain_target;
	struct clk *clk_parent_saved;
	u32 *cmd;
	unsigned int n;
	unsigned int incrs;

	void *work;
	dma_addr_t work_dma;
	void *stats;
	dma_addr_t stats_dma;
	void *warm;
	dma_addr_t warm_dma;

	/* planes of the job being built */
	dma_addr_t plane[3];

	/* frames of this session; markers for the first ones only */
	unsigned int frames;
	bool quiet;

	/* run-time image controls (3A), 4.12; 0 = the recorded value */
	u32 wb_r, wb_b;
	/* white balance of the working configuration */
	u32 wb_rec_r, wb_rec_b;
	/* per-sensor calibration sidecar ("TCAL" v1, optional) */
	char sensor[32];
	const struct firmware *cal_fw;
	bool cal_has_bl, cal_has_tone, cal_has_lsc;
	u32 cal_bl[2];
	u32 cal_tone[ISP_TONE_ENTRIES];
	u32 cal_lsc[ISP_LS_WORDS];
	u32 cal_lsc_d08;
	struct isp_cal_ccm cal_ccms[ISP_CAL_MAX_CCMS];
	unsigned int cal_nccms;

	/* state of the ISP after the jobs sent so far; ~0 = not known */
	u32 cur_gamma, cur_sat, cur_wb_r, cur_wb_b;
	int cur_tone_cal, cur_bl_cal, cur_ccm_on;
	bool cur_lsc_done;
	u32 cur_ccm_cct;
	/* inverse of the CCM in effect (s4.12), for the 3A statistics */
	s32 ccm_inv[9];
	/* CCM left in the hardware by the last session: 1 matrix, 0 identity */
	int hw_ccm_on;
	u32 cur_ccm_pct;
	/* last settled AWB gains per sensor (0: none yet): 0 ov5693, 1 imx179 */
	u32 good_wb_r[2], good_wb_b[2];
	/* output code -> linear light (0..4096) under cur_gamma */
	u16 lin[256];
	u32 lin_gamma;
	/* tone table being sent */
	u32 tone[ISP_TONE_ENTRIES];
	/* debugfs: method writes for the next frame job */
	u32 inject[ISP_INJECT_WORDS];
	unsigned int ninject;
	struct dentry *debugfs;
};

static void isp_writel(struct tegra_isp *isp, u32 value, unsigned int offset)
{
	writel(value, isp->regs + offset);
}

/*
 * An access to a Tegra124 engine that is power gated, unclocked or held in
 * reset never completes and stalls the CPU on the bus: the whole SoC hangs
 * until the watchdog fires. Before the ISP is touched outside its own PM
 * callbacks, or work is queued for it, make sure that it can answer.
 */
static int isp_hw_check(struct tegra_isp *isp, const char *what)
{
	int rst;

	if (!pm_runtime_active(isp->dev)) {
		dev_err(isp->dev, "%s: ISP not runtime active\n", what);
		return -EIO;
	}

	if (!__clk_is_enabled(isp->clk)) {
		dev_err(isp->dev, "%s: ISP clock off\n", what);
		return -EIO;
	}

	/* the Tegra CAR has no reset status op (-ENOTSUPP): only "asserted" counts */
	rst = reset_control_status(isp->rst);
	if (rst > 0) {
		dev_err(isp->dev, "%s: ISP held in reset\n", what);
		return -EIO;
	}

	return 0;
}

void tegra124_isp_layout(unsigned int width, unsigned int height,
			 struct tegra_isp_layout *lay)
{
	unsigned int rows_y, rows_uv;

	lay->stride_y = ALIGN(width, 64);

	if (isp_pitch) {
		/* plain YU12: chroma strides are half the luma stride */
		lay->stride_uv = lay->stride_y / 2;
		lay->offset_u = lay->stride_y * height;
		lay->offset_v = lay->offset_u + lay->stride_uv * (height / 2);
		lay->size = lay->offset_v + lay->stride_uv * (height / 2);
		return;
	}

	/*
	 * Block-linear: 64x8 byte GOBs in blocks 16 GOBs high, so every plane
	 * takes whole 128-row blocks; planes on 64 KiB boundaries as the stock
	 * allocator places them, plus one spare block row.
	 */
	lay->stride_uv = ALIGN(width / 2, 64);
	rows_y = ALIGN(height, 128);
	rows_uv = ALIGN(height / 2, 128);
	lay->offset_u = ALIGN(lay->stride_y * rows_y, SZ_64K);
	lay->offset_v = ALIGN(lay->offset_u + lay->stride_uv * rows_uv, SZ_64K);
	lay->size = lay->offset_v + lay->stride_uv * rows_uv + SZ_64K;
}

/*
 * Container parsing
 */
static int isp_parse_fw(struct tegra_isp *isp)
{
	const u32 *p = (const u32 *)isp->fw->data;
	size_t left = isp->fw->size / 4;
	unsigned int i, count;

	if (left < 3 || le32_to_cpu(p[0]) != ISP_FW_MAGIC ||
	    le32_to_cpu(p[1]) != ISP_FW_VERSION)
		return -EINVAL;

	count = le32_to_cpu(p[2]);
	if (!count || count > 256)
		return -EINVAL;

	isp->recs = kcalloc(count, sizeof(*isp->recs), GFP_KERNEL);
	if (!isp->recs)
		return -ENOMEM;

	p += 3;
	left -= 3;

	for (i = 0; i < count; i++) {
		struct isp_rec *r = &isp->recs[i];

		if (left < 4)
			return -EINVAL;

		r->type = le32_to_cpu(p[0]);
		r->width = le32_to_cpu(p[1]);
		r->height = le32_to_cpu(p[2]);
		r->nwords = le32_to_cpu(p[3]);
		p += 4;
		left -= 4;

		if (r->nwords > left || r->nwords > ISP_CMD_WORDS / 2 ||
		    r->type < ISP_REC_OPEN || r->type > ISP_REC_STEADY)
			return -EINVAL;

		r->words = p;
		p += r->nwords;
		left -= r->nwords;

		if (r->type == ISP_REC_CAL)
			isp->cal = r;
	}

	isp->nrecs = count;

	return 0;
}

/*
 * Job building
 */
static int isp_put(struct tegra_isp *isp, u32 word)
{
	if (isp->n >= ISP_CMD_WORDS - 16)
		return -ENOSPC;

	isp->cmd[isp->n++] = word;

	return 0;
}

static u32 isp_arm(struct tegra_isp *isp, u32 cond)
{
	isp->incrs++;

	return (cond << 8) | isp->cur->id;
}

/* an event arm: its own sync point in isp_split mode, the job's otherwise */
static u32 isp_arm_ev(struct tegra_isp *isp, u32 cond, unsigned int ev)
{
	if (isp_split && isp->ev_sp[ev]) {
		isp->ev_want[ev]++;
		return (cond << 8) | isp->ev_sp[ev]->id;
	}

	return isp_arm(isp, cond);
}

/* the active array width the sensor mode reads, in output pixels / 10 */
static u32 isp_tile_array(unsigned int width)
{
	return width > 1296 ? 259 : 130;
}

/*
 * Patch one data word of a recorded stream, by method number. Addresses
 * become this session's buffers, sync point arms move to the job's sync
 * point, geometry follows the frame size.
 */
static u32 isp_patch(struct tegra_isp *isp, const struct isp_rec *r,
		     u32 method, u32 value)
{
	unsigned int w = isp->width, h = isp->height;
	u64 k = 1ull << 35;

	switch (method) {
	case ISP_INCR_SYNCPT:
		switch ((value >> 8) & 0xff) {
		case ISP_SP_OP_DONE:
			return isp_arm_ev(isp, ISP_SP_OP_DONE, ISP_EV_OP_DONE);
		case ISP_SP_STATS_DONE:
			return isp_arm_ev(isp, ISP_SP_STATS_DONE,
					  ISP_EV_STATS_DONE);
		case ISP_SP_RD_DONE:
			return isp_arm_ev(isp, ISP_SP_RD_DONE, ISP_EV_RD_DONE);
		}
		return isp_arm(isp, (value >> 8) & 0xff);

	case ISP_WORK_BUF:
		if (isp_work == 2 || (isp_work == 1 && r->type == ISP_REC_REAL))
			return isp->work_dma;
		if (isp_work == 3 && value == 0 &&
		    (r->type == ISP_REC_REAL || r->type == ISP_REC_CAL))
			return ISP_WORK_STOCK;
		return value;

	case ISP_WARM_STATS:
	case ISP_STATS_A:
	case ISP_STATS_B:
		return isp->stats_dma;

	case ISP_STATS_A + 2:
	case ISP_STATS_B + 2:
		if (r->type == ISP_REC_REAL)
			return ((h - 32) << 16) | (w - 32);
		break;

	case ISP_OUT_Y:
		return isp->plane[0];
	case ISP_OUT_U:
		return isp->plane[1];
	case ISP_OUT_V:
		return isp->plane[2];

	/* warm-up decimation of the incoming frame to 8x8 */
	case ISP_PROC + 1:
		if (r->type == ISP_REC_WARMUP)
			return (1u << 23) / w;
		break;
	case ISP_PROC + 2:
		if (r->type == ISP_REC_WARMUP)
			return w << 17;
		break;
	case ISP_PROC + 3:
		if (r->type == ISP_REC_WARMUP)
			return (h / 8) << 20;
		break;

	case ISP_WB + ISP_WB_B:
		if (r->type == ISP_REC_REAL) {
			if (isp_wb_swap)
				isp->wb_rec_r = value;
			else
				isp->wb_rec_b = value;
		}
		if (r->type == ISP_REC_REAL && (isp_wb_swap ? isp_wb_r : isp_wb_b))
			return isp_wb_swap ? isp_wb_r : isp_wb_b;
		break;
	case ISP_WB + ISP_WB_R:
		if (r->type == ISP_REC_REAL) {
			if (isp_wb_swap)
				isp->wb_rec_b = value;
			else
				isp->wb_rec_r = value;
		}
		if (r->type == ISP_REC_REAL && (isp_wb_swap ? isp_wb_b : isp_wb_r))
			return isp_wb_swap ? isp_wb_b : isp_wb_r;
		break;
	}

	/* geometry of a working configuration recorded at another size */
	if (r->type == ISP_REC_REAL && (r->width != w || r->height != h)) {
		unsigned int rows = h, div = 1;

		switch (method) {
		case ISP_LS_CTRL + 1:
		case ISP_LS_CTRL + 3:
			return (u32)div_u64(k, w) & ~0xfu;
		case ISP_LS_CTRL + 2:
			return (u32)div_u64(k >> 1, w) & ~0xfu;
		case ISP_LS_CTRL + 4:
		case ISP_LS_CTRL + 6:
			return (u32)div_u64(k << 2, 3 * w) & ~0xfu;
		case ISP_LS_CTRL + 5:
			return (u32)div_u64(k << 1, 3 * w) & ~0xfu;
		case ISP_LS_CTRL + 7:
			return ((w / 2) << 16) | (w / 4);
		case ISP_LS_CTRL + 8:
			return (((w * 3 / 4) / 2) << 16) | ((w * 3 / 4) / 4);
		case ISP_TILE:
			while (rows > 128) {
				div <<= 1;
				rows = h / div;
			}
			return (rows << 8) | 0x01;
		case ISP_TILE + 2:
			return (isp_tile_array(w) << 16) | w;
		}
	}

	return value;
}

static int isp_emit_record(struct tegra_isp *isp, const struct isp_rec *r)
{
	unsigned int i = 0;
	int err;

	while (i < r->nwords) {
		u32 word = le32_to_cpu(r->words[i++]);
		unsigned int op = word >> 28, m, n, j;

		switch (op) {
		case 0:	/* SETCLASS, only to an ISP class */
			if ((word & 0x3f) ||
			    (((word >> 6) & 0x3ff) != ISP_CLASS_A &&
			     ((word >> 6) & 0x3ff) != ISP_CLASS_B))
				return -EINVAL;
			err = isp_put(isp, OP_SETCLASS(isp->class_id));
			break;

		case 1:	/* INCR */
		case 2:	/* NONINCR */
			m = (word >> 16) & 0xfff;
			n = word & 0xffff;
			if (n > r->nwords - i)
				return -EINVAL;
			err = isp_put(isp, word);
			for (j = 0; !err && j < n; j++)
				err = isp_put(isp,
					      isp_patch(isp, r, op == 1 ? m + j : m,
							le32_to_cpu(r->words[i + j])));
			i += n;
			break;

		default:
			return -EINVAL;
		}

		if (err)
			return err;
	}

	return 0;
}

/*
 * Run-time image controls
 */

/* log2(x) of a Q16 value 0 < x <= 1 << 16, Q16 result (<= 0) */
static s32 isp_log2_q16(u32 x)
{
	u64 v = x;
	s32 r = 0;
	int i;

	while (v < (1u << 16)) {
		v <<= 1;
		r -= 1 << 16;
	}
	/* v in [1, 2): one result bit per squaring */
	for (i = 15; i >= 0; i--) {
		v = (v * v) >> 16;
		if (v >= (2u << 16)) {
			v >>= 1;
			r += 1 << i;
		}
	}

	return r;
}

/* 2^e of a Q16 value e <= 0, Q16 result */
static u32 isp_exp2_q16(s32 e)
{
	/* 2^(2^-i), i = 1..16, Q30 */
	static const u32 k[16] = {
		0x5a82799a, 0x4c1bf829, 0x45cae0f2, 0x42d561b4,
		0x4166c34c, 0x40b268fa, 0x4058f6a8, 0x402c6be9,
		0x4016321b, 0x400b1818, 0x40058bce, 0x4002c5d8,
		0x400162e8, 0x4000b173, 0x400058b9, 0x40002c5d,
	};
	u32 ip = (u32)(-(s64)e) >> 16, frac;
	u64 v = 1ull << 30;
	int i;

	if (ip >= 31)
		return 0;

	/* 2^e = 2^-(ip + 1) * 2^(1 - f), f = the fractional part of -e */
	frac = (u32)(-(s64)e) & 0xffff;
	if (frac) {
		ip++;
		frac = 0x10000 - frac;
	}
	for (i = 0; i < 16; i++)
		if (frac & (0x8000 >> i))
			v = (v * k[i]) >> 30;

	return (u32)((v >> 14) >> ip);
}

/* x^(num/den) for a Q16 value 0 <= x <= 1 << 16 */
static u32 isp_pow_q16(u32 x, u32 num, u32 den)
{
	s64 l;

	if (!x)
		return 0;
	if (x >= (1u << 16))
		return 1u << 16;

	l = (s64)isp_log2_q16(x) * num;

	return isp_exp2_q16((s32)div_s64(l, den));
}

/* one tone table: entry i = input (i - 64) / 128 of black..white */
static void isp_tone_table(u32 gamma, u32 *t)
{
	unsigned int i;

	for (i = 0; i < ISP_TONE_ENTRIES; i++) {
		u32 y;

		if (i <= 64)
			y = 0;
		else if (i >= 192)
			y = 1u << 16;
		else
			y = isp_pow_q16((i - 64) << 9, 100, gamma);
		t[i] = 0x1000 + ((y * 0x2000 + 0x8000) >> 16);
	}
}

/* output code (0..255) -> linear light (0..4096) for a gamma (0 = linear) */
static void isp_lin_table(struct tegra_isp *isp, u32 gamma)
{
	unsigned int v;

	for (v = 0; v < 256; v++) {
		u32 x = DIV_ROUND_CLOSEST(v << 16, 255);

		isp->lin[v] = gamma ? isp_pow_q16(x, gamma, 100) >> 4 : x >> 4;
	}
	isp->lin_gamma = gamma;
}

/* BT.601 coefficient, 4.12, scaled by a percentage, multiple of 16 */
static u32 isp_csc_coef(s32 c, u32 pct)
{
	s32 v = DIV_ROUND_CLOSEST(c * (s32)pct, 100 * 16) * 16;

	return (u32)v & 0xffff;
}

static void isp_wb_wanted(struct tegra_isp *isp, u32 *r, u32 *b)
{
	*r = isp_wb_r ?: READ_ONCE(isp->wb_r) ?: isp->wb_rec_r;
	*b = isp_wb_b ?: READ_ONCE(isp->wb_b) ?: isp->wb_rec_b;
}

static int isp_parse_cal(struct tegra_isp *isp)
{
	const u8 *d = isp->cal_fw->data;
	size_t sz = isp->cal_fw->size, off = 12;
	u32 hdr[3], flags, i, j;

	if (sz < 12)
		return -EINVAL;
	memcpy(hdr, d, 12);
	if (hdr[0] != ISP_CAL_MAGIC || hdr[1] != ISP_CAL_VERSION)
		return -EINVAL;
	flags = hdr[2];

	if (flags & ISP_CAL_FLAG_BL) {
		if (off + 8 > sz)
			return -EINVAL;
		memcpy(isp->cal_bl, d + off, 8);
		off += 8;
		isp->cal_has_bl = true;
	}
	if (flags & ISP_CAL_FLAG_TONE) {
		if (off + sizeof(isp->cal_tone) > sz)
			return -EINVAL;
		memcpy(isp->cal_tone, d + off, sizeof(isp->cal_tone));
		off += sizeof(isp->cal_tone);
		isp->cal_has_tone = true;
	}
	if (flags & ISP_CAL_FLAG_LSC) {
		if (off + sizeof(isp->cal_lsc) + 4 > sz)
			return -EINVAL;
		memcpy(isp->cal_lsc, d + off, sizeof(isp->cal_lsc));
		off += sizeof(isp->cal_lsc);
		memcpy(&isp->cal_lsc_d08, d + off, 4);
		off += 4;
		isp->cal_has_lsc = true;
	}
	if (flags & ISP_CAL_FLAG_CCM) {
		u32 n;

		if (off + 4 > sz)
			return -EINVAL;
		memcpy(&n, d + off, 4);
		off += 4;
		if (!n || n > ISP_CAL_MAX_CCMS || off + n * 40 > sz)
			return -EINVAL;
		for (i = 0; i < n; i++) {
			memcpy(&isp->cal_ccms[i].cct, d + off, 4);
			off += 4;
			for (j = 0; j < 9; j++) {
				memcpy(&isp->cal_ccms[i].m[j], d + off, 4);
				off += 4;
			}
		}
		isp->cal_nccms = n;
	}

	return 0;
}

/* linear light (0..4096) inverse of a 257-entry 4.12 tone curve */
static void isp_lin_from_tone(struct tegra_isp *isp, const u32 *tab)
{
	unsigned int v, idx = 64;

	for (v = 0; v < 256; v++) {
		u32 target = 0x1000 + DIV_ROUND_CLOSEST(v * 0x2000, 255);

		while (idx < 192 && tab[idx] < target)
			idx++;
		isp->lin[v] = (u16)((idx > 64 ? idx - 64 : 0) * 4096 / 128);
	}
	isp->lin_gamma = 1;
}

static u32 isp_ccm_cct(const struct tegra_isp *isp, u32 r, u32 b)
{
	u32 rb_q8, cct;

	if (!isp->cal_nccms)
		return 0;
	/* Warm tungsten has higher B gain (low R/B); daylight has high R/B */
	rb_q8 = (r && b) ? div_u64((u64)r * 256, b) : 256;
	rb_q8 = clamp(rb_q8, 170u, 340u);
	cct = 2400 + ((rb_q8 - 170) * 2600) / 170;
	cct = DIV_ROUND_CLOSEST(cct, 50) * 50;
	return clamp(cct, isp->cal_ccms[0].cct,
		     isp->cal_ccms[isp->cal_nccms - 1].cct);
}

static void isp_ccm_interp(const struct tegra_isp *isp, u32 cct, s32 out[9])
{
	unsigned int i, j;

	if (isp->cal_nccms == 1 || cct <= isp->cal_ccms[0].cct) {
		memcpy(out, isp->cal_ccms[0].m, sizeof(s32) * 9);
		return;
	}
	for (i = 0; i + 1 < isp->cal_nccms; i++) {
		u32 c0 = isp->cal_ccms[i].cct;
		u32 c1 = isp->cal_ccms[i + 1].cct;

		if (cct <= c1 && c1 > c0) {
			s64 num = (s64)(cct - c0);
			s64 den = (s64)(c1 - c0);

			for (j = 0; j < 9; j++) {
				s64 v0 = isp->cal_ccms[i].m[j];
				s64 v1 = isp->cal_ccms[i + 1].m[j];

				out[j] = clamp_t(s32, v0 + div64_s64((v1 - v0) * num, den),
						 -32768, 32767);
			}
			return;
		}
	}
	memcpy(out, isp->cal_ccms[isp->cal_nccms - 1].m, sizeof(s32) * 9);
}

static void isp_ccm_invert(const s32 m[9], s32 inv[9])
{
	s64 c[9], det;
	unsigned int i;

	c[0] = (s64)m[4] * m[8] - (s64)m[5] * m[7];
	c[1] = (s64)m[2] * m[7] - (s64)m[1] * m[8];
	c[2] = (s64)m[1] * m[5] - (s64)m[2] * m[4];
	c[3] = (s64)m[5] * m[6] - (s64)m[3] * m[8];
	c[4] = (s64)m[0] * m[8] - (s64)m[2] * m[6];
	c[5] = (s64)m[2] * m[3] - (s64)m[0] * m[5];
	c[6] = (s64)m[3] * m[7] - (s64)m[4] * m[6];
	c[7] = (s64)m[1] * m[6] - (s64)m[0] * m[7];
	c[8] = (s64)m[0] * m[4] - (s64)m[1] * m[3];
	/* det in s.36, cofactors in s.24: inv = c * 2^24 / det is s.12 */
	det = (s64)m[0] * c[0] + (s64)m[1] * c[3] + (s64)m[2] * c[6];
	if (abs(det >> 24) < 64) {	/* |det| < 1/64: treat as singular */
		for (i = 0; i < 9; i++)
			inv[i] = (i % 4) ? 0 : 4096;
		return;
	}
	for (i = 0; i < 9; i++)
		inv[i] = clamp_t(s64, div64_s64(c[i] << 24, det), -65536, 65535);
}

static u32 isp_s16(s32 v)
{
	return (u32)v & 0xffff;
}

/*
 * The configuration part of a frame job: whatever changed since the last
 * job, and the debugfs injections. The CAL record (0x053 latch) follows.
 */
static int isp_emit_params(struct tegra_isp *isp)
{
	u32 gamma = isp_gamma, sat = min(isp_saturation, 200u), r, b, cct;
	bool want_bl, want_tone_cal, want_ccm;
	unsigned int i, t, pct;
	int err;

	if (gamma)
		gamma = clamp(gamma, 100u, 500u);
	isp_wb_wanted(isp, &r, &b);

	err = isp_put(isp, OP_SETCLASS(isp->class_id));

	want_bl = isp_bl_cal && isp->cal_has_bl;
	want_tone_cal = gamma && isp_tone_cal && isp->cal_has_tone;
	want_ccm = isp_ccm && isp->cal_nccms > 0;
	pct = min(strcmp(isp->sensor, "imx179") ? isp_ccm_pct_ov5693 :
		  isp_ccm_pct_imx179, 100u);
	cct = want_ccm ? isp_ccm_cct(isp, r, b) : 0;
	/* only follow a real change of light; small AWB steps keep the matrix */
	if (want_ccm && isp->cur_ccm_on == 1 &&
	    abs((int)cct - (int)isp->cur_ccm_cct) < isp_ccm_hyst_k)
		cct = isp->cur_ccm_cct;

	if (!err && isp_lsc_cal && isp->cal_has_lsc && !isp->cur_lsc_done) {
		err = isp_put(isp, OP_INCR(ISP_LS_BANK, 2));
		if (!err)
			err = isp_put(isp, 0x21);
		if (!err)
			err = isp_put(isp, 0);
		if (!err)
			err = isp_put(isp, OP_NONINCR(ISP_LS_BANK + 2, ISP_LS_WORDS));
		for (i = 0; !err && i < ISP_LS_WORDS; i++)
			err = isp_put(isp, isp->cal_lsc[i]);
		if (!err)
			isp->cur_lsc_done = true;
	}

	if (!err && (int)want_bl != isp->cur_bl_cal &&
	    (want_bl || isp->cur_bl_cal == 1)) {
		err = isp_put(isp, OP_INCR(ISP_BLC_OFF, 2));
		if (!err)
			err = isp_put(isp, want_bl ? isp->cal_bl[0] : 0x00780078);
		if (!err)
			err = isp_put(isp, want_bl ? isp->cal_bl[1] : 0x00780078);
		if (!err)
			isp->cur_bl_cal = want_bl;
	}

	if (!err && (gamma != isp->cur_gamma ||
		     (int)want_tone_cal != isp->cur_tone_cal)) {
		if (gamma) {
			u32 *tab = isp->tone;

			if (want_tone_cal)
				memcpy(tab, isp->cal_tone, sizeof(isp->tone));
			else
				isp_tone_table(gamma, tab);
			/* the stock order: control, then each table's index and port */
			err = isp_put(isp, OP_INCR(ISP_TONE, 3));
			if (!err)
				err = isp_put(isp, ISP_TONE_ON);
			for (t = 0; !err && t < 4; t++) {
				if (t)
					err = isp_put(isp, OP_INCR(ISP_TONE_LUT + 2 * t, 2));
				if (!err)
					err = isp_put(isp, 0);
				if (!err)
					err = isp_put(isp, tab[0]);
				if (!err)
					err = isp_put(isp, OP_NONINCR(ISP_TONE_LUT + 2 * t + 1,
								      ISP_TONE_ENTRIES - 1));
				for (i = 1; !err && i < ISP_TONE_ENTRIES; i++)
					err = isp_put(isp, tab[i]);
			}
		} else {
			err = isp_put(isp, OP_INCR(ISP_TONE, 1));
			if (!err)
				err = isp_put(isp, ISP_TONE_OFF);
		}
		if (!err) {
			isp->cur_gamma = gamma;
			isp->cur_tone_cal = want_tone_cal;
			if (want_tone_cal)
				isp_lin_from_tone(isp, isp->tone);
			else
				isp_lin_table(isp, gamma);
		}
	}

	if (!err && sat != isp->cur_sat) {
		u32 w[] = {
			OP_INCR(ISP_CSC + ISP_CSC_COEF, 6),
			/* Cr = 0.5 R - 0.4187 G - 0.0813 B */
			isp_csc_coef(2048, sat) | isp_csc_coef(-1715, sat) << 16,
			isp_csc_coef(-333, sat),
			/* Y = 0.299 R + 0.587 G + 0.114 B */
			isp_csc_coef(1225, 100) | isp_csc_coef(2404, 100) << 16,
			isp_csc_coef(467, 100),
			/* Cb = -0.1687 R - 0.3313 G + 0.5 B */
			isp_csc_coef(-691, sat) | isp_csc_coef(-1357, sat) << 16,
			isp_csc_coef(2048, sat),
		};

		for (i = 0; !err && i < ARRAY_SIZE(w); i++)
			err = isp_put(isp, w[i]);
		if (!err)
			isp->cur_sat = sat;
	}

	if (!err && r && b && (r != isp->cur_wb_r || b != isp->cur_wb_b)) {
		/* 0x705 .. 0x70b as recorded, green 1.0 in 0x707 (high) and 0x70a */
		u32 w[] = {
			OP_INCR(ISP_WB + ISP_WB_B, 7),
			isp_wb_swap ? r : b, 0, 0x1000 << 16, 0, 0, 0x1000,
			isp_wb_swap ? b : r,
		};

		for (i = 0; !err && i < ARRAY_SIZE(w); i++)
			err = isp_put(isp, w[i]);
		if (!err) {
			isp->cur_wb_r = r;
			isp->cur_wb_b = b;
		}
	}

	if (!err && ((int)want_ccm != isp->cur_ccm_on ||
		     (want_ccm && (cct != isp->cur_ccm_cct ||
				   pct != isp->cur_ccm_pct))) &&
	    (want_ccm || isp->cur_ccm_on == 1 ||
	     (isp->cur_ccm_on == -1 && isp->hw_ccm_on != 0))) {
		s32 m[9] = { 4096, 0, 0, 0, 4096, 0, 0, 0, 4096 };
		u32 w[9];

		if (want_ccm) {
			isp_ccm_interp(isp, cct, m);
			/* blend towards the identity: m = I + pct * (M - I) */
			for (i = 0; i < 9; i++) {
				s32 id = (i % 4) ? 0 : 4096;

				m[i] = id + DIV_ROUND_CLOSEST((m[i] - id) * (s32)pct, 100);
			}
		}
		w[0] = OP_INCR(ISP_CCM, 1);
		w[1] = 3;
		w[2] = OP_INCR(ISP_CCM + ISP_CCM_COEF, 6);
		w[3] = isp_s16(m[0]) | (isp_s16(m[1]) << 16);
		w[4] = isp_s16(m[2]);
		w[5] = isp_s16(m[3]) | (isp_s16(m[4]) << 16);
		w[6] = isp_s16(m[5]);
		w[7] = isp_s16(m[6]) | (isp_s16(m[7]) << 16);
		w[8] = isp_s16(m[8]);
		for (i = 0; !err && i < ARRAY_SIZE(w); i++)
			err = isp_put(isp, w[i]);
		if (!err) {
			isp->cur_ccm_on = want_ccm;
			isp->cur_ccm_cct = cct;
			isp->hw_ccm_on = want_ccm;
			isp->cur_ccm_pct = pct;
			isp_ccm_invert(m, isp->ccm_inv);
		}
	}

	for (i = 0; !err && i < isp->ninject; i++)
		err = isp_put(isp, isp->inject[i]);
	if (!err && isp->ninject) {
		dev_info(isp->dev, "injected %u words\n", isp->ninject);
		isp->ninject = 0;
	}

	return err;
}

/* white balance for the next frames (4.12; 0 = the recorded value) */
void tegra124_isp_set_wb(struct tegra_isp *isp, u32 r, u32 b)
{
	WRITE_ONCE(isp->wb_r, r);
	WRITE_ONCE(isp->wb_b, b);
}

void tegra124_isp_set_sensor(struct tegra_isp *isp, const char *name)
{
	mutex_lock(&isp->lock);
	strscpy(isp->sensor, name && *name ? name : "ov5693",
		sizeof(isp->sensor));
	mutex_unlock(&isp->lock);
}

/* the white balance the frame jobs carry now (4.12) */
void tegra124_isp_get_wb(struct tegra_isp *isp, u32 *r, u32 *b)
{
	isp_wb_wanted(isp, r, b);
}

/* the AWB has settled: keep the gains (sane range only) for the next open */
void tegra124_isp_awb_settled(struct tegra_isp *isp, u32 r, u32 b)
{
	int si = !strcmp(isp->sensor, "imx179");

	if (r < 0xc00 || r > 0x3000 || b < 0xc00 || b > 0x3000)
		return;
	isp->good_wb_r[si] = r;
	isp->good_wb_b[si] = b;
}

/* inverse of the colour matrix in effect (s4.12, identity when off) */
void tegra124_isp_ccm_inv(struct tegra_isp *isp, s32 inv[9])
{
	memcpy(inv, isp->ccm_inv, sizeof(isp->ccm_inv));
}

/* output code -> linear light (0..4096) of the frames written now */
const u16 *tegra124_isp_lin(struct tegra_isp *isp)
{
	if (isp->lin_gamma != isp->cur_gamma || !isp->lin[255])
		isp_lin_table(isp, isp->cur_gamma == ~0u ? 0 : isp->cur_gamma);

	return isp->lin;
}

/* saturation of the frames written now, percent */
unsigned int tegra124_isp_saturation(struct tegra_isp *isp)
{
	return isp->cur_sat == ~0u ? 100 : isp->cur_sat;
}

/* byte offset of pixel (x, y) of a plane (0 Y, 1 U, 2 V) in an output buffer */
u32 tegra124_isp_px_offset(const struct tegra_isp_layout *lay,
			   unsigned int plane, unsigned int x, unsigned int y)
{
	u32 stride = plane ? lay->stride_uv : lay->stride_y;
	u32 base = plane == 1 ? lay->offset_u : plane == 2 ? lay->offset_v : 0;
	u32 gx = x % 64;

	if (isp_pitch)
		return base + y * stride + x;

	/* 64 x 8 byte GOBs, 16 GOBs per block, 16 x 2 byte sectors (TRM 16.6.1) */
	return base + ((y / 128) * (stride / 64) + x / 64) * 8192 +
	       ((y % 128) / 8) * 512 + (gx / 32) * 256 + ((y % 8) / 2) * 64 +
	       ((gx % 32) / 16) * 32 + (y % 2) * 16 + gx % 16;
}

/*
 * debugfs: "status" (controls in effect), "stats" (the statistics buffer
 * of the session, raw), "regs" (write "<method> <value> [<value> ...]",
 * hex, an INCR run sent once with the next frame job; for experiments).
 */
static int isp_status_show(struct seq_file *m, void *data)
{
	struct tegra_isp *isp = m->private;
	u32 r, b;

	mutex_lock(&isp->lock);
	isp_wb_wanted(isp, &r, &b);
	seq_printf(m, "open %d broken %d %ux%u frames %u\n", isp->open,
		   isp->broken, isp->width, isp->height, isp->frames);
	seq_printf(m, "gamma %u (in effect %d), saturation %u (%d)\n",
		   isp_gamma, (int)isp->cur_gamma, isp_saturation,
		   (int)isp->cur_sat);
	seq_printf(m, "wb red 0x%04x blue 0x%04x (in effect 0x%04x 0x%04x, recorded 0x%04x 0x%04x, swap %d)\n",
		   r, b, isp->cur_wb_r, isp->cur_wb_b, isp->wb_rec_r,
		   isp->wb_rec_b, isp_wb_swap);
	seq_printf(m, "sensor %s cal %d (bl %d tone %d lsc %d ccms %u), ccm %d cct %uK\n",
		   isp->sensor[0] ? isp->sensor : "ov5693", !!isp->cal_fw,
		   isp->cal_has_bl, isp->cal_has_tone, isp->cal_has_lsc,
		   isp->cal_nccms, isp->cur_ccm_on, isp->cur_ccm_cct);
	mutex_unlock(&isp->lock);

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(isp_status);

static ssize_t isp_stats_read(struct file *file, char __user *buf,
			      size_t count, loff_t *ppos)
{
	struct tegra_isp *isp = file->private_data;
	ssize_t ret = 0;

	mutex_lock(&isp->lock);
	if (isp->stats)
		ret = simple_read_from_buffer(buf, count, ppos, isp->stats,
					      ISP_STATS_SIZE);
	mutex_unlock(&isp->lock);

	return ret;
}

static ssize_t isp_regs_write(struct file *file, const char __user *ubuf,
			      size_t count, loff_t *ppos)
{
	struct tegra_isp *isp = file->private_data;
	u32 vals[64];
	unsigned int n = 0, i;
	char *buf, *p, *tok;
	int err = 0;

	buf = memdup_user_nul(ubuf, min_t(size_t, count, 1024));
	if (IS_ERR(buf))
		return PTR_ERR(buf);

	p = buf;
	while ((tok = strsep(&p, " \t\n,")) && n < ARRAY_SIZE(vals)) {
		if (!*tok)
			continue;
		err = kstrtou32(tok, 16, &vals[n++]);
		if (err)
			break;
	}
	kfree(buf);

	if (err)
		return err;
	if (n < 2 || vals[0] > 0xfff)
		return -EINVAL;

	mutex_lock(&isp->lock);
	if (isp->ninject + n + 1 > ISP_INJECT_WORDS) {
		err = -ENOSPC;
	} else {
		isp->inject[isp->ninject++] = OP_INCR(vals[0], n - 1);
		for (i = 1; i < n; i++)
			isp->inject[isp->ninject++] = vals[i];
	}
	mutex_unlock(&isp->lock);

	return err ?: count;
}

static const struct file_operations isp_stats_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.read = isp_stats_read,
	.llseek = default_llseek,
};

static const struct file_operations isp_regs_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.write = isp_regs_write,
	.llseek = noop_llseek,
};

static void isp_debugfs_init(struct tegra_isp *isp)
{
	isp->debugfs = debugfs_create_dir(dev_name(isp->dev), NULL);
	debugfs_create_file("status", 0444, isp->debugfs, isp,
			    &isp_status_fops);
	debugfs_create_file("stats", 0400, isp->debugfs, isp, &isp_stats_fops);
	debugfs_create_file("regs", 0200, isp->debugfs, isp, &isp_regs_fops);
}

static void isp_begin(struct tegra_isp *isp)
{
	unsigned int i;

	isp->n = 0;
	isp->incrs = 0;
	isp->vi_narms = 0;
	isp->cur = isp->sp;

	for (i = 0; i < ISP_EV_NUM; i++) {
		isp->ev_want[i] = 0;
		if (isp->ev_sp[i])
			isp->ev_base[i] = host1x_syncpt_read(isp->ev_sp[i]);
	}
}

/* immediate increment: "everything before this has been taken" */
static int isp_emit_loaded(struct tegra_isp *isp)
{
	int err;

	err = isp_put(isp, OP_SETCLASS(isp->class_id));
	if (!err)
		err = isp_put(isp, OP_IMM(ISP_INCR_SYNCPT,
					  isp_arm(isp, 0)));
	return err;
}

/*
 * The VI side of a capture job, after the ISP has taken its part: the routing
 * words by VI method, then the frame start arm and the single shot (or, for
 * an MMIO shot, the arms are left to the CPU).
 */
static int isp_emit_vi_shot(struct tegra_isp *isp,
			    const struct tegra_isp_vi_shot *shot)
{
	u32 base = shot->csi_base / 4;
	u32 words[24];
	unsigned int n = 0, i;
	u32 fs, fe = 0;
	int err = 0;

	fs = isp_arm_ev(isp, shot->fs_cond, ISP_EV_VI_FS);
	if (isp_split && isp->ev_sp[ISP_EV_VI_FE])
		fe = isp_arm_ev(isp, shot->fe_cond, ISP_EV_VI_FE);

	if (isp_shot_full || !shot->mmio_shot)
		words[n++] = OP_SETCLASS(VI_CLASS);

	if (isp_shot_full) {
		words[n++] = OP_INCR(base + 0x64 / 4, 1);	/* ISPINTF_CONFIG */
		words[n++] = isp_ispintf;
		words[n++] = OP_INCR(base + 0x0c / 4, 6);	/* IMAGE_DEF..DT */
		words[n++] = shot->image_def;
		words[n++] = shot->rgb2y;
		words[n++] = 0;
		words[n++] = shot->image_size;
		words[n++] = shot->word_count;
		words[n++] = shot->data_type;
	}

	if (shot->mmio_shot) {
		isp->vi_arms[isp->vi_narms++] = fs;
		if (fe)
			isp->vi_arms[isp->vi_narms++] = fe;
	} else {
		/* arms before the shot: a lone shot has no "next" frame */
		words[n++] = OP_NONINCR(0, 1);
		words[n++] = fs;
		if (fe) {
			words[n++] = OP_NONINCR(0, 1);
			words[n++] = fe;
		}
		words[n++] = OP_NONINCR(base + 0x04 / 4, 1);	/* SINGLE_SHOT */
		words[n++] = 0x1;
	}

	for (i = 0; !err && i < n; i++)
		err = isp_put(isp, words[i]);

	return err;
}

/*
 * isp_split: the job's own sync point only carried "loaded"; wait for the
 * events and say which arrived. Missing output or statistics = failure.
 */
static int isp_wait_events(struct tegra_isp *isp,
			   const struct tegra_isp_vi_shot *shot,
			   unsigned int timeout_ms, const char *what)
{
	unsigned long deadline = jiffies + msecs_to_jiffies(timeout_ms);
	u32 got[ISP_EV_NUM];
	unsigned int i, want = 0;
	bool all;

	for (i = 0; i < ISP_EV_NUM; i++)
		want += isp->ev_want[i];
	if (!want)
		return 0;

	for (;;) {
		all = true;
		for (i = 0; i < ISP_EV_NUM; i++) {
			got[i] = isp->ev_sp[i] ?
				 host1x_syncpt_read(isp->ev_sp[i]) - isp->ev_base[i] : 0;
			if (got[i] < isp->ev_want[i])
				all = false;
		}
		if (all || time_after(jiffies, deadline))
			break;
		usleep_range(500, 1000);
	}

	dev_info(isp->dev,
		 "%s events: %s %u/%u, %s %u/%u, %s %u/%u, %s %u/%u, %s %u/%u\n",
		 what,
		 isp_ev_names[0], got[0], isp->ev_want[0],
		 isp_ev_names[1], got[1], isp->ev_want[1],
		 isp_ev_names[2], got[2], isp->ev_want[2],
		 isp_ev_names[3], got[3], isp->ev_want[3],
		 isp_ev_names[4], got[4], isp->ev_want[4]);

	if (shot && shot->dump)
		shot->dump(shot->priv, what);

	if (got[ISP_EV_OP_DONE] < isp->ev_want[ISP_EV_OP_DONE] ||
	    got[ISP_EV_STATS_DONE] < isp->ev_want[ISP_EV_STATS_DONE])
		return -ETIMEDOUT;

	return 0;
}

static void isp_hw_reset(struct tegra_isp *isp)
{
	reset_control_assert(isp->rst);
	usleep_range(10, 20);
	reset_control_deassert(isp->rst);
	isp_writel(isp, isp_cg ? ISP_CG_2ND_LEVEL_EN : 0, ISP_CG_CTRL);
}

/* build a job from isp->cmd and submit it; *fence on success */
static int isp_submit(struct tegra_isp *isp, struct host1x_job *job,
		      const struct tegra_isp_vi_shot *shot, const char *what,
		      struct dma_fence **fence)
{
	int err;

	if (isp->broken)
		return -EIO;

	/* a job for an ISP that can't answer would only stall the channel */
	err = isp_hw_check(isp, what);
	if (err) {
		isp->broken = true;
		return err;
	}

	memset(job, 0, sizeof(*job));
	host1x_init_job(job, host1x_syncpt_get(isp->cur), isp->fence_context);

	err = host1x_bo_alloc_data(isp->host, &job->bo,
				   (isp->n + 8) * sizeof(u32), true);
	if (err) {
		host1x_cleanup_job(isp->host, job);
		return err;
	}

	memcpy(job->bo.vaddr, isp->cmd, isp->n * sizeof(u32));
	job->num_words = isp->n;
	job->num_incrs = isp->incrs;

	if (shot && shot->prepare)
		shot->prepare(shot->priv);

	*fence = host1x_channel_submit(isp->chan, job, NULL);
	if (!*fence) {
		host1x_cleanup_job(isp->host, job);
		return -ENOMEM;
	}

	return 0;
}

static int isp_run(struct tegra_isp *isp, const struct tegra_isp_vi_shot *shot,
		   unsigned int timeout_ms, const char *what)
{
	struct host1x_job *job = &isp->job;
	struct dma_fence *fence;
	bool mmio = shot && shot->mmio_shot;
	long ret;
	u32 val, start;
	int err;

	if (isp->broken)
		return -EIO;

	/* a job for an ISP that can't answer would only stall the channel */
	err = isp_hw_check(isp, what);
	if (err) {
		isp->broken = true;
		return err;
	}

	/*
	 * host1x_init_job() clears job->bo.vaddr, so it has to come before the
	 * command buffer is allocated: the other way round the buffer leaks and
	 * host1x_soc_channel_submit() appends its RESTART opcode through a NULL
	 * pointer (oops in the first job of every session).
	 */
	memset(job, 0, sizeof(*job));
	host1x_init_job(job, host1x_syncpt_get(isp->sp), isp->fence_context);

	err = host1x_bo_alloc_data(isp->host, &job->bo,
				   (isp->n + 8) * sizeof(u32), true);
	if (err) {
		host1x_cleanup_job(isp->host, job);
		return err;
	}

	memcpy(job->bo.vaddr, isp->cmd, isp->n * sizeof(u32));
	job->num_words = isp->n;
	job->num_incrs = isp->incrs;

	isp_step(isp, "%s: submit %u words, %u incrs, sync point %u at %u",
		 what, isp->n, isp->incrs, isp->sp->id,
		 host1x_syncpt_read(isp->sp));

	if (shot && shot->prepare)
		shot->prepare(shot->priv);

	start = host1x_syncpt_read(isp->sp);
	fence = host1x_channel_submit(isp->chan, job, NULL);
	if (!fence) {
		host1x_cleanup_job(isp->host, job);
		return -ENOMEM;
	}

	if (mmio) {
		/*
		 * Wait until the ISP has taken its job (the immediate "loaded"
		 * increment; nothing else can fire before the shot), then shoot.
		 */
		err = read_poll_timeout(host1x_syncpt_read, val, val != start,
					50, 200000, false, isp->sp);
		if (!err)
			err = shot->mmio_shot(shot->priv, isp->vi_arms,
					      isp->vi_narms);
		if (err)
			dev_err(isp->dev, "%s: job not taken (sync point %u)\n",
				what, val);
	}

	ret = dma_fence_wait_timeout(fence, false,
				     msecs_to_jiffies(timeout_ms));
	if (ret <= 0) {
		dev_err(isp->dev,
			"%s: timeout, sync point %u at %u, %u of %u increments (%u words)\n",
			what, isp->sp->id, host1x_syncpt_read(isp->sp),
			host1x_syncpt_read(isp->sp) - start, isp->incrs, isp->n);
		if (isp_split)
			isp_wait_events(isp, shot, 0, what);
		else if (shot && shot->dump)
			shot->dump(shot->priv, what);

		host1x_channel_reset(isp->chan);
		host1x_syncpt_detach_fences(isp->sp);
		host1x_syncpt_reset(isp->sp, -ETIMEDOUT);
		if (!dma_fence_is_signaled(fence))
			host1x_channel_cleanup_job(isp->chan, job, fence);
		isp_hw_reset(isp);

		/* the configuration is gone: the session must be reopened */
		isp->broken = true;
		err = ret < 0 ? ret : -ETIMEDOUT;
	} else if (isp_split && shot &&
		   isp_wait_events(isp, shot, timeout_ms, what)) {
		dev_err(isp->dev, "%s: no output\n", what);
		isp_hw_reset(isp);
		isp->broken = true;
		err = -ETIMEDOUT;
	} else {
		isp_step(isp, "%s: done", what);
	}

	dma_fence_put(fence);
	host1x_cleanup_job(isp->host, job);

	return err;
}

static int isp_run_record(struct tegra_isp *isp, const struct isp_rec *r,
			  const struct tegra_isp_vi_shot *shot)
{
	unsigned int timeout = ISP_JOB_TIMEOUT_MS;
	int err;

	isp_begin(isp);

	if (r->type == ISP_REC_WARMUP) {
		isp->plane[0] = isp->warm_dma;
		isp->plane[1] = isp->warm_dma;
		isp->plane[2] = isp->warm_dma;
	}

	err = isp_emit_record(isp, r);
	if (err)
		return err;

	if (r->type == ISP_REC_WARMUP) {
		err = isp_emit_loaded(isp);
		if (!err)
			err = isp_emit_vi_shot(isp, shot);
		if (err)
			return err;
		timeout = isp_frame_timeout_ms;
	} else {
		shot = NULL;
	}

	err = isp_run(isp, shot, timeout, r->type == ISP_REC_WARMUP ?
		      "warm-up" : "configuration");
	dev_dbg(isp->dev, "record type %u (%ux%u, %u words, %u incrs): %d\n",
		r->type, r->width, r->height, isp->n, isp->incrs, err);

	return err;
}

/*
 * Session API used by the VI driver
 */
struct tegra_isp *tegra124_isp_get(struct device_node *np)
{
	struct platform_device *pdev;
	struct tegra_isp *isp;

	pdev = of_find_device_by_node(np);
	if (!pdev)
		return ERR_PTR(-EPROBE_DEFER);

	isp = platform_get_drvdata(pdev);
	if (!isp) {
		put_device(&pdev->dev);
		return ERR_PTR(-EPROBE_DEFER);
	}

	return isp;
}

void tegra124_isp_put(struct tegra_isp *isp)
{
	if (!IS_ERR_OR_NULL(isp))
		put_device(isp->dev);
}

struct device *tegra124_isp_dev(struct tegra_isp *isp)
{
	return isp->dev;
}

unsigned long tegra124_isp_clk_rate(struct tegra_isp *isp)
{
	return clk_get_rate(isp->clk);
}

/*
 * The "isp" mux/divider: ISP-A's own clock, while ISP-B's clock is a gate below it. Both ISPs run at the
 * rate of this one divider.
 */
static struct clk *isp_mux_clk(struct tegra_isp *isp)
{
	return isp->class_id == ISP_CLASS_A ? isp->clk : clk_get_parent(isp->clk);
}

/* the open session runs the ISP from PLL_C4 */
bool tegra124_isp_on_pllc4(struct tegra_isp *isp)
{
	return isp->open && isp->clk_parent_saved;
}

/* VI_CSI_n IMAGE_DEF destination bit of this ISP */
u32 tegra124_isp_vi_dest(struct tegra_isp *isp)
{
	return isp->class_id == ISP_CLASS_A ? 0x2 : 0x4;
}

static void isp_free_session(struct tegra_isp *isp)
{
	unsigned int i;

	if (isp->chan)
		host1x_channel_put(isp->chan);
	isp->chan = NULL;
	host1x_syncpt_put(isp->sp);
	isp->sp = NULL;
	for (i = 0; i < ISP_EV_NUM; i++) {
		if (isp->ev_sp[i])
			host1x_syncpt_put(isp->ev_sp[i]);
		isp->ev_sp[i] = NULL;
	}
	if (isp->chain_sp)
		host1x_syncpt_put(isp->chain_sp);
	isp->chain_sp = NULL;
	for (i = 0; i < 2; i++) {
		if (isp->fsp[i])
			host1x_syncpt_put(isp->fsp[i]);
		isp->fsp[i] = NULL;
	}

	if (isp->warm)
		dma_free_coherent(isp->dev, ISP_WARM_SIZE, isp->warm,
				  isp->warm_dma);
	if (isp->stats)
		dma_free_coherent(isp->dev, ISP_STATS_SIZE, isp->stats,
				  isp->stats_dma);
	if (isp->work)
		dma_free_coherent(isp->dev, ISP_WORK_SIZE, isp->work,
				  isp->work_dma);
	isp->warm = isp->stats = isp->work = NULL;

	kvfree(isp->cmd);
	isp->cmd = NULL;
	kfree(isp->recs);
	isp->recs = NULL;
	isp->cal = NULL;
	release_firmware(isp->fw);
	isp->fw = NULL;
	release_firmware(isp->cal_fw);
	isp->cal_fw = NULL;
	isp->cal_has_bl = isp->cal_has_tone = isp->cal_has_lsc = false;
	isp->cal_nccms = 0;
}

/*
 * Power the ISP, send the opening configuration and route the VI channel to
 * it. Called before the sensor starts streaming.
 */
int tegra124_isp_open(struct tegra_isp *isp, unsigned int width,
		      unsigned int height, unsigned long pllc4_hz,
		      const struct tegra_isp_vi_shot *shot)
{
	unsigned int i;
	int err;

	mutex_lock(&isp->lock);

	if (isp->open) {
		err = -EBUSY;
		goto unlock;
	}

	isp->width = width;
	isp->height = height;
	isp->broken = false;
	isp->fcount = 0;
	isp->fhead = 0;
	isp->frames = 0;
	isp->quiet = false;
	isp->wb_rec_r = isp->wb_rec_b = 0;
	/* start from the last settled gains of this sensor, else the recorded ones */
	{
		int si = !strcmp(isp->sensor, "imx179");

		WRITE_ONCE(isp->wb_r, isp->good_wb_r[si]);
		WRITE_ONCE(isp->wb_b, isp->good_wb_b[si]);
	}
	isp->cur_gamma = isp->cur_sat = ~0u;
	isp->cur_wb_r = isp->cur_wb_b = ~0u;
	isp->cur_tone_cal = isp->cur_bl_cal = isp->cur_ccm_on = -1;
	isp->cur_lsc_done = false;
	isp->cur_ccm_cct = ~0u;

	isp_step(isp, "open %ux%u: firmware %s", width, height, isp_firmware);
	err = request_firmware(&isp->fw, isp_firmware, isp->dev);
	if (err) {
		dev_err(isp->dev, "no configuration %s: %d\n", isp_firmware, err);
		goto unlock;
	}

	err = isp_parse_fw(isp);
	if (err || !isp->cal) {
		dev_err(isp->dev, "bad configuration %s: %d\n", isp_firmware, err);
		err = -EINVAL;
		goto free;
	}

	{
		char cal_path[64];
		const char *sname = isp->sensor[0] ? isp->sensor : "ov5693";

		snprintf(cal_path, sizeof(cal_path),
			 "nvidia/tegra124/isp-%s.cal", sname);
		if (!firmware_request_nowarn(&isp->cal_fw, cal_path, isp->dev)) {
			if (isp_parse_cal(isp)) {
				dev_warn(isp->dev, "bad calibration %s\n", cal_path);
				release_firmware(isp->cal_fw);
				isp->cal_fw = NULL;
				isp->cal_has_bl = isp->cal_has_tone = false;
				isp->cal_has_lsc = false;
				isp->cal_nccms = 0;
			} else {
				dev_info(isp->dev,
					 "loaded %s (bl=%d tone=%d lsc=%d ccms=%u)\n",
					 cal_path, isp->cal_has_bl,
					 isp->cal_has_tone, isp->cal_has_lsc,
					 isp->cal_nccms);
			}
		}
	}

	err = -ENOMEM;
	isp->cmd = kvmalloc_array(ISP_CMD_WORDS, sizeof(u32), GFP_KERNEL);
	isp->work = dma_alloc_coherent(isp->dev, ISP_WORK_SIZE, &isp->work_dma,
				       GFP_KERNEL);
	isp->stats = dma_alloc_coherent(isp->dev, ISP_STATS_SIZE,
					&isp->stats_dma, GFP_KERNEL);
	isp->warm = dma_alloc_coherent(isp->dev, ISP_WARM_SIZE, &isp->warm_dma,
				       GFP_KERNEL);
	if (!isp->cmd || !isp->work || !isp->stats || !isp->warm)
		goto free;

	isp_step(isp, "open: %u records, buffers work %pad stats %pad warm %pad",
		 isp->nrecs, &isp->work_dma, &isp->stats_dma, &isp->warm_dma);

	/* grate API, not the tegra-video compat macro */
	isp->sp = (host1x_syncpt_request)(isp->host);
	if (IS_ERR_OR_NULL(isp->sp)) {
		err = isp->sp ? PTR_ERR(isp->sp) : -ENOMEM;
		isp->sp = NULL;
		goto free;
	}
	host1x_syncpt_associate_device(isp->sp, isp->dev);

	isp->chain_sp = (host1x_syncpt_request)(isp->host);
	if (IS_ERR_OR_NULL(isp->chain_sp))
		isp->chain_sp = NULL;
	else
		host1x_syncpt_associate_device(isp->chain_sp, isp->dev);
	for (i = 0; i < 2; i++) {
		isp->fsp[i] = (host1x_syncpt_request)(isp->host);
		if (IS_ERR_OR_NULL(isp->fsp[i]))
			isp->fsp[i] = NULL;
		else
			host1x_syncpt_associate_device(isp->fsp[i], isp->dev);
	}

	if (isp_split) {
		for (i = 0; i < ISP_EV_NUM; i++) {
			struct host1x_syncpt *sp;

			sp = (host1x_syncpt_request)(isp->host);
			if (IS_ERR_OR_NULL(sp))
				break;
			host1x_syncpt_associate_device(sp, isp->dev);
			isp->ev_sp[i] = sp;
		}
	}

	isp->chan = host1x_channel_request(isp->host, isp->dev, 1024);
	if (IS_ERR(isp->chan)) {
		err = PTR_ERR(isp->chan);
		isp->chan = NULL;
		goto free;
	}

	isp_step(isp, "open: sync point %u, channel %u; powering up",
		 isp->sp->id, isp->chan->id);

	isp->clk_parent_saved = NULL;
	err = -ENOENT;
	if (!pllc4_hz)
		pllc4_hz = isp_pllc4_hz;
	if (isp_clk_src == 1) {
		struct clk *mux = isp_mux_clk(isp);
		struct clk *pllc4 = clk_get_sys(NULL, "pll_c4");

		if (mux && !IS_ERR(pllc4)) {
			struct clk *old = clk_get_parent(mux);

			int e1, e2 = 0, e3 = 0;

			e1 = clk_set_rate(pllc4, pllc4_hz);
			if (!e1)
				e2 = clk_set_parent(mux, pllc4);
			if (!e1 && !e2)
				e3 = clk_set_rate(mux, clk_get_rate(pllc4));
			err = e1 ?: e2 ?: e3;
			if (!e1 && !e2)
				isp->clk_parent_saved = old;
			if (err)
				dev_warn(isp->dev, "PLL_C4 %lu Hz: rate %d parent %d mux rate %d (pll_c4 %lu Hz)\n",
					 pllc4_hz, e1, e2, e3, clk_get_rate(pllc4));
			clk_put(pllc4);
		}
	}
	if (err && isp_clk_hz) {
		struct clk *mux = isp_mux_clk(isp);

		err = clk_set_rate(mux ? mux : isp->clk, isp_clk_hz);
		if (err)
			dev_warn(isp->dev, "clock %u Hz: %d\n", isp_clk_hz, err);
	}

	err = pm_runtime_resume_and_get(isp->dev);
	if (err < 0) {
		dev_err(isp->dev, "power up failed: %d\n", err);
		goto free;
	}

	isp_step(isp, "open: powered, clock %lu Hz", clk_get_rate(isp->clk));

	err = isp_hw_check(isp, "open");
	if (err)
		goto put;

	if (isp->icc)
		icc_set_bw(isp->icc, 0, MBps_to_icc(width * height * 3 / 2 *
						    30 / 1000000 * 2 + 50));

	isp_step(isp, "open: PIO 0x0fc");
	isp_step(isp, "open: 0x0fc reads 0x%08x", readl(isp->regs + ISP_PIO_0FC));
	if (isp_pio_fc >= 0)
		isp_writel(isp, isp_pio_fc, ISP_PIO_0FC);
	isp_step(isp, "open: 0x0fc now 0x%08x", readl(isp->regs + ISP_PIO_0FC));
	isp_step(isp, "open: PIO done, opening records");

	for (i = 0; i < isp->nrecs; i++) {
		if (isp->recs[i].type != ISP_REC_OPEN)
			continue;
		err = isp_run_record(isp, &isp->recs[i], NULL);
		if (err)
			goto put;
	}

	isp_begin(isp);
	/* VI routing by method before the sensor streams (stock order) */
	if (!err) {
		u32 base = shot->csi_base / 4;
		u32 rt[] = { OP_SETCLASS(VI_CLASS),
			     OP_INCR(base + 0x64 / 4, 1), isp_ispintf,
			     OP_INCR(base + 0x0c / 4, 1), shot->image_def };

		for (i = 0; !err && i < ARRAY_SIZE(rt); i++)
			err = isp_put(isp, rt[i]);
	}

	if (!err && isp->n)
		err = isp_run(isp, NULL, ISP_JOB_TIMEOUT_MS, "routing");
	if (err)
		goto put;

	isp->open = true;
	mutex_unlock(&isp->lock);

	isp_step(isp, "open: done");
	dev_dbg(isp->dev, "session %ux%u open, sync point %u\n", width, height,
		isp->sp->id);

	return 0;

put:
	if (isp->icc)
		icc_set_bw(isp->icc, 0, 0);
	pm_runtime_put_sync(isp->dev);
free:
	isp_free_session(isp);
unlock:
	mutex_unlock(&isp->lock);
	return err;
}

/*
 * Warm-up frames and the working configuration. Called once the sensor
 * streams: each warm-up consumes one VI frame.
 */
int tegra124_isp_warmup(struct tegra_isp *isp,
			const struct tegra_isp_vi_shot *shot)
{
	const struct isp_rec *real = NULL, *fallback = NULL, *aspect = NULL;
	unsigned int i;
	int err = 0;

	mutex_lock(&isp->lock);

	if (!isp->open) {
		err = -EINVAL;
		goto unlock;
	}

	for (i = 0; i < isp->nrecs; i++) {
		const struct isp_rec *r = &isp->recs[i];

		if (r->type != ISP_REC_REAL)
			continue;
		if (r->width == isp->width && r->height == isp->height &&
		    !isp_formula)
			real = r;
		else if (r->width && !isp_formula && !aspect &&
			 r->width * isp->height == r->height * isp->width)
			aspect = r;
		else if (!r->width && !fallback)
			fallback = r;
	}

	/*
	 * No configuration recorded at this size: one recorded at the same aspect ratio, its geometry
	 * scaled (isp_patch), rather than the size-independent one. That one comes from the 4:3 photo
	 * mode, and its other settings shift the lens shading: 16:9 frames turn pink at the corners.
	 */
	if (!real && aspect) {
		dev_info(isp->dev, "no recorded configuration for %ux%u, scaling the %ux%u one\n",
			 isp->width, isp->height, aspect->width, aspect->height);
		real = aspect;
	}
	if (!real) {
		dev_info(isp->dev,
			 "no recorded configuration for %ux%u, geometry by formula\n",
			 isp->width, isp->height);
		real = fallback;
	}

	if (isp_warmup_real && real) {
		isp_step(isp, "working configuration %ux%u before the warm-ups",
			 real->width, real->height);
		err = isp_run_record(isp, real, NULL);
	}

	for (i = 0; i < isp->nrecs && !err; i++) {
		const struct isp_rec *r = &isp->recs[i];

		if (r->type != ISP_REC_WARMUP && r->type != ISP_REC_PLAIN)
			continue;
		isp_step(isp, "warm-up: record %u type %u", i, r->type);
		err = isp_run_record(isp, r, shot);
	}

	if (!err && real)
		isp_step(isp, "working configuration %ux%u", real->width,
			 real->height);
	if (!err)
		err = real ? isp_run_record(isp, real, NULL) : -EINVAL;
	/*
	 * The opening leaves the tone curve off (0x650 = 3) and the working
	 * configuration carries BT.601 and its own white balance.
	 */
	if (!err) {
		isp->cur_gamma = 0;
		isp->cur_sat = 100;
		isp->cur_wb_r = isp_wb_r ?: isp->wb_rec_r;
		isp->cur_wb_b = isp_wb_b ?: isp->wb_rec_b;
	}
	for (i = 0; !err && isp_steady && i < isp->nrecs; i++)
		if (isp->recs[i].type == ISP_REC_STEADY) {
			err = isp_run_record(isp, &isp->recs[i], NULL);
			/* stock steady state: its own curve and white balance */
			isp->cur_gamma = isp->cur_wb_r = isp->cur_wb_b = ~0u;
		}
	if (!err)
		isp_step(isp, "warm-up: done");

unlock:
	mutex_unlock(&isp->lock);
	return err;
}

/* build one frame job in isp->cmd: [wait for the previous], cal, frame, VI shot */
static int isp_build_frame(struct tegra_isp *isp, dma_addr_t addr,
			   const struct tegra_isp_vi_shot *shot, bool chain,
			   bool wait_prev)
{
	unsigned int w = isp->width, h = isp->height, i;
	struct tegra_isp_layout lay;
	int err = 0;

	tegra124_isp_layout(w, h, &lay);
	isp->plane[0] = addr;
	isp->plane[1] = addr + lay.offset_u;
	isp->plane[2] = addr + lay.offset_v;

	isp_begin(isp);
	if (chain)
		isp->cur = isp->fsp[(isp->fhead + isp->fcount) % 2];
	if (wait_prev) {
		/* the previous frame job's last increment: its frame is done */
		u32 wt[] = { OP_SETCLASS(HOST1X_CLASS),
			     OP_INCR(HOST1X_WAIT_SYNCPT, 1),
			     (isp->chain_sp->id << 24) |
			     (isp->chain_target & 0xffffff) };

		for (i = 0; !err && i < ARRAY_SIZE(wt); i++)
			err = isp_put(isp, wt[i]);
	}
	if (!err)
		err = isp_emit_params(isp);
	if (!err)
		err = isp_emit_record(isp, isp->cal);
	if (!err) {
		u32 g[] = {
			OP_SETCLASS(isp->class_id),
			OP_INCR(ISP_OUT_WIDTH, 1), ((w - 1) & 0x3fff) << 16,
			OP_INCR(ISP_OUT_HEIGHT, 1), ((h - 1) & 0x3fff) << 16,
			OP_INCR(ISP_OUT_FORMAT, 1),
			isp_pitch ? ISP_FMT_YUV420_PL : ISP_FMT_YUV420_BL,
			OP_INCR(ISP_OUT_E03, 1), 0,
			OP_INCR(ISP_OUT_Y, 3), isp->plane[0], 0, lay.stride_y,
			OP_INCR(ISP_OUT_U, 3), isp->plane[1], 0, lay.stride_uv,
			OP_INCR(ISP_OUT_V, 3), isp->plane[2], 0, lay.stride_uv,
			OP_INCR(ISP_PROC, 6), 0, 0, 0, 0, 0, (h << 16) | w,
		};
		u32 g3[] = {
			OP_NONINCR(ISP_INCR_SYNCPT, 1),
			chain && isp_chain_cond == 4 ?
				(ISP_SP_OP_DONE << 8) | isp->chain_sp->id :
				isp_arm(isp, ISP_SP_OP_DONE),
			OP_NONINCR(ISP_INCR_SYNCPT, 1),
			chain && isp_chain_cond != 4 ?
				(ISP_SP_STATS_DONE << 8) | isp->chain_sp->id :
				isp_arm(isp, ISP_SP_STATS_DONE),
			OP_NONINCR(ISP_INCR_SYNCPT, 1), isp_arm(isp, ISP_SP_RD_DONE),
			OP_NONINCR(ISP_TRIGGER, 1), ISP_TRIGGER_SENSOR,
		};

		for (i = 0; !err && i < ARRAY_SIZE(g); i++)
			err = isp_put(isp, g[i]);
		for (i = 0; !err && i < ARRAY_SIZE(g3); i++)
			err = isp_put(isp, g3[i]);
	}
	if (!err)
		err = isp_emit_loaded(isp);
	if (!err)
		err = isp_emit_vi_shot(isp, shot);
	if (!err && chain)
		isp->chain_target++;

	return err;
}

/* One frame: cal round + output job + VI shot, returns once written. */
int tegra124_isp_frame(struct tegra_isp *isp, dma_addr_t addr,
		       const struct tegra_isp_vi_shot *shot)
{
	int err;

	mutex_lock(&isp->lock);

	if (!isp->open || isp->fcount) {
		err = -EINVAL;
		goto unlock;
	}

	err = isp_build_frame(isp, addr, shot, false, false);
	if (!err) {
		isp_step(isp, "frame %u", isp->frames);
		err = isp_run(isp, shot, isp_frame_timeout_ms, "frame");
		/* markers for the first frames only */
		isp->quiet = ++isp->frames >= 3;
	}

unlock:
	mutex_unlock(&isp->lock);
	return err;
}

/* can frames be pipelined with this shot (no diagnostics, no CPU shot)? */
bool tegra124_isp_can_pipeline(struct tegra_isp *isp,
			       const struct tegra_isp_vi_shot *shot)
{
	return isp_pipeline >= 2 && !isp_split && !shot->mmio_shot &&
	       !shot->prepare;
}

/* queue one frame job behind the ones in flight (at most two) */
int tegra124_isp_frame_queue(struct tegra_isp *isp, dma_addr_t addr,
			     const struct tegra_isp_vi_shot *shot)
{
	unsigned int slot;
	int err;

	mutex_lock(&isp->lock);

	if (!isp->open || isp->fcount >= 2) {
		err = -EINVAL;
		goto unlock;
	}

	if (!isp->chain_sp || !isp->fsp[0] || !isp->fsp[1]) {
		err = -EINVAL;
		goto unlock;
	}
	if (!isp->fcount)
		isp->chain_target = host1x_syncpt_read(isp->chain_sp);
	err = isp_build_frame(isp, addr, shot, true, isp->fcount > 0);
	if (err)
		goto unlock;

	slot = (isp->fhead + isp->fcount) % 2;
	isp_step(isp, "frame %u queued (%u in flight)", isp->frames,
		 isp->fcount);
	err = isp_submit(isp, &isp->fjob[slot], shot, "frame",
			 &isp->ffence[slot]);
	if (!err) {
		isp->fcount++;
		isp->quiet = ++isp->frames >= 3;
	}

unlock:
	mutex_unlock(&isp->lock);
	return err;
}

static void isp_frames_drop(struct tegra_isp *isp)
{
	while (isp->fcount) {
		unsigned int i = isp->fhead;

		if (!dma_fence_is_signaled(isp->ffence[i]))
			host1x_channel_cleanup_job(isp->chan, &isp->fjob[i],
						   isp->ffence[i]);
		dma_fence_put(isp->ffence[i]);
		host1x_cleanup_job(isp->host, &isp->fjob[i]);
		isp->fhead ^= 1;
		isp->fcount--;
	}
}

/* is the oldest queued frame written? */
bool tegra124_isp_frame_ready(struct tegra_isp *isp)
{
	return isp->fcount && dma_fence_is_signaled(isp->ffence[isp->fhead]);
}

/* wait for the oldest queued frame; 0 = written */
int tegra124_isp_frame_complete(struct tegra_isp *isp)
{
	unsigned int i;
	long ret;
	int err = 0;

	mutex_lock(&isp->lock);

	if (!isp->fcount) {
		err = -EINVAL;
		goto unlock;
	}

	i = isp->fhead;
	ret = dma_fence_wait_timeout(isp->ffence[i], false,
				     msecs_to_jiffies(isp_frame_timeout_ms));
	if (ret <= 0) {
		dev_err(isp->dev, "frame: timeout (%u in flight), chain sync point %u at %u of %u\n",
			isp->fcount, isp->chain_sp->id,
			host1x_syncpt_read(isp->chain_sp), isp->chain_target);
		host1x_channel_reset(isp->chan);
		for (i = 0; i < 2; i++) {
			host1x_syncpt_detach_fences(isp->fsp[i]);
			host1x_syncpt_reset(isp->fsp[i], -ETIMEDOUT);
		}
		isp_frames_drop(isp);
		isp_hw_reset(isp);
		isp->broken = true;
		err = ret < 0 ? ret : -ETIMEDOUT;
		goto unlock;
	}

	dma_fence_put(isp->ffence[i]);
	host1x_cleanup_job(isp->host, &isp->fjob[i]);
	isp->fhead ^= 1;
	isp->fcount--;

unlock:
	mutex_unlock(&isp->lock);
	return err;
}

/*
 * End of session, the stock's way: no write reaches the ISP, it keeps its
 * configuration and loses power when it idles.
 */
void tegra124_isp_close(struct tegra_isp *isp)
{
	mutex_lock(&isp->lock);

	if (isp->open) {
		isp->quiet = false;
		isp_step(isp, "close after %u frames%s", isp->frames,
			 isp->broken ? " (broken)" : "");
		if (isp->fcount) {
			/* frames that will never come: stop the channel first */
			host1x_channel_reset(isp->chan);
			host1x_syncpt_detach_fences(isp->fsp[0]);
			host1x_syncpt_reset(isp->fsp[0], -ECANCELED);
			host1x_syncpt_detach_fences(isp->fsp[1]);
			host1x_syncpt_reset(isp->fsp[1], -ECANCELED);
			isp_frames_drop(isp);
		}
		if (isp->icc)
			icc_set_bw(isp->icc, 0, 0);
		pm_runtime_put_sync(isp->dev);
		if (isp->clk_parent_saved) {
			clk_set_parent(isp_mux_clk(isp), isp->clk_parent_saved);
			isp->clk_parent_saved = NULL;
		}
		isp_free_session(isp);
		isp->open = false;
	}

	mutex_unlock(&isp->lock);
}

/*
 * Power management
 */
static int tegra124_isp_runtime_suspend(struct device *dev)
{
	struct tegra_isp *isp = dev_get_drvdata(dev);

	reset_control_assert(isp->rst);
	clk_disable_unprepare(isp->clk);
	reset_control_release(isp->rst);

	return 0;
}

static int tegra124_isp_runtime_resume(struct device *dev)
{
	struct tegra_isp *isp = dev_get_drvdata(dev);
	int err;

	err = reset_control_acquire(isp->rst);
	if (err)
		return err;

	reset_control_assert(isp->rst);

	err = clk_prepare_enable(isp->clk);
	if (err) {
		reset_control_release(isp->rst);
		return err;
	}

	usleep_range(10, 20);
	reset_control_deassert(isp->rst);
	isp_writel(isp, isp_cg ? ISP_CG_2ND_LEVEL_EN : 0, ISP_CG_CTRL);

	return 0;
}

static int tegra124_isp_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct resource *res;
	struct tegra_isp *isp;

	isp = devm_kzalloc(dev, sizeof(*isp), GFP_KERNEL);
	if (!isp)
		return -ENOMEM;
	isp->hw_ccm_on = -1;	/* unknown until the first session programs it */
	isp->ccm_inv[0] = isp->ccm_inv[4] = isp->ccm_inv[8] = 4096;

	isp->dev = dev;
	mutex_init(&isp->lock);

	/* the ISP is a host1x client: the parent is the host1x controller */
	isp->host = dev->parent ? dev_get_drvdata(dev->parent) : NULL;
	if (!isp->host)
		return -EPROBE_DEFER;

	isp->regs = devm_platform_get_and_ioremap_resource(pdev, 0, &res);
	if (IS_ERR(isp->regs))
		return PTR_ERR(isp->regs);

	/* ISP-B sits 512 KiB above ISP-A */
	isp->class_id = (res->start & 0x80000) ? ISP_CLASS_B : ISP_CLASS_A;

	isp->clk = devm_clk_get(dev, NULL);
	if (IS_ERR(isp->clk))
		return dev_err_probe(dev, PTR_ERR(isp->clk), "no clock\n");

	isp->rst = devm_reset_control_get_exclusive_released(dev, "isp");
	if (IS_ERR(isp->rst))
		return dev_err_probe(dev, PTR_ERR(isp->rst), "no reset\n");

	isp->icc = devm_of_icc_get(dev, "write");
	if (IS_ERR(isp->icc))
		return dev_err_probe(dev, PTR_ERR(isp->icc),
				     "no interconnect path\n");

	if (!dev->pm_domain)
		return dev_err_probe(dev, -ENOENT, "PM domain is not attached\n");

	isp->fence_context = dma_fence_context_alloc(1);

	platform_set_drvdata(pdev, isp);
	pm_runtime_enable(dev);
	isp_debugfs_init(isp);

	dev_info(dev, "ISP-%c, class %#x\n",
		 isp->class_id == ISP_CLASS_A ? 'A' : 'B', isp->class_id);

	return 0;
}

static void tegra124_isp_remove(struct platform_device *pdev)
{
	struct tegra_isp *isp = platform_get_drvdata(pdev);

	debugfs_remove_recursive(isp->debugfs);
	tegra124_isp_close(isp);
	pm_runtime_disable(&pdev->dev);
}

static const struct of_device_id tegra124_isp_of_match[] = {
	{ .compatible = "nvidia,tegra124-isp" },
	{ }
};
MODULE_DEVICE_TABLE(of, tegra124_isp_of_match);

static const struct dev_pm_ops tegra124_isp_pm_ops = {
	RUNTIME_PM_OPS(tegra124_isp_runtime_suspend,
		       tegra124_isp_runtime_resume, NULL)
};

struct platform_driver tegra124_isp_driver = {
	.driver = {
		.name = "tegra124-isp",
		.of_match_table = tegra124_isp_of_match,
		.pm = pm_ptr(&tegra124_isp_pm_ops),
	},
	.probe = tegra124_isp_probe,
	.remove = tegra124_isp_remove,
};
