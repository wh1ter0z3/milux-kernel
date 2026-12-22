// SPDX-License-Identifier: GPL-2.0-only
/*
 * Sony IMX179 8 Mpixel CMOS image sensor driver
 *
 * The register settings come from the GPL-2.0 vendor drivers for this
 * sensor: NVIDIA's imx179.c (L4T, Copyright (c) 2014 NVIDIA CORPORATION;
 * PLL, line length, analogue settings, full array mode) and Xiaomi's
 * imx179.c in its Mi Pad 1 kernel release (1920x1080 and 1280x720 windows).
 *
 * The sensor runs from a 24 MHz INCK with its PLL at 648 MHz, which gives
 * a 324 MHz (648 Mbps) MIPI CSI-2 link and a pixel rate of 259.2 Mpixel/s
 * on four data lanes. All modes use a line length of 3440 pixel clocks and
 * the frame lengths of the vendor tables, i.e. at most 30 frames per
 * second; longer frames (lower rates, longer exposures) are allowed.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/units.h>

#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

/* SMIA-style identification and control registers */
#define IMX179_REG_MODEL_ID		CCI_REG16(0x0000)
#define IMX179_REG_ID_ALT		CCI_REG16(0x0002)
#define IMX179_MODEL_ID			0x0179
#define IMX179_MODEL_ID_MASK		0x0fff

#define IMX179_REG_MODE_SELECT		CCI_REG8(0x0100)
#define IMX179_MODE_STANDBY		0x00
#define IMX179_MODE_STREAMING		0x01
#define IMX179_REG_ORIENTATION		CCI_REG8(0x0101)
#define IMX179_ORIENTATION_HFLIP	BIT(0)
#define IMX179_ORIENTATION_VFLIP	BIT(1)
#define IMX179_REG_GROUP_HOLD		CCI_REG8(0x0104)
#define IMX179_REG_CSI_LANE_MODE	CCI_REG8(0x0114)
#define IMX179_CSI_2_LANE_MODE		0x01

#define IMX179_REG_EXPOSURE		CCI_REG16(0x0202)
#define IMX179_EXPOSURE_MIN		1
#define IMX179_EXPOSURE_MARGIN		4

/* analogue gain = 256 / (256 - code) */
#define IMX179_REG_ANALOGUE_GAIN	CCI_REG8(0x0205)
#define IMX179_ANA_GAIN_MIN		0
#define IMX179_ANA_GAIN_MAX		240
#define IMX179_ANA_GAIN_DEFAULT		0

/* digital gain, 4.8 fixed point per colour channel */
#define IMX179_REG_DIG_GAIN_GR		CCI_REG16(0x020e)
#define IMX179_REG_DIG_GAIN_R		CCI_REG16(0x0210)
#define IMX179_REG_DIG_GAIN_B		CCI_REG16(0x0212)
#define IMX179_REG_DIG_GAIN_GB		CCI_REG16(0x0214)
#define IMX179_DGTL_GAIN_MIN		0x0100
#define IMX179_DGTL_GAIN_MAX		0x0fff
#define IMX179_DGTL_GAIN_DEFAULT	0x0100

#define IMX179_REG_VT_PIX_CLK_DIV	CCI_REG8(0x0301)
#define IMX179_REG_OP_PIX_CLK_DIV	CCI_REG8(0x0309)

#define IMX179_REG_FRAME_LENGTH		CCI_REG16(0x0340)
#define IMX179_FRAME_LENGTH_MAX		0xffff
#define IMX179_REG_LINE_LENGTH		CCI_REG16(0x0342)
#define IMX179_LINE_LENGTH		3440
#define IMX179_LINE_LENGTH_MAX		0xffff

#define IMX179_REG_X_ADDR_START		CCI_REG16(0x0344)
#define IMX179_REG_Y_ADDR_START		CCI_REG16(0x0346)
#define IMX179_REG_X_ADDR_END		CCI_REG16(0x0348)
#define IMX179_REG_Y_ADDR_END		CCI_REG16(0x034a)
#define IMX179_REG_X_OUTPUT_SIZE	CCI_REG16(0x034c)
#define IMX179_REG_Y_OUTPUT_SIZE	CCI_REG16(0x034e)
#define IMX179_REG_BINNING_MODE		CCI_REG8(0x0390)
#define IMX179_REG_SCALING_MODE		CCI_REG8(0x0401)
#define IMX179_REG_SCALE_M		CCI_REG8(0x0405)
/* size of the image before the scaler (vendor tables) */
#define IMX179_REG_PRESCALE_WIDTH	CCI_REG16(0x33d4)
#define IMX179_REG_PRESCALE_HEIGHT	CCI_REG16(0x33d6)

#define IMX179_REG_TEST_PATTERN		CCI_REG16(0x0600)

#define IMX179_INCK_FREQ		(24 * HZ_PER_MHZ)
#define IMX179_LINK_FREQ		324000000ULL
/* 648 Mbps per lane, 10 bits per pixel */
#define IMX179_PIXEL_RATE(lanes)	(IMX179_LINK_FREQ * 2 * (lanes) / 10)

#define IMX179_PIXEL_ARRAY_WIDTH	3280U
#define IMX179_PIXEL_ARRAY_HEIGHT	2464U

static const char * const imx179_supply_names[] = {
	"dvdd",		/* digital core 1.2 V */
	"iovdd",	/* interface 1.8 V */
	"avdd",		/* analogue 2.7 V */
};

#define IMX179_NUM_SUPPLIES	ARRAY_SIZE(imx179_supply_names)

/*
 * Settings shared by all modes: PLL (24 MHz / 6 * 162 = 648 MHz), system and
 * output clock dividers, the 24 MHz INCK frequency (0x3368/0x3369) and the
 * vendor analogue tuning. The vendor tables write these with every mode.
 */
static const struct cci_reg_sequence imx179_common_regs[] = {
	{ CCI_REG8(0x0303), 0x01 },	/* vt_sys_clk_div */
	{ CCI_REG8(0x0305), 0x06 },	/* pre_pll_clk_div */
	{ CCI_REG8(0x030b), 0x01 },	/* op_sys_clk_div */
	{ CCI_REG16(0x030c), 0x00a2 },	/* pll_multiplier */
	{ IMX179_REG_LINE_LENGTH, IMX179_LINE_LENGTH },
	{ CCI_REG8(0x0383), 0x01 },	/* x_odd_inc */
	{ CCI_REG8(0x0387), 0x01 },	/* y_odd_inc */
	{ CCI_REG8(0x3020), 0x10 },
	{ CCI_REG8(0x3041), 0x15 },
	{ CCI_REG8(0x3042), 0x87 },
	{ CCI_REG8(0x3089), 0x4f },
	{ CCI_REG8(0x3302), 0x01 },
	{ CCI_REG8(0x3309), 0x9a },
	{ CCI_REG8(0x3344), 0x57 },
	{ CCI_REG8(0x3345), 0x1f },
	{ CCI_REG8(0x3362), 0x0a },
	{ CCI_REG8(0x3363), 0x0a },
	{ CCI_REG8(0x3364), 0x00 },
	{ CCI_REG8(0x3368), 0x18 },	/* INCK 24.00 MHz */
	{ CCI_REG8(0x3369), 0x00 },
	{ CCI_REG8(0x3370), 0x77 },
	{ CCI_REG8(0x3371), 0x2f },
	{ CCI_REG8(0x3372), 0x4f },
	{ CCI_REG8(0x3373), 0x2f },
	{ CCI_REG8(0x3374), 0x2f },
	{ CCI_REG8(0x3375), 0x37 },
	{ CCI_REG8(0x3376), 0x9f },
	{ CCI_REG8(0x3377), 0x37 },
	{ CCI_REG8(0x33c8), 0x00 },
	{ CCI_REG8(0x4100), 0x0e },
	{ CCI_REG8(0x4108), 0x01 },
	{ CCI_REG8(0x4109), 0x7c },
};

/* pixel clock dividers per lane count: 4 lanes as the vendor, 2 halved */
static const struct cci_reg_sequence imx179_4lane_regs[] = {
	{ IMX179_REG_VT_PIX_CLK_DIV, 0x05 },
	{ IMX179_REG_OP_PIX_CLK_DIV, 0x05 },
};

static const struct cci_reg_sequence imx179_2lane_regs[] = {
	{ IMX179_REG_CSI_LANE_MODE, IMX179_CSI_2_LANE_MODE },
	{ IMX179_REG_VT_PIX_CLK_DIV, 0x0a },
	{ IMX179_REG_OP_PIX_CLK_DIV, 0x0a },
};

struct imx179_mode {
	u32 width;
	u32 height;
	/* analogue crop in pixel array coordinates */
	struct v4l2_rect crop;
	/* 0x0390: 0 = none, 1 = 2x2 binning */
	u8 binning;
	/* 0x0401 / 0x0405: scaling mode and down-scale factor 16 / M */
	u8 scaling_mode;
	u8 scale_m;
	/* vendor frame length (lines), the shortest frame this mode uses */
	u32 frame_length;
};

/*
 * 3280x2464 full array (NVIDIA imx179.c), 1920x1080 scaled by 16/27 from a
 * 3240x1824 window and 1280x720 scaled by 16/41 from the full array width.
 * 1640x1232 is the binned table with the full array window.
 */
static const struct imx179_mode imx179_modes[] = {
	{
		.width = 3280, .height = 2464,
		.crop = { .left = 0, .top = 0, .width = 3280, .height = 2464 },
		.binning = 0, .scaling_mode = 0, .scale_m = 16,
		.frame_length = 2507,
	}, {
		.width = 1920, .height = 1080,
		.crop = { .left = 20, .top = 320, .width = 3240, .height = 1824 },
		.binning = 0, .scaling_mode = 2, .scale_m = 27,
		.frame_length = 2510,
	}, {
		.width = 1640, .height = 1232,
		.crop = { .left = 0, .top = 0, .width = 3280, .height = 2464 },
		.binning = 1, .scaling_mode = 0, .scale_m = 16,
		.frame_length = 2510,
	}, {
		/*
		 * The full array width scaled by 16/41 (3280 -> 1280), like the
		 * 1080p mode: the binned 2560x1440 centre window cut ~22% of
		 * the field of view off and looked zoomed in.
		 */
		.width = 1280, .height = 720,
		.crop = { .left = 0, .top = 308, .width = 3280, .height = 1846 },
		.binning = 0, .scaling_mode = 2, .scale_m = 41,
		.frame_length = 2510,
	},
};

#define IMX179_DEFAULT_MODE	(&imx179_modes[3])

/*
 * Bayer order of the array is RGGB. Flipping moves the read-out to the other
 * end of an even-sized window, so each flip changes the order.
 */
static const u32 imx179_mbus_codes[] = {
	MEDIA_BUS_FMT_SRGGB10_1X10,	/* no flip */
	MEDIA_BUS_FMT_SGRBG10_1X10,	/* h flip */
	MEDIA_BUS_FMT_SGBRG10_1X10,	/* v flip */
	MEDIA_BUS_FMT_SBGGR10_1X10,	/* h + v flip */
};

static const char * const imx179_test_pattern_menu[] = {
	"Disabled",
	"Solid Colour",
	"Colour Bars",
	"Colour Bars With Fade to Grey",
	"Pseudorandom Sequence (PN9)",
};

static const s64 imx179_link_freqs[] = {
	IMX179_LINK_FREQ,
};

struct imx179 {
	struct device *dev;
	struct regmap *regmap;
	struct clk *inck;
	struct gpio_desc *reset;
	struct regulator_bulk_data supplies[IMX179_NUM_SUPPLIES];

	struct v4l2_subdev sd;
	struct media_pad pad;

	struct v4l2_ctrl_handler hdl;
	struct v4l2_ctrl *pixel_rate;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *hflip;
	struct v4l2_ctrl *vflip;

	/* protects the active mode, the controls and streaming */
	struct mutex lock;
	const struct imx179_mode *mode;
	struct v4l2_mbus_framefmt fmt;
	unsigned int lanes;
	bool streaming;
};

static inline struct imx179 *to_imx179(struct v4l2_subdev *sd)
{
	return container_of(sd, struct imx179, sd);
}

static u32 imx179_mbus_code(struct imx179 *imx179)
{
	unsigned int i = 0;

	if (imx179->hflip && imx179->hflip->val)
		i |= 1;
	if (imx179->vflip && imx179->vflip->val)
		i |= 2;

	return imx179_mbus_codes[i];
}

static void imx179_fill_fmt(const struct imx179_mode *mode, u32 code,
			    struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = mode->width;
	fmt->height = mode->height;
	fmt->code = code;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

/* -----------------------------------------------------------------------------
 * Controls
 */

static void imx179_update_blank_ranges(struct imx179 *imx179)
{
	const struct imx179_mode *mode = imx179->mode;
	u32 hblank = IMX179_LINE_LENGTH - mode->width;
	u32 vblank_min = mode->frame_length - mode->height;

	__v4l2_ctrl_modify_range(imx179->hblank, hblank,
				 IMX179_LINE_LENGTH_MAX - mode->width, 1,
				 hblank);
	__v4l2_ctrl_s_ctrl(imx179->hblank, hblank);
	__v4l2_ctrl_modify_range(imx179->vblank, vblank_min,
				 IMX179_FRAME_LENGTH_MAX - mode->height, 1,
				 vblank_min);
	__v4l2_ctrl_s_ctrl(imx179->vblank, vblank_min);
}

static int imx179_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct imx179 *imx179 = container_of(ctrl->handler, struct imx179, hdl);
	const struct imx179_mode *mode = imx179->mode;
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		int exposure_max = mode->height + ctrl->val -
				   IMX179_EXPOSURE_MARGIN;

		__v4l2_ctrl_modify_range(imx179->exposure,
					 imx179->exposure->minimum,
					 exposure_max, imx179->exposure->step,
					 min(imx179->exposure->val,
					     exposure_max));
	}

	/* registers are written at stream start while powered down */
	if (!pm_runtime_get_if_in_use(imx179->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		cci_write(imx179->regmap, IMX179_REG_EXPOSURE, ctrl->val, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		cci_write(imx179->regmap, IMX179_REG_ANALOGUE_GAIN, ctrl->val,
			  &ret);
		break;
	case V4L2_CID_DIGITAL_GAIN:
		cci_write(imx179->regmap, IMX179_REG_DIG_GAIN_GR, ctrl->val, &ret);
		cci_write(imx179->regmap, IMX179_REG_DIG_GAIN_R, ctrl->val, &ret);
		cci_write(imx179->regmap, IMX179_REG_DIG_GAIN_B, ctrl->val, &ret);
		cci_write(imx179->regmap, IMX179_REG_DIG_GAIN_GB, ctrl->val, &ret);
		break;
	case V4L2_CID_VBLANK:
		cci_write(imx179->regmap, IMX179_REG_FRAME_LENGTH,
			  mode->height + ctrl->val, &ret);
		break;
	case V4L2_CID_HBLANK:
		cci_write(imx179->regmap, IMX179_REG_LINE_LENGTH,
			  mode->width + ctrl->val, &ret);
		break;
	case V4L2_CID_HFLIP:
	case V4L2_CID_VFLIP:
		cci_write(imx179->regmap, IMX179_REG_ORIENTATION,
			  (imx179->hflip->val ? IMX179_ORIENTATION_HFLIP : 0) |
			  (imx179->vflip->val ? IMX179_ORIENTATION_VFLIP : 0),
			  &ret);
		break;
	case V4L2_CID_TEST_PATTERN:
		cci_write(imx179->regmap, IMX179_REG_TEST_PATTERN, ctrl->val,
			  &ret);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_put(imx179->dev);

	return ret;
}

static const struct v4l2_ctrl_ops imx179_ctrl_ops = {
	.s_ctrl = imx179_set_ctrl,
};

static int imx179_init_controls(struct imx179 *imx179)
{
	const struct imx179_mode *mode = imx179->mode;
	const struct v4l2_ctrl_ops *ops = &imx179_ctrl_ops;
	struct v4l2_ctrl_handler *hdl = &imx179->hdl;
	struct v4l2_fwnode_device_properties props;
	u64 pixel_rate = IMX179_PIXEL_RATE(imx179->lanes);
	u32 hblank = IMX179_LINE_LENGTH - mode->width;
	u32 vblank = mode->frame_length - mode->height;
	u32 exposure_max = mode->frame_length - IMX179_EXPOSURE_MARGIN;
	int ret;

	v4l2_ctrl_handler_init(hdl, 13);
	hdl->lock = &imx179->lock;

	imx179->pixel_rate = v4l2_ctrl_new_std(hdl, ops, V4L2_CID_PIXEL_RATE,
					       pixel_rate, pixel_rate, 1,
					       pixel_rate);

	imx179->link_freq = v4l2_ctrl_new_int_menu(hdl, ops, V4L2_CID_LINK_FREQ,
						   ARRAY_SIZE(imx179_link_freqs) - 1,
						   0, imx179_link_freqs);
	if (imx179->link_freq)
		imx179->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	imx179->hblank = v4l2_ctrl_new_std(hdl, ops, V4L2_CID_HBLANK,
					   hblank,
					   IMX179_LINE_LENGTH_MAX - mode->width,
					   1, hblank);

	imx179->vblank = v4l2_ctrl_new_std(hdl, ops, V4L2_CID_VBLANK, vblank,
					   IMX179_FRAME_LENGTH_MAX - mode->height,
					   1, vblank);

	imx179->exposure = v4l2_ctrl_new_std(hdl, ops, V4L2_CID_EXPOSURE,
					     IMX179_EXPOSURE_MIN, exposure_max,
					     1, exposure_max);

	v4l2_ctrl_new_std(hdl, ops, V4L2_CID_ANALOGUE_GAIN,
			  IMX179_ANA_GAIN_MIN, IMX179_ANA_GAIN_MAX, 1,
			  IMX179_ANA_GAIN_DEFAULT);

	v4l2_ctrl_new_std(hdl, ops, V4L2_CID_DIGITAL_GAIN,
			  IMX179_DGTL_GAIN_MIN, IMX179_DGTL_GAIN_MAX, 1,
			  IMX179_DGTL_GAIN_DEFAULT);

	imx179->hflip = v4l2_ctrl_new_std(hdl, ops, V4L2_CID_HFLIP, 0, 1, 1, 0);
	if (imx179->hflip)
		imx179->hflip->flags |= V4L2_CTRL_FLAG_MODIFY_LAYOUT;

	imx179->vflip = v4l2_ctrl_new_std(hdl, ops, V4L2_CID_VFLIP, 0, 1, 1, 0);
	if (imx179->vflip)
		imx179->vflip->flags |= V4L2_CTRL_FLAG_MODIFY_LAYOUT;

	v4l2_ctrl_new_std_menu_items(hdl, ops, V4L2_CID_TEST_PATTERN,
				     ARRAY_SIZE(imx179_test_pattern_menu) - 1,
				     0, 0, imx179_test_pattern_menu);

	ret = v4l2_fwnode_device_parse(imx179->dev, &props);
	if (ret)
		goto err_free;

	v4l2_ctrl_new_fwnode_properties(hdl, ops, &props);

	if (hdl->error) {
		ret = hdl->error;
		goto err_free;
	}

	imx179->sd.ctrl_handler = hdl;

	return 0;

err_free:
	v4l2_ctrl_handler_free(hdl);
	return dev_err_probe(imx179->dev, ret, "failed to add controls\n");
}

/* -----------------------------------------------------------------------------
 * Streaming
 */

static int imx179_write_mode(struct imx179 *imx179)
{
	const struct imx179_mode *mode = imx179->mode;
	const struct v4l2_rect *crop = &mode->crop;
	int ret = 0;

	cci_multi_reg_write(imx179->regmap, imx179_common_regs,
			    ARRAY_SIZE(imx179_common_regs), &ret);

	if (imx179->lanes == 2)
		cci_multi_reg_write(imx179->regmap, imx179_2lane_regs,
				    ARRAY_SIZE(imx179_2lane_regs), &ret);
	else
		cci_multi_reg_write(imx179->regmap, imx179_4lane_regs,
				    ARRAY_SIZE(imx179_4lane_regs), &ret);

	cci_write(imx179->regmap, IMX179_REG_X_ADDR_START, crop->left, &ret);
	cci_write(imx179->regmap, IMX179_REG_Y_ADDR_START, crop->top, &ret);
	cci_write(imx179->regmap, IMX179_REG_X_ADDR_END,
		  crop->left + crop->width - 1, &ret);
	cci_write(imx179->regmap, IMX179_REG_Y_ADDR_END,
		  crop->top + crop->height - 1, &ret);
	cci_write(imx179->regmap, IMX179_REG_X_OUTPUT_SIZE, mode->width, &ret);
	cci_write(imx179->regmap, IMX179_REG_Y_OUTPUT_SIZE, mode->height, &ret);
	cci_write(imx179->regmap, IMX179_REG_BINNING_MODE, mode->binning, &ret);
	cci_write(imx179->regmap, IMX179_REG_SCALING_MODE, mode->scaling_mode,
		  &ret);
	cci_write(imx179->regmap, IMX179_REG_SCALE_M, mode->scale_m, &ret);
	cci_write(imx179->regmap, IMX179_REG_PRESCALE_WIDTH,
		  mode->binning ? mode->width : crop->width, &ret);
	cci_write(imx179->regmap, IMX179_REG_PRESCALE_HEIGHT,
		  mode->binning ? mode->height : crop->height, &ret);

	return ret;
}

static int imx179_start_streaming(struct imx179 *imx179)
{
	int ret;

	ret = pm_runtime_resume_and_get(imx179->dev);
	if (ret)
		return ret;

	ret = cci_write(imx179->regmap, IMX179_REG_MODE_SELECT,
			IMX179_MODE_STANDBY, NULL);
	if (ret)
		goto err_put;

	usleep_range(3000, 3500);

	ret = imx179_write_mode(imx179);
	if (ret) {
		dev_err(imx179->dev, "failed to write the mode: %d\n", ret);
		goto err_put;
	}

	/* exposure, gains, frame length, flips and test pattern */
	ret = __v4l2_ctrl_handler_setup(&imx179->hdl);
	if (ret)
		goto err_put;

	ret = cci_write(imx179->regmap, IMX179_REG_MODE_SELECT,
			IMX179_MODE_STREAMING, NULL);
	if (ret)
		goto err_put;

	usleep_range(3000, 3500);

	/* the Bayer order follows the flips: keep them during streaming */
	__v4l2_ctrl_grab(imx179->hflip, true);
	__v4l2_ctrl_grab(imx179->vflip, true);

	return 0;

err_put:
	pm_runtime_put_autosuspend(imx179->dev);
	return ret;
}

static void imx179_stop_streaming(struct imx179 *imx179)
{
	int ret;

	ret = cci_write(imx179->regmap, IMX179_REG_MODE_SELECT,
			IMX179_MODE_STANDBY, NULL);
	if (ret)
		dev_err(imx179->dev, "failed to stop streaming: %d\n", ret);

	__v4l2_ctrl_grab(imx179->hflip, false);
	__v4l2_ctrl_grab(imx179->vflip, false);

	pm_runtime_put_autosuspend(imx179->dev);
}

static int imx179_s_stream(struct v4l2_subdev *sd, int enable)
{
	struct imx179 *imx179 = to_imx179(sd);
	int ret = 0;

	mutex_lock(&imx179->lock);

	if (imx179->streaming == !!enable)
		goto unlock;

	if (enable) {
		ret = imx179_start_streaming(imx179);
		if (ret)
			goto unlock;
	} else {
		imx179_stop_streaming(imx179);
	}

	imx179->streaming = enable;

unlock:
	mutex_unlock(&imx179->lock);
	return ret;
}

/* -----------------------------------------------------------------------------
 * Pad operations
 *
 * The active format is kept in the driver (not in a subdev active state) so
 * that bridges which pass a NULL state for V4L2_SUBDEV_FORMAT_ACTIVE work.
 */

static const struct imx179_mode *
imx179_find_mode(const struct v4l2_mbus_framefmt *fmt)
{
	return v4l2_find_nearest_size(imx179_modes, ARRAY_SIZE(imx179_modes),
				      width, height, fmt->width, fmt->height);
}

static int imx179_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	struct imx179 *imx179 = to_imx179(sd);

	if (code->index > 0)
		return -EINVAL;

	mutex_lock(&imx179->lock);
	code->code = imx179_mbus_code(imx179);
	mutex_unlock(&imx179->lock);

	return 0;
}

static int imx179_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	struct imx179 *imx179 = to_imx179(sd);
	u32 code;

	if (fse->index >= ARRAY_SIZE(imx179_modes))
		return -EINVAL;

	mutex_lock(&imx179->lock);
	code = imx179_mbus_code(imx179);
	mutex_unlock(&imx179->lock);

	if (fse->code != code)
		return -EINVAL;

	fse->min_width = imx179_modes[fse->index].width;
	fse->max_width = fse->min_width;
	fse->min_height = imx179_modes[fse->index].height;
	fse->max_height = fse->min_height;

	return 0;
}

static int imx179_get_fmt(struct v4l2_subdev *sd,
			  struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *format)
{
	struct imx179 *imx179 = to_imx179(sd);

	mutex_lock(&imx179->lock);

	if (format->which == V4L2_SUBDEV_FORMAT_TRY) {
		format->format = *v4l2_subdev_state_get_format(state,
							       format->pad);
		/* the code follows the current flips */
		format->format.code = imx179_mbus_code(imx179);
	} else {
		format->format = imx179->fmt;
		format->format.code = imx179_mbus_code(imx179);
	}

	mutex_unlock(&imx179->lock);

	return 0;
}

static int imx179_set_fmt(struct v4l2_subdev *sd,
			  struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *format)
{
	struct imx179 *imx179 = to_imx179(sd);
	const struct imx179_mode *mode;
	int ret = 0;

	mutex_lock(&imx179->lock);

	mode = imx179_find_mode(&format->format);
	imx179_fill_fmt(mode, imx179_mbus_code(imx179), &format->format);

	if (format->which == V4L2_SUBDEV_FORMAT_TRY) {
		*v4l2_subdev_state_get_format(state, format->pad) =
			format->format;
		*v4l2_subdev_state_get_crop(state, format->pad) = mode->crop;
		goto unlock;
	}

	if (imx179->streaming) {
		ret = -EBUSY;
		goto unlock;
	}

	imx179->mode = mode;
	imx179->fmt = format->format;
	imx179_update_blank_ranges(imx179);

unlock:
	mutex_unlock(&imx179->lock);
	return ret;
}

static int imx179_get_selection(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *state,
				struct v4l2_subdev_selection *sel)
{
	struct imx179 *imx179 = to_imx179(sd);

	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
		mutex_lock(&imx179->lock);
		if (sel->which == V4L2_SUBDEV_FORMAT_TRY)
			sel->r = *v4l2_subdev_state_get_crop(state, sel->pad);
		else
			sel->r = imx179->mode->crop;
		mutex_unlock(&imx179->lock);
		return 0;

	case V4L2_SEL_TGT_NATIVE_SIZE:
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		sel->r.left = 0;
		sel->r.top = 0;
		sel->r.width = IMX179_PIXEL_ARRAY_WIDTH;
		sel->r.height = IMX179_PIXEL_ARRAY_HEIGHT;
		return 0;
	}

	return -EINVAL;
}

static int imx179_get_frame_interval(struct v4l2_subdev *sd,
				     struct v4l2_subdev_state *state,
				     struct v4l2_subdev_frame_interval *fi)
{
	struct imx179 *imx179 = to_imx179(sd);
	u64 frame_length;

	if (fi->which != V4L2_SUBDEV_FORMAT_ACTIVE)
		return -EINVAL;

	mutex_lock(&imx179->lock);
	frame_length = imx179->mode->height + imx179->vblank->val;
	mutex_unlock(&imx179->lock);

	fi->interval.numerator = 1;
	fi->interval.denominator =
		DIV_ROUND_CLOSEST_ULL(IMX179_PIXEL_RATE(imx179->lanes),
				      IMX179_LINE_LENGTH * frame_length);

	return 0;
}

static int imx179_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	const struct imx179_mode *mode = IMX179_DEFAULT_MODE;

	imx179_fill_fmt(mode, imx179_mbus_codes[0],
			v4l2_subdev_state_get_format(state, 0));
	*v4l2_subdev_state_get_crop(state, 0) = mode->crop;

	return 0;
}

static const struct v4l2_subdev_video_ops imx179_video_ops = {
	.s_stream = imx179_s_stream,
};

static const struct v4l2_subdev_pad_ops imx179_pad_ops = {
	.enum_mbus_code = imx179_enum_mbus_code,
	.enum_frame_size = imx179_enum_frame_size,
	.get_fmt = imx179_get_fmt,
	.set_fmt = imx179_set_fmt,
	.get_selection = imx179_get_selection,
	.get_frame_interval = imx179_get_frame_interval,
};

static const struct v4l2_subdev_core_ops imx179_core_ops = {
	.log_status = v4l2_ctrl_subdev_log_status,
};

static const struct v4l2_subdev_ops imx179_subdev_ops = {
	.core = &imx179_core_ops,
	.video = &imx179_video_ops,
	.pad = &imx179_pad_ops,
};

static const struct v4l2_subdev_internal_ops imx179_internal_ops = {
	.init_state = imx179_init_state,
};

static const struct media_entity_operations imx179_entity_ops = {
	.link_validate = v4l2_subdev_link_validate,
};

/* -----------------------------------------------------------------------------
 * Power management
 */

static void imx179_power_off(struct imx179 *imx179)
{
	gpiod_set_value_cansleep(imx179->reset, 1);
	clk_disable_unprepare(imx179->inck);
	regulator_bulk_disable(IMX179_NUM_SUPPLIES, imx179->supplies);
}

static int imx179_power_on(struct imx179 *imx179)
{
	unsigned int i;
	int ret;

	gpiod_set_value_cansleep(imx179->reset, 1);

	/* 1.2 V, 1.8 V and then 2.7 V, as the vendor sequence */
	for (i = 0; i < IMX179_NUM_SUPPLIES; i++) {
		ret = regulator_enable(imx179->supplies[i].consumer);
		if (ret) {
			dev_err(imx179->dev, "failed to enable %s: %d\n",
				imx179->supplies[i].supply, ret);
			goto err_supplies;
		}
	}

	ret = clk_prepare_enable(imx179->inck);
	if (ret) {
		dev_err(imx179->dev, "failed to enable INCK: %d\n", ret);
		goto err_supplies;
	}

	usleep_range(10, 20);

	/* release XCLR; the vendor waits 300 us before the first access */
	gpiod_set_value_cansleep(imx179->reset, 0);
	usleep_range(1000, 1200);

	return 0;

err_supplies:
	while (i--)
		regulator_disable(imx179->supplies[i].consumer);
	return ret;
}

static int imx179_runtime_suspend(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);

	imx179_power_off(to_imx179(sd));

	return 0;
}

static int imx179_runtime_resume(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);

	return imx179_power_on(to_imx179(sd));
}

static DEFINE_RUNTIME_DEV_PM_OPS(imx179_pm_ops, imx179_runtime_suspend,
				 imx179_runtime_resume, NULL);

/* -----------------------------------------------------------------------------
 * Probe
 */

static int imx179_identify(struct imx179 *imx179)
{
	u64 model = 0, alt = 0;
	int ret = 0;

	cci_read(imx179->regmap, IMX179_REG_MODEL_ID, &model, &ret);
	cci_read(imx179->regmap, IMX179_REG_ID_ALT, &alt, &ret);
	if (ret)
		return dev_err_probe(imx179->dev, ret,
				     "failed to read the chip ID\n");

	/*
	 * The SMIA model ID register should read 0x0179. Older drivers for
	 * this module report 0x8179 or 0x2179, read from 0x0002: accept the
	 * model number in either register until a datasheet confirms one.
	 */
	if ((model & IMX179_MODEL_ID_MASK) != IMX179_MODEL_ID &&
	    (alt & IMX179_MODEL_ID_MASK) != IMX179_MODEL_ID)
		return dev_err_probe(imx179->dev, -ENODEV,
				     "unknown chip ID 0x%04llx/0x%04llx\n",
				     model, alt);

	dev_dbg(imx179->dev, "IMX179 ID 0x%04llx/0x%04llx\n", model, alt);

	return 0;
}

static int imx179_parse_endpoint(struct imx179 *imx179)
{
	struct v4l2_fwnode_endpoint ep = {
		.bus_type = V4L2_MBUS_CSI2_DPHY,
	};
	struct fwnode_handle *endpoint;
	unsigned long freq_bitmap;
	int ret;

	endpoint = fwnode_graph_get_next_endpoint(dev_fwnode(imx179->dev),
						  NULL);
	if (!endpoint)
		return dev_err_probe(imx179->dev, -EINVAL,
				     "missing endpoint\n");

	ret = v4l2_fwnode_endpoint_alloc_parse(endpoint, &ep);
	fwnode_handle_put(endpoint);
	if (ret)
		return dev_err_probe(imx179->dev, ret,
				     "failed to parse the endpoint\n");

	imx179->lanes = ep.bus.mipi_csi2.num_data_lanes;
	if (imx179->lanes != 2 && imx179->lanes != 4) {
		ret = dev_err_probe(imx179->dev, -EINVAL,
				    "%u data lanes not supported\n",
				    imx179->lanes);
		goto out;
	}

	ret = v4l2_link_freq_to_bitmap(imx179->dev, ep.link_frequencies,
				       ep.nr_of_link_frequencies,
				       imx179_link_freqs,
				       ARRAY_SIZE(imx179_link_freqs),
				       &freq_bitmap);

out:
	v4l2_fwnode_endpoint_free(&ep);
	return ret;
}

static int imx179_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct imx179 *imx179;
	unsigned long rate;
	unsigned int i;
	int ret;

	imx179 = devm_kzalloc(dev, sizeof(*imx179), GFP_KERNEL);
	if (!imx179)
		return -ENOMEM;

	imx179->dev = dev;

	ret = imx179_parse_endpoint(imx179);
	if (ret)
		return ret;

	imx179->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(imx179->regmap))
		return PTR_ERR(imx179->regmap);

	imx179->inck = devm_v4l2_sensor_clk_get(dev, NULL);
	if (IS_ERR(imx179->inck))
		return dev_err_probe(dev, PTR_ERR(imx179->inck),
				     "failed to get INCK\n");

	rate = clk_get_rate(imx179->inck);
	if (rate != IMX179_INCK_FREQ)
		return dev_err_probe(dev, -EINVAL,
				     "INCK %lu Hz not supported (24 MHz only)\n",
				     rate);

	for (i = 0; i < IMX179_NUM_SUPPLIES; i++)
		imx179->supplies[i].supply = imx179_supply_names[i];

	ret = devm_regulator_bulk_get(dev, IMX179_NUM_SUPPLIES,
				      imx179->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get supplies\n");

	imx179->reset = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(imx179->reset))
		return dev_err_probe(dev, PTR_ERR(imx179->reset),
				     "failed to get the reset GPIO\n");

	mutex_init(&imx179->lock);

	v4l2_i2c_subdev_init(&imx179->sd, client, &imx179_subdev_ops);
	imx179->sd.internal_ops = &imx179_internal_ops;
	imx179->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	imx179->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	imx179->sd.entity.ops = &imx179_entity_ops;

	imx179->mode = IMX179_DEFAULT_MODE;
	imx179_fill_fmt(imx179->mode, imx179_mbus_codes[0], &imx179->fmt);

	ret = imx179_power_on(imx179);
	if (ret)
		goto err_mutex;

	ret = imx179_identify(imx179);
	if (ret)
		goto err_power_off;

	ret = imx179_init_controls(imx179);
	if (ret)
		goto err_power_off;

	imx179->pad.flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&imx179->sd.entity, 1, &imx179->pad);
	if (ret)
		goto err_ctrls;

	pm_runtime_set_active(dev);
	pm_runtime_get_noresume(dev);
	pm_runtime_enable(dev);
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);

	ret = v4l2_async_register_subdev_sensor(&imx179->sd);
	if (ret) {
		dev_err_probe(dev, ret, "failed to register the subdev\n");
		goto err_pm;
	}

	pm_runtime_put_autosuspend(dev);

	return 0;

err_pm:
	pm_runtime_disable(dev);
	pm_runtime_set_suspended(dev);
	pm_runtime_put_noidle(dev);
	media_entity_cleanup(&imx179->sd.entity);
err_ctrls:
	v4l2_ctrl_handler_free(&imx179->hdl);
err_power_off:
	imx179_power_off(imx179);
err_mutex:
	mutex_destroy(&imx179->lock);
	return ret;
}

static void imx179_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct imx179 *imx179 = to_imx179(sd);

	v4l2_async_unregister_subdev(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&imx179->hdl);

	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		imx179_power_off(imx179);
	pm_runtime_set_suspended(&client->dev);

	mutex_destroy(&imx179->lock);
}

static const struct of_device_id imx179_of_match[] = {
	{ .compatible = "sony,imx179" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, imx179_of_match);

static struct i2c_driver imx179_i2c_driver = {
	.driver = {
		.name = "imx179",
		.of_match_table = imx179_of_match,
		.pm = pm_ptr(&imx179_pm_ops),
	},
	.probe = imx179_probe,
	.remove = imx179_remove,
};
module_i2c_driver(imx179_i2c_driver);

MODULE_DESCRIPTION("Sony IMX179 image sensor driver");
MODULE_LICENSE("GPL");
