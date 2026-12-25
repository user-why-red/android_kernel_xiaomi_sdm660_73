// SPDX-License-Identifier: GPL-2.0
/*
 * Samsung S5K5E8 image sensor driver
 *
 * Copyright (c) 2026, Santhosh <santhosh.user.why.red@gmail.com>
 *
 * Register settings from the vendor camera stack of the Xiaomi Redmi Note 5
 * Pro (whyred).
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <linux/units.h>
#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>

#define S5K5E8_MCLK_FREQ_24MHZ		(24 * HZ_PER_MHZ)
#define S5K5E8_DATA_LANES		2

/* The pixel rate is the same in all modes */
#define S5K5E8_PIXEL_RATE		(168 * HZ_PER_MHZ)

/* Register map is similar to MIPI CCS compliant camera sensors */
#define S5K5E8_REG_CHIP_ID		CCI_REG16(0x0000)
#define S5K5E8_CHIP_ID			0x5e80

#define S5K5E8_REG_MODE_SELECT		CCI_REG8(0x0100)
#define S5K5E8_MODE_STANDBY		0x00
#define S5K5E8_MODE_STREAMING		0x01

#define S5K5E8_REG_ORIENTATION		CCI_REG8(0x0101)
#define S5K5E8_HFLIP			BIT(0)
#define S5K5E8_VFLIP			BIT(1)

#define S5K5E8_REG_EXPOSURE		CCI_REG16(0x0202)
#define S5K5E8_EXPOSURE_MIN		1
#define S5K5E8_EXPOSURE_STEP		1
#define S5K5E8_EXPOSURE_MARGIN		6

/* Analogue gain is code / 32, from 1x to 16x */
#define S5K5E8_REG_ANALOG_GAIN		CCI_REG16(0x0204)
#define S5K5E8_ANALOG_GAIN_MIN		32
#define S5K5E8_ANALOG_GAIN_MAX		512
#define S5K5E8_ANALOG_GAIN_STEP		1
#define S5K5E8_ANALOG_GAIN_DEFAULT	32

#define S5K5E8_REG_FRAME_LENGTH		CCI_REG16(0x0340)
#define S5K5E8_FRAME_LENGTH_MAX		0xffff

#define S5K5E8_REG_TEST_PATTERN		CCI_REG16(0x0600)

#define S5K5E8_NATIVE_WIDTH		2608
#define S5K5E8_NATIVE_HEIGHT		1960
#define S5K5E8_ACTIVE_LEFT		8
#define S5K5E8_ACTIVE_TOP		8
#define S5K5E8_ACTIVE_WIDTH		2592
#define S5K5E8_ACTIVE_HEIGHT		1944

#define to_s5k5e8(_sd)			container_of(_sd, struct s5k5e8, sd)

enum {
	S5K5E8_LINK_FREQ_418MHZ,
};

static const s64 s5k5e8_link_freq_menu[] = {
	[S5K5E8_LINK_FREQ_418MHZ] = 418 * HZ_PER_MHZ,
};

/* Bayer order by flip, indexed by (vflip << 1) | hflip */
static const u32 s5k5e8_mbus_formats[] = {
	MEDIA_BUS_FMT_SGRBG10_1X10,	MEDIA_BUS_FMT_SRGGB10_1X10,
	MEDIA_BUS_FMT_SBGGR10_1X10,	MEDIA_BUS_FMT_SGBRG10_1X10,
};

static const char * const s5k5e8_test_pattern_menu[] = {
	"Disabled",
	"Solid colour",
	"Colour bars",
	"Fade to grey colour bars",
	"PN9",
};

/* In power up order */
static const char * const s5k5e8_supply_names[] = {
	"vdda",		/* Analogue power */
	"vddd",		/* Digital core power */
	"vddio",	/* Digital I/O power */
};

#define S5K5E8_NUM_SUPPLIES		ARRAY_SIZE(s5k5e8_supply_names)

struct s5k5e8_mode {
	u32 width;
	u32 height;
	u32 hts;			/* Line length in pixels */
	u32 vts;			/* Default frame length in lines */
	struct v4l2_rect crop;		/* Analogue crop in the pixel array */
	unsigned int link_freq_index;
	const struct cci_reg_sequence *regs;
	unsigned int num_regs;
};

struct s5k5e8 {
	struct device *dev;
	struct regmap *regmap;
	struct clk *mclk;
	struct gpio_desc *reset_gpio;
	struct regulator_bulk_data supplies[S5K5E8_NUM_SUPPLIES];

	struct v4l2_subdev sd;
	struct media_pad pad;

	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *hflip;
	struct v4l2_ctrl *vflip;

	/* Link frequencies from the firmware, as s5k5e8_link_freq_menu bits */
	unsigned long link_freq_bitmap;

	const struct s5k5e8_mode *mode;
};

static const struct cci_reg_sequence s5k5e8_init_regs[] = {
	{ CCI_REG8(0x3906), 0x7e },
	{ CCI_REG8(0x3c01), 0x0f },
	{ CCI_REG8(0x3c14), 0x00 },
	{ CCI_REG8(0x3235), 0x08 },
	{ CCI_REG8(0x3063), 0x2e },
	{ CCI_REG8(0x307a), 0x10 },
	{ CCI_REG8(0x307b), 0x0e },
	{ CCI_REG8(0x3079), 0x20 },
	{ CCI_REG8(0x3070), 0x05 },
	{ CCI_REG8(0x3067), 0x06 },
	{ CCI_REG8(0x3071), 0x62 },
	{ CCI_REG8(0x3203), 0x43 },
	{ CCI_REG8(0x3205), 0x43 },
	{ CCI_REG8(0x320b), 0x42 },
	{ CCI_REG8(0x3007), 0x00 },
	{ CCI_REG8(0x3008), 0x14 },
	{ CCI_REG8(0x3020), 0x58 },
	{ CCI_REG8(0x300d), 0x34 },
	{ CCI_REG8(0x300e), 0x17 },
	{ CCI_REG8(0x3021), 0x02 },
	{ CCI_REG8(0x3010), 0x59 },
	{ CCI_REG8(0x3002), 0x01 },
	{ CCI_REG8(0x3005), 0x01 },
	{ CCI_REG8(0x3008), 0x04 },
	{ CCI_REG8(0x300f), 0x70 },
	{ CCI_REG8(0x3010), 0x69 },
	{ CCI_REG8(0x3017), 0x10 },
	{ CCI_REG8(0x3019), 0x19 },
	{ CCI_REG8(0x300c), 0x62 },
	{ CCI_REG8(0x3064), 0x10 },
	{ CCI_REG8(0x3c08), 0x0e },
	{ CCI_REG8(0x3c09), 0x10 },
	{ CCI_REG8(0x3c31), 0x0d },
	{ CCI_REG8(0x3c32), 0xac },
	{ CCI_REG8(0x3929), 0x07 },
};

static const struct cci_reg_sequence s5k5e8_2592x1944_regs[] = {
	{ CCI_REG8(0x0136), 0x18 },
	{ CCI_REG8(0x0137), 0x00 },
	{ CCI_REG8(0x0305), 0x06 },
	{ CCI_REG8(0x0306), 0x18 },
	{ CCI_REG8(0x0307), 0xa8 },
	{ CCI_REG8(0x0308), 0x34 },
	{ CCI_REG8(0x0309), 0x42 },
	{ CCI_REG8(0x3c1f), 0x00 },
	{ CCI_REG8(0x3c17), 0x00 },
	{ CCI_REG8(0x3c0b), 0x04 },
	{ CCI_REG8(0x3c1c), 0x47 },
	{ CCI_REG8(0x3c1d), 0x15 },
	{ CCI_REG8(0x3c14), 0x04 },
	{ CCI_REG8(0x3c16), 0x00 },
	{ CCI_REG8(0x0820), 0x03 },
	{ CCI_REG8(0x0821), 0x44 },
	{ CCI_REG8(0x0114), 0x01 },
	{ CCI_REG8(0x0344), 0x00 },
	{ CCI_REG8(0x0345), 0x08 },
	{ CCI_REG8(0x0346), 0x00 },
	{ CCI_REG8(0x0347), 0x08 },
	{ CCI_REG8(0x0348), 0x0a },
	{ CCI_REG8(0x0349), 0x27 },
	{ CCI_REG8(0x034a), 0x07 },
	{ CCI_REG8(0x034b), 0x9f },
	{ CCI_REG8(0x034c), 0x0a },
	{ CCI_REG8(0x034d), 0x20 },
	{ CCI_REG8(0x034e), 0x07 },
	{ CCI_REG8(0x034f), 0x98 },
	{ CCI_REG8(0x0900), 0x00 },
	{ CCI_REG8(0x0901), 0x00 },
	{ CCI_REG8(0x0381), 0x01 },
	{ CCI_REG8(0x0383), 0x01 },
	{ CCI_REG8(0x0385), 0x01 },
	{ CCI_REG8(0x0387), 0x01 },
	{ CCI_REG8(0x0342), 0x0b },
	{ CCI_REG8(0x0343), 0x28 },
	{ CCI_REG8(0x0200), 0x00 },
	{ CCI_REG8(0x0201), 0x00 },
	{ CCI_REG8(0x3303), 0x02 },
	{ CCI_REG8(0x3400), 0x00 },
	{ CCI_REG8(0x323b), 0x02 },
	{ CCI_REG8(0x3301), 0x00 },
	{ CCI_REG8(0x3321), 0x04 },
	{ CCI_REG8(0x3306), 0x00 },
	{ CCI_REG8(0x3307), 0x08 },
	{ CCI_REG8(0x3308), 0x0a },
	{ CCI_REG8(0x3309), 0x27 },
	{ CCI_REG8(0x330a), 0x01 },
	{ CCI_REG8(0x330b), 0x01 },
	{ CCI_REG8(0x330e), 0x00 },
	{ CCI_REG8(0x330f), 0x08 },
	{ CCI_REG8(0x3310), 0x07 },
	{ CCI_REG8(0x3311), 0x9f },
	{ CCI_REG8(0x3312), 0x01 },
	{ CCI_REG8(0x3313), 0x01 },
};

static const struct cci_reg_sequence s5k5e8_1296x972_regs[] = {
	{ CCI_REG8(0x0136), 0x18 },
	{ CCI_REG8(0x0137), 0x00 },
	{ CCI_REG8(0x0305), 0x06 },
	{ CCI_REG8(0x0306), 0x18 },
	{ CCI_REG8(0x0307), 0xa8 },
	{ CCI_REG8(0x0308), 0x34 },
	{ CCI_REG8(0x0309), 0x42 },
	{ CCI_REG8(0x3c1f), 0x00 },
	{ CCI_REG8(0x3c17), 0x00 },
	{ CCI_REG8(0x3c0b), 0x04 },
	{ CCI_REG8(0x3c1c), 0x47 },
	{ CCI_REG8(0x3c1d), 0x15 },
	{ CCI_REG8(0x3c14), 0x04 },
	{ CCI_REG8(0x3c16), 0x00 },
	{ CCI_REG8(0x0820), 0x03 },
	{ CCI_REG8(0x0821), 0x44 },
	{ CCI_REG8(0x0114), 0x01 },
	{ CCI_REG8(0x0344), 0x00 },
	{ CCI_REG8(0x0345), 0x08 },
	{ CCI_REG8(0x0346), 0x00 },
	{ CCI_REG8(0x0347), 0x08 },
	{ CCI_REG8(0x0348), 0x0a },
	{ CCI_REG8(0x0349), 0x27 },
	{ CCI_REG8(0x034a), 0x07 },
	{ CCI_REG8(0x034b), 0x9f },
	{ CCI_REG8(0x034c), 0x05 },
	{ CCI_REG8(0x034d), 0x10 },
	{ CCI_REG8(0x034e), 0x03 },
	{ CCI_REG8(0x034f), 0xcc },
	{ CCI_REG8(0x0900), 0x01 },
	{ CCI_REG8(0x0901), 0x22 },
	{ CCI_REG8(0x0381), 0x01 },
	{ CCI_REG8(0x0383), 0x01 },
	{ CCI_REG8(0x0385), 0x01 },
	{ CCI_REG8(0x0387), 0x03 },
	{ CCI_REG8(0x0342), 0x14 },
	{ CCI_REG8(0x0343), 0x50 },
	{ CCI_REG8(0x0200), 0x00 },
	{ CCI_REG8(0x0201), 0x00 },
	{ CCI_REG8(0x3303), 0x02 },
	{ CCI_REG8(0x3400), 0x00 },
	{ CCI_REG8(0x323b), 0x02 },
	{ CCI_REG8(0x3301), 0x00 },
	{ CCI_REG8(0x3321), 0x04 },
	{ CCI_REG8(0x3306), 0x00 },
	{ CCI_REG8(0x3307), 0x08 },
	{ CCI_REG8(0x3308), 0x0a },
	{ CCI_REG8(0x3309), 0x27 },
	{ CCI_REG8(0x330a), 0x01 },
	{ CCI_REG8(0x330b), 0x01 },
	{ CCI_REG8(0x330e), 0x00 },
	{ CCI_REG8(0x330f), 0x08 },
	{ CCI_REG8(0x3310), 0x07 },
	{ CCI_REG8(0x3311), 0x9f },
	{ CCI_REG8(0x3312), 0x03 },
	{ CCI_REG8(0x3313), 0x01 },
};

static const struct s5k5e8_mode s5k5e8_modes[] = {
	{
		.width = 2592,
		.height = 1944,
		.hts = 2856,
		.vts = 1968,
		.crop = { 8, 8, 2592, 1944 },
		.link_freq_index = S5K5E8_LINK_FREQ_418MHZ,
		.regs = s5k5e8_2592x1944_regs,
		.num_regs = ARRAY_SIZE(s5k5e8_2592x1944_regs),
	},
	{
		/* 2x2 binned */
		.width = 1296,
		.height = 972,
		.hts = 5200,
		.vts = 1062,
		.crop = { 8, 8, 2592, 1944 },
		.link_freq_index = S5K5E8_LINK_FREQ_418MHZ,
		.regs = s5k5e8_1296x972_regs,
		.num_regs = ARRAY_SIZE(s5k5e8_1296x972_regs),
	},
};

/*
 * Written to start streaming, with the image orientation register and
 * the mode select register in between.
 */
static const struct cci_reg_sequence s5k5e8_stream_on_regs[] = {
	{ CCI_REG8(0x323b), 0x00 },
	{ CCI_REG8(0x3301), 0x00 },
	{ CCI_REG8(0x3321), 0x04 },
};

static const struct cci_reg_sequence s5k5e8_mode_select_regs[] = {
	{ CCI_REG8(0x3c16), 0x00 },
	{ CCI_REG8(0x3c0d), 0x04 },
	{ S5K5E8_REG_MODE_SELECT, S5K5E8_MODE_STREAMING },
};

static bool s5k5e8_mode_usable(struct s5k5e8 *s5k5e8,
			       const struct s5k5e8_mode *mode)
{
	return s5k5e8->link_freq_bitmap & BIT(mode->link_freq_index);
}

static const struct s5k5e8_mode *s5k5e8_find_mode(struct s5k5e8 *s5k5e8,
						  u32 width, u32 height)
{
	const struct s5k5e8_mode *best = NULL;
	unsigned int i, err, best_err = UINT_MAX;

	for (i = 0; i < ARRAY_SIZE(s5k5e8_modes); i++) {
		const struct s5k5e8_mode *mode = &s5k5e8_modes[i];

		if (!s5k5e8_mode_usable(s5k5e8, mode))
			continue;

		err = abs((s32)mode->width - (s32)width) +
		      abs((s32)mode->height - (s32)height);
		if (err < best_err) {
			best = mode;
			best_err = err;
		}
	}

	return best;
}

static u32 s5k5e8_get_format_code(struct s5k5e8 *s5k5e8)
{
	unsigned int i;

	i = (s5k5e8->vflip->val ? 2 : 0) | (s5k5e8->hflip->val ? 1 : 0);

	return s5k5e8_mbus_formats[i];
}

static int s5k5e8_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct s5k5e8 *s5k5e8 = container_of(ctrl->handler, struct s5k5e8,
					     ctrl_handler);
	const struct s5k5e8_mode *mode = s5k5e8->mode;
	struct v4l2_subdev_state *state;
	struct v4l2_mbus_framefmt *fmt;
	s64 exposure_max;
	int ret;

	switch (ctrl->id) {
	case V4L2_CID_VBLANK:
		/* Keep the exposure inside the new frame length */
		exposure_max = mode->height + ctrl->val - S5K5E8_EXPOSURE_MARGIN;
		__v4l2_ctrl_modify_range(s5k5e8->exposure,
					 s5k5e8->exposure->minimum,
					 exposure_max,
					 s5k5e8->exposure->step,
					 s5k5e8->exposure->default_value);
		break;
	case V4L2_CID_HFLIP:
	case V4L2_CID_VFLIP:
		/* The flips are written when streaming starts */
		state = v4l2_subdev_get_locked_active_state(&s5k5e8->sd);
		fmt = v4l2_subdev_state_get_format(state, 0);
		fmt->code = s5k5e8_get_format_code(s5k5e8);
		return 0;
	}

	/* Controls are written when the sensor is powered up for streaming */
	if (!pm_runtime_get_if_active(s5k5e8->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		ret = cci_write(s5k5e8->regmap, S5K5E8_REG_EXPOSURE,
				ctrl->val, NULL);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = cci_write(s5k5e8->regmap, S5K5E8_REG_ANALOG_GAIN,
				ctrl->val, NULL);
		break;
	case V4L2_CID_VBLANK:
		ret = cci_write(s5k5e8->regmap, S5K5E8_REG_FRAME_LENGTH,
				mode->height + ctrl->val, NULL);
		break;
	case V4L2_CID_TEST_PATTERN:
		ret = cci_write(s5k5e8->regmap, S5K5E8_REG_TEST_PATTERN,
				ctrl->val, NULL);
		break;
	default:
		ret = 0;
		break;
	}

	pm_runtime_put_autosuspend(s5k5e8->dev);

	return ret;
}

static const struct v4l2_ctrl_ops s5k5e8_ctrl_ops = {
	.s_ctrl = s5k5e8_set_ctrl,
};

static int s5k5e8_init_controls(struct s5k5e8 *s5k5e8)
{
	struct v4l2_ctrl_handler *hdl = &s5k5e8->ctrl_handler;
	const struct s5k5e8_mode *mode = s5k5e8->mode;
	struct v4l2_fwnode_device_properties props;
	s64 hblank, vblank, exposure_max;
	int ret;

	v4l2_ctrl_handler_init(hdl, 12);

	s5k5e8->link_freq = v4l2_ctrl_new_int_menu(hdl, &s5k5e8_ctrl_ops,
						   V4L2_CID_LINK_FREQ,
						   ARRAY_SIZE(s5k5e8_link_freq_menu) - 1,
						   mode->link_freq_index,
						   s5k5e8_link_freq_menu);
	if (s5k5e8->link_freq)
		s5k5e8->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	v4l2_ctrl_new_std(hdl, &s5k5e8_ctrl_ops, V4L2_CID_PIXEL_RATE,
			  S5K5E8_PIXEL_RATE, S5K5E8_PIXEL_RATE, 1,
			  S5K5E8_PIXEL_RATE);

	hblank = mode->hts - mode->width;
	s5k5e8->hblank = v4l2_ctrl_new_std(hdl, &s5k5e8_ctrl_ops,
					   V4L2_CID_HBLANK, hblank, hblank, 1,
					   hblank);
	if (s5k5e8->hblank)
		s5k5e8->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	vblank = mode->vts - mode->height;
	s5k5e8->vblank = v4l2_ctrl_new_std(hdl, &s5k5e8_ctrl_ops,
					   V4L2_CID_VBLANK, vblank,
					   S5K5E8_FRAME_LENGTH_MAX - mode->height,
					   1, vblank);

	exposure_max = mode->vts - S5K5E8_EXPOSURE_MARGIN;
	s5k5e8->exposure = v4l2_ctrl_new_std(hdl, &s5k5e8_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					     S5K5E8_EXPOSURE_MIN, exposure_max,
					     S5K5E8_EXPOSURE_STEP,
					     exposure_max);

	v4l2_ctrl_new_std(hdl, &s5k5e8_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  S5K5E8_ANALOG_GAIN_MIN, S5K5E8_ANALOG_GAIN_MAX,
			  S5K5E8_ANALOG_GAIN_STEP, S5K5E8_ANALOG_GAIN_DEFAULT);

	v4l2_ctrl_new_std_menu_items(hdl, &s5k5e8_ctrl_ops,
				     V4L2_CID_TEST_PATTERN,
				     ARRAY_SIZE(s5k5e8_test_pattern_menu) - 1,
				     0, 0, s5k5e8_test_pattern_menu);

	s5k5e8->hflip = v4l2_ctrl_new_std(hdl, &s5k5e8_ctrl_ops,
					  V4L2_CID_HFLIP, 0, 1, 1, 0);
	if (s5k5e8->hflip)
		s5k5e8->hflip->flags |= V4L2_CTRL_FLAG_MODIFY_LAYOUT;

	s5k5e8->vflip = v4l2_ctrl_new_std(hdl, &s5k5e8_ctrl_ops,
					  V4L2_CID_VFLIP, 0, 1, 1, 0);
	if (s5k5e8->vflip)
		s5k5e8->vflip->flags |= V4L2_CTRL_FLAG_MODIFY_LAYOUT;

	ret = v4l2_fwnode_device_parse(s5k5e8->dev, &props);
	if (ret)
		goto error_free_hdl;

	ret = v4l2_ctrl_new_fwnode_properties(hdl, &s5k5e8_ctrl_ops, &props);
	if (ret)
		goto error_free_hdl;

	if (hdl->error) {
		ret = hdl->error;
		goto error_free_hdl;
	}

	s5k5e8->sd.ctrl_handler = hdl;

	return 0;

error_free_hdl:
	v4l2_ctrl_handler_free(hdl);

	return ret;
}

static int s5k5e8_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct s5k5e8 *s5k5e8 = to_s5k5e8(sd);
	const struct s5k5e8_mode *mode = s5k5e8->mode;
	int ret;

	ret = pm_runtime_resume_and_get(s5k5e8->dev);
	if (ret)
		return ret;

	ret = cci_multi_reg_write(s5k5e8->regmap, s5k5e8_init_regs,
				  ARRAY_SIZE(s5k5e8_init_regs), NULL);
	cci_multi_reg_write(s5k5e8->regmap, mode->regs, mode->num_regs, &ret);
	if (ret)
		goto error;

	ret = __v4l2_ctrl_handler_setup(s5k5e8->sd.ctrl_handler);
	if (ret)
		goto error;

	cci_multi_reg_write(s5k5e8->regmap, s5k5e8_stream_on_regs,
			    ARRAY_SIZE(s5k5e8_stream_on_regs), &ret);
	cci_write(s5k5e8->regmap, S5K5E8_REG_ORIENTATION,
		  (s5k5e8->hflip->val ? S5K5E8_HFLIP : 0) |
		  (s5k5e8->vflip->val ? S5K5E8_VFLIP : 0), &ret);
	cci_multi_reg_write(s5k5e8->regmap, s5k5e8_mode_select_regs,
			    ARRAY_SIZE(s5k5e8_mode_select_regs), &ret);
	if (ret)
		goto error;

	usleep_range(1000, 2000);

	ret = cci_write(s5k5e8->regmap, CCI_REG8(0x3c0d), 0x00, NULL);
	if (ret)
		goto error;

	/* The Bayer order must not change while streaming */
	__v4l2_ctrl_grab(s5k5e8->hflip, true);
	__v4l2_ctrl_grab(s5k5e8->vflip, true);

	return 0;

error:
	dev_err(s5k5e8->dev, "failed to start streaming: %d\n", ret);
	pm_runtime_put_autosuspend(s5k5e8->dev);

	return ret;
}

static int s5k5e8_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct s5k5e8 *s5k5e8 = to_s5k5e8(sd);
	int ret;

	ret = cci_write(s5k5e8->regmap, S5K5E8_REG_MODE_SELECT,
			S5K5E8_MODE_STANDBY, NULL);
	if (ret)
		dev_err(s5k5e8->dev, "failed to stop streaming: %d\n", ret);

	__v4l2_ctrl_grab(s5k5e8->hflip, false);
	__v4l2_ctrl_grab(s5k5e8->vflip, false);

	pm_runtime_put_autosuspend(s5k5e8->dev);

	/* On an error the core would take the stream as still enabled */
	return 0;
}

static void s5k5e8_update_pad_format(struct s5k5e8 *s5k5e8,
				     const struct s5k5e8_mode *mode,
				     struct v4l2_mbus_framefmt *fmt)
{
	fmt->code = s5k5e8_get_format_code(s5k5e8);
	fmt->width = mode->width;
	fmt->height = mode->height;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_MAP_YCBCR_ENC_DEFAULT(fmt->colorspace);
	fmt->quantization = V4L2_MAP_QUANTIZATION_DEFAULT(true,
							  fmt->colorspace,
							  fmt->ycbcr_enc);
	fmt->xfer_func = V4L2_MAP_XFER_FUNC_DEFAULT(fmt->colorspace);
}

static int s5k5e8_set_pad_format(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_format *fmt)
{
	struct s5k5e8 *s5k5e8 = to_s5k5e8(sd);
	const struct s5k5e8_mode *mode;
	s64 hblank, vblank, exposure_max;
	int ret;

	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE &&
	    v4l2_subdev_is_streaming(sd))
		return -EBUSY;

	mode = s5k5e8_find_mode(s5k5e8, fmt->format.width,
				fmt->format.height);

	s5k5e8_update_pad_format(s5k5e8, mode, &fmt->format);
	*v4l2_subdev_state_get_format(state, 0) = fmt->format;
	*v4l2_subdev_state_get_crop(state, 0) = mode->crop;

	if (fmt->which == V4L2_SUBDEV_FORMAT_TRY || s5k5e8->mode == mode)
		return 0;

	s5k5e8->mode = mode;

	ret = __v4l2_ctrl_s_ctrl(s5k5e8->link_freq, mode->link_freq_index);
	if (ret)
		return ret;

	hblank = mode->hts - mode->width;
	ret = __v4l2_ctrl_modify_range(s5k5e8->hblank, hblank, hblank, 1,
				       hblank);
	if (ret)
		return ret;

	vblank = mode->vts - mode->height;
	ret = __v4l2_ctrl_modify_range(s5k5e8->vblank, vblank,
				       S5K5E8_FRAME_LENGTH_MAX - mode->height,
				       1, vblank);
	if (ret)
		return ret;

	ret = __v4l2_ctrl_s_ctrl(s5k5e8->vblank, vblank);
	if (ret)
		return ret;

	exposure_max = mode->vts - S5K5E8_EXPOSURE_MARGIN;
	return __v4l2_ctrl_modify_range(s5k5e8->exposure, S5K5E8_EXPOSURE_MIN,
					exposure_max, S5K5E8_EXPOSURE_STEP,
					exposure_max);
}

static int s5k5e8_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	struct s5k5e8 *s5k5e8 = to_s5k5e8(sd);

	/* One code at a time, which one depends on the flip controls */
	if (code->index > 0)
		return -EINVAL;

	code->code = s5k5e8_get_format_code(s5k5e8);

	return 0;
}

static int s5k5e8_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	struct s5k5e8 *s5k5e8 = to_s5k5e8(sd);
	unsigned int i, n = 0;

	if (fse->code != s5k5e8_get_format_code(s5k5e8))
		return -EINVAL;

	for (i = 0; i < ARRAY_SIZE(s5k5e8_modes); i++) {
		const struct s5k5e8_mode *mode = &s5k5e8_modes[i];

		if (!s5k5e8_mode_usable(s5k5e8, mode))
			continue;

		if (n++ == fse->index) {
			fse->min_width = mode->width;
			fse->max_width = mode->width;
			fse->min_height = mode->height;
			fse->max_height = mode->height;
			return 0;
		}
	}

	return -EINVAL;
}

static int s5k5e8_get_selection(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *state,
				struct v4l2_subdev_selection *sel)
{
	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
		sel->r = *v4l2_subdev_state_get_crop(state, 0);
		return 0;
	case V4L2_SEL_TGT_NATIVE_SIZE:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		sel->r.left = 0;
		sel->r.top = 0;
		sel->r.width = S5K5E8_NATIVE_WIDTH;
		sel->r.height = S5K5E8_NATIVE_HEIGHT;
		return 0;
	case V4L2_SEL_TGT_CROP_DEFAULT:
		sel->r.left = S5K5E8_ACTIVE_LEFT;
		sel->r.top = S5K5E8_ACTIVE_TOP;
		sel->r.width = S5K5E8_ACTIVE_WIDTH;
		sel->r.height = S5K5E8_ACTIVE_HEIGHT;
		return 0;
	default:
		return -EINVAL;
	}
}

static int s5k5e8_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	struct s5k5e8 *s5k5e8 = to_s5k5e8(sd);
	struct v4l2_subdev_format fmt = {
		.which = V4L2_SUBDEV_FORMAT_TRY,
		.pad = 0,
		.format = {
			.width = s5k5e8->mode->width,
			.height = s5k5e8->mode->height,
		},
	};

	return s5k5e8_set_pad_format(sd, state, &fmt);
}

static const struct v4l2_subdev_video_ops s5k5e8_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops s5k5e8_pad_ops = {
	.set_fmt = s5k5e8_set_pad_format,
	.get_fmt = v4l2_subdev_get_fmt,
	.get_selection = s5k5e8_get_selection,
	.enum_mbus_code = s5k5e8_enum_mbus_code,
	.enum_frame_size = s5k5e8_enum_frame_size,
	.enable_streams = s5k5e8_enable_streams,
	.disable_streams = s5k5e8_disable_streams,
};

static const struct v4l2_subdev_ops s5k5e8_subdev_ops = {
	.video = &s5k5e8_video_ops,
	.pad = &s5k5e8_pad_ops,
};

static const struct v4l2_subdev_internal_ops s5k5e8_internal_ops = {
	.init_state = s5k5e8_init_state,
};

static const struct media_entity_operations s5k5e8_entity_ops = {
	.link_validate = v4l2_subdev_link_validate,
};

static int s5k5e8_identify_sensor(struct s5k5e8 *s5k5e8)
{
	u64 val;
	int ret;

	ret = cci_read(s5k5e8->regmap, S5K5E8_REG_CHIP_ID, &val, NULL);
	if (ret)
		return dev_err_probe(s5k5e8->dev, ret,
				     "failed to read chip id\n");

	if (val != S5K5E8_CHIP_ID)
		return dev_err_probe(s5k5e8->dev, -ENODEV,
				     "chip id mismatch: %x!=%llx\n",
				     S5K5E8_CHIP_ID, val);

	return 0;
}

static int s5k5e8_check_hwcfg(struct s5k5e8 *s5k5e8)
{
	struct fwnode_handle *fwnode = dev_fwnode(s5k5e8->dev), *ep;
	struct v4l2_fwnode_endpoint bus_cfg = {
		.bus_type = V4L2_MBUS_CSI2_DPHY,
	};
	int ret;

	ep = fwnode_graph_get_next_endpoint(fwnode, NULL);
	if (!ep)
		return dev_err_probe(s5k5e8->dev, -EINVAL, "no endpoint\n");

	ret = v4l2_fwnode_endpoint_alloc_parse(ep, &bus_cfg);
	fwnode_handle_put(ep);
	if (ret)
		return dev_err_probe(s5k5e8->dev, ret,
				     "failed to parse endpoint\n");

	if (bus_cfg.bus.mipi_csi2.num_data_lanes != S5K5E8_DATA_LANES) {
		ret = dev_err_probe(s5k5e8->dev, -EINVAL,
				    "%u data lanes, only %u supported\n",
				    bus_cfg.bus.mipi_csi2.num_data_lanes,
				    S5K5E8_DATA_LANES);
		goto out_free;
	}

	ret = v4l2_link_freq_to_bitmap(s5k5e8->dev, bus_cfg.link_frequencies,
				       bus_cfg.nr_of_link_frequencies,
				       s5k5e8_link_freq_menu,
				       ARRAY_SIZE(s5k5e8_link_freq_menu),
				       &s5k5e8->link_freq_bitmap);

out_free:
	v4l2_fwnode_endpoint_free(&bus_cfg);

	return ret;
}

static int s5k5e8_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct s5k5e8 *s5k5e8 = to_s5k5e8(sd);
	unsigned int i;
	int ret;

	for (i = 0; i < S5K5E8_NUM_SUPPLIES; i++) {
		ret = regulator_enable(s5k5e8->supplies[i].consumer);
		if (ret)
			goto error_regulators;
		usleep_range(1000, 2000);
	}

	ret = clk_prepare_enable(s5k5e8->mclk);
	if (ret)
		goto error_regulators;

	gpiod_set_value_cansleep(s5k5e8->reset_gpio, 0);
	usleep_range(10000, 11000);

	return 0;

error_regulators:
	while (i--)
		regulator_disable(s5k5e8->supplies[i].consumer);

	return ret;
}

static int s5k5e8_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct s5k5e8 *s5k5e8 = to_s5k5e8(sd);
	unsigned int i;

	gpiod_set_value_cansleep(s5k5e8->reset_gpio, 1);
	clk_disable_unprepare(s5k5e8->mclk);

	for (i = S5K5E8_NUM_SUPPLIES; i--; )
		regulator_disable(s5k5e8->supplies[i].consumer);

	return 0;
}

static int s5k5e8_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct s5k5e8 *s5k5e8;
	unsigned long freq;
	unsigned int i;
	int ret;

	s5k5e8 = devm_kzalloc(dev, sizeof(*s5k5e8), GFP_KERNEL);
	if (!s5k5e8)
		return -ENOMEM;

	s5k5e8->dev = dev;
	v4l2_i2c_subdev_init(&s5k5e8->sd, client, &s5k5e8_subdev_ops);

	s5k5e8->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(s5k5e8->regmap))
		return dev_err_probe(dev, PTR_ERR(s5k5e8->regmap),
				     "failed to init CCI\n");

	s5k5e8->mclk = devm_v4l2_sensor_clk_get(dev, NULL);
	if (IS_ERR(s5k5e8->mclk))
		return dev_err_probe(dev, PTR_ERR(s5k5e8->mclk),
				     "failed to get MCLK\n");

	freq = clk_get_rate(s5k5e8->mclk);
	if (freq != S5K5E8_MCLK_FREQ_24MHZ)
		return dev_err_probe(dev, -EINVAL,
				     "MCLK %lu Hz not supported\n", freq);

	ret = s5k5e8_check_hwcfg(s5k5e8);
	if (ret)
		return ret;

	s5k5e8->reset_gpio = devm_gpiod_get_optional(dev, "reset",
						     GPIOD_OUT_HIGH);
	if (IS_ERR(s5k5e8->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(s5k5e8->reset_gpio),
				     "failed to get reset GPIO\n");

	for (i = 0; i < S5K5E8_NUM_SUPPLIES; i++)
		s5k5e8->supplies[i].supply = s5k5e8_supply_names[i];

	ret = devm_regulator_bulk_get(dev, S5K5E8_NUM_SUPPLIES,
				      s5k5e8->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get supplies\n");

	ret = s5k5e8_power_on(dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to power on\n");

	ret = s5k5e8_identify_sensor(s5k5e8);
	if (ret)
		goto error_power_off;

	s5k5e8->mode = s5k5e8_find_mode(s5k5e8, S5K5E8_ACTIVE_WIDTH,
					S5K5E8_ACTIVE_HEIGHT);

	ret = s5k5e8_init_controls(s5k5e8);
	if (ret) {
		dev_err_probe(dev, ret, "failed to init controls\n");
		goto error_power_off;
	}

	s5k5e8->sd.state_lock = s5k5e8->ctrl_handler.lock;
	s5k5e8->sd.internal_ops = &s5k5e8_internal_ops;
	s5k5e8->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	s5k5e8->sd.entity.ops = &s5k5e8_entity_ops;
	s5k5e8->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	s5k5e8->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&s5k5e8->sd.entity, 1, &s5k5e8->pad);
	if (ret) {
		dev_err_probe(dev, ret, "failed to init media pads\n");
		goto error_free_ctrls;
	}

	ret = v4l2_subdev_init_finalize(&s5k5e8->sd);
	if (ret) {
		dev_err_probe(dev, ret, "failed to init subdev\n");
		goto error_media_cleanup;
	}

	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);

	ret = v4l2_async_register_subdev_sensor(&s5k5e8->sd);
	if (ret) {
		dev_err_probe(dev, ret, "failed to register subdev\n");
		goto error_subdev_cleanup;
	}

	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_idle(dev);

	return 0;

error_subdev_cleanup:
	v4l2_subdev_cleanup(&s5k5e8->sd);
	pm_runtime_disable(dev);
	pm_runtime_set_suspended(dev);
error_media_cleanup:
	media_entity_cleanup(&s5k5e8->sd.entity);
error_free_ctrls:
	v4l2_ctrl_handler_free(&s5k5e8->ctrl_handler);
error_power_off:
	s5k5e8_power_off(dev);

	return ret;
}

static void s5k5e8_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct s5k5e8 *s5k5e8 = to_s5k5e8(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&s5k5e8->ctrl_handler);

	pm_runtime_disable(s5k5e8->dev);
	if (!pm_runtime_status_suspended(s5k5e8->dev)) {
		s5k5e8_power_off(s5k5e8->dev);
		pm_runtime_set_suspended(s5k5e8->dev);
	}
}

static DEFINE_RUNTIME_DEV_PM_OPS(s5k5e8_pm_ops, s5k5e8_power_off,
				 s5k5e8_power_on, NULL);

static const struct of_device_id s5k5e8_of_match[] = {
	{ .compatible = "samsung,s5k5e8" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, s5k5e8_of_match);

static struct i2c_driver s5k5e8_i2c_driver = {
	.driver = {
		.name = "s5k5e8",
		.pm = pm_ptr(&s5k5e8_pm_ops),
		.of_match_table = s5k5e8_of_match,
	},
	.probe = s5k5e8_probe,
	.remove = s5k5e8_remove,
};
module_i2c_driver(s5k5e8_i2c_driver);

MODULE_AUTHOR("Santhosh <santhosh.user.why.red@gmail.com>");
MODULE_DESCRIPTION("Samsung S5K5E8 image sensor driver");
MODULE_LICENSE("GPL");
