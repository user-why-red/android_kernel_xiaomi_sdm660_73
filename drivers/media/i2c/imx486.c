// SPDX-License-Identifier: GPL-2.0
/*
 * Sony IMX486 image sensor driver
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

#define IMX486_MCLK_FREQ_24MHZ		(24 * HZ_PER_MHZ)
#define IMX486_DATA_LANES		4

/* The pixel rate is the same in all modes */
#define IMX486_PIXEL_RATE		(392 * HZ_PER_MHZ)

/* Register map is similar to MIPI CCS compliant camera sensors */
#define IMX486_REG_CHIP_ID		CCI_REG16(0x0016)
#define IMX486_CHIP_ID			0x0486

#define IMX486_REG_MODE_SELECT		CCI_REG8(0x0100)
#define IMX486_MODE_STANDBY		0x00
#define IMX486_MODE_STREAMING		0x01

#define IMX486_REG_ORIENTATION		CCI_REG8(0x0101)
#define IMX486_HFLIP			BIT(0)
#define IMX486_VFLIP			BIT(1)

#define IMX486_REG_EXPOSURE		CCI_REG16(0x0202)
#define IMX486_EXPOSURE_MIN		1
#define IMX486_EXPOSURE_STEP		1
#define IMX486_EXPOSURE_MARGIN		10

/* Analogue gain is 512 / (512 - code), from 1x to 16x */
#define IMX486_REG_ANALOG_GAIN		CCI_REG16(0x0204)
#define IMX486_ANALOG_GAIN_MIN		0
#define IMX486_ANALOG_GAIN_MAX		480
#define IMX486_ANALOG_GAIN_STEP		1
#define IMX486_ANALOG_GAIN_DEFAULT	0

#define IMX486_REG_FRAME_LENGTH		CCI_REG16(0x0340)
#define IMX486_FRAME_LENGTH_MAX		0xffff

#define IMX486_REG_TEST_PATTERN		CCI_REG16(0x0600)

#define IMX486_NATIVE_WIDTH		4032
#define IMX486_NATIVE_HEIGHT		3016

#define to_imx486(_sd)			container_of(_sd, struct imx486, sd)

enum {
	IMX486_LINK_FREQ_498MHZ,
	IMX486_LINK_FREQ_450MHZ,
	IMX486_LINK_FREQ_420MHZ,
	IMX486_LINK_FREQ_288MHZ,
};

static const s64 imx486_link_freq_menu[] = {
	[IMX486_LINK_FREQ_498MHZ] = 498 * HZ_PER_MHZ,
	[IMX486_LINK_FREQ_450MHZ] = 450 * HZ_PER_MHZ,
	[IMX486_LINK_FREQ_420MHZ] = 420 * HZ_PER_MHZ,
	[IMX486_LINK_FREQ_288MHZ] = 288 * HZ_PER_MHZ,
};

/* Bayer order by flip, indexed by (vflip << 1) | hflip */
static const u32 imx486_mbus_formats[] = {
	MEDIA_BUS_FMT_SRGGB10_1X10,	MEDIA_BUS_FMT_SGRBG10_1X10,
	MEDIA_BUS_FMT_SGBRG10_1X10,	MEDIA_BUS_FMT_SBGGR10_1X10,
};

static const char * const imx486_test_pattern_menu[] = {
	"Disabled",
	"Solid colour",
	"Colour bars",
	"Fade to grey colour bars",
	"PN9",
};

/* In power up order */
static const char * const imx486_supply_names[] = {
	"vif",		/* Interface power */
	"vana",		/* Analogue power */
	"vdig",		/* Digital core power */
};

#define IMX486_NUM_SUPPLIES		ARRAY_SIZE(imx486_supply_names)

struct imx486_mode {
	u32 width;
	u32 height;
	u32 hts;			/* Line length in pixels */
	u32 vts;			/* Default frame length in lines */
	struct v4l2_rect crop;		/* Analogue crop in the pixel array */
	unsigned int link_freq_index;
	const struct cci_reg_sequence *regs;
	unsigned int num_regs;
};

struct imx486 {
	struct device *dev;
	struct regmap *regmap;
	struct clk *mclk;
	struct gpio_desc *reset_gpio;
	struct regulator_bulk_data supplies[IMX486_NUM_SUPPLIES];

	struct v4l2_subdev sd;
	struct media_pad pad;

	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *hflip;
	struct v4l2_ctrl *vflip;

	/* Link frequencies from the firmware, as imx486_link_freq_menu bits */
	unsigned long link_freq_bitmap;

	const struct imx486_mode *mode;
};

static const struct cci_reg_sequence imx486_init_regs[] = {
	{ CCI_REG8(0x0136), 0x18 },
	{ CCI_REG8(0x0137), 0x00 },
	{ CCI_REG8(0x3040), 0x02 },
	{ CCI_REG8(0x3041), 0x04 },
	{ CCI_REG8(0x4340), 0x01 },
	{ CCI_REG8(0x4341), 0x02 },
	{ CCI_REG8(0x4342), 0x04 },
	{ CCI_REG8(0x4344), 0x00 },
	{ CCI_REG8(0x4345), 0x2c },
	{ CCI_REG8(0x4346), 0x00 },
	{ CCI_REG8(0x4347), 0x26 },
	{ CCI_REG8(0x434c), 0x00 },
	{ CCI_REG8(0x434d), 0x31 },
	{ CCI_REG8(0x434e), 0x00 },
	{ CCI_REG8(0x434f), 0x2c },
	{ CCI_REG8(0x4350), 0x00 },
	{ CCI_REG8(0x4351), 0x0a },
	{ CCI_REG8(0x4354), 0x00 },
	{ CCI_REG8(0x4355), 0x2a },
	{ CCI_REG8(0x4356), 0x00 },
	{ CCI_REG8(0x4357), 0x1f },
	{ CCI_REG8(0x435c), 0x00 },
	{ CCI_REG8(0x435d), 0x2f },
	{ CCI_REG8(0x435e), 0x00 },
	{ CCI_REG8(0x435f), 0x2a },
	{ CCI_REG8(0x4360), 0x00 },
	{ CCI_REG8(0x4361), 0x0a },
	{ CCI_REG8(0x4600), 0x2a },
	{ CCI_REG8(0x4601), 0x30 },
	{ CCI_REG8(0x4920), 0x0a },
	{ CCI_REG8(0x4926), 0x01 },
	{ CCI_REG8(0x4929), 0x01 },
	{ CCI_REG8(0x4938), 0x01 },
	{ CCI_REG8(0x4959), 0x15 },
	{ CCI_REG8(0x4a38), 0x0a },
	{ CCI_REG8(0x4a39), 0x05 },
	{ CCI_REG8(0x4a3c), 0x0f },
	{ CCI_REG8(0x4a3d), 0x05 },
	{ CCI_REG8(0x4a3e), 0x05 },
	{ CCI_REG8(0x4a40), 0x0f },
	{ CCI_REG8(0x4a4a), 0x01 },
	{ CCI_REG8(0x4a4b), 0x01 },
	{ CCI_REG8(0x4a4c), 0x01 },
	{ CCI_REG8(0x4a4d), 0x01 },
	{ CCI_REG8(0x4a4e), 0x01 },
	{ CCI_REG8(0x4a4f), 0x01 },
	{ CCI_REG8(0x4a50), 0x01 },
	{ CCI_REG8(0x4a51), 0x01 },
	{ CCI_REG8(0x4a76), 0x16 },
	{ CCI_REG8(0x4a77), 0x16 },
	{ CCI_REG8(0x4a78), 0x16 },
	{ CCI_REG8(0x4a79), 0x16 },
	{ CCI_REG8(0x4a7a), 0x16 },
	{ CCI_REG8(0x4a7b), 0x16 },
	{ CCI_REG8(0x4a7c), 0x16 },
	{ CCI_REG8(0x4a7d), 0x16 },
	{ CCI_REG8(0x555e), 0x01 },
	{ CCI_REG8(0x5563), 0x01 },
	{ CCI_REG8(0x70da), 0x02 },
};

static const struct cci_reg_sequence imx486_4032x3016_regs[] = {
	{ CCI_REG8(0x0112), 0x0a },
	{ CCI_REG8(0x0113), 0x0a },
	{ CCI_REG8(0x0114), 0x03 },
	{ CCI_REG8(0x0342), 0x10 },
	{ CCI_REG8(0x0343), 0x60 },
	{ CCI_REG8(0x0344), 0x00 },
	{ CCI_REG8(0x0345), 0x00 },
	{ CCI_REG8(0x0346), 0x00 },
	{ CCI_REG8(0x0347), 0x00 },
	{ CCI_REG8(0x0348), 0x0f },
	{ CCI_REG8(0x0349), 0xbf },
	{ CCI_REG8(0x034a), 0x0b },
	{ CCI_REG8(0x034b), 0xc7 },
	{ CCI_REG8(0x0220), 0x00 },
	{ CCI_REG8(0x0222), 0x01 },
	{ CCI_REG8(0x0900), 0x00 },
	{ CCI_REG8(0x0901), 0x11 },
	{ CCI_REG8(0x0902), 0x00 },
	{ CCI_REG8(0x3130), 0x01 },
	{ CCI_REG8(0x034c), 0x0f },
	{ CCI_REG8(0x034d), 0xc0 },
	{ CCI_REG8(0x034e), 0x0b },
	{ CCI_REG8(0x034f), 0xc8 },
	{ CCI_REG8(0x0301), 0x06 },
	{ CCI_REG8(0x0303), 0x02 },
	{ CCI_REG8(0x0305), 0x02 },
	{ CCI_REG8(0x0306), 0x00 },
	{ CCI_REG8(0x0307), 0x62 },
	{ CCI_REG8(0x030b), 0x01 },
	{ CCI_REG8(0x030d), 0x02 },
	{ CCI_REG8(0x030e), 0x00 },
	{ CCI_REG8(0x030f), 0x53 },
	{ CCI_REG8(0x0310), 0x01 },
	{ CCI_REG8(0x0700), 0x00 },
	{ CCI_REG8(0x0701), 0x48 },
	{ CCI_REG8(0x0820), 0x0f },
	{ CCI_REG8(0x0821), 0x90 },
	{ CCI_REG8(0x3100), 0x04 },
	{ CCI_REG8(0x7036), 0x00 },
	{ CCI_REG8(0x704e), 0x00 },
	{ CCI_REG8(0x0224), 0x01 },
	{ CCI_REG8(0x0225), 0xf4 },
	{ CCI_REG8(0x020e), 0x01 },
	{ CCI_REG8(0x020f), 0x00 },
	{ CCI_REG8(0x0216), 0x00 },
	{ CCI_REG8(0x0217), 0x00 },
	{ CCI_REG8(0x0226), 0x01 },
	{ CCI_REG8(0x0227), 0x00 },
};

static const struct cci_reg_sequence imx486_4032x2272_regs[] = {
	{ CCI_REG8(0x0112), 0x0a },
	{ CCI_REG8(0x0113), 0x0a },
	{ CCI_REG8(0x0114), 0x03 },
	{ CCI_REG8(0x0342), 0x13 },
	{ CCI_REG8(0x0343), 0x90 },
	{ CCI_REG8(0x0344), 0x00 },
	{ CCI_REG8(0x0345), 0x00 },
	{ CCI_REG8(0x0346), 0x01 },
	{ CCI_REG8(0x0347), 0x74 },
	{ CCI_REG8(0x0348), 0x0f },
	{ CCI_REG8(0x0349), 0xbf },
	{ CCI_REG8(0x034a), 0x0a },
	{ CCI_REG8(0x034b), 0x53 },
	{ CCI_REG8(0x0220), 0x00 },
	{ CCI_REG8(0x0222), 0x01 },
	{ CCI_REG8(0x0900), 0x00 },
	{ CCI_REG8(0x0901), 0x11 },
	{ CCI_REG8(0x0902), 0x00 },
	{ CCI_REG8(0x3130), 0x01 },
	{ CCI_REG8(0x034c), 0x0f },
	{ CCI_REG8(0x034d), 0xc0 },
	{ CCI_REG8(0x034e), 0x08 },
	{ CCI_REG8(0x034f), 0xe0 },
	{ CCI_REG8(0x0301), 0x06 },
	{ CCI_REG8(0x0303), 0x02 },
	{ CCI_REG8(0x0305), 0x02 },
	{ CCI_REG8(0x0306), 0x00 },
	{ CCI_REG8(0x0307), 0x62 },
	{ CCI_REG8(0x030b), 0x01 },
	{ CCI_REG8(0x030d), 0x02 },
	{ CCI_REG8(0x030e), 0x00 },
	{ CCI_REG8(0x030f), 0x46 },
	{ CCI_REG8(0x0310), 0x01 },
	{ CCI_REG8(0x0700), 0x00 },
	{ CCI_REG8(0x0701), 0x00 },
	{ CCI_REG8(0x0820), 0x0d },
	{ CCI_REG8(0x0821), 0x20 },
	{ CCI_REG8(0x3100), 0x04 },
	{ CCI_REG8(0x7036), 0x00 },
	{ CCI_REG8(0x704e), 0x02 },
	{ CCI_REG8(0x0224), 0x01 },
	{ CCI_REG8(0x0225), 0xf4 },
	{ CCI_REG8(0x020e), 0x01 },
	{ CCI_REG8(0x020f), 0x00 },
	{ CCI_REG8(0x0216), 0x00 },
	{ CCI_REG8(0x0217), 0x00 },
	{ CCI_REG8(0x0226), 0x01 },
	{ CCI_REG8(0x0227), 0x00 },
};

static const struct cci_reg_sequence imx486_2016x1508_regs[] = {
	{ CCI_REG8(0x0112), 0x0a },
	{ CCI_REG8(0x0113), 0x0a },
	{ CCI_REG8(0x0114), 0x03 },
	{ CCI_REG8(0x0342), 0x0f },
	{ CCI_REG8(0x0343), 0xd0 },
	{ CCI_REG8(0x0344), 0x00 },
	{ CCI_REG8(0x0345), 0x00 },
	{ CCI_REG8(0x0346), 0x00 },
	{ CCI_REG8(0x0347), 0x00 },
	{ CCI_REG8(0x0348), 0x0f },
	{ CCI_REG8(0x0349), 0xbf },
	{ CCI_REG8(0x034a), 0x0b },
	{ CCI_REG8(0x034b), 0xc7 },
	{ CCI_REG8(0x0220), 0x00 },
	{ CCI_REG8(0x0222), 0x01 },
	{ CCI_REG8(0x0900), 0x01 },
	{ CCI_REG8(0x0901), 0x22 },
	{ CCI_REG8(0x0902), 0x00 },
	{ CCI_REG8(0x3130), 0x01 },
	{ CCI_REG8(0x034c), 0x07 },
	{ CCI_REG8(0x034d), 0xe0 },
	{ CCI_REG8(0x034e), 0x05 },
	{ CCI_REG8(0x034f), 0xe4 },
	{ CCI_REG8(0x0301), 0x06 },
	{ CCI_REG8(0x0303), 0x02 },
	{ CCI_REG8(0x0305), 0x02 },
	{ CCI_REG8(0x0306), 0x00 },
	{ CCI_REG8(0x0307), 0x62 },
	{ CCI_REG8(0x030b), 0x01 },
	{ CCI_REG8(0x030d), 0x02 },
	{ CCI_REG8(0x030e), 0x00 },
	{ CCI_REG8(0x030f), 0x30 },
	{ CCI_REG8(0x0310), 0x01 },
	{ CCI_REG8(0x0700), 0x00 },
	{ CCI_REG8(0x0701), 0x00 },
	{ CCI_REG8(0x0820), 0x09 },
	{ CCI_REG8(0x0821), 0x00 },
	{ CCI_REG8(0x3100), 0x04 },
	{ CCI_REG8(0x7036), 0x00 },
	{ CCI_REG8(0x704e), 0x02 },
	{ CCI_REG8(0x0224), 0x01 },
	{ CCI_REG8(0x0225), 0xf4 },
	{ CCI_REG8(0x020e), 0x01 },
	{ CCI_REG8(0x020f), 0x00 },
	{ CCI_REG8(0x0216), 0x00 },
	{ CCI_REG8(0x0217), 0x00 },
	{ CCI_REG8(0x0226), 0x01 },
	{ CCI_REG8(0x0227), 0x00 },
};

static const struct cci_reg_sequence imx486_2016x1136_regs[] = {
	{ CCI_REG8(0x0112), 0x0a },
	{ CCI_REG8(0x0113), 0x0a },
	{ CCI_REG8(0x0114), 0x03 },
	{ CCI_REG8(0x0342), 0x09 },
	{ CCI_REG8(0x0343), 0x90 },
	{ CCI_REG8(0x0344), 0x00 },
	{ CCI_REG8(0x0345), 0x00 },
	{ CCI_REG8(0x0346), 0x01 },
	{ CCI_REG8(0x0347), 0x70 },
	{ CCI_REG8(0x0348), 0x0f },
	{ CCI_REG8(0x0349), 0xbf },
	{ CCI_REG8(0x034a), 0x0a },
	{ CCI_REG8(0x034b), 0x4f },
	{ CCI_REG8(0x0220), 0x00 },
	{ CCI_REG8(0x0222), 0x01 },
	{ CCI_REG8(0x0900), 0x01 },
	{ CCI_REG8(0x0901), 0x22 },
	{ CCI_REG8(0x0902), 0x00 },
	{ CCI_REG8(0x3130), 0x01 },
	{ CCI_REG8(0x034c), 0x07 },
	{ CCI_REG8(0x034d), 0xe0 },
	{ CCI_REG8(0x034e), 0x04 },
	{ CCI_REG8(0x034f), 0x70 },
	{ CCI_REG8(0x0301), 0x06 },
	{ CCI_REG8(0x0303), 0x02 },
	{ CCI_REG8(0x0305), 0x02 },
	{ CCI_REG8(0x0306), 0x00 },
	{ CCI_REG8(0x0307), 0x62 },
	{ CCI_REG8(0x030b), 0x01 },
	{ CCI_REG8(0x030d), 0x02 },
	{ CCI_REG8(0x030e), 0x00 },
	{ CCI_REG8(0x030f), 0x4b },
	{ CCI_REG8(0x0310), 0x01 },
	{ CCI_REG8(0x0700), 0x00 },
	{ CCI_REG8(0x0701), 0x00 },
	{ CCI_REG8(0x0820), 0x0e },
	{ CCI_REG8(0x0821), 0x10 },
	{ CCI_REG8(0x3100), 0x04 },
	{ CCI_REG8(0x7036), 0x00 },
	{ CCI_REG8(0x704e), 0x00 },
	{ CCI_REG8(0x0224), 0x01 },
	{ CCI_REG8(0x0225), 0xf4 },
	{ CCI_REG8(0x020e), 0x01 },
	{ CCI_REG8(0x020f), 0x00 },
	{ CCI_REG8(0x0216), 0x00 },
	{ CCI_REG8(0x0217), 0x00 },
	{ CCI_REG8(0x0226), 0x01 },
	{ CCI_REG8(0x0227), 0x00 },
};

static const struct imx486_mode imx486_modes[] = {
	{
		.width = 4032,
		.height = 3016,
		.hts = 4192,
		.vts = 3116,
		.crop = { 0, 0, 4032, 3016 },
		.link_freq_index = IMX486_LINK_FREQ_498MHZ,
		.regs = imx486_4032x3016_regs,
		.num_regs = ARRAY_SIZE(imx486_4032x3016_regs),
	},
	{
		.width = 4032,
		.height = 2272,
		.hts = 5008,
		.vts = 2608,
		.crop = { 0, 372, 4032, 2272 },
		.link_freq_index = IMX486_LINK_FREQ_420MHZ,
		.regs = imx486_4032x2272_regs,
		.num_regs = ARRAY_SIZE(imx486_4032x2272_regs),
	},
	{
		/* 2x2 binned */
		.width = 2016,
		.height = 1508,
		.hts = 4048,
		.vts = 1614,
		.crop = { 0, 0, 4032, 3016 },
		.link_freq_index = IMX486_LINK_FREQ_288MHZ,
		.regs = imx486_2016x1508_regs,
		.num_regs = ARRAY_SIZE(imx486_2016x1508_regs),
	},
	{
		/* 2x2 binned */
		.width = 2016,
		.height = 1136,
		.hts = 2448,
		.vts = 1334,
		.crop = { 0, 368, 4032, 2272 },
		.link_freq_index = IMX486_LINK_FREQ_450MHZ,
		.regs = imx486_2016x1136_regs,
		.num_regs = ARRAY_SIZE(imx486_2016x1136_regs),
	},
};

static bool imx486_mode_usable(struct imx486 *imx486,
			       const struct imx486_mode *mode)
{
	return imx486->link_freq_bitmap & BIT(mode->link_freq_index);
}

static const struct imx486_mode *imx486_find_mode(struct imx486 *imx486,
						  u32 width, u32 height)
{
	const struct imx486_mode *best = NULL;
	unsigned int i, err, best_err = UINT_MAX;

	for (i = 0; i < ARRAY_SIZE(imx486_modes); i++) {
		const struct imx486_mode *mode = &imx486_modes[i];

		if (!imx486_mode_usable(imx486, mode))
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

static u32 imx486_get_format_code(struct imx486 *imx486)
{
	unsigned int i;

	i = (imx486->vflip->val ? 2 : 0) | (imx486->hflip->val ? 1 : 0);

	return imx486_mbus_formats[i];
}

static int imx486_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct imx486 *imx486 = container_of(ctrl->handler, struct imx486,
					     ctrl_handler);
	const struct imx486_mode *mode = imx486->mode;
	struct v4l2_subdev_state *state;
	struct v4l2_mbus_framefmt *fmt;
	s64 exposure_max;
	int ret;

	switch (ctrl->id) {
	case V4L2_CID_VBLANK:
		/* Keep the exposure inside the new frame length */
		exposure_max = mode->height + ctrl->val - IMX486_EXPOSURE_MARGIN;
		__v4l2_ctrl_modify_range(imx486->exposure,
					 imx486->exposure->minimum,
					 exposure_max,
					 imx486->exposure->step,
					 imx486->exposure->default_value);
		break;
	case V4L2_CID_HFLIP:
	case V4L2_CID_VFLIP:
		/* The flips are written when streaming starts */
		state = v4l2_subdev_get_locked_active_state(&imx486->sd);
		fmt = v4l2_subdev_state_get_format(state, 0);
		fmt->code = imx486_get_format_code(imx486);
		return 0;
	}

	/* Controls are written when the sensor is powered up for streaming */
	if (!pm_runtime_get_if_active(imx486->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		ret = cci_write(imx486->regmap, IMX486_REG_EXPOSURE,
				ctrl->val, NULL);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = cci_write(imx486->regmap, IMX486_REG_ANALOG_GAIN,
				ctrl->val, NULL);
		break;
	case V4L2_CID_VBLANK:
		ret = cci_write(imx486->regmap, IMX486_REG_FRAME_LENGTH,
				mode->height + ctrl->val, NULL);
		break;
	case V4L2_CID_TEST_PATTERN:
		ret = cci_write(imx486->regmap, IMX486_REG_TEST_PATTERN,
				ctrl->val, NULL);
		break;
	default:
		ret = 0;
		break;
	}

	pm_runtime_put_autosuspend(imx486->dev);

	return ret;
}

static const struct v4l2_ctrl_ops imx486_ctrl_ops = {
	.s_ctrl = imx486_set_ctrl,
};

static int imx486_init_controls(struct imx486 *imx486)
{
	struct v4l2_ctrl_handler *hdl = &imx486->ctrl_handler;
	const struct imx486_mode *mode = imx486->mode;
	struct v4l2_fwnode_device_properties props;
	s64 hblank, vblank, exposure_max;
	int ret;

	v4l2_ctrl_handler_init(hdl, 12);

	imx486->link_freq = v4l2_ctrl_new_int_menu(hdl, &imx486_ctrl_ops,
						   V4L2_CID_LINK_FREQ,
						   ARRAY_SIZE(imx486_link_freq_menu) - 1,
						   mode->link_freq_index,
						   imx486_link_freq_menu);
	if (imx486->link_freq)
		imx486->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	v4l2_ctrl_new_std(hdl, &imx486_ctrl_ops, V4L2_CID_PIXEL_RATE,
			  IMX486_PIXEL_RATE, IMX486_PIXEL_RATE, 1,
			  IMX486_PIXEL_RATE);

	hblank = mode->hts - mode->width;
	imx486->hblank = v4l2_ctrl_new_std(hdl, &imx486_ctrl_ops,
					   V4L2_CID_HBLANK, hblank, hblank, 1,
					   hblank);
	if (imx486->hblank)
		imx486->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	vblank = mode->vts - mode->height;
	imx486->vblank = v4l2_ctrl_new_std(hdl, &imx486_ctrl_ops,
					   V4L2_CID_VBLANK, vblank,
					   IMX486_FRAME_LENGTH_MAX - mode->height,
					   1, vblank);

	exposure_max = mode->vts - IMX486_EXPOSURE_MARGIN;
	imx486->exposure = v4l2_ctrl_new_std(hdl, &imx486_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					     IMX486_EXPOSURE_MIN, exposure_max,
					     IMX486_EXPOSURE_STEP,
					     exposure_max);

	v4l2_ctrl_new_std(hdl, &imx486_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  IMX486_ANALOG_GAIN_MIN, IMX486_ANALOG_GAIN_MAX,
			  IMX486_ANALOG_GAIN_STEP, IMX486_ANALOG_GAIN_DEFAULT);

	v4l2_ctrl_new_std_menu_items(hdl, &imx486_ctrl_ops,
				     V4L2_CID_TEST_PATTERN,
				     ARRAY_SIZE(imx486_test_pattern_menu) - 1,
				     0, 0, imx486_test_pattern_menu);

	imx486->hflip = v4l2_ctrl_new_std(hdl, &imx486_ctrl_ops,
					  V4L2_CID_HFLIP, 0, 1, 1, 0);
	if (imx486->hflip)
		imx486->hflip->flags |= V4L2_CTRL_FLAG_MODIFY_LAYOUT;

	imx486->vflip = v4l2_ctrl_new_std(hdl, &imx486_ctrl_ops,
					  V4L2_CID_VFLIP, 0, 1, 1, 0);
	if (imx486->vflip)
		imx486->vflip->flags |= V4L2_CTRL_FLAG_MODIFY_LAYOUT;

	ret = v4l2_fwnode_device_parse(imx486->dev, &props);
	if (ret)
		goto error_free_hdl;

	ret = v4l2_ctrl_new_fwnode_properties(hdl, &imx486_ctrl_ops, &props);
	if (ret)
		goto error_free_hdl;

	if (hdl->error) {
		ret = hdl->error;
		goto error_free_hdl;
	}

	imx486->sd.ctrl_handler = hdl;

	return 0;

error_free_hdl:
	v4l2_ctrl_handler_free(hdl);

	return ret;
}

static int imx486_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct imx486 *imx486 = to_imx486(sd);
	const struct imx486_mode *mode = imx486->mode;
	int ret;

	ret = pm_runtime_resume_and_get(imx486->dev);
	if (ret)
		return ret;

	ret = cci_multi_reg_write(imx486->regmap, imx486_init_regs,
				  ARRAY_SIZE(imx486_init_regs), NULL);
	cci_multi_reg_write(imx486->regmap, mode->regs, mode->num_regs, &ret);
	cci_write(imx486->regmap, IMX486_REG_ORIENTATION,
		  (imx486->hflip->val ? IMX486_HFLIP : 0) |
		  (imx486->vflip->val ? IMX486_VFLIP : 0), &ret);
	if (ret)
		goto error;

	ret = __v4l2_ctrl_handler_setup(imx486->sd.ctrl_handler);
	if (ret)
		goto error;

	ret = cci_write(imx486->regmap, IMX486_REG_MODE_SELECT,
			IMX486_MODE_STREAMING, NULL);
	if (ret)
		goto error;

	/* The Bayer order must not change while streaming */
	__v4l2_ctrl_grab(imx486->hflip, true);
	__v4l2_ctrl_grab(imx486->vflip, true);

	return 0;

error:
	dev_err(imx486->dev, "failed to start streaming: %d\n", ret);
	pm_runtime_put_autosuspend(imx486->dev);

	return ret;
}

static int imx486_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct imx486 *imx486 = to_imx486(sd);
	int ret;

	ret = cci_write(imx486->regmap, IMX486_REG_MODE_SELECT,
			IMX486_MODE_STANDBY, NULL);
	if (ret)
		dev_err(imx486->dev, "failed to stop streaming: %d\n", ret);

	__v4l2_ctrl_grab(imx486->hflip, false);
	__v4l2_ctrl_grab(imx486->vflip, false);

	pm_runtime_put_autosuspend(imx486->dev);

	/* On an error the core would take the stream as still enabled */
	return 0;
}

static void imx486_update_pad_format(struct imx486 *imx486,
				     const struct imx486_mode *mode,
				     struct v4l2_mbus_framefmt *fmt)
{
	fmt->code = imx486_get_format_code(imx486);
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

static int imx486_set_pad_format(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_format *fmt)
{
	struct imx486 *imx486 = to_imx486(sd);
	const struct imx486_mode *mode;
	s64 hblank, vblank, exposure_max;
	int ret;

	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE &&
	    v4l2_subdev_is_streaming(sd))
		return -EBUSY;

	mode = imx486_find_mode(imx486, fmt->format.width,
				fmt->format.height);

	imx486_update_pad_format(imx486, mode, &fmt->format);
	*v4l2_subdev_state_get_format(state, 0) = fmt->format;
	*v4l2_subdev_state_get_crop(state, 0) = mode->crop;

	if (fmt->which == V4L2_SUBDEV_FORMAT_TRY || imx486->mode == mode)
		return 0;

	imx486->mode = mode;

	ret = __v4l2_ctrl_s_ctrl(imx486->link_freq, mode->link_freq_index);
	if (ret)
		return ret;

	hblank = mode->hts - mode->width;
	ret = __v4l2_ctrl_modify_range(imx486->hblank, hblank, hblank, 1,
				       hblank);
	if (ret)
		return ret;

	vblank = mode->vts - mode->height;
	ret = __v4l2_ctrl_modify_range(imx486->vblank, vblank,
				       IMX486_FRAME_LENGTH_MAX - mode->height,
				       1, vblank);
	if (ret)
		return ret;

	ret = __v4l2_ctrl_s_ctrl(imx486->vblank, vblank);
	if (ret)
		return ret;

	exposure_max = mode->vts - IMX486_EXPOSURE_MARGIN;
	return __v4l2_ctrl_modify_range(imx486->exposure, IMX486_EXPOSURE_MIN,
					exposure_max, IMX486_EXPOSURE_STEP,
					exposure_max);
}

static int imx486_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	struct imx486 *imx486 = to_imx486(sd);

	/* One code at a time, which one depends on the flip controls */
	if (code->index > 0)
		return -EINVAL;

	code->code = imx486_get_format_code(imx486);

	return 0;
}

static int imx486_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	struct imx486 *imx486 = to_imx486(sd);
	unsigned int i, n = 0;

	if (fse->code != imx486_get_format_code(imx486))
		return -EINVAL;

	for (i = 0; i < ARRAY_SIZE(imx486_modes); i++) {
		const struct imx486_mode *mode = &imx486_modes[i];

		if (!imx486_mode_usable(imx486, mode))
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

static int imx486_get_selection(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *state,
				struct v4l2_subdev_selection *sel)
{
	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
		sel->r = *v4l2_subdev_state_get_crop(state, 0);
		return 0;
	case V4L2_SEL_TGT_NATIVE_SIZE:
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		sel->r.left = 0;
		sel->r.top = 0;
		sel->r.width = IMX486_NATIVE_WIDTH;
		sel->r.height = IMX486_NATIVE_HEIGHT;
		return 0;
	default:
		return -EINVAL;
	}
}

static int imx486_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	struct imx486 *imx486 = to_imx486(sd);
	struct v4l2_subdev_format fmt = {
		.which = V4L2_SUBDEV_FORMAT_TRY,
		.pad = 0,
		.format = {
			.width = imx486->mode->width,
			.height = imx486->mode->height,
		},
	};

	return imx486_set_pad_format(sd, state, &fmt);
}

static const struct v4l2_subdev_video_ops imx486_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops imx486_pad_ops = {
	.set_fmt = imx486_set_pad_format,
	.get_fmt = v4l2_subdev_get_fmt,
	.get_selection = imx486_get_selection,
	.enum_mbus_code = imx486_enum_mbus_code,
	.enum_frame_size = imx486_enum_frame_size,
	.enable_streams = imx486_enable_streams,
	.disable_streams = imx486_disable_streams,
};

static const struct v4l2_subdev_ops imx486_subdev_ops = {
	.video = &imx486_video_ops,
	.pad = &imx486_pad_ops,
};

static const struct v4l2_subdev_internal_ops imx486_internal_ops = {
	.init_state = imx486_init_state,
};

static const struct media_entity_operations imx486_entity_ops = {
	.link_validate = v4l2_subdev_link_validate,
};

static int imx486_identify_sensor(struct imx486 *imx486)
{
	u64 val;
	int ret;

	ret = cci_read(imx486->regmap, IMX486_REG_CHIP_ID, &val, NULL);
	if (ret)
		return dev_err_probe(imx486->dev, ret,
				     "failed to read chip id\n");

	if (val != IMX486_CHIP_ID)
		return dev_err_probe(imx486->dev, -ENODEV,
				     "chip id mismatch: %x!=%llx\n",
				     IMX486_CHIP_ID, val);

	return 0;
}

static int imx486_check_hwcfg(struct imx486 *imx486)
{
	struct fwnode_handle *fwnode = dev_fwnode(imx486->dev), *ep;
	struct v4l2_fwnode_endpoint bus_cfg = {
		.bus_type = V4L2_MBUS_CSI2_DPHY,
	};
	int ret;

	ep = fwnode_graph_get_next_endpoint(fwnode, NULL);
	if (!ep)
		return dev_err_probe(imx486->dev, -EINVAL, "no endpoint\n");

	ret = v4l2_fwnode_endpoint_alloc_parse(ep, &bus_cfg);
	fwnode_handle_put(ep);
	if (ret)
		return dev_err_probe(imx486->dev, ret,
				     "failed to parse endpoint\n");

	if (bus_cfg.bus.mipi_csi2.num_data_lanes != IMX486_DATA_LANES) {
		ret = dev_err_probe(imx486->dev, -EINVAL,
				    "%u data lanes, only %u supported\n",
				    bus_cfg.bus.mipi_csi2.num_data_lanes,
				    IMX486_DATA_LANES);
		goto out_free;
	}

	ret = v4l2_link_freq_to_bitmap(imx486->dev, bus_cfg.link_frequencies,
				       bus_cfg.nr_of_link_frequencies,
				       imx486_link_freq_menu,
				       ARRAY_SIZE(imx486_link_freq_menu),
				       &imx486->link_freq_bitmap);

out_free:
	v4l2_fwnode_endpoint_free(&bus_cfg);

	return ret;
}

static int imx486_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct imx486 *imx486 = to_imx486(sd);
	unsigned int i;
	int ret;

	for (i = 0; i < IMX486_NUM_SUPPLIES; i++) {
		ret = regulator_enable(imx486->supplies[i].consumer);
		if (ret)
			goto error_regulators;
		usleep_range(1000, 2000);
	}

	ret = clk_prepare_enable(imx486->mclk);
	if (ret)
		goto error_regulators;

	gpiod_set_value_cansleep(imx486->reset_gpio, 0);
	usleep_range(10000, 11000);

	return 0;

error_regulators:
	while (i--)
		regulator_disable(imx486->supplies[i].consumer);

	return ret;
}

static int imx486_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct imx486 *imx486 = to_imx486(sd);
	unsigned int i;

	gpiod_set_value_cansleep(imx486->reset_gpio, 1);
	clk_disable_unprepare(imx486->mclk);

	for (i = IMX486_NUM_SUPPLIES; i--; )
		regulator_disable(imx486->supplies[i].consumer);

	return 0;
}

static int imx486_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct imx486 *imx486;
	unsigned long freq;
	unsigned int i;
	int ret;

	imx486 = devm_kzalloc(dev, sizeof(*imx486), GFP_KERNEL);
	if (!imx486)
		return -ENOMEM;

	imx486->dev = dev;
	v4l2_i2c_subdev_init(&imx486->sd, client, &imx486_subdev_ops);

	imx486->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(imx486->regmap))
		return dev_err_probe(dev, PTR_ERR(imx486->regmap),
				     "failed to init CCI\n");

	imx486->mclk = devm_v4l2_sensor_clk_get(dev, NULL);
	if (IS_ERR(imx486->mclk))
		return dev_err_probe(dev, PTR_ERR(imx486->mclk),
				     "failed to get MCLK\n");

	freq = clk_get_rate(imx486->mclk);
	if (freq != IMX486_MCLK_FREQ_24MHZ)
		return dev_err_probe(dev, -EINVAL,
				     "MCLK %lu Hz not supported\n", freq);

	ret = imx486_check_hwcfg(imx486);
	if (ret)
		return ret;

	imx486->reset_gpio = devm_gpiod_get_optional(dev, "reset",
						     GPIOD_OUT_HIGH);
	if (IS_ERR(imx486->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(imx486->reset_gpio),
				     "failed to get reset GPIO\n");

	for (i = 0; i < IMX486_NUM_SUPPLIES; i++)
		imx486->supplies[i].supply = imx486_supply_names[i];

	ret = devm_regulator_bulk_get(dev, IMX486_NUM_SUPPLIES,
				      imx486->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get supplies\n");

	ret = imx486_power_on(dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to power on\n");

	ret = imx486_identify_sensor(imx486);
	if (ret)
		goto error_power_off;

	imx486->mode = imx486_find_mode(imx486, IMX486_NATIVE_WIDTH,
					IMX486_NATIVE_HEIGHT);

	ret = imx486_init_controls(imx486);
	if (ret) {
		dev_err_probe(dev, ret, "failed to init controls\n");
		goto error_power_off;
	}

	imx486->sd.state_lock = imx486->ctrl_handler.lock;
	imx486->sd.internal_ops = &imx486_internal_ops;
	imx486->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	imx486->sd.entity.ops = &imx486_entity_ops;
	imx486->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	imx486->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&imx486->sd.entity, 1, &imx486->pad);
	if (ret) {
		dev_err_probe(dev, ret, "failed to init media pads\n");
		goto error_free_ctrls;
	}

	ret = v4l2_subdev_init_finalize(&imx486->sd);
	if (ret) {
		dev_err_probe(dev, ret, "failed to init subdev\n");
		goto error_media_cleanup;
	}

	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);

	ret = v4l2_async_register_subdev_sensor(&imx486->sd);
	if (ret) {
		dev_err_probe(dev, ret, "failed to register subdev\n");
		goto error_subdev_cleanup;
	}

	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_idle(dev);

	return 0;

error_subdev_cleanup:
	v4l2_subdev_cleanup(&imx486->sd);
	pm_runtime_disable(dev);
	pm_runtime_set_suspended(dev);
error_media_cleanup:
	media_entity_cleanup(&imx486->sd.entity);
error_free_ctrls:
	v4l2_ctrl_handler_free(&imx486->ctrl_handler);
error_power_off:
	imx486_power_off(dev);

	return ret;
}

static void imx486_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct imx486 *imx486 = to_imx486(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&imx486->ctrl_handler);

	pm_runtime_disable(imx486->dev);
	if (!pm_runtime_status_suspended(imx486->dev)) {
		imx486_power_off(imx486->dev);
		pm_runtime_set_suspended(imx486->dev);
	}
}

static DEFINE_RUNTIME_DEV_PM_OPS(imx486_pm_ops, imx486_power_off,
				 imx486_power_on, NULL);

static const struct of_device_id imx486_of_match[] = {
	{ .compatible = "sony,imx486" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, imx486_of_match);

static struct i2c_driver imx486_i2c_driver = {
	.driver = {
		.name = "imx486",
		.pm = pm_ptr(&imx486_pm_ops),
		.of_match_table = imx486_of_match,
	},
	.probe = imx486_probe,
	.remove = imx486_remove,
};
module_i2c_driver(imx486_i2c_driver);

MODULE_AUTHOR("Santhosh <santhosh.user.why.red@gmail.com>");
MODULE_DESCRIPTION("Sony IMX486 image sensor driver");
MODULE_LICENSE("GPL");
