// SPDX-License-Identifier: GPL-2.0
/*
 * OmniVision OV13855 image sensor driver
 *
 * Copyright (c) 2027, Santhosh <santhosh.user.why.red@gmail.com>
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

#define OV13855_XVCLK_FREQ_24MHZ	(24 * HZ_PER_MHZ)
#define OV13855_DATA_LANES		4

#define OV13855_MBUS_FORMAT		MEDIA_BUS_FMT_SBGGR10_1X10

/* The pixel rate is the same in all modes */
#define OV13855_PIXEL_RATE		(432 * HZ_PER_MHZ)

#define OV13855_REG_MODE_SELECT		CCI_REG8(0x0100)
#define OV13855_MODE_STANDBY		0x00
#define OV13855_MODE_STREAMING		0x01

#define OV13855_REG_SOFTWARE_RESET	CCI_REG8(0x0103)
#define OV13855_SOFTWARE_RESET		0x01

#define OV13855_REG_CHIP_ID		CCI_REG16(0x300b)
#define OV13855_CHIP_ID			0xd855

/* Exposure is in lines, with four fractional bits that stay 0 */
#define OV13855_REG_EXPOSURE		CCI_REG24(0x3500)
#define OV13855_EXPOSURE_SHIFT		4
#define OV13855_EXPOSURE_MIN		4
#define OV13855_EXPOSURE_STEP		1
#define OV13855_EXPOSURE_MARGIN		12

/* Analogue gain is code / 128, from 1x to 15.5x */
#define OV13855_REG_ANALOG_GAIN		CCI_REG16(0x3508)
#define OV13855_ANALOG_GAIN_MIN		0x80
#define OV13855_ANALOG_GAIN_MAX		0x7c0
#define OV13855_ANALOG_GAIN_STEP	1
#define OV13855_ANALOG_GAIN_DEFAULT	0x80

#define OV13855_REG_FRAME_LENGTH	CCI_REG16(0x380e)
#define OV13855_FRAME_LENGTH_MAX	0x7fff

/* The Bayer order stays the same when the image is mirrored or flipped */
#define OV13855_REG_FORMAT1		CCI_REG8(0x3820)
#define OV13855_NO_MIRROR		BIT(3)
#define OV13855_FLIP			BIT(4)

#define OV13855_NATIVE_WIDTH		4256
#define OV13855_NATIVE_HEIGHT		3160
#define OV13855_ACTIVE_LEFT		16
#define OV13855_ACTIVE_TOP		16
#define OV13855_ACTIVE_WIDTH		4224
#define OV13855_ACTIVE_HEIGHT		3136

#define to_ov13855(_sd)			container_of(_sd, struct ov13855, sd)

enum {
	OV13855_LINK_FREQ_540MHZ,
	OV13855_LINK_FREQ_270MHZ,
};

static const s64 ov13855_link_freq_menu[] = {
	[OV13855_LINK_FREQ_540MHZ] = 540 * HZ_PER_MHZ,
	[OV13855_LINK_FREQ_270MHZ] = 270 * HZ_PER_MHZ,
};

/* In power up order */
static const char * const ov13855_supply_names[] = {
	"avdd",		/* Analogue power */
	"dvdd",		/* Digital core power */
	"dovdd",	/* Digital I/O power */
};

#define OV13855_NUM_SUPPLIES		ARRAY_SIZE(ov13855_supply_names)

struct ov13855_mode {
	u32 width;
	u32 height;
	u32 hts;			/* Line length in pixels */
	u32 vts;			/* Default frame length in lines */
	struct v4l2_rect crop;		/* Analogue crop in the pixel array */
	unsigned int link_freq_index;
	const struct cci_reg_sequence *regs;
	unsigned int num_regs;
};

struct ov13855 {
	struct device *dev;
	struct regmap *regmap;
	struct clk *xvclk;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *powerdown_gpio;
	struct regulator_bulk_data supplies[OV13855_NUM_SUPPLIES];

	struct v4l2_subdev sd;
	struct media_pad pad;

	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;

	/* Link frequencies from the firmware, as ov13855_link_freq_menu bits */
	unsigned long link_freq_bitmap;

	const struct ov13855_mode *mode;
};

static const struct cci_reg_sequence ov13855_common_regs[] = {
	{ CCI_REG8(0x0300), 0x02 },
	{ CCI_REG8(0x0301), 0x00 },
	{ CCI_REG8(0x0302), 0x5a },
	{ CCI_REG8(0x0304), 0x00 },
	{ CCI_REG8(0x0305), 0x01 },
	{ CCI_REG8(0x030b), 0x06 },
	{ CCI_REG8(0x030c), 0x02 },
	{ CCI_REG8(0x030d), 0x88 },
	{ CCI_REG8(0x0312), 0x11 },
	{ CCI_REG8(0x3013), 0x32 },
	{ CCI_REG8(0x3016), 0x72 },
	{ CCI_REG8(0x301b), 0xf0 },
	{ CCI_REG8(0x301f), 0xd0 },
	{ CCI_REG8(0x3022), 0x01 },
	{ CCI_REG8(0x3106), 0x15 },
	{ CCI_REG8(0x3107), 0x23 },
	{ CCI_REG8(0x350a), 0x00 },
	{ CCI_REG8(0x350e), 0x00 },
	{ CCI_REG8(0x3510), 0x00 },
	{ CCI_REG8(0x3511), 0x02 },
	{ CCI_REG8(0x3512), 0x00 },
	{ CCI_REG8(0x3600), 0x2b },
	{ CCI_REG8(0x3601), 0x52 },
	{ CCI_REG8(0x3602), 0x60 },
	{ CCI_REG8(0x3612), 0x05 },
	{ CCI_REG8(0x3613), 0xa4 },
	{ CCI_REG8(0x3620), 0x80 },
	{ CCI_REG8(0x3621), 0x10 },
	{ CCI_REG8(0x3622), 0x30 },
	{ CCI_REG8(0x3624), 0x1c },
	{ CCI_REG8(0x3640), 0x10 },
	{ CCI_REG8(0x3641), 0x70 },
	{ CCI_REG8(0x3661), 0x80 },
	{ CCI_REG8(0x3664), 0x73 },
	{ CCI_REG8(0x3665), 0xa7 },
	{ CCI_REG8(0x366e), 0xff },
	{ CCI_REG8(0x366f), 0xf4 },
	{ CCI_REG8(0x3674), 0x00 },
	{ CCI_REG8(0x3679), 0x0c },
	{ CCI_REG8(0x367f), 0x01 },
	{ CCI_REG8(0x3680), 0x0c },
	{ CCI_REG8(0x3681), 0x50 },
	{ CCI_REG8(0x3682), 0x50 },
	{ CCI_REG8(0x3683), 0xa9 },
	{ CCI_REG8(0x3684), 0xa9 },
	{ CCI_REG8(0x371a), 0x3e },
	{ CCI_REG8(0x3738), 0xcc },
	{ CCI_REG8(0x373d), 0x26 },
	{ CCI_REG8(0x3764), 0x20 },
	{ CCI_REG8(0x3765), 0x20 },
	{ CCI_REG8(0x37a1), 0x36 },
	{ CCI_REG8(0x37a8), 0x3b },
	{ CCI_REG8(0x37ab), 0x31 },
	{ CCI_REG8(0x37c3), 0xf1 },
	{ CCI_REG8(0x37c5), 0x00 },
	{ CCI_REG8(0x37d8), 0x03 },
	{ CCI_REG8(0x37d9), 0x0c },
	{ CCI_REG8(0x37da), 0xc2 },
	{ CCI_REG8(0x37dc), 0x02 },
	{ CCI_REG8(0x37e0), 0x00 },
	{ CCI_REG8(0x37e1), 0x0a },
	{ CCI_REG8(0x37e2), 0x14 },
	{ CCI_REG8(0x37e5), 0x03 },
	{ CCI_REG8(0x3800), 0x00 },
	{ CCI_REG8(0x3801), 0x00 },
	{ CCI_REG8(0x3802), 0x00 },
	{ CCI_REG8(0x3803), 0x08 },
	{ CCI_REG8(0x3804), 0x10 },
	{ CCI_REG8(0x3805), 0x9f },
	{ CCI_REG8(0x3806), 0x0c },
	{ CCI_REG8(0x380c), 0x04 },
	{ CCI_REG8(0x380d), 0x62 },
	{ CCI_REG8(0x3812), 0x00 },
	{ CCI_REG8(0x3815), 0x01 },
	{ CCI_REG8(0x3817), 0x01 },
	{ CCI_REG8(0x3821), 0x00 },
	{ CCI_REG8(0x3822), 0xc2 },
	{ CCI_REG8(0x3823), 0x18 },
	{ CCI_REG8(0x3832), 0x00 },
	{ CCI_REG8(0x3c80), 0x00 },
	{ CCI_REG8(0x3c87), 0x01 },
	{ CCI_REG8(0x3c8c), 0x19 },
	{ CCI_REG8(0x3c8d), 0x1c },
	{ CCI_REG8(0x3c90), 0x00 },
	{ CCI_REG8(0x3c91), 0x00 },
	{ CCI_REG8(0x3c92), 0x00 },
	{ CCI_REG8(0x3c93), 0x00 },
	{ CCI_REG8(0x3c94), 0x40 },
	{ CCI_REG8(0x3c95), 0x54 },
	{ CCI_REG8(0x3c96), 0x34 },
	{ CCI_REG8(0x3c97), 0x04 },
	{ CCI_REG8(0x3c98), 0x00 },
	{ CCI_REG8(0x3d8c), 0x73 },
	{ CCI_REG8(0x3d8d), 0xc0 },
	{ CCI_REG8(0x3f00), 0x0b },
	{ CCI_REG8(0x3f03), 0x00 },
	{ CCI_REG8(0x4001), 0xe0 },
	{ CCI_REG8(0x4008), 0x00 },
	{ CCI_REG8(0x4011), 0xf0 },
	{ CCI_REG8(0x4017), 0x08 },
	{ CCI_REG8(0x4050), 0x04 },
	{ CCI_REG8(0x4051), 0x0b },
	{ CCI_REG8(0x4052), 0x00 },
	{ CCI_REG8(0x4053), 0x80 },
	{ CCI_REG8(0x4054), 0x00 },
	{ CCI_REG8(0x4055), 0x80 },
	{ CCI_REG8(0x4056), 0x00 },
	{ CCI_REG8(0x4057), 0x80 },
	{ CCI_REG8(0x4058), 0x00 },
	{ CCI_REG8(0x4059), 0x80 },
	{ CCI_REG8(0x405e), 0x20 },
	{ CCI_REG8(0x4500), 0x07 },
	{ CCI_REG8(0x4503), 0x00 },
	{ CCI_REG8(0x450a), 0x04 },
	{ CCI_REG8(0x4809), 0x04 },
	{ CCI_REG8(0x480c), 0x12 },
	{ CCI_REG8(0x481f), 0x30 },
	{ CCI_REG8(0x4833), 0x10 },
	{ CCI_REG8(0x4902), 0x01 },
	{ CCI_REG8(0x4d00), 0x03 },
	{ CCI_REG8(0x4d01), 0xc9 },
	{ CCI_REG8(0x4d02), 0xbc },
	{ CCI_REG8(0x4d03), 0xd7 },
	{ CCI_REG8(0x4d04), 0xf0 },
	{ CCI_REG8(0x4d05), 0xa2 },
	{ CCI_REG8(0x5000), 0xed },
	{ CCI_REG8(0x5001), 0x07 },
	{ CCI_REG8(0x5040), 0x39 },
	{ CCI_REG8(0x5041), 0x10 },
	{ CCI_REG8(0x5042), 0x10 },
	{ CCI_REG8(0x5043), 0x84 },
	{ CCI_REG8(0x5044), 0x62 },
	{ CCI_REG8(0x5180), 0x00 },
	{ CCI_REG8(0x5181), 0x10 },
	{ CCI_REG8(0x5182), 0x02 },
	{ CCI_REG8(0x5183), 0x0f },
	{ CCI_REG8(0x5200), 0x1b },
	{ CCI_REG8(0x520b), 0x07 },
	{ CCI_REG8(0x520c), 0x0f },
	{ CCI_REG8(0x5300), 0x04 },
	{ CCI_REG8(0x5301), 0x0c },
	{ CCI_REG8(0x5302), 0x0c },
	{ CCI_REG8(0x5303), 0x0f },
	{ CCI_REG8(0x5304), 0x00 },
	{ CCI_REG8(0x5305), 0x70 },
	{ CCI_REG8(0x5306), 0x00 },
	{ CCI_REG8(0x5307), 0x80 },
	{ CCI_REG8(0x5308), 0x00 },
	{ CCI_REG8(0x5309), 0xa5 },
	{ CCI_REG8(0x530a), 0x00 },
	{ CCI_REG8(0x530b), 0xd3 },
	{ CCI_REG8(0x530c), 0x00 },
	{ CCI_REG8(0x530d), 0xf0 },
	{ CCI_REG8(0x530e), 0x01 },
	{ CCI_REG8(0x530f), 0x10 },
	{ CCI_REG8(0x5310), 0x01 },
	{ CCI_REG8(0x5311), 0x20 },
	{ CCI_REG8(0x5312), 0x01 },
	{ CCI_REG8(0x5313), 0x20 },
	{ CCI_REG8(0x5314), 0x01 },
	{ CCI_REG8(0x5315), 0x20 },
	{ CCI_REG8(0x5316), 0x08 },
	{ CCI_REG8(0x5317), 0x08 },
	{ CCI_REG8(0x5318), 0x10 },
	{ CCI_REG8(0x5319), 0x88 },
	{ CCI_REG8(0x531a), 0x88 },
	{ CCI_REG8(0x531b), 0xa9 },
	{ CCI_REG8(0x531c), 0xaa },
	{ CCI_REG8(0x531d), 0x0a },
	{ CCI_REG8(0x5405), 0x02 },
	{ CCI_REG8(0x5406), 0x67 },
	{ CCI_REG8(0x5407), 0x01 },
	{ CCI_REG8(0x5408), 0x4a },
};

static const struct cci_reg_sequence ov13855_4224x3136_regs[] = {
	{ CCI_REG8(0x0303), 0x00 },
	{ CCI_REG8(0x3662), 0x12 },
	{ CCI_REG8(0x3709), 0x68 },
	{ CCI_REG8(0x3714), 0x24 },
	{ CCI_REG8(0x3737), 0x04 },
	{ CCI_REG8(0x3739), 0x12 },
	{ CCI_REG8(0x37c2), 0x04 },
	{ CCI_REG8(0x37e3), 0x04 },
	{ CCI_REG8(0x37e4), 0x2a },
	{ CCI_REG8(0x37e6), 0x04 },
	{ CCI_REG8(0x3807), 0x57 },
	{ CCI_REG8(0x3808), 0x10 },
	{ CCI_REG8(0x3809), 0x80 },
	{ CCI_REG8(0x380a), 0x0c },
	{ CCI_REG8(0x380b), 0x40 },
	{ CCI_REG8(0x3811), 0x10 },
	{ CCI_REG8(0x3813), 0x08 },
	{ CCI_REG8(0x3814), 0x01 },
	{ CCI_REG8(0x3816), 0x01 },
	{ CCI_REG8(0x3820), 0xa8 },
	{ CCI_REG8(0x3826), 0x11 },
	{ CCI_REG8(0x3827), 0x1c },
	{ CCI_REG8(0x3829), 0x03 },
	{ CCI_REG8(0x4009), 0x0f },
	{ CCI_REG8(0x4837), 0x0e },
};

static const struct cci_reg_sequence ov13855_2112x1568_regs[] = {
	{ CCI_REG8(0x0303), 0x01 },
	{ CCI_REG8(0x3662), 0x10 },
	{ CCI_REG8(0x3709), 0x5f },
	{ CCI_REG8(0x3714), 0x28 },
	{ CCI_REG8(0x3737), 0x08 },
	{ CCI_REG8(0x3739), 0x20 },
	{ CCI_REG8(0x37c2), 0x14 },
	{ CCI_REG8(0x37e3), 0x08 },
	{ CCI_REG8(0x37e4), 0x38 },
	{ CCI_REG8(0x37e6), 0x08 },
	{ CCI_REG8(0x3807), 0x4f },
	{ CCI_REG8(0x3808), 0x08 },
	{ CCI_REG8(0x3809), 0x40 },
	{ CCI_REG8(0x380a), 0x06 },
	{ CCI_REG8(0x380b), 0x20 },
	{ CCI_REG8(0x3811), 0x08 },
	{ CCI_REG8(0x3813), 0x02 },
	{ CCI_REG8(0x3814), 0x03 },
	{ CCI_REG8(0x3816), 0x03 },
	{ CCI_REG8(0x3820), 0xab },
	{ CCI_REG8(0x3826), 0x04 },
	{ CCI_REG8(0x3827), 0x90 },
	{ CCI_REG8(0x3829), 0x07 },
	{ CCI_REG8(0x4009), 0x0d },
	{ CCI_REG8(0x4837), 0x1c },
};

static const struct ov13855_mode ov13855_modes[] = {
	{
		/* 30 fps */
		.width = 4224,
		.height = 3136,
		.hts = 4488,
		.vts = 3214,
		.crop = { 16, 16, 4224, 3136 },
		.link_freq_index = OV13855_LINK_FREQ_540MHZ,
		.regs = ov13855_4224x3136_regs,
		.num_regs = ARRAY_SIZE(ov13855_4224x3136_regs),
	},
	{
		/* 2x2 binned, 30 fps */
		.width = 2112,
		.height = 1568,
		.hts = 4488,
		.vts = 3214,
		.crop = { 16, 12, 4224, 3136 },
		.link_freq_index = OV13855_LINK_FREQ_270MHZ,
		.regs = ov13855_2112x1568_regs,
		.num_regs = ARRAY_SIZE(ov13855_2112x1568_regs),
	},
};

static bool ov13855_mode_usable(struct ov13855 *ov13855,
				const struct ov13855_mode *mode)
{
	return ov13855->link_freq_bitmap & BIT(mode->link_freq_index);
}

static const struct ov13855_mode *ov13855_find_mode(struct ov13855 *ov13855,
						    u32 width, u32 height)
{
	const struct ov13855_mode *best = NULL;
	unsigned int i, err, best_err = UINT_MAX;

	for (i = 0; i < ARRAY_SIZE(ov13855_modes); i++) {
		const struct ov13855_mode *mode = &ov13855_modes[i];

		if (!ov13855_mode_usable(ov13855, mode))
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

/* The steps the vendor uses, which get coarser as the gain goes up */
static u32 ov13855_round_gain(u32 gain)
{
	if (gain < 0x100)
		return gain & ~0x7;
	if (gain < 0x200)
		return gain & ~0xf;
	if (gain < 0x400)
		return gain & ~0x1f;

	return gain & ~0x3f;
}

static int ov13855_try_ctrl(struct v4l2_ctrl *ctrl)
{
	if (ctrl->id == V4L2_CID_ANALOGUE_GAIN)
		ctrl->val = ov13855_round_gain(ctrl->val);

	return 0;
}

static int ov13855_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct ov13855 *ov13855 = container_of(ctrl->handler, struct ov13855,
					       ctrl_handler);
	const struct ov13855_mode *mode = ov13855->mode;
	s64 exposure_max;
	int ret;

	if (ctrl->id == V4L2_CID_VBLANK) {
		/* Keep the exposure inside the new frame length */
		exposure_max = mode->height + ctrl->val - OV13855_EXPOSURE_MARGIN;
		__v4l2_ctrl_modify_range(ov13855->exposure,
					 ov13855->exposure->minimum,
					 exposure_max,
					 ov13855->exposure->step,
					 ov13855->exposure->default_value);
	}

	/* Controls are written when the sensor is powered up for streaming */
	if (!pm_runtime_get_if_active(ov13855->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		ret = cci_write(ov13855->regmap, OV13855_REG_EXPOSURE,
				ctrl->val << OV13855_EXPOSURE_SHIFT, NULL);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = cci_write(ov13855->regmap, OV13855_REG_ANALOG_GAIN,
				ctrl->val, NULL);
		break;
	case V4L2_CID_VBLANK:
		ret = cci_write(ov13855->regmap, OV13855_REG_FRAME_LENGTH,
				mode->height + ctrl->val, NULL);
		break;
	case V4L2_CID_HFLIP:
		ret = cci_update_bits(ov13855->regmap, OV13855_REG_FORMAT1,
				      OV13855_NO_MIRROR,
				      ctrl->val ? 0 : OV13855_NO_MIRROR, NULL);
		break;
	case V4L2_CID_VFLIP:
		ret = cci_update_bits(ov13855->regmap, OV13855_REG_FORMAT1,
				      OV13855_FLIP,
				      ctrl->val ? OV13855_FLIP : 0, NULL);
		break;
	default:
		ret = 0;
		break;
	}

	pm_runtime_put_autosuspend(ov13855->dev);

	return ret;
}

static const struct v4l2_ctrl_ops ov13855_ctrl_ops = {
	.s_ctrl = ov13855_set_ctrl,
	.try_ctrl = ov13855_try_ctrl,
};

static int ov13855_init_controls(struct ov13855 *ov13855)
{
	struct v4l2_ctrl_handler *hdl = &ov13855->ctrl_handler;
	const struct ov13855_mode *mode = ov13855->mode;
	struct v4l2_fwnode_device_properties props;
	s64 hblank, vblank, exposure_max;
	int ret;

	v4l2_ctrl_handler_init(hdl, 10);

	ov13855->link_freq = v4l2_ctrl_new_int_menu(hdl, &ov13855_ctrl_ops,
						    V4L2_CID_LINK_FREQ,
						    ARRAY_SIZE(ov13855_link_freq_menu) - 1,
						    mode->link_freq_index,
						    ov13855_link_freq_menu);
	if (ov13855->link_freq)
		ov13855->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	v4l2_ctrl_new_std(hdl, &ov13855_ctrl_ops, V4L2_CID_PIXEL_RATE,
			  OV13855_PIXEL_RATE, OV13855_PIXEL_RATE, 1,
			  OV13855_PIXEL_RATE);

	hblank = mode->hts - mode->width;
	ov13855->hblank = v4l2_ctrl_new_std(hdl, &ov13855_ctrl_ops,
					    V4L2_CID_HBLANK, hblank, hblank, 1,
					    hblank);
	if (ov13855->hblank)
		ov13855->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	vblank = mode->vts - mode->height;
	ov13855->vblank = v4l2_ctrl_new_std(hdl, &ov13855_ctrl_ops,
					    V4L2_CID_VBLANK, vblank,
					    OV13855_FRAME_LENGTH_MAX - mode->height,
					    1, vblank);

	exposure_max = mode->vts - OV13855_EXPOSURE_MARGIN;
	ov13855->exposure = v4l2_ctrl_new_std(hdl, &ov13855_ctrl_ops,
					      V4L2_CID_EXPOSURE,
					      OV13855_EXPOSURE_MIN, exposure_max,
					      OV13855_EXPOSURE_STEP,
					      exposure_max);

	v4l2_ctrl_new_std(hdl, &ov13855_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  OV13855_ANALOG_GAIN_MIN, OV13855_ANALOG_GAIN_MAX,
			  OV13855_ANALOG_GAIN_STEP, OV13855_ANALOG_GAIN_DEFAULT);

	v4l2_ctrl_new_std(hdl, &ov13855_ctrl_ops, V4L2_CID_HFLIP, 0, 1, 1, 0);
	v4l2_ctrl_new_std(hdl, &ov13855_ctrl_ops, V4L2_CID_VFLIP, 0, 1, 1, 0);

	ret = v4l2_fwnode_device_parse(ov13855->dev, &props);
	if (ret)
		goto error_free_hdl;

	ret = v4l2_ctrl_new_fwnode_properties(hdl, &ov13855_ctrl_ops, &props);
	if (ret)
		goto error_free_hdl;

	if (hdl->error) {
		ret = hdl->error;
		goto error_free_hdl;
	}

	ov13855->sd.ctrl_handler = hdl;

	return 0;

error_free_hdl:
	v4l2_ctrl_handler_free(hdl);

	return ret;
}

static int ov13855_enable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct ov13855 *ov13855 = to_ov13855(sd);
	const struct ov13855_mode *mode = ov13855->mode;
	int ret;

	ret = pm_runtime_resume_and_get(ov13855->dev);
	if (ret)
		return ret;

	ret = cci_write(ov13855->regmap, OV13855_REG_SOFTWARE_RESET,
			OV13855_SOFTWARE_RESET, NULL);
	if (ret)
		goto error;

	usleep_range(10000, 11000);

	cci_multi_reg_write(ov13855->regmap, ov13855_common_regs,
			    ARRAY_SIZE(ov13855_common_regs), &ret);
	cci_multi_reg_write(ov13855->regmap, mode->regs, mode->num_regs, &ret);
	if (ret)
		goto error;

	ret = __v4l2_ctrl_handler_setup(ov13855->sd.ctrl_handler);
	if (ret)
		goto error;

	ret = cci_write(ov13855->regmap, OV13855_REG_MODE_SELECT,
			OV13855_MODE_STREAMING, NULL);
	if (ret)
		goto error;

	return 0;

error:
	dev_err(ov13855->dev, "failed to start streaming: %d\n", ret);
	pm_runtime_put_autosuspend(ov13855->dev);

	return ret;
}

static int ov13855_disable_streams(struct v4l2_subdev *sd,
				   struct v4l2_subdev_state *state, u32 pad,
				   u64 streams_mask)
{
	struct ov13855 *ov13855 = to_ov13855(sd);
	int ret;

	ret = cci_write(ov13855->regmap, OV13855_REG_MODE_SELECT,
			OV13855_MODE_STANDBY, NULL);
	if (ret)
		dev_err(ov13855->dev, "failed to stop streaming: %d\n", ret);

	pm_runtime_put_autosuspend(ov13855->dev);

	/* On an error the core would take the stream as still enabled */
	return 0;
}

static void ov13855_update_pad_format(const struct ov13855_mode *mode,
				      struct v4l2_mbus_framefmt *fmt)
{
	fmt->code = OV13855_MBUS_FORMAT;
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

static int ov13855_set_pad_format(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_format *fmt)
{
	struct ov13855 *ov13855 = to_ov13855(sd);
	const struct ov13855_mode *mode;
	s64 hblank, vblank, exposure_max;
	int ret;

	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE &&
	    v4l2_subdev_is_streaming(sd))
		return -EBUSY;

	mode = ov13855_find_mode(ov13855, fmt->format.width,
				 fmt->format.height);

	ov13855_update_pad_format(mode, &fmt->format);
	*v4l2_subdev_state_get_format(state, 0) = fmt->format;
	*v4l2_subdev_state_get_crop(state, 0) = mode->crop;

	if (fmt->which == V4L2_SUBDEV_FORMAT_TRY || ov13855->mode == mode)
		return 0;

	ov13855->mode = mode;

	ret = __v4l2_ctrl_s_ctrl(ov13855->link_freq, mode->link_freq_index);
	if (ret)
		return ret;

	hblank = mode->hts - mode->width;
	ret = __v4l2_ctrl_modify_range(ov13855->hblank, hblank, hblank, 1,
				       hblank);
	if (ret)
		return ret;

	vblank = mode->vts - mode->height;
	ret = __v4l2_ctrl_modify_range(ov13855->vblank, vblank,
				       OV13855_FRAME_LENGTH_MAX - mode->height,
				       1, vblank);
	if (ret)
		return ret;

	ret = __v4l2_ctrl_s_ctrl(ov13855->vblank, vblank);
	if (ret)
		return ret;

	exposure_max = mode->vts - OV13855_EXPOSURE_MARGIN;
	return __v4l2_ctrl_modify_range(ov13855->exposure, OV13855_EXPOSURE_MIN,
					exposure_max, OV13855_EXPOSURE_STEP,
					exposure_max);
}

static int ov13855_enum_mbus_code(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index > 0)
		return -EINVAL;

	code->code = OV13855_MBUS_FORMAT;

	return 0;
}

static int ov13855_enum_frame_size(struct v4l2_subdev *sd,
				   struct v4l2_subdev_state *state,
				   struct v4l2_subdev_frame_size_enum *fse)
{
	struct ov13855 *ov13855 = to_ov13855(sd);
	unsigned int i, n = 0;

	if (fse->code != OV13855_MBUS_FORMAT)
		return -EINVAL;

	for (i = 0; i < ARRAY_SIZE(ov13855_modes); i++) {
		const struct ov13855_mode *mode = &ov13855_modes[i];

		if (!ov13855_mode_usable(ov13855, mode))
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

static int ov13855_get_selection(struct v4l2_subdev *sd,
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
		sel->r.width = OV13855_NATIVE_WIDTH;
		sel->r.height = OV13855_NATIVE_HEIGHT;
		return 0;
	case V4L2_SEL_TGT_CROP_DEFAULT:
		sel->r.left = OV13855_ACTIVE_LEFT;
		sel->r.top = OV13855_ACTIVE_TOP;
		sel->r.width = OV13855_ACTIVE_WIDTH;
		sel->r.height = OV13855_ACTIVE_HEIGHT;
		return 0;
	default:
		return -EINVAL;
	}
}

static int ov13855_init_state(struct v4l2_subdev *sd,
			      struct v4l2_subdev_state *state)
{
	struct ov13855 *ov13855 = to_ov13855(sd);
	struct v4l2_subdev_format fmt = {
		.which = V4L2_SUBDEV_FORMAT_TRY,
		.pad = 0,
		.format = {
			.width = ov13855->mode->width,
			.height = ov13855->mode->height,
		},
	};

	return ov13855_set_pad_format(sd, state, &fmt);
}

static const struct v4l2_subdev_video_ops ov13855_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops ov13855_pad_ops = {
	.set_fmt = ov13855_set_pad_format,
	.get_fmt = v4l2_subdev_get_fmt,
	.get_selection = ov13855_get_selection,
	.enum_mbus_code = ov13855_enum_mbus_code,
	.enum_frame_size = ov13855_enum_frame_size,
	.enable_streams = ov13855_enable_streams,
	.disable_streams = ov13855_disable_streams,
};

static const struct v4l2_subdev_ops ov13855_subdev_ops = {
	.video = &ov13855_video_ops,
	.pad = &ov13855_pad_ops,
};

static const struct v4l2_subdev_internal_ops ov13855_internal_ops = {
	.init_state = ov13855_init_state,
};

static const struct media_entity_operations ov13855_entity_ops = {
	.link_validate = v4l2_subdev_link_validate,
};

static int ov13855_identify_sensor(struct ov13855 *ov13855)
{
	u64 val;
	int ret;

	ret = cci_read(ov13855->regmap, OV13855_REG_CHIP_ID, &val, NULL);
	if (ret)
		return dev_err_probe(ov13855->dev, ret,
				     "failed to read chip id\n");

	if (val != OV13855_CHIP_ID)
		return dev_err_probe(ov13855->dev, -ENODEV,
				     "chip id mismatch: %x!=%llx\n",
				     OV13855_CHIP_ID, val);

	return 0;
}

static int ov13855_check_hwcfg(struct ov13855 *ov13855)
{
	struct fwnode_handle *fwnode = dev_fwnode(ov13855->dev), *ep;
	struct v4l2_fwnode_endpoint bus_cfg = {
		.bus_type = V4L2_MBUS_CSI2_DPHY,
	};
	int ret;

	ep = fwnode_graph_get_next_endpoint(fwnode, NULL);
	if (!ep)
		return dev_err_probe(ov13855->dev, -EINVAL, "no endpoint\n");

	ret = v4l2_fwnode_endpoint_alloc_parse(ep, &bus_cfg);
	fwnode_handle_put(ep);
	if (ret)
		return dev_err_probe(ov13855->dev, ret,
				     "failed to parse endpoint\n");

	if (bus_cfg.bus.mipi_csi2.num_data_lanes != OV13855_DATA_LANES) {
		ret = dev_err_probe(ov13855->dev, -EINVAL,
				    "%u data lanes, only %u supported\n",
				    bus_cfg.bus.mipi_csi2.num_data_lanes,
				    OV13855_DATA_LANES);
		goto out_free;
	}

	ret = v4l2_link_freq_to_bitmap(ov13855->dev, bus_cfg.link_frequencies,
				       bus_cfg.nr_of_link_frequencies,
				       ov13855_link_freq_menu,
				       ARRAY_SIZE(ov13855_link_freq_menu),
				       &ov13855->link_freq_bitmap);

out_free:
	v4l2_fwnode_endpoint_free(&bus_cfg);

	return ret;
}

static int ov13855_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct ov13855 *ov13855 = to_ov13855(sd);
	unsigned int i;
	int ret;

	for (i = 0; i < OV13855_NUM_SUPPLIES; i++) {
		ret = regulator_enable(ov13855->supplies[i].consumer);
		if (ret)
			goto error_regulators;
	}

	ret = clk_prepare_enable(ov13855->xvclk);
	if (ret)
		goto error_regulators;

	usleep_range(1000, 2000);

	gpiod_set_value_cansleep(ov13855->powerdown_gpio, 0);
	gpiod_set_value_cansleep(ov13855->reset_gpio, 0);
	usleep_range(3000, 4000);

	return 0;

error_regulators:
	while (i--)
		regulator_disable(ov13855->supplies[i].consumer);

	return ret;
}

static int ov13855_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct ov13855 *ov13855 = to_ov13855(sd);
	unsigned int i;

	gpiod_set_value_cansleep(ov13855->reset_gpio, 1);
	gpiod_set_value_cansleep(ov13855->powerdown_gpio, 1);
	clk_disable_unprepare(ov13855->xvclk);

	for (i = OV13855_NUM_SUPPLIES; i--; )
		regulator_disable(ov13855->supplies[i].consumer);

	return 0;
}

static int ov13855_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct ov13855 *ov13855;
	unsigned long freq;
	unsigned int i;
	int ret;

	ov13855 = devm_kzalloc(dev, sizeof(*ov13855), GFP_KERNEL);
	if (!ov13855)
		return -ENOMEM;

	ov13855->dev = dev;
	v4l2_i2c_subdev_init(&ov13855->sd, client, &ov13855_subdev_ops);

	ov13855->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(ov13855->regmap))
		return dev_err_probe(dev, PTR_ERR(ov13855->regmap),
				     "failed to init CCI\n");

	ov13855->xvclk = devm_v4l2_sensor_clk_get(dev, NULL);
	if (IS_ERR(ov13855->xvclk))
		return dev_err_probe(dev, PTR_ERR(ov13855->xvclk),
				     "failed to get XVCLK\n");

	freq = clk_get_rate(ov13855->xvclk);
	if (freq != OV13855_XVCLK_FREQ_24MHZ)
		return dev_err_probe(dev, -EINVAL,
				     "XVCLK %lu Hz not supported\n", freq);

	ret = ov13855_check_hwcfg(ov13855);
	if (ret)
		return ret;

	ov13855->reset_gpio = devm_gpiod_get_optional(dev, "reset",
						      GPIOD_OUT_HIGH);
	if (IS_ERR(ov13855->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ov13855->reset_gpio),
				     "failed to get reset GPIO\n");

	ov13855->powerdown_gpio = devm_gpiod_get_optional(dev, "powerdown",
							  GPIOD_OUT_HIGH);
	if (IS_ERR(ov13855->powerdown_gpio))
		return dev_err_probe(dev, PTR_ERR(ov13855->powerdown_gpio),
				     "failed to get powerdown GPIO\n");

	for (i = 0; i < OV13855_NUM_SUPPLIES; i++)
		ov13855->supplies[i].supply = ov13855_supply_names[i];

	ret = devm_regulator_bulk_get(dev, OV13855_NUM_SUPPLIES,
				      ov13855->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get supplies\n");

	ret = ov13855_power_on(dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to power on\n");

	ret = ov13855_identify_sensor(ov13855);
	if (ret)
		goto error_power_off;

	ov13855->mode = ov13855_find_mode(ov13855, OV13855_ACTIVE_WIDTH,
					  OV13855_ACTIVE_HEIGHT);

	ret = ov13855_init_controls(ov13855);
	if (ret) {
		dev_err_probe(dev, ret, "failed to init controls\n");
		goto error_power_off;
	}

	ov13855->sd.state_lock = ov13855->ctrl_handler.lock;
	ov13855->sd.internal_ops = &ov13855_internal_ops;
	ov13855->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	ov13855->sd.entity.ops = &ov13855_entity_ops;
	ov13855->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	ov13855->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&ov13855->sd.entity, 1, &ov13855->pad);
	if (ret) {
		dev_err_probe(dev, ret, "failed to init media pads\n");
		goto error_free_ctrls;
	}

	ret = v4l2_subdev_init_finalize(&ov13855->sd);
	if (ret) {
		dev_err_probe(dev, ret, "failed to init subdev\n");
		goto error_media_cleanup;
	}

	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);

	ret = v4l2_async_register_subdev_sensor(&ov13855->sd);
	if (ret) {
		dev_err_probe(dev, ret, "failed to register subdev\n");
		goto error_subdev_cleanup;
	}

	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_idle(dev);

	return 0;

error_subdev_cleanup:
	v4l2_subdev_cleanup(&ov13855->sd);
	pm_runtime_disable(dev);
	pm_runtime_set_suspended(dev);
error_media_cleanup:
	media_entity_cleanup(&ov13855->sd.entity);
error_free_ctrls:
	v4l2_ctrl_handler_free(&ov13855->ctrl_handler);
error_power_off:
	ov13855_power_off(dev);

	return ret;
}

static void ov13855_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct ov13855 *ov13855 = to_ov13855(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&ov13855->ctrl_handler);

	pm_runtime_disable(ov13855->dev);
	if (!pm_runtime_status_suspended(ov13855->dev)) {
		ov13855_power_off(ov13855->dev);
		pm_runtime_set_suspended(ov13855->dev);
	}
}

static DEFINE_RUNTIME_DEV_PM_OPS(ov13855_pm_ops, ov13855_power_off,
				 ov13855_power_on, NULL);

static const struct of_device_id ov13855_of_match[] = {
	{ .compatible = "ovti,ov13855" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, ov13855_of_match);

static struct i2c_driver ov13855_i2c_driver = {
	.driver = {
		.name = "ov13855",
		.pm = pm_ptr(&ov13855_pm_ops),
		.of_match_table = ov13855_of_match,
	},
	.probe = ov13855_probe,
	.remove = ov13855_remove,
};
module_i2c_driver(ov13855_i2c_driver);

MODULE_AUTHOR("Santhosh <santhosh.user.why.red@gmail.com>");
MODULE_DESCRIPTION("OmniVision OV13855 image sensor driver");
MODULE_LICENSE("GPL");
