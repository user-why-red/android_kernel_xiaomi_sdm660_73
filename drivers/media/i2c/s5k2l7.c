// SPDX-License-Identifier: GPL-2.0
/*
 * Samsung S5K2L7 image sensor driver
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

#define S5K2L7_MCLK_FREQ_24MHZ		(24 * HZ_PER_MHZ)
#define S5K2L7_DATA_LANES		4

/* The pixel rate is the same in all modes */
#define S5K2L7_PIXEL_RATE		(960 * HZ_PER_MHZ)

/* Register map is similar to MIPI CCS compliant camera sensors */
#define S5K2L7_REG_CHIP_ID		CCI_REG16(0x0000)
#define S5K2L7_CHIP_ID			0x20c7

#define S5K2L7_REG_MODE_SELECT		CCI_REG8(0x0100)
#define S5K2L7_MODE_STANDBY		0x00
#define S5K2L7_MODE_STREAMING		0x01

#define S5K2L7_REG_ORIENTATION		CCI_REG8(0x0101)
#define S5K2L7_HFLIP			BIT(0)
#define S5K2L7_VFLIP			BIT(1)

#define S5K2L7_REG_EXPOSURE		CCI_REG16(0x0202)
#define S5K2L7_EXPOSURE_MIN		1
#define S5K2L7_EXPOSURE_STEP		1
#define S5K2L7_EXPOSURE_MARGIN		8

/* Analogue gain is code / 32, from 1x to 16x */
#define S5K2L7_REG_ANALOG_GAIN		CCI_REG16(0x0204)
#define S5K2L7_ANALOG_GAIN_MIN		32
#define S5K2L7_ANALOG_GAIN_MAX		512
#define S5K2L7_ANALOG_GAIN_STEP		1
#define S5K2L7_ANALOG_GAIN_DEFAULT	32

#define S5K2L7_REG_FRAME_LENGTH		CCI_REG16(0x0340)
#define S5K2L7_FRAME_LENGTH_MAX		0xfff5

/* Digital gain is code / 256, from 1x to 2x, with a register per colour */
#define S5K2L7_REG_DIGITAL_GAIN_GR	CCI_REG16(0x020e)
#define S5K2L7_REG_DIGITAL_GAIN_R	CCI_REG16(0x0210)
#define S5K2L7_REG_DIGITAL_GAIN_B	CCI_REG16(0x0212)
#define S5K2L7_REG_DIGITAL_GAIN_GB	CCI_REG16(0x0214)
#define S5K2L7_DIGITAL_GAIN_MIN		256
#define S5K2L7_DIGITAL_GAIN_MAX		512
#define S5K2L7_DIGITAL_GAIN_STEP	1
#define S5K2L7_DIGITAL_GAIN_DEFAULT	256

#define S5K2L7_REG_TEST_PATTERN		CCI_REG16(0x0600)
#define S5K2L7_TEST_PATTERN_OFF		0x0000
#define S5K2L7_TEST_PATTERN_COLOR_BARS	0x0002

#define S5K2L7_REG_RESET		CCI_REG16(0x6010)

/*
 * Each pixel has two photodiodes, which the registers for the readout window
 * count separately in horizontal direction. The rectangles here are in pixels.
 */
#define S5K2L7_NATIVE_WIDTH		4080
#define S5K2L7_NATIVE_HEIGHT		3040
#define S5K2L7_ACTIVE_LEFT		16
#define S5K2L7_ACTIVE_TOP		8
#define S5K2L7_ACTIVE_WIDTH		4032
#define S5K2L7_ACTIVE_HEIGHT		3024

#define to_s5k2l7(_sd)			container_of(_sd, struct s5k2l7, sd)

enum {
	S5K2L7_LINK_FREQ_666MHZ,
	S5K2L7_LINK_FREQ_451P5MHZ,
	S5K2L7_LINK_FREQ_351MHZ,
};

static const s64 s5k2l7_link_freq_menu[] = {
	[S5K2L7_LINK_FREQ_666MHZ] = 666 * HZ_PER_MHZ,
	[S5K2L7_LINK_FREQ_451P5MHZ] = 451500 * HZ_PER_KHZ,
	[S5K2L7_LINK_FREQ_351MHZ] = 351 * HZ_PER_MHZ,
};

/* Bayer order by flip, indexed by (vflip << 1) | hflip */
static const u32 s5k2l7_mbus_formats[] = {
	MEDIA_BUS_FMT_SGRBG10_1X10,	MEDIA_BUS_FMT_SRGGB10_1X10,
	MEDIA_BUS_FMT_SBGGR10_1X10,	MEDIA_BUS_FMT_SGBRG10_1X10,
};

static const char * const s5k2l7_test_pattern_menu[] = {
	"Disabled",
	"Colour bars",
};

/* In power up order */
static const char * const s5k2l7_supply_names[] = {
	"vdda",		/* Analogue power */
	"vddd",		/* Digital core power */
	"vddio",	/* Digital I/O power */
};

#define S5K2L7_NUM_SUPPLIES		ARRAY_SIZE(s5k2l7_supply_names)

struct s5k2l7_mode {
	u32 width;
	u32 height;
	u32 hts;			/* Line length in pixels */
	u32 vts;			/* Default frame length in lines */
	struct v4l2_rect crop;		/* Analogue crop in the pixel array */
	unsigned int link_freq_index;
	const struct cci_reg_sequence *llp_regs;	/* Shared by modes with this hts */
	unsigned int num_llp_regs;
	const struct cci_reg_sequence *regs;
	unsigned int num_regs;
};

struct s5k2l7 {
	struct device *dev;
	struct regmap *regmap;
	struct clk *mclk;
	struct gpio_desc *reset_gpio;
	struct regulator_bulk_data supplies[S5K2L7_NUM_SUPPLIES];

	struct v4l2_subdev sd;
	struct media_pad pad;

	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *hflip;
	struct v4l2_ctrl *vflip;

	/* Link frequencies from the firmware, as s5k2l7_link_freq_menu bits */
	unsigned long link_freq_bitmap;

	const struct s5k2l7_mode *mode;
};

/*
 * Registers in the 0x2000 page are written through a window in the tables:
 * 0x6028 takes the page, 0x602a the address and 0x6f12 the data. The address
 * moves on to the next register with each write of data.
 */

/* Written before the reset, as the vendor does */
static const struct cci_reg_sequence s5k2l7_init_regs[] = {
	{ CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0x0aac },
	{ CCI_REG16(0x6f12), 0x1420 },
	{ CCI_REG16(0x602a), 0x0aae },
	{ CCI_REG16(0x6f12), 0x0026 },
	{ CCI_REG16(0x602a), 0x0ab2 },
	{ CCI_REG16(0x6f12), 0x0090 },
	{ CCI_REG16(0x602a), 0x0ab6 },
	{ CCI_REG16(0x6f12), 0x1001 },
	{ CCI_REG16(0x602a), 0x0a44 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x0ac2 },
	{ CCI_REG16(0x6f12), 0x0002 },
	{ CCI_REG16(0x6028), 0x4000 },
	{ CCI_REG16(0x306c), 0x0001 },
};

static const struct cci_reg_sequence s5k2l7_reset_regs[] = {
	{ CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0xbbf4 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6028), 0x4000 },
	{ S5K2L7_REG_RESET, 0x0001 },
};

static const struct cci_reg_sequence s5k2l7_common_regs[] = {
	{ CCI_REG16(0x6214), 0x7970 },
	{ CCI_REG16(0x6218), 0x7150 },
	{ CCI_REG16(0xf466), 0x000c },
	{ CCI_REG16(0xf468), 0x000d },
	{ CCI_REG16(0xf488), 0x0008 },
	{ CCI_REG16(0xf414), 0x0007 },
	{ CCI_REG16(0xf416), 0x0004 },
	{ CCI_REG16(0x30c6), 0x0100 },
	{ CCI_REG16(0x30ca), 0x0300 },
	{ CCI_REG16(0x30c8), 0x05dc },
	{ CCI_REG16(0x6b36), 0x5200 },
	{ CCI_REG16(0x6b38), 0x0000 },
	{ CCI_REG16(0x0b04), 0x0101 },
	{ CCI_REG16(0x3094), 0x2800 },
	{ CCI_REG16(0x3096), 0x5400 },
	{ CCI_REG16(0x303e), 0x0000 },
	{ CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0x16c0 },
	{ CCI_REG16(0x6f12), 0x0046 },
	{ CCI_REG16(0x6f12), 0x0046 },
	{ CCI_REG16(0x602a), 0x09e4 },
	{ CCI_REG16(0x6f12), 0xf484 },
	{ CCI_REG16(0x602a), 0x16ba },
	{ CCI_REG16(0x6f12), 0x2608 },
	{ CCI_REG16(0x602a), 0x16be },
	{ CCI_REG16(0x6f12), 0x2608 },
	{ CCI_REG16(0x602a), 0x15f4 },
	{ CCI_REG16(0x6f12), 0x0001 },
	{ CCI_REG16(0x6f12), 0x0101 },
	{ CCI_REG16(0x602a), 0x1282 },
	{ CCI_REG16(0x6f12), 0x0013 },
	{ CCI_REG16(0x602a), 0x127a },
	{ CCI_REG16(0x6f12), 0x0009 },
	{ CCI_REG16(0x602a), 0x14c8 },
	{ CCI_REG16(0x6f12), 0x00be },
	{ CCI_REG16(0x602a), 0x15ee },
	{ CCI_REG16(0x6f12), 0x0107 },
	{ CCI_REG16(0x602a), 0x4c64 },
	{ CCI_REG16(0x6f12), 0x0101 },
	{ CCI_REG16(0x602a), 0x4c6a },
	{ CCI_REG16(0x6f12), 0x0011 },
	{ CCI_REG16(0x602a), 0x09a2 },
	{ CCI_REG16(0x6f12), 0x00f8 },
	{ CCI_REG16(0x6f12), 0x007f },
	{ CCI_REG16(0x6f12), 0x00ff },
	{ CCI_REG16(0x6f12), 0x0084 },
	{ CCI_REG16(0x602a), 0x09b0 },
	{ CCI_REG16(0x6f12), 0x0011 },
	{ CCI_REG16(0x6f12), 0x0013 },
	{ CCI_REG16(0x6f12), 0xd0d0 },
	{ CCI_REG16(0x6f12), 0x0011 },
	{ CCI_REG16(0x6f12), 0x0013 },
	{ CCI_REG16(0x6f12), 0xd8d0 },
	{ CCI_REG16(0x602a), 0x09da },
	{ CCI_REG16(0x6f12), 0x0004 },
	{ CCI_REG16(0x6f12), 0x000d },
	{ CCI_REG16(0x602a), 0x09e0 },
	{ CCI_REG16(0x6f12), 0x0004 },
	{ CCI_REG16(0x6f12), 0x000d },
	{ CCI_REG16(0x602a), 0x09e6 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0101 },
	{ CCI_REG16(0x6f12), 0xd004 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0101 },
	{ CCI_REG16(0x6f12), 0xd804 },
	{ CCI_REG16(0x602a), 0x0af4 },
	{ CCI_REG16(0x6f12), 0x0004 },
	{ CCI_REG16(0x602a), 0x4b2e },
	{ CCI_REG16(0x6f12), 0x00cc },
	{ CCI_REG16(0x602a), 0x4b60 },
	{ CCI_REG16(0x6f12), 0x0133 },
	{ CCI_REG16(0x602a), 0x4b92 },
	{ CCI_REG16(0x6f12), 0x00cc },
	{ CCI_REG16(0x602a), 0x4b56 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x4b88 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x4b4c },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x4b7e },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x4b42 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x4b74 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x15ec },
	{ CCI_REG16(0x6f12), 0x0001 },
	{ CCI_REG16(0x602a), 0x0aec },
	{ CCI_REG16(0x6f12), 0x0207 },
	{ CCI_REG16(0x602a), 0x0b02 },
	{ CCI_REG16(0x6f12), 0x0100 },
	{ CCI_REG16(0x602a), 0x0bd8 },
	{ CCI_REG16(0x6f12), 0x06e0 },
	{ CCI_REG16(0x602a), 0x357c },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x4040 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x4b04 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6028), 0x4000 },
	{ CCI_REG16(0x0380), 0x0001 },
	{ CCI_REG16(0x0384), 0x0001 },
	{ CCI_REG16(0x0400), 0x0000 },
	{ CCI_REG16(0x0404), 0x0010 },
	{ CCI_REG16(0x0114), 0x0300 },
	{ CCI_REG16(0x0110), 0x1002 },
	{ CCI_REG16(0x0136), 0x1800 },
	{ CCI_REG16(0x0304), 0x0006 },
	{ CCI_REG16(0x0306), 0x01e0 },
	{ CCI_REG16(0x0302), 0x0001 },
	{ CCI_REG16(0x0300), 0x0004 },
	{ CCI_REG16(0x030c), 0x0001 },
	{ CCI_REG16(0x030e), 0x0004 },
	{ CCI_REG16(0x030a), 0x0001 },
	{ CCI_REG16(0x0308), 0x0008 },
	{ CCI_REG16(0x021e), 0x0000 },
	{ CCI_REG16(0x3098), 0x0300 },
	{ CCI_REG16(0x30bc), 0x0131 },
	{ CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0x0990 },
	{ CCI_REG16(0x6f12), 0x0040 },
	{ CCI_REG16(0x602a), 0x2aa8 },
	{ CCI_REG16(0x6f12), 0x0001 },
	{ CCI_REG16(0x602a), 0x169c },
	{ CCI_REG16(0x6f12), 0x0028 },
	{ CCI_REG16(0x602a), 0x0c20 },
	{ CCI_REG16(0x6f12), 0x0361 },
	{ CCI_REG16(0x602a), 0x0d78 },
	{ CCI_REG16(0x6f12), 0x0361 },
	{ CCI_REG16(0x602a), 0x0d98 },
	{ CCI_REG16(0x6f12), 0x0361 },
	{ CCI_REG16(0x602a), 0x0da8 },
	{ CCI_REG16(0x6f12), 0x0361 },
	{ CCI_REG16(0x602a), 0x09f6 },
	{ CCI_REG16(0x6f12), 0xf41e },
	{ CCI_REG16(0x602a), 0x5694 },
	{ CCI_REG16(0x6f12), 0xffc0 },
	{ CCI_REG16(0x602a), 0x569c },
	{ CCI_REG16(0x6f12), 0x010a },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0240 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x56d8 },
	{ CCI_REG16(0x6f12), 0xffc0 },
	{ CCI_REG16(0x602a), 0x56e0 },
	{ CCI_REG16(0x6f12), 0x010a },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0240 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6028), 0x4000 },
};

/* Analogue timing for a line of 10160 pixel clocks */
static const struct cci_reg_sequence s5k2l7_llp_10160_regs[] = {
	{ CCI_REG16(0xf41e), 0x2180 },
	{ CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0x1604 },
	{ CCI_REG16(0x6f12), 0x0004 },
	{ CCI_REG16(0x602a), 0x16ce },
	{ CCI_REG16(0x6f12), 0x06c0 },
	{ CCI_REG16(0x6f12), 0x0101 },
	{ CCI_REG16(0x602a), 0x13aa },
	{ CCI_REG16(0x6f12), 0x02a0 },
	{ CCI_REG16(0x602a), 0x13a2 },
	{ CCI_REG16(0x6f12), 0x028c },
	{ CCI_REG16(0x602a), 0x139a },
	{ CCI_REG16(0x6f12), 0x0278 },
	{ CCI_REG16(0x602a), 0x1392 },
	{ CCI_REG16(0x6f12), 0x0264 },
	{ CCI_REG16(0x602a), 0x138a },
	{ CCI_REG16(0x6f12), 0x0250 },
	{ CCI_REG16(0x602a), 0x1382 },
	{ CCI_REG16(0x6f12), 0x023c },
	{ CCI_REG16(0x602a), 0x137a },
	{ CCI_REG16(0x6f12), 0x0228 },
	{ CCI_REG16(0x602a), 0x1372 },
	{ CCI_REG16(0x6f12), 0x0214 },
	{ CCI_REG16(0x602a), 0x136a },
	{ CCI_REG16(0x6f12), 0x0200 },
	{ CCI_REG16(0x602a), 0x1362 },
	{ CCI_REG16(0x6f12), 0x01ec },
	{ CCI_REG16(0x602a), 0x135a },
	{ CCI_REG16(0x6f12), 0x01d8 },
	{ CCI_REG16(0x602a), 0x1352 },
	{ CCI_REG16(0x6f12), 0x01c4 },
	{ CCI_REG16(0x602a), 0x134a },
	{ CCI_REG16(0x6f12), 0x01b0 },
	{ CCI_REG16(0x602a), 0x1342 },
	{ CCI_REG16(0x6f12), 0x029b },
	{ CCI_REG16(0x602a), 0x133a },
	{ CCI_REG16(0x6f12), 0x0291 },
	{ CCI_REG16(0x602a), 0x1332 },
	{ CCI_REG16(0x6f12), 0x0287 },
	{ CCI_REG16(0x602a), 0x132a },
	{ CCI_REG16(0x6f12), 0x027d },
	{ CCI_REG16(0x602a), 0x1322 },
	{ CCI_REG16(0x6f12), 0x0273 },
	{ CCI_REG16(0x602a), 0x131a },
	{ CCI_REG16(0x6f12), 0x0269 },
	{ CCI_REG16(0x602a), 0x1312 },
	{ CCI_REG16(0x6f12), 0x025f },
	{ CCI_REG16(0x602a), 0x130a },
	{ CCI_REG16(0x6f12), 0x0255 },
	{ CCI_REG16(0x602a), 0x1302 },
	{ CCI_REG16(0x6f12), 0x024b },
	{ CCI_REG16(0x602a), 0x12fa },
	{ CCI_REG16(0x6f12), 0x0241 },
	{ CCI_REG16(0x602a), 0x12f2 },
	{ CCI_REG16(0x6f12), 0x0237 },
	{ CCI_REG16(0x602a), 0x12ea },
	{ CCI_REG16(0x6f12), 0x022d },
	{ CCI_REG16(0x602a), 0x12e2 },
	{ CCI_REG16(0x6f12), 0x0223 },
	{ CCI_REG16(0x602a), 0x12da },
	{ CCI_REG16(0x6f12), 0x0219 },
	{ CCI_REG16(0x602a), 0x12d2 },
	{ CCI_REG16(0x6f12), 0x020f },
	{ CCI_REG16(0x602a), 0x12ca },
	{ CCI_REG16(0x6f12), 0x0205 },
	{ CCI_REG16(0x602a), 0x12c2 },
	{ CCI_REG16(0x6f12), 0x01fb },
	{ CCI_REG16(0x602a), 0x12ba },
	{ CCI_REG16(0x6f12), 0x01f1 },
	{ CCI_REG16(0x602a), 0x12b2 },
	{ CCI_REG16(0x6f12), 0x01e7 },
	{ CCI_REG16(0x602a), 0x12aa },
	{ CCI_REG16(0x6f12), 0x01dd },
	{ CCI_REG16(0x602a), 0x12a2 },
	{ CCI_REG16(0x6f12), 0x01d3 },
	{ CCI_REG16(0x602a), 0x129a },
	{ CCI_REG16(0x6f12), 0x01c9 },
	{ CCI_REG16(0x602a), 0x1292 },
	{ CCI_REG16(0x6f12), 0x01bf },
	{ CCI_REG16(0x602a), 0x128a },
	{ CCI_REG16(0x6f12), 0x01b5 },
	{ CCI_REG16(0x602a), 0x11e2 },
	{ CCI_REG16(0x6f12), 0x0258 },
	{ CCI_REG16(0x602a), 0x0c32 },
	{ CCI_REG16(0x6f12), 0x000a },
	{ CCI_REG16(0x602a), 0x09f2 },
	{ CCI_REG16(0x6f12), 0x0180 },
	{ CCI_REG16(0x6f12), 0x2180 },
	{ CCI_REG16(0x602a), 0x0b06 },
	{ CCI_REG16(0x6f12), 0x0800 },
	{ CCI_REG16(0x6028), 0x4000 },
};

/* Analogue timing for a line of 7776 pixel clocks */
static const struct cci_reg_sequence s5k2l7_llp_7776_regs[] = {
	{ CCI_REG16(0xf41e), 0x2100 },
	{ CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0x1604 },
	{ CCI_REG16(0x6f12), 0x0104 },
	{ CCI_REG16(0x602a), 0x16ce },
	{ CCI_REG16(0x6f12), 0x0800 },
	{ CCI_REG16(0x6f12), 0x0201 },
	{ CCI_REG16(0x602a), 0x13aa },
	{ CCI_REG16(0x6f12), 0x0214 },
	{ CCI_REG16(0x602a), 0x13a2 },
	{ CCI_REG16(0x6f12), 0x0200 },
	{ CCI_REG16(0x602a), 0x139a },
	{ CCI_REG16(0x6f12), 0x01ec },
	{ CCI_REG16(0x602a), 0x1392 },
	{ CCI_REG16(0x6f12), 0x01d8 },
	{ CCI_REG16(0x602a), 0x138a },
	{ CCI_REG16(0x6f12), 0x01c4 },
	{ CCI_REG16(0x602a), 0x1382 },
	{ CCI_REG16(0x6f12), 0x01b0 },
	{ CCI_REG16(0x602a), 0x137a },
	{ CCI_REG16(0x6f12), 0x019c },
	{ CCI_REG16(0x602a), 0x1372 },
	{ CCI_REG16(0x6f12), 0x0188 },
	{ CCI_REG16(0x602a), 0x136a },
	{ CCI_REG16(0x6f12), 0x0174 },
	{ CCI_REG16(0x602a), 0x1362 },
	{ CCI_REG16(0x6f12), 0x0160 },
	{ CCI_REG16(0x602a), 0x135a },
	{ CCI_REG16(0x6f12), 0x014c },
	{ CCI_REG16(0x602a), 0x1352 },
	{ CCI_REG16(0x6f12), 0x0138 },
	{ CCI_REG16(0x602a), 0x134a },
	{ CCI_REG16(0x6f12), 0x0124 },
	{ CCI_REG16(0x602a), 0x1342 },
	{ CCI_REG16(0x6f12), 0x020f },
	{ CCI_REG16(0x602a), 0x133a },
	{ CCI_REG16(0x6f12), 0x0205 },
	{ CCI_REG16(0x602a), 0x1332 },
	{ CCI_REG16(0x6f12), 0x01fb },
	{ CCI_REG16(0x602a), 0x132a },
	{ CCI_REG16(0x6f12), 0x01f1 },
	{ CCI_REG16(0x602a), 0x1322 },
	{ CCI_REG16(0x6f12), 0x01e7 },
	{ CCI_REG16(0x602a), 0x131a },
	{ CCI_REG16(0x6f12), 0x01dd },
	{ CCI_REG16(0x602a), 0x1312 },
	{ CCI_REG16(0x6f12), 0x01d3 },
	{ CCI_REG16(0x602a), 0x130a },
	{ CCI_REG16(0x6f12), 0x01c9 },
	{ CCI_REG16(0x602a), 0x1302 },
	{ CCI_REG16(0x6f12), 0x01bf },
	{ CCI_REG16(0x602a), 0x12fa },
	{ CCI_REG16(0x6f12), 0x01b5 },
	{ CCI_REG16(0x602a), 0x12f2 },
	{ CCI_REG16(0x6f12), 0x01ab },
	{ CCI_REG16(0x602a), 0x12ea },
	{ CCI_REG16(0x6f12), 0x01a1 },
	{ CCI_REG16(0x602a), 0x12e2 },
	{ CCI_REG16(0x6f12), 0x0197 },
	{ CCI_REG16(0x602a), 0x12da },
	{ CCI_REG16(0x6f12), 0x018d },
	{ CCI_REG16(0x602a), 0x12d2 },
	{ CCI_REG16(0x6f12), 0x0183 },
	{ CCI_REG16(0x602a), 0x12ca },
	{ CCI_REG16(0x6f12), 0x0179 },
	{ CCI_REG16(0x602a), 0x12c2 },
	{ CCI_REG16(0x6f12), 0x016f },
	{ CCI_REG16(0x602a), 0x12ba },
	{ CCI_REG16(0x6f12), 0x0165 },
	{ CCI_REG16(0x602a), 0x12b2 },
	{ CCI_REG16(0x6f12), 0x015b },
	{ CCI_REG16(0x602a), 0x12aa },
	{ CCI_REG16(0x6f12), 0x0151 },
	{ CCI_REG16(0x602a), 0x12a2 },
	{ CCI_REG16(0x6f12), 0x0147 },
	{ CCI_REG16(0x602a), 0x129a },
	{ CCI_REG16(0x6f12), 0x013d },
	{ CCI_REG16(0x602a), 0x1292 },
	{ CCI_REG16(0x6f12), 0x0133 },
	{ CCI_REG16(0x602a), 0x128a },
	{ CCI_REG16(0x6f12), 0x0129 },
	{ CCI_REG16(0x602a), 0x11e2 },
	{ CCI_REG16(0x6f12), 0x022c },
	{ CCI_REG16(0x602a), 0x0c32 },
	{ CCI_REG16(0x6f12), 0x0009 },
	{ CCI_REG16(0x602a), 0x09f2 },
	{ CCI_REG16(0x6f12), 0x0100 },
	{ CCI_REG16(0x6f12), 0x2100 },
	{ CCI_REG16(0x602a), 0x0b06 },
	{ CCI_REG16(0x6f12), 0x1000 },
	{ CCI_REG16(0x6028), 0x4000 },
};

static const struct cci_reg_sequence s5k2l7_4032x3024_regs[] = {
	{ CCI_REG16(0x0344), 0x0000 },
	{ CCI_REG16(0x0346), 0x0000 },
	{ CCI_REG16(0x0348), 0x1fbf },
	{ CCI_REG16(0x034a), 0x0bdf },
	{ CCI_REG16(0x034c), 0x0fc0 },
	{ CCI_REG16(0x034e), 0x0bd0 },
	{ CCI_REG16(0x0408), 0x0010 },
	{ CCI_REG16(0x040a), 0x0008 },
	{ CCI_REG16(0x0900), 0x0011 },
	{ CCI_REG16(0x0382), 0x0001 },
	{ CCI_REG16(0x0386), 0x0001 },
	{ CCI_REG16(0x3060), 0x0000 },
	{ CCI_REG16(0x0310), 0x00de },
	{ CCI_REG16(0x0312), 0x0000 },
	{ CCI_REG16(0x0342), 0x27b0 },
	{ CCI_REG16(0x0340), 0x0c5a },
	{ CCI_REG16(0x309a), 0x0102 },
	{ CCI_REG16(0x30a6), 0x0010 },
	{ CCI_REG16(0x30a8), 0x0002 },
	{ CCI_REG16(0x30aa), 0x0fc0 },
	{ CCI_REG16(0x30ac), 0x02f4 },
	{ CCI_REG16(0x30a0), 0x0000 },
	{ CCI_REG16(0x30a4), 0x0000 },
	{ CCI_REG16(0x6a0c), 0xffff },
	{ CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0x0af8 },
	{ CCI_REG16(0x6f12), 0x0004 },
	{ CCI_REG16(0x602a), 0x27b8 },
	{ CCI_REG16(0x6f12), 0x0100 },
	{ CCI_REG16(0x602a), 0x1698 },
	{ CCI_REG16(0x6f12), 0x00a2 },
	{ CCI_REG16(0x602a), 0x169e },
	{ CCI_REG16(0x6f12), 0x0030 },
	{ CCI_REG16(0x6f12), 0x0c18 },
	{ CCI_REG16(0x6f12), 0x0c18 },
	{ CCI_REG16(0x6f12), 0x0c28 },
	{ CCI_REG16(0x6f12), 0x0c28 },
	{ CCI_REG16(0x6f12), 0x0c20 },
	{ CCI_REG16(0x6f12), 0x0c20 },
	{ CCI_REG16(0x6f12), 0x0c30 },
	{ CCI_REG16(0x6f12), 0x0c30 },
	{ CCI_REG16(0x602a), 0x16c6 },
	{ CCI_REG16(0x6f12), 0x122f },
	{ CCI_REG16(0x6f12), 0x4328 },
	{ CCI_REG16(0x602a), 0x14ca },
	{ CCI_REG16(0x6f12), 0x0096 },
	{ CCI_REG16(0x602a), 0x0b16 },
	{ CCI_REG16(0x6f12), 0x0200 },
	{ CCI_REG16(0x602a), 0x0ae4 },
	{ CCI_REG16(0x6f12), 0x0fe0 },
	{ CCI_REG16(0x602a), 0x29e6 },
	{ CCI_REG16(0x6f12), 0x0fe0 },
	{ CCI_REG16(0x602a), 0x29f0 },
	{ CCI_REG16(0x6f12), 0x0fe0 },
	{ CCI_REG16(0x602a), 0x2966 },
	{ CCI_REG16(0x6f12), 0x0fe0 },
	{ CCI_REG16(0x602a), 0x29a6 },
	{ CCI_REG16(0x6f12), 0x0fe0 },
	{ CCI_REG16(0x602a), 0x2970 },
	{ CCI_REG16(0x6f12), 0x0fe0 },
	{ CCI_REG16(0x602a), 0x29b0 },
	{ CCI_REG16(0x6f12), 0x0fe0 },
	{ CCI_REG16(0x602a), 0x0ae6 },
	{ CCI_REG16(0x6f12), 0x0be0 },
	{ CCI_REG16(0x602a), 0x29e8 },
	{ CCI_REG16(0x6f12), 0x0be0 },
	{ CCI_REG16(0x602a), 0x29f2 },
	{ CCI_REG16(0x6f12), 0x0be0 },
	{ CCI_REG16(0x602a), 0x2968 },
	{ CCI_REG16(0x6f12), 0x0be0 },
	{ CCI_REG16(0x602a), 0x29a8 },
	{ CCI_REG16(0x6f12), 0x0be0 },
	{ CCI_REG16(0x602a), 0x2972 },
	{ CCI_REG16(0x6f12), 0x0be0 },
	{ CCI_REG16(0x602a), 0x29b2 },
	{ CCI_REG16(0x6f12), 0x0be0 },
	{ CCI_REG16(0x602a), 0x0bb0 },
	{ CCI_REG16(0x6f12), 0x0800 },
	{ CCI_REG16(0x602a), 0x0b62 },
	{ CCI_REG16(0x6f12), 0x0142 },
	{ CCI_REG16(0x602a), 0x5160 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6028), 0x4000 },
};

static const struct cci_reg_sequence s5k2l7_4032x2272_regs[] = {
	{ CCI_REG16(0x0344), 0x0000 },
	{ CCI_REG16(0x0346), 0x0170 },
	{ CCI_REG16(0x0348), 0x1fbf },
	{ CCI_REG16(0x034a), 0x0a5f },
	{ CCI_REG16(0x034c), 0x0fc0 },
	{ CCI_REG16(0x034e), 0x08e0 },
	{ CCI_REG16(0x0408), 0x0010 },
	{ CCI_REG16(0x040a), 0x0008 },
	{ CCI_REG16(0x0900), 0x0011 },
	{ CCI_REG16(0x0382), 0x0001 },
	{ CCI_REG16(0x0386), 0x0001 },
	{ CCI_REG16(0x3060), 0x0000 },
	{ CCI_REG16(0x0310), 0x00de },
	{ CCI_REG16(0x0312), 0x0000 },
	{ CCI_REG16(0x0342), 0x27b0 },
	{ CCI_REG16(0x0340), 0x0c4d },
	{ CCI_REG16(0x309a), 0x0102 },
	{ CCI_REG16(0x309c), 0x0011 },
	{ CCI_REG16(0x30a6), 0x0010 },
	{ CCI_REG16(0x30a8), 0x0002 },
	{ CCI_REG16(0x30aa), 0x0fc0 },
	{ CCI_REG16(0x30ac), 0x0238 },
	{ CCI_REG16(0x30a0), 0x0000 },
	{ CCI_REG16(0x30a4), 0x0000 },
	{ CCI_REG16(0x6a0c), 0xffff },
	{ CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0x0af8 },
	{ CCI_REG16(0x6f12), 0x0004 },
	{ CCI_REG16(0x602a), 0x27b8 },
	{ CCI_REG16(0x6f12), 0x0100 },
	{ CCI_REG16(0x602a), 0x1698 },
	{ CCI_REG16(0x6f12), 0x00a2 },
	{ CCI_REG16(0x602a), 0x169e },
	{ CCI_REG16(0x6f12), 0x0030 },
	{ CCI_REG16(0x6f12), 0x0c18 },
	{ CCI_REG16(0x6f12), 0x0c18 },
	{ CCI_REG16(0x6f12), 0x0c28 },
	{ CCI_REG16(0x6f12), 0x0c28 },
	{ CCI_REG16(0x6f12), 0x0c20 },
	{ CCI_REG16(0x6f12), 0x0c20 },
	{ CCI_REG16(0x6f12), 0x0c30 },
	{ CCI_REG16(0x6f12), 0x0c30 },
	{ CCI_REG16(0x602a), 0x16c6 },
	{ CCI_REG16(0x6f12), 0x122f },
	{ CCI_REG16(0x6f12), 0x4328 },
	{ CCI_REG16(0x602a), 0x14ca },
	{ CCI_REG16(0x6f12), 0x0096 },
	{ CCI_REG16(0x602a), 0x0b16 },
	{ CCI_REG16(0x6f12), 0x0200 },
	{ CCI_REG16(0x602a), 0x0ae4 },
	{ CCI_REG16(0x6f12), 0x0fe0 },
	{ CCI_REG16(0x602a), 0x29e6 },
	{ CCI_REG16(0x6f12), 0x0fe0 },
	{ CCI_REG16(0x602a), 0x29f0 },
	{ CCI_REG16(0x6f12), 0x0fe0 },
	{ CCI_REG16(0x602a), 0x2966 },
	{ CCI_REG16(0x6f12), 0x0fe0 },
	{ CCI_REG16(0x602a), 0x29a6 },
	{ CCI_REG16(0x6f12), 0x0fe0 },
	{ CCI_REG16(0x602a), 0x2970 },
	{ CCI_REG16(0x6f12), 0x0fe0 },
	{ CCI_REG16(0x602a), 0x29b0 },
	{ CCI_REG16(0x6f12), 0x0fe0 },
	{ CCI_REG16(0x602a), 0x0ae6 },
	{ CCI_REG16(0x6f12), 0x0bd0 },
	{ CCI_REG16(0x602a), 0x29e8 },
	{ CCI_REG16(0x6f12), 0x0bd0 },
	{ CCI_REG16(0x602a), 0x29f2 },
	{ CCI_REG16(0x6f12), 0x0bd0 },
	{ CCI_REG16(0x602a), 0x2968 },
	{ CCI_REG16(0x6f12), 0x0bd0 },
	{ CCI_REG16(0x602a), 0x29a8 },
	{ CCI_REG16(0x6f12), 0x0bd0 },
	{ CCI_REG16(0x602a), 0x2972 },
	{ CCI_REG16(0x6f12), 0x0bd0 },
	{ CCI_REG16(0x602a), 0x29b2 },
	{ CCI_REG16(0x6f12), 0x0bd0 },
	{ CCI_REG16(0x602a), 0x0bb0 },
	{ CCI_REG16(0x6f12), 0x0800 },
	{ CCI_REG16(0x602a), 0x0b62 },
	{ CCI_REG16(0x6f12), 0x0142 },
	{ CCI_REG16(0x602a), 0x5160 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6028), 0x4000 },
};

static const struct cci_reg_sequence s5k2l7_2752x2064_regs[] = {
	{ CCI_REG16(0x0344), 0x04e0 },
	{ CCI_REG16(0x0346), 0x01d8 },
	{ CCI_REG16(0x0348), 0x1a9f },
	{ CCI_REG16(0x034a), 0x09f7 },
	{ CCI_REG16(0x034c), 0x0ac0 },
	{ CCI_REG16(0x034e), 0x0810 },
	{ CCI_REG16(0x0408), 0x0010 },
	{ CCI_REG16(0x040a), 0x0008 },
	{ CCI_REG16(0x0900), 0x0011 },
	{ CCI_REG16(0x0382), 0x0001 },
	{ CCI_REG16(0x0386), 0x0001 },
	{ CCI_REG16(0x3060), 0x0000 },
	{ CCI_REG16(0x0310), 0x00de },
	{ CCI_REG16(0x0312), 0x0000 },
	{ CCI_REG16(0x0342), 0x27b0 },
	{ CCI_REG16(0x0340), 0x0c5a },
	{ CCI_REG16(0x309a), 0x0102 },
	{ CCI_REG16(0x30a6), 0x0010 },
	{ CCI_REG16(0x30a8), 0x0002 },
	{ CCI_REG16(0x30aa), 0x0ac0 },
	{ CCI_REG16(0x30ac), 0x0204 },
	{ CCI_REG16(0x30a0), 0x0000 },
	{ CCI_REG16(0x30a4), 0x0000 },
	{ CCI_REG16(0x6a0c), 0xffff },
	{ CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0x0af8 },
	{ CCI_REG16(0x6f12), 0x0004 },
	{ CCI_REG16(0x602a), 0x27b8 },
	{ CCI_REG16(0x6f12), 0x0100 },
	{ CCI_REG16(0x602a), 0x1698 },
	{ CCI_REG16(0x6f12), 0x00a2 },
	{ CCI_REG16(0x602a), 0x169e },
	{ CCI_REG16(0x6f12), 0x0030 },
	{ CCI_REG16(0x6f12), 0x0c18 },
	{ CCI_REG16(0x6f12), 0x0c18 },
	{ CCI_REG16(0x6f12), 0x0c28 },
	{ CCI_REG16(0x6f12), 0x0c28 },
	{ CCI_REG16(0x6f12), 0x0c20 },
	{ CCI_REG16(0x6f12), 0x0c20 },
	{ CCI_REG16(0x6f12), 0x0c30 },
	{ CCI_REG16(0x6f12), 0x0c30 },
	{ CCI_REG16(0x602a), 0x16c6 },
	{ CCI_REG16(0x6f12), 0x122f },
	{ CCI_REG16(0x6f12), 0x4328 },
	{ CCI_REG16(0x602a), 0x14ca },
	{ CCI_REG16(0x6f12), 0x0096 },
	{ CCI_REG16(0x602a), 0x0b16 },
	{ CCI_REG16(0x6f12), 0x0200 },
	{ CCI_REG16(0x602a), 0x0ae4 },
	{ CCI_REG16(0x6f12), 0x0fc0 },
	{ CCI_REG16(0x602a), 0x29e6 },
	{ CCI_REG16(0x6f12), 0x0fc0 },
	{ CCI_REG16(0x602a), 0x29f0 },
	{ CCI_REG16(0x6f12), 0x0fc0 },
	{ CCI_REG16(0x602a), 0x2966 },
	{ CCI_REG16(0x6f12), 0x0fc0 },
	{ CCI_REG16(0x602a), 0x29a6 },
	{ CCI_REG16(0x6f12), 0x0fc0 },
	{ CCI_REG16(0x602a), 0x2970 },
	{ CCI_REG16(0x6f12), 0x0fc0 },
	{ CCI_REG16(0x602a), 0x29b0 },
	{ CCI_REG16(0x6f12), 0x0fc0 },
	{ CCI_REG16(0x602a), 0x0ae6 },
	{ CCI_REG16(0x6f12), 0x0bd0 },
	{ CCI_REG16(0x602a), 0x29e8 },
	{ CCI_REG16(0x6f12), 0x0bd0 },
	{ CCI_REG16(0x602a), 0x29f2 },
	{ CCI_REG16(0x6f12), 0x0bd0 },
	{ CCI_REG16(0x602a), 0x2968 },
	{ CCI_REG16(0x6f12), 0x0bd0 },
	{ CCI_REG16(0x602a), 0x29a8 },
	{ CCI_REG16(0x6f12), 0x0bd0 },
	{ CCI_REG16(0x602a), 0x2972 },
	{ CCI_REG16(0x6f12), 0x0bd0 },
	{ CCI_REG16(0x602a), 0x29b2 },
	{ CCI_REG16(0x6f12), 0x0bd0 },
	{ CCI_REG16(0x602a), 0x0bb0 },
	{ CCI_REG16(0x6f12), 0x0800 },
	{ CCI_REG16(0x602a), 0x0b62 },
	{ CCI_REG16(0x6f12), 0x00ee },
	{ CCI_REG16(0x602a), 0x5160 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6028), 0x4000 },
};

static const struct cci_reg_sequence s5k2l7_2016x1512_regs[] = {
	{ CCI_REG16(0x0344), 0x0000 },
	{ CCI_REG16(0x0346), 0x0000 },
	{ CCI_REG16(0x0348), 0x1fbf },
	{ CCI_REG16(0x034a), 0x0bdf },
	{ CCI_REG16(0x034c), 0x07e0 },
	{ CCI_REG16(0x034e), 0x05e8 },
	{ CCI_REG16(0x0408), 0x0008 },
	{ CCI_REG16(0x040a), 0x0004 },
	{ CCI_REG16(0x0900), 0x0122 },
	{ CCI_REG16(0x0382), 0x0003 },
	{ CCI_REG16(0x0386), 0x0003 },
	{ CCI_REG16(0x3060), 0x0000 },
	{ CCI_REG16(0x0310), 0x00ea },
	{ CCI_REG16(0x0312), 0x0001 },
	{ CCI_REG16(0x0342), 0x27b0 },
	{ CCI_REG16(0x0340), 0x0c4d },
	{ CCI_REG16(0x309a), 0x0000 },
	{ CCI_REG16(0x309c), 0x0011 },
	{ CCI_REG16(0x30a6), 0x0008 },
	{ CCI_REG16(0x30a8), 0x0000 },
	{ CCI_REG16(0x30aa), 0x07e0 },
	{ CCI_REG16(0x30ac), 0x0000 },
	{ CCI_REG16(0x30a0), 0x0001 },
	{ CCI_REG16(0x30a4), 0x017a },
	{ CCI_REG16(0x6a0c), 0xffff },
	{ CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0x0af8 },
	{ CCI_REG16(0x6f12), 0x0008 },
	{ CCI_REG16(0x602a), 0x27b8 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x1698 },
	{ CCI_REG16(0x6f12), 0x00a0 },
	{ CCI_REG16(0x602a), 0x169e },
	{ CCI_REG16(0x6f12), 0x0030 },
	{ CCI_REG16(0x6f12), 0x0c18 },
	{ CCI_REG16(0x6f12), 0x0c18 },
	{ CCI_REG16(0x6f12), 0x0c28 },
	{ CCI_REG16(0x6f12), 0x0c28 },
	{ CCI_REG16(0x6f12), 0x0c20 },
	{ CCI_REG16(0x6f12), 0x0c20 },
	{ CCI_REG16(0x6f12), 0x0c30 },
	{ CCI_REG16(0x6f12), 0x0c30 },
	{ CCI_REG16(0x602a), 0x16c6 },
	{ CCI_REG16(0x6f12), 0x12af },
	{ CCI_REG16(0x6f12), 0x0328 },
	{ CCI_REG16(0x602a), 0x14ca },
	{ CCI_REG16(0x6f12), 0x0096 },
	{ CCI_REG16(0x602a), 0x0b16 },
	{ CCI_REG16(0x6f12), 0x0100 },
	{ CCI_REG16(0x602a), 0x0ae4 },
	{ CCI_REG16(0x6f12), 0x0fe0 },
	{ CCI_REG16(0x602a), 0x29e6 },
	{ CCI_REG16(0x6f12), 0x0fe0 },
	{ CCI_REG16(0x602a), 0x29f0 },
	{ CCI_REG16(0x6f12), 0x0fe0 },
	{ CCI_REG16(0x602a), 0x2966 },
	{ CCI_REG16(0x6f12), 0x0fe0 },
	{ CCI_REG16(0x602a), 0x29a6 },
	{ CCI_REG16(0x6f12), 0x0fe0 },
	{ CCI_REG16(0x602a), 0x2970 },
	{ CCI_REG16(0x6f12), 0x0fe0 },
	{ CCI_REG16(0x602a), 0x29b0 },
	{ CCI_REG16(0x6f12), 0x0fe0 },
	{ CCI_REG16(0x602a), 0x0ae6 },
	{ CCI_REG16(0x6f12), 0x0be0 },
	{ CCI_REG16(0x602a), 0x29e8 },
	{ CCI_REG16(0x6f12), 0x0be0 },
	{ CCI_REG16(0x602a), 0x29f2 },
	{ CCI_REG16(0x6f12), 0x0be0 },
	{ CCI_REG16(0x602a), 0x2968 },
	{ CCI_REG16(0x6f12), 0x0be0 },
	{ CCI_REG16(0x602a), 0x29a8 },
	{ CCI_REG16(0x6f12), 0x0be0 },
	{ CCI_REG16(0x602a), 0x2972 },
	{ CCI_REG16(0x6f12), 0x0be0 },
	{ CCI_REG16(0x602a), 0x29b2 },
	{ CCI_REG16(0x6f12), 0x0be0 },
	{ CCI_REG16(0x602a), 0x0bb0 },
	{ CCI_REG16(0x6f12), 0x0800 },
	{ CCI_REG16(0x602a), 0x0b62 },
	{ CCI_REG16(0x6f12), 0x0166 },
	{ CCI_REG16(0x602a), 0x5160 },
	{ CCI_REG16(0x6f12), 0x0100 },
	{ CCI_REG16(0x6028), 0x4000 },
};

static const struct cci_reg_sequence s5k2l7_2016x1136_60fps_regs[] = {
	{ CCI_REG16(0x0344), 0x0000 },
	{ CCI_REG16(0x0346), 0x0170 },
	{ CCI_REG16(0x0348), 0x1fbf },
	{ CCI_REG16(0x034a), 0x0a5f },
	{ CCI_REG16(0x034c), 0x07e0 },
	{ CCI_REG16(0x034e), 0x0470 },
	{ CCI_REG16(0x0408), 0x0008 },
	{ CCI_REG16(0x040a), 0x0004 },
	{ CCI_REG16(0x0900), 0x0122 },
	{ CCI_REG16(0x0382), 0x0003 },
	{ CCI_REG16(0x0386), 0x0003 },
	{ CCI_REG16(0x3060), 0x0000 },
	{ CCI_REG16(0x0310), 0x00ea },
	{ CCI_REG16(0x0312), 0x0001 },
	{ CCI_REG16(0x0342), 0x27b0 },
	{ CCI_REG16(0x0340), 0x0626 },
	{ CCI_REG16(0x309a), 0x0000 },
	{ CCI_REG16(0x309c), 0x0011 },
	{ CCI_REG16(0x30a6), 0x0008 },
	{ CCI_REG16(0x30a8), 0x0000 },
	{ CCI_REG16(0x30aa), 0x07e0 },
	{ CCI_REG16(0x30ac), 0x0000 },
	{ CCI_REG16(0x30a0), 0x0001 },
	{ CCI_REG16(0x30a4), 0x011c },
	{ CCI_REG16(0x6a0c), 0xffff },
	{ CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0x0af8 },
	{ CCI_REG16(0x6f12), 0x0008 },
	{ CCI_REG16(0x602a), 0x27b8 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x1698 },
	{ CCI_REG16(0x6f12), 0x00a0 },
	{ CCI_REG16(0x602a), 0x169e },
	{ CCI_REG16(0x6f12), 0x0030 },
	{ CCI_REG16(0x6f12), 0x0c18 },
	{ CCI_REG16(0x6f12), 0x0c18 },
	{ CCI_REG16(0x6f12), 0x0c28 },
	{ CCI_REG16(0x6f12), 0x0c28 },
	{ CCI_REG16(0x6f12), 0x0c20 },
	{ CCI_REG16(0x6f12), 0x0c20 },
	{ CCI_REG16(0x6f12), 0x0c30 },
	{ CCI_REG16(0x6f12), 0x0c30 },
	{ CCI_REG16(0x602a), 0x16c6 },
	{ CCI_REG16(0x6f12), 0x12af },
	{ CCI_REG16(0x6f12), 0x0328 },
	{ CCI_REG16(0x602a), 0x14ca },
	{ CCI_REG16(0x6f12), 0x0096 },
	{ CCI_REG16(0x602a), 0x0b16 },
	{ CCI_REG16(0x6f12), 0x0100 },
	{ CCI_REG16(0x602a), 0x0ae4 },
	{ CCI_REG16(0x6f12), 0x0fe0 },
	{ CCI_REG16(0x602a), 0x29e6 },
	{ CCI_REG16(0x6f12), 0x0fe0 },
	{ CCI_REG16(0x602a), 0x29f0 },
	{ CCI_REG16(0x6f12), 0x0fe0 },
	{ CCI_REG16(0x602a), 0x2966 },
	{ CCI_REG16(0x6f12), 0x0fe0 },
	{ CCI_REG16(0x602a), 0x29a6 },
	{ CCI_REG16(0x6f12), 0x0fe0 },
	{ CCI_REG16(0x602a), 0x2970 },
	{ CCI_REG16(0x6f12), 0x0fe0 },
	{ CCI_REG16(0x602a), 0x29b0 },
	{ CCI_REG16(0x6f12), 0x0fe0 },
	{ CCI_REG16(0x602a), 0x0ae6 },
	{ CCI_REG16(0x6f12), 0x0bd0 },
	{ CCI_REG16(0x602a), 0x29e8 },
	{ CCI_REG16(0x6f12), 0x0bd0 },
	{ CCI_REG16(0x602a), 0x29f2 },
	{ CCI_REG16(0x6f12), 0x0bd0 },
	{ CCI_REG16(0x602a), 0x2968 },
	{ CCI_REG16(0x6f12), 0x0bd0 },
	{ CCI_REG16(0x602a), 0x29a8 },
	{ CCI_REG16(0x6f12), 0x0bd0 },
	{ CCI_REG16(0x602a), 0x2972 },
	{ CCI_REG16(0x6f12), 0x0bd0 },
	{ CCI_REG16(0x602a), 0x29b2 },
	{ CCI_REG16(0x6f12), 0x0bd0 },
	{ CCI_REG16(0x602a), 0x0bb0 },
	{ CCI_REG16(0x6f12), 0x0800 },
	{ CCI_REG16(0x602a), 0x0b62 },
	{ CCI_REG16(0x6f12), 0x0166 },
	{ CCI_REG16(0x602a), 0x5160 },
	{ CCI_REG16(0x6f12), 0x0100 },
	{ CCI_REG16(0x6028), 0x4000 },
};

static const struct cci_reg_sequence s5k2l7_2016x1136_90fps_regs[] = {
	{ CCI_REG16(0x0344), 0x0000 },
	{ CCI_REG16(0x0346), 0x0170 },
	{ CCI_REG16(0x0348), 0x1fbf },
	{ CCI_REG16(0x034a), 0x0a5f },
	{ CCI_REG16(0x034c), 0x07e0 },
	{ CCI_REG16(0x034e), 0x0470 },
	{ CCI_REG16(0x0408), 0x0008 },
	{ CCI_REG16(0x040a), 0x0004 },
	{ CCI_REG16(0x0900), 0x0122 },
	{ CCI_REG16(0x0382), 0x0003 },
	{ CCI_REG16(0x0386), 0x0003 },
	{ CCI_REG16(0x3060), 0x0000 },
	{ CCI_REG16(0x0310), 0x012d },
	{ CCI_REG16(0x0312), 0x0001 },
	{ CCI_REG16(0x0342), 0x1e60 },
	{ CCI_REG16(0x0340), 0x055b },
	{ CCI_REG16(0x309a), 0x0000 },
	{ CCI_REG16(0x309c), 0x0011 },
	{ CCI_REG16(0x30a6), 0x0008 },
	{ CCI_REG16(0x30a8), 0x0000 },
	{ CCI_REG16(0x30aa), 0x07e0 },
	{ CCI_REG16(0x30ac), 0x0000 },
	{ CCI_REG16(0x30a0), 0x0001 },
	{ CCI_REG16(0x30a4), 0x011c },
	{ CCI_REG16(0x6a0c), 0xffff },
	{ CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0x0af8 },
	{ CCI_REG16(0x6f12), 0x0008 },
	{ CCI_REG16(0x602a), 0x27b8 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x1698 },
	{ CCI_REG16(0x6f12), 0x00a0 },
	{ CCI_REG16(0x602a), 0x169e },
	{ CCI_REG16(0x6f12), 0x0030 },
	{ CCI_REG16(0x6f12), 0x0c18 },
	{ CCI_REG16(0x6f12), 0x0c18 },
	{ CCI_REG16(0x6f12), 0x0c28 },
	{ CCI_REG16(0x6f12), 0x0c28 },
	{ CCI_REG16(0x6f12), 0x0c20 },
	{ CCI_REG16(0x6f12), 0x0c20 },
	{ CCI_REG16(0x6f12), 0x0c30 },
	{ CCI_REG16(0x6f12), 0x0c30 },
	{ CCI_REG16(0x602a), 0x16c6 },
	{ CCI_REG16(0x6f12), 0x12af },
	{ CCI_REG16(0x6f12), 0x0328 },
	{ CCI_REG16(0x602a), 0x14ca },
	{ CCI_REG16(0x6f12), 0x0096 },
	{ CCI_REG16(0x602a), 0x0b16 },
	{ CCI_REG16(0x6f12), 0x0100 },
	{ CCI_REG16(0x602a), 0x0ae4 },
	{ CCI_REG16(0x6f12), 0x0fe0 },
	{ CCI_REG16(0x602a), 0x29e6 },
	{ CCI_REG16(0x6f12), 0x0fe0 },
	{ CCI_REG16(0x602a), 0x29f0 },
	{ CCI_REG16(0x6f12), 0x0fe0 },
	{ CCI_REG16(0x602a), 0x2966 },
	{ CCI_REG16(0x6f12), 0x0fe0 },
	{ CCI_REG16(0x602a), 0x29a6 },
	{ CCI_REG16(0x6f12), 0x0fe0 },
	{ CCI_REG16(0x602a), 0x2970 },
	{ CCI_REG16(0x6f12), 0x0fe0 },
	{ CCI_REG16(0x602a), 0x29b0 },
	{ CCI_REG16(0x6f12), 0x0fe0 },
	{ CCI_REG16(0x602a), 0x0ae6 },
	{ CCI_REG16(0x6f12), 0x0bd0 },
	{ CCI_REG16(0x602a), 0x29e8 },
	{ CCI_REG16(0x6f12), 0x0bd0 },
	{ CCI_REG16(0x602a), 0x29f2 },
	{ CCI_REG16(0x6f12), 0x0bd0 },
	{ CCI_REG16(0x602a), 0x2968 },
	{ CCI_REG16(0x6f12), 0x0bd0 },
	{ CCI_REG16(0x602a), 0x29a8 },
	{ CCI_REG16(0x6f12), 0x0bd0 },
	{ CCI_REG16(0x602a), 0x2972 },
	{ CCI_REG16(0x6f12), 0x0bd0 },
	{ CCI_REG16(0x602a), 0x29b2 },
	{ CCI_REG16(0x6f12), 0x0bd0 },
	{ CCI_REG16(0x602a), 0x0bb0 },
	{ CCI_REG16(0x6f12), 0x0800 },
	{ CCI_REG16(0x602a), 0x0b62 },
	{ CCI_REG16(0x6f12), 0x02a0 },
	{ CCI_REG16(0x602a), 0x5160 },
	{ CCI_REG16(0x6f12), 0x0100 },
	{ CCI_REG16(0x6028), 0x4000 },
};

static const struct cci_reg_sequence s5k2l7_1344x756_regs[] = {
	{ CCI_REG16(0x0344), 0x0000 },
	{ CCI_REG16(0x0346), 0x016e },
	{ CCI_REG16(0x0348), 0x1fdf },
	{ CCI_REG16(0x034a), 0x0a61 },
	{ CCI_REG16(0x034c), 0x0540 },
	{ CCI_REG16(0x034e), 0x02f4 },
	{ CCI_REG16(0x0408), 0x0008 },
	{ CCI_REG16(0x040a), 0x0004 },
	{ CCI_REG16(0x0900), 0x0113 },
	{ CCI_REG16(0x0382), 0x0001 },
	{ CCI_REG16(0x0386), 0x0005 },
	{ CCI_REG16(0x3060), 0x0003 },
	{ CCI_REG16(0x0310), 0x012d },
	{ CCI_REG16(0x0312), 0x0001 },
	{ CCI_REG16(0x0342), 0x1e60 },
	{ CCI_REG16(0x0340), 0x0404 },
	{ CCI_REG16(0x309a), 0x0000 },
	{ CCI_REG16(0x309c), 0x0011 },
	{ CCI_REG16(0x30a6), 0x0008 },
	{ CCI_REG16(0x30a8), 0x0001 },
	{ CCI_REG16(0x30aa), 0x0540 },
	{ CCI_REG16(0x30ac), 0x00bd },
	{ CCI_REG16(0x30a0), 0x0000 },
	{ CCI_REG16(0x30a4), 0x0000 },
	{ CCI_REG16(0x6a0c), 0x002f },
	{ CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0x0af8 },
	{ CCI_REG16(0x6f12), 0x000c },
	{ CCI_REG16(0x602a), 0x27b8 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x1698 },
	{ CCI_REG16(0x6f12), 0x00a0 },
	{ CCI_REG16(0x602a), 0x169e },
	{ CCI_REG16(0x6f12), 0x0034 },
	{ CCI_REG16(0x6f12), 0x0c16 },
	{ CCI_REG16(0x6f12), 0x0c16 },
	{ CCI_REG16(0x6f12), 0x0c1c },
	{ CCI_REG16(0x6f12), 0x0c1c },
	{ CCI_REG16(0x6f12), 0x0c22 },
	{ CCI_REG16(0x6f12), 0x0c22 },
	{ CCI_REG16(0x6f12), 0x0c28 },
	{ CCI_REG16(0x6f12), 0x0c28 },
	{ CCI_REG16(0x602a), 0x16c6 },
	{ CCI_REG16(0x6f12), 0x122f },
	{ CCI_REG16(0x6f12), 0x0328 },
	{ CCI_REG16(0x602a), 0x14ca },
	{ CCI_REG16(0x6f12), 0x0082 },
	{ CCI_REG16(0x602a), 0x0b16 },
	{ CCI_REG16(0x6f12), 0x0100 },
	{ CCI_REG16(0x602a), 0x0ae4 },
	{ CCI_REG16(0x6f12), 0x0ff0 },
	{ CCI_REG16(0x602a), 0x29e6 },
	{ CCI_REG16(0x6f12), 0x0ff0 },
	{ CCI_REG16(0x602a), 0x29f0 },
	{ CCI_REG16(0x6f12), 0x0ff0 },
	{ CCI_REG16(0x602a), 0x2966 },
	{ CCI_REG16(0x6f12), 0x0ff0 },
	{ CCI_REG16(0x602a), 0x29a6 },
	{ CCI_REG16(0x6f12), 0x0ff0 },
	{ CCI_REG16(0x602a), 0x2970 },
	{ CCI_REG16(0x6f12), 0x0ff0 },
	{ CCI_REG16(0x602a), 0x29b0 },
	{ CCI_REG16(0x6f12), 0x0ff0 },
	{ CCI_REG16(0x602a), 0x0ae6 },
	{ CCI_REG16(0x6f12), 0x0bd0 },
	{ CCI_REG16(0x602a), 0x29e8 },
	{ CCI_REG16(0x6f12), 0x0bd0 },
	{ CCI_REG16(0x602a), 0x29f2 },
	{ CCI_REG16(0x6f12), 0x0bd0 },
	{ CCI_REG16(0x602a), 0x2968 },
	{ CCI_REG16(0x6f12), 0x0bd0 },
	{ CCI_REG16(0x602a), 0x29a8 },
	{ CCI_REG16(0x6f12), 0x0bd0 },
	{ CCI_REG16(0x602a), 0x2972 },
	{ CCI_REG16(0x6f12), 0x0bd0 },
	{ CCI_REG16(0x602a), 0x29b2 },
	{ CCI_REG16(0x6f12), 0x0bd0 },
	{ CCI_REG16(0x602a), 0x0bb0 },
	{ CCI_REG16(0x6f12), 0x0c00 },
	{ CCI_REG16(0x602a), 0x0b62 },
	{ CCI_REG16(0x6f12), 0x0100 },
	{ CCI_REG16(0x602a), 0x5160 },
	{ CCI_REG16(0x6f12), 0x0100 },
	{ CCI_REG16(0x6028), 0x4000 },
};

static const struct cci_reg_sequence s5k2l7_lock_regs[] = {
	{ CCI_REG16(0x6214), 0x79f0 },
	{ CCI_REG16(0x6218), 0x79f0 },
};

/*
 * If modes have the same size, the first one is used whose link frequency is
 * allowed on the board.
 */
static const struct s5k2l7_mode s5k2l7_modes[] = {
	{
		/* 30 fps */
		.width = 4032,
		.height = 3024,
		.hts = 10160,
		.vts = 3162,
		.crop = { 16, 8, 4032, 3024 },
		.link_freq_index = S5K2L7_LINK_FREQ_666MHZ,
		.llp_regs = s5k2l7_llp_10160_regs,
		.num_llp_regs = ARRAY_SIZE(s5k2l7_llp_10160_regs),
		.regs = s5k2l7_4032x3024_regs,
		.num_regs = ARRAY_SIZE(s5k2l7_4032x3024_regs),
	},
	{
		/* 30 fps */
		.width = 4032,
		.height = 2272,
		.hts = 10160,
		.vts = 3149,
		.crop = { 16, 376, 4032, 2272 },
		.link_freq_index = S5K2L7_LINK_FREQ_666MHZ,
		.llp_regs = s5k2l7_llp_10160_regs,
		.num_llp_regs = ARRAY_SIZE(s5k2l7_llp_10160_regs),
		.regs = s5k2l7_4032x2272_regs,
		.num_regs = ARRAY_SIZE(s5k2l7_4032x2272_regs),
	},
	{
		/* 30 fps */
		.width = 2752,
		.height = 2064,
		.hts = 10160,
		.vts = 3162,
		.crop = { 640, 480, 2752, 2064 },
		.link_freq_index = S5K2L7_LINK_FREQ_666MHZ,
		.llp_regs = s5k2l7_llp_10160_regs,
		.num_llp_regs = ARRAY_SIZE(s5k2l7_llp_10160_regs),
		.regs = s5k2l7_2752x2064_regs,
		.num_regs = ARRAY_SIZE(s5k2l7_2752x2064_regs),
	},
	{
		/* 2x2 binned, 30 fps */
		.width = 2016,
		.height = 1512,
		.hts = 10160,
		.vts = 3149,
		.crop = { 16, 8, 4032, 3024 },
		.link_freq_index = S5K2L7_LINK_FREQ_351MHZ,
		.llp_regs = s5k2l7_llp_10160_regs,
		.num_llp_regs = ARRAY_SIZE(s5k2l7_llp_10160_regs),
		.regs = s5k2l7_2016x1512_regs,
		.num_regs = ARRAY_SIZE(s5k2l7_2016x1512_regs),
	},
	{
		/* 2x2 binned, 90 fps */
		.width = 2016,
		.height = 1136,
		.hts = 7776,
		.vts = 1371,
		.crop = { 16, 376, 4032, 2272 },
		.link_freq_index = S5K2L7_LINK_FREQ_451P5MHZ,
		.llp_regs = s5k2l7_llp_7776_regs,
		.num_llp_regs = ARRAY_SIZE(s5k2l7_llp_7776_regs),
		.regs = s5k2l7_2016x1136_90fps_regs,
		.num_regs = ARRAY_SIZE(s5k2l7_2016x1136_90fps_regs),
	},
	{
		/* 2x2 binned, 60 fps */
		.width = 2016,
		.height = 1136,
		.hts = 10160,
		.vts = 1574,
		.crop = { 16, 376, 4032, 2272 },
		.link_freq_index = S5K2L7_LINK_FREQ_351MHZ,
		.llp_regs = s5k2l7_llp_10160_regs,
		.num_llp_regs = ARRAY_SIZE(s5k2l7_llp_10160_regs),
		.regs = s5k2l7_2016x1136_60fps_regs,
		.num_regs = ARRAY_SIZE(s5k2l7_2016x1136_60fps_regs),
	},
	{
		/* A third of the size, 120 fps */
		.width = 1344,
		.height = 756,
		.hts = 7776,
		.vts = 1028,
		.crop = { 24, 378, 4032, 2268 },
		.link_freq_index = S5K2L7_LINK_FREQ_451P5MHZ,
		.llp_regs = s5k2l7_llp_7776_regs,
		.num_llp_regs = ARRAY_SIZE(s5k2l7_llp_7776_regs),
		.regs = s5k2l7_1344x756_regs,
		.num_regs = ARRAY_SIZE(s5k2l7_1344x756_regs),
	},
};

static bool s5k2l7_mode_usable(struct s5k2l7 *s5k2l7,
			       const struct s5k2l7_mode *mode)
{
	return s5k2l7->link_freq_bitmap & BIT(mode->link_freq_index);
}

static const struct s5k2l7_mode *s5k2l7_find_mode(struct s5k2l7 *s5k2l7,
						  u32 width, u32 height)
{
	const struct s5k2l7_mode *best = NULL;
	unsigned int i, err, best_err = UINT_MAX;

	for (i = 0; i < ARRAY_SIZE(s5k2l7_modes); i++) {
		const struct s5k2l7_mode *mode = &s5k2l7_modes[i];

		if (!s5k2l7_mode_usable(s5k2l7, mode))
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

static u32 s5k2l7_get_format_code(struct s5k2l7 *s5k2l7)
{
	unsigned int i;

	i = (s5k2l7->vflip->val ? 2 : 0) | (s5k2l7->hflip->val ? 1 : 0);

	return s5k2l7_mbus_formats[i];
}

static int s5k2l7_set_digital_gain(struct s5k2l7 *s5k2l7, u32 gain)
{
	int ret = 0;

	cci_write(s5k2l7->regmap, S5K2L7_REG_DIGITAL_GAIN_GR, gain, &ret);
	cci_write(s5k2l7->regmap, S5K2L7_REG_DIGITAL_GAIN_R, gain, &ret);
	cci_write(s5k2l7->regmap, S5K2L7_REG_DIGITAL_GAIN_B, gain, &ret);
	cci_write(s5k2l7->regmap, S5K2L7_REG_DIGITAL_GAIN_GB, gain, &ret);

	return ret;
}

static int s5k2l7_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct s5k2l7 *s5k2l7 = container_of(ctrl->handler, struct s5k2l7,
					     ctrl_handler);
	const struct s5k2l7_mode *mode = s5k2l7->mode;
	struct v4l2_subdev_state *state;
	struct v4l2_mbus_framefmt *fmt;
	s64 exposure_max;
	int ret;

	switch (ctrl->id) {
	case V4L2_CID_VBLANK:
		/* Keep the exposure inside the new frame length */
		exposure_max = mode->height + ctrl->val - S5K2L7_EXPOSURE_MARGIN;
		__v4l2_ctrl_modify_range(s5k2l7->exposure,
					 s5k2l7->exposure->minimum,
					 exposure_max,
					 s5k2l7->exposure->step,
					 s5k2l7->exposure->default_value);
		break;
	case V4L2_CID_HFLIP:
	case V4L2_CID_VFLIP:
		/* The flips are written when streaming starts */
		state = v4l2_subdev_get_locked_active_state(&s5k2l7->sd);
		fmt = v4l2_subdev_state_get_format(state, 0);
		fmt->code = s5k2l7_get_format_code(s5k2l7);
		return 0;
	}

	/* Controls are written when the sensor is powered up for streaming */
	if (!pm_runtime_get_if_active(s5k2l7->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		ret = cci_write(s5k2l7->regmap, S5K2L7_REG_EXPOSURE,
				ctrl->val, NULL);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = cci_write(s5k2l7->regmap, S5K2L7_REG_ANALOG_GAIN,
				ctrl->val, NULL);
		break;
	case V4L2_CID_VBLANK:
		ret = cci_write(s5k2l7->regmap, S5K2L7_REG_FRAME_LENGTH,
				mode->height + ctrl->val, NULL);
		break;
	case V4L2_CID_DIGITAL_GAIN:
		ret = s5k2l7_set_digital_gain(s5k2l7, ctrl->val);
		break;
	case V4L2_CID_TEST_PATTERN:
		ret = cci_write(s5k2l7->regmap, S5K2L7_REG_TEST_PATTERN,
				ctrl->val ? S5K2L7_TEST_PATTERN_COLOR_BARS :
				S5K2L7_TEST_PATTERN_OFF, NULL);
		break;
	default:
		ret = 0;
		break;
	}

	pm_runtime_put_autosuspend(s5k2l7->dev);

	return ret;
}

static const struct v4l2_ctrl_ops s5k2l7_ctrl_ops = {
	.s_ctrl = s5k2l7_set_ctrl,
};

static int s5k2l7_init_controls(struct s5k2l7 *s5k2l7)
{
	struct v4l2_ctrl_handler *hdl = &s5k2l7->ctrl_handler;
	const struct s5k2l7_mode *mode = s5k2l7->mode;
	struct v4l2_fwnode_device_properties props;
	s64 hblank, vblank, exposure_max;
	int ret;

	v4l2_ctrl_handler_init(hdl, 12);

	s5k2l7->link_freq = v4l2_ctrl_new_int_menu(hdl, &s5k2l7_ctrl_ops,
						   V4L2_CID_LINK_FREQ,
						   ARRAY_SIZE(s5k2l7_link_freq_menu) - 1,
						   mode->link_freq_index,
						   s5k2l7_link_freq_menu);
	if (s5k2l7->link_freq)
		s5k2l7->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	v4l2_ctrl_new_std(hdl, &s5k2l7_ctrl_ops, V4L2_CID_PIXEL_RATE,
			  S5K2L7_PIXEL_RATE, S5K2L7_PIXEL_RATE, 1,
			  S5K2L7_PIXEL_RATE);

	hblank = mode->hts - mode->width;
	s5k2l7->hblank = v4l2_ctrl_new_std(hdl, &s5k2l7_ctrl_ops,
					   V4L2_CID_HBLANK, hblank, hblank, 1,
					   hblank);
	if (s5k2l7->hblank)
		s5k2l7->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	vblank = mode->vts - mode->height;
	s5k2l7->vblank = v4l2_ctrl_new_std(hdl, &s5k2l7_ctrl_ops,
					   V4L2_CID_VBLANK, vblank,
					   S5K2L7_FRAME_LENGTH_MAX - mode->height,
					   1, vblank);

	exposure_max = mode->vts - S5K2L7_EXPOSURE_MARGIN;
	s5k2l7->exposure = v4l2_ctrl_new_std(hdl, &s5k2l7_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					     S5K2L7_EXPOSURE_MIN, exposure_max,
					     S5K2L7_EXPOSURE_STEP,
					     exposure_max);

	v4l2_ctrl_new_std(hdl, &s5k2l7_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  S5K2L7_ANALOG_GAIN_MIN, S5K2L7_ANALOG_GAIN_MAX,
			  S5K2L7_ANALOG_GAIN_STEP, S5K2L7_ANALOG_GAIN_DEFAULT);

	v4l2_ctrl_new_std(hdl, &s5k2l7_ctrl_ops, V4L2_CID_DIGITAL_GAIN,
			  S5K2L7_DIGITAL_GAIN_MIN, S5K2L7_DIGITAL_GAIN_MAX,
			  S5K2L7_DIGITAL_GAIN_STEP,
			  S5K2L7_DIGITAL_GAIN_DEFAULT);

	v4l2_ctrl_new_std_menu_items(hdl, &s5k2l7_ctrl_ops,
				     V4L2_CID_TEST_PATTERN,
				     ARRAY_SIZE(s5k2l7_test_pattern_menu) - 1,
				     0, 0, s5k2l7_test_pattern_menu);

	s5k2l7->hflip = v4l2_ctrl_new_std(hdl, &s5k2l7_ctrl_ops,
					  V4L2_CID_HFLIP, 0, 1, 1, 0);
	if (s5k2l7->hflip)
		s5k2l7->hflip->flags |= V4L2_CTRL_FLAG_MODIFY_LAYOUT;

	s5k2l7->vflip = v4l2_ctrl_new_std(hdl, &s5k2l7_ctrl_ops,
					  V4L2_CID_VFLIP, 0, 1, 1, 0);
	if (s5k2l7->vflip)
		s5k2l7->vflip->flags |= V4L2_CTRL_FLAG_MODIFY_LAYOUT;

	ret = v4l2_fwnode_device_parse(s5k2l7->dev, &props);
	if (ret)
		goto error_free_hdl;

	ret = v4l2_ctrl_new_fwnode_properties(hdl, &s5k2l7_ctrl_ops, &props);
	if (ret)
		goto error_free_hdl;

	if (hdl->error) {
		ret = hdl->error;
		goto error_free_hdl;
	}

	s5k2l7->sd.ctrl_handler = hdl;

	return 0;

error_free_hdl:
	v4l2_ctrl_handler_free(hdl);

	return ret;
}

static int s5k2l7_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct s5k2l7 *s5k2l7 = to_s5k2l7(sd);
	const struct s5k2l7_mode *mode = s5k2l7->mode;
	int ret;

	ret = pm_runtime_resume_and_get(s5k2l7->dev);
	if (ret)
		return ret;

	ret = cci_multi_reg_write(s5k2l7->regmap, s5k2l7_init_regs,
				  ARRAY_SIZE(s5k2l7_init_regs), NULL);
	cci_multi_reg_write(s5k2l7->regmap, s5k2l7_reset_regs,
			    ARRAY_SIZE(s5k2l7_reset_regs), &ret);
	if (ret)
		goto error;

	usleep_range(3000, 4000);

	cci_multi_reg_write(s5k2l7->regmap, s5k2l7_common_regs,
			    ARRAY_SIZE(s5k2l7_common_regs), &ret);
	cci_multi_reg_write(s5k2l7->regmap, mode->llp_regs, mode->num_llp_regs,
			    &ret);
	cci_multi_reg_write(s5k2l7->regmap, mode->regs, mode->num_regs, &ret);
	cci_multi_reg_write(s5k2l7->regmap, s5k2l7_lock_regs,
			    ARRAY_SIZE(s5k2l7_lock_regs), &ret);
	if (ret)
		goto error;

	ret = __v4l2_ctrl_handler_setup(s5k2l7->sd.ctrl_handler);
	if (ret)
		goto error;

	cci_write(s5k2l7->regmap, S5K2L7_REG_ORIENTATION,
		  (s5k2l7->hflip->val ? S5K2L7_HFLIP : 0) |
		  (s5k2l7->vflip->val ? S5K2L7_VFLIP : 0), &ret);
	cci_write(s5k2l7->regmap, S5K2L7_REG_MODE_SELECT, S5K2L7_MODE_STREAMING,
		  &ret);
	if (ret)
		goto error;

	/* The Bayer order must not change while streaming */
	__v4l2_ctrl_grab(s5k2l7->hflip, true);
	__v4l2_ctrl_grab(s5k2l7->vflip, true);

	return 0;

error:
	dev_err(s5k2l7->dev, "failed to start streaming: %d\n", ret);
	pm_runtime_put_autosuspend(s5k2l7->dev);

	return ret;
}

static int s5k2l7_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct s5k2l7 *s5k2l7 = to_s5k2l7(sd);
	int ret;

	ret = cci_write(s5k2l7->regmap, S5K2L7_REG_MODE_SELECT,
			S5K2L7_MODE_STANDBY, NULL);
	if (ret)
		dev_err(s5k2l7->dev, "failed to stop streaming: %d\n", ret);

	__v4l2_ctrl_grab(s5k2l7->hflip, false);
	__v4l2_ctrl_grab(s5k2l7->vflip, false);

	pm_runtime_put_autosuspend(s5k2l7->dev);

	/* On an error the core would take the stream as still enabled */
	return 0;
}

static void s5k2l7_update_pad_format(struct s5k2l7 *s5k2l7,
				     const struct s5k2l7_mode *mode,
				     struct v4l2_mbus_framefmt *fmt)
{
	fmt->code = s5k2l7_get_format_code(s5k2l7);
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

static int s5k2l7_set_pad_format(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_format *fmt)
{
	struct s5k2l7 *s5k2l7 = to_s5k2l7(sd);
	const struct s5k2l7_mode *mode;
	s64 hblank, vblank, exposure_max;
	int ret;

	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE &&
	    v4l2_subdev_is_streaming(sd))
		return -EBUSY;

	mode = s5k2l7_find_mode(s5k2l7, fmt->format.width,
				fmt->format.height);

	s5k2l7_update_pad_format(s5k2l7, mode, &fmt->format);
	*v4l2_subdev_state_get_format(state, 0) = fmt->format;
	*v4l2_subdev_state_get_crop(state, 0) = mode->crop;

	if (fmt->which == V4L2_SUBDEV_FORMAT_TRY || s5k2l7->mode == mode)
		return 0;

	s5k2l7->mode = mode;

	ret = __v4l2_ctrl_s_ctrl(s5k2l7->link_freq, mode->link_freq_index);
	if (ret)
		return ret;

	hblank = mode->hts - mode->width;
	ret = __v4l2_ctrl_modify_range(s5k2l7->hblank, hblank, hblank, 1,
				       hblank);
	if (ret)
		return ret;

	vblank = mode->vts - mode->height;
	ret = __v4l2_ctrl_modify_range(s5k2l7->vblank, vblank,
				       S5K2L7_FRAME_LENGTH_MAX - mode->height,
				       1, vblank);
	if (ret)
		return ret;

	ret = __v4l2_ctrl_s_ctrl(s5k2l7->vblank, vblank);
	if (ret)
		return ret;

	exposure_max = mode->vts - S5K2L7_EXPOSURE_MARGIN;
	return __v4l2_ctrl_modify_range(s5k2l7->exposure, S5K2L7_EXPOSURE_MIN,
					exposure_max, S5K2L7_EXPOSURE_STEP,
					exposure_max);
}

static int s5k2l7_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	struct s5k2l7 *s5k2l7 = to_s5k2l7(sd);

	/* One code at a time, which one depends on the flip controls */
	if (code->index > 0)
		return -EINVAL;

	code->code = s5k2l7_get_format_code(s5k2l7);

	return 0;
}

static int s5k2l7_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	struct s5k2l7 *s5k2l7 = to_s5k2l7(sd);
	unsigned int i, n = 0;

	if (fse->code != s5k2l7_get_format_code(s5k2l7))
		return -EINVAL;

	for (i = 0; i < ARRAY_SIZE(s5k2l7_modes); i++) {
		const struct s5k2l7_mode *mode = &s5k2l7_modes[i];

		/* A size that two modes have is only listed once */
		if (s5k2l7_find_mode(s5k2l7, mode->width, mode->height) != mode)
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

static int s5k2l7_get_selection(struct v4l2_subdev *sd,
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
		sel->r.width = S5K2L7_NATIVE_WIDTH;
		sel->r.height = S5K2L7_NATIVE_HEIGHT;
		return 0;
	case V4L2_SEL_TGT_CROP_DEFAULT:
		sel->r.left = S5K2L7_ACTIVE_LEFT;
		sel->r.top = S5K2L7_ACTIVE_TOP;
		sel->r.width = S5K2L7_ACTIVE_WIDTH;
		sel->r.height = S5K2L7_ACTIVE_HEIGHT;
		return 0;
	default:
		return -EINVAL;
	}
}

static int s5k2l7_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	struct s5k2l7 *s5k2l7 = to_s5k2l7(sd);
	struct v4l2_subdev_format fmt = {
		.which = V4L2_SUBDEV_FORMAT_TRY,
		.pad = 0,
		.format = {
			.width = s5k2l7->mode->width,
			.height = s5k2l7->mode->height,
		},
	};

	return s5k2l7_set_pad_format(sd, state, &fmt);
}

static const struct v4l2_subdev_video_ops s5k2l7_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops s5k2l7_pad_ops = {
	.set_fmt = s5k2l7_set_pad_format,
	.get_fmt = v4l2_subdev_get_fmt,
	.get_selection = s5k2l7_get_selection,
	.enum_mbus_code = s5k2l7_enum_mbus_code,
	.enum_frame_size = s5k2l7_enum_frame_size,
	.enable_streams = s5k2l7_enable_streams,
	.disable_streams = s5k2l7_disable_streams,
};

static const struct v4l2_subdev_ops s5k2l7_subdev_ops = {
	.video = &s5k2l7_video_ops,
	.pad = &s5k2l7_pad_ops,
};

static const struct v4l2_subdev_internal_ops s5k2l7_internal_ops = {
	.init_state = s5k2l7_init_state,
};

static const struct media_entity_operations s5k2l7_entity_ops = {
	.link_validate = v4l2_subdev_link_validate,
};

static int s5k2l7_identify_sensor(struct s5k2l7 *s5k2l7)
{
	u64 val;
	int ret;

	ret = cci_read(s5k2l7->regmap, S5K2L7_REG_CHIP_ID, &val, NULL);
	if (ret)
		return dev_err_probe(s5k2l7->dev, ret,
				     "failed to read chip id\n");

	if (val != S5K2L7_CHIP_ID)
		return dev_err_probe(s5k2l7->dev, -ENODEV,
				     "chip id mismatch: %x!=%llx\n",
				     S5K2L7_CHIP_ID, val);

	return 0;
}

static int s5k2l7_check_hwcfg(struct s5k2l7 *s5k2l7)
{
	struct fwnode_handle *fwnode = dev_fwnode(s5k2l7->dev), *ep;
	struct v4l2_fwnode_endpoint bus_cfg = {
		.bus_type = V4L2_MBUS_CSI2_DPHY,
	};
	int ret;

	ep = fwnode_graph_get_next_endpoint(fwnode, NULL);
	if (!ep)
		return dev_err_probe(s5k2l7->dev, -EINVAL, "no endpoint\n");

	ret = v4l2_fwnode_endpoint_alloc_parse(ep, &bus_cfg);
	fwnode_handle_put(ep);
	if (ret)
		return dev_err_probe(s5k2l7->dev, ret,
				     "failed to parse endpoint\n");

	if (bus_cfg.bus.mipi_csi2.num_data_lanes != S5K2L7_DATA_LANES) {
		ret = dev_err_probe(s5k2l7->dev, -EINVAL,
				    "%u data lanes, only %u supported\n",
				    bus_cfg.bus.mipi_csi2.num_data_lanes,
				    S5K2L7_DATA_LANES);
		goto out_free;
	}

	ret = v4l2_link_freq_to_bitmap(s5k2l7->dev, bus_cfg.link_frequencies,
				       bus_cfg.nr_of_link_frequencies,
				       s5k2l7_link_freq_menu,
				       ARRAY_SIZE(s5k2l7_link_freq_menu),
				       &s5k2l7->link_freq_bitmap);

out_free:
	v4l2_fwnode_endpoint_free(&bus_cfg);

	return ret;
}

static int s5k2l7_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct s5k2l7 *s5k2l7 = to_s5k2l7(sd);
	unsigned int i;
	int ret;

	for (i = 0; i < S5K2L7_NUM_SUPPLIES; i++) {
		ret = regulator_enable(s5k2l7->supplies[i].consumer);
		if (ret)
			goto error_regulators;
		usleep_range(1000, 2000);
	}

	ret = clk_prepare_enable(s5k2l7->mclk);
	if (ret)
		goto error_regulators;

	gpiod_set_value_cansleep(s5k2l7->reset_gpio, 0);
	usleep_range(11000, 12000);

	return 0;

error_regulators:
	while (i--)
		regulator_disable(s5k2l7->supplies[i].consumer);

	return ret;
}

static int s5k2l7_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct s5k2l7 *s5k2l7 = to_s5k2l7(sd);
	unsigned int i;

	gpiod_set_value_cansleep(s5k2l7->reset_gpio, 1);
	clk_disable_unprepare(s5k2l7->mclk);

	for (i = S5K2L7_NUM_SUPPLIES; i--; )
		regulator_disable(s5k2l7->supplies[i].consumer);

	return 0;
}

static int s5k2l7_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct s5k2l7 *s5k2l7;
	unsigned long freq;
	unsigned int i;
	int ret;

	s5k2l7 = devm_kzalloc(dev, sizeof(*s5k2l7), GFP_KERNEL);
	if (!s5k2l7)
		return -ENOMEM;

	s5k2l7->dev = dev;
	v4l2_i2c_subdev_init(&s5k2l7->sd, client, &s5k2l7_subdev_ops);

	s5k2l7->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(s5k2l7->regmap))
		return dev_err_probe(dev, PTR_ERR(s5k2l7->regmap),
				     "failed to init CCI\n");

	s5k2l7->mclk = devm_v4l2_sensor_clk_get(dev, NULL);
	if (IS_ERR(s5k2l7->mclk))
		return dev_err_probe(dev, PTR_ERR(s5k2l7->mclk),
				     "failed to get MCLK\n");

	freq = clk_get_rate(s5k2l7->mclk);
	if (freq != S5K2L7_MCLK_FREQ_24MHZ)
		return dev_err_probe(dev, -EINVAL,
				     "MCLK %lu Hz not supported\n", freq);

	ret = s5k2l7_check_hwcfg(s5k2l7);
	if (ret)
		return ret;

	s5k2l7->reset_gpio = devm_gpiod_get_optional(dev, "reset",
						     GPIOD_OUT_HIGH);
	if (IS_ERR(s5k2l7->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(s5k2l7->reset_gpio),
				     "failed to get reset GPIO\n");

	for (i = 0; i < S5K2L7_NUM_SUPPLIES; i++)
		s5k2l7->supplies[i].supply = s5k2l7_supply_names[i];

	ret = devm_regulator_bulk_get(dev, S5K2L7_NUM_SUPPLIES,
				      s5k2l7->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get supplies\n");

	ret = s5k2l7_power_on(dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to power on\n");

	ret = s5k2l7_identify_sensor(s5k2l7);
	if (ret)
		goto error_power_off;

	s5k2l7->mode = s5k2l7_find_mode(s5k2l7, S5K2L7_ACTIVE_WIDTH,
					S5K2L7_ACTIVE_HEIGHT);

	ret = s5k2l7_init_controls(s5k2l7);
	if (ret) {
		dev_err_probe(dev, ret, "failed to init controls\n");
		goto error_power_off;
	}

	s5k2l7->sd.state_lock = s5k2l7->ctrl_handler.lock;
	s5k2l7->sd.internal_ops = &s5k2l7_internal_ops;
	s5k2l7->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	s5k2l7->sd.entity.ops = &s5k2l7_entity_ops;
	s5k2l7->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	s5k2l7->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&s5k2l7->sd.entity, 1, &s5k2l7->pad);
	if (ret) {
		dev_err_probe(dev, ret, "failed to init media pads\n");
		goto error_free_ctrls;
	}

	ret = v4l2_subdev_init_finalize(&s5k2l7->sd);
	if (ret) {
		dev_err_probe(dev, ret, "failed to init subdev\n");
		goto error_media_cleanup;
	}

	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);

	ret = v4l2_async_register_subdev_sensor(&s5k2l7->sd);
	if (ret) {
		dev_err_probe(dev, ret, "failed to register subdev\n");
		goto error_subdev_cleanup;
	}

	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_idle(dev);

	return 0;

error_subdev_cleanup:
	v4l2_subdev_cleanup(&s5k2l7->sd);
	pm_runtime_disable(dev);
	pm_runtime_set_suspended(dev);
error_media_cleanup:
	media_entity_cleanup(&s5k2l7->sd.entity);
error_free_ctrls:
	v4l2_ctrl_handler_free(&s5k2l7->ctrl_handler);
error_power_off:
	s5k2l7_power_off(dev);

	return ret;
}

static void s5k2l7_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct s5k2l7 *s5k2l7 = to_s5k2l7(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&s5k2l7->ctrl_handler);

	pm_runtime_disable(s5k2l7->dev);
	if (!pm_runtime_status_suspended(s5k2l7->dev)) {
		s5k2l7_power_off(s5k2l7->dev);
		pm_runtime_set_suspended(s5k2l7->dev);
	}
}

static DEFINE_RUNTIME_DEV_PM_OPS(s5k2l7_pm_ops, s5k2l7_power_off,
				 s5k2l7_power_on, NULL);

static const struct of_device_id s5k2l7_of_match[] = {
	{ .compatible = "samsung,s5k2l7" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, s5k2l7_of_match);

static struct i2c_driver s5k2l7_i2c_driver = {
	.driver = {
		.name = "s5k2l7",
		.pm = pm_ptr(&s5k2l7_pm_ops),
		.of_match_table = s5k2l7_of_match,
	},
	.probe = s5k2l7_probe,
	.remove = s5k2l7_remove,
};
module_i2c_driver(s5k2l7_i2c_driver);

MODULE_AUTHOR("Santhosh <santhosh.user.why.red@gmail.com>");
MODULE_DESCRIPTION("Samsung S5K2L7 image sensor driver");
MODULE_LICENSE("GPL");
