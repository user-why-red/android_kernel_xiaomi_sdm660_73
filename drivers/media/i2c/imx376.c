// SPDX-License-Identifier: GPL-2.0
/*
 * Sony IMX376 image sensor driver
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

#define IMX376_MCLK_FREQ_24MHZ		(24 * HZ_PER_MHZ)
#define IMX376_DATA_LANES		4

/* Register map is similar to MIPI CCS compliant camera sensors */
#define IMX376_REG_CHIP_ID		CCI_REG16(0x0016)
#define IMX376_CHIP_ID			0x0376

#define IMX376_REG_MODE_SELECT		CCI_REG8(0x0100)
#define IMX376_MODE_STANDBY		0x00
#define IMX376_MODE_STREAMING		0x01

#define IMX376_REG_ORIENTATION		CCI_REG8(0x0101)
#define IMX376_HFLIP			BIT(0)
#define IMX376_VFLIP			BIT(1)

#define IMX376_REG_EXPOSURE		CCI_REG16(0x0202)
#define IMX376_EXPOSURE_MIN		1
#define IMX376_EXPOSURE_STEP		1
#define IMX376_EXPOSURE_MARGIN		10

/* Analogue gain is 1024 / (1024 - code), from 1x to 16x */
#define IMX376_REG_ANALOG_GAIN		CCI_REG16(0x0204)
#define IMX376_ANALOG_GAIN_MIN		0
#define IMX376_ANALOG_GAIN_MAX		960
#define IMX376_ANALOG_GAIN_STEP		1
#define IMX376_ANALOG_GAIN_DEFAULT	0

#define IMX376_REG_FRAME_LENGTH		CCI_REG16(0x0340)
#define IMX376_FRAME_LENGTH_MAX		0xffff

#define IMX376_REG_TEST_PATTERN		CCI_REG16(0x0600)

#define IMX376_PIXEL_RATE		(360 * HZ_PER_MHZ)

#define IMX376_NATIVE_WIDTH		5184
#define IMX376_NATIVE_HEIGHT		3880

#define to_imx376(_sd)			container_of(_sd, struct imx376, sd)

enum {
	IMX376_LINK_FREQ_218MHZ,
};

static const s64 imx376_link_freq_menu[] = {
	[IMX376_LINK_FREQ_218MHZ] = 218250 * HZ_PER_KHZ,
};

/* Bayer order by flip, indexed by (vflip << 1) | hflip */
static const u32 imx376_mbus_formats[] = {
	MEDIA_BUS_FMT_SRGGB10_1X10,	MEDIA_BUS_FMT_SGRBG10_1X10,
	MEDIA_BUS_FMT_SGBRG10_1X10,	MEDIA_BUS_FMT_SBGGR10_1X10,
};

static const char * const imx376_test_pattern_menu[] = {
	"Disabled",
	"Solid colour",
	"Colour bars",
	"Fade to grey colour bars",
	"PN9",
};

/* In power up order */
static const char * const imx376_supply_names[] = {
	"vana",		/* Analogue power */
	"vdig",		/* Digital core power */
	"vif",		/* Interface power */
};

#define IMX376_NUM_SUPPLIES		ARRAY_SIZE(imx376_supply_names)

struct imx376_mode {
	u32 width;
	u32 height;
	u32 hts;			/* Line length in pixels */
	u32 vts;			/* Default frame length in lines */
	struct v4l2_rect crop;		/* Analogue crop in the pixel array */
	unsigned int link_freq_index;
	const struct cci_reg_sequence *regs;
	unsigned int num_regs;
};

struct imx376 {
	struct device *dev;
	struct regmap *regmap;
	struct clk *mclk;
	struct gpio_desc *reset_gpio;
	struct regulator_bulk_data supplies[IMX376_NUM_SUPPLIES];

	struct v4l2_subdev sd;
	struct media_pad pad;

	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *hflip;
	struct v4l2_ctrl *vflip;

	/* Link frequencies from the firmware, as imx376_link_freq_menu bits */
	unsigned long link_freq_bitmap;

	const struct imx376_mode *mode;
};

static const struct cci_reg_sequence imx376_init_regs[] = {
	{ CCI_REG8(0x0136), 0x18 },
	{ CCI_REG8(0x0137), 0x00 },
	{ CCI_REG8(0x3c7d), 0x28 },
	{ CCI_REG8(0x3c7e), 0x03 },
	{ CCI_REG8(0x3c7f), 0x08 },
	{ CCI_REG8(0x3f02), 0x02 },
	{ CCI_REG8(0x3f22), 0x01 },
	{ CCI_REG8(0x3f7f), 0x01 },
	{ CCI_REG8(0x4421), 0x04 },
	{ CCI_REG8(0x4430), 0x05 },
	{ CCI_REG8(0x4431), 0xdc },
	{ CCI_REG8(0x5222), 0x02 },
	{ CCI_REG8(0x56b7), 0x74 },
	{ CCI_REG8(0x6204), 0xc6 },
	{ CCI_REG8(0x620e), 0x27 },
	{ CCI_REG8(0x6210), 0x69 },
	{ CCI_REG8(0x6211), 0xd6 },
	{ CCI_REG8(0x6213), 0x01 },
	{ CCI_REG8(0x6215), 0x5a },
	{ CCI_REG8(0x6216), 0x75 },
	{ CCI_REG8(0x6218), 0x5a },
	{ CCI_REG8(0x6219), 0x75 },
	{ CCI_REG8(0x6220), 0x06 },
	{ CCI_REG8(0x6222), 0x0c },
	{ CCI_REG8(0x6225), 0x19 },
	{ CCI_REG8(0x6228), 0x32 },
	{ CCI_REG8(0x6229), 0x70 },
	{ CCI_REG8(0x622b), 0x64 },
	{ CCI_REG8(0x622e), 0xb0 },
	{ CCI_REG8(0x6231), 0x71 },
	{ CCI_REG8(0x6234), 0x06 },
	{ CCI_REG8(0x6236), 0x46 },
	{ CCI_REG8(0x6237), 0x46 },
	{ CCI_REG8(0x6239), 0x0c },
	{ CCI_REG8(0x623c), 0x19 },
	{ CCI_REG8(0x623f), 0x32 },
	{ CCI_REG8(0x6240), 0x71 },
	{ CCI_REG8(0x6242), 0x64 },
	{ CCI_REG8(0x6243), 0x44 },
	{ CCI_REG8(0x6245), 0xb0 },
	{ CCI_REG8(0x6246), 0xa8 },
	{ CCI_REG8(0x6248), 0x71 },
	{ CCI_REG8(0x624b), 0x06 },
	{ CCI_REG8(0x624d), 0x46 },
	{ CCI_REG8(0x625c), 0xc9 },
	{ CCI_REG8(0x625f), 0x92 },
	{ CCI_REG8(0x6262), 0x26 },
	{ CCI_REG8(0x6264), 0x46 },
	{ CCI_REG8(0x6265), 0x46 },
	{ CCI_REG8(0x6267), 0x0c },
	{ CCI_REG8(0x626a), 0x19 },
	{ CCI_REG8(0x626d), 0x32 },
	{ CCI_REG8(0x626e), 0x72 },
	{ CCI_REG8(0x6270), 0x64 },
	{ CCI_REG8(0x6271), 0x68 },
	{ CCI_REG8(0x6273), 0xc8 },
	{ CCI_REG8(0x6276), 0x91 },
	{ CCI_REG8(0x6279), 0x27 },
	{ CCI_REG8(0x627b), 0x46 },
	{ CCI_REG8(0x627c), 0x55 },
	{ CCI_REG8(0x627f), 0x95 },
	{ CCI_REG8(0x6282), 0x84 },
	{ CCI_REG8(0x6283), 0x40 },
	{ CCI_REG8(0x6284), 0x00 },
	{ CCI_REG8(0x6285), 0x00 },
	{ CCI_REG8(0x6286), 0x08 },
	{ CCI_REG8(0x6287), 0xc0 },
	{ CCI_REG8(0x6288), 0x00 },
	{ CCI_REG8(0x6289), 0x00 },
	{ CCI_REG8(0x628a), 0x1b },
	{ CCI_REG8(0x628b), 0x80 },
	{ CCI_REG8(0x628c), 0x20 },
	{ CCI_REG8(0x628e), 0x35 },
	{ CCI_REG8(0x628f), 0x00 },
	{ CCI_REG8(0x6290), 0x50 },
	{ CCI_REG8(0x6291), 0x00 },
	{ CCI_REG8(0x6292), 0x14 },
	{ CCI_REG8(0x6293), 0x00 },
	{ CCI_REG8(0x6294), 0x00 },
	{ CCI_REG8(0x6296), 0x54 },
	{ CCI_REG8(0x6297), 0x00 },
	{ CCI_REG8(0x6298), 0x00 },
	{ CCI_REG8(0x6299), 0x01 },
	{ CCI_REG8(0x629a), 0x10 },
	{ CCI_REG8(0x629b), 0x01 },
	{ CCI_REG8(0x629c), 0x00 },
	{ CCI_REG8(0x629d), 0x03 },
	{ CCI_REG8(0x629e), 0x50 },
	{ CCI_REG8(0x629f), 0x05 },
	{ CCI_REG8(0x62a0), 0x00 },
	{ CCI_REG8(0x62b1), 0x00 },
	{ CCI_REG8(0x62b2), 0x00 },
	{ CCI_REG8(0x62b3), 0x00 },
	{ CCI_REG8(0x62b5), 0x00 },
	{ CCI_REG8(0x62b6), 0x00 },
	{ CCI_REG8(0x62b7), 0x00 },
	{ CCI_REG8(0x62b8), 0x00 },
	{ CCI_REG8(0x62b9), 0x00 },
	{ CCI_REG8(0x62ba), 0x00 },
	{ CCI_REG8(0x62bb), 0x00 },
	{ CCI_REG8(0x62bc), 0x00 },
	{ CCI_REG8(0x62bd), 0x00 },
	{ CCI_REG8(0x62be), 0x00 },
	{ CCI_REG8(0x62bf), 0x00 },
	{ CCI_REG8(0x62d0), 0x0c },
	{ CCI_REG8(0x62d1), 0x00 },
	{ CCI_REG8(0x62d2), 0x00 },
	{ CCI_REG8(0x62d4), 0x40 },
	{ CCI_REG8(0x62d5), 0x00 },
	{ CCI_REG8(0x62d6), 0x00 },
	{ CCI_REG8(0x62d7), 0x00 },
	{ CCI_REG8(0x62d8), 0xd8 },
	{ CCI_REG8(0x62d9), 0x00 },
	{ CCI_REG8(0x62da), 0x00 },
	{ CCI_REG8(0x62db), 0x02 },
	{ CCI_REG8(0x62dc), 0xb0 },
	{ CCI_REG8(0x62dd), 0x03 },
	{ CCI_REG8(0x62de), 0x00 },
	{ CCI_REG8(0x62ef), 0x14 },
	{ CCI_REG8(0x62f0), 0x00 },
	{ CCI_REG8(0x62f1), 0x00 },
	{ CCI_REG8(0x62f3), 0x58 },
	{ CCI_REG8(0x62f4), 0x00 },
	{ CCI_REG8(0x62f5), 0x00 },
	{ CCI_REG8(0x62f6), 0x01 },
	{ CCI_REG8(0x62f7), 0x20 },
	{ CCI_REG8(0x62f8), 0x00 },
	{ CCI_REG8(0x62f9), 0x00 },
	{ CCI_REG8(0x62fa), 0x03 },
	{ CCI_REG8(0x62fb), 0x80 },
	{ CCI_REG8(0x62fc), 0x00 },
	{ CCI_REG8(0x62fd), 0x00 },
	{ CCI_REG8(0x62fe), 0x04 },
	{ CCI_REG8(0x62ff), 0x60 },
	{ CCI_REG8(0x6300), 0x04 },
	{ CCI_REG8(0x6301), 0x00 },
	{ CCI_REG8(0x6302), 0x09 },
	{ CCI_REG8(0x6303), 0x00 },
	{ CCI_REG8(0x6304), 0x0c },
	{ CCI_REG8(0x6305), 0x00 },
	{ CCI_REG8(0x6306), 0x1b },
	{ CCI_REG8(0x6307), 0x80 },
	{ CCI_REG8(0x6308), 0x30 },
	{ CCI_REG8(0x630a), 0x38 },
	{ CCI_REG8(0x630b), 0x00 },
	{ CCI_REG8(0x630c), 0x60 },
	{ CCI_REG8(0x630e), 0x14 },
	{ CCI_REG8(0x630f), 0x00 },
	{ CCI_REG8(0x6310), 0x00 },
	{ CCI_REG8(0x6312), 0x58 },
	{ CCI_REG8(0x6313), 0x00 },
	{ CCI_REG8(0x6314), 0x00 },
	{ CCI_REG8(0x6315), 0x01 },
	{ CCI_REG8(0x6316), 0x18 },
	{ CCI_REG8(0x6317), 0x01 },
	{ CCI_REG8(0x6318), 0x80 },
	{ CCI_REG8(0x6319), 0x03 },
	{ CCI_REG8(0x631a), 0x60 },
	{ CCI_REG8(0x631b), 0x06 },
	{ CCI_REG8(0x631c), 0x00 },
	{ CCI_REG8(0x632d), 0x0e },
	{ CCI_REG8(0x632e), 0x00 },
	{ CCI_REG8(0x632f), 0x00 },
	{ CCI_REG8(0x6331), 0x44 },
	{ CCI_REG8(0x6332), 0x00 },
	{ CCI_REG8(0x6333), 0x00 },
	{ CCI_REG8(0x6334), 0x00 },
	{ CCI_REG8(0x6335), 0xe8 },
	{ CCI_REG8(0x6336), 0x00 },
	{ CCI_REG8(0x6337), 0x00 },
	{ CCI_REG8(0x6338), 0x02 },
	{ CCI_REG8(0x6339), 0xf0 },
	{ CCI_REG8(0x633a), 0x00 },
	{ CCI_REG8(0x633b), 0x00 },
	{ CCI_REG8(0x634c), 0x0c },
	{ CCI_REG8(0x634d), 0x00 },
	{ CCI_REG8(0x634e), 0x00 },
	{ CCI_REG8(0x6350), 0x40 },
	{ CCI_REG8(0x6351), 0x00 },
	{ CCI_REG8(0x6352), 0x00 },
	{ CCI_REG8(0x6353), 0x00 },
	{ CCI_REG8(0x6354), 0xd8 },
	{ CCI_REG8(0x6355), 0x00 },
	{ CCI_REG8(0x6356), 0x00 },
	{ CCI_REG8(0x6357), 0x02 },
	{ CCI_REG8(0x6358), 0xb0 },
	{ CCI_REG8(0x6359), 0x04 },
	{ CCI_REG8(0x635a), 0x00 },
	{ CCI_REG8(0x636b), 0x00 },
	{ CCI_REG8(0x636c), 0x00 },
	{ CCI_REG8(0x636d), 0x00 },
	{ CCI_REG8(0x636f), 0x00 },
	{ CCI_REG8(0x6370), 0x00 },
	{ CCI_REG8(0x6371), 0x00 },
	{ CCI_REG8(0x6372), 0x00 },
	{ CCI_REG8(0x6373), 0x00 },
	{ CCI_REG8(0x6374), 0x00 },
	{ CCI_REG8(0x6375), 0x00 },
	{ CCI_REG8(0x6376), 0x00 },
	{ CCI_REG8(0x6377), 0x00 },
	{ CCI_REG8(0x6378), 0x00 },
	{ CCI_REG8(0x6379), 0x00 },
	{ CCI_REG8(0x637a), 0x13 },
	{ CCI_REG8(0x637b), 0xd4 },
	{ CCI_REG8(0x6388), 0x22 },
	{ CCI_REG8(0x6389), 0x82 },
	{ CCI_REG8(0x638a), 0xc8 },
	{ CCI_REG8(0x639d), 0x20 },
	{ CCI_REG8(0x7ba0), 0x01 },
	{ CCI_REG8(0x7ba9), 0x00 },
	{ CCI_REG8(0x7baa), 0x01 },
	{ CCI_REG8(0x7bad), 0x00 },
	{ CCI_REG8(0x9002), 0x00 },
	{ CCI_REG8(0x9003), 0x00 },
	{ CCI_REG8(0x9004), 0x0d },
	{ CCI_REG8(0x9006), 0x01 },
	{ CCI_REG8(0x9200), 0x93 },
	{ CCI_REG8(0x9201), 0x85 },
	{ CCI_REG8(0x9202), 0x93 },
	{ CCI_REG8(0x9203), 0x87 },
	{ CCI_REG8(0x9204), 0x93 },
	{ CCI_REG8(0x9205), 0x8d },
	{ CCI_REG8(0x9206), 0x93 },
	{ CCI_REG8(0x9207), 0x8f },
	{ CCI_REG8(0x9208), 0x62 },
	{ CCI_REG8(0x9209), 0x2c },
	{ CCI_REG8(0x920a), 0x62 },
	{ CCI_REG8(0x920b), 0x2f },
	{ CCI_REG8(0x920c), 0x6a },
	{ CCI_REG8(0x920d), 0x23 },
	{ CCI_REG8(0x920e), 0x71 },
	{ CCI_REG8(0x920f), 0x08 },
	{ CCI_REG8(0x9210), 0x71 },
	{ CCI_REG8(0x9211), 0x09 },
	{ CCI_REG8(0x9212), 0x71 },
	{ CCI_REG8(0x9213), 0x0b },
	{ CCI_REG8(0x9214), 0x6a },
	{ CCI_REG8(0x9215), 0x0f },
	{ CCI_REG8(0x9216), 0x71 },
	{ CCI_REG8(0x9217), 0x07 },
	{ CCI_REG8(0x9218), 0x71 },
	{ CCI_REG8(0x9219), 0x03 },
	{ CCI_REG8(0x935d), 0x01 },
	{ CCI_REG8(0x9389), 0x05 },
	{ CCI_REG8(0x938b), 0x05 },
	{ CCI_REG8(0x9391), 0x05 },
	{ CCI_REG8(0x9393), 0x05 },
	{ CCI_REG8(0x9395), 0x65 },
	{ CCI_REG8(0x9397), 0x5a },
	{ CCI_REG8(0x9399), 0x05 },
	{ CCI_REG8(0x939b), 0x05 },
	{ CCI_REG8(0x939d), 0x05 },
	{ CCI_REG8(0x939f), 0x05 },
	{ CCI_REG8(0x93a1), 0x05 },
	{ CCI_REG8(0x93a3), 0x05 },
	{ CCI_REG8(0xb3f1), 0x80 },
	{ CCI_REG8(0xb3f2), 0x0e },
	{ CCI_REG8(0xbc40), 0x03 },
	{ CCI_REG8(0xbc82), 0x07 },
	{ CCI_REG8(0xbc83), 0xb0 },
	{ CCI_REG8(0xbc84), 0x0d },
	{ CCI_REG8(0xbc85), 0x08 },
	{ CCI_REG8(0xe0a6), 0x0a },
	{ CCI_REG8(0xaa3f), 0x04 },
	{ CCI_REG8(0xaa41), 0x03 },
	{ CCI_REG8(0xaa43), 0x02 },
	{ CCI_REG8(0xaa5d), 0x05 },
	{ CCI_REG8(0xaa5f), 0x03 },
	{ CCI_REG8(0xaa61), 0x02 },
	{ CCI_REG8(0xaacf), 0x04 },
	{ CCI_REG8(0xaad1), 0x03 },
	{ CCI_REG8(0xaad3), 0x02 },
	{ CCI_REG8(0xaaed), 0x05 },
	{ CCI_REG8(0xaaef), 0x03 },
	{ CCI_REG8(0xaaf1), 0x02 },
	{ CCI_REG8(0xb6d9), 0x00 },
};

static const struct cci_reg_sequence imx376_2592x1940_regs[] = {
	{ CCI_REG8(0x0112), 0x0a },
	{ CCI_REG8(0x0113), 0x0a },
	{ CCI_REG8(0x0114), 0x03 },
	{ CCI_REG8(0x0342), 0x15 },
	{ CCI_REG8(0x0343), 0xf8 },
	{ CCI_REG8(0x0344), 0x00 },
	{ CCI_REG8(0x0345), 0x00 },
	{ CCI_REG8(0x0346), 0x00 },
	{ CCI_REG8(0x0347), 0x00 },
	{ CCI_REG8(0x0348), 0x14 },
	{ CCI_REG8(0x0349), 0x3f },
	{ CCI_REG8(0x034a), 0x0f },
	{ CCI_REG8(0x034b), 0x27 },
	{ CCI_REG8(0x0381), 0x01 },
	{ CCI_REG8(0x0383), 0x01 },
	{ CCI_REG8(0x0385), 0x01 },
	{ CCI_REG8(0x0387), 0x01 },
	{ CCI_REG8(0x0900), 0x01 },
	{ CCI_REG8(0x0901), 0x22 },
	{ CCI_REG8(0x0902), 0x08 },
	{ CCI_REG8(0x3f4d), 0x81 },
	{ CCI_REG8(0x3f4c), 0x81 },
	{ CCI_REG8(0x4254), 0x7f },
	{ CCI_REG8(0x0401), 0x00 },
	{ CCI_REG8(0x0404), 0x00 },
	{ CCI_REG8(0x0405), 0x10 },
	{ CCI_REG8(0x0408), 0x00 },
	{ CCI_REG8(0x0409), 0x00 },
	{ CCI_REG8(0x040a), 0x00 },
	{ CCI_REG8(0x040b), 0x00 },
	{ CCI_REG8(0x040c), 0x0a },
	{ CCI_REG8(0x040d), 0x20 },
	{ CCI_REG8(0x040e), 0x07 },
	{ CCI_REG8(0x040f), 0x94 },
	{ CCI_REG8(0x034c), 0x0a },
	{ CCI_REG8(0x034d), 0x20 },
	{ CCI_REG8(0x034e), 0x07 },
	{ CCI_REG8(0x034f), 0x94 },
	{ CCI_REG8(0x0301), 0x05 },
	{ CCI_REG8(0x0303), 0x04 },
	{ CCI_REG8(0x0305), 0x02 },
	{ CCI_REG8(0x0306), 0x00 },
	{ CCI_REG8(0x0307), 0x96 },
	{ CCI_REG8(0x030b), 0x04 },
	{ CCI_REG8(0x030d), 0x04 },
	{ CCI_REG8(0x030e), 0x01 },
	{ CCI_REG8(0x030f), 0x23 },
	{ CCI_REG8(0x0310), 0x01 },
	{ CCI_REG8(0x0820), 0x06 },
	{ CCI_REG8(0x0821), 0xd2 },
	{ CCI_REG8(0x0822), 0x00 },
	{ CCI_REG8(0x0823), 0x00 },
	{ CCI_REG8(0xbc41), 0x01 },
	{ CCI_REG8(0x0106), 0x00 },
	{ CCI_REG8(0x0b00), 0x00 },
	{ CCI_REG8(0x0b05), 0x01 },
	{ CCI_REG8(0x0b06), 0x01 },
	{ CCI_REG8(0x3230), 0x00 },
	{ CCI_REG8(0x3602), 0x01 },
	{ CCI_REG8(0x3c00), 0x74 },
	{ CCI_REG8(0x3c01), 0x5f },
	{ CCI_REG8(0x3c02), 0x73 },
	{ CCI_REG8(0x3c03), 0x64 },
	{ CCI_REG8(0x3c04), 0x54 },
	{ CCI_REG8(0x3c05), 0xa8 },
	{ CCI_REG8(0x3c06), 0xbe },
	{ CCI_REG8(0x3c07), 0x00 },
	{ CCI_REG8(0x3c08), 0x00 },
	{ CCI_REG8(0x3c09), 0x01 },
	{ CCI_REG8(0x3c0a), 0x14 },
	{ CCI_REG8(0x3c0b), 0x01 },
	{ CCI_REG8(0x3c0c), 0x00 },
	{ CCI_REG8(0x3f14), 0x00 },
	{ CCI_REG8(0x3f17), 0x00 },
	{ CCI_REG8(0x3f3c), 0x00 },
	{ CCI_REG8(0x3f78), 0x03 },
	{ CCI_REG8(0x3f79), 0x14 },
	{ CCI_REG8(0x3f7a), 0x03 },
	{ CCI_REG8(0x3f7b), 0xbc },
	{ CCI_REG8(0x562b), 0x0a },
	{ CCI_REG8(0x562d), 0x0c },
	{ CCI_REG8(0x5617), 0x0a },
	{ CCI_REG8(0x9104), 0x04 },
	{ CCI_REG8(0x020e), 0x01 },
	{ CCI_REG8(0x020f), 0x00 },
	{ CCI_REG8(0x3614), 0x00 },
	{ CCI_REG8(0x3616), 0x0d },
	{ CCI_REG8(0x3617), 0x56 },
	{ CCI_REG8(0xb612), 0x2c },
	{ CCI_REG8(0xb613), 0x2c },
	{ CCI_REG8(0xb614), 0x1c },
	{ CCI_REG8(0xb615), 0x1c },
	{ CCI_REG8(0xb616), 0x06 },
	{ CCI_REG8(0xb617), 0x06 },
	{ CCI_REG8(0xb618), 0x20 },
	{ CCI_REG8(0xb619), 0x20 },
	{ CCI_REG8(0xb61a), 0x0c },
	{ CCI_REG8(0xb61b), 0x0c },
	{ CCI_REG8(0xb61c), 0x06 },
	{ CCI_REG8(0xb61d), 0x06 },
	{ CCI_REG8(0xb666), 0x39 },
	{ CCI_REG8(0xb667), 0x39 },
	{ CCI_REG8(0xb668), 0x39 },
	{ CCI_REG8(0xb669), 0x39 },
	{ CCI_REG8(0xb66a), 0x13 },
	{ CCI_REG8(0xb66b), 0x13 },
	{ CCI_REG8(0xb66c), 0x20 },
	{ CCI_REG8(0xb66d), 0x20 },
	{ CCI_REG8(0xb66e), 0x20 },
	{ CCI_REG8(0xb66f), 0x20 },
	{ CCI_REG8(0xb670), 0x10 },
	{ CCI_REG8(0xb671), 0x10 },
	{ CCI_REG8(0x3900), 0x00 },
	{ CCI_REG8(0x3901), 0x00 },
	{ CCI_REG8(0x3237), 0x00 },
	{ CCI_REG8(0x30ac), 0x00 },
};

/*
 * The colour filter is Quad Bayer: the full resolution readout carries 2x2
 * same colour pixel groups and needs remosaicing, which no media bus format
 * describes. Only the 2x2 binned mode, which is a regular Bayer image, is
 * provided.
 */
static const struct imx376_mode imx376_modes[] = {
	{
		/* 2x2 binned */
		.width = 2592,
		.height = 1940,
		.hts = 5624,
		.vts = 2132,
		.crop = { 0, 0, 5184, 3880 },
		.link_freq_index = IMX376_LINK_FREQ_218MHZ,
		.regs = imx376_2592x1940_regs,
		.num_regs = ARRAY_SIZE(imx376_2592x1940_regs),
	},
};

static bool imx376_mode_usable(struct imx376 *imx376,
			       const struct imx376_mode *mode)
{
	return imx376->link_freq_bitmap & BIT(mode->link_freq_index);
}

static const struct imx376_mode *imx376_find_mode(struct imx376 *imx376,
						  u32 width, u32 height)
{
	const struct imx376_mode *best = NULL;
	unsigned int i, err, best_err = UINT_MAX;

	for (i = 0; i < ARRAY_SIZE(imx376_modes); i++) {
		const struct imx376_mode *mode = &imx376_modes[i];

		if (!imx376_mode_usable(imx376, mode))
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

static u32 imx376_get_format_code(struct imx376 *imx376)
{
	unsigned int i;

	i = (imx376->vflip->val ? 2 : 0) | (imx376->hflip->val ? 1 : 0);

	return imx376_mbus_formats[i];
}

static int imx376_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct imx376 *imx376 = container_of(ctrl->handler, struct imx376,
					     ctrl_handler);
	const struct imx376_mode *mode = imx376->mode;
	struct v4l2_subdev_state *state;
	struct v4l2_mbus_framefmt *fmt;
	s64 exposure_max;
	int ret;

	switch (ctrl->id) {
	case V4L2_CID_VBLANK:
		/* Keep the exposure inside the new frame length */
		exposure_max = mode->height + ctrl->val - IMX376_EXPOSURE_MARGIN;
		__v4l2_ctrl_modify_range(imx376->exposure,
					 imx376->exposure->minimum,
					 exposure_max,
					 imx376->exposure->step,
					 imx376->exposure->default_value);
		break;
	case V4L2_CID_HFLIP:
	case V4L2_CID_VFLIP:
		/* The flips are written when streaming starts */
		state = v4l2_subdev_get_locked_active_state(&imx376->sd);
		fmt = v4l2_subdev_state_get_format(state, 0);
		fmt->code = imx376_get_format_code(imx376);
		return 0;
	}

	/* Controls are written when the sensor is powered up for streaming */
	if (!pm_runtime_get_if_active(imx376->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		ret = cci_write(imx376->regmap, IMX376_REG_EXPOSURE,
				ctrl->val, NULL);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = cci_write(imx376->regmap, IMX376_REG_ANALOG_GAIN,
				ctrl->val, NULL);
		break;
	case V4L2_CID_VBLANK:
		ret = cci_write(imx376->regmap, IMX376_REG_FRAME_LENGTH,
				mode->height + ctrl->val, NULL);
		break;
	case V4L2_CID_TEST_PATTERN:
		ret = cci_write(imx376->regmap, IMX376_REG_TEST_PATTERN,
				ctrl->val, NULL);
		break;
	default:
		ret = 0;
		break;
	}

	pm_runtime_put_autosuspend(imx376->dev);

	return ret;
}

static const struct v4l2_ctrl_ops imx376_ctrl_ops = {
	.s_ctrl = imx376_set_ctrl,
};

static int imx376_init_controls(struct imx376 *imx376)
{
	struct v4l2_ctrl_handler *hdl = &imx376->ctrl_handler;
	const struct imx376_mode *mode = imx376->mode;
	struct v4l2_fwnode_device_properties props;
	s64 hblank, vblank, exposure_max;
	int ret;

	v4l2_ctrl_handler_init(hdl, 12);

	imx376->link_freq = v4l2_ctrl_new_int_menu(hdl, &imx376_ctrl_ops,
						   V4L2_CID_LINK_FREQ,
						   ARRAY_SIZE(imx376_link_freq_menu) - 1,
						   mode->link_freq_index,
						   imx376_link_freq_menu);
	if (imx376->link_freq)
		imx376->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	v4l2_ctrl_new_std(hdl, &imx376_ctrl_ops, V4L2_CID_PIXEL_RATE,
			  IMX376_PIXEL_RATE, IMX376_PIXEL_RATE, 1,
			  IMX376_PIXEL_RATE);

	hblank = mode->hts - mode->width;
	imx376->hblank = v4l2_ctrl_new_std(hdl, &imx376_ctrl_ops,
					   V4L2_CID_HBLANK, hblank, hblank, 1,
					   hblank);
	if (imx376->hblank)
		imx376->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	vblank = mode->vts - mode->height;
	imx376->vblank = v4l2_ctrl_new_std(hdl, &imx376_ctrl_ops,
					   V4L2_CID_VBLANK, vblank,
					   IMX376_FRAME_LENGTH_MAX - mode->height,
					   1, vblank);

	exposure_max = mode->vts - IMX376_EXPOSURE_MARGIN;
	imx376->exposure = v4l2_ctrl_new_std(hdl, &imx376_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					     IMX376_EXPOSURE_MIN, exposure_max,
					     IMX376_EXPOSURE_STEP,
					     exposure_max);

	v4l2_ctrl_new_std(hdl, &imx376_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  IMX376_ANALOG_GAIN_MIN, IMX376_ANALOG_GAIN_MAX,
			  IMX376_ANALOG_GAIN_STEP, IMX376_ANALOG_GAIN_DEFAULT);

	v4l2_ctrl_new_std_menu_items(hdl, &imx376_ctrl_ops,
				     V4L2_CID_TEST_PATTERN,
				     ARRAY_SIZE(imx376_test_pattern_menu) - 1,
				     0, 0, imx376_test_pattern_menu);

	imx376->hflip = v4l2_ctrl_new_std(hdl, &imx376_ctrl_ops,
					  V4L2_CID_HFLIP, 0, 1, 1, 0);
	if (imx376->hflip)
		imx376->hflip->flags |= V4L2_CTRL_FLAG_MODIFY_LAYOUT;

	imx376->vflip = v4l2_ctrl_new_std(hdl, &imx376_ctrl_ops,
					  V4L2_CID_VFLIP, 0, 1, 1, 0);
	if (imx376->vflip)
		imx376->vflip->flags |= V4L2_CTRL_FLAG_MODIFY_LAYOUT;

	ret = v4l2_fwnode_device_parse(imx376->dev, &props);
	if (ret)
		goto error_free_hdl;

	ret = v4l2_ctrl_new_fwnode_properties(hdl, &imx376_ctrl_ops, &props);
	if (ret)
		goto error_free_hdl;

	if (hdl->error) {
		ret = hdl->error;
		goto error_free_hdl;
	}

	imx376->sd.ctrl_handler = hdl;

	return 0;

error_free_hdl:
	v4l2_ctrl_handler_free(hdl);

	return ret;
}

static int imx376_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct imx376 *imx376 = to_imx376(sd);
	const struct imx376_mode *mode = imx376->mode;
	int ret;

	ret = pm_runtime_resume_and_get(imx376->dev);
	if (ret)
		return ret;

	ret = cci_multi_reg_write(imx376->regmap, imx376_init_regs,
				  ARRAY_SIZE(imx376_init_regs), NULL);
	cci_multi_reg_write(imx376->regmap, mode->regs, mode->num_regs, &ret);
	cci_write(imx376->regmap, IMX376_REG_ORIENTATION,
		  (imx376->hflip->val ? IMX376_HFLIP : 0) |
		  (imx376->vflip->val ? IMX376_VFLIP : 0), &ret);
	if (ret)
		goto error;

	ret = __v4l2_ctrl_handler_setup(imx376->sd.ctrl_handler);
	if (ret)
		goto error;

	ret = cci_write(imx376->regmap, IMX376_REG_MODE_SELECT,
			IMX376_MODE_STREAMING, NULL);
	if (ret)
		goto error;

	/* The Bayer order must not change while streaming */
	__v4l2_ctrl_grab(imx376->hflip, true);
	__v4l2_ctrl_grab(imx376->vflip, true);

	return 0;

error:
	dev_err(imx376->dev, "failed to start streaming: %d\n", ret);
	pm_runtime_put_autosuspend(imx376->dev);

	return ret;
}

static int imx376_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct imx376 *imx376 = to_imx376(sd);
	int ret;

	ret = cci_write(imx376->regmap, IMX376_REG_MODE_SELECT,
			IMX376_MODE_STANDBY, NULL);
	if (ret)
		dev_err(imx376->dev, "failed to stop streaming: %d\n", ret);

	__v4l2_ctrl_grab(imx376->hflip, false);
	__v4l2_ctrl_grab(imx376->vflip, false);

	pm_runtime_put_autosuspend(imx376->dev);

	/* On an error the core would take the stream as still enabled */
	return 0;
}

static void imx376_update_pad_format(struct imx376 *imx376,
				     const struct imx376_mode *mode,
				     struct v4l2_mbus_framefmt *fmt)
{
	fmt->code = imx376_get_format_code(imx376);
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

static int imx376_set_pad_format(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_format *fmt)
{
	struct imx376 *imx376 = to_imx376(sd);
	const struct imx376_mode *mode;
	s64 hblank, vblank, exposure_max;
	int ret;

	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE &&
	    v4l2_subdev_is_streaming(sd))
		return -EBUSY;

	mode = imx376_find_mode(imx376, fmt->format.width,
				fmt->format.height);

	imx376_update_pad_format(imx376, mode, &fmt->format);
	*v4l2_subdev_state_get_format(state, 0) = fmt->format;
	*v4l2_subdev_state_get_crop(state, 0) = mode->crop;

	if (fmt->which == V4L2_SUBDEV_FORMAT_TRY || imx376->mode == mode)
		return 0;

	imx376->mode = mode;

	ret = __v4l2_ctrl_s_ctrl(imx376->link_freq, mode->link_freq_index);
	if (ret)
		return ret;

	hblank = mode->hts - mode->width;
	ret = __v4l2_ctrl_modify_range(imx376->hblank, hblank, hblank, 1,
				       hblank);
	if (ret)
		return ret;

	vblank = mode->vts - mode->height;
	ret = __v4l2_ctrl_modify_range(imx376->vblank, vblank,
				       IMX376_FRAME_LENGTH_MAX - mode->height,
				       1, vblank);
	if (ret)
		return ret;

	ret = __v4l2_ctrl_s_ctrl(imx376->vblank, vblank);
	if (ret)
		return ret;

	exposure_max = mode->vts - IMX376_EXPOSURE_MARGIN;
	return __v4l2_ctrl_modify_range(imx376->exposure, IMX376_EXPOSURE_MIN,
					exposure_max, IMX376_EXPOSURE_STEP,
					exposure_max);
}

static int imx376_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	struct imx376 *imx376 = to_imx376(sd);

	/* One code at a time, which one depends on the flip controls */
	if (code->index > 0)
		return -EINVAL;

	code->code = imx376_get_format_code(imx376);

	return 0;
}

static int imx376_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	struct imx376 *imx376 = to_imx376(sd);
	unsigned int i, n = 0;

	if (fse->code != imx376_get_format_code(imx376))
		return -EINVAL;

	for (i = 0; i < ARRAY_SIZE(imx376_modes); i++) {
		const struct imx376_mode *mode = &imx376_modes[i];

		if (!imx376_mode_usable(imx376, mode))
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

static int imx376_get_selection(struct v4l2_subdev *sd,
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
		sel->r.width = IMX376_NATIVE_WIDTH;
		sel->r.height = IMX376_NATIVE_HEIGHT;
		return 0;
	default:
		return -EINVAL;
	}
}

static int imx376_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	struct imx376 *imx376 = to_imx376(sd);
	struct v4l2_subdev_format fmt = {
		.which = V4L2_SUBDEV_FORMAT_TRY,
		.pad = 0,
		.format = {
			.width = imx376->mode->width,
			.height = imx376->mode->height,
		},
	};

	return imx376_set_pad_format(sd, state, &fmt);
}

static const struct v4l2_subdev_video_ops imx376_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops imx376_pad_ops = {
	.set_fmt = imx376_set_pad_format,
	.get_fmt = v4l2_subdev_get_fmt,
	.get_selection = imx376_get_selection,
	.enum_mbus_code = imx376_enum_mbus_code,
	.enum_frame_size = imx376_enum_frame_size,
	.enable_streams = imx376_enable_streams,
	.disable_streams = imx376_disable_streams,
};

static const struct v4l2_subdev_ops imx376_subdev_ops = {
	.video = &imx376_video_ops,
	.pad = &imx376_pad_ops,
};

static const struct v4l2_subdev_internal_ops imx376_internal_ops = {
	.init_state = imx376_init_state,
};

static const struct media_entity_operations imx376_entity_ops = {
	.link_validate = v4l2_subdev_link_validate,
};

static int imx376_identify_sensor(struct imx376 *imx376)
{
	u64 val;
	int ret;

	ret = cci_read(imx376->regmap, IMX376_REG_CHIP_ID, &val, NULL);
	if (ret)
		return dev_err_probe(imx376->dev, ret,
				     "failed to read chip id\n");

	if (val != IMX376_CHIP_ID)
		return dev_err_probe(imx376->dev, -ENODEV,
				     "chip id mismatch: %x!=%llx\n",
				     IMX376_CHIP_ID, val);

	return 0;
}

static int imx376_check_hwcfg(struct imx376 *imx376)
{
	struct fwnode_handle *fwnode = dev_fwnode(imx376->dev), *ep;
	struct v4l2_fwnode_endpoint bus_cfg = {
		.bus_type = V4L2_MBUS_CSI2_DPHY,
	};
	int ret;

	ep = fwnode_graph_get_next_endpoint(fwnode, NULL);
	if (!ep)
		return dev_err_probe(imx376->dev, -EINVAL, "no endpoint\n");

	ret = v4l2_fwnode_endpoint_alloc_parse(ep, &bus_cfg);
	fwnode_handle_put(ep);
	if (ret)
		return dev_err_probe(imx376->dev, ret,
				     "failed to parse endpoint\n");

	if (bus_cfg.bus.mipi_csi2.num_data_lanes != IMX376_DATA_LANES) {
		ret = dev_err_probe(imx376->dev, -EINVAL,
				    "%u data lanes, only %u supported\n",
				    bus_cfg.bus.mipi_csi2.num_data_lanes,
				    IMX376_DATA_LANES);
		goto out_free;
	}

	ret = v4l2_link_freq_to_bitmap(imx376->dev, bus_cfg.link_frequencies,
				       bus_cfg.nr_of_link_frequencies,
				       imx376_link_freq_menu,
				       ARRAY_SIZE(imx376_link_freq_menu),
				       &imx376->link_freq_bitmap);

out_free:
	v4l2_fwnode_endpoint_free(&bus_cfg);

	return ret;
}

static int imx376_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct imx376 *imx376 = to_imx376(sd);
	unsigned int i;
	int ret;

	for (i = 0; i < IMX376_NUM_SUPPLIES; i++) {
		ret = regulator_enable(imx376->supplies[i].consumer);
		if (ret)
			goto error_regulators;
		usleep_range(1000, 2000);
	}

	ret = clk_prepare_enable(imx376->mclk);
	if (ret)
		goto error_regulators;

	gpiod_set_value_cansleep(imx376->reset_gpio, 0);
	usleep_range(10000, 11000);

	return 0;

error_regulators:
	while (i--)
		regulator_disable(imx376->supplies[i].consumer);

	return ret;
}

static int imx376_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct imx376 *imx376 = to_imx376(sd);
	unsigned int i;

	gpiod_set_value_cansleep(imx376->reset_gpio, 1);
	clk_disable_unprepare(imx376->mclk);

	for (i = IMX376_NUM_SUPPLIES; i--; )
		regulator_disable(imx376->supplies[i].consumer);

	return 0;
}

static int imx376_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct imx376 *imx376;
	unsigned long freq;
	unsigned int i;
	int ret;

	imx376 = devm_kzalloc(dev, sizeof(*imx376), GFP_KERNEL);
	if (!imx376)
		return -ENOMEM;

	imx376->dev = dev;
	v4l2_i2c_subdev_init(&imx376->sd, client, &imx376_subdev_ops);

	imx376->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(imx376->regmap))
		return dev_err_probe(dev, PTR_ERR(imx376->regmap),
				     "failed to init CCI\n");

	imx376->mclk = devm_v4l2_sensor_clk_get(dev, NULL);
	if (IS_ERR(imx376->mclk))
		return dev_err_probe(dev, PTR_ERR(imx376->mclk),
				     "failed to get MCLK\n");

	freq = clk_get_rate(imx376->mclk);
	if (freq != IMX376_MCLK_FREQ_24MHZ)
		return dev_err_probe(dev, -EINVAL,
				     "MCLK %lu Hz not supported\n", freq);

	ret = imx376_check_hwcfg(imx376);
	if (ret)
		return ret;

	imx376->reset_gpio = devm_gpiod_get_optional(dev, "reset",
						     GPIOD_OUT_HIGH);
	if (IS_ERR(imx376->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(imx376->reset_gpio),
				     "failed to get reset GPIO\n");

	for (i = 0; i < IMX376_NUM_SUPPLIES; i++)
		imx376->supplies[i].supply = imx376_supply_names[i];

	ret = devm_regulator_bulk_get(dev, IMX376_NUM_SUPPLIES,
				      imx376->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get supplies\n");

	ret = imx376_power_on(dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to power on\n");

	ret = imx376_identify_sensor(imx376);
	if (ret)
		goto error_power_off;

	imx376->mode = imx376_find_mode(imx376, IMX376_NATIVE_WIDTH,
					IMX376_NATIVE_HEIGHT);

	ret = imx376_init_controls(imx376);
	if (ret) {
		dev_err_probe(dev, ret, "failed to init controls\n");
		goto error_power_off;
	}

	imx376->sd.state_lock = imx376->ctrl_handler.lock;
	imx376->sd.internal_ops = &imx376_internal_ops;
	imx376->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	imx376->sd.entity.ops = &imx376_entity_ops;
	imx376->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	imx376->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&imx376->sd.entity, 1, &imx376->pad);
	if (ret) {
		dev_err_probe(dev, ret, "failed to init media pads\n");
		goto error_free_ctrls;
	}

	ret = v4l2_subdev_init_finalize(&imx376->sd);
	if (ret) {
		dev_err_probe(dev, ret, "failed to init subdev\n");
		goto error_media_cleanup;
	}

	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);

	ret = v4l2_async_register_subdev_sensor(&imx376->sd);
	if (ret) {
		dev_err_probe(dev, ret, "failed to register subdev\n");
		goto error_subdev_cleanup;
	}

	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_idle(dev);

	return 0;

error_subdev_cleanup:
	v4l2_subdev_cleanup(&imx376->sd);
	pm_runtime_disable(dev);
	pm_runtime_set_suspended(dev);
error_media_cleanup:
	media_entity_cleanup(&imx376->sd.entity);
error_free_ctrls:
	v4l2_ctrl_handler_free(&imx376->ctrl_handler);
error_power_off:
	imx376_power_off(dev);

	return ret;
}

static void imx376_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct imx376 *imx376 = to_imx376(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&imx376->ctrl_handler);

	pm_runtime_disable(imx376->dev);
	if (!pm_runtime_status_suspended(imx376->dev)) {
		imx376_power_off(imx376->dev);
		pm_runtime_set_suspended(imx376->dev);
	}
}

static DEFINE_RUNTIME_DEV_PM_OPS(imx376_pm_ops, imx376_power_off,
				 imx376_power_on, NULL);

static const struct of_device_id imx376_of_match[] = {
	{ .compatible = "sony,imx376" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, imx376_of_match);

static struct i2c_driver imx376_i2c_driver = {
	.driver = {
		.name = "imx376",
		.pm = pm_ptr(&imx376_pm_ops),
		.of_match_table = imx376_of_match,
	},
	.probe = imx376_probe,
	.remove = imx376_remove,
};
module_i2c_driver(imx376_i2c_driver);

MODULE_AUTHOR("Santhosh <santhosh.user.why.red@gmail.com>");
MODULE_DESCRIPTION("Sony IMX376 image sensor driver");
MODULE_LICENSE("GPL");
