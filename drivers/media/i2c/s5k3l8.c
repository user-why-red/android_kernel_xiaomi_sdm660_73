// SPDX-License-Identifier: GPL-2.0
/*
 * Samsung S5K3L8 image sensor driver
 *
 * Copyright (c) 2027, Santhosh <santhosh.user.why.red@gmail.com>
 *
 * Register settings from the vendor camera stack of the Xiaomi Redmi Note 5
 * Pro (whyred). The test pattern and the wait for the last frame are done as in
 * the kernel that Xiaomi published for the Redmi 6A (cactus).
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/iopoll.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <linux/units.h>
#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>

#define S5K3L8_MCLK_FREQ_24MHZ		(24 * HZ_PER_MHZ)
#define S5K3L8_DATA_LANES		4

/* The pixel rate is the same in all modes */
#define S5K3L8_PIXEL_RATE		(566400 * HZ_PER_KHZ)

/* Register map is similar to MIPI CCS compliant camera sensors */
#define S5K3L8_REG_CHIP_ID		CCI_REG16(0x0000)
#define S5K3L8_CHIP_ID			0x30c8

/* Counts the frames, and is 0xff when none is being sent */
#define S5K3L8_REG_FRAME_COUNT		CCI_REG8(0x0005)
#define S5K3L8_FRAME_COUNT_IDLE		0xff

/* The low byte is the image orientation */
#define S5K3L8_REG_MODE_SELECT		CCI_REG16(0x0100)
#define S5K3L8_MODE_STANDBY		0x0000
#define S5K3L8_MODE_STREAMING		0x0100
#define S5K3L8_HFLIP			BIT(0)
#define S5K3L8_VFLIP			BIT(1)

#define S5K3L8_REG_EXPOSURE		CCI_REG16(0x0202)
#define S5K3L8_EXPOSURE_MIN		4
#define S5K3L8_EXPOSURE_STEP		1
#define S5K3L8_EXPOSURE_MARGIN		5

/* Analogue gain is code / 32, from 1x to 16x */
#define S5K3L8_REG_ANALOG_GAIN		CCI_REG16(0x0204)
#define S5K3L8_ANALOG_GAIN_MIN		32
#define S5K3L8_ANALOG_GAIN_MAX		512
#define S5K3L8_ANALOG_GAIN_STEP		1
#define S5K3L8_ANALOG_GAIN_DEFAULT	32

#define S5K3L8_REG_FRAME_LENGTH		CCI_REG16(0x0340)
#define S5K3L8_FRAME_LENGTH_MAX		0xffff

#define S5K3L8_NATIVE_WIDTH		4224
#define S5K3L8_NATIVE_HEIGHT		3136
#define S5K3L8_ACTIVE_LEFT		8
#define S5K3L8_ACTIVE_TOP		8
#define S5K3L8_ACTIVE_WIDTH		4208
#define S5K3L8_ACTIVE_HEIGHT		3120

#define to_s5k3l8(_sd)			container_of(_sd, struct s5k3l8, sd)

enum {
	S5K3L8_LINK_FREQ_562MHZ,
};

static const s64 s5k3l8_link_freq_menu[] = {
	[S5K3L8_LINK_FREQ_562MHZ] = 562 * HZ_PER_MHZ,
};

/* Bayer order by flip, indexed by (vflip << 1) | hflip */
static const u32 s5k3l8_mbus_formats[] = {
	MEDIA_BUS_FMT_SGRBG10_1X10,	MEDIA_BUS_FMT_SRGGB10_1X10,
	MEDIA_BUS_FMT_SBGGR10_1X10,	MEDIA_BUS_FMT_SGBRG10_1X10,
};

static const char * const s5k3l8_test_pattern_menu[] = {
	"Disabled",
	"Colour bars",
};

/* In power up order */
static const char * const s5k3l8_supply_names[] = {
	"vdda",		/* Analogue power */
	"vddio",	/* Digital I/O power */
	"vddd",		/* Digital core power */
};

#define S5K3L8_NUM_SUPPLIES		ARRAY_SIZE(s5k3l8_supply_names)

struct s5k3l8_mode {
	u32 width;
	u32 height;
	u32 hts;			/* Line length in pixels */
	u32 vts;			/* Default frame length in lines */
	struct v4l2_rect crop;		/* Analogue crop in the pixel array */
	unsigned int link_freq_index;
	const struct cci_reg_sequence *regs;
	unsigned int num_regs;
};

struct s5k3l8 {
	struct device *dev;
	struct regmap *regmap;
	struct clk *mclk;
	struct gpio_desc *reset_gpio;
	struct regulator_bulk_data supplies[S5K3L8_NUM_SUPPLIES];

	struct v4l2_subdev sd;
	struct media_pad pad;

	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *hflip;
	struct v4l2_ctrl *vflip;

	/* Link frequencies from the firmware, as s5k3l8_link_freq_menu bits */
	unsigned long link_freq_bitmap;

	/* The sensor has the init table, until its power is turned off */
	bool initialized;

	const struct s5k3l8_mode *mode;
};

/*
 * Written once after power on. The first part is a patch for the firmware of the
 * sensor, which goes to its RAM through the window at 0x6028.
 */
static const struct cci_reg_sequence s5k3l8_init_regs[] = {
	{ CCI_REG16(0x6028), 0x4000 },
	{ CCI_REG16(0x6214), 0xffff },
	{ CCI_REG16(0x6216), 0xffff },
	{ CCI_REG16(0x6218), 0x0000 },
	{ CCI_REG16(0x621a), 0x0000 },
	{ CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0x2450 },
	{ CCI_REG16(0x6f12), 0x0448 },
	{ CCI_REG16(0x6f12), 0x0349 },
	{ CCI_REG16(0x6f12), 0x0160 },
	{ CCI_REG16(0x6f12), 0xc26a },
	{ CCI_REG16(0x6f12), 0x511a },
	{ CCI_REG16(0x6f12), 0x8180 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x48b8 },
	{ CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0x2588 },
	{ CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0x16c0 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x10b5 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x5df8 },
	{ CCI_REG16(0x6f12), 0x2748 },
	{ CCI_REG16(0x6f12), 0x4078 },
	{ CCI_REG16(0x6f12), 0x0028 },
	{ CCI_REG16(0x6f12), 0x0ad0 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x5cf8 },
	{ CCI_REG16(0x6f12), 0x2549 },
	{ CCI_REG16(0x6f12), 0xb1f8 },
	{ CCI_REG16(0x6f12), 0x1403 },
	{ CCI_REG16(0x6f12), 0x4200 },
	{ CCI_REG16(0x6f12), 0x2448 },
	{ CCI_REG16(0x6f12), 0x4282 },
	{ CCI_REG16(0x6f12), 0x91f8 },
	{ CCI_REG16(0x6f12), 0x9610 },
	{ CCI_REG16(0x6f12), 0x4187 },
	{ CCI_REG16(0x6f12), 0x10bd },
	{ CCI_REG16(0x6f12), 0x70b5 },
	{ CCI_REG16(0x6f12), 0x0446 },
	{ CCI_REG16(0x6f12), 0x2148 },
	{ CCI_REG16(0x6f12), 0x0022 },
	{ CCI_REG16(0x6f12), 0x4068 },
	{ CCI_REG16(0x6f12), 0x86b2 },
	{ CCI_REG16(0x6f12), 0x050c },
	{ CCI_REG16(0x6f12), 0x3146 },
	{ CCI_REG16(0x6f12), 0x2846 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x4cf8 },
	{ CCI_REG16(0x6f12), 0x2046 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x4ef8 },
	{ CCI_REG16(0x6f12), 0x14f8 },
	{ CCI_REG16(0x6f12), 0x680f },
	{ CCI_REG16(0x6f12), 0x6178 },
	{ CCI_REG16(0x6f12), 0x40ea },
	{ CCI_REG16(0x6f12), 0x4100 },
	{ CCI_REG16(0x6f12), 0x1749 },
	{ CCI_REG16(0x6f12), 0xc886 },
	{ CCI_REG16(0x6f12), 0x1848 },
	{ CCI_REG16(0x6f12), 0x2278 },
	{ CCI_REG16(0x6f12), 0x007c },
	{ CCI_REG16(0x6f12), 0x4240 },
	{ CCI_REG16(0x6f12), 0x1348 },
	{ CCI_REG16(0x6f12), 0xa230 },
	{ CCI_REG16(0x6f12), 0x8378 },
	{ CCI_REG16(0x6f12), 0x43ea },
	{ CCI_REG16(0x6f12), 0xc202 },
	{ CCI_REG16(0x6f12), 0x0378 },
	{ CCI_REG16(0x6f12), 0x4078 },
	{ CCI_REG16(0x6f12), 0x9b00 },
	{ CCI_REG16(0x6f12), 0x43ea },
	{ CCI_REG16(0x6f12), 0x4000 },
	{ CCI_REG16(0x6f12), 0x0243 },
	{ CCI_REG16(0x6f12), 0xd0b2 },
	{ CCI_REG16(0x6f12), 0x0882 },
	{ CCI_REG16(0x6f12), 0x3146 },
	{ CCI_REG16(0x6f12), 0x2846 },
	{ CCI_REG16(0x6f12), 0xbde8 },
	{ CCI_REG16(0x6f12), 0x7040 },
	{ CCI_REG16(0x6f12), 0x0122 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x2ab8 },
	{ CCI_REG16(0x6f12), 0x10b5 },
	{ CCI_REG16(0x6f12), 0x0022 },
	{ CCI_REG16(0x6f12), 0xaff2 },
	{ CCI_REG16(0x6f12), 0x8701 },
	{ CCI_REG16(0x6f12), 0x0b48 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x2df8 },
	{ CCI_REG16(0x6f12), 0x084c },
	{ CCI_REG16(0x6f12), 0x0022 },
	{ CCI_REG16(0x6f12), 0xaff2 },
	{ CCI_REG16(0x6f12), 0x6d01 },
	{ CCI_REG16(0x6f12), 0x2060 },
	{ CCI_REG16(0x6f12), 0x0848 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x25f8 },
	{ CCI_REG16(0x6f12), 0x6060 },
	{ CCI_REG16(0x6f12), 0x10bd },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0x0550 },
	{ CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0x0c60 },
	{ CCI_REG16(0x6f12), 0x4000 },
	{ CCI_REG16(0x6f12), 0xd000 },
	{ CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0x2580 },
	{ CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0x16f0 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x2221 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x2249 },
	{ CCI_REG16(0x6f12), 0x42f2 },
	{ CCI_REG16(0x6f12), 0x351c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x000c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x42f2 },
	{ CCI_REG16(0x6f12), 0xe11c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x000c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x40f2 },
	{ CCI_REG16(0x6f12), 0x077c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x000c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x42f2 },
	{ CCI_REG16(0x6f12), 0x492c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x000c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x4bf2 },
	{ CCI_REG16(0x6f12), 0x453c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x000c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x30c8 },
	{ CCI_REG16(0x6f12), 0x0157 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0003 },
	{ CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0x1082 },
	{ CCI_REG16(0x6f12), 0x8010 },
	{ CCI_REG16(0x6028), 0x4000 },
	{ CCI_REG16(0x31ce), 0x0001 },
	{ CCI_REG16(0x0200), 0x00c6 },
	{ CCI_REG16(0x3734), 0x0010 },
	{ CCI_REG16(0x3736), 0x0001 },
	{ CCI_REG16(0x3738), 0x0001 },
	{ CCI_REG16(0x37cc), 0x0001 },
	{ CCI_REG16(0x3744), 0x0100 },
	{ CCI_REG16(0x3762), 0x0105 },
	{ CCI_REG16(0x3764), 0x0105 },
	{ CCI_REG16(0x376a), 0x00f0 },
	{ CCI_REG16(0x344a), 0x000f },
	{ CCI_REG16(0x344c), 0x003d },
	{ CCI_REG16(0xf460), 0x0030 },
	{ CCI_REG16(0xf414), 0x24c2 },
	{ CCI_REG16(0xf416), 0x0183 },
	{ CCI_REG16(0xf468), 0x4005 },
	{ CCI_REG16(0x3424), 0x0a07 },
	{ CCI_REG16(0x3426), 0x0f07 },
	{ CCI_REG16(0x3428), 0x0f07 },
	{ CCI_REG16(0x341e), 0x0804 },
	{ CCI_REG16(0x3420), 0x0c0c },
	{ CCI_REG16(0x3422), 0x2d2d },
	{ CCI_REG16(0xf462), 0x003a },
	{ CCI_REG16(0x3450), 0x0010 },
	{ CCI_REG16(0x3452), 0x0010 },
	{ CCI_REG16(0xf446), 0x0020 },
	{ CCI_REG16(0xf44e), 0x000c },
	{ CCI_REG16(0x31fa), 0x0007 },
	{ CCI_REG16(0x31fc), 0x0161 },
	{ CCI_REG16(0x31fe), 0x0009 },
	{ CCI_REG16(0x3200), 0x000c },
	{ CCI_REG16(0x3202), 0x007f },
	{ CCI_REG16(0x3204), 0x00a2 },
	{ CCI_REG16(0x3206), 0x007d },
	{ CCI_REG16(0x3208), 0x00a4 },
	{ CCI_REG16(0x3334), 0x00a7 },
	{ CCI_REG16(0x3336), 0x00a5 },
	{ CCI_REG16(0x3338), 0x0033 },
	{ CCI_REG16(0x333a), 0x0006 },
	{ CCI_REG16(0x333c), 0x009f },
	{ CCI_REG16(0x333e), 0x008c },
	{ CCI_REG16(0x3340), 0x002d },
	{ CCI_REG16(0x3342), 0x000a },
	{ CCI_REG16(0x3344), 0x002f },
	{ CCI_REG16(0x3346), 0x0008 },
	{ CCI_REG16(0x3348), 0x009f },
	{ CCI_REG16(0x334a), 0x008c },
	{ CCI_REG16(0x334c), 0x002d },
	{ CCI_REG16(0x334e), 0x000a },
	{ CCI_REG16(0x3350), 0x000a },
	{ CCI_REG16(0x320a), 0x007b },
	{ CCI_REG16(0x320c), 0x0161 },
	{ CCI_REG16(0x320e), 0x007f },
	{ CCI_REG16(0x3210), 0x015f },
	{ CCI_REG16(0x3212), 0x007b },
	{ CCI_REG16(0x3214), 0x00b0 },
	{ CCI_REG16(0x3216), 0x0009 },
	{ CCI_REG16(0x3218), 0x0038 },
	{ CCI_REG16(0x321a), 0x0009 },
	{ CCI_REG16(0x321c), 0x0031 },
	{ CCI_REG16(0x321e), 0x0009 },
	{ CCI_REG16(0x3220), 0x0038 },
	{ CCI_REG16(0x3222), 0x0009 },
	{ CCI_REG16(0x3224), 0x007b },
	{ CCI_REG16(0x3226), 0x0001 },
	{ CCI_REG16(0x3228), 0x0010 },
	{ CCI_REG16(0x322a), 0x00a2 },
	{ CCI_REG16(0x322c), 0x00b1 },
	{ CCI_REG16(0x322e), 0x0002 },
	{ CCI_REG16(0x3230), 0x015d },
	{ CCI_REG16(0x3232), 0x0001 },
	{ CCI_REG16(0x3234), 0x015d },
	{ CCI_REG16(0x3236), 0x0001 },
	{ CCI_REG16(0x3238), 0x000b },
	{ CCI_REG16(0x323a), 0x0016 },
	{ CCI_REG16(0x323c), 0x000d },
	{ CCI_REG16(0x323e), 0x001c },
	{ CCI_REG16(0x3240), 0x000d },
	{ CCI_REG16(0x3242), 0x0054 },
	{ CCI_REG16(0x3244), 0x007b },
	{ CCI_REG16(0x3246), 0x00cc },
	{ CCI_REG16(0x3248), 0x015d },
	{ CCI_REG16(0x324a), 0x007e },
	{ CCI_REG16(0x324c), 0x0095 },
	{ CCI_REG16(0x324e), 0x0085 },
	{ CCI_REG16(0x3250), 0x009d },
	{ CCI_REG16(0x3252), 0x008d },
	{ CCI_REG16(0x3254), 0x009d },
	{ CCI_REG16(0x3256), 0x007e },
	{ CCI_REG16(0x3258), 0x0080 },
	{ CCI_REG16(0x325a), 0x0001 },
	{ CCI_REG16(0x325c), 0x0005 },
	{ CCI_REG16(0x325e), 0x0085 },
	{ CCI_REG16(0x3260), 0x009d },
	{ CCI_REG16(0x3262), 0x0001 },
	{ CCI_REG16(0x3264), 0x0005 },
	{ CCI_REG16(0x3266), 0x007e },
	{ CCI_REG16(0x3268), 0x0080 },
	{ CCI_REG16(0x326a), 0x0053 },
	{ CCI_REG16(0x326c), 0x007d },
	{ CCI_REG16(0x326e), 0x00cb },
	{ CCI_REG16(0x3270), 0x015e },
	{ CCI_REG16(0x3272), 0x0001 },
	{ CCI_REG16(0x3274), 0x0005 },
	{ CCI_REG16(0x3276), 0x0009 },
	{ CCI_REG16(0x3278), 0x000c },
	{ CCI_REG16(0x327a), 0x007e },
	{ CCI_REG16(0x327c), 0x0098 },
	{ CCI_REG16(0x327e), 0x0009 },
	{ CCI_REG16(0x3280), 0x000c },
	{ CCI_REG16(0x3282), 0x007e },
	{ CCI_REG16(0x3284), 0x0080 },
	{ CCI_REG16(0x3286), 0x0044 },
	{ CCI_REG16(0x3288), 0x0163 },
	{ CCI_REG16(0x328a), 0x0045 },
	{ CCI_REG16(0x328c), 0x0047 },
	{ CCI_REG16(0x328e), 0x007d },
	{ CCI_REG16(0x3290), 0x0080 },
	{ CCI_REG16(0x3292), 0x015f },
	{ CCI_REG16(0x3294), 0x0162 },
	{ CCI_REG16(0x3296), 0x007d },
	{ CCI_REG16(0x3298), 0x0000 },
	{ CCI_REG16(0x329a), 0x0000 },
	{ CCI_REG16(0x329c), 0x0000 },
	{ CCI_REG16(0x329e), 0x0000 },
	{ CCI_REG16(0x32a0), 0x0008 },
	{ CCI_REG16(0x32a2), 0x0010 },
	{ CCI_REG16(0x32a4), 0x0018 },
	{ CCI_REG16(0x32a6), 0x0020 },
	{ CCI_REG16(0x32a8), 0x0000 },
	{ CCI_REG16(0x32aa), 0x0008 },
	{ CCI_REG16(0x32ac), 0x0010 },
	{ CCI_REG16(0x32ae), 0x0018 },
	{ CCI_REG16(0x32b0), 0x0020 },
	{ CCI_REG16(0x32b2), 0x0020 },
	{ CCI_REG16(0x32b4), 0x0020 },
	{ CCI_REG16(0x32b6), 0x0020 },
	{ CCI_REG16(0x32b8), 0x0000 },
	{ CCI_REG16(0x32ba), 0x0000 },
	{ CCI_REG16(0x32bc), 0x0000 },
	{ CCI_REG16(0x32be), 0x0000 },
	{ CCI_REG16(0x32c0), 0x0000 },
	{ CCI_REG16(0x32c2), 0x0000 },
	{ CCI_REG16(0x32c4), 0x0000 },
	{ CCI_REG16(0x32c6), 0x0000 },
	{ CCI_REG16(0x32c8), 0x0000 },
	{ CCI_REG16(0x32ca), 0x0000 },
	{ CCI_REG16(0x32cc), 0x0000 },
	{ CCI_REG16(0x32ce), 0x0000 },
	{ CCI_REG16(0x32d0), 0x0000 },
	{ CCI_REG16(0x32d2), 0x0000 },
	{ CCI_REG16(0x32d4), 0x0000 },
	{ CCI_REG16(0x32d6), 0x0000 },
	{ CCI_REG16(0x32d8), 0x0000 },
	{ CCI_REG16(0x32da), 0x0000 },
	{ CCI_REG16(0x32dc), 0x0000 },
	{ CCI_REG16(0x32de), 0x0000 },
	{ CCI_REG16(0x32e0), 0x0000 },
	{ CCI_REG16(0x32e2), 0x0000 },
	{ CCI_REG16(0x32e4), 0x0000 },
	{ CCI_REG16(0x32e6), 0x0000 },
	{ CCI_REG16(0x32e8), 0x0000 },
	{ CCI_REG16(0x32ea), 0x0000 },
	{ CCI_REG16(0x32ec), 0x0000 },
	{ CCI_REG16(0x32ee), 0x0000 },
	{ CCI_REG16(0x32f0), 0x0000 },
	{ CCI_REG16(0x32f2), 0x0000 },
	{ CCI_REG16(0x32f4), 0x000a },
	{ CCI_REG16(0x32f6), 0x0002 },
	{ CCI_REG16(0x32f8), 0x0008 },
	{ CCI_REG16(0x32fa), 0x0010 },
	{ CCI_REG16(0x32fc), 0x0020 },
	{ CCI_REG16(0x32fe), 0x0028 },
	{ CCI_REG16(0x3300), 0x0038 },
	{ CCI_REG16(0x3302), 0x0040 },
	{ CCI_REG16(0x3304), 0x0050 },
	{ CCI_REG16(0x3306), 0x0058 },
	{ CCI_REG16(0x3308), 0x0068 },
	{ CCI_REG16(0x330a), 0x0070 },
	{ CCI_REG16(0x330c), 0x0080 },
	{ CCI_REG16(0x330e), 0x0088 },
	{ CCI_REG16(0x3310), 0x0098 },
	{ CCI_REG16(0x3312), 0x00a0 },
	{ CCI_REG16(0x3314), 0x00b0 },
	{ CCI_REG16(0x3316), 0x00b8 },
	{ CCI_REG16(0x3318), 0x00c8 },
	{ CCI_REG16(0x331a), 0x00d0 },
	{ CCI_REG16(0x331c), 0x00e0 },
	{ CCI_REG16(0x331e), 0x00e8 },
	{ CCI_REG16(0x3320), 0x0017 },
	{ CCI_REG16(0x3322), 0x002f },
	{ CCI_REG16(0x3324), 0x0047 },
	{ CCI_REG16(0x3326), 0x005f },
	{ CCI_REG16(0x3328), 0x0077 },
	{ CCI_REG16(0x332a), 0x008f },
	{ CCI_REG16(0x332c), 0x00a7 },
	{ CCI_REG16(0x332e), 0x00bf },
	{ CCI_REG16(0x3330), 0x00d7 },
	{ CCI_REG16(0x3332), 0x00ef },
	{ CCI_REG16(0x3352), 0x00a5 },
	{ CCI_REG16(0x3354), 0x00af },
	{ CCI_REG16(0x3356), 0x0187 },
	{ CCI_REG16(0x3358), 0x0000 },
	{ CCI_REG16(0x335a), 0x009e },
	{ CCI_REG16(0x335c), 0x016b },
	{ CCI_REG16(0x335e), 0x0015 },
	{ CCI_REG16(0x3360), 0x00a5 },
	{ CCI_REG16(0x3362), 0x00af },
	{ CCI_REG16(0x3364), 0x01fb },
	{ CCI_REG16(0x3366), 0x0000 },
	{ CCI_REG16(0x3368), 0x009e },
	{ CCI_REG16(0x336a), 0x016b },
	{ CCI_REG16(0x336c), 0x0015 },
	{ CCI_REG16(0x336e), 0x00a5 },
	{ CCI_REG16(0x3370), 0x00a6 },
	{ CCI_REG16(0x3372), 0x0187 },
	{ CCI_REG16(0x3374), 0x0000 },
	{ CCI_REG16(0x3376), 0x009e },
	{ CCI_REG16(0x3378), 0x016b },
	{ CCI_REG16(0x337a), 0x0015 },
	{ CCI_REG16(0x337c), 0x00a5 },
	{ CCI_REG16(0x337e), 0x00a6 },
	{ CCI_REG16(0x3380), 0x01fb },
	{ CCI_REG16(0x3382), 0x0000 },
	{ CCI_REG16(0x3384), 0x009e },
	{ CCI_REG16(0x3386), 0x016b },
	{ CCI_REG16(0x3388), 0x0015 },
	{ CCI_REG16(0x319a), 0x0005 },
	{ CCI_REG16(0x1006), 0x0005 },
	{ CCI_REG16(0x3416), 0x0001 },
	{ CCI_REG16(0x308c), 0x0008 },
	{ CCI_REG16(0x307c), 0x0240 },
	{ CCI_REG16(0x375e), 0x0050 },
	{ CCI_REG16(0x31ce), 0x0101 },
	{ CCI_REG16(0x374e), 0x0007 },
	{ CCI_REG16(0x3460), 0x0001 },
	{ CCI_REG16(0x3052), 0x0002 },
	{ CCI_REG16(0x3058), 0x0100 },
	{ CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0x108a },
	{ CCI_REG16(0x6f12), 0x0359 },
	{ CCI_REG16(0x6f12), 0x0100 },
	{ CCI_REG16(0x6028), 0x4000 },
	{ CCI_REG16(0x1124), 0x4100 },
	{ CCI_REG16(0x1126), 0x0000 },
	{ CCI_REG16(0x112c), 0x4100 },
	{ CCI_REG16(0x112e), 0x0000 },
	{ CCI_REG16(0x3442), 0x0100 },
	{ CCI_REG16(0xb0c8), 0x0100 },
};

/* Written each time before streaming starts */
static const struct cci_reg_sequence s5k3l8_common_regs[] = {
	{ CCI_REG16(0x6028), 0x4000 },
	{ CCI_REG16(0x0100), 0x0000 },
	{ CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0x0f74 },
	{ CCI_REG16(0x6f12), 0x0040 },
	{ CCI_REG16(0x6f12), 0x0040 },
	{ CCI_REG16(0x6028), 0x4000 },
	{ CCI_REG16(0x0344), 0x0008 },
	{ CCI_REG16(0x0346), 0x0008 },
	{ CCI_REG16(0x0348), 0x1077 },
	{ CCI_REG16(0x034a), 0x0c37 },
	{ CCI_REG16(0x0380), 0x0001 },
	{ CCI_REG16(0x0382), 0x0001 },
	{ CCI_REG16(0x0384), 0x0001 },
	{ CCI_REG16(0x0114), 0x0300 },
	{ CCI_REG16(0x0110), 0x0002 },
	{ CCI_REG16(0x0136), 0x1800 },
	{ CCI_REG16(0x0304), 0x0006 },
	{ CCI_REG16(0x0306), 0x00b1 },
	{ CCI_REG16(0x0302), 0x0001 },
	{ CCI_REG16(0x0300), 0x0005 },
	{ CCI_REG16(0x030c), 0x0006 },
	{ CCI_REG16(0x030e), 0x0119 },
	{ CCI_REG16(0x030a), 0x0001 },
	{ CCI_REG16(0x0308), 0x0008 },
	{ CCI_REG16(0x0342), 0x16b0 },
	{ CCI_REG16(0x0200), 0x00c6 },
	{ CCI_REG16(0x0b04), 0x0101 },
	{ CCI_REG16(0x0b08), 0x0000 },
	{ CCI_REG16(0x0b00), 0x0007 },
	{ CCI_REG16(0x316a), 0x00a0 },
};

static const struct cci_reg_sequence s5k3l8_4208x3120_regs[] = {
	{ CCI_REG16(0x034c), 0x1070 },
	{ CCI_REG16(0x034e), 0x0c30 },
	{ CCI_REG16(0x0900), 0x0011 },
	{ CCI_REG16(0x0386), 0x0001 },
	{ CCI_REG16(0x0400), 0x0000 },
	{ CCI_REG16(0x0404), 0x0010 },
};

static const struct cci_reg_sequence s5k3l8_2104x1560_regs[] = {
	{ CCI_REG16(0x034c), 0x0838 },
	{ CCI_REG16(0x034e), 0x0618 },
	{ CCI_REG16(0x0900), 0x0112 },
	{ CCI_REG16(0x0386), 0x0003 },
	{ CCI_REG16(0x0400), 0x0001 },
	{ CCI_REG16(0x0404), 0x0020 },
};

static const struct cci_reg_sequence s5k3l8_color_bars_on_regs[] = {
	{ CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0x1082 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6028), 0x4000 },
	{ CCI_REG16(0x3734), 0x0001 },
	{ CCI_REG16(0x0600), 0x0308 },
};

static const struct cci_reg_sequence s5k3l8_color_bars_off_regs[] = {
	{ CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0x1082 },
	{ CCI_REG16(0x6f12), 0x8010 },
	{ CCI_REG16(0x6028), 0x4000 },
	{ CCI_REG16(0x3734), 0x0010 },
	{ CCI_REG16(0x0600), 0x0300 },
};

static const struct s5k3l8_mode s5k3l8_modes[] = {
	{
		/* 30 fps */
		.width = 4208,
		.height = 3120,
		.hts = 5808,
		.vts = 3250,
		.crop = { 8, 8, 4208, 3120 },
		.link_freq_index = S5K3L8_LINK_FREQ_562MHZ,
		.regs = s5k3l8_4208x3120_regs,
		.num_regs = ARRAY_SIZE(s5k3l8_4208x3120_regs),
	},
	{
		/* 2x2 binned, 30 fps */
		.width = 2104,
		.height = 1560,
		.hts = 5808,
		.vts = 3250,
		.crop = { 8, 8, 4208, 3120 },
		.link_freq_index = S5K3L8_LINK_FREQ_562MHZ,
		.regs = s5k3l8_2104x1560_regs,
		.num_regs = ARRAY_SIZE(s5k3l8_2104x1560_regs),
	},
};

static bool s5k3l8_mode_usable(struct s5k3l8 *s5k3l8,
			       const struct s5k3l8_mode *mode)
{
	return s5k3l8->link_freq_bitmap & BIT(mode->link_freq_index);
}

static const struct s5k3l8_mode *s5k3l8_find_mode(struct s5k3l8 *s5k3l8,
						  u32 width, u32 height)
{
	const struct s5k3l8_mode *best = NULL;
	unsigned int i, err, best_err = UINT_MAX;

	for (i = 0; i < ARRAY_SIZE(s5k3l8_modes); i++) {
		const struct s5k3l8_mode *mode = &s5k3l8_modes[i];

		if (!s5k3l8_mode_usable(s5k3l8, mode))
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

static u32 s5k3l8_get_format_code(struct s5k3l8 *s5k3l8)
{
	unsigned int i;

	i = (s5k3l8->vflip->val ? 2 : 0) | (s5k3l8->hflip->val ? 1 : 0);

	return s5k3l8_mbus_formats[i];
}

static int s5k3l8_set_test_pattern(struct s5k3l8 *s5k3l8, bool on)
{
	if (on)
		return cci_multi_reg_write(s5k3l8->regmap,
					   s5k3l8_color_bars_on_regs,
					   ARRAY_SIZE(s5k3l8_color_bars_on_regs),
					   NULL);

	return cci_multi_reg_write(s5k3l8->regmap, s5k3l8_color_bars_off_regs,
				   ARRAY_SIZE(s5k3l8_color_bars_off_regs),
				   NULL);
}

static int s5k3l8_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct s5k3l8 *s5k3l8 = container_of(ctrl->handler, struct s5k3l8,
					     ctrl_handler);
	const struct s5k3l8_mode *mode = s5k3l8->mode;
	struct v4l2_subdev_state *state;
	struct v4l2_mbus_framefmt *fmt;
	s64 exposure_max;
	int ret;

	switch (ctrl->id) {
	case V4L2_CID_VBLANK:
		/* Keep the exposure inside the new frame length */
		exposure_max = mode->height + ctrl->val - S5K3L8_EXPOSURE_MARGIN;
		__v4l2_ctrl_modify_range(s5k3l8->exposure,
					 s5k3l8->exposure->minimum,
					 exposure_max,
					 s5k3l8->exposure->step,
					 s5k3l8->exposure->default_value);
		break;
	case V4L2_CID_HFLIP:
	case V4L2_CID_VFLIP:
		/* The flips are written when streaming starts */
		state = v4l2_subdev_get_locked_active_state(&s5k3l8->sd);
		fmt = v4l2_subdev_state_get_format(state, 0);
		fmt->code = s5k3l8_get_format_code(s5k3l8);
		return 0;
	}

	/* Controls are written when the sensor is powered up for streaming */
	if (!pm_runtime_get_if_active(s5k3l8->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		ret = cci_write(s5k3l8->regmap, S5K3L8_REG_EXPOSURE,
				ctrl->val, NULL);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = cci_write(s5k3l8->regmap, S5K3L8_REG_ANALOG_GAIN,
				ctrl->val, NULL);
		break;
	case V4L2_CID_VBLANK:
		ret = cci_write(s5k3l8->regmap, S5K3L8_REG_FRAME_LENGTH,
				mode->height + ctrl->val, NULL);
		break;
	case V4L2_CID_TEST_PATTERN:
		ret = s5k3l8_set_test_pattern(s5k3l8, ctrl->val);
		break;
	default:
		ret = 0;
		break;
	}

	pm_runtime_put_autosuspend(s5k3l8->dev);

	return ret;
}

static const struct v4l2_ctrl_ops s5k3l8_ctrl_ops = {
	.s_ctrl = s5k3l8_set_ctrl,
};

static int s5k3l8_init_controls(struct s5k3l8 *s5k3l8)
{
	struct v4l2_ctrl_handler *hdl = &s5k3l8->ctrl_handler;
	const struct s5k3l8_mode *mode = s5k3l8->mode;
	struct v4l2_fwnode_device_properties props;
	s64 hblank, vblank, exposure_max;
	int ret;

	v4l2_ctrl_handler_init(hdl, 12);

	s5k3l8->link_freq = v4l2_ctrl_new_int_menu(hdl, &s5k3l8_ctrl_ops,
						   V4L2_CID_LINK_FREQ,
						   ARRAY_SIZE(s5k3l8_link_freq_menu) - 1,
						   mode->link_freq_index,
						   s5k3l8_link_freq_menu);
	if (s5k3l8->link_freq)
		s5k3l8->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	v4l2_ctrl_new_std(hdl, &s5k3l8_ctrl_ops, V4L2_CID_PIXEL_RATE,
			  S5K3L8_PIXEL_RATE, S5K3L8_PIXEL_RATE, 1,
			  S5K3L8_PIXEL_RATE);

	hblank = mode->hts - mode->width;
	s5k3l8->hblank = v4l2_ctrl_new_std(hdl, &s5k3l8_ctrl_ops,
					   V4L2_CID_HBLANK, hblank, hblank, 1,
					   hblank);
	if (s5k3l8->hblank)
		s5k3l8->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	vblank = mode->vts - mode->height;
	s5k3l8->vblank = v4l2_ctrl_new_std(hdl, &s5k3l8_ctrl_ops,
					   V4L2_CID_VBLANK, vblank,
					   S5K3L8_FRAME_LENGTH_MAX - mode->height,
					   1, vblank);

	exposure_max = mode->vts - S5K3L8_EXPOSURE_MARGIN;
	s5k3l8->exposure = v4l2_ctrl_new_std(hdl, &s5k3l8_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					     S5K3L8_EXPOSURE_MIN, exposure_max,
					     S5K3L8_EXPOSURE_STEP,
					     exposure_max);

	v4l2_ctrl_new_std(hdl, &s5k3l8_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  S5K3L8_ANALOG_GAIN_MIN, S5K3L8_ANALOG_GAIN_MAX,
			  S5K3L8_ANALOG_GAIN_STEP, S5K3L8_ANALOG_GAIN_DEFAULT);

	v4l2_ctrl_new_std_menu_items(hdl, &s5k3l8_ctrl_ops,
				     V4L2_CID_TEST_PATTERN,
				     ARRAY_SIZE(s5k3l8_test_pattern_menu) - 1,
				     0, 0, s5k3l8_test_pattern_menu);

	s5k3l8->hflip = v4l2_ctrl_new_std(hdl, &s5k3l8_ctrl_ops,
					  V4L2_CID_HFLIP, 0, 1, 1, 0);
	if (s5k3l8->hflip)
		s5k3l8->hflip->flags |= V4L2_CTRL_FLAG_MODIFY_LAYOUT;

	s5k3l8->vflip = v4l2_ctrl_new_std(hdl, &s5k3l8_ctrl_ops,
					  V4L2_CID_VFLIP, 0, 1, 1, 0);
	if (s5k3l8->vflip)
		s5k3l8->vflip->flags |= V4L2_CTRL_FLAG_MODIFY_LAYOUT;

	ret = v4l2_fwnode_device_parse(s5k3l8->dev, &props);
	if (ret)
		goto error_free_hdl;

	ret = v4l2_ctrl_new_fwnode_properties(hdl, &s5k3l8_ctrl_ops, &props);
	if (ret)
		goto error_free_hdl;

	if (hdl->error) {
		ret = hdl->error;
		goto error_free_hdl;
	}

	s5k3l8->sd.ctrl_handler = hdl;

	return 0;

error_free_hdl:
	v4l2_ctrl_handler_free(hdl);

	return ret;
}

static int s5k3l8_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct s5k3l8 *s5k3l8 = to_s5k3l8(sd);
	const struct s5k3l8_mode *mode = s5k3l8->mode;
	int ret;

	ret = pm_runtime_resume_and_get(s5k3l8->dev);
	if (ret)
		return ret;

	if (!s5k3l8->initialized) {
		cci_multi_reg_write(s5k3l8->regmap, s5k3l8_init_regs,
				    ARRAY_SIZE(s5k3l8_init_regs), &ret);
		if (ret)
			goto error;

		s5k3l8->initialized = true;
	}

	cci_multi_reg_write(s5k3l8->regmap, s5k3l8_common_regs,
			    ARRAY_SIZE(s5k3l8_common_regs), &ret);
	cci_multi_reg_write(s5k3l8->regmap, mode->regs, mode->num_regs, &ret);
	if (ret)
		goto error;

	ret = __v4l2_ctrl_handler_setup(s5k3l8->sd.ctrl_handler);
	if (ret)
		goto error;

	ret = cci_write(s5k3l8->regmap, S5K3L8_REG_MODE_SELECT,
			S5K3L8_MODE_STREAMING |
			(s5k3l8->hflip->val ? S5K3L8_HFLIP : 0) |
			(s5k3l8->vflip->val ? S5K3L8_VFLIP : 0), NULL);
	if (ret)
		goto error;

	/* The Bayer order must not change while streaming */
	__v4l2_ctrl_grab(s5k3l8->hflip, true);
	__v4l2_ctrl_grab(s5k3l8->vflip, true);

	return 0;

error:
	dev_err(s5k3l8->dev, "failed to start streaming: %d\n", ret);

	/* Turn it off now, the next start has to begin with the init table */
	pm_runtime_put_sync_suspend(s5k3l8->dev);

	return ret;
}

/*
 * The frame that is being sent is finished first. The registers of the next
 * stream must not be written before that.
 */
static int s5k3l8_wait_idle(struct s5k3l8 *s5k3l8)
{
	const struct s5k3l8_mode *mode = s5k3l8->mode;
	u64 count, frame_us;
	int ret, err;

	frame_us = div_u64((u64)mode->hts *
			   (mode->height + s5k3l8->vblank->val) * USEC_PER_SEC,
			   S5K3L8_PIXEL_RATE);

	err = read_poll_timeout(cci_read, ret,
				ret || count == S5K3L8_FRAME_COUNT_IDLE,
				1000, 2 * frame_us, false, s5k3l8->regmap,
				S5K3L8_REG_FRAME_COUNT, &count, NULL);

	return ret ?: err;
}

static int s5k3l8_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct s5k3l8 *s5k3l8 = to_s5k3l8(sd);
	int ret;

	ret = cci_write(s5k3l8->regmap, S5K3L8_REG_MODE_SELECT,
			S5K3L8_MODE_STANDBY, NULL);
	if (!ret)
		ret = s5k3l8_wait_idle(s5k3l8);

	__v4l2_ctrl_grab(s5k3l8->hflip, false);
	__v4l2_ctrl_grab(s5k3l8->vflip, false);

	if (ret) {
		/* It stops for sure without power */
		dev_err(s5k3l8->dev, "failed to stop streaming: %d\n", ret);
		pm_runtime_put_sync_suspend(s5k3l8->dev);
	} else {
		pm_runtime_put_autosuspend(s5k3l8->dev);
	}

	/* On an error the core would take the stream as still enabled */
	return 0;
}

static void s5k3l8_update_pad_format(struct s5k3l8 *s5k3l8,
				     const struct s5k3l8_mode *mode,
				     struct v4l2_mbus_framefmt *fmt)
{
	fmt->code = s5k3l8_get_format_code(s5k3l8);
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

static int s5k3l8_set_pad_format(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_format *fmt)
{
	struct s5k3l8 *s5k3l8 = to_s5k3l8(sd);
	const struct s5k3l8_mode *mode;
	s64 hblank, vblank, exposure_max;
	int ret;

	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE &&
	    v4l2_subdev_is_streaming(sd))
		return -EBUSY;

	mode = s5k3l8_find_mode(s5k3l8, fmt->format.width,
				fmt->format.height);

	s5k3l8_update_pad_format(s5k3l8, mode, &fmt->format);
	*v4l2_subdev_state_get_format(state, 0) = fmt->format;
	*v4l2_subdev_state_get_crop(state, 0) = mode->crop;

	if (fmt->which == V4L2_SUBDEV_FORMAT_TRY || s5k3l8->mode == mode)
		return 0;

	s5k3l8->mode = mode;

	ret = __v4l2_ctrl_s_ctrl(s5k3l8->link_freq, mode->link_freq_index);
	if (ret)
		return ret;

	hblank = mode->hts - mode->width;
	ret = __v4l2_ctrl_modify_range(s5k3l8->hblank, hblank, hblank, 1,
				       hblank);
	if (ret)
		return ret;

	vblank = mode->vts - mode->height;
	ret = __v4l2_ctrl_modify_range(s5k3l8->vblank, vblank,
				       S5K3L8_FRAME_LENGTH_MAX - mode->height,
				       1, vblank);
	if (ret)
		return ret;

	ret = __v4l2_ctrl_s_ctrl(s5k3l8->vblank, vblank);
	if (ret)
		return ret;

	exposure_max = mode->vts - S5K3L8_EXPOSURE_MARGIN;
	return __v4l2_ctrl_modify_range(s5k3l8->exposure, S5K3L8_EXPOSURE_MIN,
					exposure_max, S5K3L8_EXPOSURE_STEP,
					exposure_max);
}

static int s5k3l8_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	struct s5k3l8 *s5k3l8 = to_s5k3l8(sd);

	/* One code at a time, which one depends on the flip controls */
	if (code->index > 0)
		return -EINVAL;

	code->code = s5k3l8_get_format_code(s5k3l8);

	return 0;
}

static int s5k3l8_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	struct s5k3l8 *s5k3l8 = to_s5k3l8(sd);
	unsigned int i, n = 0;

	if (fse->code != s5k3l8_get_format_code(s5k3l8))
		return -EINVAL;

	for (i = 0; i < ARRAY_SIZE(s5k3l8_modes); i++) {
		const struct s5k3l8_mode *mode = &s5k3l8_modes[i];

		if (!s5k3l8_mode_usable(s5k3l8, mode))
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

static int s5k3l8_get_selection(struct v4l2_subdev *sd,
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
		sel->r.width = S5K3L8_NATIVE_WIDTH;
		sel->r.height = S5K3L8_NATIVE_HEIGHT;
		return 0;
	case V4L2_SEL_TGT_CROP_DEFAULT:
		sel->r.left = S5K3L8_ACTIVE_LEFT;
		sel->r.top = S5K3L8_ACTIVE_TOP;
		sel->r.width = S5K3L8_ACTIVE_WIDTH;
		sel->r.height = S5K3L8_ACTIVE_HEIGHT;
		return 0;
	default:
		return -EINVAL;
	}
}

static int s5k3l8_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	struct s5k3l8 *s5k3l8 = to_s5k3l8(sd);
	struct v4l2_subdev_format fmt = {
		.which = V4L2_SUBDEV_FORMAT_TRY,
		.pad = 0,
		.format = {
			.width = s5k3l8->mode->width,
			.height = s5k3l8->mode->height,
		},
	};

	return s5k3l8_set_pad_format(sd, state, &fmt);
}

static const struct v4l2_subdev_video_ops s5k3l8_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops s5k3l8_pad_ops = {
	.set_fmt = s5k3l8_set_pad_format,
	.get_fmt = v4l2_subdev_get_fmt,
	.get_selection = s5k3l8_get_selection,
	.enum_mbus_code = s5k3l8_enum_mbus_code,
	.enum_frame_size = s5k3l8_enum_frame_size,
	.enable_streams = s5k3l8_enable_streams,
	.disable_streams = s5k3l8_disable_streams,
};

static const struct v4l2_subdev_ops s5k3l8_subdev_ops = {
	.video = &s5k3l8_video_ops,
	.pad = &s5k3l8_pad_ops,
};

static const struct v4l2_subdev_internal_ops s5k3l8_internal_ops = {
	.init_state = s5k3l8_init_state,
};

static const struct media_entity_operations s5k3l8_entity_ops = {
	.link_validate = v4l2_subdev_link_validate,
};

static int s5k3l8_identify_sensor(struct s5k3l8 *s5k3l8)
{
	u64 val;
	int ret;

	ret = cci_read(s5k3l8->regmap, S5K3L8_REG_CHIP_ID, &val, NULL);
	if (ret)
		return dev_err_probe(s5k3l8->dev, ret,
				     "failed to read chip id\n");

	if (val != S5K3L8_CHIP_ID)
		return dev_err_probe(s5k3l8->dev, -ENODEV,
				     "chip id mismatch: %x!=%llx\n",
				     S5K3L8_CHIP_ID, val);

	return 0;
}

static int s5k3l8_check_hwcfg(struct s5k3l8 *s5k3l8)
{
	struct fwnode_handle *fwnode = dev_fwnode(s5k3l8->dev), *ep;
	struct v4l2_fwnode_endpoint bus_cfg = {
		.bus_type = V4L2_MBUS_CSI2_DPHY,
	};
	int ret;

	ep = fwnode_graph_get_next_endpoint(fwnode, NULL);
	if (!ep)
		return dev_err_probe(s5k3l8->dev, -EINVAL, "no endpoint\n");

	ret = v4l2_fwnode_endpoint_alloc_parse(ep, &bus_cfg);
	fwnode_handle_put(ep);
	if (ret)
		return dev_err_probe(s5k3l8->dev, ret,
				     "failed to parse endpoint\n");

	if (bus_cfg.bus.mipi_csi2.num_data_lanes != S5K3L8_DATA_LANES) {
		ret = dev_err_probe(s5k3l8->dev, -EINVAL,
				    "%u data lanes, only %u supported\n",
				    bus_cfg.bus.mipi_csi2.num_data_lanes,
				    S5K3L8_DATA_LANES);
		goto out_free;
	}

	ret = v4l2_link_freq_to_bitmap(s5k3l8->dev, bus_cfg.link_frequencies,
				       bus_cfg.nr_of_link_frequencies,
				       s5k3l8_link_freq_menu,
				       ARRAY_SIZE(s5k3l8_link_freq_menu),
				       &s5k3l8->link_freq_bitmap);

out_free:
	v4l2_fwnode_endpoint_free(&bus_cfg);

	return ret;
}

static int s5k3l8_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct s5k3l8 *s5k3l8 = to_s5k3l8(sd);
	unsigned int i;
	int ret;

	for (i = 0; i < S5K3L8_NUM_SUPPLIES; i++) {
		ret = regulator_enable(s5k3l8->supplies[i].consumer);
		if (ret)
			goto error_regulators;
		usleep_range(1000, 2000);
	}

	ret = clk_prepare_enable(s5k3l8->mclk);
	if (ret)
		goto error_regulators;

	usleep_range(5000, 6000);

	gpiod_set_value_cansleep(s5k3l8->reset_gpio, 0);
	usleep_range(10000, 11000);

	return 0;

error_regulators:
	while (i--)
		regulator_disable(s5k3l8->supplies[i].consumer);

	return ret;
}

static int s5k3l8_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct s5k3l8 *s5k3l8 = to_s5k3l8(sd);
	unsigned int i;

	s5k3l8->initialized = false;

	gpiod_set_value_cansleep(s5k3l8->reset_gpio, 1);
	clk_disable_unprepare(s5k3l8->mclk);

	for (i = S5K3L8_NUM_SUPPLIES; i--; )
		regulator_disable(s5k3l8->supplies[i].consumer);

	return 0;
}

static int s5k3l8_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct s5k3l8 *s5k3l8;
	unsigned long freq;
	unsigned int i;
	int ret;

	s5k3l8 = devm_kzalloc(dev, sizeof(*s5k3l8), GFP_KERNEL);
	if (!s5k3l8)
		return -ENOMEM;

	s5k3l8->dev = dev;
	v4l2_i2c_subdev_init(&s5k3l8->sd, client, &s5k3l8_subdev_ops);

	s5k3l8->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(s5k3l8->regmap))
		return dev_err_probe(dev, PTR_ERR(s5k3l8->regmap),
				     "failed to init CCI\n");

	s5k3l8->mclk = devm_v4l2_sensor_clk_get(dev, NULL);
	if (IS_ERR(s5k3l8->mclk))
		return dev_err_probe(dev, PTR_ERR(s5k3l8->mclk),
				     "failed to get MCLK\n");

	freq = clk_get_rate(s5k3l8->mclk);
	if (freq != S5K3L8_MCLK_FREQ_24MHZ)
		return dev_err_probe(dev, -EINVAL,
				     "MCLK %lu Hz not supported\n", freq);

	ret = s5k3l8_check_hwcfg(s5k3l8);
	if (ret)
		return ret;

	s5k3l8->reset_gpio = devm_gpiod_get_optional(dev, "reset",
						     GPIOD_OUT_HIGH);
	if (IS_ERR(s5k3l8->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(s5k3l8->reset_gpio),
				     "failed to get reset GPIO\n");

	for (i = 0; i < S5K3L8_NUM_SUPPLIES; i++)
		s5k3l8->supplies[i].supply = s5k3l8_supply_names[i];

	ret = devm_regulator_bulk_get(dev, S5K3L8_NUM_SUPPLIES,
				      s5k3l8->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get supplies\n");

	ret = s5k3l8_power_on(dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to power on\n");

	ret = s5k3l8_identify_sensor(s5k3l8);
	if (ret)
		goto error_power_off;

	s5k3l8->mode = s5k3l8_find_mode(s5k3l8, S5K3L8_ACTIVE_WIDTH,
					S5K3L8_ACTIVE_HEIGHT);

	ret = s5k3l8_init_controls(s5k3l8);
	if (ret) {
		dev_err_probe(dev, ret, "failed to init controls\n");
		goto error_power_off;
	}

	s5k3l8->sd.state_lock = s5k3l8->ctrl_handler.lock;
	s5k3l8->sd.internal_ops = &s5k3l8_internal_ops;
	s5k3l8->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	s5k3l8->sd.entity.ops = &s5k3l8_entity_ops;
	s5k3l8->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	s5k3l8->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&s5k3l8->sd.entity, 1, &s5k3l8->pad);
	if (ret) {
		dev_err_probe(dev, ret, "failed to init media pads\n");
		goto error_free_ctrls;
	}

	ret = v4l2_subdev_init_finalize(&s5k3l8->sd);
	if (ret) {
		dev_err_probe(dev, ret, "failed to init subdev\n");
		goto error_media_cleanup;
	}

	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);

	ret = v4l2_async_register_subdev_sensor(&s5k3l8->sd);
	if (ret) {
		dev_err_probe(dev, ret, "failed to register subdev\n");
		goto error_subdev_cleanup;
	}

	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_idle(dev);

	return 0;

error_subdev_cleanup:
	v4l2_subdev_cleanup(&s5k3l8->sd);
	pm_runtime_disable(dev);
	pm_runtime_set_suspended(dev);
error_media_cleanup:
	media_entity_cleanup(&s5k3l8->sd.entity);
error_free_ctrls:
	v4l2_ctrl_handler_free(&s5k3l8->ctrl_handler);
error_power_off:
	s5k3l8_power_off(dev);

	return ret;
}

static void s5k3l8_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct s5k3l8 *s5k3l8 = to_s5k3l8(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&s5k3l8->ctrl_handler);

	pm_runtime_disable(s5k3l8->dev);
	if (!pm_runtime_status_suspended(s5k3l8->dev)) {
		s5k3l8_power_off(s5k3l8->dev);
		pm_runtime_set_suspended(s5k3l8->dev);
	}
}

static DEFINE_RUNTIME_DEV_PM_OPS(s5k3l8_pm_ops, s5k3l8_power_off,
				 s5k3l8_power_on, NULL);

static const struct of_device_id s5k3l8_of_match[] = {
	{ .compatible = "samsung,s5k3l8" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, s5k3l8_of_match);

static struct i2c_driver s5k3l8_i2c_driver = {
	.driver = {
		.name = "s5k3l8",
		.pm = pm_ptr(&s5k3l8_pm_ops),
		.of_match_table = s5k3l8_of_match,
	},
	.probe = s5k3l8_probe,
	.remove = s5k3l8_remove,
};
module_i2c_driver(s5k3l8_i2c_driver);

MODULE_AUTHOR("Santhosh <santhosh.user.why.red@gmail.com>");
MODULE_DESCRIPTION("Samsung S5K3L8 image sensor driver");
MODULE_LICENSE("GPL");
