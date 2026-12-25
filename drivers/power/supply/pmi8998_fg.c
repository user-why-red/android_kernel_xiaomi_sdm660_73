// SPDX-License-Identifier: GPL-2.0-only
/* Copyright (c) 2020, The Linux Foundation. All rights reserved. */
/* Copyright (c) 2026, Santhosh <santhosh.user.why.red@gmail.com> */

#include <linux/delay.h>
#include <linux/device.h>
#include <linux/interrupt.h>
#include <linux/kernel.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of_address.h>
#include <linux/of_device.h>
#include <linux/of_irq.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeirq.h>
#include <linux/pm_wakeup.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/types.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>
#include <soc/qcom/qcom-spmi-pmic.h>

#include <asm/byteorder.h>

/* SOC */
#define BATT_MONOTONIC_SOC		0x009

/* BATT */
#define BATT_INFO_BATT_TEMP_STS		0x106
#define JEITA_TOO_HOT_STS_BIT		BIT(7)
#define JEITA_HOT_STS_BIT		BIT(6)
#define JEITA_COLD_STS_BIT		BIT(5)
#define JEITA_TOO_COLD_STS_BIT		BIT(4)
#define PARAM_ADDR_BATT_TEMP		0x150
#define BATT_INFO_BATT_TMPR_INTR	0x159
#define CHANGE_THOLD_MASK		GENMASK(1, 0)
#define BTEMP_DELTA_2K			0x0
#define BATT_INFO_JEITA_COLD		0x162
#define BATT_INFO_JEITA_COOL		0x163
#define BATT_INFO_JEITA_WARM		0x164
#define BATT_INFO_JEITA_HOT		0x165
#define BATT_INFO_ESR_PULL_DN_CFG	0x169
#define ESR_PULL_DOWN_IVAL_MASK		GENMASK(3, 2)
#define ESR_MEAS_CUR_120MA		(0x1 << 2)
#define PARAM_ADDR_BATT_VOLTAGE		0x1a0
#define PARAM_ADDR_BATT_CURRENT		0x1a2
#define PARAM_ADDR_BATT_VOLTAGE_CP	0x1a6
#define PARAM_ADDR_BATT_CURRENT_CP	0x1a8
#define SHADOW_READ_TRIES		5

/* MEMIF */
#define MEM_INTF_CFG			0x450
#define MEM_ACCESS_REQ_BIT		BIT(7)
#define IACS_SLCT_BIT			BIT(5)
#define MEM_INTF_IMA_CTL		0x451
#define MEM_ACS_BURST_BIT		BIT(7)
#define IMA_WR_EN_BIT			BIT(6)
#define MEM_INTF_IMA_CFG		0x452
#define STATIC_CLK_EN_BIT		BIT(4)
#define IACS_CLR_BIT			BIT(2)
#define MEM_INTF_IMA_OPR_STS		0x454
#define IACS_RDY_BIT			BIT(1)
#define MEM_INTF_IMA_EXP_STS		0x455
#define IMA_EXP_ERR_MASK		(BIT(0) | BIT(1) | BIT(3) | BIT(4) | \
					 BIT(5) | BIT(7))
#define MEM_INTF_IMA_HW_STS		0x456
#define MEM_INTF_BEAT_COUNT		0x457
#define BEAT_COUNT_MASK			GENMASK(3, 0)
#define MEM_INTF_IMA_ERR_STS		0x45f
#define MEM_INTF_IMA_BYTE_EN		0x460
#define MEM_INTF_ADDR_LSB		0x461
#define MEM_INTF_ADDR_MSB		0x462
#define MEM_INTF_RD_DATA0		0x467
#define MEM_INTF_WR_DATA0		0x463
#define MEM_INTF_WR_DATA3		0x466
#define MEM_INTF_RD_DATA3		0x46a
#define MEM_IF_DMA_STS			0x470
#define MEM_IF_DMA_CTL			0x471

#define IACS_CLEAR_TRIES		250

#define SRAM_BYTES_PER_WORD		4
#define SRAM_ADDRESS_MAX		255
#define SRAM_TRIES			3

/* SRAM configuration of the PM660 fuel gauge */
#define SRAM_ESR_PULSE_WORD		2
#define SRAM_ESR_PULSE_OFFSET		3
#define SRAM_CUTOFF_CURR_WORD		4
#define SRAM_CUTOFF_VOLT_WORD		5
#define SRAM_SYS_TERM_CURR_WORD		6
#define SRAM_ESR_FILTER_WORD		8
#define SRAM_DELTA_BSOC_WORD		12
#define SRAM_DELTA_BSOC_OFFSET		3
#define SRAM_DELTA_MSOC_WORD		13
#define SRAM_TERM_WORD			15
#define SRAM_CHG_TERM_BASE_OFFSET	0
#define SRAM_CHG_TERM_CURR_OFFSET	1
#define SRAM_EMPTY_VOLT_OFFSET		3
#define SRAM_RECHARGE_WORD		16
#define SRAM_RECHARGE_VOLT_OFFSET	1
#define SRAM_ESR_CFG_WORD		19
#define VOLTAGE_MODE_SAT_CLEAR_BIT	BIT(3)

/* Defaults of the downstream driver */
#define CUTOFF_VOLT_DEFAULT_UV		3200000
#define CUTOFF_CURR_DEFAULT_UA		500000
#define EMPTY_VOLT_DEFAULT_UV		2850000
#define RECHARGE_VOLT_DEFAULT_UV	4250000
#define CHG_TERM_CURR_DEFAULT_UA	100000
#define CHG_TERM_BASE_DEFAULT_UA	75000
#define SYS_TERM_CURR_DEFAULT_UA	125000
#define DELTA_SOC_DEFAULT_PCT		1
#define ESR_PULSE_THRESH_DEFAULT_UA	110000
#define ESR_TIGHT_FILTER_DEFAULT_UPCT	3907
#define ESR_BROAD_FILTER_DEFAULT_UPCT	99610

#define BATT_TEMP_LSB_MASK		GENMASK(7, 0)
#define BATT_TEMP_MSB_MASK		GENMASK(2, 0)

/* Battery temperature zones of the hardware JEITA thresholds */
enum pmi8998_fg_zone {
	FG_ZONE_NORMAL,
	FG_ZONE_COOL,
	FG_ZONE_WARM,
	FG_ZONE_COUNT,
};

struct pmi8998_fg_chip {
	struct device *dev;
	unsigned int base;
	struct regmap *regmap;
	struct notifier_block nb;
	struct mutex sram_lock;
	const struct qcom_spmi_pmic *pmic;
	bool sram_configured;
	u8 recharge[FG_ZONE_COUNT];
	struct mutex zone_lock;
	int zone;

	struct power_supply *batt_psy;
	struct power_supply *chg_psy;
	int status;
	struct delayed_work status_changed_work;
};

/************************
 * IO FUNCTIONS
 * **********************/

/**
 * @brief pmi8998_fg_read() - Read multiple registers with regmap_bulk_read
 *
 * @param chip Pointer to chip
 * @param val Pointer to read values into
 * @param addr Address to read from
 * @param len Number of registers (bytes) to read
 * @return int 0 on success, negative errno on error
 */
static int pmi8998_fg_read(struct pmi8998_fg_chip *chip, u8 *val, u16 addr, int len)
{
	if (((chip->base + addr) & 0xff00) == 0)
		return -EINVAL;

	dev_vdbg(chip->dev, "%s: Reading 0x%x bytes from 0x%x", __func__, len, addr);

	return regmap_bulk_read(chip->regmap, chip->base + addr, val, len);
}

/**
 * @brief pmi8998_fg_write() - Write multiple registers with regmap_bulk_write
 *
 * @param chip Pointer to chip
 * @param val Pointer to write values from
 * @param addr Address to write to
 * @param len Number of registers (bytes) to write
 * @return int 0 on success, negative errno on error
 */
static int pmi8998_fg_write(struct pmi8998_fg_chip *chip, const u8 *val,
			    u16 addr, int len)
{
	bool sec_access = (addr & 0xff) > 0xd0;
	u8 sec_addr_val = 0xa5;
	int ret;

	if (((chip->base + addr) & 0xff00) == 0)
		return -EINVAL;

	dev_vdbg(chip->dev, "%s: Writing 0x%x to 0x%x", __func__, *val, addr);

	if (sec_access) {
		ret = regmap_bulk_write(chip->regmap,
					((chip->base + addr) & 0xff00) | 0xd0,
				&sec_addr_val, 1);
		if (ret)
			return ret;
	}

	return regmap_bulk_write(chip->regmap, chip->base + addr, val, len);
}

/**
 * @brief pmi8998_fg_masked_write() - like pmi8998_fg_write but applies
 * a mask first.
 *
 * @param chip Pointer to chip
 * @param val Pointer to write values from
 * @param addr Address to write to
 * @param len Number of registers (bytes) to write
 * @return int 0 on success, negative errno on error
 */
static int pmi8998_fg_masked_write(struct pmi8998_fg_chip *chip, u16 addr, u8 mask, u8 val)
{
	u8 reg;
	int ret;

	ret = pmi8998_fg_read(chip, &reg, addr, 1);
	if (ret)
		return ret;

	reg &= ~mask;
	reg |= val & mask;

	return pmi8998_fg_write(chip, &reg, addr, 1);
}

/*************************
 * BATTERY STATUS
 * ***********************/

/**
 * @brief pmi8998_fg_get_capacity() - Get remaining capacity of battery
 *
 * @param chip Pointer to chip
 * @param val Pointer to store value at
 * @return int 0 on success, negative errno on error
 */
static int pmi8998_fg_get_capacity(struct pmi8998_fg_chip *chip, int *val)
{
	u8 cap[2];
	int ret;

	ret = pmi8998_fg_read(chip, cap, BATT_MONOTONIC_SOC, 2);
	if (ret) {
		dev_err(chip->dev, "Failed to read capacity: %d", ret);
		return ret;
	}

	if (cap[0] != cap[1])
		cap[0] = cap[0] < cap[1] ? cap[0] : cap[1];

	if (cap[0] == 0xff)
		*val = 100;
	else if (cap[0] == 0)
		*val = 0;
	else
		*val = DIV_ROUND_CLOSEST((cap[0] - 1) * 98, 0xff - 2) + 1;

	return 0;
}

/*************************
 * BATTERY STATUS, GEN3
 * ***********************/

/**
 * @brief pmi8998_fg_get_temperature() - Get temperature of battery
 *
 * @param chip Pointer to chip
 * @param val Pointer to store value at
 * @return int 0 on success, negative errno on error
 */
static int pmi8998_fg_get_temperature(struct pmi8998_fg_chip *chip, int *val)
{
	int temp;
	u8 readval[2];
	int ret;

	ret = pmi8998_fg_read(chip, readval, PARAM_ADDR_BATT_TEMP, 2);
	if (ret) {
		dev_err(chip->dev, "Failed to read temperature: %d\n", ret);
		return ret;
	}

	temp = ((readval[1] & BATT_TEMP_MSB_MASK) << 8) |
		(readval[0] & BATT_TEMP_LSB_MASK);
	temp = DIV_ROUND_CLOSEST(temp * 10, 4);

	*val = temp - 2730;
	return 0;
}

/*
 * Read a measurement together with its copy register and accept it only
 * when the two agree, as the downstream driver does.
 */
static int pmi8998_fg_read_shadowed(struct pmi8998_fg_chip *chip, u16 addr,
				    u16 cp_addr, u16 *val)
{
	u8 buf[2], buf_cp[2];
	int tries, ret;

	for (tries = 0; tries < SHADOW_READ_TRIES; tries++) {
		ret = pmi8998_fg_read(chip, buf, addr, 2);
		if (ret)
			return ret;

		ret = pmi8998_fg_read(chip, buf_cp, cp_addr, 2);
		if (ret)
			return ret;

		if (!memcmp(buf, buf_cp, sizeof(buf))) {
			*val = get_unaligned_le16(buf);
			return 0;
		}
	}

	return -EAGAIN;
}

/**
 * @brief pmi8998_fg_get_current() - Get current being drawn from battery
 *
 * @param chip Pointer to chip
 * @param val Pointer to store value at
 * @return int 0 on success, negative errno on error
 */
static int pmi8998_fg_get_current(struct pmi8998_fg_chip *chip, int *val)
{
	u16 temp;
	int ret;

	ret = pmi8998_fg_read_shadowed(chip, PARAM_ADDR_BATT_CURRENT,
				       PARAM_ADDR_BATT_CURRENT_CP, &temp);
	if (ret) {
		dev_err(chip->dev, "Failed to read current: %d\n", ret);
		return ret;
	}

	//handle rev 1 too
	*val = div_s64((s64)(s16)temp * 488281, 1000);

	/*
	 * PSY API expects charging batteries to report a positive current, which is inverted
	 * to what the PMIC reports.
	 */
	*val = -*val;

	return 0;
}

/**
 * @brief pmi8998_fg_get_voltage() - Get voltage of battery
 *
 * @param chip Pointer to chip
 * @param val Pointer to store value at
 * @return int 0 on success, negative errno on error
 */
static int pmi8998_fg_get_voltage(struct pmi8998_fg_chip *chip, int *val)
{
	u16 temp;
	int ret;

	ret = pmi8998_fg_read_shadowed(chip, PARAM_ADDR_BATT_VOLTAGE,
				       PARAM_ADDR_BATT_VOLTAGE_CP, &temp);
	if (ret) {
		dev_err(chip->dev, "Failed to read voltage: %d\n", ret);
		return ret;
	}

	//handle rev 1 too
	*val = div_u64((u64)temp * 122070, 1000);
	return 0;
}

/**
 * @brief pmi8998_fg_get_temp_threshold() - Get configured temperature thresholds
 *
 * @param chip Pointer to chip
 * @param psp Power supply property of temperature limit
 * @param val Pointer to store value at
 * @return int 0 on success, negative errno on error
 */
static int pmi8998_fg_get_temp_threshold(struct pmi8998_fg_chip *chip,
					 enum power_supply_property psp, int *val)
{
	u8 temp;
	u16 reg;
	int ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_TEMP_MIN:
		reg = BATT_INFO_JEITA_COLD;
		break;
	case POWER_SUPPLY_PROP_TEMP_MAX:
		reg = BATT_INFO_JEITA_HOT;
		break;
	case POWER_SUPPLY_PROP_TEMP_ALERT_MIN:
		reg = BATT_INFO_JEITA_COOL;
		break;
	case POWER_SUPPLY_PROP_TEMP_ALERT_MAX:
		reg = BATT_INFO_JEITA_WARM;
		break;
	default:
		return -EINVAL;
	}

	ret = pmi8998_fg_read(chip, &temp, reg, 1);
	if (ret < 0) {
		dev_err(chip->dev, "Failed to read JEITA property %d level: %d\n", psp, ret);
		return ret;
	}

	/* Resolution is 0.5C. Base is -30C. */
	*val = (((5 * temp) / 10) - 30) * 10;
	return 0;
}

/************************
 * BATTERY POWER SUPPLY
 * **********************/

static enum power_supply_property pmi8998_fg_props[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_TEMP_MIN,
	POWER_SUPPLY_PROP_TEMP_MAX,
	POWER_SUPPLY_PROP_TEMP_ALERT_MIN,
	POWER_SUPPLY_PROP_TEMP_ALERT_MAX,
};

static int pmi8998_fg_get_property(struct power_supply *psy,
				   enum power_supply_property psp,
				   union power_supply_propval *val)
{
	struct pmi8998_fg_chip *chip = power_supply_get_drvdata(psy);
	int temp, ret = 0;

	dev_dbg(chip->dev, "Getting property: %d", psp);

	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
		/* Get status from charger if available */
		if (chip->chg_psy &&
		    chip->status != POWER_SUPPLY_STATUS_UNKNOWN) {
			val->intval = chip->status;
		} else {
			/*
			 * Fall back to capacity and current-based
			 * status checking
			 */
			ret = pmi8998_fg_get_capacity(chip, &temp);
			if (ret) {
				val->intval = POWER_SUPPLY_STATUS_UNKNOWN;
				break;
			}
			if (temp == 100) {
				val->intval = POWER_SUPPLY_STATUS_FULL;
				break;
			}

			ret = pmi8998_fg_get_current(chip, &temp);
			if (ret) {
				val->intval = POWER_SUPPLY_STATUS_UNKNOWN;
				break;
			}
			if (temp > 0)
				val->intval = POWER_SUPPLY_STATUS_CHARGING;
			else if (temp < 0)
				val->intval = POWER_SUPPLY_STATUS_DISCHARGING;
			else
				val->intval = POWER_SUPPLY_STATUS_NOT_CHARGING;
		}

		break;
	case POWER_SUPPLY_PROP_TECHNOLOGY:
		val->intval = POWER_SUPPLY_TECHNOLOGY_LION;
		break;
	case POWER_SUPPLY_PROP_CAPACITY:
		ret = pmi8998_fg_get_capacity(chip, &val->intval);
		break;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		ret = pmi8998_fg_get_current(chip, &val->intval);
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		ret = pmi8998_fg_get_voltage(chip, &val->intval);
		break;
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = 1;
		break;
	case POWER_SUPPLY_PROP_TEMP:
		ret = pmi8998_fg_get_temperature(chip, &val->intval);
		break;
	case POWER_SUPPLY_PROP_TEMP_MIN:
	case POWER_SUPPLY_PROP_TEMP_MAX:
	case POWER_SUPPLY_PROP_TEMP_ALERT_MIN:
	case POWER_SUPPLY_PROP_TEMP_ALERT_MAX:
		ret = pmi8998_fg_get_temp_threshold(chip, psp, &val->intval);
		break;
	default:
		dev_err(chip->dev, "invalid property: %d\n", psp);
		return -EINVAL;
	}

	return ret;
}

static const struct power_supply_desc batt_psy_desc = {
	.name = "qcom-battery",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = pmi8998_fg_props,
	.num_properties = ARRAY_SIZE(pmi8998_fg_props),
	.get_property = pmi8998_fg_get_property,
};

/********************
 * INIT FUNCTIONS
 * ******************/

/*
 * Recover the memory interface after an IMA exception or a stuck
 * transaction. The sequence is the gen3 one of the downstream driver
 * (fg_run_iacs_clear_sequence()): hold IACS_CLR with the static clock
 * on, run dummy single reads of word 0 until the hardware status and
 * the exceptions are clear, then release the interface.
 */
static int pmi8998_fg_iacs_clear_sequence(struct pmi8998_fg_chip *chip)
{
	u8 hw_sts, exp_sts, val = 0;
	int tries = IACS_CLEAR_TRIES;
	int ret;

	ret = pmi8998_fg_masked_write(chip, MEM_INTF_IMA_CFG,
				      IACS_CLR_BIT | STATIC_CLK_EN_BIT,
				      IACS_CLR_BIT | STATIC_CLK_EN_BIT);
	if (ret)
		return ret;

	/* Single read transactions */
	ret = pmi8998_fg_masked_write(chip, MEM_INTF_IMA_CTL,
				      MEM_ACS_BURST_BIT | IMA_WR_EN_BIT, 0);
	if (ret)
		return ret;

	ret = pmi8998_fg_masked_write(chip, MEM_INTF_CFG,
				      MEM_ACCESS_REQ_BIT | IACS_SLCT_BIT,
				      MEM_ACCESS_REQ_BIT | IACS_SLCT_BIT);
	if (ret)
		return ret;

	/* Let the clock reach the fuel gauge */
	usleep_range(35, 40);

	do {
		/* The address MSB is always zero on gen3 */
		ret = pmi8998_fg_write(chip, &val, MEM_INTF_ADDR_MSB, 1);
		if (ret)
			return ret;

		ret = pmi8998_fg_write(chip, &val, MEM_INTF_WR_DATA3, 1);
		if (ret)
			return ret;

		ret = pmi8998_fg_read(chip, &val, MEM_INTF_RD_DATA3, 1);
		if (ret)
			return ret;
		val = 0;

		usleep_range(35, 40);

		ret = pmi8998_fg_read(chip, &hw_sts, MEM_INTF_IMA_HW_STS, 1);
		if (ret)
			return ret;

		if (hw_sts)
			continue;

		ret = pmi8998_fg_read(chip, &exp_sts, MEM_INTF_IMA_EXP_STS, 1);
		if (ret)
			return ret;

		if (!exp_sts)
			break;
	} while (--tries);

	if (!tries)
		dev_err(chip->dev, "IMA error not cleared, hw_sts=%#x\n", hw_sts);

	ret = pmi8998_fg_masked_write(chip, MEM_INTF_IMA_CFG, IACS_CLR_BIT, 0);
	if (ret)
		return ret;

	udelay(5);

	ret = pmi8998_fg_masked_write(chip, MEM_INTF_CFG,
				      MEM_ACCESS_REQ_BIT | IACS_SLCT_BIT, 0);
	if (ret)
		return ret;

	/* Before the next transaction */
	usleep_range(35, 40);

	return 0;
}

static int pmi8998_fg_clear_ima(struct pmi8998_fg_chip *chip, bool check_hw_sts)
{
	u8 err_sts, exp_sts, hw_sts;
	bool run_err_clr_seq = false;
	int ret;

	ret = pmi8998_fg_read(chip, &err_sts, MEM_INTF_IMA_ERR_STS, 1);
	if (ret) {
		dev_err(chip->dev, "Failed to read IMA_ERR_STS: %d\n", ret);
		return ret;
	}

	ret = pmi8998_fg_read(chip, &exp_sts,
			      MEM_INTF_IMA_EXP_STS, 1);
	if (ret) {
		dev_err(chip->dev, "Failed to read IMA_EXP_STS: %d\n", ret);
		return ret;
	}

	if (check_hw_sts) {
		ret = pmi8998_fg_read(chip, &hw_sts,
				      MEM_INTF_IMA_HW_STS, 1);
		if (ret) {
			dev_err(chip->dev, "Failed to read IMA_HW_STS: %d\n", ret);
			return ret;
		}
		/*
		 * Lower nibble should be equal to upper nibble before SRAM
		 * transactions begins from SW side.
		 */
		if ((hw_sts & 0x0f) != hw_sts >> 4) {
			dev_dbg(chip->dev, "IMA HW not in correct state, hw_sts=%x\n",
				hw_sts);
			run_err_clr_seq = true;
		}
	}

	if (exp_sts & IMA_EXP_ERR_MASK) {
		dev_dbg(chip->dev, "IMA exception bit set, exp_sts=%x\n", exp_sts);
		run_err_clr_seq = true;
	}

	if (run_err_clr_seq) {
		ret = pmi8998_fg_iacs_clear_sequence(chip);
		return ret ? ret : -EAGAIN;
	}

	return 0;
}

static int pmi8998_fg_wait_iacs_ready(struct pmi8998_fg_chip *chip)
{
	unsigned int sts;
	int ret;

	/* The ready bit can lag the previous access */
	usleep_range(30, 35);

	ret = regmap_read_poll_timeout(chip->regmap,
				       chip->base + MEM_INTF_IMA_OPR_STS, sts,
				       sts & IACS_RDY_BIT, 5000, 1500000);
	if (ret == -ETIMEDOUT) {
		dev_err(chip->dev, "IACS not ready, opr_sts=%#x\n", sts);
		ret = pmi8998_fg_clear_ima(chip, false);
		return ret ? ret : -EBUSY;
	}

	return ret;
}

static int pmi8998_fg_set_sram_address(struct pmi8998_fg_chip *chip,
				       u16 address)
{
	/* The address MSB is always zero on gen3 */
	u8 buf[2] = { address & 0xff, 0 };

	return pmi8998_fg_write(chip, buf, MEM_INTF_ADDR_LSB, 2);
}

/*
 * One IMA read of len bytes, starting at byte offset of SRAM word address.
 * The PM660 fuel gauge only supports single (one word) transactions, so
 * the address is moved on after every word. The caller releases the
 * memory interface.
 */
static int pmi8998_fg_sram_read_once(struct pmi8998_fg_chip *chip,
				     u16 address, u8 offset, u8 *val, int len)
{
	unsigned int req, start, end;
	int n, ret;

	/* Wait for any other user of the interface to let go */
	ret = regmap_read_poll_timeout(chip->regmap, chip->base + MEM_INTF_CFG,
				       req, !(req & MEM_ACCESS_REQ_BIT),
				       4000, 20000);
	if (ret)
		return ret == -ETIMEDOUT ? -EBUSY : ret;

	ret = pmi8998_fg_masked_write(chip, MEM_INTF_CFG,
				      MEM_ACCESS_REQ_BIT | IACS_SLCT_BIT,
				      MEM_ACCESS_REQ_BIT | IACS_SLCT_BIT);
	if (ret)
		return ret;

	ret = pmi8998_fg_masked_write(chip, MEM_INTF_IMA_CTL,
				      MEM_ACS_BURST_BIT | IMA_WR_EN_BIT, 0);
	if (ret)
		return ret;

	ret = pmi8998_fg_wait_iacs_ready(chip);
	if (ret)
		return ret;

	ret = pmi8998_fg_set_sram_address(chip, address);
	if (ret)
		return ret;

	ret = pmi8998_fg_wait_iacs_ready(chip);
	if (ret)
		return ret;

	/* The fuel gauge algorithm must not run while the words are read */
	ret = regmap_read(chip->regmap, chip->base + MEM_INTF_BEAT_COUNT,
			  &start);
	if (ret)
		return ret;

	while (len > 0) {
		n = min_t(int, SRAM_BYTES_PER_WORD - offset, len);
		ret = pmi8998_fg_read(chip, val, MEM_INTF_RD_DATA0 + offset, n);
		if (ret)
			return ret;

		val += n;
		len -= n;
		offset = 0;

		ret = pmi8998_fg_clear_ima(chip, false);
		if (ret)
			return ret;

		if (len) {
			ret = pmi8998_fg_set_sram_address(chip, ++address);
			if (ret)
				return ret;
		}

		ret = pmi8998_fg_wait_iacs_ready(chip);
		if (ret)
			return ret;
	}

	ret = regmap_read(chip->regmap, chip->base + MEM_INTF_BEAT_COUNT, &end);
	if (ret)
		return ret;

	if ((start ^ end) & BEAT_COUNT_MASK)
		return -EAGAIN;

	return 0;
}

static int pmi8998_fg_sram_read(struct pmi8998_fg_chip *chip, u16 address,
				u8 offset, u8 *val, int len)
{
	int tries = SRAM_TRIES;
	int ret, rel;

	if (offset >= SRAM_BYTES_PER_WORD || len <= 0 ||
	    address + (offset + len - 1) / SRAM_BYTES_PER_WORD >
	    SRAM_ADDRESS_MAX)
		return -EINVAL;

	guard(mutex)(&chip->sram_lock);

	do {
		ret = pmi8998_fg_sram_read_once(chip, address, offset, val,
						len);

		rel = pmi8998_fg_masked_write(chip, MEM_INTF_CFG,
					      MEM_ACCESS_REQ_BIT |
					      IACS_SLCT_BIT, 0);
		if (!ret)
			ret = rel;
	} while ((ret == -EAGAIN || ret == -EBUSY) && --tries);

	if (ret)
		dev_err(chip->dev, "Failed to read SRAM word %u: %d\n",
			address, ret);

	return ret;
}

/*
 * One IMA write of len bytes, starting at byte offset of SRAM word
 * address, one word per transaction. Only the bytes given are written:
 * the byte enables mask the rest of each word. The caller releases the
 * memory interface.
 */
static int pmi8998_fg_sram_write_once(struct pmi8998_fg_chip *chip,
				      u16 address, u8 offset, const u8 *val,
				      int len)
{
	u8 byte_en, zero = 0;
	unsigned int req;
	int n, ret;

	ret = regmap_read_poll_timeout(chip->regmap, chip->base + MEM_INTF_CFG,
				       req, !(req & MEM_ACCESS_REQ_BIT),
				       4000, 20000);
	if (ret)
		return ret == -ETIMEDOUT ? -EBUSY : ret;

	ret = pmi8998_fg_masked_write(chip, MEM_INTF_CFG,
				      MEM_ACCESS_REQ_BIT | IACS_SLCT_BIT,
				      MEM_ACCESS_REQ_BIT | IACS_SLCT_BIT);
	if (ret)
		return ret;

	ret = pmi8998_fg_masked_write(chip, MEM_INTF_IMA_CTL,
				      MEM_ACS_BURST_BIT | IMA_WR_EN_BIT,
				      IMA_WR_EN_BIT);
	if (ret)
		return ret;

	ret = pmi8998_fg_wait_iacs_ready(chip);
	if (ret)
		return ret;

	ret = pmi8998_fg_set_sram_address(chip, address);
	if (ret)
		return ret;

	ret = pmi8998_fg_wait_iacs_ready(chip);
	if (ret)
		return ret;

	while (len > 0) {
		n = min_t(int, SRAM_BYTES_PER_WORD - offset, len);
		byte_en = GENMASK(offset + n - 1, offset);

		ret = pmi8998_fg_write(chip, &byte_en, MEM_INTF_IMA_BYTE_EN, 1);
		if (ret)
			return ret;

		ret = pmi8998_fg_write(chip, val,
				       MEM_INTF_WR_DATA0 + offset, n);
		if (ret)
			return ret;

		/*
		 * Writing WR_DATA3 starts the transaction. When byte 3 is not
		 * part of the write, a dummy value starts it; the byte enables
		 * keep it out of the SRAM.
		 */
		if (!(byte_en & BIT(3))) {
			ret = pmi8998_fg_write(chip, &zero, MEM_INTF_WR_DATA3, 1);
			if (ret)
				return ret;
		}

		ret = pmi8998_fg_clear_ima(chip, false);
		if (ret)
			return ret;

		val += n;
		len -= n;
		offset = 0;

		if (len) {
			ret = pmi8998_fg_set_sram_address(chip, ++address);
			if (ret)
				return ret;
		}

		ret = pmi8998_fg_wait_iacs_ready(chip);
		if (ret)
			return ret;
	}

	return 0;
}

static int pmi8998_fg_sram_write(struct pmi8998_fg_chip *chip, u16 address,
				 u8 offset, const u8 *val, int len)
{
	int tries = SRAM_TRIES;
	int ret, rel;

	if (offset >= SRAM_BYTES_PER_WORD || len <= 0 ||
	    address + (offset + len - 1) / SRAM_BYTES_PER_WORD >
	    SRAM_ADDRESS_MAX)
		return -EINVAL;

	guard(mutex)(&chip->sram_lock);

	do {
		ret = pmi8998_fg_sram_write_once(chip, address, offset, val,
						 len);

		rel = pmi8998_fg_masked_write(chip, MEM_INTF_CFG,
					      MEM_ACCESS_REQ_BIT |
					      IACS_SLCT_BIT, 0);
		if (!ret)
			ret = rel;
	} while ((ret == -EAGAIN || ret == -EBUSY) && --tries);

	if (ret)
		dev_err(chip->dev, "Failed to write SRAM word %u: %d\n",
			address, ret);

	return ret;
}

/* Write the len low bytes of raw, little endian, from offset of word */
static int pmi8998_fg_sram_write_raw(struct pmi8998_fg_chip *chip, u16 word,
				     u8 offset, s32 raw, int len)
{
	__le32 buf = cpu_to_le32(raw);

	return pmi8998_fg_sram_write(chip, word, offset, (u8 *)&buf, len);
}

/*
 * The encodings are those of the downstream driver for this layout: a
 * voltage in 244.141 uV steps, a one byte voltage in 15.625 mV steps
 * above 2 V, a current in 122.07 uA steps (negative when charging), the
 * charge termination current in 3.90625 mA steps and its base in
 * 0.9765625 mA steps.
 */
static s32 pmi8998_fg_encode_volt(u32 uv)
{
	return div_u64((u64)uv * 1000, 244141);
}

static int pmi8998_fg_encode_volt_byte(u32 uv, u8 *raw)
{
	u32 val;

	if (uv < 2000000)
		return -ERANGE;

	val = (uv - 2000000) / 15625;
	if (val > U8_MAX)
		return -ERANGE;

	*raw = val;
	return 0;
}

static s32 pmi8998_fg_encode_curr(s32 ua)
{
	return div_s64((s64)ua * 1000, 122070);
}

/*
 * Algorithm settings the downstream driver writes at every boot, with its
 * defaults: the state of charge steps that raise an interrupt, and the
 * pulse, filters and current of the battery resistance (ESR) measurement.
 */
static int pmi8998_fg_configure_algorithm(struct pmi8998_fg_chip *chip)
{
	u8 delta = DELTA_SOC_DEFAULT_PCT * 2048 / 100;
	u8 pulse = div_u64((u64)ESR_PULSE_THRESH_DEFAULT_UA * 100, 390625);
	u8 filter[2] = {
		ESR_TIGHT_FILTER_DEFAULT_UPCT * 512 / 1000000,
		ESR_BROAD_FILTER_DEFAULT_UPCT * 512 / 1000000,
	};
	u8 cfg;
	int ret;

	ret = pmi8998_fg_sram_write(chip, SRAM_DELTA_MSOC_WORD, 0, &delta, 1);
	if (ret)
		return ret;

	ret = pmi8998_fg_sram_write(chip, SRAM_DELTA_BSOC_WORD,
				    SRAM_DELTA_BSOC_OFFSET, &delta, 1);
	if (ret)
		return ret;

	ret = pmi8998_fg_sram_write(chip, SRAM_ESR_PULSE_WORD,
				    SRAM_ESR_PULSE_OFFSET, &pulse, 1);
	if (ret)
		return ret;

	ret = pmi8998_fg_sram_write(chip, SRAM_ESR_FILTER_WORD, 0, filter,
				    sizeof(filter));
	if (ret)
		return ret;

	ret = pmi8998_fg_sram_read(chip, SRAM_ESR_CFG_WORD, 0, &cfg, 1);
	if (ret)
		return ret;

	cfg |= VOLTAGE_MODE_SAT_CLEAR_BIT;
	ret = pmi8998_fg_sram_write(chip, SRAM_ESR_CFG_WORD, 0, &cfg, 1);
	if (ret)
		return ret;

	return pmi8998_fg_masked_write(chip, BATT_INFO_ESR_PULL_DN_CFG,
				       ESR_PULL_DOWN_IVAL_MASK,
				       ESR_MEAS_CUR_120MA);
}

/*
 * The charger resumes once the battery falls below the recharge voltage.
 * In the cool and warm zones the hardware lowers the float voltage, so a
 * board can give a lower recharge voltage there, or charging would
 * restart as soon as it ends.
 */
static int pmi8998_fg_update_recharge(struct pmi8998_fg_chip *chip)
{
	int zone, ret;
	u8 sts;

	guard(mutex)(&chip->zone_lock);

	ret = pmi8998_fg_read(chip, &sts, BATT_INFO_BATT_TEMP_STS, 1);
	if (ret)
		return ret;

	if (sts & (JEITA_TOO_HOT_STS_BIT | JEITA_HOT_STS_BIT))
		zone = FG_ZONE_WARM;
	else if (sts & (JEITA_TOO_COLD_STS_BIT | JEITA_COLD_STS_BIT))
		zone = FG_ZONE_COOL;
	else
		zone = FG_ZONE_NORMAL;

	if (zone == chip->zone)
		return 0;

	ret = pmi8998_fg_sram_write(chip, SRAM_RECHARGE_WORD,
				    SRAM_RECHARGE_VOLT_OFFSET,
				    &chip->recharge[zone], 1);
	if (ret)
		return ret;

	chip->zone = zone;
	return 0;
}

static int pmi8998_fg_configure(struct pmi8998_fg_chip *chip)
{
	struct power_supply_battery_info *info;
	u32 cutoff_uv = CUTOFF_VOLT_DEFAULT_UV;
	u32 term_ua = CHG_TERM_CURR_DEFAULT_UA;
	u32 sys_term_ua = SYS_TERM_CURR_DEFAULT_UA;
	u32 recharge_uv = RECHARGE_VOLT_DEFAULT_UV;
	u32 recharge_cool_uv, recharge_warm_uv;
	u8 term[SRAM_BYTES_PER_WORD], empty;
	s32 cutoff, sys_term;
	u64 chg_term;
	u32 val;
	int ret;

	/*
	 * Only the PM660 layout and its single word memory access are
	 * known to work here. The downstream driver reaches the PMI8998
	 * SRAM through DMA instead, with a different layout on revision 1.
	 */
	if (chip->pmic->subtype != PM660_SUBTYPE)
		return 0;

	ret = power_supply_get_battery_info(chip->batt_psy, &info);
	if (ret)
		return dev_err_probe(chip->dev, ret,
				     "Failed to get battery info\n");

	if (power_supply_battery_info_has_prop(info,
			POWER_SUPPLY_PROP_VOLTAGE_MIN_DESIGN))
		cutoff_uv = info->voltage_min_design_uv;
	if (power_supply_battery_info_has_prop(info,
			POWER_SUPPLY_PROP_CHARGE_TERM_CURRENT))
		term_ua = info->charge_term_current_ua;

	power_supply_put_battery_info(chip->batt_psy, info);

	if (!device_property_read_u32(chip->dev,
				      "qcom,sys-term-current-microamp", &val))
		sys_term_ua = val;
	if (!device_property_read_u32(chip->dev,
				      "qcom,recharge-voltage-microvolt", &val))
		recharge_uv = val;

	/* Without zone values one recharge voltage applies at any temperature */
	recharge_cool_uv = recharge_uv;
	recharge_warm_uv = recharge_uv;
	device_property_read_u32(chip->dev,
				 "qcom,recharge-voltage-cool-microvolt",
				 &recharge_cool_uv);
	device_property_read_u32(chip->dev,
				 "qcom,recharge-voltage-warm-microvolt",
				 &recharge_warm_uv);

	if (sys_term_ua > S32_MAX)
		return dev_err_probe(chip->dev, -ERANGE,
				     "System termination current out of range\n");

	cutoff = pmi8998_fg_encode_volt(cutoff_uv);
	chg_term = div_u64((u64)term_ua * 100, 390625);
	sys_term = pmi8998_fg_encode_curr(-(s32)sys_term_ua);
	if (cutoff > U16_MAX || chg_term > U8_MAX || sys_term < -(1 << 23))
		return dev_err_probe(chip->dev, -ERANGE,
				     "Battery limits out of range\n");

	ret = pmi8998_fg_encode_volt_byte(recharge_uv,
					  &chip->recharge[FG_ZONE_NORMAL]);
	if (!ret)
		ret = pmi8998_fg_encode_volt_byte(recharge_cool_uv,
						  &chip->recharge[FG_ZONE_COOL]);
	if (!ret)
		ret = pmi8998_fg_encode_volt_byte(recharge_warm_uv,
						  &chip->recharge[FG_ZONE_WARM]);
	if (ret)
		return dev_err_probe(chip->dev, ret,
				     "Recharge voltage out of range\n");

	ret = pmi8998_fg_encode_volt_byte(EMPTY_VOLT_DEFAULT_UV, &empty);
	if (ret)
		return ret;

	/* State of charge is 0% at the cutoff voltage */
	ret = pmi8998_fg_sram_write_raw(chip, SRAM_CUTOFF_VOLT_WORD, 0,
					cutoff, 2);
	if (ret)
		return ret;

	ret = pmi8998_fg_sram_write_raw(chip, SRAM_CUTOFF_CURR_WORD, 0,
					pmi8998_fg_encode_curr(CUTOFF_CURR_DEFAULT_UA),
					3);
	if (ret)
		return ret;

	/* State of charge reaches 100% as the charge current falls to this */
	ret = pmi8998_fg_sram_write_raw(chip, SRAM_SYS_TERM_CURR_WORD, 0,
					sys_term, 3);
	if (ret)
		return ret;

	ret = pmi8998_fg_sram_read(chip, SRAM_TERM_WORD, 0, term, sizeof(term));
	if (ret)
		return ret;

	term[SRAM_CHG_TERM_BASE_OFFSET] =
		div_u64((u64)CHG_TERM_BASE_DEFAULT_UA * 1024, 1000000);
	term[SRAM_CHG_TERM_CURR_OFFSET] = chg_term;
	/* Below the empty voltage the state of charge is reported as 0% */
	term[SRAM_EMPTY_VOLT_OFFSET] = empty;

	ret = pmi8998_fg_sram_write(chip, SRAM_TERM_WORD, 0, term, sizeof(term));
	if (ret)
		return ret;

	ret = pmi8998_fg_configure_algorithm(chip);
	if (ret)
		return ret;

	/* Interrupt on every 2 degrees, the downstream default */
	ret = pmi8998_fg_masked_write(chip, BATT_INFO_BATT_TMPR_INTR,
				      CHANGE_THOLD_MASK, BTEMP_DELTA_2K);
	if (ret)
		return ret;

	chip->zone = -1;
	chip->sram_configured = true;

	return pmi8998_fg_update_recharge(chip);
}

static irqreturn_t pmi8998_fg_handle_soc_delta(int irq, void *data)
{
	struct pmi8998_fg_chip *chip = data;

	/* Signal change in state of charge */
	power_supply_changed(chip->batt_psy);
	dev_dbg(chip->dev, "SOC changed");

	return IRQ_HANDLED;
}

static irqreturn_t pmi8998_fg_handle_batt_temp_delta(int irq, void *data)
{
	struct pmi8998_fg_chip *chip = data;

	pmi8998_fg_update_recharge(chip);

	return IRQ_HANDLED;
}

static void pmi8998_fg_status_changed_worker(struct work_struct *work)
{
	struct pmi8998_fg_chip *chip = container_of(work, struct pmi8998_fg_chip,
						    status_changed_work.work);

	power_supply_changed(chip->batt_psy);
}

static int pmi8998_fg_notifier_call(struct notifier_block *nb, unsigned long val, void *v)
{
	struct pmi8998_fg_chip *chip = container_of(nb, struct pmi8998_fg_chip, nb);
	struct power_supply *psy = v;
	union power_supply_propval propval;
	int ret;

	if (psy == chip->chg_psy) {
		ret = power_supply_get_property(psy,
						POWER_SUPPLY_PROP_STATUS, &propval);
		if (ret)
			chip->status = POWER_SUPPLY_STATUS_UNKNOWN;
		else
			chip->status = propval.intval;

		/* Charger events also catch zone changes between interrupts */
		if (chip->sram_configured)
			pmi8998_fg_update_recharge(chip);

		power_supply_changed(chip->batt_psy);

		if (chip->status == POWER_SUPPLY_STATUS_UNKNOWN) {
			/*
			 * REVISIT: Find better solution or remove current-based
			 * status checking once checking is properly implemented
			 * in charger drivers

			 * Sometimes it take a while for current to stabilize,
			 * so signal property change again later to make sure
			 * current-based status is properly detected.
			 */
			cancel_delayed_work_sync(&chip->status_changed_work);
			schedule_delayed_work(&chip->status_changed_work,
					      msecs_to_jiffies(1000));
		}
	}

	return NOTIFY_OK;
}

static void pmi8998_fg_unregister_notifier(void *data)
{
	struct pmi8998_fg_chip *chip = data;

	power_supply_unreg_notifier(&chip->nb);
	cancel_delayed_work_sync(&chip->status_changed_work);
}

static int pmi8998_fg_probe(struct platform_device *pdev)
{
	struct power_supply_config supply_config = {};
	struct pmi8998_fg_chip *chip;
	const __be32 *prop_addr;
	int irq;
	u8 dma_status;
	bool error_present;
	int ret;

	chip = devm_kzalloc(&pdev->dev, sizeof(*chip), GFP_KERNEL);
	if (!chip)
		return -ENOMEM;

	chip->dev = &pdev->dev;

	ret = devm_mutex_init(chip->dev, &chip->sram_lock);
	if (ret)
		return ret;

	ret = devm_mutex_init(chip->dev, &chip->zone_lock);
	if (ret)
		return ret;

	chip->regmap = dev_get_regmap(pdev->dev.parent, NULL);
	if (!chip->regmap) {
		dev_err(chip->dev, "Failed to locate the regmap\n");
		return -ENODEV;
	}

	/* Get base address */
	prop_addr = of_get_address(pdev->dev.of_node, 0, NULL, NULL);
	if (!prop_addr) {
		dev_err(chip->dev, "Failed to read SOC base address from dt\n");
		return -EINVAL;
	}
	chip->base = be32_to_cpu(*prop_addr);

	chip->pmic = qcom_pmic_get(chip->dev);
	if (IS_ERR(chip->pmic))
		return dev_err_probe(chip->dev, PTR_ERR(chip->pmic),
				     "Failed to get the PMIC\n");

	/*
	 * Change the FG_MEM_INT interrupt to track IACS_READY
	 * condition instead of end-of-transaction. This makes sure
	 * that the next transaction starts only after the hw is ready.
	 * IACS_INTR_SRC_SLCT is BIT(3)
	 */
	ret = pmi8998_fg_masked_write(chip, MEM_INTF_IMA_CFG, BIT(3), BIT(3));
	if (ret) {
		dev_err(chip->dev,
			"Failed to configure interrupt sourete: %d\n", ret);
		return ret;
	}

	ret = pmi8998_fg_clear_ima(chip, true);
	if (ret && ret != -EAGAIN) {
		dev_err(chip->dev, "Failed to clear IMA exception: %d\n", ret);
		return ret;
	}

	/* Check and clear DMA errors */
	ret = pmi8998_fg_read(chip, &dma_status, MEM_IF_DMA_STS, 1);
	if (ret < 0) {
		dev_err(chip->dev, "Failed to read dma_status: %d\n", ret);
		return ret;
	}

	error_present = dma_status & (BIT(1) | BIT(2));
	ret = pmi8998_fg_masked_write(chip, MEM_IF_DMA_CTL, BIT(0),
				      error_present ? BIT(0) : 0);
	if (ret < 0) {
		dev_err(chip->dev, "Failed to write dma_ctl: %d\n", ret);
		return ret;
	}

	/* The charger named in power-supplies, if any, for status checking */
	chip->chg_psy = devm_power_supply_get_by_reference(chip->dev,
							   "power-supplies");
	if (!chip->chg_psy)
		return dev_err_probe(chip->dev, -EPROBE_DEFER,
				     "Charger supply not registered yet\n");
	if (IS_ERR(chip->chg_psy)) {
		ret = PTR_ERR(chip->chg_psy);
		dev_warn(chip->dev, "Failed to get charger supply: %d\n", ret);
		chip->chg_psy = NULL;
	}

	supply_config.drv_data = chip;

	chip->batt_psy = devm_power_supply_register(chip->dev,
						    &batt_psy_desc, &supply_config);
	if (IS_ERR(chip->batt_psy)) {
		if (PTR_ERR(chip->batt_psy) != -EPROBE_DEFER)
			dev_err(&pdev->dev, "Failed to register battery\n");
		return PTR_ERR(chip->batt_psy);
	}

	platform_set_drvdata(pdev, chip);

	/* The gauge still measures with the settings it already has */
	ret = pmi8998_fg_configure(chip);
	if (ret)
		dev_warn(chip->dev, "Battery limits not fully programmed: %d\n",
			 ret);

	/* Get soc-delta IRQ */
	irq = of_irq_get_byname(pdev->dev.of_node, "soc-delta");
	if (irq < 0) {
		dev_err(&pdev->dev, "Failed to get irq soc-delta byname: %d\n",
			irq);
		return irq;
	}

	ret = devm_request_threaded_irq(chip->dev, irq, NULL,
					pmi8998_fg_handle_soc_delta,
					IRQF_ONESHOT, "soc-delta", chip);
	if (ret < 0) {
		dev_err(&pdev->dev, "Failed to request soc-delta IRQ: %d\n", ret);
		return ret;
	}

	/* Follow the battery temperature zone for the recharge voltage */
	if (chip->sram_configured) {
		irq = platform_get_irq_byname_optional(pdev, "batt-temp-delta");
		if (irq == -EPROBE_DEFER)
			return irq;
		if (irq > 0) {
			ret = devm_request_threaded_irq(chip->dev, irq, NULL,
							pmi8998_fg_handle_batt_temp_delta,
							IRQF_ONESHOT,
							"batt-temp-delta", chip);
			if (ret)
				return dev_err_probe(chip->dev, ret,
						     "Failed to request batt-temp-delta IRQ\n");

			/* A zone change must also be seen while suspended */
			ret = devm_device_init_wakeup(chip->dev);
			if (ret)
				return ret;

			ret = devm_pm_set_wake_irq(chip->dev, irq);
			if (ret)
				return dev_err_probe(chip->dev, ret,
						     "Failed to set the wake IRQ\n");
		}
	}

	if (chip->chg_psy) {
		INIT_DELAYED_WORK(&chip->status_changed_work,
				  pmi8998_fg_status_changed_worker);

		chip->nb.notifier_call = pmi8998_fg_notifier_call;
		ret = power_supply_reg_notifier(&chip->nb);
		if (ret) {
			dev_err(chip->dev,
				"Failed to register notifier: %d\n", ret);
			return ret;
		}

		ret = devm_add_action_or_reset(chip->dev,
					       pmi8998_fg_unregister_notifier,
					       chip);
		if (ret)
			return ret;
	}

	return 0;
}

static const struct of_device_id fg_match_id_table[] = {
	{ .compatible = "qcom,pmi8998-fg" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, fg_match_id_table);

static struct platform_driver pmi8998_fg_driver = {
	.probe = pmi8998_fg_probe,
	.driver = {
		.name = "pmi8998-fg",
		.of_match_table = fg_match_id_table,
	},
};

module_platform_driver(pmi8998_fg_driver);

MODULE_AUTHOR("Caleb Connolly <caleb@connolly.tech>");
MODULE_AUTHOR("Joel Selvaraj <jo@jsfamily.in>");
MODULE_AUTHOR("Yassine Oudjana <y.oudjana@protonmail.com>");
MODULE_DESCRIPTION("Qualcomm PMIC Fuel Gauge Driver");
MODULE_LICENSE("GPL v2");
