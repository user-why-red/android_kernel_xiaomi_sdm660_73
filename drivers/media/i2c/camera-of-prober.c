// SPDX-License-Identifier: GPL-2.0-only
/*
 * Prober for camera modules with different sensors
 *
 * Copyright (c) 2026, Santhosh <santhosh.user.why.red@gmail.com>
 *
 * Phones are often built with modules from several makers, which can have
 * different sensors. The sensors use the same pins, supplies and lanes, some
 * even the same I2C address, so their drivers can't all try their luck. The
 * device tree describes each of them with the status "fail-needs-probe", and
 * this driver enables the one that is there.
 *
 * Sensors on the same I2C bus that are connected to the same port of the
 * receiver are alternatives to each other. They are powered one at a time, with
 * the resources in their own node, and told apart by their chip ID. The lens of
 * the sensor can have a different driver on each module as well and is enabled
 * together with it.
 *
 * The clock and reset pins have to be set up without the sensor, usually by the
 * I2C controller, as pinctrl states only apply to devices that have a driver.
 */

#include <linux/array_size.h>
#include <linux/cleanup.h>
#include <linux/clk.h>
#include <linux/clk/clk-conf.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/i2c-of-prober.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_graph.h>
#include <linux/platform_device.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/string.h>

#define DRV_NAME		"camera-of-prober"

#define CAMERA_MAX_CANDIDATES	8
#define CAMERA_MAX_SUPPLIES	4

/*
 * Sensors want up to 20 ms between the end of their reset and the first I2C
 * transfer.
 */
#define CAMERA_BOOT_MS		20

/* Both the address of the register and its value have 16 bits */
struct camera_chip_id {
	u16 reg;
	u16 val;
};

struct camera_power {
	struct regulator *supplies[CAMERA_MAX_SUPPLIES];
	unsigned int num_supplies;
	struct gpio_desc *reset;
	struct clk *clk;
};

static const struct of_device_id camera_of_match[] = {
	{
		.compatible = "ovti,ov13855",
		.data = &(const struct camera_chip_id) { 0x300b, 0xd855 },
	}, {
		.compatible = "samsung,s5k2l7",
		.data = &(const struct camera_chip_id) { 0x0000, 0x20c7 },
	}, {
		.compatible = "samsung,s5k3l8",
		.data = &(const struct camera_chip_id) { 0x0000, 0x30c8 },
	}, {
		.compatible = "sony,imx376",
		.data = &(const struct camera_chip_id) { 0x0016, 0x0376 },
	}, {
		.compatible = "sony,imx486",
		.data = &(const struct camera_chip_id) { 0x0016, 0x0486 },
	},
	{ }
};

static bool camera_needs_probe(const struct device_node *node)
{
	return of_property_match_string(node, "status", "fail-needs-probe") == 0;
}

static void camera_power_put(struct camera_power *power)
{
	while (power->num_supplies)
		regulator_put(power->supplies[--power->num_supplies]);

	clk_put(power->clk);
	gpiod_put(power->reset);
}

static int camera_get_supplies(struct device *dev, struct device_node *node,
			       struct camera_power *power)
{
	const struct property *prop;

	for_each_property_of_node(node, prop) {
		struct regulator *supply;

		if (!strends(prop->name, "-supply"))
			continue;

		if (power->num_supplies == CAMERA_MAX_SUPPLIES)
			return -E2BIG;

		char *name __free(kfree) =
			kstrndup(prop->name, strlen(prop->name) - strlen("-supply"),
				 GFP_KERNEL);
		if (!name)
			return -ENOMEM;

		supply = of_regulator_get(dev, node, name);
		if (IS_ERR(supply))
			return PTR_ERR(supply);

		power->supplies[power->num_supplies++] = supply;
	}

	return 0;
}

static int camera_power_get(struct device *dev, struct device_node *node,
			    struct camera_power *power)
{
	int ret;

	power->reset = fwnode_gpiod_get(of_fwnode_handle(node), "reset",
					GPIOD_OUT_HIGH, DRV_NAME);
	if (IS_ERR(power->reset)) {
		ret = PTR_ERR(power->reset);
		power->reset = NULL;
		if (ret != -ENOENT)
			goto err_put;
	}

	ret = of_clk_set_defaults(node, false);
	if (ret)
		goto err_put;

	power->clk = of_clk_get(node, 0);
	if (IS_ERR(power->clk)) {
		ret = PTR_ERR(power->clk);
		power->clk = NULL;
		if (ret != -ENOENT)
			goto err_put;
	}

	ret = camera_get_supplies(dev, node, power);
	if (ret)
		goto err_put;

	return 0;

err_put:
	camera_power_put(power);

	return ret;
}

static int camera_power_on(struct camera_power *power)
{
	unsigned int i;
	int ret;

	for (i = 0; i < power->num_supplies; i++) {
		ret = regulator_enable(power->supplies[i]);
		if (ret)
			goto err_disable;
		usleep_range(1000, 2000);
	}

	ret = clk_prepare_enable(power->clk);
	if (ret)
		goto err_disable;

	usleep_range(1000, 2000);
	gpiod_set_value_cansleep(power->reset, 0);
	msleep(CAMERA_BOOT_MS);

	return 0;

err_disable:
	while (i--)
		regulator_disable(power->supplies[i]);

	return ret;
}

static void camera_power_off(struct camera_power *power)
{
	unsigned int i = power->num_supplies;

	gpiod_set_value_cansleep(power->reset, 1);
	clk_disable_unprepare(power->clk);
	while (i--)
		regulator_disable(power->supplies[i]);
}

static int camera_read_id(struct i2c_adapter *i2c, u16 addr, u16 reg, u16 *val)
{
	__be16 reg_be = cpu_to_be16(reg);
	__be16 val_be;
	struct i2c_msg msgs[] = {
		{
			.addr = addr,
			.len = sizeof(reg_be),
			.buf = (u8 *)&reg_be,
		}, {
			.addr = addr,
			.flags = I2C_M_RD,
			.len = sizeof(val_be),
			.buf = (u8 *)&val_be,
		},
	};
	int ret;

	ret = i2c_transfer(i2c, msgs, ARRAY_SIZE(msgs));
	if (ret != ARRAY_SIZE(msgs))
		return ret < 0 ? ret : -EIO;

	*val = be16_to_cpu(val_be);

	return 0;
}

static int camera_identify(struct device *dev, struct i2c_adapter *i2c,
			   struct device_node *node, void *data)
{
	const struct camera_chip_id *id = of_match_node(camera_of_match, node)->data;
	struct camera_power power = { };
	u32 addr;
	u16 val;
	int ret;

	ret = of_property_read_u32(node, "reg", &addr);
	if (ret)
		return ret;

	ret = camera_power_get(dev, node, &power);
	if (ret)
		return dev_err_probe(dev, ret, "Couldn't get the resources of %pOF\n",
				     node);

	ret = camera_power_on(&power);
	if (ret) {
		dev_err(dev, "Couldn't power %pOF: %d\n", node, ret);
		goto out_put;
	}

	/* No answer or another ID only means that this isn't the one */
	ret = camera_read_id(i2c, addr, id->reg, &val);
	if (ret) {
		dev_dbg(dev, "%pOF doesn't answer: %d\n", node, ret);
		ret = -ENODEV;
	} else if (val != id->val) {
		dev_dbg(dev, "%pOF has the ID %#06x instead of %#06x\n", node,
			val, id->val);
		ret = -ENODEV;
	}

	camera_power_off(&power);
out_put:
	camera_power_put(&power);

	return ret;
}

static const struct i2c_of_probe_ops camera_ops = {
	.identify = camera_identify,
};

/* The lens can't be identified on its own, it follows from the sensor */
static int camera_lens_identify(struct device *dev, struct i2c_adapter *i2c,
				struct device_node *node, void *data)
{
	return 0;
}

static const struct i2c_of_probe_ops camera_lens_ops = {
	.identify = camera_lens_identify,
};

static int camera_enable_lens(struct device *dev, const struct device_node *sensor)
{
	struct device_node *lens __free(device_node) =
		of_parse_phandle(sensor, "lens-focus", 0);

	if (!lens || !camera_needs_probe(lens))
		return 0;

	return i2c_of_probe_candidates(dev, &lens, 1, &camera_lens_ops, NULL);
}

static struct device_node *camera_get_remote_port(const struct device_node *node)
{
	struct device_node *ep __free(device_node) =
		of_graph_get_endpoint_by_regs(node, -1, -1);

	return ep ? of_graph_get_remote_port(ep) : NULL;
}

/* Collect the sensors that can be in the place of @node, including itself */
static unsigned int camera_get_group(struct device *dev, const struct device_node *node,
				     struct device_node **group)
{
	struct device_node *other;
	unsigned int num = 0;

	struct device_node *port __free(device_node) = camera_get_remote_port(node);
	if (!port) {
		dev_warn(dev, "%pOF isn't connected to a receiver\n", node);
		return 0;
	}

	for_each_matching_node(other, camera_of_match) {
		if (other->parent != node->parent)
			continue;

		if (!of_device_is_available(other) && !camera_needs_probe(other))
			continue;

		struct device_node *other_port __free(device_node) =
			camera_get_remote_port(other);
		if (other_port != port)
			continue;

		if (num == CAMERA_MAX_CANDIDATES) {
			dev_warn(dev, "Too many sensors for %pOF\n", port);
			of_node_put(other);
			break;
		}

		group[num++] = of_node_get(other);
	}

	return num;
}

static int camera_probe_group(struct device *dev, struct device_node *node)
{
	struct device_node *group[CAMERA_MAX_CANDIDATES];
	unsigned int num, i;
	int ret = 0;

	num = camera_get_group(dev, node, group);

	/* All of them are handled when it is the turn of the first one */
	if (!num || group[0] != node)
		goto out_put;

	ret = i2c_of_probe_candidates(dev, group, num, &camera_ops, NULL);
	if (ret == -ENODEV)
		dev_warn(dev, "Found neither %pOF nor an alternative to it\n", node);
	if (ret)
		goto out_put;

	for (i = 0; i < num; i++) {
		if (!of_device_is_available(group[i]))
			continue;

		ret = camera_enable_lens(dev, group[i]);
		if (ret)
			dev_err_probe(dev, ret, "Couldn't enable the lens of %pOF\n",
				      group[i]);
		break;
	}

out_put:
	while (num)
		of_node_put(group[--num]);

	return ret;
}

static int camera_of_prober_probe(struct platform_device *pdev)
{
	struct device_node *node;
	bool defer = false;

	for_each_matching_node(node, camera_of_match) {
		if (!of_device_is_available(node) && !camera_needs_probe(node))
			continue;

		/* A camera with a problem must not keep the others from working */
		if (camera_probe_group(&pdev->dev, node) == -EPROBE_DEFER)
			defer = true;
	}

	return defer ? -EPROBE_DEFER : 0;
}

static struct platform_driver camera_of_prober_driver = {
	.probe = camera_of_prober_probe,
	.driver = {
		.name = DRV_NAME,
		/* It takes a while and nothing else depends on it */
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
	},
};

static struct platform_device *camera_of_prober_pdev;

static int __init camera_of_prober_init(void)
{
	struct device_node *node;
	int ret;

	for_each_matching_node(node, camera_of_match)
		if (camera_needs_probe(node))
			break;
	if (!node)
		return -ENODEV;
	of_node_put(node);

	ret = platform_driver_register(&camera_of_prober_driver);
	if (ret)
		return ret;

	camera_of_prober_pdev =
		platform_device_register_simple(DRV_NAME, PLATFORM_DEVID_NONE,
						NULL, 0);
	if (IS_ERR(camera_of_prober_pdev)) {
		platform_driver_unregister(&camera_of_prober_driver);
		return PTR_ERR(camera_of_prober_pdev);
	}

	return 0;
}
module_init(camera_of_prober_init);

static void __exit camera_of_prober_exit(void)
{
	platform_device_unregister(camera_of_prober_pdev);
	platform_driver_unregister(&camera_of_prober_driver);
}
module_exit(camera_of_prober_exit);

MODULE_AUTHOR("Santhosh <santhosh.user.why.red@gmail.com>");
MODULE_DESCRIPTION("Prober for camera modules with different sensors");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("I2C_OF_PROBER");
