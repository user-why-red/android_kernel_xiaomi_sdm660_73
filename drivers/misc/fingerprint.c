// SPDX-License-Identifier: GPL-2.0-only
/*
 * Fingerprint sensors that are read by the secure world
 *
 * Copyright (c) 2026, Santhosh <santhosh.user.why.red@gmail.com>
 *
 * The SPI bus of such a sensor is out of reach for Linux. Images are taken and
 * compared by a trusted application, and user space asks for that through the
 * TEE. What is left for the kernel are the supplies, the reset line and the
 * interrupt, and those don't depend on who made the sensor.
 */

#include <linux/atomic.h>
#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/gpio/consumer.h>
#include <linux/idr.h>
#include <linux/interrupt.h>
#include <linux/kref.h>
#include <linux/miscdevice.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeirq.h>
#include <linux/pm_wakeup.h>
#include <linux/poll.h>
#include <linux/property.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/wait.h>

#include <uapi/linux/fingerprint.h>

/*
 * The kernel can't ask the sensor what it is, so these are the longest times
 * found in the vendor drivers of FPC and Goodix.
 */
#define FINGERPRINT_POWER_ON_US		11000
#define FINGERPRINT_RESET_US		5000
#define FINGERPRINT_READY_US		5000

/* Time for user space to pick up an interrupt before the system may sleep */
#define FINGERPRINT_WAKE_MS		1000

struct fingerprint {
	struct kref kref;
	struct miscdevice misc;
	struct device *dev;
	int id;

	struct regulator_bulk_data supplies[2];
	struct gpio_desc *reset;
	struct gpio_desc *irq_gpio;
	int irq;

	/* Protects the hardware, open and gone */
	struct mutex lock;
	bool open;
	bool gone;

	atomic_t events;
	wait_queue_head_t wait;
};

static DEFINE_IDA(fingerprint_ida);

static void fingerprint_free(struct kref *kref)
{
	struct fingerprint *fp = container_of(kref, struct fingerprint, kref);

	ida_free(&fingerprint_ida, fp->id);
	mutex_destroy(&fp->lock);
	kfree(fp->misc.name);
	kfree(fp);
}

static void fingerprint_put(void *data)
{
	struct fingerprint *fp = data;

	kref_put(&fp->kref, fingerprint_free);
}

static irqreturn_t fingerprint_irq(int irq, void *data)
{
	struct fingerprint *fp = data;

	atomic_inc(&fp->events);
	pm_wakeup_event(fp->dev, FINGERPRINT_WAKE_MS);
	wake_up_interruptible(&fp->wait);

	return IRQ_HANDLED;
}

static void fingerprint_reset(struct fingerprint *fp)
{
	gpiod_set_value_cansleep(fp->reset, 1);
	fsleep(FINGERPRINT_RESET_US);

	/* A sensor may report that it is ready, so forget the old ones before */
	atomic_set(&fp->events, 0);
	gpiod_set_value_cansleep(fp->reset, 0);
	fsleep(FINGERPRINT_READY_US);
}

static int fingerprint_power_on(struct fingerprint *fp)
{
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(fp->supplies), fp->supplies);
	if (ret)
		return ret;

	fsleep(FINGERPRINT_POWER_ON_US);
	enable_irq(fp->irq);
	fingerprint_reset(fp);

	return 0;
}

static void fingerprint_power_off(struct fingerprint *fp)
{
	disable_irq(fp->irq);
	gpiod_set_value_cansleep(fp->reset, 1);
	regulator_bulk_disable(ARRAY_SIZE(fp->supplies), fp->supplies);
}

static int fingerprint_open(struct inode *inode, struct file *file)
{
	struct fingerprint *fp = container_of(file->private_data,
					      struct fingerprint, misc);
	int ret;

	guard(mutex)(&fp->lock);

	/* There is one sensor, and one trusted application that talks to it */
	if (fp->open)
		return -EBUSY;

	ret = fingerprint_power_on(fp);
	if (ret)
		return ret;

	fp->open = true;
	kref_get(&fp->kref);
	file->private_data = fp;

	return stream_open(inode, file);
}

static int fingerprint_release(struct inode *inode, struct file *file)
{
	struct fingerprint *fp = file->private_data;

	scoped_guard(mutex, &fp->lock) {
		if (!fp->gone)
			fingerprint_power_off(fp);
		fp->open = false;
	}
	fingerprint_put(fp);

	return 0;
}

static ssize_t fingerprint_read(struct file *file, char __user *buf,
				size_t count, loff_t *ppos)
{
	struct fingerprint *fp = file->private_data;
	u32 events;
	int ret;

	if (count < sizeof(events))
		return -EINVAL;

	for (;;) {
		if (READ_ONCE(fp->gone))
			return -ENODEV;

		events = atomic_xchg(&fp->events, 0);
		if (events)
			break;

		if (file->f_flags & O_NONBLOCK)
			return -EAGAIN;

		ret = wait_event_interruptible(fp->wait,
					       atomic_read(&fp->events) ||
					       READ_ONCE(fp->gone));
		if (ret)
			return ret;
	}

	if (copy_to_user(buf, &events, sizeof(events))) {
		/* Nobody has seen them, so they are still to be read */
		atomic_add(events, &fp->events);
		return -EFAULT;
	}

	return sizeof(events);
}

static __poll_t fingerprint_poll(struct file *file, poll_table *wait)
{
	struct fingerprint *fp = file->private_data;

	poll_wait(file, &fp->wait, wait);

	if (READ_ONCE(fp->gone))
		return EPOLLERR | EPOLLHUP;

	return atomic_read(&fp->events) ? EPOLLIN | EPOLLRDNORM : 0;
}

static long fingerprint_ioctl(struct file *file, unsigned int cmd,
			      unsigned long arg)
{
	struct fingerprint *fp = file->private_data;
	int value;

	guard(mutex)(&fp->lock);

	if (fp->gone)
		return -ENODEV;

	switch (cmd) {
	case FINGERPRINT_IOC_RESET:
		fingerprint_reset(fp);
		return 0;
	case FINGERPRINT_IOC_GET_IRQ:
		value = gpiod_get_value_cansleep(fp->irq_gpio);
		if (value < 0)
			return value;
		return put_user(value, (__u32 __user *)arg);
	default:
		return -ENOTTY;
	}
}

static const struct file_operations fingerprint_fops = {
	.owner = THIS_MODULE,
	.open = fingerprint_open,
	.release = fingerprint_release,
	.read = fingerprint_read,
	.poll = fingerprint_poll,
	.unlocked_ioctl = fingerprint_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

static struct fingerprint *fingerprint_alloc(struct device *dev)
{
	struct fingerprint *fp;

	fp = kzalloc_obj(*fp);
	if (!fp)
		return NULL;

	fp->id = ida_alloc(&fingerprint_ida, GFP_KERNEL);
	if (fp->id < 0)
		goto err_free;

	fp->misc.name = kasprintf(GFP_KERNEL, "fingerprint%d", fp->id);
	if (!fp->misc.name)
		goto err_ida;

	fp->misc.minor = MISC_DYNAMIC_MINOR;
	fp->misc.fops = &fingerprint_fops;
	fp->misc.parent = dev;
	fp->dev = dev;
	kref_init(&fp->kref);
	mutex_init(&fp->lock);
	init_waitqueue_head(&fp->wait);

	return fp;

err_ida:
	ida_free(&fingerprint_ida, fp->id);
err_free:
	kfree(fp);
	return NULL;
}

static int fingerprint_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct fingerprint *fp;
	int ret;

	fp = fingerprint_alloc(dev);
	if (!fp)
		return -ENOMEM;

	/* An open file can outlive the device. Goes last, after the interrupt */
	ret = devm_add_action_or_reset(dev, fingerprint_put, fp);
	if (ret)
		return ret;

	platform_set_drvdata(pdev, fp);

	fp->supplies[0].supply = "vdd";
	fp->supplies[1].supply = "vddio";
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(fp->supplies),
				      fp->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get the supplies\n");

	fp->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(fp->reset))
		return dev_err_probe(dev, PTR_ERR(fp->reset),
				     "failed to get the reset GPIO\n");

	fp->irq_gpio = devm_gpiod_get(dev, "irq", GPIOD_IN);
	if (IS_ERR(fp->irq_gpio))
		return dev_err_probe(dev, PTR_ERR(fp->irq_gpio),
				     "failed to get the interrupt GPIO\n");

	fp->irq = gpiod_to_irq(fp->irq_gpio);
	if (fp->irq < 0)
		return dev_err_probe(dev, fp->irq, "no interrupt for the GPIO\n");

	/*
	 * The line stays active until the trusted application has asked the
	 * sensor for the reason, which can take a while.
	 */
	ret = devm_request_irq(dev, fp->irq, fingerprint_irq, IRQF_NO_AUTOEN |
			       (gpiod_is_active_low(fp->irq_gpio) ?
				IRQF_TRIGGER_FALLING : IRQF_TRIGGER_RISING),
			       dev_name(dev), fp);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request the interrupt\n");

	if (device_property_read_bool(dev, "wakeup-source")) {
		ret = devm_device_init_wakeup(dev);
		if (ret)
			return ret;

		ret = devm_pm_set_wake_irq(dev, fp->irq);
		if (ret)
			return dev_err_probe(dev, ret, "failed to set the wake IRQ\n");
	}

	ret = misc_register(&fp->misc);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register the device\n");

	return 0;
}

static void fingerprint_remove(struct platform_device *pdev)
{
	struct fingerprint *fp = platform_get_drvdata(pdev);

	/* No new open after this, files that are open get an error from now on */
	misc_deregister(&fp->misc);

	scoped_guard(mutex, &fp->lock) {
		if (fp->open)
			fingerprint_power_off(fp);
		WRITE_ONCE(fp->gone, true);
	}
	wake_up_interruptible(&fp->wait);
}

static const struct of_device_id fingerprint_of_match[] = {
	{ .compatible = "fingerprint-connector" },
	{ }
};
MODULE_DEVICE_TABLE(of, fingerprint_of_match);

static struct platform_driver fingerprint_driver = {
	.probe = fingerprint_probe,
	.remove = fingerprint_remove,
	.driver = {
		.name = "fingerprint",
		.of_match_table = fingerprint_of_match,
	},
};
module_platform_driver(fingerprint_driver);

MODULE_AUTHOR("Santhosh <santhosh.user.why.red@gmail.com>");
MODULE_DESCRIPTION("Fingerprint sensors that are read by the secure world");
MODULE_LICENSE("GPL");
