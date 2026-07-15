// SPDX-License-Identifier: GPL-2.0
/* FPC1245 TEE resource driver for the Vivo PD1619. */

#include <linux/gpio.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_gpio.h>
#include <linux/regulator/consumer.h>
#include <linux/spi/spi.h>
#include <linux/wakelock.h>

#define FPC1245_KEY_WAKEUP	254
#define FPC1245_KEY_TOUCH	253

struct fpc1245_data {
	struct spi_device *spi;
	struct input_dev *input;
	struct regulator *vcc;
	struct wake_lock wake_lock;
	struct mutex lock;
	int irq_gpio;
	int irq;
	bool regulator_enabled;
	bool wakeup_enabled;
};

static int fpc1245_set_regulator(struct fpc1245_data *fpc, bool enable)
{
	int ret = 0;

	mutex_lock(&fpc->lock);
	if (enable && !fpc->regulator_enabled) {
		ret = regulator_enable(fpc->vcc);
		if (!ret)
			fpc->regulator_enabled = true;
	} else if (!enable && fpc->regulator_enabled) {
		ret = regulator_disable(fpc->vcc);
		if (!ret)
			fpc->regulator_enabled = false;
	}
	mutex_unlock(&fpc->lock);
	return ret;
}

static irqreturn_t fpc1245_irq_handler(int irq, void *handle)
{
	struct fpc1245_data *fpc = handle;

	sysfs_notify(&fpc->spi->dev.kobj, NULL, "irq");
	if (fpc->wakeup_enabled)
		wake_lock_timeout(&fpc->wake_lock, msecs_to_jiffies(1000));
	return IRQ_HANDLED;
}

static ssize_t irq_show(struct device *dev, struct device_attribute *attr,
		char *buf)
{
	struct fpc1245_data *fpc = dev_get_drvdata(dev);

	return scnprintf(buf, PAGE_SIZE, "%d\n", gpio_get_value(fpc->irq_gpio));
}

static ssize_t irq_store(struct device *dev, struct device_attribute *attr,
		const char *buf, size_t count)
{
	return count;
}
static DEVICE_ATTR(irq, 0660, irq_show, irq_store);

static ssize_t wakeup_enable_store(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	struct fpc1245_data *fpc = dev_get_drvdata(dev);

	if (sysfs_streq(buf, "enable") || sysfs_streq(buf, "1"))
		fpc->wakeup_enabled = true;
	else if (sysfs_streq(buf, "disable") || sysfs_streq(buf, "0"))
		fpc->wakeup_enabled = false;
	else
		return -EINVAL;
	return count;
}
static DEVICE_ATTR(wakeup_enable, 0220, NULL, wakeup_enable_store);

static ssize_t do_wakeup_store(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	struct fpc1245_data *fpc = dev_get_drvdata(dev);

	if (!sysfs_streq(buf, "1"))
		return -EINVAL;
	input_report_key(fpc->input, FPC1245_KEY_WAKEUP, 1);
	input_sync(fpc->input);
	input_report_key(fpc->input, FPC1245_KEY_WAKEUP, 0);
	input_sync(fpc->input);
	return count;
}
static DEVICE_ATTR(do_wakeup, 0220, NULL, do_wakeup_store);

static ssize_t keep_awake_store(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	struct fpc1245_data *fpc = dev_get_drvdata(dev);

	if (sysfs_streq(buf, "enable") || sysfs_streq(buf, "1"))
		wake_lock(&fpc->wake_lock);
	else if (sysfs_streq(buf, "disable") || sysfs_streq(buf, "0"))
		wake_unlock(&fpc->wake_lock);
	else
		return -EINVAL;
	return count;
}
static DEVICE_ATTR(keep_awake, 0220, NULL, keep_awake_store);

static ssize_t hw_reset_store(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	if (!sysfs_streq(buf, "reset"))
		return -EINVAL;
	return count;
}
static DEVICE_ATTR(hw_reset, 0220, NULL, hw_reset_store);

static ssize_t regulator_enable_store(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	struct fpc1245_data *fpc = dev_get_drvdata(dev);
	bool enable;
	int ret;

	if (sysfs_streq(buf, "enable") || sysfs_streq(buf, "1"))
		enable = true;
	else if (sysfs_streq(buf, "disable") || sysfs_streq(buf, "0"))
		enable = false;
	else
		return -EINVAL;
	ret = fpc1245_set_regulator(fpc, enable);
	return ret ? ret : count;
}
static DEVICE_ATTR(regulator_enable, 0220, NULL, regulator_enable_store);

static ssize_t finger_touch_key_store(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	struct fpc1245_data *fpc = dev_get_drvdata(dev);
	int value;

	if (sysfs_streq(buf, "down"))
		value = 1;
	else if (sysfs_streq(buf, "up"))
		value = 0;
	else
		return -EINVAL;
	input_report_key(fpc->input, FPC1245_KEY_TOUCH, value);
	input_sync(fpc->input);
	return count;
}
static DEVICE_ATTR(finger_touch_key, 0220, NULL, finger_touch_key_store);

static struct attribute *fpc1245_attrs[] = {
	&dev_attr_irq.attr,
	&dev_attr_wakeup_enable.attr,
	&dev_attr_do_wakeup.attr,
	&dev_attr_keep_awake.attr,
	&dev_attr_hw_reset.attr,
	&dev_attr_regulator_enable.attr,
	&dev_attr_finger_touch_key.attr,
	NULL,
};

static const struct attribute_group fpc1245_attr_group = {
	.attrs = fpc1245_attrs,
};

static int fpc1245_probe(struct spi_device *spi)
{
	struct fpc1245_data *fpc;
	const char *input_name = "fpc1245";
	int ret;

	fpc = devm_kzalloc(&spi->dev, sizeof(*fpc), GFP_KERNEL);
	if (!fpc)
		return -ENOMEM;
	fpc->spi = spi;
	mutex_init(&fpc->lock);
	spi_set_drvdata(spi, fpc);

	fpc->irq_gpio = of_get_named_gpio(spi->dev.of_node, "fpc,gpio_irq", 0);
	if (fpc->irq_gpio < 0)
		return fpc->irq_gpio;
	ret = devm_gpio_request_one(&spi->dev, fpc->irq_gpio, GPIOF_IN,
			"fpc1245_irq");
	if (ret)
		return ret;

	fpc->vcc = devm_regulator_get(&spi->dev, "vcc_spi");
	if (IS_ERR(fpc->vcc))
		return PTR_ERR(fpc->vcc);
	ret = fpc1245_set_regulator(fpc, true);
	if (ret)
		return ret;

	fpc->input = devm_input_allocate_device(&spi->dev);
	if (!fpc->input) {
		ret = -ENOMEM;
		goto err_disable_vcc;
	}
	of_property_read_string(spi->dev.of_node, "input-device-name", &input_name);
	fpc->input->name = input_name;
	fpc->input->id.bustype = BUS_SPI;
	fpc->input->dev.parent = &spi->dev;
	input_set_capability(fpc->input, EV_MSC, MSC_SCAN);
	input_set_capability(fpc->input, EV_MSC, MSC_RAW);
	input_set_capability(fpc->input, EV_KEY, FPC1245_KEY_WAKEUP);
	input_set_capability(fpc->input, EV_KEY, FPC1245_KEY_TOUCH);
	input_set_capability(fpc->input, EV_KEY, KEY_HOMEPAGE);
	ret = input_register_device(fpc->input);
	if (ret)
		goto err_disable_vcc;

	wake_lock_init(&fpc->wake_lock, WAKE_LOCK_SUSPEND, "fpc1245_ttw");
	fpc->wakeup_enabled = of_property_read_bool(spi->dev.of_node,
			"fpc,enable-wakeup");
	fpc->irq = gpio_to_irq(fpc->irq_gpio);
	if (fpc->irq < 0) {
		ret = fpc->irq;
		goto err_destroy_wake_lock;
	}
	ret = devm_request_threaded_irq(&spi->dev, fpc->irq, NULL,
			fpc1245_irq_handler, IRQF_TRIGGER_RISING | IRQF_ONESHOT,
			dev_name(&spi->dev), fpc);
	if (ret)
		goto err_destroy_wake_lock;
	if (fpc->wakeup_enabled)
		enable_irq_wake(fpc->irq);

	ret = sysfs_create_group(&spi->dev.kobj, &fpc1245_attr_group);
	if (ret)
		goto err_disable_irq_wake;

	dev_info(&spi->dev, "FPC1245 TEE bridge registered\n");
	return 0;

err_disable_irq_wake:
	if (fpc->wakeup_enabled)
		disable_irq_wake(fpc->irq);
err_destroy_wake_lock:
	wake_lock_destroy(&fpc->wake_lock);
err_disable_vcc:
	fpc1245_set_regulator(fpc, false);
	return ret;
}

static int fpc1245_remove(struct spi_device *spi)
{
	struct fpc1245_data *fpc = spi_get_drvdata(spi);

	sysfs_remove_group(&spi->dev.kobj, &fpc1245_attr_group);
	if (fpc->wakeup_enabled)
		disable_irq_wake(fpc->irq);
	wake_lock_destroy(&fpc->wake_lock);
	fpc1245_set_regulator(fpc, false);
	return 0;
}

static const struct of_device_id fpc1245_of_match[] = {
	{ .compatible = "fpc,fpc1245" },
	{ }
};
MODULE_DEVICE_TABLE(of, fpc1245_of_match);

static struct spi_driver fpc1245_driver = {
	.driver = {
		.name = "fpc1245",
		.owner = THIS_MODULE,
		.of_match_table = fpc1245_of_match,
	},
	.probe = fpc1245_probe,
	.remove = fpc1245_remove,
};

static int __init fpc1245_init(void)
{
	return spi_register_driver(&fpc1245_driver);
}
late_initcall(fpc1245_init);

static void __exit fpc1245_exit(void)
{
	spi_unregister_driver(&fpc1245_driver);
}
module_exit(fpc1245_exit);

MODULE_DESCRIPTION("FPC1245 TEE resource driver for Vivo PD1619");
MODULE_LICENSE("GPL v2");
