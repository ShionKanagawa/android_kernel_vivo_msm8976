// SPDX-License-Identifier: GPL-2.0
/* Vivo PD1619 ESS ES9018 external headphone DAC. */

#include <linux/delay.h>
#include <linux/gpio.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of_gpio.h>
#include <linux/regulator/consumer.h>
#include <linux/string.h>

#include "vivo-pd1619-hifi.h"

#define ES9018_ID_REG		0x40
#define ES9018_ID_MASK		0x1c
#define ES9018_ID_VALUE		0x10

struct es9018_reg_value {
	u8 reg;
	u8 value;
};

static const struct es9018_reg_value pd1619_es9018_init[] = {
	{ 0x00, 0x00 }, { 0x01, 0x8c }, { 0x02, 0x18 }, { 0x03, 0x10 },
	{ 0x04, 0x00 }, { 0x05, 0x68 }, { 0x06, 0x4a }, { 0x07, 0x80 },
	{ 0x08, 0x1f }, { 0x09, 0x22 }, { 0x0a, 0x05 }, { 0x0b, 0x02 },
	{ 0x0d, 0x00 }, { 0x0e, 0x8a }, { 0x14, 0x7f }, { 0x16, 0x00 },
	{ 0x17, 0xfe }, { 0x18, 0x00 }, { 0x19, 0xed },
};

static const u8 pd1619_es9018_dump_regs[] = {
	0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07,
	0x08, 0x09, 0x0a, 0x0b, 0x0c, 0x0d, 0x0e, 0x0f,
	0x10, 0x14, 0x16, 0x17, 0x18, 0x19, 0x40, 0x41,
};

static struct pd1619_es9018 *pd1619_es9018_dac;

struct pd1619_es9018 {
	struct i2c_client *client;
	struct regulator *v1v8;
	struct regulator *v3v3;
	struct mutex lock;
	int reset_gpio;
	u8 chip_id;
	bool powered;
	bool enabled;
};

static int pd1619_es9018_read(struct pd1619_es9018 *dac, u8 reg)
{
	int ret;

	ret = i2c_smbus_read_byte_data(dac->client, reg);
	if (ret < 0)
		dev_err(&dac->client->dev, "failed to read reg 0x%02x: %d\n",
			reg, ret);
	return ret;
}

static int pd1619_es9018_write(struct pd1619_es9018 *dac, u8 reg, u8 value)
{
	int ret;

	ret = i2c_smbus_write_byte_data(dac->client, reg, value);
	if (ret < 0)
		dev_err(&dac->client->dev,
			"failed to write reg 0x%02x = 0x%02x: %d\n",
			reg, value, ret);
	return ret;
}

static int pd1619_es9018_power(struct pd1619_es9018 *dac, bool enable)
{
	int ret;

	if (enable) {
		if (dac->powered)
			return 0;

		ret = regulator_enable(dac->v1v8);
		if (ret)
			return ret;
		ret = regulator_enable(dac->v3v3);
		if (ret) {
			regulator_disable(dac->v1v8);
			return ret;
		}
		msleep(10);
		dac->powered = true;
		return 0;
	}

	if (!dac->powered)
		return 0;

	gpio_set_value_cansleep(dac->reset_gpio, 0);
	regulator_disable(dac->v1v8);
	regulator_disable(dac->v3v3);
	dac->powered = false;
	return 0;
}

static void pd1619_es9018_reset(struct pd1619_es9018 *dac)
{
	gpio_set_value_cansleep(dac->reset_gpio, 0);
	msleep(40);
	gpio_set_value_cansleep(dac->reset_gpio, 1);
	msleep(10);
}

static int pd1619_es9018_program(struct pd1619_es9018 *dac)
{
	int i;
	int ret;

	for (i = 0; i < ARRAY_SIZE(pd1619_es9018_init); i++) {
		ret = pd1619_es9018_write(dac, pd1619_es9018_init[i].reg,
					  pd1619_es9018_init[i].value);
		if (ret)
			return ret;
	}

	/* The shipping PD1619 driver selects 32-bit I2S after the base table. */
	return pd1619_es9018_write(dac, 0x01, 0xc0);
}

static int pd1619_es9018_set_enabled(struct pd1619_es9018 *dac, bool enable)
{
	int value;
	int ret = 0;

	mutex_lock(&dac->lock);
	if (dac->enabled == enable)
		goto out;

	if (enable) {
		ret = pd1619_es9018_power(dac, true);
		if (ret)
			goto out;
		ret = pd1619_hifi_board_set_mclk(true);
		if (ret)
			goto err_power;
		pd1619_es9018_reset(dac);
		ret = pd1619_es9018_program(dac);
		if (ret)
			goto err_mclk;
		ret = pd1619_hifi_board_select_path(true);
		if (ret)
			goto err_mclk;
		dac->enabled = true;
		goto out;
	}

	/* Match the stock mute and soft shutdown sequence. */
	pd1619_es9018_write(dac, 0x06, 0x44);
	pd1619_es9018_write(dac, 0x04, 0x10);
	value = pd1619_es9018_read(dac, 0x07);
	if (value >= 0)
		pd1619_es9018_write(dac, 0x07, value | 0x03);
	msleep(50);
	pd1619_es9018_write(dac, 0x06, 0x42);
	msleep(15);
	pd1619_es9018_write(dac, 0x0e, 0x03);
	msleep(5);
	pd1619_hifi_board_select_path(false);
	pd1619_hifi_board_set_mclk(false);
	pd1619_es9018_power(dac, false);
	dac->enabled = false;
	goto out;

err_mclk:
	pd1619_hifi_board_select_path(false);
	pd1619_hifi_board_set_mclk(false);
err_power:
	pd1619_es9018_power(dac, false);
out:
	mutex_unlock(&dac->lock);
	return ret;
}

int pd1619_es9018_set_active(bool enable)
{
	struct pd1619_es9018 *dac = pd1619_es9018_dac;

	if (!dac)
		return -ENODEV;

	return pd1619_es9018_set_enabled(dac, enable);
}
EXPORT_SYMBOL_GPL(pd1619_es9018_set_active);

static ssize_t enabled_show(struct device *dev,
			    struct device_attribute *attr, char *buf)
{
	struct pd1619_es9018 *dac = dev_get_drvdata(dev);

	return scnprintf(buf, PAGE_SIZE, "%u\n", dac->enabled);
}

static ssize_t enabled_store(struct device *dev,
			     struct device_attribute *attr,
			     const char *buf, size_t count)
{
	struct pd1619_es9018 *dac = dev_get_drvdata(dev);
	bool enable;
	int ret;

	ret = strtobool(buf, &enable);
	if (ret)
		return ret;
	ret = pd1619_es9018_set_enabled(dac, enable);
	return ret ? ret : count;
}
static DEVICE_ATTR(enabled, 0644, enabled_show, enabled_store);

static ssize_t chip_id_show(struct device *dev,
			    struct device_attribute *attr, char *buf)
{
	struct pd1619_es9018 *dac = dev_get_drvdata(dev);

	return scnprintf(buf, PAGE_SIZE, "0x%02x\n", dac->chip_id);
}
static DEVICE_ATTR(chip_id, 0444, chip_id_show, NULL);

static ssize_t registers_show(struct device *dev,
			      struct device_attribute *attr, char *buf)
{
	struct pd1619_es9018 *dac = dev_get_drvdata(dev);
	int i;
	int len = 0;
	int value;

	mutex_lock(&dac->lock);
	if (!dac->powered) {
		len = scnprintf(buf, PAGE_SIZE, "powered off\n");
		goto out;
	}

	for (i = 0; i < ARRAY_SIZE(pd1619_es9018_dump_regs); i++) {
		value = pd1619_es9018_read(dac, pd1619_es9018_dump_regs[i]);
		if (value < 0)
			break;
		len += scnprintf(buf + len, PAGE_SIZE - len, "0x%02x: 0x%02x\n",
				 pd1619_es9018_dump_regs[i], value);
	}
out:
	mutex_unlock(&dac->lock);
	return len;
}
static DEVICE_ATTR(registers, 0444, registers_show, NULL);

static struct attribute *pd1619_es9018_attrs[] = {
	&dev_attr_enabled.attr,
	&dev_attr_chip_id.attr,
	&dev_attr_registers.attr,
	NULL,
};

static const struct attribute_group pd1619_es9018_attr_group = {
	.attrs = pd1619_es9018_attrs,
};

static int pd1619_es9018_probe(struct i2c_client *client,
			       const struct i2c_device_id *id)
{
	struct pd1619_es9018 *dac;
	int chip_id;
	int ret;
	int retry;

	if (!i2c_check_functionality(client->adapter,
				     I2C_FUNC_SMBUS_BYTE_DATA))
		return -EIO;

	dac = devm_kzalloc(&client->dev, sizeof(*dac), GFP_KERNEL);
	if (!dac)
		return -ENOMEM;

	dac->client = client;
	mutex_init(&dac->lock);
	dac->reset_gpio = of_get_named_gpio(client->dev.of_node,
					    "ext-dac-rst-gpio", 0);
	if (!gpio_is_valid(dac->reset_gpio))
		return dac->reset_gpio < 0 ? dac->reset_gpio : -EINVAL;

	ret = devm_gpio_request_one(&client->dev, dac->reset_gpio,
				    GPIOF_OUT_INIT_LOW, "es9018-reset");
	if (ret)
		return ret;

	dac->v1v8 = devm_regulator_get(&client->dev, "vivo,hifi-1v8");
	if (IS_ERR(dac->v1v8))
		return PTR_ERR(dac->v1v8);
	dac->v3v3 = devm_regulator_get(&client->dev, "vivo,hifi-3v3");
	if (IS_ERR(dac->v3v3))
		return PTR_ERR(dac->v3v3);

	i2c_set_clientdata(client, dac);
	ret = pd1619_es9018_power(dac, true);
	if (ret)
		return ret;
	ret = pd1619_hifi_board_set_mclk(true);
	if (ret)
		goto err_power;
	pd1619_es9018_reset(dac);

	chip_id = -EIO;
	for (retry = 0; retry < 6; retry++) {
		chip_id = pd1619_es9018_read(dac, ES9018_ID_REG);
		if (chip_id >= 0 &&
		    (chip_id & ES9018_ID_MASK) == ES9018_ID_VALUE)
			break;
		msleep(5);
	}
	if (chip_id < 0 || (chip_id & ES9018_ID_MASK) != ES9018_ID_VALUE) {
		ret = chip_id < 0 ? chip_id : -ENODEV;
		goto err_mclk;
	}
	dac->chip_id = chip_id;
	pd1619_es9018_write(dac, 0x0e, 0x6a);

	pd1619_hifi_board_set_mclk(false);
	pd1619_es9018_power(dac, false);
	ret = sysfs_create_group(&client->dev.kobj, &pd1619_es9018_attr_group);
	if (ret)
		return ret;
	pd1619_es9018_dac = dac;

	dev_info(&client->dev, "detected ES9018 revision 0x%02x\n",
		 dac->chip_id);
	return 0;

err_mclk:
	pd1619_hifi_board_set_mclk(false);
err_power:
	pd1619_es9018_power(dac, false);
	return ret;
}

static int pd1619_es9018_remove(struct i2c_client *client)
{
	struct pd1619_es9018 *dac = i2c_get_clientdata(client);

	sysfs_remove_group(&client->dev.kobj, &pd1619_es9018_attr_group);
	pd1619_es9018_set_enabled(dac, false);
	if (pd1619_es9018_dac == dac)
		pd1619_es9018_dac = NULL;
	return 0;
}

static const struct of_device_id pd1619_es9018_of_match[] = {
	{ .compatible = "ess,es9018-2m" },
	{ }
};
MODULE_DEVICE_TABLE(of, pd1619_es9018_of_match);

static const struct i2c_device_id pd1619_es9018_id[] = {
	{ "es9018", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, pd1619_es9018_id);

static struct i2c_driver pd1619_es9018_driver = {
	.probe = pd1619_es9018_probe,
	.remove = pd1619_es9018_remove,
	.id_table = pd1619_es9018_id,
	.driver = {
		.name = "vivo-pd1619-es9018",
		.owner = THIS_MODULE,
		.of_match_table = pd1619_es9018_of_match,
	},
};
module_i2c_driver(pd1619_es9018_driver);

MODULE_DESCRIPTION("Vivo PD1619 ESS ES9018 headphone DAC");
MODULE_LICENSE("GPL v2");
