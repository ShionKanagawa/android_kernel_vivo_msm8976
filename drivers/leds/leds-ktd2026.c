// SPDX-License-Identifier: GPL-2.0
/* KTD2026 LED controller used by the Vivo PD1619. */

#include <linux/i2c.h>
#include <linux/leds.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/slab.h>

#define KTD2026_MAX_LEDS	3

#define KTD2026_REG_ENABLE	0x00
#define KTD2026_REG_PERIOD	0x01
#define KTD2026_REG_PWM1		0x02
#define KTD2026_REG_CHANNELS	0x04
#define KTD2026_REG_CURRENT_BASE	0x05

#define KTD2026_ENABLE_NORMAL	0x07
#define KTD2026_ENABLE_RESET	0x08

struct ktd2026_chip;

struct ktd2026_led {
	struct led_classdev cdev;
	struct ktd2026_chip *chip;
	u32 id;
	u32 channel;
	u32 period;
	u32 led_current;
	bool blinking;
};

struct ktd2026_chip {
	struct i2c_client *client;
	struct mutex lock;
	struct ktd2026_led leds[KTD2026_MAX_LEDS];
	unsigned int num_leds;
	bool button_enabled;
};

static int ktd2026_write_reg(struct ktd2026_chip *chip, u8 reg, u8 value)
{
	u8 data[2] = { reg, value };
	int ret;

	ret = i2c_master_send(chip->client, data, sizeof(data));
	if (ret == sizeof(data))
		return 0;

	return ret < 0 ? ret : -EIO;
}

static int ktd2026_apply_locked(struct ktd2026_led *led,
		enum led_brightness value)
{
	struct ktd2026_chip *chip = led->chip;
	u8 channel_mask;
	int ret;

	ret = ktd2026_write_reg(chip, KTD2026_REG_CHANNELS, 0);
	if (ret)
		return ret;

	ktd2026_write_reg(chip, KTD2026_REG_PERIOD, led->period);
	ktd2026_write_reg(chip, KTD2026_REG_PWM1, value);

	if (led->id == 1) {
		chip->button_enabled = value != LED_OFF;
		ktd2026_write_reg(chip, KTD2026_REG_CURRENT_BASE + led->id,
				value == LED_OFF ? 0 : led->led_current);
		if (value != LED_OFF)
			ktd2026_write_reg(chip, KTD2026_REG_PWM1, 0xff);
	} else {
		ktd2026_write_reg(chip, KTD2026_REG_CURRENT_BASE + led->id,
				value == LED_OFF ? 0 : led->led_current);
	}

	channel_mask = (led->channel + 1) << ((led->id - 1) * 2);
	if (chip->button_enabled)
		channel_mask |= BIT(0);

	return ktd2026_write_reg(chip, KTD2026_REG_CHANNELS, channel_mask);
}

static void ktd2026_brightness_set(struct led_classdev *cdev,
		enum led_brightness value)
{
	struct ktd2026_led *led = container_of(cdev, struct ktd2026_led, cdev);
	int ret;

	mutex_lock(&led->chip->lock);
	ret = ktd2026_apply_locked(led, value);
	mutex_unlock(&led->chip->lock);

	if (ret)
		dev_err_ratelimited(&led->chip->client->dev,
				"failed to set %s brightness: %d\n",
				cdev->name, ret);
}

static ssize_t ktd2026_blink_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct led_classdev *cdev = dev_get_drvdata(dev);
	struct ktd2026_led *led = container_of(cdev, struct ktd2026_led, cdev);

	return scnprintf(buf, PAGE_SIZE, "%u\n", led->blinking);
}

static ssize_t ktd2026_blink_store(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	struct led_classdev *cdev = dev_get_drvdata(dev);
	struct ktd2026_led *led = container_of(cdev, struct ktd2026_led, cdev);
	unsigned long blinking;
	u32 period;
	int ret;

	ret = kstrtoul(buf, 10, &blinking);
	if (ret)
		return ret;

	mutex_lock(&led->chip->lock);
	led->blinking = blinking != 0;
	period = led->period;
	led->period = 0x0f;
	ret = ktd2026_apply_locked(led, led->blinking ? 0x17 : LED_OFF);
	led->period = period;
	mutex_unlock(&led->chip->lock);

	return ret ? ret : count;
}

static DEVICE_ATTR(blink, 0664, ktd2026_blink_show, ktd2026_blink_store);

static int ktd2026_parse_led(struct device *dev, struct device_node *np,
		struct ktd2026_led *led)
{
	int ret;

	ret = of_property_read_string(np, "ktd2026,color", &led->cdev.name);
	if (ret)
		return ret;

	ret = of_property_read_u32(np, "ktd2026,id", &led->id);
	if (ret || led->id < 1 || led->id > KTD2026_MAX_LEDS)
		return -EINVAL;

	if (of_property_read_u32(np, "ktd2026,channel", &led->channel))
		led->channel = 1;
	if (of_property_read_u32(np, "ktd2026,current", &led->led_current))
		led->led_current = 6;
	if (of_property_read_u32(np, "ktd2026,pwm_period", &led->period))
		led->period = 0;

	led->cdev.max_brightness = 255;
	led->cdev.brightness_set = ktd2026_brightness_set;
	return 0;
}

static int ktd2026_probe(struct i2c_client *client,
		const struct i2c_device_id *id)
{
	struct device_node *child;
	struct ktd2026_chip *chip;
	unsigned int registered = 0;
	int ret;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C))
		return -EIO;

	chip = devm_kzalloc(&client->dev, sizeof(*chip), GFP_KERNEL);
	if (!chip)
		return -ENOMEM;

	chip->client = client;
	mutex_init(&chip->lock);
	i2c_set_clientdata(client, chip);

	for_each_available_child_of_node(client->dev.of_node, child) {
		struct ktd2026_led *led;

		if (chip->num_leds == KTD2026_MAX_LEDS)
			break;

		led = &chip->leds[chip->num_leds];
		led->chip = chip;
		ret = ktd2026_parse_led(&client->dev, child, led);
		if (ret)
			goto err_unregister;

		ret = led_classdev_register(&client->dev, &led->cdev);
		if (ret)
			goto err_unregister;
		registered++;

		ret = device_create_file(led->cdev.dev, &dev_attr_blink);
		if (ret)
			goto err_unregister;

		chip->num_leds++;
	}

	if (!chip->num_leds) {
		ret = -ENODEV;
		goto err_unregister;
	}

	ret = ktd2026_write_reg(chip, KTD2026_REG_ENABLE,
			KTD2026_ENABLE_NORMAL);
	if (ret)
		dev_warn(&client->dev, "initial enable failed: %d\n", ret);

	dev_info(&client->dev, "registered %u LEDs\n", chip->num_leds);
	return 0;

err_unregister:
	while (registered--) {
		struct ktd2026_led *led = &chip->leds[registered];

		device_remove_file(led->cdev.dev, &dev_attr_blink);
		led_classdev_unregister(&led->cdev);
	}
	return ret;
}

static int ktd2026_remove(struct i2c_client *client)
{
	struct ktd2026_chip *chip = i2c_get_clientdata(client);
	unsigned int i;

	ktd2026_write_reg(chip, KTD2026_REG_ENABLE, KTD2026_ENABLE_RESET);
	for (i = 0; i < chip->num_leds; i++) {
		device_remove_file(chip->leds[i].cdev.dev, &dev_attr_blink);
		led_classdev_unregister(&chip->leds[i].cdev);
	}
	return 0;
}

static void ktd2026_shutdown(struct i2c_client *client)
{
	struct ktd2026_chip *chip = i2c_get_clientdata(client);

	ktd2026_write_reg(chip, KTD2026_REG_ENABLE, KTD2026_ENABLE_RESET);
}

static const struct of_device_id ktd2026_of_match[] = {
	{ .compatible = "ktd2026,ktd2026_i2c" },
	{ }
};
MODULE_DEVICE_TABLE(of, ktd2026_of_match);

static const struct i2c_device_id ktd2026_id[] = {
	{ "ktd2026_i2c", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, ktd2026_id);

static struct i2c_driver ktd2026_driver = {
	.driver = {
		.name = "ktd2026_i2c",
		.owner = THIS_MODULE,
		.of_match_table = ktd2026_of_match,
	},
	.probe = ktd2026_probe,
	.remove = ktd2026_remove,
	.shutdown = ktd2026_shutdown,
	.id_table = ktd2026_id,
};
module_i2c_driver(ktd2026_driver);

MODULE_DESCRIPTION("KTD2026 LED driver for Vivo PD1619");
MODULE_LICENSE("GPL v2");
