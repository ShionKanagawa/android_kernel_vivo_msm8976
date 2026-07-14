/*
 * LM3697 backlight support for the Vivo PD1619.
 *
 * Register values and brightness behavior were recovered from the shipping
 * PD1619 kernel. The I2C/LED integration follows Vivo's GPL-2.0 X21 driver.
 */

#include <linux/i2c.h>
#include <linux/leds.h>
#include <linux/leds-lm3697.h>
#include <linux/module.h>
#include <linux/mutex.h>

#define LM3697_NAME                    "lm3697-backlight"
#define LM3697_MAX_BRIGHTNESS          2047

#define LM3697_OUTPUT_CFG              0x10
#define LM3697_RUNTIME_RAMP            0x13
#define LM3697_BRIGHTNESS_CFG          0x16
#define LM3697_CONTROL_A_CURRENT       0x17
#define LM3697_FEEDBACK_ENABLE         0x19
#define LM3697_BOOST_CONTROL           0x1a
#define LM3697_PWM_CFG                 0x1c
#define LM3697_BRIGHTNESS_LSB          0x20
#define LM3697_BRIGHTNESS_MSB          0x21
#define LM3697_BANK_ENABLE             0x24

struct lm3697_data {
	struct i2c_client *client;
	struct led_classdev led;
	struct mutex lock;
	int brightness;
};

static struct lm3697_data *lm3697;

static int lm3697_write(struct i2c_client *client, u8 reg, u8 value)
{
	u8 data[] = { reg, value };
	int ret;

	ret = i2c_master_send(client, data, sizeof(data));
	if (ret == sizeof(data))
		return 0;
	if (ret >= 0)
		ret = -EIO;

	dev_err(&client->dev, "register 0x%02x write failed: %d\n",
		reg, ret);
	return ret;
}

static int lm3697_init_registers(struct i2c_client *client)
{
	static const u8 init[][2] = {
		{ LM3697_OUTPUT_CFG, 0x00 },
		{ LM3697_RUNTIME_RAMP, 0x12 },
		{ LM3697_BRIGHTNESS_CFG, 0x00 },
		{ LM3697_CONTROL_A_CURRENT, 0x12 },
		{ LM3697_BOOST_CONTROL, 0x05 },
		{ LM3697_PWM_CFG, 0x0d },
		{ LM3697_FEEDBACK_ENABLE, 0x07 },
		{ LM3697_BANK_ENABLE, 0x01 },
	};
	int i;
	int ret;

	for (i = 0; i < ARRAY_SIZE(init); i++) {
		ret = lm3697_write(client, init[i][0], init[i][1]);
		if (ret)
			return ret;
	}

	return 0;
}

static int __lm3697_set_brightness(struct lm3697_data *data, int value)
{
	int ret;

	value = clamp(value, 0, LM3697_MAX_BRIGHTNESS);

	if (!value) {
		ret = lm3697_write(data->client, LM3697_BANK_ENABLE, 0x00);
		if (ret)
			return ret;
		ret = lm3697_write(data->client, LM3697_BRIGHTNESS_LSB, 0x00);
		if (ret)
			return ret;
		ret = lm3697_write(data->client, LM3697_BRIGHTNESS_MSB, 0x00);
		if (ret)
			return ret;
	} else {
		if (!data->brightness) {
			ret = lm3697_init_registers(data->client);
			if (ret)
				return ret;
		}

		ret = lm3697_write(data->client, LM3697_BRIGHTNESS_LSB,
			value & 0x07);
		if (ret)
			return ret;
		ret = lm3697_write(data->client, LM3697_BRIGHTNESS_MSB,
			(value >> 3) & 0xff);
		if (ret)
			return ret;
		if (!data->brightness) {
			ret = lm3697_write(data->client, LM3697_BANK_ENABLE, 0x01);
			if (ret)
				return ret;
		}
	}

	data->brightness = value;
	return 0;
}

void lm3697_brightness_set(int value)
{
	int ret;

	if (!lm3697)
		return;

	mutex_lock(&lm3697->lock);
	ret = __lm3697_set_brightness(lm3697, value);
	mutex_unlock(&lm3697->lock);

	if (ret)
		dev_err(&lm3697->client->dev, "brightness %d failed: %d\n",
			value, ret);
}
EXPORT_SYMBOL_GPL(lm3697_brightness_set);

static void lm3697_led_set(struct led_classdev *led,
		enum led_brightness brightness)
{
	lm3697_brightness_set(brightness);
}

static int lm3697_probe(struct i2c_client *client,
		const struct i2c_device_id *id)
{
	struct lm3697_data *data;
	int ret;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C))
		return -EOPNOTSUPP;

	data = devm_kzalloc(&client->dev, sizeof(*data), GFP_KERNEL);
	if (!data)
		return -ENOMEM;

	data->client = client;
	data->led.name = LM3697_NAME;
	data->led.max_brightness = LM3697_MAX_BRIGHTNESS;
	data->led.brightness_set = lm3697_led_set;
	mutex_init(&data->lock);
	i2c_set_clientdata(client, data);

	ret = led_classdev_register(&client->dev, &data->led);
	if (ret)
		return ret;

	lm3697 = data;
	dev_info(&client->dev, "PD1619 backlight registered\n");
	return 0;
}

static int lm3697_remove(struct i2c_client *client)
{
	struct lm3697_data *data = i2c_get_clientdata(client);

	if (lm3697 == data)
		lm3697 = NULL;
	led_classdev_unregister(&data->led);
	return 0;
}

static const struct i2c_device_id lm3697_id[] = {
	{ "lm3697_i2c", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, lm3697_id);

static const struct of_device_id lm3697_of_match[] = {
	{ .compatible = "lm3697,lm3697_i2c" },
	{ }
};
MODULE_DEVICE_TABLE(of, lm3697_of_match);

static struct i2c_driver lm3697_driver = {
	.driver = {
		.name = "leds_lm3697",
		.owner = THIS_MODULE,
		.of_match_table = lm3697_of_match,
	},
	.probe = lm3697_probe,
	.remove = lm3697_remove,
	.id_table = lm3697_id,
};
module_i2c_driver(lm3697_driver);

MODULE_DESCRIPTION("Vivo PD1619 LM3697 backlight driver");
MODULE_LICENSE("GPL v2");
