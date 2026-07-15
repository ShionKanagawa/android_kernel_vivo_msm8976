// SPDX-License-Identifier: GPL-2.0
/* Vivo PD1619 analog headphone path selector. */

#include <linux/gpio.h>
#include <linux/module.h>
#include <linux/of_gpio.h>
#include <linux/platform_device.h>

static int pd1619_hifi_switch_probe(struct platform_device *pdev)
{
	int gpio;
	int ret;

	gpio = of_get_named_gpio(pdev->dev.of_node,
				 "vivo,hifi-switch-sel-gpio", 0);
	if (!gpio_is_valid(gpio)) {
		dev_err(&pdev->dev, "invalid Hi-Fi path switch GPIO: %d\n",
			gpio);
		return gpio < 0 ? gpio : -EINVAL;
	}

	/* High selects the normal Cajon codec path in the stock driver. */
	ret = devm_gpio_request_one(&pdev->dev, gpio, GPIOF_OUT_INIT_HIGH,
				    "hifi-switch-sel");
	if (ret) {
		dev_err(&pdev->dev,
			"failed to request Hi-Fi path switch GPIO %d: %d\n",
			gpio, ret);
		return ret;
	}

	dev_info(&pdev->dev,
		 "selected normal codec headphone path on GPIO %d\n", gpio);
	return 0;
}

static const struct of_device_id pd1619_hifi_switch_of_match[] = {
	{ .compatible = "vivo,hifi-codec-pd1619" },
	{ }
};
MODULE_DEVICE_TABLE(of, pd1619_hifi_switch_of_match);

static struct platform_driver pd1619_hifi_switch_driver = {
	.probe = pd1619_hifi_switch_probe,
	.driver = {
		.name = "vivo-hifi-codec-pd1619",
		.owner = THIS_MODULE,
		.of_match_table = pd1619_hifi_switch_of_match,
	},
};
module_platform_driver(pd1619_hifi_switch_driver);

MODULE_DESCRIPTION("Vivo PD1619 analog headphone path selector");
MODULE_LICENSE("GPL v2");
