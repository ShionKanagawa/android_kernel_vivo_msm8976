// SPDX-License-Identifier: GPL-2.0
/* Fingerprint module identification for the Vivo PD1619. */

#include <linux/delay.h>
#include <linux/gpio.h>
#include <linux/kobject.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_gpio.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>

struct vivo_fp_id {
	struct pinctrl *pinctrl;
	struct pinctrl_state *pull_up;
	struct pinctrl_state *pull_down;
	struct regulator *vcc;
	struct kobject *kobj;
	int gpio;
	int up;
	int down;
	const char *name;
};

static struct vivo_fp_id *fp_id_data;

static ssize_t fp_id_show(struct kobject *kobj, struct kobj_attribute *attr,
		char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%s\n",
			fp_id_data ? fp_id_data->name : "unknown");
}

static struct kobj_attribute fp_id_attr = __ATTR(fp_id, 0444, fp_id_show, NULL);

static int vivo_fp_id_sample(struct vivo_fp_id *data)
{
	int ret;

	ret = pinctrl_select_state(data->pinctrl, data->pull_up);
	if (ret)
		return ret;
	msleep(5);
	data->up = gpio_get_value(data->gpio);

	ret = pinctrl_select_state(data->pinctrl, data->pull_down);
	if (ret)
		return ret;
	msleep(5);
	data->down = gpio_get_value(data->gpio);

	if (data->up == 1 && data->down == 0)
		data->name = "fpc_1245";
	else if (data->up == 0 && data->down == 0)
		data->name = "goodix_5269";
	else
		data->name = "unknown";

	return 0;
}

static int vivo_fp_id_probe(struct platform_device *pdev)
{
	struct vivo_fp_id *data;
	int ret;

	data = devm_kzalloc(&pdev->dev, sizeof(*data), GFP_KERNEL);
	if (!data)
		return -ENOMEM;

	data->gpio = of_get_named_gpio(pdev->dev.of_node, "fp_id,gpios", 0);
	if (data->gpio < 0)
		return data->gpio;
	ret = devm_gpio_request_one(&pdev->dev, data->gpio, GPIOF_IN, "fp_id");
	if (ret)
		return ret;

	data->pinctrl = devm_pinctrl_get(&pdev->dev);
	if (IS_ERR(data->pinctrl))
		return PTR_ERR(data->pinctrl);
	data->pull_up = pinctrl_lookup_state(data->pinctrl, "fp_id_pull_up");
	if (IS_ERR(data->pull_up))
		return PTR_ERR(data->pull_up);
	data->pull_down = pinctrl_lookup_state(data->pinctrl, "fp_id_pull_down");
	if (IS_ERR(data->pull_down))
		return PTR_ERR(data->pull_down);

	data->vcc = devm_regulator_get(&pdev->dev, "vcc_fpc");
	if (IS_ERR(data->vcc))
		return PTR_ERR(data->vcc);
	ret = regulator_enable(data->vcc);
	if (ret)
		return ret;

	ret = vivo_fp_id_sample(data);
	if (ret)
		goto err_disable_vcc;

	data->kobj = kobject_create_and_add("fp_id", NULL);
	if (!data->kobj) {
		ret = -ENOMEM;
		goto err_disable_vcc;
	}

	fp_id_data = data;
	ret = sysfs_create_file(data->kobj, &fp_id_attr.attr);
	if (ret)
		goto err_put_kobj;

	platform_set_drvdata(pdev, data);
	dev_info(&pdev->dev, "identified %s (up=%d down=%d)\n",
			data->name, data->up, data->down);
	return 0;

err_put_kobj:
	fp_id_data = NULL;
	kobject_put(data->kobj);
err_disable_vcc:
	regulator_disable(data->vcc);
	return ret;
}

static int vivo_fp_id_remove(struct platform_device *pdev)
{
	struct vivo_fp_id *data = platform_get_drvdata(pdev);

	sysfs_remove_file(data->kobj, &fp_id_attr.attr);
	fp_id_data = NULL;
	kobject_put(data->kobj);
	regulator_disable(data->vcc);
	return 0;
}

static const struct of_device_id vivo_fp_id_of_match[] = {
	{ .compatible = "fp-id" },
	{ }
};
MODULE_DEVICE_TABLE(of, vivo_fp_id_of_match);

static struct platform_driver vivo_fp_id_driver = {
	.probe = vivo_fp_id_probe,
	.remove = vivo_fp_id_remove,
	.driver = {
		.name = "vivo-fp-id",
		.owner = THIS_MODULE,
		.of_match_table = vivo_fp_id_of_match,
	},
};
module_platform_driver(vivo_fp_id_driver);

MODULE_DESCRIPTION("Vivo PD1619 fingerprint module identification");
MODULE_LICENSE("GPL v2");
