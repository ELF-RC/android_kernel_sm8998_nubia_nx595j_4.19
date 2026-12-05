// SPDX-License-Identifier: GPL-2.0-only
/*
 * Nubia NX595J WLAN front-end selection. The factory CNSS daemon uses
 * /sys/nubia_hw_version/wifi_config_type to select the board data file.
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/kobject.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/sysfs.h>

static const char *wifi_config_type;

static ssize_t wifi_config_type_show(struct kobject *kobj,
				    struct kobj_attribute *attr, char *buf)
{
	/* Preserve the original sysfs string format without a newline. */
	return scnprintf(buf, PAGE_SIZE, "%s", wifi_config_type);
}
static struct kobj_attribute wifi_config_type_attr = __ATTR_RO(wifi_config_type);

static int nx595j_read_straps(struct gpio_descs *config)
{
	int gpio59, gpio60;

	usleep_range(1000, 2000);
	gpio59 = gpiod_get_value_cansleep(config->desc[0]);
	if (gpio59 < 0)
		return gpio59;

	gpio60 = gpiod_get_value_cansleep(config->desc[1]);
	if (gpio60 < 0)
		return gpio60;

	return gpio59 | (gpio60 << 1);
}

static const char *nx595j_wifi_variant(int pull_up, int pull_down)
{
	/* A floating strap follows the pull; a strapped pin does not. */
	if (pull_up == 0 && pull_down == 0)
		return "wifi_sky";
	if (pull_up == 3 && pull_down == 0)
		return "wifi_murata";
	if (pull_up == 2 && pull_down == 2)
		return "wifi_qorvo";

	return "unknown";
}

static void nx595j_wifi_release(void *data)
{
	kobject_put(data);
}

static int nx595j_wifi_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct gpio_descs *config;
	struct pinctrl *pinctrl;
	struct pinctrl_state *pull_down;
	struct kobject *kobj;
	int up, down, ret;

	pinctrl = devm_pinctrl_get_select_default(dev);
	if (IS_ERR(pinctrl))
		return PTR_ERR(pinctrl);

	pull_down = pinctrl_lookup_state(pinctrl, "pull-down");
	if (IS_ERR(pull_down))
		return PTR_ERR(pull_down);

	config = devm_gpiod_get_array(dev, "config", GPIOD_IN);
	if (IS_ERR(config))
		return PTR_ERR(config);
	if (config->ndescs != 2)
		return -EINVAL;

	up = nx595j_read_straps(config);
	if (up < 0)
		return up;

	ret = pinctrl_select_state(pinctrl, pull_down);
	if (ret)
		return ret;

	down = nx595j_read_straps(config);
	if (down < 0)
		return down;

	kobj = kobject_create_and_add("nubia_hw_version", NULL);
	if (!kobj)
		return -ENOMEM;

	ret = devm_add_action_or_reset(dev, nx595j_wifi_release, kobj);
	if (ret)
		return ret;

	wifi_config_type = nx595j_wifi_variant(up, down);
	ret = sysfs_create_file(kobj, &wifi_config_type_attr.attr);
	if (!ret)
		dev_info(dev, "WLAN front end: %s (strap samples %d/%d)\n",
			 wifi_config_type, up, down);

	return ret;
}

static const struct of_device_id nx595j_wifi_of_match[] = {
	{ .compatible = "nubia,nx595j-wifi-board-id" },
	{ }
};
MODULE_DEVICE_TABLE(of, nx595j_wifi_of_match);

static struct platform_driver nx595j_wifi_driver = {
	.probe = nx595j_wifi_probe,
	.driver = {
		.name = "nx595j-wifi-board-id",
		.of_match_table = nx595j_wifi_of_match,
	},
};
module_platform_driver(nx595j_wifi_driver);

MODULE_DESCRIPTION("Nubia NX595J Wi-Fi board identification");
MODULE_LICENSE("GPL");
