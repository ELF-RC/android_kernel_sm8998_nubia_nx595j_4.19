// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2009 Google, Inc.
 * Author: Mike Lockwood <lockwood@android.com>
 */

#include <linux/device.h>
#include <linux/err.h>
#include <linux/module.h>

#include "timed_output.h"

static struct class *timed_output_class;

static ssize_t enable_show(struct device *dev, struct device_attribute *attr,
			   char *buf)
{
	struct timed_output_dev *tdev = dev_get_drvdata(dev);

	return sprintf(buf, "%d\n", tdev->get_time(tdev));
}

static ssize_t enable_store(struct device *dev, struct device_attribute *attr,
			    const char *buf, size_t count)
{
	struct timed_output_dev *tdev = dev_get_drvdata(dev);
	int duration;

	if (kstrtoint(buf, 0, &duration))
		return -EINVAL;

	tdev->enable(tdev, duration);
	return count;
}
static DEVICE_ATTR_RW(enable);

static struct attribute *timed_output_attrs[] = {
	&dev_attr_enable.attr,
	NULL,
};
ATTRIBUTE_GROUPS(timed_output);

int timed_output_dev_register(struct timed_output_dev *tdev)
{
	if (!tdev || !tdev->name || !tdev->enable || !tdev->get_time)
		return -EINVAL;

	if (IS_ERR(timed_output_class))
		return PTR_ERR(timed_output_class);

	tdev->dev = device_create(timed_output_class, NULL, 0, tdev, "%s",
				  tdev->name);
	return PTR_ERR_OR_ZERO(tdev->dev);
}
EXPORT_SYMBOL_GPL(timed_output_dev_register);

void timed_output_dev_unregister(struct timed_output_dev *tdev)
{
	device_unregister(tdev->dev);
}
EXPORT_SYMBOL_GPL(timed_output_dev_unregister);

static int __init timed_output_init(void)
{
	timed_output_class = class_create(THIS_MODULE, "timed_output");
	if (IS_ERR(timed_output_class))
		return PTR_ERR(timed_output_class);

	timed_output_class->dev_groups = timed_output_groups;
	return 0;
}
subsys_initcall(timed_output_init);

static void __exit timed_output_exit(void)
{
	class_destroy(timed_output_class);
}
module_exit(timed_output_exit);

MODULE_LICENSE("GPL v2");
