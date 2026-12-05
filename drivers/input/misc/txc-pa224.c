// SPDX-License-Identifier: GPL-2.0-only
/*
 * TXC PA224 proximity sensor for the Nubia Android sensors HAL.
 * Register settings and HAL ABI based on the TXC PA224 vendor driver.
 */

#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pm_wakeirq.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>

#define PA224_CONFIG0		0x00
#define PA224_CONFIG1		0x01
#define PA224_CONFIG2		0x02
#define PA224_CONFIG3		0x03
#define PA224_THRESHOLD_LOW	0x08
#define PA224_THRESHOLD_HIGH	0x0a
#define PA224_DATA		0x0e
#define PA224_PS_SET		0x11
#define PA224_CONFIG4		0x12
#define PA224_ID_REG		0x7f
#define PA224_ID		0x11
#define PA224_ENABLE		BIT(1)
#define PA224_IRQ_ENABLE	BIT(2)
#define PA224_NEAR		3
#define PA224_FAR		10

struct pa224 {
	struct device *dev;
	struct input_dev *input;
	struct regmap *regmap;
	struct regulator_bulk_data supplies[2];
	struct mutex lock;
	bool enabled;
	bool near;
	u8 low;
	u8 high;
};

static int pa224_sample(struct pa224 *ps, bool initial, unsigned int *raw)
{
	bool near;
	int ret;

	ret = regmap_read(ps->regmap, PA224_DATA, raw);
	if (ret)
		return ret;

	near = ps->near ? *raw >= ps->low : *raw >= ps->high;
	ret = regmap_write(ps->regmap, PA224_THRESHOLD_LOW, near ? ps->low : 0);
	if (ret)
		return ret;
	ret = regmap_write(ps->regmap, PA224_THRESHOLD_HIGH, near ? 255 : ps->high);
	if (ret)
		return ret;

	if (initial || near != ps->near) {
		ps->near = near;
		input_report_rel(ps->input, REL_RZ, near ? PA224_NEAR : PA224_FAR);
		input_sync(ps->input);
	}

	/* The interrupt line is deasserted after clearing the window flag. */
	return regmap_write(ps->regmap, PA224_CONFIG2, PA224_IRQ_ENABLE);
}

static irqreturn_t pa224_irq(int irq, void *data)
{
	struct pa224 *ps = data;
	unsigned int raw;
	int ret = 0;

	mutex_lock(&ps->lock);
	if (ps->enabled) {
		pm_wakeup_event(ps->dev, 500);
		ret = pa224_sample(ps, false, &raw);
	}
	mutex_unlock(&ps->lock);
	if (ret)
		dev_err_ratelimited(ps->dev, "proximity sample failed: %d\n", ret);
	return IRQ_HANDLED;
}

static ssize_t enable_show(struct device *dev, struct device_attribute *attr,
			   char *buf)
{
	struct pa224 *ps = dev_get_drvdata(dev);

	return scnprintf(buf, PAGE_SIZE, "%u\n", READ_ONCE(ps->enabled));
}

static ssize_t enable_store(struct device *dev, struct device_attribute *attr,
			    const char *buf, size_t count)
{
	struct pa224 *ps = dev_get_drvdata(dev);
	unsigned int raw;
	bool enable;
	int ret;

	ret = kstrtobool(buf, &enable);
	if (ret)
		return ret;

	mutex_lock(&ps->lock);
	if (enable == ps->enabled)
		goto out;

	ret = regmap_write(ps->regmap, PA224_CONFIG0, enable ? PA224_ENABLE : 0);
	if (ret)
		goto out;
	if (enable) {
		msleep(30);
		ps->near = false;
		ret = pa224_sample(ps, true, &raw);
		if (ret) {
			regmap_write(ps->regmap, PA224_CONFIG0, 0);
			goto out;
		}
	}
	WRITE_ONCE(ps->enabled, enable);
out:
	mutex_unlock(&ps->lock);
	return ret ? ret : count;
}
static DEVICE_ATTR_RW(enable);

static ssize_t prox_value_show(struct device *dev, struct device_attribute *attr,
			       char *buf)
{
	struct pa224 *ps = dev_get_drvdata(dev);
	unsigned int raw;
	int ret;

	mutex_lock(&ps->lock);
	if (ps->enabled)
		ret = pa224_sample(ps, true, &raw);
	else
		ret = regmap_read(ps->regmap, PA224_DATA, &raw);
	mutex_unlock(&ps->lock);
	return ret ? ret : scnprintf(buf, PAGE_SIZE, "%u\n", raw);
}
static DEVICE_ATTR_RO(prox_value);

static ssize_t prox_init_store(struct device *dev, struct device_attribute *attr,
				const char *buf, size_t count)
{
	struct pa224 *ps = dev_get_drvdata(dev);
	unsigned int raw;
	int ret = 0;

	/* Probe already configured the sensor; refresh any running sample. */
	mutex_lock(&ps->lock);
	if (ps->enabled)
		ret = pa224_sample(ps, true, &raw);
	mutex_unlock(&ps->lock);
	return ret ? ret : count;
}
static DEVICE_ATTR_WO(prox_init);

static struct attribute *pa224_attrs[] = {
	&dev_attr_enable.attr,
	&dev_attr_prox_value.attr,
	&dev_attr_prox_init.attr,
	NULL
};
ATTRIBUTE_GROUPS(pa224);

static void pa224_regulators_off(void *data)
{
	struct pa224 *ps = data;

	regulator_bulk_disable(ARRAY_SIZE(ps->supplies), ps->supplies);
}

static void pa224_stop(void *data)
{
	struct pa224 *ps = data;

	mutex_lock(&ps->lock);
	WRITE_ONCE(ps->enabled, false);
	regmap_write(ps->regmap, PA224_CONFIG0, 0);
	mutex_unlock(&ps->lock);
}

static void pa224_wakeup_off(void *data)
{
	struct device *dev = data;

	dev_pm_clear_wake_irq(dev);
	device_init_wakeup(dev, false);
}

static void pa224_class_destroy(void *data)
{
	class_destroy(data);
}

static void pa224_control_unregister(void *data)
{
	device_unregister(data);
}

static const struct regmap_config pa224_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
};

static const struct reg_sequence pa224_initial_config[] = {
	{ PA224_CONFIG0, 0 },
	/* 12 mA LED drive, two successive samples to trigger. */
	{ PA224_CONFIG1, (5 << 4) | (1 << 2) },
	{ PA224_CONFIG3, 0 },
	{ PA224_PS_SET, 0x82 },
	{ PA224_CONFIG4, 0x0c },
	{ PA224_CONFIG2, PA224_IRQ_ENABLE },
};

static int pa224_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct device *control;
	struct class *class;
	struct pa224 *ps;
	unsigned int id;
	u32 low, high;
	int ret;

	ret = of_property_read_u32(dev->of_node, "txc,ps_threshold_low", &low);
	if (ret)
		return ret;
	ret = of_property_read_u32(dev->of_node, "txc,ps_threshold_high", &high);
	if (ret)
		return ret;
	if (low >= high || high > 255 || client->irq <= 0)
		return -EINVAL;

	ps = devm_kzalloc(dev, sizeof(*ps), GFP_KERNEL);
	if (!ps)
		return -ENOMEM;
	ps->dev = dev;
	ps->low = low;
	ps->high = high;
	mutex_init(&ps->lock);
	ps->regmap = devm_regmap_init_i2c(client, &pa224_regmap_config);
	if (IS_ERR(ps->regmap))
		return PTR_ERR(ps->regmap);

	ps->supplies[0].supply = "vdd";
	ps->supplies[1].supply = "vio";
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(ps->supplies), ps->supplies);
	if (ret)
		return ret;
	ret = regulator_bulk_enable(ARRAY_SIZE(ps->supplies), ps->supplies);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, pa224_regulators_off, ps);
	if (ret)
		return ret;
	usleep_range(5000, 6000);

	ret = regmap_read(ps->regmap, PA224_ID_REG, &id);
	if (ret)
		return ret;
	if (id != PA224_ID)
		return -ENODEV;
	ret = regmap_multi_reg_write(ps->regmap, pa224_initial_config,
				     ARRAY_SIZE(pa224_initial_config));
	if (ret)
		return ret;

	ps->input = devm_input_allocate_device(dev);
	if (!ps->input)
		return -ENOMEM;
	ps->input->name = "proximity";
	ps->input->id.bustype = BUS_I2C;
	input_set_capability(ps->input, EV_REL, REL_RZ);
	ret = input_register_device(ps->input);
	if (ret)
		return ret;

	ret = devm_request_threaded_irq(dev, client->irq, NULL, pa224_irq,
					IRQF_ONESHOT, "pa224", ps);
	if (ret)
		return ret;
	ret = device_init_wakeup(dev, true);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, pa224_wakeup_off, dev);
	if (ret)
		return ret;
	ret = dev_pm_set_wake_irq(dev, client->irq);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, pa224_stop, ps);
	if (ret)
		return ret;

	class = class_create(THIS_MODULE, "proximity");
	if (IS_ERR(class))
		return PTR_ERR(class);
	ret = devm_add_action_or_reset(dev, pa224_class_destroy, class);
	if (ret)
		return ret;
	control = device_create_with_groups(class, NULL, 0, ps, pa224_groups,
					    "proximity");
	if (IS_ERR(control))
		return PTR_ERR(control);
	return devm_add_action_or_reset(dev, pa224_control_unregister, control);
}

static const struct of_device_id pa224_of_match[] = {
	{ .compatible = "txc,pa224" },
	{ }
};
MODULE_DEVICE_TABLE(of, pa224_of_match);

static struct i2c_driver pa224_driver = {
	.driver = {
		.name = "pa224",
		.of_match_table = pa224_of_match,
	},
	.probe_new = pa224_probe,
};
module_i2c_driver(pa224_driver);

MODULE_DESCRIPTION("TXC PA224 proximity sensor");
MODULE_LICENSE("GPL");
