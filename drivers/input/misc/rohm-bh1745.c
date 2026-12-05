// SPDX-License-Identifier: GPL-2.0-only
/*
 * ROHM BH1745 light and RGBC sensor for the Nubia Android sensors HAL.
 * Uses the register settings and glass compensation of the vendor driver.
 */

#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/workqueue.h>
#include <asm/unaligned.h>

#define BH1745_SYSTEM_CONTROL	0x40
#define BH1745_MODE_CONTROL1	0x41
#define BH1745_MODE_CONTROL2	0x42
#define BH1745_MODE_CONTROL3	0x44
#define BH1745_DATA		0x50
#define BH1745_INTERRUPT	0x60
#define BH1745_PART_ID		0x0b
#define BH1745_VALID		BIT(7)
#define BH1745_MEASURE		BIT(4)
#define BH1745_GAIN_16		BIT(1)
#define BH1745_TIME_320MS	1
#define BH1745_PERIOD_MS	320
#define BH1745_MAX_LUX		30000
#define BH1745_PROFILE_FLAG	0x5555

enum bh1745_channel {
	BH1745_RED,
	BH1745_GREEN,
	BH1745_BLUE,
	BH1745_CLEAR,
	BH1745_CHANNELS,
};

struct bh1745_calibration {
	u32 judge;
	u32 red[2];
	u32 green[2];
};

struct bh1745 {
	struct device *dev;
	struct regmap *regmap;
	struct input_dev *input;
	struct regulator_bulk_data supplies[2];
	struct delayed_work work;
	struct mutex lock;
	struct bh1745_calibration calibration;
	u16 rgbc[BH1745_CHANNELS];
	unsigned int poll_ms;
	unsigned int lux;
	bool valid;
	bool enabled;
	bool suspended;
};

static int bh1745_calibration_read(struct device *dev, unsigned int panel,
				   unsigned int color,
				   struct bh1745_calibration *cal)
{
	char name[24];
	u32 values[5];
	const char *text;
	int i, ret;

	if (panel > 2 || color > 3)
		return -EINVAL;

	snprintf(name, sizeof(name), "bh1745,cal_data%u", panel);
	for (i = 0; i < ARRAY_SIZE(values); i++) {
		/* Module ID followed by four sets of seven coefficients. */
		ret = of_property_read_string_index(dev->of_node, name,
						    1 + color * 7 + i, &text);
		if (ret)
			return ret;
		ret = kstrtou32(text, 10, &values[i]);
		if (ret)
			return ret;
	}
	cal->judge = values[0];
	cal->red[0] = values[1];
	cal->red[1] = values[2];
	cal->green[0] = values[3];
	cal->green[1] = values[4];
	return 0;
}

static int bh1745_measure(struct bh1745 *als, bool on)
{
	return regmap_write(als->regmap, BH1745_MODE_CONTROL2,
			    BH1745_GAIN_16 | (on ? BH1745_MEASURE : 0));
}

static int bh1745_sample(struct bh1745 *als)
{
	const struct bh1745_calibration *cal = &als->calibration;
	u8 raw[BH1745_CHANNELS * sizeof(u16)];
	unsigned int status, region;
	u64 sum;
	int ret, i;

	ret = regmap_read(als->regmap, BH1745_MODE_CONTROL2, &status);
	if (ret)
		return ret;
	if (!(status & BH1745_VALID))
		return -EAGAIN;

	ret = regmap_bulk_read(als->regmap, BH1745_DATA, raw, sizeof(raw));
	if (ret)
		return ret;
	for (i = 0; i < BH1745_CHANNELS; i++)
		als->rgbc[i] = get_unaligned_le16(&raw[i * sizeof(u16)]);

	region = (u64)als->rgbc[BH1745_CLEAR] * 1000 >=
		 (u64)cal->judge * als->rgbc[BH1745_GREEN];
	sum = (u64)cal->red[region] * als->rgbc[BH1745_RED] +
	      (u64)cal->green[region] * als->rgbc[BH1745_GREEN];
	/* The calibration is normalized to 160 ms at 16x gain. */
	als->lux = min_t(u64, div_u64(sum, 2000), BH1745_MAX_LUX);
	als->valid = true;
	return 0;
}

static void bh1745_report(struct bh1745 *als)
{
	/* REL events omit zero; the vendor HAL subtracts the added one. */
	input_report_rel(als->input, REL_X, als->lux + 1);
	input_sync(als->input);
}

static void bh1745_poll(struct work_struct *work)
{
	struct bh1745 *als = container_of(to_delayed_work(work),
					  struct bh1745, work);
	int ret;

	mutex_lock(&als->lock);
	if (als->enabled && !als->suspended) {
		ret = bh1745_sample(als);
		if (!ret)
			bh1745_report(als);
		else if (ret != -EAGAIN)
			dev_err_ratelimited(als->dev, "light sample failed: %d\n", ret);
		queue_delayed_work(system_freezable_wq, &als->work,
				   msecs_to_jiffies(als->poll_ms));
	}
	mutex_unlock(&als->lock);
}

static int bh1745_read_value(struct bh1745 *als)
{
	int ret, stop;

	if (als->suspended)
		return -EBUSY;
	if (als->enabled)
		return als->valid ? 0 : -EAGAIN;

	ret = bh1745_measure(als, true);
	if (ret)
		return ret;
	msleep(BH1745_PERIOD_MS + 30);
	ret = bh1745_sample(als);
	stop = bh1745_measure(als, false);
	return ret ? ret : stop;
}

static ssize_t enable_show(struct device *dev, struct device_attribute *attr,
			   char *buf)
{
	struct bh1745 *als = dev_get_drvdata(dev);

	return scnprintf(buf, PAGE_SIZE, "%u\n", READ_ONCE(als->enabled));
}

static ssize_t enable_store(struct device *dev, struct device_attribute *attr,
			    const char *buf, size_t count)
{
	struct bh1745 *als = dev_get_drvdata(dev);
	bool enable;
	int ret;

	ret = kstrtobool(buf, &enable);
	if (ret)
		return ret;
	mutex_lock(&als->lock);
	if (enable == als->enabled)
		goto out;
	if (!als->suspended) {
		ret = bh1745_measure(als, enable);
		if (ret)
			goto out;
	}

	WRITE_ONCE(als->enabled, enable);
	als->valid = false;
	if (enable && !als->suspended)
		mod_delayed_work(system_freezable_wq, &als->work,
				 msecs_to_jiffies(BH1745_PERIOD_MS));
	else
		cancel_delayed_work(&als->work);
out:
	mutex_unlock(&als->lock);
	return ret ? ret : count;
}
static DEVICE_ATTR_RW(enable);

static ssize_t delay_show(struct device *dev, struct device_attribute *attr,
			  char *buf)
{
	struct bh1745 *als = dev_get_drvdata(dev);

	return scnprintf(buf, PAGE_SIZE, "%u\n", READ_ONCE(als->poll_ms));
}

static ssize_t delay_store(struct device *dev, struct device_attribute *attr,
			   const char *buf, size_t count)
{
	struct bh1745 *als = dev_get_drvdata(dev);
	unsigned int ms;
	int ret;

	ret = kstrtouint(buf, 10, &ms);
	if (ret)
		return ret;
	mutex_lock(&als->lock);
	WRITE_ONCE(als->poll_ms, clamp_t(unsigned int, ms, BH1745_PERIOD_MS, 60000));
	mutex_unlock(&als->lock);
	return count;
}
static DEVICE_ATTR_RW(delay);

static ssize_t dev_init_store(struct device *dev, struct device_attribute *attr,
			      const char *buf, size_t count)
{
	/* Calibration and initialization are handled at probe time. */
	return count;
}
static DEVICE_ATTR_WO(dev_init);

static ssize_t module_tpcolor_store(struct device *dev,
				    struct device_attribute *attr,
				    const char *buf, size_t count)
{
	struct bh1745 *als = dev_get_drvdata(dev);
	struct bh1745_calibration cal;
	u32 selection;
	int ret;

	ret = kstrtou32(buf, 0, &selection);
	if (ret)
		return ret;
	if ((selection & 0xffff) != BH1745_PROFILE_FLAG)
		return -EINVAL;
	ret = bh1745_calibration_read(als->dev, (selection >> 16) & 0xff,
				      selection >> 24, &cal);
	if (ret)
		return ret;
	mutex_lock(&als->lock);
	als->calibration = cal;
	als->valid = false;
	mutex_unlock(&als->lock);
	return count;
}
static DEVICE_ATTR_WO(module_tpcolor);

static ssize_t light_value_show(struct device *dev, struct device_attribute *attr,
				 char *buf)
{
	struct bh1745 *als = dev_get_drvdata(dev);
	int ret;

	mutex_lock(&als->lock);
	ret = bh1745_read_value(als);
	if (!ret)
		ret = scnprintf(buf, PAGE_SIZE, "%u\n", als->lux);
	mutex_unlock(&als->lock);
	return ret;
}
static DEVICE_ATTR_RO(light_value);

static ssize_t flush_show(struct device *dev, struct device_attribute *attr,
			   char *buf)
{
	struct bh1745 *als = dev_get_drvdata(dev);
	int ret;

	mutex_lock(&als->lock);
	ret = bh1745_read_value(als);
	if (!ret) {
		if (als->enabled)
			bh1745_report(als);
		ret = scnprintf(buf, PAGE_SIZE, "%u\n", als->lux);
	}
	mutex_unlock(&als->lock);
	return ret;
}
static DEVICE_ATTR_RO(flush);

struct bh1745_channel_attribute {
	struct device_attribute attr;
	enum bh1745_channel channel;
};

static ssize_t bh1745_channel_show(struct device *dev,
				   struct device_attribute *attr, char *buf)
{
	struct bh1745_channel_attribute *channel =
		container_of(attr, struct bh1745_channel_attribute, attr);
	struct bh1745 *als = dev_get_drvdata(dev);
	int ret;

	mutex_lock(&als->lock);
	ret = bh1745_read_value(als);
	if (!ret)
		ret = scnprintf(buf, PAGE_SIZE, "%u\n", als->rgbc[channel->channel]);
	mutex_unlock(&als->lock);
	return ret;
}

#define BH1745_CHANNEL_ATTR(_name, _channel)				\
	static struct bh1745_channel_attribute bh1745_attr_##_name = {	\
		.attr = __ATTR(_name, 0444, bh1745_channel_show, NULL),	\
		.channel = _channel,					\
	}

BH1745_CHANNEL_ATTR(red_data, BH1745_RED);
BH1745_CHANNEL_ATTR(green_data, BH1745_GREEN);
BH1745_CHANNEL_ATTR(blue_data, BH1745_BLUE);
BH1745_CHANNEL_ATTR(clear_data, BH1745_CLEAR);

static ssize_t rgbc_show(struct device *dev, struct device_attribute *attr,
			  char *buf)
{
	struct bh1745 *als = dev_get_drvdata(dev);
	int ret;

	mutex_lock(&als->lock);
	ret = bh1745_read_value(als);
	if (!ret)
		ret = scnprintf(buf, PAGE_SIZE, "%u %u %u %u\n",
				als->rgbc[BH1745_RED], als->rgbc[BH1745_GREEN],
				als->rgbc[BH1745_BLUE], als->rgbc[BH1745_CLEAR]);
	mutex_unlock(&als->lock);
	return ret;
}
static DEVICE_ATTR_RO(rgbc);

static struct attribute *bh1745_attrs[] = {
	&dev_attr_enable.attr,
	&dev_attr_delay.attr,
	&dev_attr_dev_init.attr,
	&dev_attr_module_tpcolor.attr,
	&dev_attr_light_value.attr,
	&dev_attr_flush.attr,
	&bh1745_attr_red_data.attr.attr,
	&bh1745_attr_green_data.attr.attr,
	&bh1745_attr_blue_data.attr.attr,
	&bh1745_attr_clear_data.attr.attr,
	&dev_attr_rgbc.attr,
	NULL
};
ATTRIBUTE_GROUPS(bh1745);

static void bh1745_regulators_off(void *data)
{
	struct bh1745 *als = data;

	regulator_bulk_disable(ARRAY_SIZE(als->supplies), als->supplies);
}

static void bh1745_stop(void *data)
{
	struct bh1745 *als = data;

	mutex_lock(&als->lock);
	WRITE_ONCE(als->enabled, false);
	bh1745_measure(als, false);
	mutex_unlock(&als->lock);
	cancel_delayed_work_sync(&als->work);
}

static void bh1745_class_destroy(void *data)
{
	class_destroy(data);
}

static void bh1745_control_unregister(void *data)
{
	device_unregister(data);
}

static const struct regmap_config bh1745_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
};

static const struct reg_sequence bh1745_initial_config[] = {
	{ BH1745_MODE_CONTROL1, BH1745_TIME_320MS },
	{ BH1745_MODE_CONTROL2, BH1745_GAIN_16 },
	{ BH1745_MODE_CONTROL3, 0x02 },
	{ BH1745_INTERRUPT, 0 },
};

static int bh1745_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct device *control;
	struct class *class;
	struct bh1745 *als;
	unsigned int id;
	int ret;

	als = devm_kzalloc(dev, sizeof(*als), GFP_KERNEL);
	if (!als)
		return -ENOMEM;
	als->dev = dev;
	als->poll_ms = BH1745_PERIOD_MS;
	mutex_init(&als->lock);
	INIT_DELAYED_WORK(&als->work, bh1745_poll);
	ret = bh1745_calibration_read(dev, 0, 0, &als->calibration);
	if (ret)
		return ret;
	als->regmap = devm_regmap_init_i2c(client, &bh1745_regmap_config);
	if (IS_ERR(als->regmap))
		return PTR_ERR(als->regmap);

	als->supplies[0].supply = "vdd";
	als->supplies[1].supply = "vio";
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(als->supplies), als->supplies);
	if (ret)
		return ret;
	ret = regulator_bulk_enable(ARRAY_SIZE(als->supplies), als->supplies);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, bh1745_regulators_off, als);
	if (ret)
		return ret;
	usleep_range(5000, 6000);

	ret = regmap_read(als->regmap, BH1745_SYSTEM_CONTROL, &id);
	if (ret)
		return ret;
	if ((id & GENMASK(5, 0)) != BH1745_PART_ID)
		return -ENODEV;
	ret = regmap_multi_reg_write(als->regmap, bh1745_initial_config,
				     ARRAY_SIZE(bh1745_initial_config));
	if (ret)
		return ret;

	als->input = devm_input_allocate_device(dev);
	if (!als->input)
		return -ENOMEM;
	als->input->name = "light";
	als->input->id.bustype = BUS_I2C;
	input_set_capability(als->input, EV_REL, REL_X);
	ret = input_register_device(als->input);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, bh1745_stop, als);
	if (ret)
		return ret;

	class = class_create(THIS_MODULE, "light");
	if (IS_ERR(class))
		return PTR_ERR(class);
	ret = devm_add_action_or_reset(dev, bh1745_class_destroy, class);
	if (ret)
		return ret;
	control = device_create_with_groups(class, NULL, 0, als, bh1745_groups,
					    "light");
	if (IS_ERR(control))
		return PTR_ERR(control);
	i2c_set_clientdata(client, als);
	return devm_add_action_or_reset(dev, bh1745_control_unregister, control);
}

static int __maybe_unused bh1745_suspend(struct device *dev)
{
	struct bh1745 *als = dev_get_drvdata(dev);
	int ret = 0;

	mutex_lock(&als->lock);
	if (als->enabled)
		ret = bh1745_measure(als, false);
	if (!ret) {
		als->suspended = true;
		als->valid = false;
		cancel_delayed_work(&als->work);
	}
	mutex_unlock(&als->lock);
	return ret;
}

static int __maybe_unused bh1745_resume(struct device *dev)
{
	struct bh1745 *als = dev_get_drvdata(dev);
	int ret = 0;

	mutex_lock(&als->lock);
	if (als->enabled)
		ret = bh1745_measure(als, true);
	if (!ret) {
		als->suspended = false;
		if (als->enabled)
			mod_delayed_work(system_freezable_wq, &als->work,
					 msecs_to_jiffies(BH1745_PERIOD_MS));
	}
	mutex_unlock(&als->lock);
	return ret;
}

static SIMPLE_DEV_PM_OPS(bh1745_pm_ops, bh1745_suspend, bh1745_resume);

static const struct of_device_id bh1745_of_match[] = {
	{ .compatible = "rohm,bh1745" },
	{ }
};
MODULE_DEVICE_TABLE(of, bh1745_of_match);

static struct i2c_driver bh1745_driver = {
	.driver = {
		.name = "bh1745",
		.of_match_table = bh1745_of_match,
		.pm = &bh1745_pm_ops,
	},
	.probe_new = bh1745_probe,
};
module_i2c_driver(bh1745_driver);

MODULE_DESCRIPTION("ROHM BH1745 ambient light and color sensor");
MODULE_LICENSE("GPL");
