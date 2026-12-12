// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2018-2019, The Linux Foundation. All rights reserved.
 */

#include <linux/bitops.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/init.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/leds.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/nvmem-consumer.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/pwm.h>
#include <linux/regmap.h>
#include <linux/types.h>
#include <linux/workqueue.h>

#define TRILED_REG_TYPE			0x04
#define TRILED_REG_SUBTYPE		0x05
#define TRILED_REG_SRC_SEL		0x45
#define TRILED_REG_EN_CTL		0x46
#define TRILED_SRC_MASK			GENMASK(1, 0)
#define TRILED_SRC_VPH			1

/* TRILED_REG_EN_CTL */
#define TRILED_EN_CTL_MASK		GENMASK(7, 5)
#define TRILED_EN_CTL_MAX_BIT		7

#define TRILED_TYPE			0x19
#define TRILED_SUBTYPE_LED3H0L12	0x02
#define TRILED_SUBTYPE_LED2H0L12	0x03
#define TRILED_SUBTYPE_LED1H2L12	0x04

#define TRILED_NUM_MAX			3

#define PWM_PERIOD_DEFAULT_NS		1000000

#define NUBIA_RED			0x30
#define NUBIA_GREEN			0x40
#define NUBIA_UNUSED_OUTPUT		0x10
#define NUBIA_RAMP_ENTRIES		21
#define NUBIA_MAX_FADE_CODE		5

enum nubia_led_mode {
	NUBIA_LED_CLOSED = 0,
	NUBIA_LED_ON = 1,
	NUBIA_LED_OFF = 2,
	NUBIA_LED_AUTO = 3,
	NUBIA_LED_ONCE = 6,
	NUBIA_LED_CUSTOM = 7,
};

struct nubia_led_channel {
	struct qpnp_led_dev *led;
	struct delayed_work stop;
	unsigned long expires;
	bool once;
	u64 duty[NUBIA_RAMP_ENTRIES];
	/* The PWM core installs a pattern when its pointer changes. */
	struct pwm_output_pattern patterns[2];
};

struct nubia_led_settings {
	struct mutex lock;
	struct qpnp_led_dev *outputs[2];
	unsigned int channel;
	unsigned int min_grade;
	unsigned int max_grade;
	unsigned int fade;
	unsigned int hold_on;
	unsigned int hold_off;
	unsigned int mode;
};

struct pwm_setting {
	u64	pre_period_ns;
	u64	period_ns;
	u64	duty_ns;
	struct pwm_output_pattern *pattern;
};

struct led_setting {
	u64			on_ms;
	u64			off_ms;
	enum led_brightness	brightness;
	bool			blink;
	bool			breath;
};

struct qpnp_led_dev {
	struct led_classdev	cdev;
	struct pwm_device	*pwm_dev;
	struct pwm_setting	pwm_setting;
	struct led_setting	led_setting;
	struct qpnp_tri_led_chip	*chip;
	struct mutex		lock;
	const char		*label;
	const char		*default_trigger;
	struct nubia_led_channel *nubia;
	u8			id;
	bool			blinking;
	bool			breathing;
};

struct qpnp_tri_led_chip {
	struct device		*dev;
	struct regmap		*regmap;
	struct qpnp_led_dev	*leds;
	struct nvmem_device	*pbs_nvmem;
	struct nubia_led_settings *nubia;
	struct mutex		bus_lock;
	int			num_leds;
	u16			reg_base;
	u8			subtype;
	u8			bitmap;
};

static int qpnp_tri_led_read(struct qpnp_tri_led_chip *chip, u16 addr, u8 *val)
{
	int rc;
	unsigned int tmp;

	mutex_lock(&chip->bus_lock);
	rc = regmap_read(chip->regmap, chip->reg_base + addr, &tmp);
	if (rc < 0)
		dev_err(chip->dev, "Read addr 0x%x failed, rc=%d\n", addr, rc);
	else
		*val = (u8)tmp;
	mutex_unlock(&chip->bus_lock);

	return rc;
}

static int qpnp_tri_led_masked_write(struct qpnp_tri_led_chip *chip,
				u16 addr, u8 mask, u8 val)
{
	int rc;

	mutex_lock(&chip->bus_lock);
	rc = regmap_update_bits(chip->regmap, chip->reg_base + addr, mask, val);
	if (rc < 0)
		dev_err(chip->dev, "Update addr 0x%x to val 0x%x with mask 0x%x failed, rc=%d\n",
					addr, val, mask, rc);
	mutex_unlock(&chip->bus_lock);

	return rc;
}

static int __tri_led_config_pwm(struct qpnp_led_dev *led,
				struct pwm_setting *pwm)
{
	struct pwm_state pstate;
	int rc;

	pwm_get_state(led->pwm_dev, &pstate);
	pstate.enabled = !!(pwm->duty_ns != 0);
	pstate.period = pwm->period_ns;
	pstate.duty_cycle = pwm->duty_ns;
	pstate.output_type = led->led_setting.breath ?
		PWM_OUTPUT_MODULATED : PWM_OUTPUT_FIXED;
	pstate.output_pattern = led->led_setting.breath ? pwm->pattern : NULL;
	rc = pwm_apply_state(led->pwm_dev, &pstate);

	if (rc < 0)
		dev_err(led->chip->dev, "Apply PWM state for %s led failed, rc=%d\n",
					led->cdev.name, rc);

	return rc;
}

#define PBS_ENABLE	1
#define PBS_DISABLE	2
#define PBS_ARG		0x42
#define PBS_TRIG_CLR	0xE6
#define PBS_TRIG_SET	0xE5
static int __tri_led_set(struct qpnp_led_dev *led)
{
	int rc = 0;
	u8 val = 0, mask = 0, pbs_val;
	u8 prev_bitmap;

	rc = __tri_led_config_pwm(led, &led->pwm_setting);
	if (rc < 0) {
		dev_err(led->chip->dev, "Configure PWM for %s led failed, rc=%d\n",
					led->cdev.name, rc);
		return rc;
	}

	mask |= 1 << (TRILED_EN_CTL_MAX_BIT - led->id);

	if (led->pwm_setting.duty_ns == 0)
		val = 0;
	else
		val = mask;

	if (led->chip->subtype == TRILED_SUBTYPE_LED2H0L12 &&
		led->chip->pbs_nvmem) {
		/*
		 * Control BOB_CONFIG_EXT_CTRL2_FORCE_EN for HR_LED through
		 * PBS trigger. PBS trigger for enable happens if any one of
		 * LEDs are turned on. PBS trigger for disable happens only
		 * if both LEDs are turned off.
		 */

		prev_bitmap = led->chip->bitmap;
		if (val)
			led->chip->bitmap |= (1 << led->id);
		else
			led->chip->bitmap &= ~(1 << led->id);

		if (!(led->chip->bitmap & prev_bitmap)) {
			pbs_val = led->chip->bitmap ? PBS_ENABLE : PBS_DISABLE;
			rc = nvmem_device_write(led->chip->pbs_nvmem, PBS_ARG,
				1, &pbs_val);
			if (rc < 0) {
				dev_err(led->chip->dev, "Couldn't set PBS_ARG, rc=%d\n",
					rc);
				return rc;
			}

			pbs_val = 1;
			rc = nvmem_device_write(led->chip->pbs_nvmem,
				PBS_TRIG_CLR, 1, &pbs_val);
			if (rc < 0) {
				dev_err(led->chip->dev, "Couldn't set PBS_TRIG_CLR, rc=%d\n",
					rc);
				return rc;
			}

			pbs_val = 1;
			rc = nvmem_device_write(led->chip->pbs_nvmem,
				PBS_TRIG_SET, 1, &pbs_val);
			if (rc < 0) {
				dev_err(led->chip->dev, "Couldn't set PBS_TRIG_SET, rc=%d\n",
					rc);
				return rc;
			}
		}
	}

	rc = qpnp_tri_led_masked_write(led->chip, TRILED_REG_EN_CTL,
							mask, val);
	if (rc < 0)
		dev_err(led->chip->dev, "Update addr 0x%x failed, rc=%d\n",
					TRILED_REG_EN_CTL, rc);

	return rc;
}

static int qpnp_tri_led_set(struct qpnp_led_dev *led)
{
	u64 on_ms, off_ms, period_ns, duty_ns;
	enum led_brightness brightness = led->led_setting.brightness;
	int rc = 0;

	if (led->led_setting.blink) {
		on_ms = led->led_setting.on_ms;
		off_ms = led->led_setting.off_ms;

		duty_ns = on_ms * NSEC_PER_MSEC;
		period_ns = (on_ms + off_ms) * NSEC_PER_MSEC;

		if (period_ns < duty_ns && duty_ns != 0)
			period_ns = duty_ns + 1;
	} else {
		/* Use initial period if no blinking is required */
		period_ns = led->pwm_setting.pre_period_ns;

		if (brightness == LED_OFF)
			duty_ns = 0;

		duty_ns = period_ns * brightness;
		do_div(duty_ns, LED_FULL);

		if (period_ns < duty_ns && duty_ns != 0)
			period_ns = duty_ns + 1;
	}
	dev_dbg(led->chip->dev, "PWM settings for %s led: period = %lluns, duty = %lluns\n",
				led->cdev.name, period_ns, duty_ns);

	led->pwm_setting.duty_ns = duty_ns;
	led->pwm_setting.period_ns = period_ns;

	rc = __tri_led_set(led);
	if (rc < 0) {
		dev_err(led->chip->dev, "__tri_led_set %s failed, rc=%d\n",
				led->cdev.name, rc);
		return rc;
	}

	if (led->led_setting.blink) {
		led->cdev.brightness = LED_FULL;
		led->blinking = true;
		led->breathing = false;
	} else if (led->led_setting.breath) {
		led->cdev.brightness = LED_FULL;
		led->blinking = false;
		led->breathing = true;
	} else {
		led->cdev.brightness = led->led_setting.brightness;
		led->blinking = false;
		led->breathing = false;
	}

	return rc;
}

static void nubia_led_cancel_once(struct qpnp_led_dev *led)
{
	if (!led->nubia)
		return;
	led->nubia->once = false;
	cancel_delayed_work(&led->nubia->stop);
}

static int qpnp_tri_led_set_brightness(struct led_classdev *led_cdev,
		enum led_brightness brightness)
{
	struct qpnp_led_dev *led =
		container_of(led_cdev, struct qpnp_led_dev, cdev);
	int rc = 0;

	mutex_lock(&led->lock);
	nubia_led_cancel_once(led);
	if (brightness > LED_FULL)
		brightness = LED_FULL;

	if (brightness == led->led_setting.brightness &&
			!led->blinking && !led->breathing) {
		mutex_unlock(&led->lock);
		return 0;
	}

	led->led_setting.brightness = brightness;
	if (!!brightness)
		led->led_setting.off_ms = 0;
	else
		led->led_setting.on_ms = 0;
	led->led_setting.blink = false;
	led->led_setting.breath = false;

	rc = qpnp_tri_led_set(led);
	if (rc)
		dev_err(led->chip->dev, "Set led failed for %s, rc=%d\n",
				led->label, rc);

	mutex_unlock(&led->lock);

	return rc;
}

static enum led_brightness qpnp_tri_led_get_brightness(
			struct led_classdev *led_cdev)
{
	return led_cdev->brightness;
}

static int qpnp_tri_led_set_blink(struct led_classdev *led_cdev,
		unsigned long *on_ms, unsigned long *off_ms)
{
	struct qpnp_led_dev *led =
		container_of(led_cdev, struct qpnp_led_dev, cdev);
	int rc = 0;

	cancel_work_sync(&led_cdev->set_brightness_work);

	mutex_lock(&led->lock);
	nubia_led_cancel_once(led);
	if (led->blinking && *on_ms == led->led_setting.on_ms &&
			*off_ms == led->led_setting.off_ms) {
		dev_dbg(led_cdev->dev, "Ignore, on/off setting is not changed: on %lums, off %lums\n",
						*on_ms, *off_ms);
		mutex_unlock(&led->lock);
		return 0;
	}

	if (*on_ms == 0) {
		led->led_setting.blink = false;
		led->led_setting.breath = false;
		led->led_setting.brightness = LED_OFF;
	} else if (*off_ms == 0) {
		led->led_setting.blink = false;
		led->led_setting.breath = false;
		led->led_setting.brightness = led->cdev.brightness;
	} else {
		led->led_setting.on_ms = *on_ms;
		led->led_setting.off_ms = *off_ms;
		led->led_setting.blink = true;
		led->led_setting.breath = false;
	}

	rc = qpnp_tri_led_set(led);
	if (rc)
		dev_err(led->chip->dev, "Set led failed for %s, rc=%d\n",
				led->label, rc);

	mutex_unlock(&led->lock);
	return rc;
}

static int nubia_led_set_steady(struct qpnp_led_dev *led, unsigned int grade)
{
	led->led_setting = (struct led_setting) { .brightness = grade };
	led->pwm_setting.pattern = NULL;

	return qpnp_tri_led_set(led);
}

static void nubia_led_stop(struct work_struct *work)
{
	struct nubia_led_channel *channel =
		container_of(to_delayed_work(work), struct nubia_led_channel, stop);
	struct qpnp_led_dev *led = channel->led;
	unsigned long now;

	mutex_lock(&led->lock);
	if (channel->once) {
		now = jiffies;
		if (time_before(now, channel->expires)) {
			mod_delayed_work(system_wq, &channel->stop,
					 channel->expires - now);
		} else {
			channel->once = false;
			nubia_led_set_steady(led, LED_OFF);
		}
	}
	mutex_unlock(&led->lock);
}

static unsigned int nubia_fade_ms(unsigned int code)
{
	return code ? 400U << (code - 1) : 0;
}

static int nubia_led_breathe(struct qpnp_led_dev *led,
			    unsigned int low, unsigned int high,
			    unsigned int fade, unsigned int on,
			    unsigned int off, bool once)
{
	struct nubia_led_channel *channel = led->nubia;
	struct pwm_output_pattern *pattern;
	struct pwm_state state;
	u64 period = led->pwm_setting.pre_period_ns;
	unsigned int step, i, level, elapsed, duration = fade * 2 + on + off;
	int ret;

	nubia_led_cancel_once(led);
	if (!high || !duration)
		return nubia_led_set_steady(led, high);

	/* Set the carrier period and stop the old LUT before rewriting it. */
	ret = nubia_led_set_steady(led, LED_OFF);
	if (ret)
		return ret;
	pwm_get_state(led->pwm_dev, &state);
	pattern = &channel->patterns[state.output_pattern == &channel->patterns[0]];
	step = DIV_ROUND_UP(duration, NUBIA_RAMP_ENTRIES);
	low = min(low, high);
	for (i = 0; i < NUBIA_RAMP_ENTRIES; i++) {
		elapsed = i * step;
		if (elapsed < fade)
			level = low + DIV_ROUND_CLOSEST((high - low) * elapsed, fade);
		else if (elapsed < fade + on)
			level = high;
		else if (elapsed < 2 * fade + on)
			level = low + DIV_ROUND_CLOSEST((high - low) *
					(2 * fade + on - elapsed), fade);
		else
			level = low;
		channel->duty[i] = DIV_ROUND_UP_ULL(period * level, LED_FULL);
	}
	pattern->duty_pattern = channel->duty;
	pattern->num_entries = NUBIA_RAMP_ENTRIES;
	pattern->cycles_per_duty =
			DIV_ROUND_UP_ULL((u64)step * NSEC_PER_MSEC, period);

	led->pwm_setting.pattern = pattern;
	led->led_setting.brightness = high;
	led->led_setting.breath = true;
	ret = qpnp_tri_led_set(led);
	if (ret) {
		nubia_led_set_steady(led, LED_OFF);
		return ret;
	}
	if (once) {
		unsigned long delay = msecs_to_jiffies(step * NUBIA_RAMP_ENTRIES);

		channel->once = true;
		channel->expires = jiffies + delay;
		mod_delayed_work(system_wq, &channel->stop, delay);
	}
	return 0;
}

static struct nubia_led_settings *nubia_led_get_settings(struct device *dev)
{
	struct led_classdev *cdev = dev_get_drvdata(dev);
	struct qpnp_led_dev *led = container_of(cdev, struct qpnp_led_dev, cdev);

	return led->chip->nubia;
}

static ssize_t outn_show(struct device *dev, struct device_attribute *attr,
			 char *buf)
{
	struct nubia_led_settings *settings = nubia_led_get_settings(dev);

	return sprintf(buf, "%u\n", READ_ONCE(settings->channel));
}

static ssize_t outn_store(struct device *dev, struct device_attribute *attr,
			  const char *buf, size_t count)
{
	struct nubia_led_settings *settings = nubia_led_get_settings(dev);
	unsigned int channel;
	int ret = kstrtouint(buf, 10, &channel);

	if (ret)
		return ret;
	if (channel != NUBIA_RED && channel != NUBIA_GREEN &&
	    channel != NUBIA_UNUSED_OUTPUT)
		return -EINVAL;
	mutex_lock(&settings->lock);
	settings->channel = channel;
	mutex_unlock(&settings->lock);
	return count;
}

static ssize_t grade_parameter_show(struct device *dev,
				    struct device_attribute *attr, char *buf)
{
	struct nubia_led_settings *settings = nubia_led_get_settings(dev);
	ssize_t len;

	mutex_lock(&settings->lock);
	len = sprintf(buf, "%u %u\n", settings->min_grade, settings->max_grade);
	mutex_unlock(&settings->lock);
	return len;
}

static ssize_t grade_parameter_store(struct device *dev,
				     struct device_attribute *attr,
				     const char *buf, size_t count)
{
	struct nubia_led_settings *settings = nubia_led_get_settings(dev);
	unsigned int low, high;
	char extra;

	if (sscanf(buf, "%u %u %c", &low, &high, &extra) != 2 ||
	    low > LED_FULL || high > LED_FULL)
		return -EINVAL;
	mutex_lock(&settings->lock);
	settings->min_grade = low;
	settings->max_grade = high;
	mutex_unlock(&settings->lock);
	return count;
}

static ssize_t fade_parameter_show(struct device *dev,
				   struct device_attribute *attr, char *buf)
{
	struct nubia_led_settings *settings = nubia_led_get_settings(dev);
	ssize_t len;

	mutex_lock(&settings->lock);
	len = sprintf(buf, "%u %u %u\n", settings->fade, settings->hold_on,
		      settings->hold_off);
	mutex_unlock(&settings->lock);
	return len;
}

static ssize_t fade_parameter_store(struct device *dev,
				    struct device_attribute *attr,
				    const char *buf, size_t count)
{
	struct nubia_led_settings *settings = nubia_led_get_settings(dev);
	unsigned int fade, on, off;
	char extra;

	if (sscanf(buf, "%u %u %u %c", &fade, &on, &off, &extra) != 3 ||
	    max(fade, max(on, off)) > NUBIA_MAX_FADE_CODE)
		return -EINVAL;
	mutex_lock(&settings->lock);
	settings->fade = fade;
	settings->hold_on = on;
	settings->hold_off = off;
	mutex_unlock(&settings->lock);
	return count;
}

static ssize_t blink_mode_show(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	struct nubia_led_settings *settings = nubia_led_get_settings(dev);

	return sprintf(buf, "%u\n", READ_ONCE(settings->mode));
}

static ssize_t blink_mode_store(struct device *dev,
				 struct device_attribute *attr,
				 const char *buf, size_t count)
{
	struct nubia_led_settings *settings = nubia_led_get_settings(dev);
	struct qpnp_led_dev *led, *other;
	unsigned int mode, grade, index;
	int ret = kstrtouint(buf, 10, &mode);

	if (ret)
		return ret;
	if (mode > NUBIA_LED_AUTO && mode != NUBIA_LED_ONCE &&
	    mode != NUBIA_LED_CUSTOM)
		return -EINVAL;
	mutex_lock(&settings->lock);
	/* The HAL also clears an output that is not wired on this board. */
	if (settings->channel == NUBIA_UNUSED_OUTPUT)
		goto out;
	index = settings->channel == NUBIA_GREEN;
	led = settings->outputs[index];
	if (mode != NUBIA_LED_CLOSED && mode != NUBIA_LED_OFF) {
		/* Keep the two colours exclusive on the Android interface. */
		other = settings->outputs[!index];
		cancel_work_sync(&other->cdev.set_brightness_work);
		ret = qpnp_tri_led_set_brightness(&other->cdev, LED_OFF);
		if (ret)
			goto out;
	}
	cancel_work_sync(&led->cdev.set_brightness_work);
	mutex_lock(&led->lock);
	switch (mode) {
	case NUBIA_LED_CLOSED:
	case NUBIA_LED_OFF:
		nubia_led_cancel_once(led);
		ret = nubia_led_set_steady(led, LED_OFF);
		break;
	case NUBIA_LED_ON:
		nubia_led_cancel_once(led);
		grade = settings->min_grade;
		if (grade)
			grade = min(grade + 10, (unsigned int)LED_FULL);
		ret = nubia_led_set_steady(led, grade);
		break;
	case NUBIA_LED_AUTO:
		ret = nubia_led_breathe(led, settings->min_grade, 100,
					nubia_fade_ms(3), 0, nubia_fade_ms(4),
					false);
		break;
	case NUBIA_LED_ONCE:
	case NUBIA_LED_CUSTOM:
		grade = mode == NUBIA_LED_ONCE ? 70 : settings->max_grade;
		ret = nubia_led_breathe(led, settings->min_grade, grade,
					nubia_fade_ms(settings->fade),
					nubia_fade_ms(settings->hold_on),
					nubia_fade_ms(settings->hold_off),
					mode == NUBIA_LED_ONCE);
		break;
	default:
		ret = -EINVAL;
	}
	mutex_unlock(&led->lock);
out:
	if (!ret)
		settings->mode = mode;
	mutex_unlock(&settings->lock);
	return ret ? ret : count;
}

static ssize_t breath_show(struct device *dev, struct device_attribute *attr,
							char *buf)
{
	struct led_classdev *led_cdev = dev_get_drvdata(dev);
	struct qpnp_led_dev *led =
		container_of(led_cdev, struct qpnp_led_dev, cdev);

	return snprintf(buf, PAGE_SIZE, "%d\n", led->led_setting.breath);
}

static ssize_t breath_store(struct device *dev, struct device_attribute *attr,
						const char *buf, size_t count)
{
	int rc;
	bool breath;
	struct led_classdev *led_cdev = dev_get_drvdata(dev);
	struct qpnp_led_dev *led =
		container_of(led_cdev, struct qpnp_led_dev, cdev);

	rc = kstrtobool(buf, &breath);
	if (rc < 0)
		return rc;

	cancel_work_sync(&led_cdev->set_brightness_work);

	mutex_lock(&led->lock);
	if (led->nubia) {
		if (breath)
			rc = nubia_led_breathe(led, 0, LED_FULL, 1000, 0, 0, false);
		else {
			nubia_led_cancel_once(led);
			if (led->breathing)
				rc = nubia_led_set_steady(led, LED_OFF);
		}
		goto unlock;
	}
	if (led->breathing == breath)
		goto unlock;

	led->led_setting.blink = false;
	led->led_setting.breath = breath;
	led->led_setting.brightness = breath ? LED_FULL : LED_OFF;
	rc = qpnp_tri_led_set(led);
	if (rc < 0)
		dev_err(led->chip->dev, "Set led failed for %s, rc=%d\n",
				led->label, rc);

unlock:
	mutex_unlock(&led->lock);
	return (rc < 0) ? rc : count;
}

static DEVICE_ATTR_RW(breath);
static struct attribute *breath_attrs[] = {
	&dev_attr_breath.attr,
	NULL
};

static const struct attribute_group breath_group = {
	.attrs = breath_attrs,
};

static const struct attribute_group *breath_groups[] = {
	&breath_group,
	NULL
};

static DEVICE_ATTR_RW(outn);
static DEVICE_ATTR_RW(grade_parameter);
static DEVICE_ATTR_RW(fade_parameter);
static DEVICE_ATTR_RW(blink_mode);

static struct attribute *nubia_led_attrs[] = {
	&dev_attr_outn.attr,
	&dev_attr_grade_parameter.attr,
	&dev_attr_fade_parameter.attr,
	&dev_attr_blink_mode.attr,
	NULL
};

static const struct attribute_group nubia_led_group = {
	.attrs = nubia_led_attrs,
};

static const struct attribute_group *nubia_led_groups[] = {
	&breath_group,
	&nubia_led_group,
	NULL
};

static void nubia_led_cancel_work(void *data)
{
	struct nubia_led_channel *channel = data;

	cancel_delayed_work_sync(&channel->stop);
}

static int nubia_led_init(struct qpnp_tri_led_chip *chip)
{
	struct nubia_led_settings *settings;
	struct qpnp_led_dev *led;
	unsigned int i;
	int ret;

	if (chip->num_leds != 2)
		return -EINVAL;
	settings = devm_kzalloc(chip->dev, sizeof(*settings), GFP_KERNEL);
	if (!settings)
		return -ENOMEM;
	mutex_init(&settings->lock);
	settings->channel = NUBIA_RED;
	settings->max_grade = 100;
	settings->fade = 3;
	settings->hold_off = 4;
	chip->nubia = settings;

	for (i = 0; i < chip->num_leds; i++) {
		led = &chip->leds[i];
		if (led->id >= ARRAY_SIZE(settings->outputs) ||
		    settings->outputs[led->id] ||
		    !(pwm_get_output_type_supported(led->pwm_dev) & PWM_OUTPUT_MODULATED))
			return -EINVAL;
		led->nubia = devm_kzalloc(chip->dev, sizeof(*led->nubia), GFP_KERNEL);
		if (!led->nubia)
			return -ENOMEM;
		led->nubia->led = led;
		INIT_DELAYED_WORK(&led->nubia->stop, nubia_led_stop);
		ret = devm_add_action_or_reset(chip->dev, nubia_led_cancel_work,
					       led->nubia);
		if (ret)
			return ret;
		settings->outputs[led->id] = led;
	}

	/* Select VPH as the indicator supply, as in the factory kernel. */
	ret = qpnp_tri_led_masked_write(chip, TRILED_REG_EN_CTL,
				       TRILED_EN_CTL_MASK, 0);
	if (ret)
		return ret;
	return qpnp_tri_led_masked_write(chip, TRILED_REG_SRC_SEL,
					TRILED_SRC_MASK, TRILED_SRC_VPH);
}

static int qpnp_tri_led_register(struct qpnp_tri_led_chip *chip)
{
	struct qpnp_led_dev *led;
	int rc, i;

	for (i = 0; i < chip->num_leds; i++)
		mutex_init(&chip->leds[i].lock);
	for (i = 0; i < chip->num_leds; i++) {
		/* The compatibility files on red also operate on green. */
		if (chip->nubia)
			led = chip->nubia->outputs[chip->num_leds - 1 - i];
		else
			led = &chip->leds[i];
		led->cdev.name = led->label;
		led->cdev.max_brightness = LED_FULL;
		led->cdev.brightness_set_blocking = qpnp_tri_led_set_brightness;
		led->cdev.brightness_get = qpnp_tri_led_get_brightness;
		led->cdev.blink_set = qpnp_tri_led_set_blink;
		led->cdev.default_trigger = led->default_trigger;
		led->cdev.brightness = LED_OFF;
		if (chip->nubia && led->id == 0)
			led->cdev.groups = nubia_led_groups;
		else if (pwm_get_output_type_supported(led->pwm_dev) & PWM_OUTPUT_MODULATED)
			led->cdev.groups = breath_groups;

		rc = devm_led_classdev_register(chip->dev, &led->cdev);
		if (rc < 0) {
			dev_err(chip->dev, "%s led class device registering failed, rc=%d\n",
							led->label, rc);
			return rc;
		}
		if (chip->nubia && led->id == 0) {
			rc = devm_device_add_class_alias(chip->dev, led->cdev.dev,
							 "red");
			if (rc && rc != -EEXIST)
				dev_warn(chip->dev, "Could not add red LED alias: %d\n", rc);
		}
	}

	return 0;
}

static int qpnp_tri_led_hw_init(struct qpnp_tri_led_chip *chip)
{
	int rc = 0;
	u8 val;

	rc = qpnp_tri_led_read(chip, TRILED_REG_TYPE, &val);
	if (rc < 0) {
		dev_err(chip->dev, "Read REG_TYPE failed, rc=%d\n", rc);
		return rc;
	}

	if (val != TRILED_TYPE) {
		dev_err(chip->dev, "invalid subtype(%d)\n", val);
		return -ENODEV;
	}

	rc = qpnp_tri_led_read(chip, TRILED_REG_SUBTYPE, &val);
	if (rc < 0) {
		dev_err(chip->dev, "Read REG_SUBTYPE failed, rc=%d\n", rc);
		return rc;
	}

	chip->subtype = val;

	return 0;
}

static int qpnp_tri_led_parse_dt(struct qpnp_tri_led_chip *chip)
{
	struct device_node *node = chip->dev->of_node, *child_node;
	struct qpnp_led_dev *led;
	struct pwm_args pargs;
	const __be32 *addr;
	int rc = 0, id, i = 0;

	addr = of_get_address(chip->dev->of_node, 0, NULL, NULL);
	if (!addr) {
		dev_err(chip->dev, "Getting address failed\n");
		return -EINVAL;
	}
	chip->reg_base = be32_to_cpu(addr[0]);

	chip->num_leds = of_get_available_child_count(node);
	if (chip->num_leds == 0) {
		dev_err(chip->dev, "No led child node defined\n");
		return -ENODEV;
	}

	if (chip->num_leds > TRILED_NUM_MAX) {
		dev_err(chip->dev, "can't support %d leds(max %d)\n",
				chip->num_leds, TRILED_NUM_MAX);
		return -EINVAL;
	}

	if (of_find_property(chip->dev->of_node, "nvmem", NULL)) {
		chip->pbs_nvmem = devm_nvmem_device_get(chip->dev, "pbs_sdam");
		if (IS_ERR_OR_NULL(chip->pbs_nvmem)) {
			rc = PTR_ERR(chip->pbs_nvmem);
			if (rc != -EPROBE_DEFER) {
				dev_err(chip->dev, "Couldn't get nvmem device, rc=%d\n",
					rc);
				return -ENODEV;
			}
			chip->pbs_nvmem = NULL;
			return rc;
		}
	}

	chip->leds = devm_kcalloc(chip->dev, chip->num_leds,
			sizeof(struct qpnp_led_dev), GFP_KERNEL);
	if (!chip->leds)
		return -ENOMEM;

	for_each_available_child_of_node(node, child_node) {
		rc = of_property_read_u32(child_node, "led-sources", &id);
		if (rc) {
			dev_err(chip->dev, "Get led-sources failed, rc=%d\n",
							rc);
			return rc;
		}

		if (id >= TRILED_NUM_MAX) {
			dev_err(chip->dev, "only support 0~%d current source\n",
					TRILED_NUM_MAX - 1);
			return -EINVAL;
		}

		led = &chip->leds[i++];
		led->chip = chip;
		led->id = id;
		led->label =
			of_get_property(child_node, "label", NULL) ? :
							child_node->name;

		led->pwm_dev =
			devm_of_pwm_get(chip->dev, child_node, NULL);
		if (IS_ERR(led->pwm_dev)) {
			rc = PTR_ERR(led->pwm_dev);
			if (rc != -EPROBE_DEFER)
				dev_err(chip->dev, "Get pwm device for %s led failed, rc=%d\n",
							led->label, rc);
			return rc;
		}

		pwm_get_args(led->pwm_dev, &pargs);
		if (pargs.period == 0)
			led->pwm_setting.pre_period_ns = PWM_PERIOD_DEFAULT_NS;
		else
			led->pwm_setting.pre_period_ns = pargs.period;

		led->default_trigger = of_get_property(child_node,
				"linux,default-trigger", NULL);
	}

	return rc;
}

static int qpnp_tri_led_probe(struct platform_device *pdev)
{
	struct qpnp_tri_led_chip *chip;
	int rc = 0;

	chip = devm_kzalloc(&pdev->dev, sizeof(*chip), GFP_KERNEL);
	if (!chip)
		return -ENOMEM;

	chip->dev = &pdev->dev;
	chip->regmap = dev_get_regmap(chip->dev->parent, NULL);
	if (!chip->regmap) {
		dev_err(chip->dev, "Getting regmap failed\n");
		return -EINVAL;
	}

	rc = qpnp_tri_led_parse_dt(chip);
	if (rc < 0) {
		dev_err(chip->dev, "Devicetree properties parsing failed, rc=%d\n",
								rc);
		return rc;
	}

	mutex_init(&chip->bus_lock);

	rc = qpnp_tri_led_hw_init(chip);
	if (rc) {
		dev_err(chip->dev, "HW initialization failed, rc=%d\n", rc);
		return rc;
	}

	if (of_device_is_compatible(chip->dev->of_node, "nubia,nx595j-tri-led")) {
		rc = nubia_led_init(chip);
		if (rc)
			return rc;
	}

	rc = qpnp_tri_led_register(chip);
	if (rc < 0) {
		dev_err(chip->dev, "Registering LED class devices failed, rc=%d\n",
								rc);
		return rc;
	}

	dev_dbg(chip->dev, "Tri-led module with subtype 0x%x is detected\n",
					chip->subtype);
	return 0;
}

static const struct of_device_id qpnp_tri_led_of_match[] = {
	{ .compatible = "qcom,tri-led",},
	{ },
};

static struct platform_driver qpnp_tri_led_driver = {
	.driver		= {
		.name		= "qcom,tri-led",
		.of_match_table	= qpnp_tri_led_of_match,
	},
	.probe		= qpnp_tri_led_probe,
};
module_platform_driver(qpnp_tri_led_driver);

MODULE_DESCRIPTION("QTI TRI_LED driver");
MODULE_LICENSE("GPL v2");
MODULE_ALIAS("leds:qpnp-tri-led");
