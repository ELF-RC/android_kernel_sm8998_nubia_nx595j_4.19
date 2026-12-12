// SPDX-License-Identifier: GPL-2.0-only
/*
 * Nubia NX595J NeoCharge direct charger.
 *
 * Register definitions and handoff sequence from the Nubia WP502x driver and
 * the NX595J V3.32 factory device tree.
 */
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pm_wakeup.h>
#include <linux/pmic-voter.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/workqueue.h>

#define WP502X_MODE_REG			0x00
#define WP502X_CURRENT_REG		0x01
#define WP502X_MAX_CURRENT_REG		0x03
#define WP502X_FLOAT_VOLTAGE_REG	0x07
#define WP502X_STATE_REG		0x0a

#define WP502X_NORMAL			0x55
#define WP502X_IDENTIFY			0xa5
#define WP502X_DIRECT			0xaa
#define WP502X_RECOVERING		0x100
#define WP502X_FLOAT_4400_MV		0x8c
#define WP502X_FLOAT_UV			4400000
#define WP502X_CURRENT_STEP_UA		100000
#define WP502X_MIN_CURRENT_UA		2000000
#define WP502X_IDENTIFY_MS		4500
#define WP502X_MONITOR_MS		1000
#define WP502X_VOTER			"WP502X_VOTER"

struct wp502x {
	struct device *dev;
	struct regmap *regs;
	struct gpio_desc *enable;
	struct gpio_desc *ready;
	struct power_supply *usb;
	struct power_supply *battery;
	struct power_supply *gauge;
	struct power_supply *psy;
	struct votable *pd_disallowed;
	struct votable *hvdcp_disabled;
	struct votable *apsd_disabled;
	struct votable *usb_icl;
	struct votable *parallel_disabled;
	struct votable *float_voltage;
	struct notifier_block notifier;
	struct delayed_work work;
	struct mutex lock;
	unsigned long deadline;
	unsigned int mode;
	int current_ua;
	u32 max_current_ua;
	int irq;
	bool online;
	bool tried;
	bool running;
};

static int wp502x_read_supply(struct power_supply *psy,
			      enum power_supply_property property)
{
	union power_supply_propval value;
	int ret = power_supply_get_property(psy, property, &value);

	return ret ? ret : value.intval;
}

static int wp502x_write_checked(struct wp502x *chip, unsigned int reg,
			       unsigned int value)
{
	unsigned int readback;
	int ret;

	ret = regmap_write(chip->regs, reg, value);
	if (ret)
		return ret;
	ret = regmap_read(chip->regs, reg, &readback);
	if (ret)
		return ret;
	return readback == value ? 0 : -EIO;
}

static int wp502x_set_mode(struct wp502x *chip, unsigned int mode)
{
	int ret;

	ret = gpiod_direction_output(chip->enable, mode != WP502X_NORMAL);
	if (ret)
		return ret;
	usleep_range(10000, 11000);
	return wp502x_write_checked(chip, WP502X_MODE_REG, mode);
}

static int wp502x_current_limit(struct wp502x *chip)
{
	int temperature, voltage, soc, limit, usb_limit;

	if (wp502x_read_supply(chip->usb, POWER_SUPPLY_PROP_PD_ACTIVE) != 0 ||
	    wp502x_read_supply(chip->usb, POWER_SUPPLY_PROP_PR_SWAP) != 0 ||
	    wp502x_read_supply(chip->usb, POWER_SUPPLY_PROP_TYPEC_MODE) !=
				POWER_SUPPLY_TYPEC_SOURCE_DEFAULT ||
	    wp502x_read_supply(chip->battery, POWER_SUPPLY_PROP_INPUT_SUSPEND) != 0 ||
	    wp502x_read_supply(chip->battery, POWER_SUPPLY_PROP_PRESENT) != 1 ||
	    wp502x_read_supply(chip->battery, POWER_SUPPLY_PROP_CHARGING_ENABLED) != 1 ||
	    wp502x_read_supply(chip->battery, POWER_SUPPLY_PROP_HEALTH) !=
				POWER_SUPPLY_HEALTH_GOOD ||
	    get_effective_result(chip->float_voltage) < WP502X_FLOAT_UV)
		return 0;

	voltage = wp502x_read_supply(chip->usb, POWER_SUPPLY_PROP_VOLTAGE_NOW);
	if (voltage < 4200000 || voltage > 5500000)
		return 0;

	temperature = wp502x_read_supply(chip->battery, POWER_SUPPLY_PROP_TEMP);
	soc = wp502x_read_supply(chip->gauge, POWER_SUPPLY_PROP_CAPACITY);
	voltage = wp502x_read_supply(chip->battery, POWER_SUPPLY_PROP_VOLTAGE_NOW);
	if (temperature < 100 || temperature >= 440 || soc < 0 || soc >= 85 ||
	    voltage < 3800000 || voltage >= WP502X_FLOAT_UV)
		return 0;

	limit = wp502x_read_supply(chip->battery,
				   POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT);
	/* Keep connector and explicit input limits when PMI8998 is suspended. */
	usb_limit = get_client_vote(chip->usb_icl, "CTM_VOTER");
	if (usb_limit >= 0)
		limit = min(limit, usb_limit);
	usb_limit = get_client_vote(chip->usb_icl, "USER_VOTER");
	if (usb_limit >= 0)
		limit = min(limit, usb_limit);
	if (limit < WP502X_MIN_CURRENT_UA)
		return 0;
	return rounddown(min_t(int, limit, chip->max_current_ua),
			 WP502X_CURRENT_STEP_UA);
}

static void wp502x_notify(struct wp502x *chip)
{
	power_supply_changed(chip->psy);
	power_supply_changed(chip->battery);
	power_supply_changed(chip->usb);
}

static int wp502x_return_to_pmi(struct wp502x *chip, bool rerun_detection)
{
	union power_supply_propval rerun = { .intval = 1 };
	int gpio_ret, ret;

	WRITE_ONCE(chip->online, false);
	gpio_ret = gpiod_direction_output(chip->enable, 0);
	usleep_range(10000, 11000);
	ret = wp502x_write_checked(chip, WP502X_MODE_REG, WP502X_NORMAL);
	if (gpio_ret && ret) {
		dev_err_ratelimited(chip->dev, "Failed to switch off direct charging: %d/%d\n",
				    gpio_ret, ret);
		chip->mode = WP502X_RECOVERING;
		return ret;
	}

	chip->mode = WP502X_NORMAL;
	vote(chip->usb_icl, WP502X_VOTER, false, 0);
	vote(chip->parallel_disabled, WP502X_VOTER, false, 0);
	vote(chip->apsd_disabled, WP502X_VOTER, false, 0);
	vote(chip->hvdcp_disabled, WP502X_VOTER, false, 0);
	vote(chip->pd_disallowed, WP502X_VOTER, false, 0);
	if (rerun_detection)
		power_supply_set_property(chip->usb, POWER_SUPPLY_PROP_APSD_RERUN,
					  &rerun);
	pm_relax(chip->dev);
	wp502x_notify(chip);
	return 0;
}

static int wp502x_identify(struct wp502x *chip, int limit)
{
	int ret;

	chip->tried = true;
	pm_stay_awake(chip->dev);
	ret = vote(chip->pd_disallowed, WP502X_VOTER, true, 0);
	if (ret)
		return ret;
	ret = vote(chip->hvdcp_disabled, WP502X_VOTER, true, 0);
	if (ret)
		return ret;
	if (wp502x_read_supply(chip->usb, POWER_SUPPLY_PROP_PD_ACTIVE) != 0)
		return -EBUSY;

	ret = wp502x_write_checked(chip, WP502X_CURRENT_REG,
				   limit / WP502X_CURRENT_STEP_UA);
	if (ret)
		return ret;
	ret = wp502x_set_mode(chip, WP502X_IDENTIFY);
	if (ret)
		return ret;

	WRITE_ONCE(chip->current_ua, limit);
	chip->mode = WP502X_IDENTIFY;
	chip->deadline = jiffies + msecs_to_jiffies(WP502X_IDENTIFY_MS);
	return 0;
}

static int wp502x_start_direct(struct wp502x *chip)
{
	int ret;

	ret = vote(chip->apsd_disabled, WP502X_VOTER, true, 0);
	if (ret)
		return ret;
	ret = vote(chip->parallel_disabled, WP502X_VOTER, true, 0);
	if (ret)
		return ret;
	ret = vote(chip->usb_icl, WP502X_VOTER, true, 0);
	if (ret)
		return ret;
	ret = wp502x_set_mode(chip, WP502X_DIRECT);
	if (ret)
		return ret;

	chip->mode = WP502X_DIRECT;
	chip->deadline = jiffies + msecs_to_jiffies(WP502X_MONITOR_MS);
	return 0;
}

static void wp502x_monitor(struct work_struct *work)
{
	struct wp502x *chip = container_of(to_delayed_work(work), struct wp502x, work);
	int present, ready, limit, ret;
	unsigned int state;

	mutex_lock(&chip->lock);
	if (!READ_ONCE(chip->running))
		goto unlock;

	present = wp502x_read_supply(chip->usb, POWER_SUPPLY_PROP_PRESENT);
	if (!present)
		chip->tried = false;
	if (chip->mode == WP502X_NORMAL &&
	    (present != 1 || chip->tried ||
	     wp502x_read_supply(chip->usb, POWER_SUPPLY_PROP_REAL_TYPE) !=
						POWER_SUPPLY_TYPE_USB_DCP))
		goto unlock;
	limit = present == 1 ? wp502x_current_limit(chip) : 0;

	switch (chip->mode) {
	case WP502X_NORMAL:
		if (!limit)
			goto unlock;
		if (wp502x_identify(chip, limit))
			goto fallback;
		break;
	case WP502X_IDENTIFY:
		if (!limit || limit < chip->current_ua)
			goto fallback;
		ready = gpiod_get_value_cansleep(chip->ready);
		ret = regmap_read(chip->regs, WP502X_STATE_REG, &state);
		if (ready < 0 || ret)
			goto fallback;
		if (ready && state == WP502X_IDENTIFY &&
		    wp502x_read_supply(chip->gauge, POWER_SUPPLY_PROP_CURRENT_NOW) >= 1200000) {
			if (wp502x_start_direct(chip))
				goto fallback;
		} else if (time_after_eq(jiffies, chip->deadline)) {
			goto fallback;
		}
		break;
	case WP502X_DIRECT:
		if (!limit || gpiod_get_value_cansleep(chip->ready) != 1)
			goto fallback;
		if (limit < chip->current_ua) {
			ret = wp502x_write_checked(chip, WP502X_CURRENT_REG,
						   limit / WP502X_CURRENT_STEP_UA);
			if (ret)
				goto fallback;
			WRITE_ONCE(chip->current_ua, limit);
		}
		if (!READ_ONCE(chip->online) && time_before(jiffies, chip->deadline))
			break;
		if (regmap_read(chip->regs, WP502X_STATE_REG, &state) ||
		    state != WP502X_DIRECT ||
		    wp502x_read_supply(chip->gauge, POWER_SUPPLY_PROP_CURRENT_NOW) < 1200000)
			goto fallback;
		if (!READ_ONCE(chip->online)) {
			WRITE_ONCE(chip->online, true);
			dev_info(chip->dev, "NeoCharge enabled at %d mA battery current limit\n",
				 chip->current_ua / 1000);
			wp502x_notify(chip);
		}
		break;
	case WP502X_RECOVERING:
		goto fallback;
	}

schedule:
	if (READ_ONCE(chip->running))
		queue_delayed_work(system_wq, &chip->work,
				   msecs_to_jiffies(WP502X_MONITOR_MS));
	goto unlock;

fallback:
	if (wp502x_return_to_pmi(chip, present == 1))
		goto schedule;
unlock:
	mutex_unlock(&chip->lock);
}

static void wp502x_schedule(struct wp502x *chip)
{
	if (READ_ONCE(chip->running))
		mod_delayed_work(system_wq, &chip->work, 0);
}

static int wp502x_supply_changed(struct notifier_block *notifier,
				  unsigned long event, void *data)
{
	struct wp502x *chip = container_of(notifier, struct wp502x, notifier);

	if (event == PSY_EVENT_PROP_CHANGED &&
	    (data == chip->usb || data == chip->battery || data == chip->gauge))
		wp502x_schedule(chip);
	return NOTIFY_DONE;
}

static irqreturn_t wp502x_ready_irq(int irq, void *data)
{
	wp502x_schedule(data);
	return IRQ_HANDLED;
}

static int wp502x_get_property(struct power_supply *psy,
			       enum power_supply_property property,
			       union power_supply_propval *value)
{
	struct wp502x *chip = power_supply_get_drvdata(psy);

	switch (property) {
	case POWER_SUPPLY_PROP_ONLINE:
		value->intval = READ_ONCE(chip->online);
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX:
		value->intval = READ_ONCE(chip->current_ua);
		break;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		if (!READ_ONCE(chip->online)) {
			value->intval = 0;
			break;
		}
		return power_supply_get_property(chip->gauge, property, value);
	default:
		return -EINVAL;
	}
	return 0;
}

static int wp502x_set_property(struct power_supply *psy,
			       enum power_supply_property property,
			       const union power_supply_propval *value)
{
	struct wp502x *chip = power_supply_get_drvdata(psy);
	int present, rc = 0;

	if (property != POWER_SUPPLY_PROP_INPUT_SUSPEND || !value->intval)
		return -EINVAL;

	mutex_lock(&chip->lock);
	if (READ_ONCE(chip->running) && chip->mode != WP502X_NORMAL) {
		present = wp502x_read_supply(chip->usb, POWER_SUPPLY_PROP_PRESENT);
		rc = wp502x_return_to_pmi(chip, present == 1);
		if (!rc)
			chip->tried = false;
	}
	mutex_unlock(&chip->lock);
	return rc;
}

static enum power_supply_property wp502x_properties[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX,
	POWER_SUPPLY_PROP_CURRENT_NOW,
};

static const struct power_supply_desc wp502x_supply = {
	.name = "neo-charger",
	.type = POWER_SUPPLY_TYPE_UNKNOWN,
	.properties = wp502x_properties,
	.num_properties = ARRAY_SIZE(wp502x_properties),
	.get_property = wp502x_get_property,
	.set_property = wp502x_set_property,
};

static void wp502x_put_supply(void *supply)
{
	power_supply_put(supply);
}

static int wp502x_find_supplies(struct wp502x *chip)
{
	struct device *dev = chip->dev;
	int ret;

	chip->usb = power_supply_get_by_name("usb");
	if (!chip->usb)
		return -EPROBE_DEFER;
	ret = devm_add_action_or_reset(dev, wp502x_put_supply, chip->usb);
	if (ret)
		return ret;
	if (!device_link_add(dev, chip->usb->dev.parent,
			     DL_FLAG_AUTOREMOVE_CONSUMER))
		return -EINVAL;

	chip->battery = power_supply_get_by_name("battery");
	if (!chip->battery)
		return -EPROBE_DEFER;
	ret = devm_add_action_or_reset(dev, wp502x_put_supply, chip->battery);
	if (ret)
		return ret;

	chip->gauge = devm_power_supply_get_by_phandle(dev, "fuel-gauge");
	if (IS_ERR(chip->gauge))
		return PTR_ERR(chip->gauge);
	if (!chip->gauge)
		return -EPROBE_DEFER;
	if (!device_link_add(dev, chip->gauge->dev.parent,
			     DL_FLAG_AUTOREMOVE_CONSUMER))
		return -EINVAL;

	chip->pd_disallowed = find_votable("PD_DISALLOWED_INDIRECT");
	chip->hvdcp_disabled = find_votable("HVDCP_DISABLE_INDIRECT");
	chip->apsd_disabled = find_votable("APSD_DISABLE");
	chip->usb_icl = find_votable("USB_ICL");
	chip->parallel_disabled = find_votable("PL_DISABLE");
	chip->float_voltage = find_votable("FV");
	if (!chip->pd_disallowed || !chip->hvdcp_disabled || !chip->apsd_disabled ||
	    !chip->usb_icl || !chip->parallel_disabled || !chip->float_voltage)
		return -EPROBE_DEFER;

	return 0;
}

static void wp502x_disable_vref(void *supply)
{
	regulator_disable(supply);
}

static const struct regmap_config wp502x_regmap = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = WP502X_STATE_REG,
};

static int wp502x_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct power_supply_config config = { .of_node = dev->of_node };
	struct regulator *vref;
	struct wp502x *chip;
	unsigned int value;
	int ret;

	chip = devm_kzalloc(dev, sizeof(*chip), GFP_KERNEL);
	if (!chip)
		return -ENOMEM;
	chip->dev = dev;
	chip->mode = WP502X_NORMAL;
	mutex_init(&chip->lock);
	INIT_DELAYED_WORK(&chip->work, wp502x_monitor);

	ret = of_property_read_u32(dev->of_node, "constant-charge-current-max-microamp",
				   &chip->max_current_ua);
	if (ret)
		return ret;
	ret = wp502x_find_supplies(chip);
	if (ret)
		return ret;

	chip->enable = devm_gpiod_get(dev, "enable", GPIOD_OUT_LOW);
	if (IS_ERR(chip->enable))
		return PTR_ERR(chip->enable);
	chip->ready = devm_gpiod_get(dev, "ready", GPIOD_IN);
	if (IS_ERR(chip->ready))
		return PTR_ERR(chip->ready);
	vref = devm_regulator_get(dev, "vref");
	if (IS_ERR(vref))
		return PTR_ERR(vref);
	ret = regulator_enable(vref);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, wp502x_disable_vref, vref);
	if (ret)
		return ret;

	chip->regs = devm_regmap_init_i2c(client, &wp502x_regmap);
	if (IS_ERR(chip->regs))
		return PTR_ERR(chip->regs);
	ret = regmap_read(chip->regs, WP502X_FLOAT_VOLTAGE_REG, &value);
	if (ret)
		return ret;
	if (value != WP502X_FLOAT_4400_MV)
		return -EINVAL;
	ret = regmap_read(chip->regs, WP502X_MAX_CURRENT_REG, &value);
	if (ret)
		return ret;
	chip->max_current_ua = min(chip->max_current_ua,
				   value * WP502X_CURRENT_STEP_UA);
	if (chip->max_current_ua < WP502X_MIN_CURRENT_UA)
		return -EINVAL;
	ret = wp502x_set_mode(chip, WP502X_NORMAL);
	if (ret)
		return ret;

	config.drv_data = chip;
	chip->psy = devm_power_supply_register(dev, &wp502x_supply, &config);
	if (IS_ERR(chip->psy))
		return PTR_ERR(chip->psy);
	chip->irq = gpiod_to_irq(chip->ready);
	if (chip->irq < 0)
		return chip->irq;
	ret = devm_request_threaded_irq(dev, chip->irq, NULL, wp502x_ready_irq,
				       IRQF_ONESHOT | IRQF_TRIGGER_RISING |
				       IRQF_TRIGGER_FALLING, "wp502x-ready", chip);
	if (ret)
		return ret;
	chip->notifier.notifier_call = wp502x_supply_changed;
	ret = power_supply_reg_notifier(&chip->notifier);
	if (ret)
		return ret;

	i2c_set_clientdata(client, chip);
	device_init_wakeup(dev, true);
	WRITE_ONCE(chip->running, true);
	wp502x_schedule(chip);
	dev_info(dev, "WP502x ready; battery current limited to %u mA\n",
		 chip->max_current_ua / 1000);
	return 0;
}

static void wp502x_shutdown(struct i2c_client *client)
{
	struct wp502x *chip = i2c_get_clientdata(client);

	if (!READ_ONCE(chip->running))
		return;
	WRITE_ONCE(chip->running, false);
	disable_irq(chip->irq);
	power_supply_unreg_notifier(&chip->notifier);
	cancel_delayed_work_sync(&chip->work);
	mutex_lock(&chip->lock);
	if (chip->mode != WP502X_NORMAL)
		wp502x_return_to_pmi(chip, false);
	mutex_unlock(&chip->lock);
	device_init_wakeup(chip->dev, false);
}

static int wp502x_remove(struct i2c_client *client)
{
	wp502x_shutdown(client);
	return 0;
}

static const struct of_device_id wp502x_of_match[] = {
	{ .compatible = "nubia,nx595j-wp502x" },
	{ }
};
MODULE_DEVICE_TABLE(of, wp502x_of_match);

static struct i2c_driver wp502x_driver = {
	.driver = {
		.name = "nx595j-wp502x",
		.of_match_table = wp502x_of_match,
	},
	.probe_new = wp502x_probe,
	.remove = wp502x_remove,
	.shutdown = wp502x_shutdown,
};
module_i2c_driver(wp502x_driver);

MODULE_DESCRIPTION("Nubia NX595J WP502x NeoCharge driver");
MODULE_LICENSE("GPL");
