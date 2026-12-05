// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Broadcom BCM2079x transport for the Android NFC HAL.
 * Based on the Nubia BCM2079x driver, copyright (C) 2012 Broadcom.
 */

#include <linux/clk.h>
#include <linux/fs.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/kref.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pinctrl/consumer.h>
#include <linux/pm_wakeirq.h>
#include <linux/poll.h>
#include <linux/slab.h>
#include <linux/uaccess.h>

#define BCM2079X_MAX_TRANSFER	780

/* Commands used by the Broadcom Android NFC HAL. */
#define BCMNFC_POWER_CTL	_IO(0xfa, 1)
#define BCMNFC_READ_FULL_PACKET	_IO(0xfa, 3)
#define BCMNFC_WAKE_CTL		_IO(0xfa, 5)
#define BCMNFC_READ_MULTI_PACKETS _IO(0xfa, 6)
#define BCMNFC_READ_MODE	_IO(0xfa, 8)
#define BCMNFC_RAW_PACKET	1

struct bcm2079x {
	struct i2c_client *client;
	struct gpio_desc *enable;
	struct gpio_desc *wake;
	struct clk *ref_clk;
	struct miscdevice misc;
	struct mutex lock;
	struct kref refs;
	wait_queue_head_t read_wait;
	atomic_t ready;
	unsigned int users;
	bool powered;
	bool removed;
	u8 buf[BCM2079X_MAX_TRANSFER];
};

static void bcm2079x_free(struct kref *ref)
{
	kfree(container_of(ref, struct bcm2079x, refs));
}

static void bcm2079x_put(void *data)
{
	struct bcm2079x *nfc = data;

	kref_put(&nfc->refs, bcm2079x_free);
}

static void bcm2079x_power(struct bcm2079x *nfc, bool on)
{
	if (on == nfc->powered)
		return;

	if (on) {
		atomic_set(&nfc->ready, 0);
		WRITE_ONCE(nfc->powered, true);
		gpiod_set_value_cansleep(nfc->enable, 1);
	} else {
		WRITE_ONCE(nfc->powered, false);
		gpiod_set_value_cansleep(nfc->enable, 0);
		atomic_set(&nfc->ready, 0);
	}
}

static irqreturn_t bcm2079x_irq(int irq, void *data)
{
	struct bcm2079x *nfc = data;

	if (READ_ONCE(nfc->powered)) {
		atomic_inc(&nfc->ready);
		pm_wakeup_event(&nfc->client->dev, 1000);
		wake_up_interruptible(&nfc->read_wait);
	}
	return IRQ_HANDLED;
}

static __poll_t bcm2079x_poll(struct file *file, poll_table *wait)
{
	struct bcm2079x *nfc = file->private_data;
	__poll_t events = 0;

	poll_wait(file, &nfc->read_wait, wait);
	mutex_lock(&nfc->lock);
	if (nfc->removed)
		events = EPOLLHUP | EPOLLERR;
	else if (nfc->powered && atomic_read(&nfc->ready))
		events = EPOLLIN | EPOLLRDNORM;
	mutex_unlock(&nfc->lock);

	return events;
}

static ssize_t bcm2079x_read(struct file *file, char __user *buf,
			    size_t count, loff_t *pos)
{
	struct bcm2079x *nfc = file->private_data;
	int ret;

	count = min(count, sizeof(nfc->buf));
	if (!count)
		return 0;

	mutex_lock(&nfc->lock);
	if (nfc->removed || !nfc->powered) {
		ret = -ENODEV;
		goto out;
	}
	atomic_add_unless(&nfc->ready, -1, 0);
	ret = i2c_master_recv(nfc->client, nfc->buf, count);
	if (ret >= 0 && ret != count)
		ret = -EIO;
	if (ret > 0 && copy_to_user(buf, nfc->buf, ret))
		ret = -EFAULT;
out:
	mutex_unlock(&nfc->lock);
	return ret;
}

static ssize_t bcm2079x_write(struct file *file, const char __user *buf,
			     size_t count, loff_t *pos)
{
	struct bcm2079x *nfc = file->private_data;
	int ret;

	if (count > sizeof(nfc->buf))
		return -EMSGSIZE;
	if (!count)
		return 0;

	mutex_lock(&nfc->lock);
	if (nfc->removed || !nfc->powered) {
		ret = -ENODEV;
		goto out;
	}
	if (copy_from_user(nfc->buf, buf, count)) {
		ret = -EFAULT;
		goto out;
	}
	ret = i2c_master_send(nfc->client, nfc->buf, count);
	if (ret >= 0 && ret != count)
		ret = -EIO;
out:
	mutex_unlock(&nfc->lock);
	return ret;
}

static long bcm2079x_ioctl(struct file *file, unsigned int cmd,
			   unsigned long arg)
{
	struct bcm2079x *nfc = file->private_data;
	int ret = 0;

	mutex_lock(&nfc->lock);
	if (nfc->removed) {
		ret = -ENODEV;
		goto out;
	}

	switch (cmd) {
	case BCMNFC_POWER_CTL:
		if (arg > 1)
			ret = -EINVAL;
		else
			bcm2079x_power(nfc, arg);
		break;
	case BCMNFC_WAKE_CTL:
		if (arg > 1)
			ret = -EINVAL;
		else
			gpiod_set_value_cansleep(nfc->wake, arg);
		break;
	case BCMNFC_READ_FULL_PACKET:
	case BCMNFC_READ_MULTI_PACKETS:
		/* The raw transport always reads the caller's requested size. */
		break;
	case BCMNFC_READ_MODE:
		ret = BCMNFC_RAW_PACKET;
		break;
	default:
		ret = -ENOTTY;
		break;
	}
out:
	mutex_unlock(&nfc->lock);
	return ret;
}

static int bcm2079x_open(struct inode *inode, struct file *file)
{
	struct bcm2079x *nfc = container_of(file->private_data,
					   struct bcm2079x, misc);
	int ret = 0;

	mutex_lock(&nfc->lock);
	if (!nfc->users) {
		/*
		 * Keep the pin-controlled reference clock available during the
		 * HAL's power sequence, including when it pulses enable low.
		 */
		ret = clk_prepare_enable(nfc->ref_clk);
		if (ret)
			goto out;
	}
	nfc->users++;
	kref_get(&nfc->refs);
	file->private_data = nfc;
	ret = nonseekable_open(inode, file);
out:
	mutex_unlock(&nfc->lock);
	return ret;
}

static int bcm2079x_close(struct inode *inode, struct file *file)
{
	struct bcm2079x *nfc = file->private_data;

	mutex_lock(&nfc->lock);
	if (!--nfc->users && !nfc->removed) {
		bcm2079x_power(nfc, false);
		gpiod_set_value_cansleep(nfc->wake, 0);
		clk_disable_unprepare(nfc->ref_clk);
	}
	mutex_unlock(&nfc->lock);
	bcm2079x_put(nfc);
	return 0;
}

static const struct file_operations bcm2079x_fops = {
	.owner = THIS_MODULE,
	.open = bcm2079x_open,
	.release = bcm2079x_close,
	.read = bcm2079x_read,
	.write = bcm2079x_write,
	.poll = bcm2079x_poll,
	.unlocked_ioctl = bcm2079x_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl = bcm2079x_ioctl,
#endif
	.llseek = no_llseek,
};

static void bcm2079x_clear_wake(void *data)
{
	struct device *dev = data;

	dev_pm_clear_wake_irq(dev);
	device_init_wakeup(dev, false);
}

static int bcm2079x_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct gpio_desc *clock_request, *irq_gpio;
	struct pinctrl *pins;
	struct bcm2079x *nfc;
	int ret;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C))
		return -EOPNOTSUPP;

	nfc = kzalloc(sizeof(*nfc), GFP_KERNEL);
	if (!nfc)
		return -ENOMEM;
	kref_init(&nfc->refs);
	ret = devm_add_action_or_reset(dev, bcm2079x_put, nfc);
	if (ret)
		return ret;
	nfc->client = client;
	mutex_init(&nfc->lock);
	init_waitqueue_head(&nfc->read_wait);
	atomic_set(&nfc->ready, 0);

	pins = devm_pinctrl_get_select(dev, "bcm2079x_pin_active");
	if (IS_ERR(pins))
		return PTR_ERR(pins);
	nfc->ref_clk = devm_clk_get(dev, "ref_clk");
	if (IS_ERR(nfc->ref_clk))
		return PTR_ERR(nfc->ref_clk);
	clock_request = devm_gpiod_get_from_of_node(dev, dev->of_node,
			"broadcom,clk-gpio", 0, GPIOD_IN, "nfc-clock-request");
	if (IS_ERR(clock_request))
		return PTR_ERR(clock_request);
	nfc->enable = devm_gpiod_get_from_of_node(dev, dev->of_node,
			"broadcom,en-gpio", 0, GPIOD_OUT_LOW, "nfc-enable");
	if (IS_ERR(nfc->enable))
		return PTR_ERR(nfc->enable);
	nfc->wake = devm_gpiod_get_from_of_node(dev, dev->of_node,
			"broadcom,wake-gpio", 0, GPIOD_OUT_LOW, "nfc-wake");
	if (IS_ERR(nfc->wake))
		return PTR_ERR(nfc->wake);
	irq_gpio = devm_gpiod_get_from_of_node(dev, dev->of_node,
			"broadcom,irq-gpio", 0, GPIOD_IN, "nfc-irq");
	if (IS_ERR(irq_gpio))
		return PTR_ERR(irq_gpio);
	if (client->irq <= 0)
		return -EINVAL;

	ret = devm_request_irq(dev, client->irq, bcm2079x_irq,
			       IRQF_TRIGGER_RISING, "bcm2079x", nfc);
	if (ret)
		return ret;
	ret = device_init_wakeup(dev, true);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, bcm2079x_clear_wake, dev);
	if (ret)
		return ret;
	ret = dev_pm_set_wake_irq(dev, client->irq);
	if (ret)
		return ret;

	nfc->misc.minor = MISC_DYNAMIC_MINOR;
	nfc->misc.name = "bcm2079x";
	nfc->misc.fops = &bcm2079x_fops;
	nfc->misc.parent = dev;
	nfc->misc.mode = 0600;
	i2c_set_clientdata(client, nfc);
	return misc_register(&nfc->misc);
}

static int bcm2079x_remove(struct i2c_client *client)
{
	struct bcm2079x *nfc = i2c_get_clientdata(client);

	misc_deregister(&nfc->misc);
	mutex_lock(&nfc->lock);
	nfc->removed = true;
	bcm2079x_power(nfc, false);
	gpiod_set_value_cansleep(nfc->wake, 0);
	if (nfc->users)
		clk_disable_unprepare(nfc->ref_clk);
	mutex_unlock(&nfc->lock);
	wake_up_interruptible(&nfc->read_wait);
	return 0;
}

static const struct of_device_id bcm2079x_of_match[] = {
	{ .compatible = "broadcom,bcm2079x_nfc" },
	{ }
};
MODULE_DEVICE_TABLE(of, bcm2079x_of_match);

static struct i2c_driver bcm2079x_driver = {
	.driver = {
		.name = "bcm2079x-i2c",
		.of_match_table = bcm2079x_of_match,
	},
	.probe_new = bcm2079x_probe,
	.remove = bcm2079x_remove,
};
module_i2c_driver(bcm2079x_driver);

MODULE_DESCRIPTION("Broadcom BCM2079x I2C NFC transport");
MODULE_LICENSE("GPL");
