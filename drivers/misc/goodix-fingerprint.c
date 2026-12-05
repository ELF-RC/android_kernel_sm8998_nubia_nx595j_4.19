// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Goodix fingerprint TEE interface
 * Copyright (C) 2016-2017 Goodix
 *
 * Based on the GF5228 platform driver from the Nubia NX595J kernel.
 */

#include <linux/capability.h>
#include <linux/cred.h>
#include <linux/delay.h>
#include <linux/fb.h>
#include <linux/fs.h>
#include <linux/gpio/consumer.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/kref.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pid.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeirq.h>
#include <linux/sched/signal.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <net/netlink.h>
#include <net/sock.h>

/* ABI used by the existing Goodix HAL. */
#define GOODIX_FP_NAME		"goodix_fp"
#define GOODIX_NETLINK_PROTOCOL	25
#define GOODIX_EVENT_SIZE	32
#define GOODIX_WAKE_MS		500

#define GOODIX_EVENT_IRQ		1
#define GOODIX_EVENT_SCREEN_OFF	2
#define GOODIX_EVENT_SCREEN_ON	3

struct goodix_fp_key {
	__u32 code;
	__u32 value;
};

struct goodix_fp_chip_info {
	__u8 vendor_id;
	__u8 mode;
	__u8 operation;
	__u8 reserved[5];
};

#define GOODIX_IOC_INIT		_IOR('g', 0, __u8)
#define GOODIX_IOC_EXIT		_IO('g', 1)
#define GOODIX_IOC_RESET	_IO('g', 2)
#define GOODIX_IOC_ENABLE_IRQ	_IO('g', 3)
#define GOODIX_IOC_DISABLE_IRQ	_IO('g', 4)
#define GOODIX_IOC_ENABLE_CLOCK	_IOW('g', 5, __u32)
#define GOODIX_IOC_DISABLE_CLOCK _IO('g', 6)
#define GOODIX_IOC_ENABLE_POWER	_IO('g', 7)
#define GOODIX_IOC_DISABLE_POWER _IO('g', 8)
#define GOODIX_IOC_KEY_EVENT	_IOW('g', 9, struct goodix_fp_key)
#define GOODIX_IOC_ENTER_SLEEP	_IO('g', 10)
#define GOODIX_IOC_GET_FW_INFO	_IOR('g', 11, __u8)
#define GOODIX_IOC_REMOVE	_IO('g', 12)
#define GOODIX_IOC_CHIP_INFO	_IOW('g', 13, struct goodix_fp_chip_info)
#define GOODIX_IOC_NAV_EVENT	_IOW('g', 14, __u32)

enum goodix_fp_key_code {
	GOODIX_KEY_HOME = 1,
	GOODIX_KEY_POWER,
	GOODIX_KEY_CAMERA = 5,
};

enum goodix_fp_nav_code {
	GOODIX_NAV_UP = 3,
	GOODIX_NAV_DOWN,
	GOODIX_NAV_LEFT,
	GOODIX_NAV_RIGHT,
	GOODIX_NAV_CLICK,
	GOODIX_NAV_HEAVY,
	GOODIX_NAV_LONG_PRESS,
	GOODIX_NAV_DOUBLE_CLICK,
};

static const unsigned short goodix_nav_keys[] = {
	[GOODIX_NAV_UP]			= KEY_UP,
	[GOODIX_NAV_DOWN]		= KEY_DOWN,
	[GOODIX_NAV_LEFT]		= KEY_LEFT,
	[GOODIX_NAV_RIGHT]		= KEY_RIGHT,
	[GOODIX_NAV_CLICK]		= KEY_VOLUMEDOWN,
	[GOODIX_NAV_HEAVY]		= KEY_CHAT,
	[GOODIX_NAV_LONG_PRESS]		= KEY_SEARCH,
	[GOODIX_NAV_DOUBLE_CLICK]	= KEY_VOLUMEUP,
};

struct goodix_fp {
	struct device *dev;
	struct miscdevice miscdev;
	struct kref refcount;
	struct mutex lock;
	struct gpio_desc *vdd;
	struct gpio_desc *vddio;
	struct gpio_desc *reset;
	struct input_dev *input;
	struct notifier_block fb_notifier;
	struct sock *netlink;
	spinlock_t event_lock;
	struct pid *owner;
	u32 portid;
	unsigned int users;
	int irq;
	bool irq_enabled;
	bool powered;
	bool removed;
};

static void goodix_fp_free(struct kref *ref)
{
	kfree(container_of(ref, struct goodix_fp, refcount));
}

static void goodix_fp_put(void *data)
{
	struct goodix_fp *fp = data;

	kref_put(&fp->refcount, goodix_fp_free);
}

static void goodix_fp_set_power(struct goodix_fp *fp, bool on)
{
	if (fp->powered == on)
		return;

	if (on) {
		gpiod_set_value_cansleep(fp->vdd, 1);
		gpiod_set_value_cansleep(fp->vddio, 1);
		usleep_range(10000, 12000);
		gpiod_set_value_cansleep(fp->reset, 1);
		WRITE_ONCE(fp->powered, true);
	} else {
		WRITE_ONCE(fp->powered, false);
		gpiod_set_value_cansleep(fp->reset, 0);
		gpiod_set_value_cansleep(fp->vdd, 0);
		gpiod_set_value_cansleep(fp->vddio, 0);
	}
}

static void goodix_fp_reset(struct goodix_fp *fp)
{
	gpiod_set_value_cansleep(fp->reset, 0);
	usleep_range(3000, 4000);
	gpiod_set_value_cansleep(fp->reset, 1);
	usleep_range(3000, 4000);
}

static void goodix_fp_set_irq(struct goodix_fp *fp, bool enable)
{
	if (fp->irq_enabled == enable)
		return;

	if (enable)
		enable_irq(fp->irq);
	else
		disable_irq(fp->irq);
	fp->irq_enabled = enable;
}

static void goodix_fp_receive(struct sk_buff *skb)
{
	struct goodix_fp *fp;
	u32 portid = NETLINK_CB(skb).portid;

	if (!portid || skb->len < NLMSG_HDRLEN)
		return;

	rcu_read_lock();
	fp = rcu_dereference_sk_user_data(skb->sk);
	if (fp) {
		/* Only the process holding the device can subscribe to events. */
		spin_lock_bh(&fp->event_lock);
		if (fp->owner == task_tgid(current))
			WRITE_ONCE(fp->portid, portid);
		spin_unlock_bh(&fp->event_lock);
	}
	rcu_read_unlock();
}

static void goodix_fp_notify(struct goodix_fp *fp, u8 event)
{
	struct nlmsghdr *hdr;
	struct sk_buff *skb;
	u8 *payload;
	u32 portid = READ_ONCE(fp->portid);

	if (!portid || !READ_ONCE(fp->powered))
		return;

	skb = nlmsg_new(GOODIX_EVENT_SIZE, GFP_KERNEL);
	if (!skb)
		return;

	hdr = nlmsg_put(skb, 0, 0, 0, GOODIX_EVENT_SIZE, 0);
	if (!hdr) {
		nlmsg_free(skb);
		return;
	}

	payload = nlmsg_data(hdr);
	memset(payload, 0, GOODIX_EVENT_SIZE);
	payload[0] = event;
	nlmsg_unicast(fp->netlink, skb, portid);
}

static irqreturn_t goodix_fp_irq(int irq, void *data)
{
	struct goodix_fp *fp = data;

	if (READ_ONCE(fp->powered)) {
		pm_wakeup_event(fp->dev, GOODIX_WAKE_MS);
		goodix_fp_notify(fp, GOODIX_EVENT_IRQ);
	}
	return IRQ_HANDLED;
}

static int goodix_fp_fb_event(struct notifier_block *nb, unsigned long event,
			      void *data)
{
	struct goodix_fp *fp = container_of(nb, struct goodix_fp, fb_notifier);
	struct fb_event *fb = data;
	int blank;

	if (event != FB_EARLY_EVENT_BLANK || !fb || !fb->data)
		return NOTIFY_DONE;
	if (fb->info && fb->info->node != 0)
		return NOTIFY_DONE;

	blank = *(int *)fb->data;
	if (blank == FB_BLANK_POWERDOWN)
		goodix_fp_notify(fp, GOODIX_EVENT_SCREEN_OFF);
	else if (blank == FB_BLANK_UNBLANK)
		goodix_fp_notify(fp, GOODIX_EVENT_SCREEN_ON);

	return NOTIFY_OK;
}

static void goodix_fp_key_click(struct input_dev *input, unsigned int code)
{
	input_report_key(input, code, 1);
	input_sync(input);
	input_report_key(input, code, 0);
	input_sync(input);
}

static long goodix_fp_ioctl(struct file *file, unsigned int cmd,
			   unsigned long arg)
{
	struct goodix_fp *fp = file->private_data;
	void __user *argp = (void __user *)arg;
	struct goodix_fp_chip_info info;
	struct goodix_fp_key key;
	u32 nav;
	int ret = 0;

	mutex_lock(&fp->lock);
	if (fp->removed) {
		ret = -ENODEV;
		goto out;
	}

	switch (cmd) {
	case GOODIX_IOC_INIT:
		ret = put_user(GOODIX_NETLINK_PROTOCOL, (__u8 __user *)argp);
		break;
	case GOODIX_IOC_RESET:
		if (fp->powered)
			goodix_fp_reset(fp);
		else
			ret = -ENODEV;
		break;
	case GOODIX_IOC_ENABLE_IRQ:
	case GOODIX_IOC_DISABLE_IRQ:
		goodix_fp_set_irq(fp, cmd == GOODIX_IOC_ENABLE_IRQ);
		break;
	case GOODIX_IOC_ENABLE_POWER:
	case GOODIX_IOC_DISABLE_POWER:
		goodix_fp_set_power(fp, cmd == GOODIX_IOC_ENABLE_POWER);
		break;
	case GOODIX_IOC_KEY_EVENT:
		if (copy_from_user(&key, argp, sizeof(key))) {
			ret = -EFAULT;
			break;
		}
		if (key.value > 1) {
			ret = -EINVAL;
			break;
		}
		if (key.code == GOODIX_KEY_HOME) {
			input_report_key(fp->input, KEY_HOME, key.value);
			input_sync(fp->input);
		} else if (key.value && key.code == GOODIX_KEY_POWER) {
			goodix_fp_key_click(fp->input, KEY_POWER);
		} else if (key.value && key.code == GOODIX_KEY_CAMERA) {
			goodix_fp_key_click(fp->input, KEY_CAMERA);
		}
		break;
	case GOODIX_IOC_NAV_EVENT:
		if (get_user(nav, (__u32 __user *)argp)) {
			ret = -EFAULT;
			break;
		}
		if (nav < ARRAY_SIZE(goodix_nav_keys) && goodix_nav_keys[nav])
			goodix_fp_key_click(fp->input, goodix_nav_keys[nav]);
		break;
	case GOODIX_IOC_CHIP_INFO:
		if (copy_from_user(&info, argp, sizeof(info)))
			ret = -EFAULT;
		else
			dev_dbg(fp->dev, "vendor %#x, mode %#x, operation %#x\n",
				info.vendor_id, info.mode, info.operation);
		break;
	case GOODIX_IOC_GET_FW_INFO:
		/* There is no normal-world firmware update on this board. */
		ret = put_user(0, (__u8 __user *)argp);
		break;
	case GOODIX_IOC_ENABLE_CLOCK:
	case GOODIX_IOC_DISABLE_CLOCK:
	case GOODIX_IOC_ENTER_SLEEP:
		/* SPI clocks and sensor sleep are controlled by the TEE. */
	case GOODIX_IOC_EXIT:
	case GOODIX_IOC_REMOVE:
		break;
	default:
		ret = -ENOTTY;
		break;
	}
out:
	mutex_unlock(&fp->lock);
	return ret;
}

static int goodix_fp_open(struct inode *inode, struct file *file)
{
	struct goodix_fp *fp = container_of(file->private_data,
					   struct goodix_fp, miscdev);
	int ret = 0;

	if (!uid_eq(current_fsuid(), inode->i_uid) && !capable(CAP_SYS_ADMIN))
		return -EACCES;

	mutex_lock(&fp->lock);
	if (fp->removed) {
		ret = -ENODEV;
	} else if (fp->users && fp->owner != task_tgid(current)) {
		ret = -EBUSY;
	} else {
		if (!fp->users) {
			spin_lock_bh(&fp->event_lock);
			fp->owner = get_pid(task_tgid(current));
			spin_unlock_bh(&fp->event_lock);
			goodix_fp_set_power(fp, true);
			goodix_fp_set_irq(fp, true);
			goodix_fp_reset(fp);
		}
		fp->users++;
		kref_get(&fp->refcount);
		file->private_data = fp;
		nonseekable_open(inode, file);
	}
	mutex_unlock(&fp->lock);

	return ret;
}

static void goodix_fp_stop(struct goodix_fp *fp)
{
	struct pid *owner;

	spin_lock_bh(&fp->event_lock);
	owner = fp->owner;
	fp->owner = NULL;
	WRITE_ONCE(fp->portid, 0);
	spin_unlock_bh(&fp->event_lock);
	put_pid(owner);
	goodix_fp_set_irq(fp, false);
	goodix_fp_set_power(fp, false);
}

static int goodix_fp_release(struct inode *inode, struct file *file)
{
	struct goodix_fp *fp = file->private_data;

	mutex_lock(&fp->lock);
	if (!--fp->users && !fp->removed)
		goodix_fp_stop(fp);
	mutex_unlock(&fp->lock);

	goodix_fp_put(fp);
	return 0;
}

static const struct file_operations goodix_fp_fops = {
	.owner = THIS_MODULE,
	.open = goodix_fp_open,
	.release = goodix_fp_release,
	.unlocked_ioctl = goodix_fp_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
	.llseek = no_llseek,
};

static struct gpio_desc *goodix_fp_get_gpio(struct device *dev,
					   const char *name,
					   enum gpiod_flags flags)
{
	struct gpio_desc *gpio;

	gpio = devm_gpiod_get_from_of_node(dev, dev->of_node, name, 0, flags,
					  GOODIX_FP_NAME);
	if (IS_ERR(gpio) && PTR_ERR(gpio) != -EPROBE_DEFER)
		dev_err(dev, "failed to acquire %s: %ld\n", name, PTR_ERR(gpio));
	return gpio;
}

static void goodix_fp_unregister_fb(void *data)
{
	struct goodix_fp *fp = data;

	fb_unregister_client(&fp->fb_notifier);
}

static void goodix_fp_release_netlink(void *data)
{
	struct goodix_fp *fp = data;

	rcu_assign_sk_user_data(fp->netlink, NULL);
	synchronize_rcu();
	netlink_kernel_release(fp->netlink);
}

static void goodix_fp_disable_wakeup(void *data)
{
	struct goodix_fp *fp = data;

	dev_pm_clear_wake_irq(fp->dev);
	device_init_wakeup(fp->dev, false);
}

static int goodix_fp_probe(struct platform_device *pdev)
{
	struct netlink_kernel_cfg cfg = { .input = goodix_fp_receive };
	struct device *dev = &pdev->dev;
	struct gpio_desc *irq_gpio;
	struct pinctrl *pinctrl;
	struct goodix_fp *fp;
	int ret, i;

	fp = kzalloc(sizeof(*fp), GFP_KERNEL);
	if (!fp)
		return -ENOMEM;

	kref_init(&fp->refcount);
	ret = devm_add_action_or_reset(dev, goodix_fp_put, fp);
	if (ret)
		return ret;

	fp->dev = dev;
	mutex_init(&fp->lock);
	spin_lock_init(&fp->event_lock);

	pinctrl = devm_pinctrl_get_select(dev, "gf_fp_active");
	if (IS_ERR(pinctrl))
		return PTR_ERR(pinctrl);

	fp->vdd = goodix_fp_get_gpio(dev, "goodix,gpio_pwr_vdd", GPIOD_OUT_LOW);
	if (IS_ERR(fp->vdd))
		return PTR_ERR(fp->vdd);
	fp->vddio = goodix_fp_get_gpio(dev, "goodix,gpio_pwr_vddio",
				      GPIOD_OUT_LOW);
	if (IS_ERR(fp->vddio))
		return PTR_ERR(fp->vddio);
	fp->reset = goodix_fp_get_gpio(dev, "goodix,gpio_reset", GPIOD_OUT_LOW);
	if (IS_ERR(fp->reset))
		return PTR_ERR(fp->reset);
	irq_gpio = goodix_fp_get_gpio(dev, "goodix,gpio_irq", GPIOD_IN);
	if (IS_ERR(irq_gpio))
		return PTR_ERR(irq_gpio);
	fp->irq = gpiod_to_irq(irq_gpio);
	if (fp->irq < 0)
		return fp->irq;

	fp->input = devm_input_allocate_device(dev);
	if (!fp->input)
		return -ENOMEM;

	fp->input->name = "qwerty";
	input_set_capability(fp->input, EV_KEY, KEY_HOME);
	input_set_capability(fp->input, EV_KEY, KEY_MENU);
	input_set_capability(fp->input, EV_KEY, KEY_BACK);
	input_set_capability(fp->input, EV_KEY, KEY_POWER);
	input_set_capability(fp->input, EV_KEY, KEY_CAMERA);
	for (i = 0; i < ARRAY_SIZE(goodix_nav_keys); i++)
		if (goodix_nav_keys[i])
			input_set_capability(fp->input, EV_KEY, goodix_nav_keys[i]);
	ret = input_register_device(fp->input);
	if (ret)
		return ret;

	fp->netlink = netlink_kernel_create(&init_net, GOODIX_NETLINK_PROTOCOL,
					   &cfg);
	if (!fp->netlink)
		return -EADDRINUSE;
	rcu_assign_sk_user_data(fp->netlink, fp);
	ret = devm_add_action_or_reset(dev, goodix_fp_release_netlink, fp);
	if (ret)
		return ret;

	ret = devm_request_threaded_irq(dev, fp->irq, NULL, goodix_fp_irq,
					IRQF_TRIGGER_RISING | IRQF_ONESHOT,
					GOODIX_FP_NAME, fp);
	if (ret)
		return ret;
	disable_irq(fp->irq);

	ret = device_init_wakeup(dev, true);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, goodix_fp_disable_wakeup, fp);
	if (ret)
		return ret;
	ret = dev_pm_set_wake_irq(dev, fp->irq);
	if (ret)
		return ret;

	fp->fb_notifier.notifier_call = goodix_fp_fb_event;
	ret = fb_register_client(&fp->fb_notifier);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, goodix_fp_unregister_fb, fp);
	if (ret)
		return ret;

	fp->miscdev.minor = MISC_DYNAMIC_MINOR;
	fp->miscdev.name = GOODIX_FP_NAME;
	fp->miscdev.fops = &goodix_fp_fops;
	fp->miscdev.parent = dev;
	fp->miscdev.mode = 0600;
	platform_set_drvdata(pdev, fp);
	return misc_register(&fp->miscdev);
}

static int goodix_fp_remove(struct platform_device *pdev)
{
	struct goodix_fp *fp = platform_get_drvdata(pdev);

	misc_deregister(&fp->miscdev);
	mutex_lock(&fp->lock);
	fp->removed = true;
	goodix_fp_stop(fp);
	mutex_unlock(&fp->lock);
	return 0;
}

static const struct of_device_id goodix_fp_match[] = {
	{ .compatible = "goodix,fingerprint" },
	{ }
};
MODULE_DEVICE_TABLE(of, goodix_fp_match);

static struct platform_driver goodix_fp_driver = {
	.probe = goodix_fp_probe,
	.remove = goodix_fp_remove,
	.driver = {
		.name = GOODIX_FP_NAME,
		.of_match_table = goodix_fp_match,
	},
};
module_platform_driver(goodix_fp_driver);

MODULE_DESCRIPTION("Goodix fingerprint TEE interface");
MODULE_LICENSE("GPL");
