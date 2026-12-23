/*
 * Goodix fingerprint support for Gree G0345D (stock G-ABI user space).
 *
 * The G0345D stock userspace (gxfingerprint.default.so + goodixfp TA) does
 * not transfer sensor frames through this driver.  It only needs the
 * /dev/goodix_fp character device for power, reset, clock, IRQ, screen state
 * and navigation key reporting; the Goodix TA owns the actual SPI link.
 *
 * ioctl ABI ('G' = 0x47):
 *   0x4700 disable irq        0x4701 enable irq
 *   0x40044702 set speed      0x40044703 reset (u32 delay_ms)
 *   0x4704 cool boot          0x40084705 send key {u32 key, u32 value}
 *   0x4706 clock enable       0x4707 clock disable
 *   0x4708 read pm fb state   0x4709 power on
 *   0x470a power off
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/fb.h>
#include <linux/fs.h>
#include <linux/gpio.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of_gpio.h>
#include <linux/pinctrl/consumer.h>
#include <linux/slab.h>
#include <linux/spi/spi.h>
#include <linux/uaccess.h>

#define GF_IOC_DISABLE_IRQ	0x00004700
#define GF_IOC_ENABLE_IRQ	0x00004701
#define GF_IOC_SETSPEED		0x40044702
#define GF_IOC_RESET		0x40044703
#define GF_IOC_COOL_BOOT	0x00004704
#define GF_IOC_SEND_KEY		0x40084705
#define GF_IOC_CLK_ENABLE	0x00004706
#define GF_IOC_CLK_DISABLE	0x00004707
#define GF_IOC_READ_PM_FB	0x00004708
#define GF_IOC_POWER_ON		0x00004709
#define GF_IOC_POWER_OFF	0x0000470a

#define GF_MAX_SPEED_HZ		8000000
#define GF_DEFAULT_SPEED_HZ	1000000

struct gf_key_event {
	u32 key;
	u32 value;
};

struct gf_dev {
	struct spi_device *spi;
	struct input_dev *input;
	struct miscdevice misc;
	struct mutex lock;
	struct clk *core_clk;
	struct clk *iface_clk;
	int reset_gpio;
	int irq_gpio;
	int pwr_gpio;
	int irq;
	bool irq_enabled;
	bool clk_enabled;
	bool power_on;
	int open_count;
	bool misc_ready;
	u8 fb_state;
	struct fasync_struct *fasync;
	struct notifier_block fb_notif;
};

static struct gf_dev *g_gf;

static int gf_power_on(struct gf_dev *gf)
{
	if (gpio_is_valid(gf->pwr_gpio))
		gpiod_set_raw_value(gpio_to_desc(gf->pwr_gpio), 1);
	msleep(10);
	pr_info("goodix_fp: power on\n");
	return 0;
}

static int gf_power_off(struct gf_dev *gf)
{
	if (gpio_is_valid(gf->pwr_gpio))
		gpiod_set_raw_value(gpio_to_desc(gf->pwr_gpio), 0);
	pr_info("goodix_fp: power off\n");
	return 0;
}

static int gf_hw_reset(struct gf_dev *gf, unsigned int delay_ms)
{
	unsigned int i;

	if (!gf) {
		pr_err("goodix_fp: hw_reset: gf is NULL\n");
		return -1;
	}
	if (gpio_is_valid(gf->reset_gpio)) {
		gpiod_direction_output_raw(gpio_to_desc(gf->reset_gpio), 1);
		gpiod_set_raw_value(gpio_to_desc(gf->reset_gpio), 0);
		usleep_range(5000, 6000);
		gpiod_set_raw_value(gpio_to_desc(gf->reset_gpio), 1);
	}
	/* Stock waits delay_ms milliseconds, capped to keep ioctl bounded. */
	if (delay_ms > 1000)
		delay_ms = 1000;
	for (i = 0; i < delay_ms; i++)
		usleep_range(1000, 1100);
	return 0;
}

static int gf_clk_enable(struct gf_dev *gf)
{
	int ret;

	if (gf->clk_enabled)
		return 0;
	if (!IS_ERR_OR_NULL(gf->core_clk)) {
		ret = clk_prepare_enable(gf->core_clk);
		if (ret)
			return ret;
	}
	if (!IS_ERR_OR_NULL(gf->iface_clk)) {
		ret = clk_prepare_enable(gf->iface_clk);
		if (ret) {
			if (!IS_ERR_OR_NULL(gf->core_clk))
				clk_disable_unprepare(gf->core_clk);
			return ret;
		}
	}
	gf->clk_enabled = true;
	return 0;
}

static void gf_clk_disable(struct gf_dev *gf)
{
	if (!gf->clk_enabled)
		return;
	if (!IS_ERR_OR_NULL(gf->iface_clk))
		clk_disable_unprepare(gf->iface_clk);
	if (!IS_ERR_OR_NULL(gf->core_clk))
		clk_disable_unprepare(gf->core_clk);
	gf->clk_enabled = false;
}

static int gf_set_speed(struct gf_dev *gf, unsigned int speed)
{
	long rate;

	if (!gf->core_clk || IS_ERR(gf->core_clk))
		return 0;
	if (speed > GF_MAX_SPEED_HZ) {
		pr_err("goodix_fp: speed %u larger than %d Mbps\n",
		       speed, GF_MAX_SPEED_HZ);
		return 0;
	}
	rate = clk_round_rate(gf->core_clk, speed);
	if (rate < 0) {
		pr_err("goodix_fp: clk_round_rate(%u) failed: %ld\n", speed, rate);
		return 0;
	}
	clk_set_rate(gf->core_clk, rate);
	return 0;
}

static void gf_disable_irq(struct gf_dev *gf)
{
	mutex_lock(&gf->lock);
	if (gf->irq_enabled) {
		disable_irq(gf->irq);
		gf->irq_enabled = false;
	}
	mutex_unlock(&gf->lock);
}

static void gf_enable_irq(struct gf_dev *gf)
{
	mutex_lock(&gf->lock);
	if (!gf->irq_enabled) {
		enable_irq(gf->irq);
		gf->irq_enabled = true;
	}
	mutex_unlock(&gf->lock);
}

static irqreturn_t gf_irq(int irq, void *data)
{
	struct gf_dev *gf = data;

	if (gf->fasync)
		kill_fasync(&gf->fasync, SIGIO, POLL_IN);
	return IRQ_HANDLED;
}

static int gf_open(struct inode *inode, struct file *filp)
{
	struct gf_dev *gf = container_of(filp->private_data,
					 struct gf_dev, misc);

	filp->private_data = gf;
	nonseekable_open(inode, filp);

	mutex_lock(&gf->lock);
	gf->open_count++;
	if (gf->open_count == 1 && !gf->irq_enabled) {
		enable_irq(gf->irq);
		gf->irq_enabled = true;
	}
	mutex_unlock(&gf->lock);

	/* Stock open sequence: power the sensor and hold it in reset 360 ms. */
	gf_power_on(gf);
	gf_hw_reset(gf, 360);
	gf->power_on = true;
	pr_info("goodix_fp: opened (count=%d)\n", gf->open_count);
	return 0;
}

static int gf_release(struct inode *inode, struct file *filp)
{
	struct gf_dev *gf = filp->private_data;

	if (!gf)
		return 0;
	mutex_lock(&gf->lock);
	if (gf->open_count > 0)
		gf->open_count--;
	if (gf->open_count == 0) {
		if (gf->irq_enabled) {
			disable_irq(gf->irq);
			gf->irq_enabled = false;
		}
		gf->power_on = false;
		gf_power_off(gf);
	}
	mutex_unlock(&gf->lock);
	return 0;
}

static int gf_fasync(int fd, struct file *filp, int mode)
{
	struct gf_dev *gf = filp->private_data;

	return fasync_helper(fd, filp, mode, &gf->fasync);
}

static long gf_ioctl(struct file *filp, unsigned int cmd, unsigned long arg)
{
	struct gf_dev *gf = filp->private_data;
	struct gf_key_event key_ev;
	u32 val;
	int ret = 0;

	pr_debug("goodix_fp: ioctl 0x%x\n", cmd);

	if (_IOC_TYPE(cmd) != 'G' && _IOC_TYPE(cmd) != 0x47)
		return -EINVAL;

	switch (cmd) {
	case GF_IOC_DISABLE_IRQ:
		gf_disable_irq(gf);
		break;
	case GF_IOC_ENABLE_IRQ:
		gf_enable_irq(gf);
		break;
	case GF_IOC_SETSPEED:
		if (get_user(val, (u32 __user *)arg)) {
			ret = -EFAULT;
			break;
		}
		ret = gf_set_speed(gf, val);
		break;
	case GF_IOC_RESET:
		if (get_user(val, (u32 __user *)arg)) {
			ret = -EFAULT;
			break;
		}
		ret = gf_hw_reset(gf, val);
		break;
	case GF_IOC_COOL_BOOT:
		gf_power_off(gf);
		msleep(10);
		gf_power_on(gf);
		break;
	case GF_IOC_SEND_KEY:
		if (copy_from_user(&key_ev, (void __user *)arg,
				   sizeof(key_ev))) {
			ret = -EFAULT;
			break;
		}
		/* Stock driver reports the key code sent by the navigation
		 * protocol; the HAL sends KEY_HOME (0x66) for the home key.
		 */
		if (key_ev.key == 0x74)
			break;
		if (gf->input) {
			input_event(gf->input, EV_KEY, key_ev.key,
				    key_ev.value ? 1 : 0);
			input_sync(gf->input);
		}
		break;
	case GF_IOC_CLK_ENABLE:
		gf_clk_enable(gf);
		break;
	case GF_IOC_CLK_DISABLE:
		gf_clk_disable(gf);
		break;
	case GF_IOC_READ_PM_FB:
		if (put_user(gf->fb_state, (u8 __user *)arg)) {
			ret = -EFAULT;
			break;
		}
		break;
	case GF_IOC_POWER_ON:
		if (gf->power_on) {
			pr_info("goodix_fp: Sensor has already powered-on.\n");
		} else {
			gf_power_on(gf);
			gf->power_on = true;
		}
		break;
	case GF_IOC_POWER_OFF:
		if (!gf->power_on) {
			pr_info("goodix_fp: Sensor has already powered-off.\n");
		} else {
			gf_power_off(gf);
			gf->power_on = false;
		}
		break;
	default:
		pr_err("goodix_fp: Unsupport cmd:0x%x\n", cmd);
		ret = -EINVAL;
		break;
	}
	return ret;
}

#ifdef CONFIG_COMPAT
static long gf_compat_ioctl(struct file *filp, unsigned int cmd,
			    unsigned long arg)
{
	return gf_ioctl(filp, cmd, arg);
}
#endif

static const struct file_operations gf_fops = {
	.owner = THIS_MODULE,
	.open = gf_open,
	.release = gf_release,
	.unlocked_ioctl = gf_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl = gf_compat_ioctl,
#endif
	.fasync = gf_fasync,
};

static int goodix_fb_state_chg_callback(struct notifier_block *nb,
					unsigned long val, void *data)
{
	struct gf_dev *gf = container_of(nb, struct gf_dev, fb_notif);
	struct fb_event *event = data;

	if (val != FB_EVENT_BLANK)
		return NOTIFY_OK;
	pr_info("goodix_fp: fb_event %lu\n", val);
	if (!event || !event->data || !gf)
		return NOTIFY_OK;
	if (*(int *)event->data == FB_BLANK_UNBLANK) {
		if (!gf->power_on)
			return NOTIFY_OK;
		gf->fb_state = 0;
	} else if (*(int *)event->data == FB_BLANK_POWERDOWN) {
		if (!gf->power_on)
			return NOTIFY_OK;
		gf->fb_state = 1;
	} else {
		return NOTIFY_OK;
	}
	if (gf->fasync)
		kill_fasync(&gf->fasync, SIGIO, POLL_IN);
	return NOTIFY_OK;
}

static int gf_parse_dts(struct gf_dev *gf)
{
	struct device *dev = &gf->spi->dev;
	struct device_node *np = dev->of_node;
	struct pinctrl *pinctrl;
	struct pinctrl_state *pins_active;
	int ret;

	/*
	 * G0345D DTS keeps the sensor power on a fixed regulator; we only use
	 * the GPIO lines below directly, matching the stock driver's raw GPIO
	 * semantics.
	 */
	gf->pwr_gpio = of_get_named_gpio(np, "goodix,gpio_pwr", 0);
	gf->reset_gpio = of_get_named_gpio(np, "goodix,gpio_reset", 0);
	gf->irq_gpio = of_get_named_gpio(np, "goodix,gpio_irq", 0);
	if (!gpio_is_valid(gf->irq_gpio) || !gpio_is_valid(gf->reset_gpio) ||
	    !gpio_is_valid(gf->pwr_gpio)) {
		dev_err(dev, "failed to get pwr/reset/irq gpio\n");
		return -EINVAL;
	}

	pinctrl = devm_pinctrl_get(dev);
	if (!IS_ERR(pinctrl)) {
		pins_active = pinctrl_lookup_state(pinctrl, "pmx_fp_active");
		if (!IS_ERR(pins_active))
			pinctrl_select_state(pinctrl, pins_active);
	}

	ret = devm_gpio_request_one(dev, gf->pwr_gpio,
				    GPIOF_OUT_INIT_LOW, "goodix_pwr");
	if (ret)
		return ret;
	ret = devm_gpio_request_one(dev, gf->reset_gpio,
				    GPIOF_OUT_INIT_LOW, "goodix_reset");
	if (ret)
		return ret;
	ret = devm_gpio_request_one(dev, gf->irq_gpio, GPIOF_IN,
				    "goodix_irq");
	if (ret)
		return ret;
	return 0;
}

static int gf_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct gf_dev *gf;
	int ret;

	gf = devm_kzalloc(dev, sizeof(*gf), GFP_KERNEL);
	if (!gf)
		return -ENOMEM;

	gf->spi = spi;
	gf->reset_gpio = -1;
	gf->irq_gpio = -1;
	mutex_init(&gf->lock);
	spi_set_drvdata(spi, gf);
	g_gf = gf;

	ret = gf_parse_dts(gf);
	if (ret) {
		dev_err(dev, "parse dts failed: %d\n", ret);
		return ret;
	}

	gf->core_clk = devm_clk_get(dev, "core_clk");
	if (IS_ERR(gf->core_clk)) {
		dev_err(dev, "failed to get core_clk: %ld\n",
			PTR_ERR(gf->core_clk));
		return PTR_ERR(gf->core_clk);
	}
	gf->iface_clk = devm_clk_get(dev, "iface_clk");
	if (IS_ERR(gf->iface_clk))
		gf->iface_clk = NULL;

	ret = gf_clk_enable(gf);
	if (ret) {
		dev_err(dev, "failed to enable clocks: %d\n", ret);
		return ret;
	}
	gf_set_speed(gf, GF_DEFAULT_SPEED_HZ);

	gf->input = devm_input_allocate_device(dev);
	if (!gf->input) {
		ret = -ENOMEM;
		goto err_clk;
	}
	gf->input->name = "tiny4412-key";
	gf->input->phys = "qwerty";
	gf->input->id.bustype = BUS_SPI;
	__set_bit(EV_KEY, gf->input->evbit);
	__set_bit(KEY_HOME, gf->input->keybit);
	__set_bit(KEY_MENU, gf->input->keybit);
	__set_bit(KEY_BACK, gf->input->keybit);
	__set_bit(KEY_POWER, gf->input->keybit);
	__set_bit(KEY_UP, gf->input->keybit);
	__set_bit(KEY_DOWN, gf->input->keybit);
	__set_bit(KEY_LEFT, gf->input->keybit);
	__set_bit(KEY_RIGHT, gf->input->keybit);
	ret = input_register_device(gf->input);
	if (ret) {
		dev_err(dev, "failed to register GF as input device.\n");
		goto err_clk;
	}

	gf->irq = gpio_to_irq(gf->irq_gpio);
	if (gf->irq < 0) {
		ret = gf->irq;
		goto err_clk;
	}
	ret = devm_request_threaded_irq(dev, gf->irq, NULL, gf_irq,
					IRQF_TRIGGER_RISING | IRQF_ONESHOT,
					"goodix_fp", gf);
	if (ret) {
		dev_err(dev, "failed to request irq %d: %d\n", gf->irq, ret);
		goto err_clk;
	}
	/* Match stock: IRQ starts masked until the HAL enables it. */
	gf->irq_enabled = true;
	gf_disable_irq(gf);

	gf->fb_notif.notifier_call = goodix_fb_state_chg_callback;
	ret = fb_register_client(&gf->fb_notif);
	if (ret)
		dev_warn(dev, "fb_register_client failed: %d\n", ret);

	gf->misc.minor = MISC_DYNAMIC_MINOR;
	gf->misc.name = "goodix_fp";
	gf->misc.fops = &gf_fops;
	ret = misc_register(&gf->misc);
	if (ret) {
		dev_err(dev, "failed to register misc device: %d\n", ret);
		goto err_fb;
	}

	gf->misc_ready = true;
	dev_info(dev, "goodix_fp ready (G-ABI, TA transport)\n");
	return 0;

err_fb:
	fb_unregister_client(&gf->fb_notif);
err_clk:
	gf_clk_disable(gf);
	return ret;
}

static int gf_remove(struct spi_device *spi)
{
	struct gf_dev *gf = spi_get_drvdata(spi);

	if (gf->misc_ready)
		misc_deregister(&gf->misc);
	fb_unregister_client(&gf->fb_notif);
	devm_free_irq(&spi->dev, gf->irq, gf);
	gf_clk_disable(gf);
	g_gf = NULL;
	return 0;
}

static const struct of_device_id gf_of_match[] = {
	{ .compatible = "goodix,fingerprint" },
	{ }
};
MODULE_DEVICE_TABLE(of, gf_of_match);

static struct spi_driver gf_driver = {
	.driver = {
		.name = "goodix_fp_spi",
		.owner = THIS_MODULE,
		.of_match_table = gf_of_match,
	},
	.probe = gf_probe,
	.remove = gf_remove,
};
module_spi_driver(gf_driver);

MODULE_DESCRIPTION("Goodix fingerprint G-ABI interface for Gree G0345D");
MODULE_LICENSE("GPL v2");
