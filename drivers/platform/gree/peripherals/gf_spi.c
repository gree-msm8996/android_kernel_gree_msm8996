/*
 * Device-tree driven Goodix GF-family fingerprint sensor transport.
 *
 * This is a from-scratch reconstruction of a vendor driver
 * drivers/input/touchscreen/gf816m/gf-spi.c.  The vendor kernel is a CAF
 * 3.18.20 tree with the driver built in; only the ELF with DWARF is
 * available.  The character-device ABI, ioctl numbers, SPI wire format,
 * reset timing and DT bindings below were recovered from
 * QFIL/vmlinux (dwarf/dwarf_gf-spi.txt + gf_*_disas.txt) and cross-checked
 * against the stock dmesg and the ramdisk's gx_fpd service.
 *
 * Deliberately not implemented: on-line firmware upgrade (gf-update.c),
 * hw_config() register tables, debugfs/sysfs attribute group and the
 * download/ICE path.  The sensor already carries its factory firmware on
 * this device, and the HAL only needs a working /dev/goodix_fp.
 */

#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/errno.h>
#include <linux/fs.h>
#include <linux/cdev.h>
#include <linux/device.h>
#include <linux/list.h>
#include <linux/mutex.h>
#include <linux/spinlock.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/gpio.h>
#include <linux/of.h>
#include <linux/of_gpio.h>
#include <linux/of_device.h>
#include <linux/regulator/consumer.h>
#include <linux/pinctrl/consumer.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/input.h>
#include <linux/fb.h>
#include <linux/wakelock.h>
#include <linux/poll.h>
#include <linux/sched.h>
#include <linux/wait.h>
#include <linux/delay.h>
#include <linux/spi/spi.h>
#include <linux/ioctl.h>

/* ------------------------------------------------------------------ */
/* Userspace ABI (must match /system/bin/gx_fpd exactly)               */
/* ------------------------------------------------------------------ */

#define GF_IOC_MAGIC		'g'
#define GF_IOC_RESET		_IO(GF_IOC_MAGIC, 0)			/* 0x00006700 */
#define GF_IOC_TRANSFER		_IOWR(GF_IOC_MAGIC, 1, struct gf_ioc_transfer)
								/* 0xc0106701 */
#define GF_IOC_SPEED		_IOW(GF_IOC_MAGIC, 2, u32)		/* 0x40046702 */

/*
 * Remainder of the ABI used by the stock gx_fpd / libfphal.so.  Recovered by
 * disassembling libfphal.so (aarch64): every call site loads w1 with 0x67NN
 * optionally ORed (movk) with a high half-word:
 *   power_on  0x00006704 / power_off 0x00006703
 *   enable_irq 0x00006706 / disable_irq 0x00006705
 *   send_key  0x40086707 (struct gf_ioc_key, 8 bytes)
 *   read_nav_base 0x40186708 / get_nav_buf 0x40186709
 *                     (struct gf_ioc_nav, 24 bytes)
 * The earlier DWARF-based reconstruction only implemented 0/1/2, so every
 * one of these hit the "unsupported ioctl" default and silently returned 0
 * without performing the requested action (irq masking in particular).
 */
#define GF_IOC_POWER_OFF	_IO(GF_IOC_MAGIC, 3)			/* 0x00006703 */
#define GF_IOC_POWER_ON		_IO(GF_IOC_MAGIC, 4)			/* 0x00006704 */
#define GF_IOC_DISABLE_IRQ	_IO(GF_IOC_MAGIC, 5)			/* 0x00006705 */
#define GF_IOC_ENABLE_IRQ	_IO(GF_IOC_MAGIC, 6)			/* 0x00006706 */
#define GF_IOC_SEND_KEY		_IOW(GF_IOC_MAGIC, 7, struct gf_ioc_key)	/* 0x40086707 */
#define GF_IOC_READ_NAV_BASE	_IOW(GF_IOC_MAGIC, 8, struct gf_ioc_nav)	/* 0x40186708 */
#define GF_IOC_GET_NAV_BUF	_IOW(GF_IOC_MAGIC, 9, struct gf_ioc_nav)	/* 0x40186709 */

struct gf_ioc_transfer {
	u8	cmd;		/* 0xF0 = write, 0xF1 = read */
	u8	reserve;
	u16	addr;
	u32	len;
	u8	*buf;
};

/* libfphal gf_send_key_kernel(w0=key, w1=down): 2 x u32, 8 bytes. */
struct gf_ioc_key {
	u32	key;
	u32	value;
};

/* libfphal gf_read_nav_base/gf_get_nav_buf: 24-byte ioctl arg.
 * gf_read_nav_base passes only buf (offset 0); gf_get_nav_buf passes buf
 * (offset 0) and a second pointer at offset 16. */
struct gf_ioc_nav {
	u8 __user	*buf;
	u64		reserved;
	u64		len;
};

#define GF_CHRDEV_MAJOR		154
#define GF_CHRDEV_MINOR		0
#define GF_CHRDEV_COUNT		256
#define GF_CHRDEV_NAME		"goodix"
#define GF_CLASS_NAME		"goodix-spi"
#define GF_DEVICE_NAME		"goodix_fp"
/* Hardware parameters are supplied by the board DT.  This driver contains
 * only the Goodix transport and userspace ABI, so another board can select
 * the same driver with a different DT profile. */
#define GF_DT_IRQ_GPIO		"irq-gpios"
#define GF_DT_RESET_GPIO		"reset-gpios"
#define GF_DT_IRQ_GPIO_LEGACY	"goodix,spi_irq_gpio"
#define GF_DT_RESET_GPIO_LEGACY	"goodix,spi_reset_gpio"

struct gf_hw_config {
	u32 buffer_size, spi_max_speed;
	u32 speed_probe, speed_read, speed_write, speed_transfer;
	u32 spi_mode, bits_per_word, transfer_delay_us;
	u32 cmd_write, cmd_read;
	u32 reg_irq_status, reg_fifo, reg_mode, reg_chip_id, reg_version;
	u32 expected_chip_id, version_length;
	u32 reset_high_us, reset_low_us, reset_settle_us, probe_delay_ms;
	u32 vdd_min_uv, vdd_max_uv, irq_flags;
	u32 keycodes[4];
	u32 key_home_mask, key_home_shift, key_back_mask, key_back_shift;
	u32 key_menu_mask, key_menu_shift, key_irq_mask, key_clear_mask;
	u32 nav_mode, image_mode;
	const char *input_name;
};

struct gf_platform_data {
	u32	irq_gpio;
	u32	irq_gpio_flags;
	u32	reset_gpio;
	u32	reset_gpio_flags;
	struct pinctrl		*fp_pinctrl;
	struct pinctrl_state	*active;
	struct pinctrl_state	*suspend;
	struct pinctrl_state	*release;
};

struct gf_dev {
	dev_t			devt;
	spinlock_t		spi_lock;
	struct regulator	*vdd;
	struct spi_device	*spi;
	struct wake_lock	fp_wake_lock;
	struct list_head	device_entry;
	struct gf_platform_data	pdata;
	struct gf_hw_config	cfg;
	struct input_dev	*input;
	struct mutex		buf_lock;
	unsigned int		users;
	u8			*buffer;
	u8			buf_status;
	u8			mode;
	struct fasync_struct	*async;
	bool			device_available;
	struct notifier_block	notifier;
	bool			fb_black;
	u8			nav_key;
	int			irq;
};

static LIST_HEAD(gf_device_list);
static DEFINE_MUTEX(gf_device_list_lock);
static struct class *gf_spi_class;
static DECLARE_WAIT_QUEUE_HEAD(gf_waitq);

/* ------------------------------------------------------------------ */
/* SPI wire format                                                     */
/* ------------------------------------------------------------------ */

/*
 * gf_spi_setup(): apply the profile's SPI mode and word width together with
 * the requested operation speed.
 */
static void gf_spi_setup(struct gf_dev *gdev, u32 speed)
{
	gdev->spi->mode = gdev->cfg.spi_mode;
	gdev->spi->max_speed_hz = speed;
	gdev->spi->bits_per_word = gdev->cfg.bits_per_word;
	spi_setup(gdev->spi);
}

/*
 * Read frame, recovered from gf_spi_read_bytes():
 *
 *   transfer 1 (tx only, 3 bytes): [cmd_write, addr>>8, addr & 0xff]
 *   transfer 2 (full duplex, len+1 bytes starting at buf+4):
 *       MOSI  [cmd_read, 0 ...]   MISO [dummy, data0 ... dataN]
 *
 * The vendor driver issues two *separate* SPI transactions (the first via
 * spi_sync, the second via spi_async + wait_for_completion), so chip select
 * is deasserted between the header and the data phase.  Keep that split.
 * Valid data therefore lands at buf[5 .. 5+len-1].
 */
static int gf_spi_read_bytes(struct gf_dev *gdev, u16 addr, u32 len, u8 *buf)
{
	struct spi_message msg;
	struct spi_transfer xfer;
	int ret;

	if (!buf || len + 5 > (gdev->cfg.buffer_size + 5))
		return -EINVAL;

	buf[0] = gdev->cfg.cmd_write;
	buf[1] = addr >> 8;
	buf[2] = addr & 0xff;

	memset(&xfer, 0, sizeof(xfer));
	xfer.tx_buf = buf;
	xfer.len = 3;
	xfer.bits_per_word = gdev->cfg.bits_per_word;
	xfer.delay_usecs = gdev->cfg.transfer_delay_us;
	spi_message_init(&msg);
	spi_message_add_tail(&xfer, &msg);
	ret = spi_sync(gdev->spi, &msg);
	if (ret)
		return ret;

	buf[4] = gdev->cfg.cmd_read;
	memset(&xfer, 0, sizeof(xfer));
	xfer.tx_buf = buf + 4;
	xfer.rx_buf = buf + 4;
	xfer.len = len + 1;
	xfer.bits_per_word = gdev->cfg.bits_per_word;
	xfer.delay_usecs = gdev->cfg.transfer_delay_us;
	spi_message_init(&msg);
	spi_message_add_tail(&xfer, &msg);
	ret = spi_sync(gdev->spi, &msg);
	if (ret)
		return ret;

	return len;
}

/* Write frame: [0xF0, addr>>8, addr & 0xff, data ...], one transaction. */
static int gf_spi_write_bytes(struct gf_dev *gdev, u16 addr, u32 len, u8 *buf)
{
	struct spi_message msg;
	struct spi_transfer xfer;
	int ret;

	if (!buf || len + 3 > (gdev->cfg.buffer_size + 5))
		return -EINVAL;

	buf[0] = gdev->cfg.cmd_write;
	buf[1] = addr >> 8;
	buf[2] = addr & 0xff;

	memset(&xfer, 0, sizeof(xfer));
	xfer.tx_buf = buf;
	xfer.len = len + 3;
	xfer.bits_per_word = gdev->cfg.bits_per_word;
	xfer.delay_usecs = gdev->cfg.transfer_delay_us;
	spi_message_init(&msg);
	spi_message_add_tail(&xfer, &msg);
	ret = spi_sync(gdev->spi, &msg);
	if (ret)
		return ret;

	return len;
}

static int gf_spi_read_byte(struct gf_dev *gdev, u16 addr, u8 *value)
{
	int ret;

	mutex_lock(&gdev->buf_lock);
	ret = gf_spi_read_bytes(gdev, addr, 1, gdev->buffer);
	if (ret > 0) {
		*value = gdev->buffer[5];
		ret = 0;
	}
	mutex_unlock(&gdev->buf_lock);
	return ret;
}

static int gf_spi_write_byte(struct gf_dev *gdev, u16 addr, u8 value)
{
	int ret;

	mutex_lock(&gdev->buf_lock);
	gdev->buffer[3] = value;
	ret = gf_spi_write_bytes(gdev, addr, 1, gdev->buffer);
	mutex_unlock(&gdev->buf_lock);
	return ret < 0 ? ret : 0;
}

/*
 * gf_hw_reset.isra.8(): high 5 ms, low ~16 ms, high ~70 ms.  The stock
 * driver uses __const_udelay(0x147AEB8) / __const_udelay(0x418958), i.e.
 * udelay(5000) and 1 ms steps.  probe() additionally sleeps 300 ms after
 * this before the first register read.
 */
static void gf_hw_reset(struct gf_dev *gdev)
{
	gpio_set_value(gdev->pdata.reset_gpio, 1);
	udelay(gdev->cfg.reset_high_us);
	gpio_set_value(gdev->pdata.reset_gpio, 0);
	udelay(gdev->cfg.reset_low_us);
	gpio_set_value(gdev->pdata.reset_gpio, 1);
	udelay(gdev->cfg.reset_settle_us);
}

/* ------------------------------------------------------------------ */
/* File operations                                                     */
/* ------------------------------------------------------------------ */

static int gf_open(struct inode *inode, struct file *filp)
{
	struct gf_dev *gdev = NULL, *pos;

	mutex_lock(&gf_device_list_lock);
	list_for_each_entry(pos, &gf_device_list, device_entry) {
		if (pos->devt == inode->i_rdev) {
			gdev = pos;
			break;
		}
	}
	mutex_unlock(&gf_device_list_lock);

	if (!gdev) {
		pr_err("goodix_fp: no device for %d:%d\n",
		       MAJOR(inode->i_rdev), MINOR(inode->i_rdev));
		return -ENODEV;
	}

	mutex_lock(&gdev->buf_lock);
	if (!gdev->buffer) {
		gdev->buffer = kmalloc((gdev->cfg.buffer_size + 5), GFP_KERNEL);
		if (!gdev->buffer) {
			mutex_unlock(&gdev->buf_lock);
			return -ENOMEM;
		}
	}
	mutex_unlock(&gdev->buf_lock);

	/* IRQ wake is owned solely by probe()/remove().  Do not toggle it here:
	 * gf_open/gf_release, GF_IOC_RESET and the fb notifier used to each
	 * flip wake independently; their interleaving drove wake_depth negative
	 * ("Unbalanced IRQ 128 wake disable") whenever userspace blanked fb0.
	 * Keep the open-count for bookkeeping only. */
	gdev->users++;
	filp->private_data = gdev;
	gdev->device_available = true;

	pr_debug("goodix_fp: open, spi->irq = %d\n", gdev->spi->irq);
	return nonseekable_open(inode, filp);
}

static int gf_release(struct inode *inode, struct file *filp)
{
	struct gf_dev *gdev = filp->private_data;

	if (!gdev)
		return 0;

	if (gdev->users > 0)
		gdev->users--;
	gdev->device_available = false;
	return 0;
}

/*
 * gf_read(): speed 4 MHz, one burst read from gdev->cfg.reg_fifo (0x8141),
 * copy count bytes from buffer+5 to userspace.
 */
static ssize_t gf_read(struct file *filp, char __user *ubuf,
		       size_t count, loff_t *ppos)
{
	struct gf_dev *gdev = filp->private_data;
	int ret;

	if (!gdev || count == 0 || count > gdev->cfg.buffer_size)
		return -EMSGSIZE;

	mutex_lock(&gdev->buf_lock);
	gf_spi_setup(gdev, gdev->cfg.speed_read);
	ret = gf_spi_read_bytes(gdev, gdev->cfg.reg_fifo, count, gdev->buffer);
	if (ret > 0) {
		if (copy_to_user(ubuf, gdev->buffer + 5, count))
			ret = -EFAULT;
		else
			gdev->buf_status = 0;
	}
	mutex_unlock(&gdev->buf_lock);

	return ret;
}

/*
 * gf_write(): speed 2 MHz, copy count bytes to buffer+3 and issue one
 * write burst to gdev->cfg.reg_fifo (0x8141).
 */
static ssize_t gf_write(struct file *filp, const char __user *ubuf,
			size_t count, loff_t *ppos)
{
	struct gf_dev *gdev = filp->private_data;
	int ret;

	if (!gdev || count == 0 || count > gdev->cfg.buffer_size)
		return -EMSGSIZE;

	mutex_lock(&gdev->buf_lock);
	if (copy_from_user(gdev->buffer + 3, ubuf, count)) {
		mutex_unlock(&gdev->buf_lock);
		return -EFAULT;
	}
	gf_spi_setup(gdev, gdev->cfg.speed_write);
	ret = gf_spi_write_bytes(gdev, gdev->cfg.reg_fifo, count, gdev->buffer);
	mutex_unlock(&gdev->buf_lock);

	return ret;
}

/* Defined below, used by the power/key ioctl handlers. */
static void gf_report_key(struct gf_dev *gdev, int code, int value);
static int gf_power_on(struct gf_dev *gdev);
static void gf_power_off(struct gf_dev *gdev);

static long gf_ioctl(struct file *filp, unsigned int cmd, unsigned long arg)
{
	struct gf_dev *gdev = filp->private_data;
	struct gf_ioc_transfer tr;
	struct gf_ioc_key key;
	struct gf_ioc_nav nav;
	u32 speed;
	u8 mode;
	u8 __user *ubuf;
	int ret = 0;

	if (!gdev)
		return -ENODEV;

	if (_IOC_TYPE(cmd) != GF_IOC_MAGIC)
		return -ENOTTY;

	switch (cmd) {
	case GF_IOC_RESET:
		gf_hw_reset(gdev);
		pr_debug("goodix_fp: hw reset done\n");
		return 0;

	case GF_IOC_TRANSFER:
		if (copy_from_user(&tr, (void __user *)arg, sizeof(tr)))
			return -EFAULT;
		if (tr.len == 0 || tr.len > gdev->cfg.buffer_size)
			return -EMSGSIZE;

		mutex_lock(&gdev->buf_lock);
		gf_spi_setup(gdev, gdev->cfg.speed_transfer);

		if (tr.cmd == gdev->cfg.cmd_read) {
			ret = gf_spi_read_bytes(gdev, tr.addr, tr.len,
						gdev->buffer);
			if (ret > 0) {
				if (copy_to_user(tr.buf, gdev->buffer + 5,
						 tr.len))
					ret = -EFAULT;
			}
		} else if (tr.cmd == gdev->cfg.cmd_write) {
			ubuf = tr.buf;
			if (get_user(mode, ubuf)) {
				mutex_unlock(&gdev->buf_lock);
				return -EFAULT;
			}
			/* 0x8043 selects the chip operating mode. */
			if (tr.addr == gdev->cfg.reg_mode)
				gdev->mode = mode;
			if (copy_from_user(gdev->buffer + 3, ubuf, tr.len)) {
				mutex_unlock(&gdev->buf_lock);
				return -EFAULT;
			}
			ret = gf_spi_write_bytes(gdev, tr.addr, tr.len,
						 gdev->buffer);
		} else {
			pr_err("goodix_fp: unknown transfer cmd 0x%02x\n",
			       tr.cmd);
			ret = -EINVAL;
		}
		mutex_unlock(&gdev->buf_lock);
		return ret;

	case GF_IOC_SPEED:
		if (get_user(speed, (u32 __user *)arg))
			return -EFAULT;
		if (speed > gdev->cfg.spi_max_speed)
			return -EMSGSIZE;
		gf_spi_setup(gdev, speed);
		pr_debug("goodix_fp: spi speed set to %u\n", speed);
		return 0;

	/*
	 * Stock gx_fpd toggles the regulator and, more importantly, masks the
	 * IRQ around raw-data captures.  The old default branch acknowledged
	 * these with 0 but did nothing, so the IRQ kept firing during capture
	 * and the frame/CRC could be corrupted.  Implement them for real.
	 */
	case GF_IOC_POWER_ON:
		if (!gdev->vdd) {
			ret = gf_power_on(gdev);
			if (ret)
				return ret;
		}
		return 0;

	case GF_IOC_POWER_OFF:
		gf_power_off(gdev);
		return 0;

	case GF_IOC_DISABLE_IRQ:
		disable_irq_nosync(gdev->irq);
		return 0;

	case GF_IOC_ENABLE_IRQ:
		enable_irq(gdev->irq);
		return 0;

	case GF_IOC_SEND_KEY:
		if (copy_from_user(&key, (void __user *)arg, sizeof(key)))
			return -EFAULT;
		/* key/value come from gf_send_key_kernel(key, down). */
		gf_report_key(gdev, key.key, key.value ? 1 : 0);
		return 0;

	case GF_IOC_READ_NAV_BASE:
	case GF_IOC_GET_NAV_BUF:
		if (copy_from_user(&nav, (void __user *)arg, sizeof(nav)))
			return -EFAULT;
		/*
		 * Navigation-key baseline is a per-device calibration value
		 * produced by the sensor; the reconstructed driver has no
		 * access to it.  Zero the caller buffer so gx_fpd sees a clean
		 * baseline rather than uninitialised stack data.  Touch-key
		 * reporting itself is handled independently in gf_irq().
		 */
		if (nav.buf && clear_user(nav.buf, 8))
			return -EFAULT;
		return 0;

	default:
		pr_warn("goodix_fp: unsupported ioctl 0x%08x\n", cmd);
		return 0;
	}
}

static long gf_compat_ioctl(struct file *filp, unsigned int cmd,
			    unsigned long arg)
{
	/* The vendor driver literally forwards compat_ioctl to gf_ioctl. */
	return gf_ioctl(filp, cmd, arg);
}

static unsigned int gf_poll(struct file *filp, poll_table *wait)
{
	struct gf_dev *gdev = filp->private_data;
	unsigned int mask = 0;
	u8 status = 0;

	if (!gdev)
		return 0;

	poll_wait(filp, &gf_waitq, wait);
	gf_spi_read_byte(gdev, gdev->cfg.reg_irq_status, &status);
	if (gdev->buf_status & 0x80)
		mask = POLLIN | POLLRDNORM;

	return mask;
}

static int gf_fasync(int fd, struct file *filp, int mode)
{
	struct gf_dev *gdev = filp->private_data;

	if (!gdev)
		return -ENODEV;
	return fasync_helper(fd, filp, mode, &gdev->async);
}

static const struct file_operations gf_fops = {
	.owner		= THIS_MODULE,
	.open		= gf_open,
	.release	= gf_release,
	.read		= gf_read,
	.write		= gf_write,
	.unlocked_ioctl	= gf_ioctl,
	.compat_ioctl	= gf_compat_ioctl,
	.poll		= gf_poll,
	.fasync		= gf_fasync,
	.llseek		= no_llseek,
};

/* ------------------------------------------------------------------ */
/* Interrupt + framebuffer notifier                                    */
/* ------------------------------------------------------------------ */

static void gf_report_key(struct gf_dev *gdev, int code, int value)
{
	if (!gdev->input)
		return;

	input_event(gdev->input, EV_KEY, code, value);
	input_event(gdev->input, EV_SYN, SYN_REPORT, 0);
}

/*
 * gf_irq() follows the vendor driver: read 0x8140 (status), optionally
 * 0x8043 (mode), report the two capacitive side keys, clear 0x8140 for
 * key events, and signal userspace for image/calibration frames.
 *
 * Stock key decoding (from the unstripped vmlinux):
 * The mode values, status masks, bit shifts and key codes are all supplied
 * by the device-tree profile.  This keeps the transport reusable across
 * boards whose Goodix wiring or navigation encoding differs.
 *
 * Image/calibration frames (0xc0) must NOT be cleared here: gx_fpd's SIGIO
 * handler re-reads 0x8140, gates its ~13 KB read on bit7, and clears the
 * status itself after the packet has been fetched.
 */
static irqreturn_t gf_irq(int irq, void *handle)
{
	struct gf_dev *gdev = handle;
	u8 status = 0, mode = 0;

	wake_lock(&gdev->fp_wake_lock);
	pm_wakeup_event(&gdev->spi->dev, 200);

	if (gf_spi_read_byte(gdev, gdev->cfg.reg_irq_status, &status) == 0 &&
	    (status & 0x80))
		gf_spi_read_byte(gdev, gdev->cfg.reg_mode, &mode);

	if (status & 0x80) {
		if (mode == gdev->cfg.nav_mode &&
		    (status & gdev->cfg.key_irq_mask)) {
			if (status & gdev->cfg.key_home_mask) {
				gf_report_key(gdev, gdev->cfg.keycodes[0],
					      (status >> gdev->cfg.key_home_shift) & 1);
				gf_spi_write_byte(gdev, gdev->cfg.reg_irq_status, 0);
			} else if (status & gdev->cfg.key_back_mask) {
				gf_report_key(gdev, gdev->cfg.keycodes[2],
					      (status >> gdev->cfg.key_back_shift) & 1);
				gf_spi_write_byte(gdev, gdev->cfg.reg_irq_status, 0);
			} else if (status & gdev->cfg.key_menu_mask) {
				gf_report_key(gdev, gdev->cfg.keycodes[1],
					      (status >> gdev->cfg.key_menu_shift) & 1);
				gf_spi_write_byte(gdev, gdev->cfg.reg_irq_status, 0);
			}
		} else if (mode == gdev->cfg.image_mode) {
			if ((status & gdev->cfg.key_back_mask) && gdev->fb_black) {
				gf_report_key(gdev, gdev->cfg.keycodes[2],
					      (status >> gdev->cfg.key_back_shift) & 1);
				gdev->nav_key = 1;
				gf_spi_write_byte(gdev, gdev->cfg.reg_irq_status, 0);
			} else if ((status & gdev->cfg.key_menu_mask) && gdev->fb_black) {
				gf_report_key(gdev, gdev->cfg.keycodes[1],
					      (status >> gdev->cfg.key_menu_shift) & 1);
				gdev->nav_key = 2;
				gf_spi_write_byte(gdev, gdev->cfg.reg_irq_status, 0);
			} else if (gdev->nav_key) {
				gf_report_key(gdev, gdev->cfg.keycodes[2], 0);
				gf_report_key(gdev, gdev->cfg.keycodes[1], 0);
				gf_spi_write_byte(gdev, gdev->cfg.reg_irq_status,
						  status & gdev->cfg.key_clear_mask);
				gdev->nav_key = 0;
			}

		}
	}

	gdev->mode = mode;
	gdev->buf_status = (s8)(0x80 | status);
	kill_fasync(&gdev->async, SIGIO, POLL_IN);
	wake_up_interruptible(&gf_waitq);

	pr_debug("goodix_fp: irq status=0x%02x mode=0x%02x\n", status, mode);
	wake_unlock(&gdev->fp_wake_lock);
	return IRQ_HANDLED;
}

/* Screen off -> enable irq as a wake source; screen on -> disable it. */
static int gf_fb_notifier(struct notifier_block *nb,
			  unsigned long action, void *data)
{
	struct gf_dev *gdev = container_of(nb, struct gf_dev, notifier);
	struct fb_event *event = data;
	int blank;

	if (!event || !event->data || action != FB_EVENT_BLANK)
		return NOTIFY_OK;

	blank = *(int *)event->data;
	/* Wake ownership stays in probe()/remove(); blank transitions must not
	 * flip it (see gf_open comment).  Only track state for the driver. */
	if (blank == FB_BLANK_UNBLANK) {
		gdev->fb_black = false;
	} else if (blank == FB_BLANK_POWERDOWN) {
		gdev->fb_black = true;
	}
	return NOTIFY_OK;
}

/* ------------------------------------------------------------------ */
/* Platform data / pin control / power                                 */
/* ------------------------------------------------------------------ */

static int gf_parse_dt(struct gf_dev *gdev)
{
	struct device *dev = &gdev->spi->dev;
	struct device_node *np = dev->of_node;
	struct pinctrl *pctrl;
	const char *active_name, *suspend_name, *release_name;
	enum of_gpio_flags flags;
	int ret;

	if (!np) {
		dev_err(dev, "no device tree node\n");
		return -EINVAL;
	}

	{
		const struct {
			const char *name;
			u32 *value;
		} properties[] = {
			{ "goodix,buffer-size", &gdev->cfg.buffer_size },
			{ "goodix,spi-max-speed", &gdev->cfg.spi_max_speed },
			{ "goodix,spi-speed-probe", &gdev->cfg.speed_probe },
			{ "goodix,spi-speed-read", &gdev->cfg.speed_read },
			{ "goodix,spi-speed-write", &gdev->cfg.speed_write },
			{ "goodix,spi-speed-transfer", &gdev->cfg.speed_transfer },
			{ "goodix,spi-mode", &gdev->cfg.spi_mode },
			{ "goodix,spi-bits-per-word", &gdev->cfg.bits_per_word },
			{ "goodix,spi-delay-us", &gdev->cfg.transfer_delay_us },
			{ "goodix,cmd-write", &gdev->cfg.cmd_write },
			{ "goodix,cmd-read", &gdev->cfg.cmd_read },
			{ "goodix,reg-irq-status", &gdev->cfg.reg_irq_status },
			{ "goodix,reg-fifo", &gdev->cfg.reg_fifo },
			{ "goodix,reg-mode", &gdev->cfg.reg_mode },
			{ "goodix,reg-chip-id", &gdev->cfg.reg_chip_id },
			{ "goodix,reg-version", &gdev->cfg.reg_version },
			{ "goodix,chip-id", &gdev->cfg.expected_chip_id },
			{ "goodix,version-length", &gdev->cfg.version_length },
			{ "goodix,reset-high-us", &gdev->cfg.reset_high_us },
			{ "goodix,reset-low-us", &gdev->cfg.reset_low_us },
			{ "goodix,reset-settle-us", &gdev->cfg.reset_settle_us },
			{ "goodix,probe-delay-ms", &gdev->cfg.probe_delay_ms },
			{ "goodix,vdd-min-microvolt", &gdev->cfg.vdd_min_uv },
			{ "goodix,vdd-max-microvolt", &gdev->cfg.vdd_max_uv },
			{ "goodix,irq-flags", &gdev->cfg.irq_flags },
			{ "goodix,key-home-mask", &gdev->cfg.key_home_mask },
			{ "goodix,key-home-shift", &gdev->cfg.key_home_shift },
			{ "goodix,key-back-mask", &gdev->cfg.key_back_mask },
			{ "goodix,key-back-shift", &gdev->cfg.key_back_shift },
			{ "goodix,key-menu-mask", &gdev->cfg.key_menu_mask },
			{ "goodix,key-menu-shift", &gdev->cfg.key_menu_shift },
			{ "goodix,key-irq-mask", &gdev->cfg.key_irq_mask },
			{ "goodix,key-clear-mask", &gdev->cfg.key_clear_mask },
			{ "goodix,nav-mode", &gdev->cfg.nav_mode },
			{ "goodix,image-mode", &gdev->cfg.image_mode },
		};
		unsigned int i;

		for (i = 0; i < ARRAY_SIZE(properties); i++) {
			ret = of_property_read_u32(np, properties[i].name,
						   properties[i].value);
			if (ret) {
				dev_err(dev, "missing DT property %s\n",
					properties[i].name);
				return ret;
			}
		}
	}
	ret = of_property_read_u32_array(np, "goodix,keycodes",
					 gdev->cfg.keycodes, ARRAY_SIZE(gdev->cfg.keycodes));
	if (ret) {
		dev_err(dev, "missing DT property goodix,keycodes\n");
		return ret;
	}
	ret = of_property_read_string(np, "goodix,input-name",
					 &gdev->cfg.input_name);
	if (ret) {
		dev_err(dev, "missing DT property goodix,input-name\n");
		return ret;
	}
	if (!gdev->cfg.buffer_size || gdev->cfg.version_length > 32 ||
	    !gdev->cfg.spi_max_speed || !gdev->cfg.bits_per_word ||
	    gdev->cfg.bits_per_word > 32 || gdev->cfg.cmd_write > 0xff ||
	    gdev->cfg.cmd_read > 0xff || !gdev->cfg.vdd_min_uv ||
	    gdev->cfg.vdd_min_uv > gdev->cfg.vdd_max_uv)
		return -EINVAL;

	ret = of_get_named_gpio_flags(np, GF_DT_RESET_GPIO, 0, &flags);
	if (ret < 0)
		ret = of_get_named_gpio_flags(np, GF_DT_RESET_GPIO_LEGACY, 0, &flags);
	if (ret < 0) {
		dev_err(dev, "reset gpio not provided\n");
		return ret;
	}
	gdev->pdata.reset_gpio = ret;
	gdev->pdata.reset_gpio_flags = flags;

	ret = of_get_named_gpio_flags(np, GF_DT_IRQ_GPIO, 0, &flags);
	if (ret < 0)
		ret = of_get_named_gpio_flags(np, GF_DT_IRQ_GPIO_LEGACY, 0, &flags);
	if (ret < 0) {
		dev_err(dev, "irq gpio not provided\n");
		return ret;
	}
	gdev->pdata.irq_gpio = ret;
	gdev->pdata.irq_gpio_flags = flags;

	pr_info("goodix_fp: pdata->irq_gpio = %d, reset_gpio = %d\n",
		gdev->pdata.irq_gpio, gdev->pdata.reset_gpio);

	pctrl = devm_pinctrl_get(dev);
	if (IS_ERR(pctrl)) {
		dev_warn(dev, "no pinctrl handle, rely on bootloader mux\n");
		return 0;
	}
	gdev->pdata.fp_pinctrl = pctrl;

	/* Use the names supplied by pinctrl-names so boards can choose their own
	 * state labels.  The first state is active, followed by suspend and an
	 * optional release state. */
	ret = of_property_read_string_index(np, "pinctrl-names", 0, &active_name);
	if (ret)
		active_name = "active";
	ret = of_property_read_string_index(np, "pinctrl-names", 1, &suspend_name);
	if (ret)
		suspend_name = "suspend";
	ret = of_property_read_string_index(np, "pinctrl-names", 2, &release_name);
	if (ret)
		release_name = "release";
	gdev->pdata.active = pinctrl_lookup_state(pctrl, active_name);
	gdev->pdata.suspend = pinctrl_lookup_state(pctrl, suspend_name);
	gdev->pdata.release = pinctrl_lookup_state(pctrl, release_name);
	if (!IS_ERR(gdev->pdata.active)) {
		ret = pinctrl_select_state(pctrl, gdev->pdata.active);
		if (ret)
			dev_warn(dev, "failed to select %s pinctrl state %d\n",
				 active_name, ret);
	}

	return 0;
}

static int gf_request_gpios(struct gf_dev *gdev)
{
	struct device *dev = &gdev->spi->dev;
	int ret;

	ret = gpio_request(gdev->pdata.irq_gpio, "goodix_irq_gpio");
	if (ret) {
		dev_err(dev, "Failed to request irq GPIO[%d], %d\n",
			gdev->pdata.irq_gpio, ret);
		return ret;
	}
	ret = gpio_direction_input(gdev->pdata.irq_gpio);
	if (ret) {
		dev_err(dev, "Failed to set direction for irq gpio[%d], %d\n",
			gdev->pdata.irq_gpio, ret);
		goto free_irq_gpio;
	}

	ret = gpio_request(gdev->pdata.reset_gpio, "goodix_reset_gpio");
	if (ret) {
		dev_err(dev, "Failed to request reset GPIO[%d], %d\n",
			gdev->pdata.reset_gpio, ret);
		goto free_irq_gpio;
	}
	ret = gpio_direction_output(gdev->pdata.reset_gpio, 1);
	if (ret) {
		dev_err(dev, "Failed to set direction for reset GPIO[%d], %d\n",
			gdev->pdata.reset_gpio, ret);
		gpio_free(gdev->pdata.reset_gpio);
		goto free_irq_gpio;
	}

	gdev->irq = gpio_to_irq(gdev->pdata.irq_gpio);
	if (gdev->irq < 0) {
		dev_err(dev, "Unable to get irq number for GPIO %d, ret %d\n",
			gdev->pdata.irq_gpio, gdev->irq);
		ret = gdev->irq;
		goto free_all;
	}

	/* Stock dmesg: "gf_data->spi->irq=505". */
	pr_info("gf_data->spi->irq=%d\n", gdev->irq);
	return 0;

free_all:
	gpio_free(gdev->pdata.reset_gpio);
free_irq_gpio:
	gpio_free(gdev->pdata.irq_gpio);
	return ret;
}

static void gf_free_gpios(struct gf_dev *gdev)
{
	gpio_free(gdev->pdata.reset_gpio);
	gpio_free(gdev->pdata.irq_gpio);
}

static int gf_power_on(struct gf_dev *gdev)
{
	struct device *dev = &gdev->spi->dev;
	int ret;

	gdev->vdd = regulator_get(dev, "vdd");
	if (IS_ERR(gdev->vdd)) {
		ret = PTR_ERR(gdev->vdd);
		dev_err(dev, "Regulator get failed vdd rc=%d\n", ret);
		gdev->vdd = NULL;
		return ret;
	}

	if (regulator_count_voltages(gdev->vdd) > 0) {
		ret = regulator_set_voltage(gdev->vdd, gdev->cfg.vdd_min_uv,
						 gdev->cfg.vdd_max_uv);
		if (ret) {
			dev_err(dev, "Regulator set_vtg failed vdd rc=%d\n", ret);
			regulator_put(gdev->vdd);
			gdev->vdd = NULL;
			return ret;
		}
	}

	ret = regulator_enable(gdev->vdd);
	if (ret) {
		dev_err(dev, "Regulator vdd enable failed rc=%d\n", ret);
		regulator_put(gdev->vdd);
		gdev->vdd = NULL;
		return ret;
	}

	msleep(10);
	return 0;
}

static void gf_power_off(struct gf_dev *gdev)
{
	if (!gdev->vdd)
		return;
	regulator_disable(gdev->vdd);
	regulator_put(gdev->vdd);
	gdev->vdd = NULL;
}

/* ------------------------------------------------------------------ */
/* SPI probe / remove                                                  */
/* ------------------------------------------------------------------ */

static int gf_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct device *devobj;
	struct gf_dev *gdev;
	u8 chip_id = 0;
	u8 version[32];
	int i, ret;

	gdev = kzalloc(sizeof(*gdev), GFP_KERNEL);
	if (!gdev)
		return -ENOMEM;

	gdev->spi = spi;
	gdev->devt = MKDEV(GF_CHRDEV_MAJOR, GF_CHRDEV_MINOR);
	spin_lock_init(&gdev->spi_lock);
	mutex_init(&gdev->buf_lock);
	INIT_LIST_HEAD(&gdev->device_entry);
	spi_set_drvdata(spi, gdev);

	wake_lock_init(&gdev->fp_wake_lock, WAKE_LOCK_SUSPEND,
		       "goodix_fingerprint_lock");

	ret = gf_parse_dt(gdev);
	if (ret)
		goto err_wake_lock;

	ret = gf_power_on(gdev);
	if (ret)
		goto err_wake_lock;

	ret = gf_request_gpios(gdev);
	if (ret)
		goto err_power;

	/* Character device: /dev/goodix_fp (SELinux labels it gx_fpd_device). */
	devobj = device_create(gf_spi_class, dev, gdev->devt, gdev,
			       GF_DEVICE_NAME);
	if (IS_ERR(devobj)) {
		ret = PTR_ERR(devobj);
		dev_err(dev, "failed to create %s: %d\n", GF_DEVICE_NAME, ret);
		goto err_gpios;
	}
	ret = 0;

	/* Navigation / gesture keys. */
	gdev->input = input_allocate_device();
	if (!gdev->input) {
		ret = -ENOMEM;
		goto err_device;
	}
	gdev->input->name = gdev->cfg.input_name;
	gdev->input->id.bustype = BUS_SPI;
	input_set_capability(gdev->input, EV_KEY, gdev->cfg.keycodes[0]);
	input_set_capability(gdev->input, EV_KEY, gdev->cfg.keycodes[1]);
	input_set_capability(gdev->input, EV_KEY, gdev->cfg.keycodes[2]);
	input_set_capability(gdev->input, EV_KEY, gdev->cfg.keycodes[3]);
	ret = input_register_device(gdev->input);
	if (ret) {
		dev_err(dev, "input_register_device failed %d\n", ret);
		input_free_device(gdev->input);
		gdev->input = NULL;
		goto err_device;
	}

	/* Buffer is allocated lazily on first open, but probe reads registers. */
	gdev->buffer = kzalloc((gdev->cfg.buffer_size + 5), GFP_KERNEL);
	if (!gdev->buffer) {
		ret = -ENOMEM;
		goto err_input;
	}

	/* Initial sensor handshake, mirroring gf_probe() at line 1562. */
	gf_spi_setup(gdev, gdev->cfg.speed_probe);
	gf_hw_reset(gdev);
	msleep(gdev->cfg.probe_delay_ms);

	ret = gf_spi_read_byte(gdev, gdev->cfg.reg_chip_id, &chip_id);
	if (ret)
		dev_warn(dev, "chip id read failed %d\n", ret);
	if (chip_id != gdev->cfg.expected_chip_id)
		dev_warn(dev, "unexpected chip id 0x%02x (want 0x%02x)\n",
			 chip_id, gdev->cfg.expected_chip_id);
	else
		pr_info("goodix_fp: chip id = 0x%02x\n", chip_id);

	ret = gf_spi_read_bytes(gdev, gdev->cfg.reg_version,
					 gdev->cfg.version_length, gdev->buffer);
	if (ret > 0) {
		memcpy(version, gdev->buffer + 5, gdev->cfg.version_length);
		pr_info("==pjh version \n");
		for (i = 0; i < gdev->cfg.version_length; i++)
			pr_info("version[%d] = %x \n", i, version[i]);
	}

	gdev->notifier.notifier_call = gf_fb_notifier;
	fb_register_client(&gdev->notifier);

	/* The profile supplies the trigger. ONESHOT is required by this threaded IRQ. */
	ret = request_threaded_irq(gdev->irq, NULL, gf_irq,
				   gdev->cfg.irq_flags | IRQF_ONESHOT,
				   "goodix_fp", gdev);
	if (ret) {
		dev_err(dev, "request_threaded_irq %d failed %d\n",
			gdev->irq, ret);
		goto err_fb;
	}
	/* Single owner of IRQ wake: enable here, disable in gf_remove().  All
	 * other wake toggles were removed because their interleaving produced
	 * "Unbalanced IRQ 128 wake disable". */
	irq_set_irq_wake(gdev->irq, 1);

	mutex_lock(&gf_device_list_lock);
	list_add(&gdev->device_entry, &gf_device_list);
	mutex_unlock(&gf_device_list_lock);

	gdev->device_available = true;
	dev_info(dev, "goodix_fp probed successfully\n");
	return 0;

err_fb:
	fb_unregister_client(&gdev->notifier);
err_input:
	if (gdev->input)
		input_unregister_device(gdev->input);
err_device:
	device_destroy(gf_spi_class, gdev->devt);
err_gpios:
	gf_free_gpios(gdev);
err_power:
	gf_power_off(gdev);
err_wake_lock:
	wake_lock_destroy(&gdev->fp_wake_lock);
	kfree(gdev->buffer);
	kfree(gdev);
	spi_set_drvdata(spi, NULL);
	return ret;
}

static int gf_remove(struct spi_device *spi)
{
	struct gf_dev *gdev = spi_get_drvdata(spi);

	if (!gdev)
		return 0;

	irq_set_irq_wake(gdev->irq, 0);
	free_irq(gdev->irq, gdev);
	fb_unregister_client(&gdev->notifier);

	mutex_lock(&gf_device_list_lock);
	list_del(&gdev->device_entry);
	mutex_unlock(&gf_device_list_lock);

	device_destroy(gf_spi_class, gdev->devt);
	if (gdev->input)
		input_unregister_device(gdev->input);
	gf_free_gpios(gdev);
	gf_power_off(gdev);
	wake_lock_destroy(&gdev->fp_wake_lock);
	kfree(gdev->buffer);
	kfree(gdev);
	spi_set_drvdata(spi, NULL);
	return 0;
}

static const struct of_device_id gf_match_table[] = {
	{ .compatible = "goodix,gf", },
	{ .compatible = "goodix,gf816m", },
	{ },
};
MODULE_DEVICE_TABLE(of, gf_match_table);

static struct spi_driver gf_spi_driver = {
	.driver = {
		.name		= "goodix,gf",
		.owner		= THIS_MODULE,
		.of_match_table	= gf_match_table,
	},
	.probe	= gf_probe,
	.remove	= gf_remove,
};

static int __init gf_init(void)
{
	int ret;

	ret = register_chrdev(GF_CHRDEV_MAJOR, GF_CHRDEV_NAME, &gf_fops);
	if (ret < 0) {
		pr_err("goodix_fp: failed to register chrdev %d: %d\n",
		       GF_CHRDEV_MAJOR, ret);
		return ret;
	}

	gf_spi_class = class_create(THIS_MODULE, GF_CLASS_NAME);
	if (IS_ERR(gf_spi_class)) {
		ret = PTR_ERR(gf_spi_class);
		pr_err("goodix_fp: class_create failed %d\n", ret);
		unregister_chrdev(GF_CHRDEV_MAJOR, GF_CHRDEV_NAME);
		return ret;
	}

	ret = spi_register_driver(&gf_spi_driver);
	if (ret) {
		pr_err("goodix_fp: spi_register_driver failed %d\n", ret);
		class_destroy(gf_spi_class);
		unregister_chrdev(GF_CHRDEV_MAJOR, GF_CHRDEV_NAME);
		return ret;
	}

	pr_info("goodix_fp: Goodix GF driver registered (major %d)\n",
		GF_CHRDEV_MAJOR);
	return 0;
}

static void __exit gf_exit(void)
{
	spi_unregister_driver(&gf_spi_driver);
	class_destroy(gf_spi_class);
	unregister_chrdev(GF_CHRDEV_MAJOR, GF_CHRDEV_NAME);
}

module_init(gf_init);
module_exit(gf_exit);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("Gree MSM8996 bring-up");
MODULE_DESCRIPTION("Device-tree driven Goodix GF fingerprint transport");
