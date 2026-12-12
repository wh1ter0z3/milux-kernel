// SPDX-License-Identifier: GPL-2.0-only
/*
 * Accelerometer of the STMicroelectronics sensor hub (LSM6DB0 firmware on an
 * STM32 MCU) found in the Xiaomi Mi Pad 1 (mocha).
 *
 * The hub is an MCU that owns the inertial sensors and speaks a small command
 * protocol over I2C. This driver only talks to the hub's application
 * firmware when it is already running: it never resets the hub, never drives
 * its BOOT0 line and has no firmware download path at all (the downstream
 * driver can push lsm6db0.fw through the hub's YMODEM loader; that is left out
 * on purpose).
 *
 * Protocol (from the downstream st_sensor_hub driver, Denis Ciocca, ST):
 *  - command:  write { 0x00, opcode, args... }
 *  - reply:    write { 0x80 }, repeated start, read n bytes (2 when n == 1)
 *  - a wake line is raised around every exchange; the hub pulses its
 *    interrupt line (rising edge) when it has data ready, and the host
 *    answers by reading the data-ready mask (GLOBAL_DRDY).
 *
 * Based on the GPL downstream driver:
 * Copyright 2014 STMicroelectronics Inc.
 * Copyright (C) 2016 XiaoMi, Inc.
 */

#include <linux/array_size.h>
#include <linux/bits.h>
#include <linux/ctype.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/ktime.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <linux/unaligned.h>
#include <linux/units.h>

#include <linux/iio/iio.h>

#define ST_HUB_WRITE_PREFIX		0x00
#define ST_HUB_READ_PREFIX		0x80

#define ST_HUB_GLOBAL_WAI		0x00
#define ST_HUB_GLOBAL_LIST		0x01
#define ST_HUB_GLOBAL_DRDY		0x02
#define ST_HUB_GLOBAL_FIRMWARE_VERSION	0x06
#define ST_HUB_SINGLE_ENABLE		0x40
#define ST_HUB_SINGLE_DISABLE		0x41
#define ST_HUB_SINGLE_SENSITIVITY	0x42
#define ST_HUB_SINGLE_SAMPL_FREQ	0x43
#define ST_HUB_SINGLE_READ		0x46

#define ST_HUB_WAI_LSM6DB0		0x78

#define ST_HUB_ACCEL_INDEX		0
#define ST_HUB_ACCEL_PAYLOAD		6

#define ST_HUB_MAX_REPLY		8

/* wake line timing of the downstream driver */
#define ST_HUB_WAKE_LOW_US		(10 * USEC_PER_MSEC)
#define ST_HUB_WAKE_HIGH_US		(20 * USEC_PER_MSEC)

#define ST_HUB_AUTOSUSPEND_MS		2000

static const int st_hub_accel_odr_avail[] = { 5, 15, 50, 100 };

struct st_hub {
	struct i2c_client *client;
	struct gpio_desc *wake;
	/* serialises every exchange with the hub, and the wake line */
	struct mutex lock;
	struct iio_mount_matrix orientation;
	ktime_t enabled_at;
	unsigned int odr;
	u32 gain;
	int irq;
};

static void st_hub_wake(struct st_hub *hub)
{
	/*
	 * As downstream: with the line low, wait, raise it and give the MCU
	 * time to leave its sleep; keep its interrupt from being taken while
	 * the line moves.
	 */
	if (hub->irq > 0)
		disable_irq_nosync(hub->irq);
	fsleep(ST_HUB_WAKE_LOW_US);
	gpiod_set_value_cansleep(hub->wake, 1);
	fsleep(ST_HUB_WAKE_HIGH_US);
	if (hub->irq > 0)
		enable_irq(hub->irq);
}

static int st_hub_write(struct st_hub *hub, const u8 *cmd, size_t len)
{
	u8 buf[8];
	int ret;

	if (len + 1 > sizeof(buf))
		return -EINVAL;

	buf[0] = ST_HUB_WRITE_PREFIX;
	memcpy(&buf[1], cmd, len);

	ret = i2c_master_send(hub->client, buf, len + 1);
	if (ret < 0)
		return ret;

	return ret == len + 1 ? 0 : -EIO;
}

static int st_hub_write_read(struct st_hub *hub, const u8 *cmd, size_t len,
			     u8 *out, size_t out_len)
{
	u8 prefix = ST_HUB_READ_PREFIX;
	u8 rx[ST_HUB_MAX_REPLY];
	struct i2c_msg msgs[] = {
		{
			.addr = hub->client->addr,
			.len = 1,
			.buf = &prefix,
		}, {
			.addr = hub->client->addr,
			.flags = I2C_M_RD,
			/* the hub sends at least two bytes */
			.len = out_len == 1 ? 2 : out_len,
			.buf = rx,
		},
	};
	int ret;

	if (out_len > sizeof(rx))
		return -EINVAL;

	ret = st_hub_write(hub, cmd, len);
	if (ret)
		return ret;

	ret = i2c_transfer(hub->client->adapter, msgs, ARRAY_SIZE(msgs));
	if (ret < 0)
		return ret;
	if (ret != ARRAY_SIZE(msgs))
		return -EIO;

	memcpy(out, rx, out_len);

	return 0;
}

static int st_hub_send(struct st_hub *hub, const u8 *cmd, size_t len)
{
	int ret;

	guard(mutex)(&hub->lock);

	st_hub_wake(hub);
	ret = st_hub_write(hub, cmd, len);
	gpiod_set_value_cansleep(hub->wake, 0);

	return ret;
}

static int st_hub_query(struct st_hub *hub, const u8 *cmd, size_t len,
			u8 *out, size_t out_len)
{
	int ret;

	guard(mutex)(&hub->lock);

	st_hub_wake(hub);
	ret = st_hub_write_read(hub, cmd, len, out, out_len);
	gpiod_set_value_cansleep(hub->wake, 0);

	return ret;
}

static int st_hub_accel_set_odr(struct st_hub *hub, unsigned int hz)
{
	unsigned int ms = MSEC_PER_SEC / hz;
	u8 cmd[] = { ST_HUB_SINGLE_SAMPL_FREQ, ST_HUB_ACCEL_INDEX,
		     ms & 0xff, (ms >> 8) & 0xff };

	return st_hub_send(hub, cmd, sizeof(cmd));
}

static int st_hub_accel_power(struct st_hub *hub, bool on)
{
	u8 cmd[] = { on ? ST_HUB_SINGLE_ENABLE : ST_HUB_SINGLE_DISABLE,
		     ST_HUB_ACCEL_INDEX };

	return st_hub_send(hub, cmd, sizeof(cmd));
}

static irqreturn_t st_hub_irq_thread(int irq, void *private)
{
	u8 cmd = ST_HUB_GLOBAL_DRDY;
	struct st_hub *hub = private;
	u8 mask[4];

	/*
	 * Acknowledge data-ready the way downstream does when a sensor is only
	 * polled: read the mask and drop it; samples are fetched on demand.
	 */
	guard(mutex)(&hub->lock);

	gpiod_set_value_cansleep(hub->wake, 1);
	st_hub_write_read(hub, &cmd, 1, mask, sizeof(mask));
	gpiod_set_value_cansleep(hub->wake, 0);

	return IRQ_HANDLED;
}

static int st_hub_accel_read_axis(struct st_hub *hub, unsigned int axis,
				  int *val)
{
	u8 cmd[] = { ST_HUB_SINGLE_READ, ST_HUB_ACCEL_INDEX };
	struct device *dev = &hub->client->dev;
	u8 data[ST_HUB_ACCEL_PAYLOAD];
	s64 settle_us;
	int ret;

	ret = pm_runtime_resume_and_get(dev);
	if (ret)
		return ret;

	/* downstream waits two sample periods after enabling */
	settle_us = 2 * USEC_PER_SEC / hub->odr -
		    ktime_us_delta(ktime_get(), hub->enabled_at);
	if (settle_us > 0)
		fsleep(settle_us);

	ret = st_hub_query(hub, cmd, sizeof(cmd), data, sizeof(data));

	pm_runtime_put_autosuspend(dev);

	if (ret)
		return ret;

	*val = (s16)get_unaligned_le16(&data[2 * axis]);

	return IIO_VAL_INT;
}

static int st_hub_accel_read_raw(struct iio_dev *indio_dev,
				 struct iio_chan_spec const *chan,
				 int *val, int *val2, long mask)
{
	struct st_hub *hub = iio_priv(indio_dev);

	switch (mask) {
	case IIO_CHAN_INFO_RAW:
		return st_hub_accel_read_axis(hub, chan->address, val);
	case IIO_CHAN_INFO_SCALE:
		/* the hub reports micro m/s^2 per LSB */
		*val = hub->gain / MICRO;
		*val2 = hub->gain % MICRO;
		return IIO_VAL_INT_PLUS_MICRO;
	case IIO_CHAN_INFO_SAMP_FREQ:
		*val = hub->odr;
		return IIO_VAL_INT;
	default:
		return -EINVAL;
	}
}

static int st_hub_accel_read_avail(struct iio_dev *indio_dev,
				   struct iio_chan_spec const *chan,
				   const int **vals, int *type, int *length,
				   long mask)
{
	switch (mask) {
	case IIO_CHAN_INFO_SAMP_FREQ:
		*vals = st_hub_accel_odr_avail;
		*type = IIO_VAL_INT;
		*length = ARRAY_SIZE(st_hub_accel_odr_avail);
		return IIO_AVAIL_LIST;
	default:
		return -EINVAL;
	}
}

static int st_hub_accel_write_raw(struct iio_dev *indio_dev,
				  struct iio_chan_spec const *chan,
				  int val, int val2, long mask)
{
	struct st_hub *hub = iio_priv(indio_dev);
	struct device *dev = &hub->client->dev;
	unsigned int i;
	int ret = 0;

	if (mask != IIO_CHAN_INFO_SAMP_FREQ)
		return -EINVAL;

	for (i = 0; i < ARRAY_SIZE(st_hub_accel_odr_avail); i++)
		if (val == st_hub_accel_odr_avail[i] && !val2)
			break;
	if (i == ARRAY_SIZE(st_hub_accel_odr_avail))
		return -EINVAL;

	/* applied now if the sensor runs, else on the next enable */
	if (pm_runtime_get_if_active(dev) > 0) {
		ret = st_hub_accel_set_odr(hub, val);
		pm_runtime_put_autosuspend(dev);
	}
	if (!ret)
		hub->odr = val;

	return ret;
}

static const struct iio_mount_matrix *
st_hub_get_mount_matrix(const struct iio_dev *indio_dev,
			const struct iio_chan_spec *chan)
{
	struct st_hub *hub = iio_priv(indio_dev);

	return &hub->orientation;
}

static const struct iio_chan_spec_ext_info st_hub_ext_info[] = {
	IIO_MOUNT_MATRIX(IIO_SHARED_BY_DIR, st_hub_get_mount_matrix),
	{ }
};

#define ST_HUB_ACCEL_CHANNEL(axis, idx)					\
{									\
	.type = IIO_ACCEL,						\
	.modified = 1,							\
	.channel2 = IIO_MOD_##axis,					\
	.address = idx,							\
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),			\
	.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE),		\
	.info_mask_shared_by_all = BIT(IIO_CHAN_INFO_SAMP_FREQ),	\
	.info_mask_shared_by_all_available =				\
		BIT(IIO_CHAN_INFO_SAMP_FREQ),				\
	.ext_info = st_hub_ext_info,					\
	.scan_index = -1,						\
}

static const struct iio_chan_spec st_hub_accel_channels[] = {
	ST_HUB_ACCEL_CHANNEL(X, 0),
	ST_HUB_ACCEL_CHANNEL(Y, 1),
	ST_HUB_ACCEL_CHANNEL(Z, 2),
};

static const struct iio_info st_hub_accel_info = {
	.read_raw = st_hub_accel_read_raw,
	.read_avail = st_hub_accel_read_avail,
	.write_raw = st_hub_accel_write_raw,
};

static int st_hub_identify(struct st_hub *hub)
{
	struct device *dev = &hub->client->dev;
	u8 cmd[2], data[5];
	u32 list;
	int ret;

	cmd[0] = ST_HUB_GLOBAL_WAI;
	ret = st_hub_query(hub, cmd, 1, data, 1);
	if (ret || data[0] != ST_HUB_WAI_LSM6DB0)
		return dev_err_probe(dev, -ENODEV,
				     "no Who-Am-I from the hub firmware (%d, 0x%02x): it is not running (the MCU may sit in its loader); not loading firmware\n",
				     ret, ret ? 0 : data[0]);

	cmd[0] = ST_HUB_GLOBAL_LIST;
	ret = st_hub_query(hub, cmd, 1, data, 4);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read the sensor list\n");

	list = get_unaligned_le32(data);
	if (!(list & BIT(ST_HUB_ACCEL_INDEX)))
		return dev_err_probe(dev, -ENODEV,
				     "hub has no accelerometer (list 0x%08x)\n",
				     list);

	cmd[0] = ST_HUB_SINGLE_SENSITIVITY;
	cmd[1] = ST_HUB_ACCEL_INDEX;
	ret = st_hub_query(hub, cmd, 2, data, 4);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read the accelerometer gain\n");

	hub->gain = get_unaligned_le32(data);
	if (!hub->gain)
		return dev_err_probe(dev, -EINVAL, "accelerometer gain is zero\n");

	cmd[0] = ST_HUB_GLOBAL_FIRMWARE_VERSION;
	ret = st_hub_query(hub, cmd, 1, data, 5);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read the firmware version\n");

	dev_info(dev, "firmware %c%c%u.%u.%u, sensors 0x%08x, accel gain %u\n",
		 isprint(data[0]) ? data[0] : '?',
		 isprint(data[1]) ? data[1] : '?',
		 data[2], data[3], data[4], list, hub->gain);

	return 0;
}

static int st_hub_runtime_suspend(struct device *dev)
{
	struct st_hub *hub = iio_priv(dev_get_drvdata(dev));

	return st_hub_accel_power(hub, false);
}

static int st_hub_runtime_resume(struct device *dev)
{
	struct st_hub *hub = iio_priv(dev_get_drvdata(dev));
	int ret;

	ret = st_hub_accel_set_odr(hub, hub->odr);
	if (ret)
		return ret;

	ret = st_hub_accel_power(hub, true);
	if (ret)
		return ret;

	hub->enabled_at = ktime_get();

	return 0;
}

static void st_hub_disable_action(void *data)
{
	struct st_hub *hub = data;

	if (!pm_runtime_status_suspended(&hub->client->dev))
		st_hub_accel_power(hub, false);
}

static int st_hub_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct gpio_desc *reset;
	struct iio_dev *indio_dev;
	struct st_hub *hub;
	int ret;

	indio_dev = devm_iio_device_alloc(dev, sizeof(*hub));
	if (!indio_dev)
		return -ENOMEM;

	hub = iio_priv(indio_dev);
	hub->client = client;
	hub->odr = st_hub_accel_odr_avail[1];
	i2c_set_clientdata(client, indio_dev);

	ret = devm_mutex_init(dev, &hub->lock);
	if (ret)
		return ret;

	ret = devm_regulator_get_enable(dev, "vdd");
	if (ret)
		return dev_err_probe(dev, ret, "failed to enable vdd\n");

	/*
	 * Held deasserted, never pulsed: a reset would drop the firmware the
	 * hub is running, and this driver does not load it back.
	 */
	reset = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(reset))
		return dev_err_probe(dev, PTR_ERR(reset), "failed to get reset gpio\n");

	hub->wake = devm_gpiod_get(dev, "wakeup", GPIOD_OUT_LOW);
	if (IS_ERR(hub->wake))
		return dev_err_probe(dev, PTR_ERR(hub->wake), "failed to get wakeup gpio\n");

	ret = st_hub_identify(hub);
	if (ret)
		return ret;

	/* an earlier kernel may have left the accelerometer running */
	ret = st_hub_accel_power(hub, false);
	if (ret)
		return dev_err_probe(dev, ret, "failed to stop the accelerometer\n");

	ret = iio_read_mount_matrix(dev, &hub->orientation);
	if (ret)
		return ret;

	if (client->irq > 0) {
		ret = devm_request_threaded_irq(dev, client->irq, NULL,
						st_hub_irq_thread, IRQF_ONESHOT,
						dev_name(dev), hub);
		if (ret)
			return dev_err_probe(dev, ret, "failed to request irq\n");
		hub->irq = client->irq;
	}

	pm_runtime_set_autosuspend_delay(dev, ST_HUB_AUTOSUSPEND_MS);
	pm_runtime_use_autosuspend(dev);
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	ret = devm_add_action_or_reset(dev, st_hub_disable_action, hub);
	if (ret)
		return ret;

	indio_dev->name = "lsm6db0_accel";
	indio_dev->info = &st_hub_accel_info;
	indio_dev->modes = INDIO_DIRECT_MODE;
	indio_dev->channels = st_hub_accel_channels;
	indio_dev->num_channels = ARRAY_SIZE(st_hub_accel_channels);

	return devm_iio_device_register(dev, indio_dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(st_hub_pm_ops, st_hub_runtime_suspend,
				 st_hub_runtime_resume, NULL);

static const struct of_device_id st_hub_of_match[] = {
	{ .compatible = "st,lsm6db0" },
	{ }
};
MODULE_DEVICE_TABLE(of, st_hub_of_match);

static const struct i2c_device_id st_hub_id[] = {
	{ "lsm6db0" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, st_hub_id);

static struct i2c_driver st_hub_driver = {
	.driver = {
		.name = "st-sensorhub-accel",
		.of_match_table = st_hub_of_match,
		.pm = pm_ptr(&st_hub_pm_ops),
	},
	.probe = st_hub_probe,
	.id_table = st_hub_id,
};
module_i2c_driver(st_hub_driver);

MODULE_DESCRIPTION("STMicroelectronics LSM6DB0 sensor hub accelerometer");
MODULE_LICENSE("GPL");
