// SPDX-License-Identifier: GPL-2.0-only
/*
 * Accelerometer, gyroscope and magnetometer of the STMicroelectronics sensor
 * hub (LSM6DB0 firmware on an STM32 MCU) found in the Xiaomi Mi Pad 1 (mocha).
 * Each is its own IIO device; they share the hub, whose exchanges are
 * serialised, and each sensor runs only while it is being read.
 *
 * The hub is an MCU that owns the inertial sensors and speaks a small command
 * protocol over I2C. Its flash holds only a loader: the application runs from
 * RAM and is lost on reset or power loss, so (as the stock kernel does at every
 * boot) the driver resets the MCU and sends the application into its RAM over
 * the loader's YMODEM-over-I2C protocol, then starts it. Nothing is written to
 * the MCU's flash, and its BOOT0 line is never touched (the board holds it
 * low). If the application already answers at probe, it is left running.
 *
 * Loader protocol (raw I2C, no prefix): 'V' then two 1-byte reads gives its
 * version; 'X' starts a YMODEM receive (packets written in 12-byte chunks,
 * CRC-16/XMODEM sent as two 1-byte writes, ACK read back as one byte); 'N'
 * runs the received application.
 *
 * Protocol (from the downstream st_sensor_hub driver, Denis Ciocca, ST):
 *  - command:  write { 0x00, opcode, args... }
 *  - reply:    write { 0x80 }, repeated start, read n bytes (2 when n == 1)
 *  - a wake line is raised around every exchange; the hub pulses its
 *    interrupt line (rising edge) when it has data ready, and the host
 *    answers by reading the data-ready mask (GLOBAL_DRDY).
 *  - sensors are addressed by index (0 accelerometer, 1 magnetometer,
 *    2 gyroscope; the rest are virtual sensors of the hub's fusion). The
 *    gain (SINGLE_SENSITIVITY) is in micro units of m/s^2, gauss and rad/s
 *    per LSB, and the hub reports all of them in the Android device frame.
 *
 * Based on the GPL downstream driver:
 * Copyright 2014 STMicroelectronics Inc.
 * Copyright (C) 2016 XiaoMi, Inc.
 */

#include <linux/array_size.h>
#include <linux/bits.h>
#include <linux/crc-itu-t.h>
#include <linux/ctype.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/jiffies.h>
#include <linux/ktime.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pm.h>
#include <linux/property.h>
#include <linux/regulator/consumer.h>
#include <linux/unaligned.h>
#include <linux/units.h>
#include <linux/workqueue.h>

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
#define ST_HUB_MAGN_INDEX		1
#define ST_HUB_GYRO_INDEX		2

/* x, y, z as s16; the magnetometer adds its calibration accuracy */
#define ST_HUB_AXES_PAYLOAD		6
#define ST_HUB_MAGN_PAYLOAD		7

#define ST_HUB_MAX_REPLY		8

/* wake line timing of the downstream driver */
#define ST_HUB_WAKE_LOW_US		(10 * USEC_PER_MSEC)
#define ST_HUB_WAKE_HIGH_US		(20 * USEC_PER_MSEC)

/* a sensor is switched off once it has not been read for this long */
#define ST_HUB_IDLE_OFF_MS		2000

#define ST_HUB_FW_DEFAULT		"xiaomi/mocha-sensorhub.bin"
#define ST_HUB_FW_NAME			"lsm6db0"

/* loader (YMODEM over I2C) */
#define ST_HUB_LD_VERSION		'V'
#define ST_HUB_LD_RECEIVE		'X'
#define ST_HUB_LD_RUN			'N'
#define ST_HUB_LD_SOH			0x01
#define ST_HUB_LD_STX			0x02
#define ST_HUB_LD_EOT			0x04
#define ST_HUB_LD_ACK			0x06
#define ST_HUB_LD_PAD			0x1a
#define ST_HUB_LD_HDR			3
#define ST_HUB_LD_BLK			128
#define ST_HUB_LD_BLK_1K		1024
#define ST_HUB_LD_CHUNK			12
#define ST_HUB_LD_TRIES			10
#define ST_HUB_LD_STEP_US		(5 * USEC_PER_MSEC)
#define ST_HUB_RESET_US			(10 * USEC_PER_MSEC)
#define ST_HUB_RESET_SETTLE_MS		100
#define ST_HUB_RUN_SETTLE_MS		200

enum st_hub_sensor_id {
	ST_HUB_ACCEL,
	ST_HUB_GYRO,
	ST_HUB_MAGN,
	ST_HUB_NUM_SENSORS
};

struct st_hub_sensor_desc {
	const char *name;
	const struct iio_chan_spec *channels;
	unsigned int num_channels;
	const int *odr_avail;
	unsigned int num_odr;
	u8 index;
	u8 payload;
};

struct st_hub;

struct st_hub_sensor {
	struct iio_dev *indio_dev;
	struct st_hub *hub;
	const struct st_hub_sensor_desc *desc;
	/* switches the sensor off once it is left idle */
	struct delayed_work off_work;
	/* protects on, enabled_at and odr; held across a whole read */
	struct mutex lock;
	ktime_t enabled_at;
	unsigned int odr;
	u32 gain;
	bool on;
};

struct st_hub {
	struct i2c_client *client;
	struct gpio_desc *wake;
	struct gpio_desc *reset;
	/* the application image, kept to load it again after a power loss */
	const struct firmware *fw;
	/* serialises every exchange with the hub, and the wake line */
	struct mutex lock;
	struct iio_mount_matrix orientation;
	struct st_hub_sensor *sensors[ST_HUB_NUM_SENSORS];
	int irq;
	/* held in reset: the application could not be started */
	bool held;
	u8 pkt[ST_HUB_LD_HDR + ST_HUB_LD_BLK_1K];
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

static int st_hub_ld_write(struct st_hub *hub, const u8 *buf, size_t len)
{
	int ret;

	ret = i2c_master_send(hub->client, buf, len);
	if (ret < 0)
		return ret;

	return ret == len ? 0 : -EIO;
}

static int st_hub_ld_byte(struct st_hub *hub, u8 c)
{
	return st_hub_ld_write(hub, &c, 1);
}

static int st_hub_ld_read(struct st_hub *hub, u8 *c)
{
	int ret;

	ret = i2c_master_recv(hub->client, c, 1);
	if (ret < 0)
		return ret;

	return ret == 1 ? 0 : -EIO;
}

/* One YMODEM packet: header, payload in 12-byte writes, CRC, then its ACK. */
static int st_hub_ld_packet(struct st_hub *hub, u8 blk, const u8 *data,
			    size_t len, size_t size)
{
	u8 *pkt = hub->pkt;
	size_t total = ST_HUB_LD_HDR + size, off, n;
	unsigned int try;
	u16 crc;
	u8 ack = 0;
	int ret = -EIO;

	pkt[0] = size == ST_HUB_LD_BLK_1K ? ST_HUB_LD_STX : ST_HUB_LD_SOH;
	pkt[1] = blk;
	pkt[2] = 0xff - blk;
	if (len)
		memcpy(&pkt[ST_HUB_LD_HDR], data, len);
	/* data blocks are padded with SUB, block 0 with zeros */
	memset(&pkt[ST_HUB_LD_HDR + len], blk ? ST_HUB_LD_PAD : 0, size - len);
	crc = crc_itu_t(0, &pkt[ST_HUB_LD_HDR], size);

	for (try = 0; try < ST_HUB_LD_TRIES; try++) {
		for (off = 0; off < total; off += n) {
			n = min_t(size_t, total - off, ST_HUB_LD_CHUNK);
			ret = st_hub_ld_write(hub, &pkt[off], n);
			if (ret)
				break;
		}
		if (!ret)
			ret = st_hub_ld_byte(hub, crc >> 8);
		if (!ret)
			ret = st_hub_ld_byte(hub, crc & 0xff);

		fsleep(ST_HUB_LD_STEP_US);
		if (!ret)
			ret = st_hub_ld_read(hub, &ack);
		if (!ret && ack == ST_HUB_LD_ACK)
			return 0;
		if (!ret)
			ret = -EIO;
	}

	dev_err(&hub->client->dev, "loader: no ACK for block %u (%d, 0x%02x)\n",
		blk, ret, ack);

	return ret;
}

static int st_hub_ld_send(struct st_hub *hub, const struct firmware *fw)
{
	struct device *dev = &hub->client->dev;
	size_t off = 0, size, len;
	unsigned int try;
	u8 name[ST_HUB_LD_BLK];
	u8 blk = 1, ack = 0;
	int ret;

	ret = st_hub_ld_byte(hub, ST_HUB_LD_RECEIVE);
	if (ret)
		return ret;
	fsleep(ST_HUB_LD_STEP_US);

	/* block 0: "name\0size" */
	len = strscpy(name, ST_HUB_FW_NAME, sizeof(name)) + 1;
	len += scnprintf(&name[len], sizeof(name) - len, "%zu", fw->size);
	ret = st_hub_ld_packet(hub, 0, name, len, ST_HUB_LD_BLK);
	if (ret)
		return ret;

	while (off < fw->size) {
		size = fw->size - off >= ST_HUB_LD_BLK_1K ?
		       ST_HUB_LD_BLK_1K : ST_HUB_LD_BLK;
		len = min(size, fw->size - off);
		ret = st_hub_ld_packet(hub, blk, &fw->data[off], len, size);
		if (ret)
			return ret;
		off += len;
		blk++;
	}

	for (try = 0; try < ST_HUB_LD_TRIES; try++) {
		ret = st_hub_ld_byte(hub, ST_HUB_LD_EOT);
		fsleep(ST_HUB_LD_STEP_US);
		if (!ret)
			ret = st_hub_ld_read(hub, &ack);
		if (!ret && ack == ST_HUB_LD_ACK)
			break;
	}
	if (try == ST_HUB_LD_TRIES) {
		dev_err(dev, "loader: no ACK for EOT (%d, 0x%02x)\n", ret, ack);
		return ret ?: -EIO;
	}

	/* empty block 0 ends the batch */
	ret = st_hub_ld_packet(hub, 0, NULL, 0, ST_HUB_LD_BLK);
	if (ret)
		return ret;
	fsleep(ST_HUB_LD_STEP_US);

	ret = st_hub_ld_byte(hub, ST_HUB_LD_RUN);
	if (ret)
		return ret;
	msleep(ST_HUB_RUN_SETTLE_MS);

	dev_dbg(dev, "loader: sent %zu bytes in %u blocks\n", fw->size, blk - 1);

	return 0;
}

/* Reset the MCU into its loader and start the application from RAM. */
static int st_hub_load(struct st_hub *hub)
{
	struct device *dev = &hub->client->dev;
	u8 ver[2];
	int ret;

	guard(mutex)(&hub->lock);

	gpiod_set_value_cansleep(hub->wake, 0);
	gpiod_set_value_cansleep(hub->reset, 1);
	fsleep(ST_HUB_RESET_US);
	gpiod_set_value_cansleep(hub->reset, 0);
	msleep(ST_HUB_RESET_SETTLE_MS);

	ret = st_hub_ld_byte(hub, ST_HUB_LD_VERSION);
	if (ret)
		return dev_err_probe(dev, ret, "loader does not answer\n");
	fsleep(ST_HUB_LD_STEP_US);
	ret = st_hub_ld_read(hub, &ver[0]);
	if (!ret)
		ret = st_hub_ld_read(hub, &ver[1]);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read the loader version\n");

	dev_info(dev, "loader %02x v%u.%u, loading %zu bytes\n", ver[1],
		 ver[0] >> 4, ver[0] & 0xf, hub->fw->size);

	ret = st_hub_ld_send(hub, hub->fw);
	if (ret)
		return dev_err_probe(dev, ret, "failed to load the application\n");

	return 0;
}

static int st_hub_sensor_set_odr(struct st_hub_sensor *s, unsigned int hz)
{
	unsigned int ms = MSEC_PER_SEC / hz;
	u8 cmd[] = { ST_HUB_SINGLE_SAMPL_FREQ, s->desc->index,
		     ms & 0xff, (ms >> 8) & 0xff };

	return st_hub_send(s->hub, cmd, sizeof(cmd));
}

static int st_hub_sensor_power(struct st_hub_sensor *s, bool on)
{
	u8 cmd[] = { on ? ST_HUB_SINGLE_ENABLE : ST_HUB_SINGLE_DISABLE,
		     s->desc->index };

	return st_hub_send(s->hub, cmd, sizeof(cmd));
}

/* Switch the sensor off; with its lock held. */
static void st_hub_sensor_off(struct st_hub_sensor *s)
{
	if (!s->on)
		return;

	/* a hub that does not answer has lost the sensor's state anyway */
	if (st_hub_sensor_power(s, false))
		dev_dbg(&s->hub->client->dev, "%s: failed to switch off\n",
			s->desc->name);
	s->on = false;
}

static void st_hub_sensor_off_work(struct work_struct *work)
{
	struct st_hub_sensor *s = container_of(to_delayed_work(work),
					       struct st_hub_sensor, off_work);

	guard(mutex)(&s->lock);

	/* read again meanwhile: the read queued a later run */
	if (delayed_work_pending(&s->off_work))
		return;

	st_hub_sensor_off(s);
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

static int st_hub_sensor_read_axis(struct st_hub_sensor *s, unsigned int axis,
				   int *val)
{
	u8 cmd[] = { ST_HUB_SINGLE_READ, s->desc->index };
	u8 data[ST_HUB_MAX_REPLY];
	s64 settle_us;
	int ret;

	guard(mutex)(&s->lock);

	if (!s->on) {
		ret = st_hub_sensor_set_odr(s, s->odr);
		if (!ret)
			ret = st_hub_sensor_power(s, true);
		if (ret)
			return ret;
		s->on = true;
		s->enabled_at = ktime_get();
	}

	/* downstream waits two sample periods after enabling */
	settle_us = 2 * USEC_PER_SEC / s->odr -
		    ktime_us_delta(ktime_get(), s->enabled_at);
	if (settle_us > 0)
		fsleep(settle_us);

	ret = st_hub_query(s->hub, cmd, sizeof(cmd), data, s->desc->payload);

	/* (re)arm the switch-off while still holding the lock */
	mod_delayed_work(system_power_efficient_wq, &s->off_work,
			 msecs_to_jiffies(ST_HUB_IDLE_OFF_MS));

	if (ret)
		return ret;

	*val = (s16)get_unaligned_le16(&data[2 * axis]);

	return IIO_VAL_INT;
}

static int st_hub_read_raw(struct iio_dev *indio_dev,
			   struct iio_chan_spec const *chan,
			   int *val, int *val2, long mask)
{
	struct st_hub_sensor *s = iio_priv(indio_dev);

	switch (mask) {
	case IIO_CHAN_INFO_RAW:
		return st_hub_sensor_read_axis(s, chan->address, val);
	case IIO_CHAN_INFO_SCALE:
		/* the hub reports micro m/s^2, gauss or rad/s per LSB */
		*val = s->gain / MICRO;
		*val2 = s->gain % MICRO;
		return IIO_VAL_INT_PLUS_MICRO;
	case IIO_CHAN_INFO_SAMP_FREQ:
		*val = s->odr;
		return IIO_VAL_INT;
	default:
		return -EINVAL;
	}
}

static int st_hub_read_avail(struct iio_dev *indio_dev,
			     struct iio_chan_spec const *chan,
			     const int **vals, int *type, int *length,
			     long mask)
{
	struct st_hub_sensor *s = iio_priv(indio_dev);

	switch (mask) {
	case IIO_CHAN_INFO_SAMP_FREQ:
		*vals = s->desc->odr_avail;
		*type = IIO_VAL_INT;
		*length = s->desc->num_odr;
		return IIO_AVAIL_LIST;
	default:
		return -EINVAL;
	}
}

static int st_hub_write_raw(struct iio_dev *indio_dev,
			    struct iio_chan_spec const *chan,
			    int val, int val2, long mask)
{
	struct st_hub_sensor *s = iio_priv(indio_dev);
	unsigned int i;
	int ret;

	if (mask != IIO_CHAN_INFO_SAMP_FREQ)
		return -EINVAL;

	for (i = 0; i < s->desc->num_odr; i++)
		if (val == s->desc->odr_avail[i] && !val2)
			break;
	if (i == s->desc->num_odr)
		return -EINVAL;

	guard(mutex)(&s->lock);

	/* applied now if the sensor runs, else on the next enable */
	if (s->on) {
		ret = st_hub_sensor_set_odr(s, val);
		if (ret)
			return ret;
	}
	s->odr = val;

	return 0;
}

static const struct iio_mount_matrix *
st_hub_get_mount_matrix(const struct iio_dev *indio_dev,
			const struct iio_chan_spec *chan)
{
	struct st_hub_sensor *s = iio_priv(indio_dev);

	return &s->hub->orientation;
}

static const struct iio_chan_spec_ext_info st_hub_ext_info[] = {
	IIO_MOUNT_MATRIX(IIO_SHARED_BY_DIR, st_hub_get_mount_matrix),
	{ }
};

#define ST_HUB_CHANNEL(_type, axis, idx, _ext_info)			\
{									\
	.type = _type,							\
	.modified = 1,							\
	.channel2 = IIO_MOD_##axis,					\
	.address = idx,							\
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),			\
	.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE),		\
	.info_mask_shared_by_all = BIT(IIO_CHAN_INFO_SAMP_FREQ),	\
	.info_mask_shared_by_all_available =				\
		BIT(IIO_CHAN_INFO_SAMP_FREQ),				\
	.ext_info = _ext_info,						\
	.scan_index = -1,						\
}

/*
 * The mount matrix of the device tree is the accelerometer's alone: the hub
 * reports specific force (+1 g on the axis pointing up) where iio-sensor-proxy
 * wants the gravity vector, so it is a sign flip of every axis rather than a
 * rotation. Angular rate and magnetic field come in the Android device frame,
 * which is the board's own, so they carry no matrix (identity).
 */
static const struct iio_chan_spec st_hub_accel_channels[] = {
	ST_HUB_CHANNEL(IIO_ACCEL, X, 0, st_hub_ext_info),
	ST_HUB_CHANNEL(IIO_ACCEL, Y, 1, st_hub_ext_info),
	ST_HUB_CHANNEL(IIO_ACCEL, Z, 2, st_hub_ext_info),
};

static const struct iio_chan_spec st_hub_gyro_channels[] = {
	ST_HUB_CHANNEL(IIO_ANGL_VEL, X, 0, NULL),
	ST_HUB_CHANNEL(IIO_ANGL_VEL, Y, 1, NULL),
	ST_HUB_CHANNEL(IIO_ANGL_VEL, Z, 2, NULL),
};

static const struct iio_chan_spec st_hub_magn_channels[] = {
	ST_HUB_CHANNEL(IIO_MAGN, X, 0, NULL),
	ST_HUB_CHANNEL(IIO_MAGN, Y, 1, NULL),
	ST_HUB_CHANNEL(IIO_MAGN, Z, 2, NULL),
};

static const int st_hub_accel_odr_avail[] = { 5, 15, 50, 100 };
static const int st_hub_gyro_odr_avail[] = { 5, 15, 50, 200 };
static const int st_hub_magn_odr_avail[] = { 5, 15, 50, 100 };

static const struct st_hub_sensor_desc st_hub_sensor_descs[] = {
	[ST_HUB_ACCEL] = {
		.name = "lsm6db0_accel",
		.channels = st_hub_accel_channels,
		.num_channels = ARRAY_SIZE(st_hub_accel_channels),
		.odr_avail = st_hub_accel_odr_avail,
		.num_odr = ARRAY_SIZE(st_hub_accel_odr_avail),
		.index = ST_HUB_ACCEL_INDEX,
		.payload = ST_HUB_AXES_PAYLOAD,
	},
	[ST_HUB_GYRO] = {
		.name = "lsm6db0_gyro",
		.channels = st_hub_gyro_channels,
		.num_channels = ARRAY_SIZE(st_hub_gyro_channels),
		.odr_avail = st_hub_gyro_odr_avail,
		.num_odr = ARRAY_SIZE(st_hub_gyro_odr_avail),
		.index = ST_HUB_GYRO_INDEX,
		.payload = ST_HUB_AXES_PAYLOAD,
	},
	[ST_HUB_MAGN] = {
		.name = "lsm6db0_magn",
		.channels = st_hub_magn_channels,
		.num_channels = ARRAY_SIZE(st_hub_magn_channels),
		.odr_avail = st_hub_magn_odr_avail,
		.num_odr = ARRAY_SIZE(st_hub_magn_odr_avail),
		.index = ST_HUB_MAGN_INDEX,
		.payload = ST_HUB_MAGN_PAYLOAD,
	},
};

static const struct iio_info st_hub_info = {
	.read_raw = st_hub_read_raw,
	.read_avail = st_hub_read_avail,
	.write_raw = st_hub_write_raw,
};

static bool st_hub_app_running(struct st_hub *hub)
{
	u8 cmd = ST_HUB_GLOBAL_WAI, wai;

	return !st_hub_query(hub, &cmd, 1, &wai, 1) &&
	       wai == ST_HUB_WAI_LSM6DB0;
}

static int st_hub_identify(struct st_hub *hub, u32 *list)
{
	struct device *dev = &hub->client->dev;
	u8 cmd, data[5];
	int ret;

	cmd = ST_HUB_GLOBAL_LIST;
	ret = st_hub_query(hub, &cmd, 1, data, 4);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read the sensor list\n");

	*list = get_unaligned_le32(data);

	cmd = ST_HUB_GLOBAL_FIRMWARE_VERSION;
	ret = st_hub_query(hub, &cmd, 1, data, 5);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read the firmware version\n");

	dev_info(dev, "firmware %c%c%u.%u.%u, sensors 0x%08x\n",
		 isprint(data[0]) ? data[0] : '?',
		 isprint(data[1]) ? data[1] : '?',
		 data[2], data[3], data[4], *list);

	return 0;
}

static int st_hub_read_gain(struct st_hub *hub, u8 index, u32 *gain)
{
	u8 cmd[] = { ST_HUB_SINGLE_SENSITIVITY, index };
	u8 data[4];
	int ret;

	ret = st_hub_query(hub, cmd, sizeof(cmd), data, sizeof(data));
	if (ret)
		return ret;

	*gain = get_unaligned_le32(data);

	return *gain ? 0 : -EINVAL;
}

/*
 * Set up one sensor: NULL if the hub does not have it (the accelerometer is
 * required), else switched off and ready to be registered.
 */
static struct st_hub_sensor *st_hub_sensor_init(struct st_hub *hub,
						enum st_hub_sensor_id id,
						u32 list)
{
	const struct st_hub_sensor_desc *desc = &st_hub_sensor_descs[id];
	struct device *dev = &hub->client->dev;
	struct iio_dev *indio_dev;
	struct st_hub_sensor *s;
	u32 gain;
	int ret;

	if (!(list & BIT(desc->index))) {
		if (id == ST_HUB_ACCEL)
			return ERR_PTR(dev_err_probe(dev, -ENODEV,
						     "hub has no accelerometer\n"));
		dev_info(dev, "hub has no sensor %u, %s left out\n",
			 desc->index, desc->name);
		return NULL;
	}

	ret = st_hub_read_gain(hub, desc->index, &gain);
	if (ret) {
		if (id == ST_HUB_ACCEL)
			return ERR_PTR(dev_err_probe(dev, ret,
						     "no accelerometer gain\n"));
		dev_warn(dev, "no gain for sensor %u (%d), %s left out\n",
			 desc->index, ret, desc->name);
		return NULL;
	}

	indio_dev = devm_iio_device_alloc(dev, sizeof(*s));
	if (!indio_dev)
		return ERR_PTR(-ENOMEM);

	s = iio_priv(indio_dev);
	s->indio_dev = indio_dev;
	s->hub = hub;
	s->desc = desc;
	s->gain = gain;
	/*
	 * Lowest rate by default: the sensors are only polled (iio-sensor-proxy
	 * reads the accelerometer for autorotation), and every sample the hub
	 * takes raises a data-ready interrupt that costs an I2C exchange. At
	 * 15 Hz that kept the I2C bus and the CPUs busy ~300 wakeups/s on an
	 * idle desktop. Faster rates stay available in sampling_frequency.
	 */
	s->odr = desc->odr_avail[0];
	INIT_DELAYED_WORK(&s->off_work, st_hub_sensor_off_work);

	ret = devm_mutex_init(dev, &s->lock);
	if (ret)
		return ERR_PTR(ret);

	/* an earlier kernel may have left the sensor running */
	ret = st_hub_sensor_power(s, false);
	if (ret)
		return ERR_PTR(dev_err_probe(dev, ret, "failed to stop %s\n",
					     desc->name));

	indio_dev->name = desc->name;
	indio_dev->info = &st_hub_info;
	indio_dev->modes = INDIO_DIRECT_MODE;
	indio_dev->channels = desc->channels;
	indio_dev->num_channels = desc->num_channels;

	dev_dbg(dev, "%s: sensor %u, gain %u\n", desc->name, desc->index, gain);

	return s;
}

/* Stop the idle timers and switch every sensor off. */
static void st_hub_sensors_off(struct st_hub *hub)
{
	struct st_hub_sensor *s;
	unsigned int i;

	for (i = 0; i < ST_HUB_NUM_SENSORS; i++) {
		s = hub->sensors[i];
		if (!s)
			continue;

		cancel_delayed_work_sync(&s->off_work);
		scoped_guard(mutex, &s->lock)
			st_hub_sensor_off(s);
	}
}

static void st_hub_sensors_off_action(void *data)
{
	st_hub_sensors_off(data);
}

static void st_hub_release_fw(void *data)
{
	release_firmware(data);
}

/*
 * Make sure the application runs: leave it alone if it already answers (a
 * warm reboot keeps it), else reset the MCU and load it.
 */
static int st_hub_start(struct st_hub *hub)
{
	struct device *dev = &hub->client->dev;

	if (st_hub_app_running(hub))
		return 0;

	if (!hub->fw)
		return -ENOENT;

	if (st_hub_load(hub))
		return -EIO;

	if (!st_hub_app_running(hub))
		return dev_err_probe(dev, -EIO,
				     "application loaded but no Who-Am-I\n");

	return 0;
}

/*
 * An MCU that does not run the application (no image to load, or loading
 * failed) can be left in a state where it holds the bus: every other device on
 * it (on the Mi Pad: the backlight, the codec, the speaker amplifiers) then
 * fails with arbitration lost, and the state survives a warm reboot because
 * nothing resets the MCU. Keep it in reset instead, and stay bound so that the
 * reset line stays claimed (released, the pin goes back to its pull-up).
 */
static void st_hub_hold(struct st_hub *hub)
{
	gpiod_set_value_cansleep(hub->reset, 1);
	hub->held = true;
}

static int st_hub_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	const char *fw_name = ST_HUB_FW_DEFAULT;
	struct st_hub_sensor *s;
	struct st_hub *hub;
	unsigned int i;
	u32 list;
	int ret;

	hub = devm_kzalloc(dev, sizeof(*hub), GFP_KERNEL);
	if (!hub)
		return -ENOMEM;

	hub->client = client;
	i2c_set_clientdata(client, hub);

	ret = devm_mutex_init(dev, &hub->lock);
	if (ret)
		return ret;

	ret = devm_regulator_get_enable(dev, "vdd");
	if (ret)
		return dev_err_probe(dev, ret, "failed to enable vdd\n");

	/* claimed deasserted: only pulsed when the application has to be loaded */
	hub->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(hub->reset))
		return dev_err_probe(dev, PTR_ERR(hub->reset), "failed to get reset gpio\n");

	hub->wake = devm_gpiod_get(dev, "wakeup", GPIOD_OUT_LOW);
	if (IS_ERR(hub->wake))
		return dev_err_probe(dev, PTR_ERR(hub->wake), "failed to get wakeup gpio\n");

	device_property_read_string(dev, "firmware-name", &fw_name);
	ret = firmware_request_nowarn(&hub->fw, fw_name, dev);
	if (ret) {
		hub->fw = NULL;
	} else {
		ret = devm_add_action_or_reset(dev, st_hub_release_fw,
					       (void *)hub->fw);
		if (ret)
			return ret;
	}

	ret = st_hub_start(hub);
	if (ret == -EPROBE_DEFER)
		return ret;
	if (ret) {
		st_hub_hold(hub);
		if (ret == -ENOENT)
			dev_warn(dev, "sensor hub app %s not found; hub held in reset, sensors unavailable\n",
				 fw_name);
		else
			dev_warn(dev, "sensor hub not running (%d); hub held in reset, sensors unavailable\n",
				 ret);
		return 0;
	}
	if (!hub->fw)
		dev_warn(dev, "sensor hub app %s not found; it cannot be reloaded after a power loss\n",
			 fw_name);

	ret = st_hub_identify(hub, &list);
	if (ret)
		return ret;

	ret = iio_read_mount_matrix(dev, &hub->orientation);
	if (ret)
		return ret;

	for (i = 0; i < ST_HUB_NUM_SENSORS; i++) {
		s = st_hub_sensor_init(hub, i, list);
		if (IS_ERR(s))
			return PTR_ERR(s);
		hub->sensors[i] = s;
	}

	if (client->irq > 0) {
		ret = devm_request_threaded_irq(dev, client->irq, NULL,
						st_hub_irq_thread, IRQF_ONESHOT,
						dev_name(dev), hub);
		if (ret)
			return dev_err_probe(dev, ret, "failed to request irq\n");
		hub->irq = client->irq;
	}

	/* switches the sensors off again once their IIO devices are gone */
	ret = devm_add_action_or_reset(dev, st_hub_sensors_off_action, hub);
	if (ret)
		return ret;

	for (i = 0; i < ST_HUB_NUM_SENSORS; i++) {
		s = hub->sensors[i];
		if (!s)
			continue;

		ret = devm_iio_device_register(dev, s->indio_dev);
		if (ret)
			return dev_err_probe(dev, ret, "failed to register %s\n",
					     s->desc->name);
	}

	return 0;
}

static int st_hub_suspend(struct device *dev)
{
	struct st_hub *hub = dev_get_drvdata(dev);

	if (hub->held)
		return 0;
	st_hub_sensors_off(hub);

	return 0;
}

static int st_hub_resume(struct device *dev)
{
	struct st_hub *hub = dev_get_drvdata(dev);
	int ret;

	if (hub->held)
		return 0;

	/*
	 * The application is gone if the hub lost power: load it again. The
	 * sensors are off and switched on again by their next read.
	 */
	if (hub->irq > 0)
		disable_irq(hub->irq);
	ret = st_hub_start(hub);
	if (hub->irq > 0)
		enable_irq(hub->irq);
	if (ret)
		dev_err(dev, "sensor hub application not running after resume (%d)\n",
			ret);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(st_hub_pm_ops, st_hub_suspend, st_hub_resume);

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
		.pm = pm_sleep_ptr(&st_hub_pm_ops),
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
	},
	.probe = st_hub_probe,
	.id_table = st_hub_id,
};
module_i2c_driver(st_hub_driver);

MODULE_DESCRIPTION("STMicroelectronics LSM6DB0 sensor hub accel, gyro and magnetometer");
MODULE_LICENSE("GPL");
