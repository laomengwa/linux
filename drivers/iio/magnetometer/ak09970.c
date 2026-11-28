// SPDX-License-Identifier: GPL-2.0-only
/*
 * Asahi Kasei AK09970 3-axis magnetometer
 *
 * The AK09970 is an I2C magnetometer with a 16-bit output whose least
 * significant bit is 1.1 uT.  Measurements run either once on request or
 * continuously at a selectable rate; this driver uses the continuous modes
 * so a read always returns the latest sample.
 *
 * Copyright (c) 2026 GengWei1997 <gw19970326@gmail.com>
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>

#include <linux/iio/iio.h>

#define AK09970_REG_WIA			0x00
#define AK09970_REG_ST1			0x17
#define AK09970_REG_HXL			0x18
#define AK09970_REG_ST2			0x1e
#define AK09970_REG_CNTL2		0x21
#define AK09970_REG_RESET		0x30

/* ST1, the six data bytes and ST2 are one block, read in one transfer. */
#define AK09970_BLOCK_LEN		8

/*
 * A sample is available within one period of the selected rate after the
 * part leaves power-down, so this only has to cover the rate change.
 */
#define AK09970_DRDY_TIMEOUT_MS		100

#define AK09970_RESET_DATA		0x01

/* The identification registers read 0x48, 0xc0. */
#define AK09970_WIA0			0x48
#define AK09970_WIA1			0xc0

#define AK09970_ST1_DRDY		BIT(0)
#define AK09970_ST1_DOR			BIT(1)

#define AK09970_MODE_MASK		GENMASK(3, 0)
#define AK09970_MODE_POWERDOWN		0x00
#define AK09970_MODE_CONTINUOUS_10HZ	0x08
#define AK09970_MODE_CONTINUOUS_20HZ	0x0a
#define AK09970_MODE_CONTINUOUS_50HZ	0x0c
#define AK09970_MODE_CONTINUOUS_100HZ	0x0e

/*
 * One least significant bit is 1.1 uT, which is 0.011 gauss.  The IIO
 * magnetometer scale is reported in gauss.
 */
#define AK09970_SCALE_INT		0
#define AK09970_SCALE_MICRO		11000

#define AK09970_MAX_FREQ_HZ		100
#define AK09970_DEFAULT_FREQ_HZ		50

struct ak09970_data {
	struct i2c_client *client;
	struct regulator *vdd;
	struct gpio_desc *reset;
	struct mutex lock;		/* serialises mode changes and reads */
	unsigned int mode;
	int freq_hz;
};

static const int ak09970_freqs[] = { 10, 20, 50, 100 };

static int ak09970_write_reg(struct ak09970_data *data, u8 reg, u8 val)
{
	return i2c_smbus_write_byte_data(data->client, reg, val);
}

static int ak09970_read_wia(struct ak09970_data *data)
{
	u8 wia[2];
	int ret;

	ret = i2c_smbus_read_i2c_block_data(data->client, AK09970_REG_WIA,
					    sizeof(wia), wia);
	if (ret < 0) {
		/* No answer at the address: unpowered, held in reset, or a
		 * wrong bus/address in the description.
		 */
		dev_info(&data->client->dev,
			 "no answer at 0x%02x: %d\n", data->client->addr, ret);
		return ret;
	}

	if (wia[0] != AK09970_WIA0 || wia[1] != AK09970_WIA1) {
		dev_info(&data->client->dev,
			 "unexpected identification %02x %02x\n", wia[0], wia[1]);
		return -ENXIO;
	}

	return 0;
}

/*
 * Bring the chip out of reset and verify it.  The board keeps the reset
 * line asserted in its default pin state, so the line has to be released
 * before the chip answers; the raw read first is a cheap check for the
 * case where it is already running (a warm reboot, or a line that the
 * pin controller left deasserted).
 */
static int ak09970_power_on(struct ak09970_data *data)
{
	int ret;

	ret = regulator_enable(data->vdd);
	if (ret)
		return ret;

	/* Power-up time from the datasheet. */
	usleep_range(5000, 6000);

	ret = ak09970_read_wia(data);
	if (!ret)
		return 0;

	if (!data->reset) {
		regulator_disable(data->vdd);
		return ret;
	}

	dev_info(&data->client->dev, "pulsing reset (vdd %s)\n",
		 regulator_is_enabled(data->vdd) > 0 ? "on" : "off");

	gpiod_set_value_cansleep(data->reset, 1);
	usleep_range(2000, 3000);
	gpiod_set_value_cansleep(data->reset, 0);
	usleep_range(10000, 11000);

	ret = ak09970_read_wia(data);
	if (ret) {
		regulator_disable(data->vdd);
		return ret;
	}

	return 0;
}

static void ak09970_power_off(struct ak09970_data *data)
{
	ak09970_write_reg(data, AK09970_REG_CNTL2, AK09970_MODE_POWERDOWN);
	regulator_disable(data->vdd);
}

static int ak09970_set_mode(struct ak09970_data *data, unsigned int mode)
{
	int ret;

	if (data->mode == mode)
		return 0;

	ret = ak09970_write_reg(data, AK09970_REG_CNTL2, mode);
	if (ret)
		return ret;

	/*
	 * Check that the part accepted the mode instead of assuming it did:
	 * a part that stays in power-down answers on the bus but never sets
	 * ST1, which otherwise looks like a driver problem.
	 */
	ret = i2c_smbus_read_byte_data(data->client, AK09970_REG_CNTL2);
	if (ret < 0)
		return ret;

	if ((ret & AK09970_MODE_MASK) != mode) {
		dev_warn(&data->client->dev,
			 "mode 0x%02x not applied, CNTL2 reads 0x%02x\n",
			 mode, ret);
		return -EIO;
	}

	data->mode = mode;

	return 0;
}

static int ak09970_get_mode(int freq_hz)
{
	switch (freq_hz) {
	case 10:
		return AK09970_MODE_CONTINUOUS_10HZ;
	case 20:
		return AK09970_MODE_CONTINUOUS_20HZ;
	case 50:
		return AK09970_MODE_CONTINUOUS_50HZ;
	case 100:
		return AK09970_MODE_CONTINUOUS_100HZ;
	default:
		return -EINVAL;
	}
}

/*
 * Read the three axes.  ST1, the data and ST2 have to be fetched together:
 * reading ST2 ends the measurement access window, and reading a single
 * sample is what frees the registers for the next one.
 *
 * ST1.DRDY is polled rather than trusted blindly.  The part needs a sample
 * period after it leaves power-down, so the very first read after the
 * device is resumed is normally not ready yet; returning -EAGAIN there made
 * every userspace read fail.
 */
static int ak09970_read_xyz(struct ak09970_data *data, s16 xyz[3])
{
	unsigned long timeout = jiffies +
				msecs_to_jiffies(AK09970_DRDY_TIMEOUT_MS);
	u8 buf[AK09970_BLOCK_LEN];
	int ret, i;

	for (;;) {
		ret = i2c_smbus_read_i2c_block_data(data->client,
						    AK09970_REG_ST1,
						    AK09970_BLOCK_LEN, buf);
		if (ret < 0)
			return ret;

		/* An overrun still leaves the latest sample valid. */
		if ((buf[0] & AK09970_ST1_DRDY) || (buf[0] & AK09970_ST1_DOR))
			break;

		if (time_after(jiffies, timeout)) {
			dev_warn_ratelimited(&data->client->dev,
					     "no sample ready, ST1 0x%02x\n",
					     buf[0]);
			break;
		}

		usleep_range(2000, 3000);
	}

	for (i = 0; i < 3; i++)
		xyz[i] = (s16)(buf[1 + i * 2] | (buf[2 + i * 2] << 8));

	return 0;
}

static int ak09970_read_raw(struct iio_dev *indio_dev,
			    struct iio_chan_spec const *chan,
			    int *val, int *val2, long mask)
{
	struct ak09970_data *data = iio_priv(indio_dev);
	s16 xyz[3];
	int ret;

	switch (mask) {
	case IIO_CHAN_INFO_RAW:
		if (!iio_device_claim_direct(indio_dev))
			return -EBUSY;

		ret = pm_runtime_resume_and_get(&data->client->dev);
		if (ret < 0)
			goto release;

		mutex_lock(&data->lock);
		ret = ak09970_read_xyz(data, xyz);
		mutex_unlock(&data->lock);
		pm_runtime_put_autosuspend(&data->client->dev);
release:
		iio_device_release_direct(indio_dev);
		if (ret)
			return ret;

		*val = xyz[chan->address];
		return IIO_VAL_INT;
	case IIO_CHAN_INFO_SCALE:
		*val = AK09970_SCALE_INT;
		*val2 = AK09970_SCALE_MICRO;
		return IIO_VAL_INT_PLUS_MICRO;
	case IIO_CHAN_INFO_SAMP_FREQ:
		*val = data->freq_hz;
		return IIO_VAL_INT;
	default:
		return -EINVAL;
	}
}

static int ak09970_write_raw(struct iio_dev *indio_dev,
			     struct iio_chan_spec const *chan,
			     int val, int val2, long mask)
{
	struct ak09970_data *data = iio_priv(indio_dev);
	int mode, ret;

	if (mask != IIO_CHAN_INFO_SAMP_FREQ)
		return -EINVAL;

	mode = ak09970_get_mode(val);
	if (mode < 0)
		return mode;

	if (!iio_device_claim_direct(indio_dev))
		return -EBUSY;

	ret = pm_runtime_resume_and_get(&data->client->dev);
	if (ret < 0)
		goto release;

	mutex_lock(&data->lock);
	ret = ak09970_set_mode(data, mode);
	mutex_unlock(&data->lock);
	if (!ret)
		data->freq_hz = val;

	pm_runtime_put_autosuspend(&data->client->dev);
release:
	iio_device_release_direct(indio_dev);

	return ret;
}

static int ak09970_write_raw_get_fmt(struct iio_dev *indio_dev,
				     struct iio_chan_spec const *chan,
				     long mask)
{
	return IIO_VAL_INT;
}

static const struct iio_info ak09970_info = {
	.read_raw = ak09970_read_raw,
	.write_raw = ak09970_write_raw,
	.write_raw_get_fmt = ak09970_write_raw_get_fmt,
};

/*
 * The axes have to be marked modified and carry a modifier, otherwise all
 * three would expose an attribute called "magn_raw" and the core would
 * refuse to register the device with -EBUSY.
 */
#define AK09970_CHANNEL(_axis, _addr) {					\
	.type = IIO_MAGN,						\
	.modified = 1,							\
	.channel2 = IIO_MOD_##_axis,					\
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW) |			\
			      BIT(IIO_CHAN_INFO_SCALE),			\
	.info_mask_shared_by_all = BIT(IIO_CHAN_INFO_SAMP_FREQ),	\
	.info_mask_shared_by_all_available = BIT(IIO_CHAN_INFO_SAMP_FREQ), \
	.address = _addr,						\
}

static const struct iio_chan_spec ak09970_channels[] = {
	AK09970_CHANNEL(X, 0),
	AK09970_CHANNEL(Y, 1),
	AK09970_CHANNEL(Z, 2),
};

static int ak09970_runtime_suspend(struct device *dev)
{
	struct iio_dev *indio_dev = dev_get_drvdata(dev);
	struct ak09970_data *data = iio_priv(indio_dev);

	mutex_lock(&data->lock);
	ak09970_set_mode(data, AK09970_MODE_POWERDOWN);
	mutex_unlock(&data->lock);

	regulator_disable(data->vdd);

	return 0;
}

static int ak09970_runtime_resume(struct device *dev)
{
	struct iio_dev *indio_dev = dev_get_drvdata(dev);
	struct ak09970_data *data = iio_priv(indio_dev);
	int mode, ret;

	mutex_lock(&data->lock);

	ret = regulator_enable(data->vdd);
	if (ret)
		goto out;

	usleep_range(5000, 6000);

	/*
	 * The chip forgets its mode while unpowered, so program the rate
	 * again; data->mode is stale once the rails were off.
	 */
	data->mode = AK09970_MODE_POWERDOWN;
	mode = ak09970_get_mode(data->freq_hz);
	if (mode < 0) {
		ret = mode;
		goto err_regulator;
	}

	ret = ak09970_set_mode(data, mode);

out:
	mutex_unlock(&data->lock);
	return ret;

err_regulator:
	mutex_unlock(&data->lock);
	regulator_disable(data->vdd);
	return ret;
}

static DEFINE_RUNTIME_DEV_PM_OPS(ak09970_pm_ops, ak09970_runtime_suspend,
				 ak09970_runtime_resume, NULL);

static int ak09970_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct ak09970_data *data;
	struct iio_dev *indio_dev;
	int ret;

	indio_dev = devm_iio_device_alloc(dev, sizeof(*data));
	if (!indio_dev)
		return -ENOMEM;

	data = iio_priv(indio_dev);
	data->client = client;
	i2c_set_clientdata(client, indio_dev);
	mutex_init(&data->lock);

	data->vdd = devm_regulator_get(dev, "vdd");
	if (IS_ERR(data->vdd))
		return dev_err_probe(dev, PTR_ERR(data->vdd),
				     "failed to get vdd supply\n");

	data->reset = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(data->reset))
		return dev_err_probe(dev, PTR_ERR(data->reset),
				     "failed to get reset gpio\n");

	data->freq_hz = AK09970_DEFAULT_FREQ_HZ;
	data->mode = AK09970_MODE_POWERDOWN;

	ret = ak09970_power_on(data);
	if (ret) {
		dev_err_probe(dev, ret, "device did not identify itself\n");
		return ret;
	}

	/* Soft reset, then run continuously at the default rate. */
	ret = ak09970_write_reg(data, AK09970_REG_RESET, AK09970_RESET_DATA);
	if (ret)
		goto err_power;
	usleep_range(100, 200);

	ret = ak09970_set_mode(data, ak09970_get_mode(data->freq_hz));
	if (ret)
		dev_warn(dev, "failed to start measuring: %d\n", ret);

	indio_dev->name = "ak09970";
	indio_dev->modes = INDIO_DIRECT_MODE;
	indio_dev->info = &ak09970_info;
	indio_dev->channels = ak09970_channels;
	indio_dev->num_channels = ARRAY_SIZE(ak09970_channels);

	ret = devm_iio_device_register(dev, indio_dev);
	if (ret)
		goto err_power;

	pm_runtime_set_active(dev);
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);
	devm_pm_runtime_enable(dev);
	pm_runtime_idle(dev);

	return 0;

err_power:
	ak09970_power_off(data);
	return ret;
}

static const struct i2c_device_id ak09970_id[] = {
	{ "ak09970" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, ak09970_id);

static const struct of_device_id ak09970_of_match[] = {
	{ .compatible = "akm,ak09970" },
	{ }
};
MODULE_DEVICE_TABLE(of, ak09970_of_match);

static struct i2c_driver ak09970_driver = {
	.driver = {
		.name = "ak09970",
		.of_match_table = ak09970_of_match,
		.pm = pm_ptr(&ak09970_pm_ops),
	},
	.probe = ak09970_probe,
	.id_table = ak09970_id,
};
module_i2c_driver(ak09970_driver);

MODULE_DESCRIPTION("AK09970 3-axis magnetometer driver");
MODULE_AUTHOR("GengWei1997 <gw19970326@gmail.com>");
MODULE_LICENSE("GPL");
