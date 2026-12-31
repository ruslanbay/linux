// SPDX-License-Identifier: GPL-2.0-only
/*
 * Maxim MAX86915 optical heart-rate sensor
 *
 * Four LEDs and one photodiode ADC behind a 32-frame FIFO, 3 bytes (19 bits)
 * a LED slot. The LEDs are driven as Samsung's Galaxy S9 driver
 * (drivers/optics/max86915.c) does for its heart-rate mode: Flex-LED mode
 * with IR in slot 1 and red in slot 2, MODE_CONFIGURATION_2 0x6d (400
 * samples a second), averaged by 4 into 100 frames a second, the 150 mA LED
 * range and its starting currents (IR 0x46, red 0x41, 0.6 mA a step). Stock
 * then steers the currents (its AGC); here they stay where they start.
 *
 * This is health data: both channels come only through the buffer (its
 * character device, root's alone unless udev says otherwise), fed from the
 * FIFO's almost-full interrupt, and there is no raw sysfs read, so nothing
 * else can light the LEDs. The chip is shut down and unpowered unless the
 * buffer is enabled, and again when no reader drains the buffer: after
 * MAX86915_IDLE_BATCHES interrupts in a row where none of the frames found
 * room, it stays off until the buffer is enabled anew.
 */

#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/mod_devicetable.h>
#include <linux/mutex.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>

#include <linux/iio/buffer.h>
#include <linux/iio/iio.h>
#include <linux/iio/kfifo_buf.h>

#define MAX86915_REG_INT_STATUS1	0x00
#define MAX86915_INT_A_FULL		BIT(7)
#define MAX86915_REG_INT_STATUS2	0x01
#define MAX86915_REG_INT_ENABLE1	0x02
#define MAX86915_REG_FIFO_WR_PTR	0x04	/* then OVF_COUNTER, FIFO_RD_PTR */
#define MAX86915_REG_FIFO_DATA		0x07
#define MAX86915_REG_FIFO_CONFIG	0x08
#define MAX86915_FIFO_SMP_AVE		GENMASK(7, 5)
#define MAX86915_FIFO_A_FULL		GENMASK(3, 0)
#define MAX86915_REG_MODE_CONFIG1	0x09
#define MAX86915_MODE_SHDN		BIT(7)
#define MAX86915_MODE_RESET		BIT(6)
#define MAX86915_MODE_FLEX		0x03
#define MAX86915_REG_MODE_CONFIG2	0x0a
#define MAX86915_REG_LED1_PA		0x0c	/* IR */
#define MAX86915_REG_LED2_PA		0x0d	/* red */
#define MAX86915_REG_LED_RANGE		0x11
#define MAX86915_REG_LED_SEQ1		0x13
#define MAX86915_REG_LED_SEQ2		0x14
#define MAX86915_REG_REV_ID		0xfe
#define MAX86915_REG_PART_ID		0xff
#define MAX86915_PART_ID		0x2b

#define MAX86915_FIFO_DEPTH		32
#define MAX86915_NCHAN			2
#define MAX86915_FRAME_BYTES		(3 * MAX86915_NCHAN)
#define MAX86915_LED_IR			1
#define MAX86915_LED_RED		2
#define MAX86915_FRAME_HZ		100
#define MAX86915_IDLE_BATCHES		6	/* of 17 frames: ~1 s */

enum { MAX86915_IR, MAX86915_RED };

struct max86915 {
	struct regmap *regmap;
	struct regulator *vdd;
	struct gpio_desc *enable;
	/* lock: power, the chip's mode and the FIFO */
	struct mutex lock;
	bool streaming;
	unsigned int idle;	/* interrupts in a row that found the buffer full */
	u8 fifo[MAX86915_FIFO_DEPTH * MAX86915_FRAME_BYTES];
	u32 scan[MAX86915_NCHAN];
};

static bool max86915_noinc(struct device *dev, unsigned int reg)
{
	return reg == MAX86915_REG_FIFO_DATA;
}

static const struct regmap_config max86915_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = MAX86915_REG_PART_ID,
	.readable_noinc_reg = max86915_noinc,
};

static void max86915_power_off(struct max86915 *st)
{
	regmap_write(st->regmap, MAX86915_REG_MODE_CONFIG1, MAX86915_MODE_SHDN);
	gpiod_set_value_cansleep(st->enable, 0);
	regulator_disable(st->vdd);
}

/* the supply, the enable line and a reset, as stock powers it */
static int max86915_power_on(struct max86915 *st)
{
	unsigned int val;
	int ret;

	ret = regulator_enable(st->vdd);
	if (ret)
		return ret;
	gpiod_set_value_cansleep(st->enable, 1);
	usleep_range(1000, 1100);

	ret = regmap_write(st->regmap, MAX86915_REG_MODE_CONFIG1, MAX86915_MODE_RESET);
	if (!ret)
		ret = regmap_read_poll_timeout(st->regmap, MAX86915_REG_MODE_CONFIG1, val,
					       !(val & MAX86915_MODE_RESET), 1000, 20000);
	/* reading the status registers clears them */
	if (!ret)
		ret = regmap_read(st->regmap, MAX86915_REG_INT_STATUS1, &val);
	if (!ret)
		ret = regmap_read(st->regmap, MAX86915_REG_INT_STATUS2, &val);
	if (ret)
		max86915_power_off(st);
	return ret;
}

static int max86915_start(struct max86915 *st, bool irq)
{
	const struct reg_sequence seq[] = {
		{ MAX86915_REG_LED1_PA, 0x46 },
		{ MAX86915_REG_LED2_PA, 0x41 },
		{ MAX86915_REG_LED_RANGE, 0x02 | 0x02 << 2 },
		{ MAX86915_REG_LED_SEQ1, MAX86915_LED_RED << 4 | MAX86915_LED_IR },
		{ MAX86915_REG_LED_SEQ2, 0 },
		{ MAX86915_REG_MODE_CONFIG2, 0x6d },
		/* 4 samples averaged; the interrupt at 17 frames (15 free) */
		{ MAX86915_REG_FIFO_CONFIG, FIELD_PREP(MAX86915_FIFO_SMP_AVE, 2) |
					    FIELD_PREP(MAX86915_FIFO_A_FULL, 15) },
		{ MAX86915_REG_INT_ENABLE1, irq ? MAX86915_INT_A_FULL : 0 },
		{ MAX86915_REG_MODE_CONFIG1, MAX86915_MODE_FLEX },
	};

	return regmap_multi_reg_write(st->regmap, seq, ARRAY_SIZE(seq));
}

/* the frames waiting in the FIFO into st->fifo; their count, or an error */
static int max86915_fifo_read(struct max86915 *st, bool full)
{
	u8 ptr[3];
	int n, ret;

	ret = regmap_bulk_read(st->regmap, MAX86915_REG_FIFO_WR_PTR, ptr, sizeof(ptr));
	if (ret)
		return ret;
	/* write and read pointers equal: empty, or full when it said so */
	n = (ptr[1] & 0x1f) ? MAX86915_FIFO_DEPTH : (ptr[0] - ptr[2]) & 0x1f;
	if (!n && full)
		n = MAX86915_FIFO_DEPTH;
	if (!n)
		return 0;
	ret = regmap_noinc_read(st->regmap, MAX86915_REG_FIFO_DATA, st->fifo,
				n * MAX86915_FRAME_BYTES);
	return ret ? ret : n;
}

static u32 max86915_sample(const u8 *p)
{
	return (p[0] & 0x07) << 16 | p[1] << 8 | p[2];
}

static irqreturn_t max86915_irq(int irq, void *private)
{
	struct iio_dev *indio_dev = private;
	struct max86915 *st = iio_priv(indio_dev);
	unsigned int status;
	int i, n, pushed = 0, ret;

	mutex_lock(&st->lock);
	if (!st->streaming) {
		mutex_unlock(&st->lock);
		return IRQ_HANDLED;
	}
	ret = regmap_read(st->regmap, MAX86915_REG_INT_STATUS1, &status);
	if (ret) {
		dev_err_ratelimited(regmap_get_device(st->regmap),
				    "failed to read interrupt status: %d\n", ret);
		mutex_unlock(&st->lock);
		return IRQ_HANDLED;
	}
	n = max86915_fifo_read(st, status & MAX86915_INT_A_FULL);
	for (i = 0; i < n; i++) {
		const u8 *f = st->fifo + i * MAX86915_FRAME_BYTES;

		st->scan[MAX86915_IR] = max86915_sample(f);
		st->scan[MAX86915_RED] = max86915_sample(f + 3);
		if (!iio_push_to_buffers(indio_dev, st->scan))
			pushed++;
	}
	st->idle = n > 0 && !pushed ? st->idle + 1 : 0;
	if (st->idle >= MAX86915_IDLE_BATCHES) {
		/* nobody reads: the LEDs go off until the buffer is enabled anew */
		max86915_power_off(st);
		st->streaming = false;
		dev_info(regmap_get_device(st->regmap), "no reader: off\n");
	}
	mutex_unlock(&st->lock);
	return IRQ_HANDLED;
}

static int max86915_buffer_postenable(struct iio_dev *indio_dev)
{
	struct max86915 *st = iio_priv(indio_dev);
	int ret;

	mutex_lock(&st->lock);
	ret = max86915_power_on(st);
	if (!ret) {
		ret = max86915_start(st, true);
		if (ret)
			max86915_power_off(st);
	}
	st->streaming = !ret;
	st->idle = 0;
	mutex_unlock(&st->lock);
	return ret;
}

static int max86915_buffer_predisable(struct iio_dev *indio_dev)
{
	struct max86915 *st = iio_priv(indio_dev);

	mutex_lock(&st->lock);
	if (st->streaming)
		max86915_power_off(st);
	st->streaming = false;
	mutex_unlock(&st->lock);
	return 0;
}

static const struct iio_buffer_setup_ops max86915_buffer_ops = {
	.postenable = max86915_buffer_postenable,
	.predisable = max86915_buffer_predisable,
};

static int max86915_read_raw(struct iio_dev *indio_dev,
			     struct iio_chan_spec const *chan,
			     int *val, int *val2, long mask)
{
	switch (mask) {
	case IIO_CHAN_INFO_SAMP_FREQ:
		*val = MAX86915_FRAME_HZ;
		return IIO_VAL_INT;
	default:
		return -EINVAL;
	}
}

static const struct iio_info max86915_info = {
	.read_raw = max86915_read_raw,
};

#define MAX86915_CHANNEL(_idx, _mod) {					\
	.type = IIO_INTENSITY,						\
	.modified = 1,							\
	.channel2 = _mod,						\
	.info_mask_shared_by_all = BIT(IIO_CHAN_INFO_SAMP_FREQ),	\
	.scan_index = _idx,						\
	.scan_type = {							\
		.sign = 'u',						\
		.realbits = 19,						\
		.storagebits = 32,					\
		.endianness = IIO_CPU,					\
	},								\
}

static const struct iio_chan_spec max86915_channels[] = {
	MAX86915_CHANNEL(MAX86915_IR, IIO_MOD_LIGHT_IR),
	MAX86915_CHANNEL(MAX86915_RED, IIO_MOD_LIGHT_RED),
};

static const unsigned long max86915_scan_masks[] = {
	BIT(MAX86915_IR) | BIT(MAX86915_RED),
	0
};

static int max86915_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct iio_dev *indio_dev;
	struct max86915 *st;
	unsigned int rev, part;
	int ret;

	indio_dev = devm_iio_device_alloc(dev, sizeof(*st));
	if (!indio_dev)
		return -ENOMEM;
	st = iio_priv(indio_dev);
	ret = devm_mutex_init(dev, &st->lock);
	if (ret)
		return ret;

	st->regmap = devm_regmap_init_i2c(client, &max86915_regmap_config);
	if (IS_ERR(st->regmap))
		return PTR_ERR(st->regmap);
	st->vdd = devm_regulator_get(dev, "vdd");
	if (IS_ERR(st->vdd))
		return dev_err_probe(dev, PTR_ERR(st->vdd), "no vdd supply\n");
	ret = devm_regulator_get_enable_optional(dev, "vio");
	if (ret && ret != -ENODEV)
		return dev_err_probe(dev, ret, "no vio supply\n");
	st->enable = devm_gpiod_get_optional(dev, "enable", GPIOD_OUT_LOW);
	if (IS_ERR(st->enable))
		return dev_err_probe(dev, PTR_ERR(st->enable), "no enable line\n");

	mutex_lock(&st->lock);
	ret = max86915_power_on(st);
	if (!ret) {
		ret = regmap_read(st->regmap, MAX86915_REG_REV_ID, &rev);
		if (!ret)
			ret = regmap_read(st->regmap, MAX86915_REG_PART_ID, &part);
		max86915_power_off(st);
	}
	mutex_unlock(&st->lock);
	if (ret)
		return dev_err_probe(dev, ret, "no answer\n");
	if (part != MAX86915_PART_ID)
		return dev_err_probe(dev, -ENODEV, "part id %#x, not a MAX86915\n", part);
	dev_info(dev, "MAX86915 rev %u\n", rev);

	indio_dev->name = "max86915";
	indio_dev->info = &max86915_info;
	indio_dev->channels = max86915_channels;
	indio_dev->num_channels = ARRAY_SIZE(max86915_channels);
	indio_dev->modes = INDIO_DIRECT_MODE;
	indio_dev->available_scan_masks = max86915_scan_masks;

	if (client->irq <= 0)
		return dev_err_probe(dev, -EINVAL, "no interrupt\n");
	ret = devm_iio_kfifo_buffer_setup(dev, indio_dev, &max86915_buffer_ops);
	if (ret)
		return ret;
	ret = devm_request_threaded_irq(dev, client->irq, NULL, max86915_irq,
					IRQF_ONESHOT, "max86915", indio_dev);
	if (ret)
		return dev_err_probe(dev, ret, "no interrupt\n");

	return devm_iio_device_register(dev, indio_dev);
}

static const struct i2c_device_id max86915_id[] = {
	{ "max86915" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, max86915_id);

static const struct of_device_id max86915_of_match[] = {
	{ .compatible = "maxim,max86915" },
	{ }
};
MODULE_DEVICE_TABLE(of, max86915_of_match);

static struct i2c_driver max86915_driver = {
	.driver = {
		.name = "max86915",
		.of_match_table = max86915_of_match,
	},
	.probe = max86915_probe,
	.id_table = max86915_id,
};
module_i2c_driver(max86915_driver);

MODULE_DESCRIPTION("Maxim MAX86915 optical heart-rate sensor");
MODULE_LICENSE("GPL");
