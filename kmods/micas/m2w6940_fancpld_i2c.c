// SPDX-License-Identifier: GPL-2.0+
/*
 * Fan CPLD of the Micas M2-W6940-64OC.
 *
 * The register map comes from the Micas platform modules for SONiC,
 * Copyright (C) 2024 Micas Networks Inc.
 *
 * The CPLD controls four fan trays with two rotors each. As the FBOSS BSP
 * API asks, the driver provides
 *
 *   - a hwmon device with fan1_input ... fan8_input and fan1_fault ...
 *     fan8_fault, where fan 2n-1 is the front and fan 2n the rear rotor of
 *     tray n, with pwm1 ... pwm4, one for each tray, from 0 to 255, and with
 *     the supply voltages of the trays, in0_input ... in7_input;
 *   - fan1_present ... fan4_present in the directory of the hwmon device;
 *   - the LEDs fan<n>_led:<colour>:status of the trays.
 *
 * Reading the speed or the fault state of a rotor fails with ENODEV when its
 * tray is not present. The PWM of a tray is a register of the CPLD and can be
 * read and written whether the tray is present or not, so that the duty of a
 * tray is set before the tray is put in.
 */

#include <linux/bits.h>
#include <linux/build_bug.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/hwmon.h>
#include <linux/hwmon-sysfs.h>
#include <linux/i2c.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/regmap.h>
#include <linux/sysfs.h>

#include "micas_cpld.h"

#define M2W6940_FANCPLD_TRAYS		4

/* Trays are counted from zero here. */
#define M2W6940_FANCPLD_PRESENT		0x5b	/* one bit a tray, 0: present */
#define M2W6940_FANCPLD_TURNING_FRONT	0x5c	/* one bit a tray, 1: turning */
#define M2W6940_FANCPLD_TURNING_REAR	0x5d
#define M2W6940_FANCPLD_PWM(tray)	(0x90 + (tray))
#define M2W6940_FANCPLD_TACH_FRONT(tray) (0x94 + 2 * (tray))
#define M2W6940_FANCPLD_TACH_REAR(tray)	(0xa0 + 2 * (tray))
#define M2W6940_FANCPLD_LED(tray)	(0xd0 + (tray))

/*
 * A tachometer register is a 16 bit little-endian period, and the speed in
 * RPM is 15000000 divided by it. 0 and 0xffff stand for a rotor that does
 * not turn.
 */
#define M2W6940_FANCPLD_TACH_DIVIDEND	15000000
#define M2W6940_FANCPLD_TACH_STOPPED	0xffff

#define M2W6940_FANCPLD_PWM_MAX		255

static const struct regmap_config m2w6940_fancpld_regmap_config = {
	.reg_bits = MICAS_CPLD_REG_BITS,
	.val_bits = MICAS_CPLD_VAL_BITS,
	.max_register = MICAS_CPLD_REG_MAX,
};

static const struct micas_cpld_led m2w6940_fancpld_leds[] = {
	{ "fan1_led", M2W6940_FANCPLD_LED(0) },
	{ "fan2_led", M2W6940_FANCPLD_LED(1) },
	{ "fan3_led", M2W6940_FANCPLD_LED(2) },
	{ "fan4_led", M2W6940_FANCPLD_LED(3) },
};

/* in0-in3: the 12 V of trays 1-4; in4-in7: their 3.3 V. */
static const struct micas_cpld_volt m2w6940_fancpld_volts[] = {
	{ 0xe0, 7070 }, { 0xe2, 7070 }, { 0xe4, 7070 }, { 0xe6, 7070 },
	{ 0xe8, 2000 }, { 0xea, 2000 }, { 0xec, 2000 }, { 0xee, 2000 },
};

/* Returns 1 if the tray is present, 0 if not, or a negative errno. */
static int m2w6940_fancpld_present(struct regmap *map, unsigned int tray)
{
	unsigned int val;
	int ret;

	ret = regmap_read(map, M2W6940_FANCPLD_PRESENT, &val);
	if (ret)
		return ret;
	return !(val & BIT(tray));
}

static int m2w6940_fancpld_check_present(struct regmap *map,
					 unsigned int tray)
{
	int ret;

	ret = m2w6940_fancpld_present(map, tray);
	if (ret < 0)
		return ret;
	return ret ? 0 : -ENODEV;
}

static int m2w6940_fancpld_read_rpm(struct regmap *map, int channel,
				    long *val)
{
	unsigned int tray = channel / 2;
	unsigned int period;
	u8 buf[2];
	int ret;

	ret = m2w6940_fancpld_check_present(map, tray);
	if (ret)
		return ret;

	ret = regmap_bulk_read(map,
			       channel % 2 ? M2W6940_FANCPLD_TACH_REAR(tray) :
					     M2W6940_FANCPLD_TACH_FRONT(tray),
			       buf, sizeof(buf));
	if (ret)
		return ret;

	period = buf[0] | buf[1] << 8;
	if (!period || period == M2W6940_FANCPLD_TACH_STOPPED)
		*val = 0;
	else
		*val = M2W6940_FANCPLD_TACH_DIVIDEND / period;
	return 0;
}

/* The CPLD watches the rotors itself: 1 if the rotor does not turn. */
static int m2w6940_fancpld_read_fault(struct regmap *map, int channel,
				      long *val)
{
	unsigned int tray = channel / 2;
	unsigned int turning;
	int ret;

	ret = m2w6940_fancpld_check_present(map, tray);
	if (ret)
		return ret;

	ret = regmap_read(map,
			  channel % 2 ? M2W6940_FANCPLD_TURNING_REAR :
					M2W6940_FANCPLD_TURNING_FRONT,
			  &turning);
	if (ret)
		return ret;

	*val = !(turning & BIT(tray));
	return 0;
}

static int m2w6940_fancpld_read(struct device *dev,
				enum hwmon_sensor_types type, u32 attr,
				int channel, long *val)
{
	struct regmap *map = dev_get_drvdata(dev);
	unsigned int pwm;
	int ret;

	switch (type) {
	case hwmon_fan:
		if (attr == hwmon_fan_fault)
			return m2w6940_fancpld_read_fault(map, channel, val);
		return m2w6940_fancpld_read_rpm(map, channel, val);
	case hwmon_in:
		return micas_cpld_read_volt(map,
					    &m2w6940_fancpld_volts[channel],
					    val);
	case hwmon_pwm:
		ret = regmap_read(map, M2W6940_FANCPLD_PWM(channel), &pwm);
		if (ret)
			return ret;
		*val = pwm;
		return 0;
	default:
		return -EOPNOTSUPP;
	}
}

static int m2w6940_fancpld_write(struct device *dev,
				 enum hwmon_sensor_types type, u32 attr,
				 int channel, long val)
{
	struct regmap *map = dev_get_drvdata(dev);

	if (type != hwmon_pwm)
		return -EOPNOTSUPP;
	if (val < 0 || val > M2W6940_FANCPLD_PWM_MAX)
		return -EINVAL;

	return regmap_write(map, M2W6940_FANCPLD_PWM(channel), val);
}

static umode_t m2w6940_fancpld_is_visible(const void *data,
					  enum hwmon_sensor_types type,
					  u32 attr, int channel)
{
	return type == hwmon_pwm ? 0644 : 0444;
}

static const struct hwmon_ops m2w6940_fancpld_ops = {
	.is_visible = m2w6940_fancpld_is_visible,
	.read = m2w6940_fancpld_read,
	.write = m2w6940_fancpld_write,
};

#define M2W6940_FANCPLD_FAN	(HWMON_F_INPUT | HWMON_F_FAULT)

static const struct hwmon_channel_info * const m2w6940_fancpld_info[] = {
	HWMON_CHANNEL_INFO(fan,
			   M2W6940_FANCPLD_FAN, M2W6940_FANCPLD_FAN,
			   M2W6940_FANCPLD_FAN, M2W6940_FANCPLD_FAN,
			   M2W6940_FANCPLD_FAN, M2W6940_FANCPLD_FAN,
			   M2W6940_FANCPLD_FAN, M2W6940_FANCPLD_FAN),
	HWMON_CHANNEL_INFO(pwm,
			   HWMON_PWM_INPUT, HWMON_PWM_INPUT,
			   HWMON_PWM_INPUT, HWMON_PWM_INPUT),
	HWMON_CHANNEL_INFO(in,
			   HWMON_I_INPUT, HWMON_I_INPUT,
			   HWMON_I_INPUT, HWMON_I_INPUT,
			   HWMON_I_INPUT, HWMON_I_INPUT,
			   HWMON_I_INPUT, HWMON_I_INPUT),
	NULL
};

static const struct hwmon_chip_info m2w6940_fancpld_chip = {
	.ops = &m2w6940_fancpld_ops,
	.info = m2w6940_fancpld_info,
};

static ssize_t fan_present_show(struct device *dev,
				struct device_attribute *dattr, char *buf)
{
	int ret;

	ret = m2w6940_fancpld_present(dev_get_drvdata(dev),
				      to_sensor_dev_attr(dattr)->index);
	if (ret < 0)
		return ret;
	return sysfs_emit(buf, "%d\n", ret);
}

static SENSOR_DEVICE_ATTR_RO(fan1_present, fan_present, 0);
static SENSOR_DEVICE_ATTR_RO(fan2_present, fan_present, 1);
static SENSOR_DEVICE_ATTR_RO(fan3_present, fan_present, 2);
static SENSOR_DEVICE_ATTR_RO(fan4_present, fan_present, 3);

static struct attribute *m2w6940_fancpld_attrs[] = {
	&sensor_dev_attr_fan1_present.dev_attr.attr,
	&sensor_dev_attr_fan2_present.dev_attr.attr,
	&sensor_dev_attr_fan3_present.dev_attr.attr,
	&sensor_dev_attr_fan4_present.dev_attr.attr,
	NULL
};
ATTRIBUTE_GROUPS(m2w6940_fancpld);

static int m2w6940_fancpld_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct device *hwmon;
	struct regmap *map;
	int ret;

	/* The tables have to match the channels declared above. */
	BUILD_BUG_ON(ARRAY_SIZE(m2w6940_fancpld_leds) !=
		     M2W6940_FANCPLD_TRAYS);
	BUILD_BUG_ON(ARRAY_SIZE(m2w6940_fancpld_volts) !=
		     2 * M2W6940_FANCPLD_TRAYS);

	map = devm_regmap_init_i2c(client, &m2w6940_fancpld_regmap_config);
	if (IS_ERR(map))
		return PTR_ERR(map);

	ret = devm_micas_cpld_add_attrs(dev, NULL, 0);
	if (ret)
		return ret;

	ret = devm_micas_cpld_add_leds(dev, m2w6940_fancpld_leds,
				       ARRAY_SIZE(m2w6940_fancpld_leds));
	if (ret)
		return ret;

	hwmon = devm_hwmon_device_register_with_info(dev, "m2w6940_fancpld",
						     map,
						     &m2w6940_fancpld_chip,
						     m2w6940_fancpld_groups);
	return PTR_ERR_OR_ZERO(hwmon);
}

static const struct i2c_device_id m2w6940_fancpld_ids[] = {
	{ "m2w6940_fancpld" },
	{},
};
MODULE_DEVICE_TABLE(i2c, m2w6940_fancpld_ids);

static struct i2c_driver m2w6940_fancpld_driver = {
	.driver = {
		.name = "m2w6940_fancpld",
	},
	.probe = m2w6940_fancpld_probe,
	.id_table = m2w6940_fancpld_ids,
};
module_i2c_driver(m2w6940_fancpld_driver);

MODULE_DESCRIPTION("Micas M2-W6940-64OC fan CPLD driver");
MODULE_LICENSE("GPL");
MODULE_VERSION(BSP_VERSION);
