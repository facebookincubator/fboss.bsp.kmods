// SPDX-License-Identifier: GPL-2.0+
/*
 * MAC CPLDs and management CPLD of the Micas M2-W6940-64OC.
 *
 * The register maps come from the Micas platform modules for SONiC,
 * Copyright (C) 2024 Micas Networks Inc.
 *
 * Four CPLDs behind the I2C controllers of the board:
 *
 *   m2w6940_maccpld_a	reset, low power and presence of the OSFP modules in
 *			ports 1-24; temperature of the switch ASIC
 *   m2w6940_maccpld_b	reset, low power and presence of the OSFP modules in
 *			ports 25-64
 *   m2w6940_maccpld_c	power of the OSFP cages; the supply voltages of the
 *			cages
 *   m2w6940_mgmtcpld	presence of the SFP28 modules in ports 65 and 66; the
 *			supply voltages of the management board
 *
 * The transceiver files are those of the FBOSS BSP API: xcvr_reset_<port>,
 * xcvr_low_power_<port> and xcvr_present_<port>. Temperatures and voltages
 * are on a hwmon device.
 *
 * Nothing is written when a device is created. The registers the vendor sets
 * once at boot (cage power, the LED stream of the ASIC) are written by
 * platform_manager from the "initRegSettings" of its configuration.
 */

#include <linux/bitops.h>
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

/*
 * MAC CPLD A: two temperatures of the switch ASIC, the lowest and the highest
 * of its monitors, as 16 bit big-endian values.
 */
#define M2W6940_MACCPLD_TEMP(chan)	(0x80 + 2 * (chan))
#define M2W6940_MACCPLD_TEMP_MIN_C	(-40)
#define M2W6940_MACCPLD_TEMP_MAX_C	120

/*
 * @name and @chip describe the hwmon device, if the CPLD has readings; @volts
 * are its voltages, in0 first.
 */
struct m2w6940_cpld_type {
	const struct micas_cpld_attr *attrs;
	unsigned int num_attrs;
	const char *name;
	const struct hwmon_chip_info *chip;
	const struct micas_cpld_volt *volts;
	bool sfp;
};

struct m2w6940_cpld {
	const struct m2w6940_cpld_type *type;
	struct regmap *map;
	unsigned long sfp_state;
};

/*
 * In each CPLD the first port is bit 0 of the highest register of a group
 * and the following ports go on from there, eight to a register, downwards.
 * Reset and presence are active low in the registers.
 */
static const struct micas_cpld_attr m2w6940_maccpld_a_attrs[] = {
	{
		.name = "xcvr_reset_", .first = 1, .count = 24,
		.reg = 0x72, .reg_step = -1, .width = 1,
		.flags = MICAS_CPLD_F_RW | MICAS_CPLD_F_INVERT,
	}, {
		.name = "xcvr_low_power_", .first = 1, .count = 24,
		.reg = 0x78, .reg_step = -1, .width = 1,
		.flags = MICAS_CPLD_F_RW,
	}, {
		.name = "xcvr_present_", .first = 1, .count = 24,
		.reg = 0x75, .reg_step = -1, .width = 1,
		.flags = MICAS_CPLD_F_INVERT,
	},
};

static const struct micas_cpld_attr m2w6940_maccpld_b_attrs[] = {
	{
		.name = "xcvr_reset_", .first = 25, .count = 40,
		.reg = 0x74, .reg_step = -1, .width = 1,
		.flags = MICAS_CPLD_F_RW | MICAS_CPLD_F_INVERT,
	}, {
		.name = "xcvr_low_power_", .first = 25, .count = 40,
		.reg = 0x84, .reg_step = -1, .width = 1,
		.flags = MICAS_CPLD_F_RW,
	}, {
		.name = "xcvr_present_", .first = 25, .count = 40,
		.reg = 0x7a, .reg_step = -1, .width = 1,
		.flags = MICAS_CPLD_F_INVERT,
	},
};

static const struct micas_cpld_attr m2w6940_mgmtcpld_attrs[] = {
	{
		.name = "xcvr_present_65", .reg = 0x69, .shift = 1,
		.width = 1, .flags = MICAS_CPLD_F_INVERT,
	}, {
		.name = "xcvr_present_66", .reg = 0x69, .shift = 0,
		.width = 1, .flags = MICAS_CPLD_F_INVERT,
	},
};

/* MAC CPLD C: the 3.3 V of the OSFP cages, supplies A1-A8 and B1-B8. */
static const struct micas_cpld_volt m2w6940_maccpld_c_volts[] = {
	{ 0x92, 2000 }, { 0x94, 2000 }, { 0x96, 2000 }, { 0x98, 2000 },
	{ 0x9a, 2000 }, { 0x9c, 2000 }, { 0x9e, 2000 }, { 0xa0, 2000 },
	{ 0xa2, 2000 }, { 0xa4, 2000 }, { 0xa6, 2000 }, { 0xa8, 2000 },
	{ 0xaa, 2000 }, { 0xac, 2000 }, { 0xae, 2000 }, { 0xb0, 2000 },
};

/*
 * MGMT CPLD: 3.3 V, 1.8 V, 1.25 V and 0.8 V of the management PHY and the
 * 3.3 V of the board.
 */
static const struct micas_cpld_volt m2w6940_mgmtcpld_volts[] = {
	{ 0x90, 2000 }, { 0x92, 1000 }, { 0x94, 1000 }, { 0x98, 1000 },
	{ 0x9a, 2000 },
};

static const struct regmap_config m2w6940_cpld_regmap_config = {
	.reg_bits = MICAS_CPLD_REG_BITS,
	.val_bits = MICAS_CPLD_VAL_BITS,
	.max_register = MICAS_CPLD_REG_MAX,
};

static umode_t m2w6940_cpld_hwmon_is_visible(const void *data,
					     enum hwmon_sensor_types type,
					     u32 attr, int channel)
{
	return 0444;
}

static int m2w6940_cpld_read_temp(struct regmap *map, int channel, long *val)
{
	u8 buf[2];
	int raw, temp;
	int ret;

	ret = regmap_bulk_read(map, M2W6940_MACCPLD_TEMP(channel), buf,
			       sizeof(buf));
	if (ret)
		return ret;

	/*
	 * The conversion of the vendor for the monitors of the Tomahawk 5,
	 * in millidegrees and with its integer arithmetic. The vendor takes
	 * a result outside the range below as a failed reading.
	 */
	raw = (buf[0] << 8 | buf[1]) >> 4;
	temp = 476359 - ((raw - 2) * 317704) / 2000;
	if (temp / 1000 < M2W6940_MACCPLD_TEMP_MIN_C ||
	    temp / 1000 > M2W6940_MACCPLD_TEMP_MAX_C)
		return -ENODATA;

	*val = temp;
	return 0;
}

static int m2w6940_cpld_hwmon_read(struct device *dev,
				   enum hwmon_sensor_types type, u32 attr,
				   int channel, long *val)
{
	struct m2w6940_cpld *cpld = dev_get_drvdata(dev);

	switch (type) {
	case hwmon_temp:
		return m2w6940_cpld_read_temp(cpld->map, channel, val);
	case hwmon_in:
		return micas_cpld_read_volt(cpld->map,
					    &cpld->type->volts[channel], val);
	default:
		return -EOPNOTSUPP;
	}
}

static const struct hwmon_ops m2w6940_cpld_hwmon_ops = {
	.is_visible = m2w6940_cpld_hwmon_is_visible,
	.read = m2w6940_cpld_hwmon_read,
};

/* temp1 is the lowest and temp2 the highest temperature. */
static const struct hwmon_channel_info * const m2w6940_maccpld_a_info[] = {
	HWMON_CHANNEL_INFO(temp, HWMON_T_INPUT, HWMON_T_INPUT),
	NULL
};

static const struct hwmon_chip_info m2w6940_maccpld_a_chip = {
	.ops = &m2w6940_cpld_hwmon_ops,
	.info = m2w6940_maccpld_a_info,
};

static const struct hwmon_channel_info * const m2w6940_maccpld_c_info[] = {
	HWMON_CHANNEL_INFO(in,
			   HWMON_I_INPUT, HWMON_I_INPUT, HWMON_I_INPUT,
			   HWMON_I_INPUT, HWMON_I_INPUT, HWMON_I_INPUT,
			   HWMON_I_INPUT, HWMON_I_INPUT, HWMON_I_INPUT,
			   HWMON_I_INPUT, HWMON_I_INPUT, HWMON_I_INPUT,
			   HWMON_I_INPUT, HWMON_I_INPUT, HWMON_I_INPUT,
			   HWMON_I_INPUT),
	NULL
};

static const struct hwmon_chip_info m2w6940_maccpld_c_chip = {
	.ops = &m2w6940_cpld_hwmon_ops,
	.info = m2w6940_maccpld_c_info,
};

static const struct hwmon_channel_info * const m2w6940_mgmtcpld_info[] = {
	HWMON_CHANNEL_INFO(in,
			   HWMON_I_INPUT, HWMON_I_INPUT, HWMON_I_INPUT,
			   HWMON_I_INPUT, HWMON_I_INPUT),
	NULL
};

static const struct hwmon_chip_info m2w6940_mgmtcpld_chip = {
	.ops = &m2w6940_cpld_hwmon_ops,
	.info = m2w6940_mgmtcpld_info,
};

static const struct m2w6940_cpld_type m2w6940_maccpld_a = {
	.attrs = m2w6940_maccpld_a_attrs,
	.num_attrs = ARRAY_SIZE(m2w6940_maccpld_a_attrs),
	.name = "m2w6940_maccpld_a",
	.chip = &m2w6940_maccpld_a_chip,
};

static const struct m2w6940_cpld_type m2w6940_maccpld_b = {
	.attrs = m2w6940_maccpld_b_attrs,
	.num_attrs = ARRAY_SIZE(m2w6940_maccpld_b_attrs),
};

static const struct m2w6940_cpld_type m2w6940_maccpld_c = {
	.name = "m2w6940_maccpld_c",
	.chip = &m2w6940_maccpld_c_chip,
	.volts = m2w6940_maccpld_c_volts,
};

static const struct m2w6940_cpld_type m2w6940_mgmtcpld = {
	.attrs = m2w6940_mgmtcpld_attrs,
	.num_attrs = ARRAY_SIZE(m2w6940_mgmtcpld_attrs),
	.name = "m2w6940_mgmtcpld",
	.chip = &m2w6940_mgmtcpld_chip,
	.volts = m2w6940_mgmtcpld_volts,
	.sfp = true,
};

/*
 * A SFP28 cage has no reset and no low power line. FBOSS expects the files
 * of every port and qsfp_service writes the reset file, so the two ports get
 * them with a bit of memory behind them and nothing else.
 */
enum {
	M2W6940_SFP_RESET_65,
	M2W6940_SFP_RESET_66,
	M2W6940_SFP_LOW_POWER_65,
	M2W6940_SFP_LOW_POWER_66,
};

static ssize_t m2w6940_sfp_show(struct device *dev,
				struct device_attribute *dattr, char *buf)
{
	struct m2w6940_cpld *cpld = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n",
			  test_bit(to_sensor_dev_attr(dattr)->index,
				   &cpld->sfp_state));
}

static ssize_t m2w6940_sfp_store(struct device *dev,
				 struct device_attribute *dattr,
				 const char *buf, size_t count)
{
	struct m2w6940_cpld *cpld = dev_get_drvdata(dev);
	unsigned int val;
	int ret;

	ret = kstrtouint(buf, 0, &val);
	if (ret)
		return ret;
	if (val > 1)
		return -EINVAL;

	assign_bit(to_sensor_dev_attr(dattr)->index, &cpld->sfp_state, val);
	return count;
}

static SENSOR_DEVICE_ATTR_RW(xcvr_reset_65, m2w6940_sfp,
			     M2W6940_SFP_RESET_65);
static SENSOR_DEVICE_ATTR_RW(xcvr_reset_66, m2w6940_sfp,
			     M2W6940_SFP_RESET_66);
static SENSOR_DEVICE_ATTR_RW(xcvr_low_power_65, m2w6940_sfp,
			     M2W6940_SFP_LOW_POWER_65);
static SENSOR_DEVICE_ATTR_RW(xcvr_low_power_66, m2w6940_sfp,
			     M2W6940_SFP_LOW_POWER_66);

static struct attribute *m2w6940_sfp_attrs[] = {
	&sensor_dev_attr_xcvr_reset_65.dev_attr.attr,
	&sensor_dev_attr_xcvr_reset_66.dev_attr.attr,
	&sensor_dev_attr_xcvr_low_power_65.dev_attr.attr,
	&sensor_dev_attr_xcvr_low_power_66.dev_attr.attr,
	NULL
};

static const struct attribute_group m2w6940_sfp_group = {
	.attrs = m2w6940_sfp_attrs,
};

static int m2w6940_cpld_probe(struct i2c_client *client)
{
	const struct m2w6940_cpld_type *type;
	struct device *dev = &client->dev;
	struct m2w6940_cpld *cpld;
	struct device *hwmon;
	int ret;

	/* The tables have to match the channels declared above. */
	BUILD_BUG_ON(ARRAY_SIZE(m2w6940_maccpld_c_volts) != 16);
	BUILD_BUG_ON(ARRAY_SIZE(m2w6940_mgmtcpld_volts) != 5);

	type = i2c_get_match_data(client);
	if (!type)
		return -ENODEV;

	cpld = devm_kzalloc(dev, sizeof(*cpld), GFP_KERNEL);
	if (!cpld)
		return -ENOMEM;
	cpld->type = type;
	i2c_set_clientdata(client, cpld);

	cpld->map = devm_regmap_init_i2c(client, &m2w6940_cpld_regmap_config);
	if (IS_ERR(cpld->map))
		return PTR_ERR(cpld->map);

	ret = devm_micas_cpld_add_attrs(dev, type->attrs, type->num_attrs);
	if (ret)
		return ret;

	if (type->sfp) {
		ret = devm_device_add_group(dev, &m2w6940_sfp_group);
		if (ret)
			return ret;
	}

	if (!type->chip)
		return 0;

	hwmon = devm_hwmon_device_register_with_info(dev, type->name, cpld,
						     type->chip, NULL);
	return PTR_ERR_OR_ZERO(hwmon);
}

static const struct i2c_device_id m2w6940_cpld_ids[] = {
	{ "m2w6940_maccpld_a", (kernel_ulong_t)&m2w6940_maccpld_a },
	{ "m2w6940_maccpld_b", (kernel_ulong_t)&m2w6940_maccpld_b },
	{ "m2w6940_maccpld_c", (kernel_ulong_t)&m2w6940_maccpld_c },
	{ "m2w6940_mgmtcpld", (kernel_ulong_t)&m2w6940_mgmtcpld },
	{},
};
MODULE_DEVICE_TABLE(i2c, m2w6940_cpld_ids);

static struct i2c_driver m2w6940_cpld_driver = {
	.driver = {
		.name = "m2w6940_cpld",
	},
	.probe = m2w6940_cpld_probe,
	.id_table = m2w6940_cpld_ids,
};
module_i2c_driver(m2w6940_cpld_driver);

MODULE_DESCRIPTION("Micas M2-W6940-64OC MAC and management CPLD driver");
MODULE_LICENSE("GPL");
MODULE_VERSION(BSP_VERSION);
