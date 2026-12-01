// SPDX-License-Identifier: GPL-2.0+
/*
 * Sysfs files and LEDs for the CPLDs of Micas switches.
 *
 * The register maps come from the Micas platform modules for SONiC,
 * Copyright (C) 2024 Micas Networks Inc.
 */

#include <linux/device.h>
#include <linux/err.h>
#include <linux/kernel.h>
#include <linux/leds.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/regmap.h>
#include <linux/slab.h>
#include <linux/sysfs.h>

#include "micas_cpld.h"

struct micas_cpld_file {
	struct device_attribute dattr;
	u8 reg;
	u8 shift;
	u8 width;
	u8 flags;
};

#define to_micas_cpld_file(_dattr) \
	container_of(_dattr, struct micas_cpld_file, dattr)

/*
 * FBOSS wants "major.minor.sub". The revision counts the releases of the
 * image, so the day of the build is left out.
 */
static ssize_t fw_ver_show(struct device *dev, struct device_attribute *dattr,
			   char *buf)
{
	u8 ver[3];
	int ret;

	ret = regmap_bulk_read(dev_get_regmap(dev, NULL),
			       MICAS_CPLD_REG_VERSION, ver, sizeof(ver));
	if (ret)
		return ret;
	return sysfs_emit(buf, "%x.%x.%x\n", ver[0], ver[1], ver[2]);
}
static DEVICE_ATTR_RO(fw_ver);

static ssize_t micas_cpld_show(struct device *dev,
			       struct device_attribute *dattr, char *buf)
{
	struct micas_cpld_file *file = to_micas_cpld_file(dattr);
	unsigned int mask = GENMASK(file->width - 1, 0);
	unsigned int val;
	int ret;

	ret = regmap_read(dev_get_regmap(dev, NULL), file->reg, &val);
	if (ret)
		return ret;
	if (file->flags & MICAS_CPLD_F_INVERT)
		val = ~val;
	return sysfs_emit(buf, "%u\n", (val >> file->shift) & mask);
}

static ssize_t micas_cpld_store(struct device *dev,
				struct device_attribute *dattr,
				const char *buf, size_t count)
{
	struct micas_cpld_file *file = to_micas_cpld_file(dattr);
	unsigned int mask = GENMASK(file->width - 1, 0);
	unsigned int val;
	int ret;

	ret = kstrtouint(buf, 0, &val);
	if (ret)
		return ret;
	if (val > mask)
		return -EINVAL;

	if (file->flags & MICAS_CPLD_F_INVERT)
		val = ~val & mask;
	ret = regmap_update_bits(dev_get_regmap(dev, NULL), file->reg,
				 mask << file->shift, val << file->shift);
	return ret ? ret : count;
}

static unsigned int micas_cpld_num_files(const struct micas_cpld_attr *attr)
{
	return attr->count ? attr->count : 1;
}

int devm_micas_cpld_add_attrs(struct device *dev,
			      const struct micas_cpld_attr *attrs,
			      unsigned int num)
{
	struct attribute_group *group;
	struct micas_cpld_file *file;
	struct attribute **list;
	unsigned int total = 0;
	unsigned int i, j, n = 0;

	for (i = 0; i < num; i++) {
		const struct micas_cpld_attr *attr = &attrs[i];
		int last;

		if (!attr->width || attr->shift + attr->width > 8)
			return -EINVAL;
		if (attr->count) {
			/* The registers of the last file must exist. */
			last = attr->reg +
			       ((attr->count - 1) / 8) * attr->reg_step;
			if (attr->width != 1 || attr->shift || last < 0 ||
			    last > MICAS_CPLD_REG_MAX)
				return -EINVAL;
		}
		total += micas_cpld_num_files(attr);
	}

	group = devm_kzalloc(dev, sizeof(*group), GFP_KERNEL);
	file = devm_kcalloc(dev, total, sizeof(*file), GFP_KERNEL);
	/* fw_ver and the terminating NULL */
	list = devm_kcalloc(dev, total + 2, sizeof(*list), GFP_KERNEL);
	if (!group || !file || !list)
		return -ENOMEM;

	list[n++] = &dev_attr_fw_ver.attr;
	for (i = 0; i < num; i++) {
		const struct micas_cpld_attr *attr = &attrs[i];

		for (j = 0; j < micas_cpld_num_files(attr); j++, file++) {
			const char *name = attr->name;

			file->reg = attr->reg;
			file->shift = attr->shift;
			if (attr->count) {
				name = devm_kasprintf(dev, GFP_KERNEL, "%s%u",
						      attr->name,
						      attr->first + j);
				if (!name)
					return -ENOMEM;
				file->reg += (j / 8) * attr->reg_step;
				file->shift += j % 8;
			}
			file->width = attr->width;
			file->flags = attr->flags;

			sysfs_attr_init(&file->dattr.attr);
			file->dattr.attr.name = name;
			if (attr->flags & MICAS_CPLD_F_RW) {
				file->dattr.attr.mode = 0644;
				file->dattr.show = micas_cpld_show;
				file->dattr.store = micas_cpld_store;
			} else {
				file->dattr.attr.mode = 0444;
				file->dattr.show = micas_cpld_show;
			}
			list[n++] = &file->dattr.attr;
		}
	}

	group->attrs = list;
	return devm_device_add_group(dev, group);
}
EXPORT_SYMBOL_GPL(devm_micas_cpld_add_attrs);

/*
 * A LED register holds a colour code. The codes with blinking are not used:
 * the FBOSS services ask for steady colours only.
 */
#define MICAS_CPLD_LED_MASK	0x07
#define MICAS_CPLD_LED_OFF	0x00

static const struct {
	const char *color;
	u8 code;
} micas_cpld_led_colors[] = {
	{ "green", 0x04 },
	{ "amber", 0x06 },
	{ "red", 0x02 },
};

struct micas_cpld_led_color {
	struct led_classdev cdev;
	struct regmap *map;
	struct mutex *lock;	/* the colours of a LED share its register */
	u8 reg;
	u8 code;
};

#define to_micas_cpld_led_color(_cdev) \
	container_of(_cdev, struct micas_cpld_led_color, cdev)

static enum led_brightness micas_cpld_led_get(struct led_classdev *cdev)
{
	struct micas_cpld_led_color *led = to_micas_cpld_led_color(cdev);
	unsigned int val;
	int ret;

	ret = regmap_read(led->map, led->reg, &val);
	if (ret)
		return ret;
	return (val & MICAS_CPLD_LED_MASK) == led->code ? LED_ON : LED_OFF;
}

/*
 * The colours of one LED share the register. Switching a colour off must
 * not put out another colour that has been switched on in the meantime, so
 * the register is read, compared and written under one lock.
 */
static int micas_cpld_led_set(struct led_classdev *cdev,
			      enum led_brightness value)
{
	struct micas_cpld_led_color *led = to_micas_cpld_led_color(cdev);
	unsigned int val;
	int ret;

	mutex_lock(led->lock);
	if (value != LED_OFF) {
		ret = regmap_update_bits(led->map, led->reg,
					 MICAS_CPLD_LED_MASK, led->code);
		goto out;
	}

	ret = regmap_read(led->map, led->reg, &val);
	if (ret || (val & MICAS_CPLD_LED_MASK) != led->code)
		goto out;
	ret = regmap_update_bits(led->map, led->reg, MICAS_CPLD_LED_MASK,
				 MICAS_CPLD_LED_OFF);
out:
	mutex_unlock(led->lock);
	return ret;
}

int devm_micas_cpld_add_leds(struct device *dev,
			     const struct micas_cpld_led *leds,
			     unsigned int num)
{
	struct regmap *map = dev_get_regmap(dev, NULL);
	struct micas_cpld_led_color *led;
	struct mutex *lock;	/* one for the LEDs of the device */
	unsigned int i, j;
	int ret;

	led = devm_kcalloc(dev, num * ARRAY_SIZE(micas_cpld_led_colors),
			   sizeof(*led), GFP_KERNEL);
	lock = devm_kzalloc(dev, sizeof(*lock), GFP_KERNEL);
	if (!led || !lock)
		return -ENOMEM;
	mutex_init(lock);

	for (i = 0; i < num; i++) {
		for (j = 0; j < ARRAY_SIZE(micas_cpld_led_colors); j++, led++) {
			led->map = map;
			led->lock = lock;
			led->reg = leds[i].reg;
			led->code = micas_cpld_led_colors[j].code;
			led->cdev.name =
				devm_kasprintf(dev, GFP_KERNEL, "%s:%s:status",
					       leds[i].name,
					       micas_cpld_led_colors[j].color);
			if (!led->cdev.name)
				return -ENOMEM;
			led->cdev.max_brightness = LED_ON;
			led->cdev.brightness_get = micas_cpld_led_get;
			led->cdev.brightness_set_blocking = micas_cpld_led_set;
			/* Unloading the driver must not put the LED out. */
			led->cdev.flags = LED_RETAIN_AT_SHUTDOWN;

			ret = devm_led_classdev_register(dev, &led->cdev);
			if (ret)
				return ret;
		}
	}
	return 0;
}
EXPORT_SYMBOL_GPL(devm_micas_cpld_add_leds);

/*
 * A reading is the upper eight bits of the converter's code in the first
 * register and the lower four in the low half of the second. The vendor
 * computes code * 33 * scale / 40950: the reference of 3.3 V over 4095 steps,
 * times the divider.
 */
int micas_cpld_read_volt(struct regmap *map,
			 const struct micas_cpld_volt *volt, long *val)
{
	unsigned int code;
	u8 buf[2];
	int ret;

	ret = regmap_bulk_read(map, volt->reg, buf, sizeof(buf));
	if (ret)
		return ret;

	code = buf[0] << 4 | (buf[1] & 0x0f);
	*val = div_u64((u64)code * 33 * volt->scale, 40950);
	return 0;
}
EXPORT_SYMBOL_GPL(micas_cpld_read_volt);

MODULE_DESCRIPTION("Sysfs files and LEDs of the CPLDs of Micas switches");
MODULE_LICENSE("GPL");
MODULE_VERSION(BSP_VERSION);
