/* SPDX-License-Identifier: GPL-2.0+ */
/*
 * Sysfs files and LEDs for the CPLDs of Micas switches.
 *
 * The register maps come from the Micas platform modules for SONiC,
 * Copyright (C) 2024 Micas Networks Inc.
 */
#ifndef __MICAS_CPLD_H__
#define __MICAS_CPLD_H__

#include <linux/bits.h>
#include <linux/device.h>
#include <linux/types.h>

struct regmap;

/*
 * Every CPLD starts with four version bytes in BCD: revision, year, month
 * and day of the build.
 */
#define MICAS_CPLD_REG_VERSION		0x00

#define MICAS_CPLD_REG_BITS		8
#define MICAS_CPLD_VAL_BITS		8
#define MICAS_CPLD_REG_MAX		0xff

#define MICAS_CPLD_F_RW			BIT(0)	/* writable */
#define MICAS_CPLD_F_INVERT		BIT(1)	/* active low in the register */

/**
 * struct micas_cpld_attr - sysfs files for bits of CPLD registers
 * @name:	name of the file; with @count the prefix of the names
 * @reg:	register
 * @shift:	lowest bit; zero if @count is set
 * @width:	number of bits; one if @count is set
 * @flags:	MICAS_CPLD_F_*
 * @first:	with @count, the number in the name of the first file
 * @count:	if not zero, describes this many files of one bit each. File i
 *		(from zero) has the name "<name><first + i>" and shows bit
 *		i % 8 of register @reg + (i / 8) * @reg_step.
 * @reg_step:	see @count
 */
struct micas_cpld_attr {
	const char *name;
	u8 reg;
	u8 shift;
	u8 width;
	u8 flags;
	u8 first;
	u8 count;
	s8 reg_step;
};

/**
 * struct micas_cpld_led - a status LED controlled by a CPLD register
 * @name:	name without colour and function, for example "sys_led"
 * @reg:	register; the three low bits select colour and blinking
 */
struct micas_cpld_led {
	const char *name;
	u8 reg;
};

/**
 * struct micas_cpld_volt - a voltage a CPLD measures
 * @reg:	first of the two registers of the reading
 * @scale:	ratio of the divider in front of the converter, times 1000
 *
 * The converter has twelve bits and a reference of 3.3 V.
 */
struct micas_cpld_volt {
	u8 reg;
	u16 scale;
};

/*
 * Both use the register map attached to @dev. The first also creates
 * "fw_ver".
 */
int devm_micas_cpld_add_attrs(struct device *dev,
			      const struct micas_cpld_attr *attrs,
			      unsigned int num);
int devm_micas_cpld_add_leds(struct device *dev,
			     const struct micas_cpld_led *leds,
			     unsigned int num);

/* The voltage in millivolts. */
int micas_cpld_read_volt(struct regmap *map,
			 const struct micas_cpld_volt *volt, long *val);

#endif /* __MICAS_CPLD_H__ */
