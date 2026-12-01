/* SPDX-License-Identifier: GPL-2.0+ */
/*
 * I2C controller of Micas switches (MAC FPGA and BASE CPLD).
 *
 * Derived from fpga_i2c.h, Copyright (C) 2024 Micas Networks Inc.
 */
#ifndef __MICAS_I2C_H__
#define __MICAS_I2C_H__

#include <linux/device.h>
#include <linux/types.h>

struct module;

/* Registers, as offsets into the block of one controller. */
#define MICAS_I2C_SCALE			0x00
#define MICAS_I2C_FILTER		0x04
#define MICAS_I2C_STRETCH		0x08
#define MICAS_I2C_EXT_FLAG		0x0c
#define   MICAS_I2C_EXT_FLAG_PRESENT	BIT(0)
#define   MICAS_I2C_EXT_FLAG_NO_RESET	BIT(1)
#define MICAS_I2C_EXT_ADDR		0x10
#define MICAS_I2C_EXT_CHAN		0x14
#define MICAS_I2C_IN_CHAN		0x18
#define MICAS_I2C_SLAVE			0x1c
#define MICAS_I2C_REG_ADDR		0x20
#define MICAS_I2C_REG_LEN		0x30
#define MICAS_I2C_DATA_LEN		0x34
#define MICAS_I2C_CTRL			0x38
#define   MICAS_I2C_CTRL_READ		BIT(0)
#define   MICAS_I2C_CTRL_START		BIT(1)
#define MICAS_I2C_STATUS		0x3c
#define   MICAS_I2C_STATUS_FAIL		BIT(0)
#define   MICAS_I2C_STATUS_BUSY		BIT(1)
#define MICAS_I2C_ERR_VEC		0x48
#define   MICAS_I2C_ERR_STRETCH		1
#define   MICAS_I2C_ERR_DEADLOCK	2
#define   MICAS_I2C_ERR_NO_ACK		3

/* The controller takes at most this many "register address" bytes. */
#define MICAS_I2C_REG_ADDR_MAX		16

/*
 * How the registers of one controller are reached.
 *
 * The registers are 32 bits wide and little-endian. @read and @write take a
 * register offset that is a multiple of four and any number of bytes; a last
 * partial word is written with the bytes given and read for the bytes asked.
 * Both return 0 or a negative errno and may be called with the bus lock of
 * the adapter held.
 *
 * @reset pulses the reset line of the controller. It may sleep. Optional.
 */
struct micas_i2c_io_ops {
	int (*read)(void *io, u32 reg, u8 *buf, size_t len);
	int (*write)(void *io, u32 reg, const u8 *buf, size_t len);
	void (*reset)(void *io);
};

/*
 * @name:	name of the I2C adapter. platform_manager finds adapters that
 *		are not behind the FPGA by this name, so it must be unique.
 * @owner:	the module of the caller. The adapter goes away when that
 *		module lets go of the device, so it is the one a user of the
 *		adapter (an open /dev/i2c-N) has to keep from being unloaded.
 * @ops, @io:	register access.
 * @buf_reg:	offset of the data buffer.
 * @buf_len:	size of the data buffer in bytes; at least an SMBus block
 *		with its count and checksum bytes.
 */
struct micas_i2c_config {
	const char *name;
	struct module *owner;
	const struct micas_i2c_io_ops *ops;
	void *io;
	u32 buf_reg;
	u32 buf_len;
};

struct micas_i2c;
struct i2c_adapter;

int devm_micas_i2c_add(struct device *dev, const struct micas_i2c_config *cfg);

/* For the mux driver: the controller an adapter hangs off, or NULL. */
struct micas_i2c *micas_i2c_from_adapter(struct i2c_adapter *adap);
int micas_i2c_reg_write8(struct micas_i2c *i2c, u32 reg, u8 val);

extern struct auxiliary_driver micas_i2c_fpga_driver;
extern struct i2c_driver micas_i2c_mux_driver;

#endif /* __MICAS_I2C_H__ */
