// SPDX-License-Identifier: GPL-2.0+
/*
 * Multiplexers operated by the I2C controller of Micas switches.
 *
 * Derived from wb_fpga_pca954x_drv.c, Copyright (C) 2024 Micas Networks Inc.
 *
 * Nothing is sent to these devices over I2C. The controller switches them
 * itself, as part of each transfer, according to three of its registers:
 *
 *   micas_i2c_in1, micas_i2c_in4
 *	the switch inside the controller, with one or four outputs. The
 *	I2C address of the device is not used; the vendor tables give 0x70
 *	or 0x71.
 *   micas_i2c_ext8
 *	a PCA9548 on the board. The controller is given its I2C address and
 *	the channel, and selects the channel before the transfer.
 *
 * An external multiplexer sits behind an output of the internal switch, so
 * the two are stacked: controller -> micas_i2c_in1 -> micas_i2c_ext8 -> bus.
 */

#include <linux/device.h>
#include <linux/i2c.h>
#include <linux/i2c-mux.h>
#include <linux/module.h>

#include "micas_i2c.h"

struct micas_i2c_mux_type {
	unsigned int nchans;
	bool external;
};

static const struct micas_i2c_mux_type micas_i2c_mux_in1 = { 1, false };
static const struct micas_i2c_mux_type micas_i2c_mux_in4 = { 4, false };
static const struct micas_i2c_mux_type micas_i2c_mux_ext8 = { 8, true };

struct micas_i2c_mux {
	struct micas_i2c *i2c;
	const struct micas_i2c_mux_type *type;
	u8 addr;
};

/* Both callbacks run with the bus lock of the controller's adapter held. */
static int micas_i2c_mux_select(struct i2c_mux_core *muxc, u32 chan)
{
	struct micas_i2c_mux *mux = i2c_mux_priv(muxc);
	int ret;

	if (!mux->type->external)
		return micas_i2c_reg_write8(mux->i2c, MICAS_I2C_IN_CHAN,
					    BIT(chan));

	/* Without NO_RESET the controller resets the PCA9548 when needed. */
	ret = micas_i2c_reg_write8(mux->i2c, MICAS_I2C_EXT_FLAG,
				   MICAS_I2C_EXT_FLAG_PRESENT);
	if (ret)
		return ret;
	ret = micas_i2c_reg_write8(mux->i2c, MICAS_I2C_EXT_ADDR, mux->addr);
	if (ret)
		return ret;
	return micas_i2c_reg_write8(mux->i2c, MICAS_I2C_EXT_CHAN, BIT(chan));
}

static int micas_i2c_mux_deselect(struct i2c_mux_core *muxc, u32 chan)
{
	struct micas_i2c_mux *mux = i2c_mux_priv(muxc);
	int ret, ret2;

	if (!mux->type->external)
		return micas_i2c_reg_write8(mux->i2c, MICAS_I2C_IN_CHAN, 0);

	ret = micas_i2c_reg_write8(mux->i2c, MICAS_I2C_EXT_FLAG,
				   MICAS_I2C_EXT_FLAG_NO_RESET);
	ret2 = micas_i2c_reg_write8(mux->i2c, MICAS_I2C_EXT_CHAN, 0);
	return ret ? ret : ret2;
}

static int micas_i2c_mux_probe(struct i2c_client *client)
{
	const struct micas_i2c_mux_type *type;
	struct i2c_mux_core *muxc;
	struct micas_i2c_mux *mux;
	struct micas_i2c *i2c;
	unsigned int chan;
	int ret;

	type = i2c_get_match_data(client);
	if (!type)
		return -ENODEV;

	i2c = micas_i2c_from_adapter(client->adapter);
	if (!i2c)
		return dev_err_probe(&client->dev, -ENODEV,
				     "not behind a Micas I2C controller\n");

	muxc = i2c_mux_alloc(client->adapter, &client->dev, type->nchans,
			     sizeof(*mux), 0, micas_i2c_mux_select,
			     micas_i2c_mux_deselect);
	if (!muxc)
		return -ENOMEM;

	mux = i2c_mux_priv(muxc);
	mux->i2c = i2c;
	mux->type = type;
	mux->addr = client->addr;
	i2c_set_clientdata(client, muxc);

	for (chan = 0; chan < type->nchans; chan++) {
		ret = i2c_mux_add_adapter(muxc, 0, chan);
		if (ret) {
			i2c_mux_del_adapters(muxc);
			return ret;
		}
	}
	return 0;
}

static void micas_i2c_mux_remove(struct i2c_client *client)
{
	i2c_mux_del_adapters(i2c_get_clientdata(client));
}

static const struct i2c_device_id micas_i2c_mux_ids[] = {
	{ "micas_i2c_in1", (kernel_ulong_t)&micas_i2c_mux_in1 },
	{ "micas_i2c_in4", (kernel_ulong_t)&micas_i2c_mux_in4 },
	{ "micas_i2c_ext8", (kernel_ulong_t)&micas_i2c_mux_ext8 },
	{},
};
MODULE_DEVICE_TABLE(i2c, micas_i2c_mux_ids);

struct i2c_driver micas_i2c_mux_driver = {
	.driver = {
		.name = "micas_i2c_mux",
	},
	.probe = micas_i2c_mux_probe,
	.remove = micas_i2c_mux_remove,
	.id_table = micas_i2c_mux_ids,
};
