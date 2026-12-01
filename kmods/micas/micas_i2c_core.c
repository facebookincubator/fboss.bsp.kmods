// SPDX-License-Identifier: GPL-2.0+
/*
 * I2C controller of Micas switches (MAC FPGA and BASE CPLD): transfers.
 *
 * Derived from wb_fpga_i2c_bus_drv.c, Copyright (C) 2024 Micas Networks Inc.
 * The register sequences are kept as they are in that driver.
 *
 * One controller drives one I2C bus. It cannot send arbitrary message
 * sequences. A transfer is one of:
 *   - a write of up to <data buffer> bytes;
 *   - a read of up to <data buffer> bytes;
 *   - a write of up to 16 bytes followed by a read from the same device. The
 *     controller takes the written bytes as a register address, so a read
 *     longer than the data buffer is split into several transactions and the
 *     register address is advanced between them.
 *
 * The controller also operates the multiplexers behind it; see
 * micas_i2c_mux.c.
 */

#include <linux/auxiliary_bus.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/errno.h>
#include <linux/i2c.h>
#include <linux/i2c-mux.h>
#include <linux/jiffies.h>
#include <linux/module.h>

#include "micas_i2c.h"

/* Values the vendor driver programs into every controller. */
#define MICAS_I2C_SCALE_VAL		0x4e
#define MICAS_I2C_FILTER_VAL		0x7c
#define MICAS_I2C_STRETCH_VAL		0x7c

#define MICAS_I2C_POLL_US		40
#define MICAS_I2C_XFER_TIMEOUT_MS	250
#define MICAS_I2C_ADAP_TIMEOUT_MS	3000

struct micas_i2c {
	struct device *dev;
	struct i2c_adapter adap;
	struct i2c_adapter_quirks quirks;
	const struct micas_i2c_io_ops *ops;
	void *io;
	u32 buf_reg;
	u32 buf_len;
};

static int micas_i2c_write(struct micas_i2c *i2c, u32 reg, const u8 *buf,
			   size_t len)
{
	return i2c->ops->write(i2c->io, reg, buf, len);
}

static int micas_i2c_read8(struct micas_i2c *i2c, u32 reg, u8 *val)
{
	return i2c->ops->read(i2c->io, reg, val, 1);
}

int micas_i2c_reg_write8(struct micas_i2c *i2c, u32 reg, u8 val)
{
	return micas_i2c_write(i2c, reg, &val, 1);
}

static int micas_i2c_write32(struct micas_i2c *i2c, u32 reg, u32 val)
{
	u8 buf[4] = { val, val >> 8, val >> 16, val >> 24 };

	return micas_i2c_write(i2c, reg, buf, sizeof(buf));
}

static int micas_i2c_init_hw(struct micas_i2c *i2c)
{
	int ret;

	ret = micas_i2c_reg_write8(i2c, MICAS_I2C_SCALE, MICAS_I2C_SCALE_VAL);
	if (ret)
		return ret;
	ret = micas_i2c_reg_write8(i2c, MICAS_I2C_FILTER,
				   MICAS_I2C_FILTER_VAL);
	if (ret)
		return ret;
	return micas_i2c_reg_write8(i2c, MICAS_I2C_STRETCH,
				    MICAS_I2C_STRETCH_VAL);
}

/* A status register that cannot be read counts as busy. */
static bool micas_i2c_busy(struct micas_i2c *i2c)
{
	u8 status;

	if (micas_i2c_read8(i2c, MICAS_I2C_STATUS, &status))
		return true;
	return status & MICAS_I2C_STATUS_BUSY;
}

static int micas_i2c_wait(struct micas_i2c *i2c)
{
	unsigned long end = jiffies +
			    msecs_to_jiffies(MICAS_I2C_XFER_TIMEOUT_MS);

	while (micas_i2c_busy(i2c)) {
		if (time_after(jiffies, end))
			return micas_i2c_busy(i2c) ? -EBUSY : 0;
		usleep_range(MICAS_I2C_POLL_US, 2 * MICAS_I2C_POLL_US);
	}
	return 0;
}

static int micas_i2c_result(struct micas_i2c *i2c)
{
	u8 val;
	int ret;

	ret = micas_i2c_read8(i2c, MICAS_I2C_STATUS, &val);
	if (ret)
		return ret;
	if (!(val & MICAS_I2C_STATUS_FAIL))
		return 0;

	ret = micas_i2c_read8(i2c, MICAS_I2C_ERR_VEC, &val);
	if (ret)
		return ret;
	switch (val) {
	case MICAS_I2C_ERR_STRETCH:
		return -ETIMEDOUT;
	case MICAS_I2C_ERR_DEADLOCK:
		return -EDEADLK;
	case MICAS_I2C_ERR_NO_ACK:
		return -ENXIO;
	default:
		return -EREMOTEIO;
	}
}

/*
 * One transaction on the wire. @raddr holds @raddr_len register address bytes,
 * last byte of the address first, as the controller wants them.
 */
static int micas_i2c_xact(struct micas_i2c *i2c, u16 addr, const u8 *raddr,
			  u8 raddr_len, u8 *data, u32 len, bool read)
{
	int ret;

	ret = micas_i2c_reg_write8(i2c, MICAS_I2C_SLAVE, addr);
	if (ret)
		return ret;
	if (raddr_len) {
		ret = micas_i2c_write(i2c, MICAS_I2C_REG_ADDR, raddr,
				      raddr_len);
		if (ret)
			return ret;
	}
	ret = micas_i2c_write32(i2c, MICAS_I2C_DATA_LEN, len);
	if (ret)
		return ret;
	ret = micas_i2c_reg_write8(i2c, MICAS_I2C_REG_LEN, raddr_len);
	if (ret)
		return ret;
	if (!read) {
		ret = micas_i2c_write(i2c, i2c->buf_reg, data, len);
		if (ret)
			return ret;
	}
	ret = micas_i2c_reg_write8(i2c, MICAS_I2C_CTRL,
				   MICAS_I2C_CTRL_START |
				   (read ? MICAS_I2C_CTRL_READ : 0));
	if (ret)
		return ret;

	ret = micas_i2c_wait(i2c);
	if (ret)
		return ret;
	ret = micas_i2c_result(i2c);
	if (ret)
		return ret;

	if (read)
		ret = i2c->ops->read(i2c->io, i2c->buf_reg, data, len);
	return ret;
}

static int micas_i2c_do_read(struct micas_i2c *i2c, u16 addr, u8 *raddr,
			     u8 raddr_len, u8 *data, u32 len)
{
	unsigned int carry, i;
	int ret;

	while (len > i2c->buf_len) {
		ret = micas_i2c_xact(i2c, addr, raddr, raddr_len, data,
				     i2c->buf_len, true);
		if (ret)
			return ret;

		/* Advance the register address by one data buffer. */
		carry = i2c->buf_len;
		for (i = 0; i < raddr_len && carry; i++) {
			carry += raddr[i];
			raddr[i] = carry & 0xff;
			carry >>= 8;
		}
		data += i2c->buf_len;
		len -= i2c->buf_len;
	}
	return micas_i2c_xact(i2c, addr, raddr, raddr_len, data, len, true);
}

/*
 * SMBus block read. The controller has to be told the length up front, so
 * the count byte is read first and the whole block in a second transaction.
 */
static int micas_i2c_do_read_block(struct micas_i2c *i2c, struct i2c_msg *msg,
				   const u8 *raddr, u8 raddr_len)
{
	u16 extra = msg->len;	/* the count byte, plus PEC if asked for */
	u8 count;
	int ret;

	/*
	 * The second transaction has to fit the data buffer whatever count
	 * the device gives. A program using /dev/i2c-N may ask for more
	 * extra bytes than the two of SMBus.
	 */
	if (extra + I2C_SMBUS_BLOCK_MAX > i2c->buf_len)
		return -EOPNOTSUPP;

	ret = micas_i2c_xact(i2c, msg->addr, raddr, raddr_len, &count, 1,
			     true);
	if (ret)
		return ret;
	if (count > I2C_SMBUS_BLOCK_MAX)
		return -EPROTO;

	msg->len = extra + count;
	ret = micas_i2c_xact(i2c, msg->addr, raddr, raddr_len, msg->buf,
			     msg->len, true);
	if (ret)
		return ret;

	/*
	 * The caller goes by the count in the block. A device that gives
	 * another count the second time has not been read to the end.
	 */
	return msg->buf[0] == count ? 0 : -EPROTO;
}

static void micas_i2c_recover(struct micas_i2c *i2c)
{
	if (i2c->ops->reset)
		i2c->ops->reset(i2c->io);
	micas_i2c_init_hw(i2c);
}

static int micas_i2c_xfer(struct i2c_adapter *adap, struct i2c_msg *msgs,
			  int num)
{
	struct micas_i2c *i2c = i2c_get_adapdata(adap);
	struct i2c_msg *msg = &msgs[num - 1];
	u8 raddr[MICAS_I2C_REG_ADDR_MAX] = {};
	u8 raddr_len = 0;
	int i, ret;

	/*
	 * The adapter quirks have checked the shape of the transfer: one
	 * message, or a write followed by a read from the same device, with
	 * the lengths the controller can take.
	 */
	if (num < 1 || num > 2)
		return -EOPNOTSUPP;

	/* The controller takes seven bit addresses only. */
	for (i = 0; i < num; i++)
		if (msgs[i].addr > 0x7f || (msgs[i].flags & I2C_M_TEN))
			return -EOPNOTSUPP;

	if (micas_i2c_busy(i2c)) {
		dev_warn_ratelimited(i2c->dev,
				     "controller busy before a transfer, resetting it\n");
		micas_i2c_recover(i2c);
		return -EAGAIN;
	}

	if (num == 2) {
		if (msgs[0].len > MICAS_I2C_REG_ADDR_MAX)
			return -EOPNOTSUPP;
		raddr_len = msgs[0].len;
		for (i = 0; i < raddr_len; i++)
			raddr[i] = msgs[0].buf[raddr_len - 1 - i];
	}

	if (!(msg->flags & I2C_M_RD))
		ret = micas_i2c_xact(i2c, msg->addr, NULL, 0, msg->buf,
				     msg->len, false);
	else if (msg->flags & I2C_M_RECV_LEN)
		ret = micas_i2c_do_read_block(i2c, msg, raddr, raddr_len);
	else
		ret = micas_i2c_do_read(i2c, msg->addr, raddr, raddr_len,
					msg->buf, msg->len);

	return ret ? ret : num;
}

static u32 micas_i2c_func(struct i2c_adapter *adap)
{
	/* No zero-length messages, so no SMBus quick command. */
	return I2C_FUNC_I2C | I2C_FUNC_SMBUS_READ_BLOCK_DATA |
	       (I2C_FUNC_SMBUS_EMUL & ~I2C_FUNC_SMBUS_QUICK);
}

static const struct i2c_algorithm micas_i2c_algo = {
	.master_xfer = micas_i2c_xfer,
	.functionality = micas_i2c_func,
};

struct micas_i2c *micas_i2c_from_adapter(struct i2c_adapter *adap)
{
	struct i2c_adapter *parent;

	while ((parent = i2c_parent_is_i2c_adapter(adap)))
		adap = parent;
	if (adap->algo != &micas_i2c_algo)
		return NULL;
	return i2c_get_adapdata(adap);
}

int devm_micas_i2c_add(struct device *dev, const struct micas_i2c_config *cfg)
{
	struct micas_i2c *i2c;
	int ret;

	if (!cfg->name || !cfg->ops || !cfg->ops->read || !cfg->ops->write ||
	    cfg->buf_len < I2C_SMBUS_BLOCK_MAX + 2)
		return -EINVAL;

	i2c = devm_kzalloc(dev, sizeof(*i2c), GFP_KERNEL);
	if (!i2c)
		return -ENOMEM;

	i2c->dev = dev;
	i2c->ops = cfg->ops;
	i2c->io = cfg->io;
	i2c->buf_reg = cfg->buf_reg;
	i2c->buf_len = cfg->buf_len;

	ret = micas_i2c_init_hw(i2c);
	if (ret)
		return dev_err_probe(dev, ret,
				     "cannot initialize the I2C controller\n");

	/*
	 * In a combined transfer the read may be of any length; a read or a
	 * write on its own has to fit the data buffer.
	 */
	i2c->quirks.flags = I2C_AQ_COMB_WRITE_THEN_READ | I2C_AQ_NO_ZERO_LEN;
	i2c->quirks.max_comb_1st_msg_len = MICAS_I2C_REG_ADDR_MAX;
	i2c->quirks.max_read_len = cfg->buf_len;
	i2c->quirks.max_write_len = cfg->buf_len;

	i2c->adap.owner = cfg->owner;
	i2c->adap.algo = &micas_i2c_algo;
	i2c->adap.quirks = &i2c->quirks;
	i2c->adap.timeout = msecs_to_jiffies(MICAS_I2C_ADAP_TIMEOUT_MS);
	i2c->adap.dev.parent = dev;
	strscpy(i2c->adap.name, cfg->name, sizeof(i2c->adap.name));
	i2c_set_adapdata(&i2c->adap, i2c);

	ret = devm_i2c_add_adapter(dev, &i2c->adap);
	if (ret)
		return dev_err_probe(dev, ret, "cannot add the I2C adapter\n");

	dev_info(dev, "i2c-%d: %s, %u byte data buffer\n", i2c->adap.nr,
		 i2c->adap.name, i2c->buf_len);
	return 0;
}
EXPORT_SYMBOL_GPL(devm_micas_i2c_add);

static int __init micas_i2c_init(void)
{
	int ret;

	ret = i2c_add_driver(&micas_i2c_mux_driver);
	if (ret)
		return ret;
	ret = auxiliary_driver_register(&micas_i2c_fpga_driver);
	if (ret)
		i2c_del_driver(&micas_i2c_mux_driver);
	return ret;
}
module_init(micas_i2c_init);

static void __exit micas_i2c_exit(void)
{
	auxiliary_driver_unregister(&micas_i2c_fpga_driver);
	i2c_del_driver(&micas_i2c_mux_driver);
}
module_exit(micas_i2c_exit);

MODULE_DESCRIPTION("Micas FPGA/CPLD I2C controller driver");
MODULE_LICENSE("GPL");
MODULE_VERSION(BSP_VERSION);
