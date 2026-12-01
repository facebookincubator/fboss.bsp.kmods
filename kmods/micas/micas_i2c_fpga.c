// SPDX-License-Identifier: GPL-2.0+
/*
 * I2C controllers inside the MAC FPGA of Micas switches.
 *
 * Derived from wb_fpga_i2c_bus_drv.c, wb_pcie_dev.c and the board file
 * wb_fpga_i2c_bus_device.c, Copyright (C) 2024 Micas Networks Inc.
 *
 * The FPGA is bound to the FBOSS driver fboss_iob_pci; platform_manager
 * creates one auxiliary device "i2c_master_micas" per controller and passes
 * the offset of its register block in BAR 0.
 */

#include <linux/auxiliary_bus.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pci.h>

#include "fbiob-auxdev.h"
#include "micas_i2c.h"

#define MICAS_FPGA_I2C_BLK_SIZE		0x100
#define MICAS_FPGA_I2C_BUF_REG		0x80
#define MICAS_FPGA_I2C_BUF_LEN		0x80

#define MICAS_FPGA_RESET_HOLD_US	50

/* The MAC FPGA of the M2-W6940-64OC, the only one known so far. */
#define MICAS_FPGA_M2W6940_MAC		0x7011

/*
 * Reset lines of the I2C controllers. They are in the common register area
 * of the FPGA, not in the block of the controller: one register each for the
 * first four controllers, one bit each in register 0x7c for the others.
 * Valid for the MAC FPGA of the M2-W6940-64OC.
 */
#define MICAS_FPGA_I2C_RESET_SHARED	0x7c

static u32 micas_fpga_i2c_reset_line(u32 csr, u32 *mask)
{
	switch (csr) {
	case 0x1400:
		*mask = BIT(0);
		return 0x4c;
	case 0x1500:
		*mask = BIT(0);
		return 0x50;
	case 0x1800:
		*mask = BIT(0);
		return 0x54;
	case 0x1900:
		*mask = BIT(0);
		return 0x58;
	case 0x1a00:
		*mask = BIT(0);
		return MICAS_FPGA_I2C_RESET_SHARED;
	}
	if (csr >= 0x2000 && csr <= 0x2f00 && !(csr & 0xff)) {
		*mask = BIT(((csr - 0x2000) >> 8) + 1);
		return MICAS_FPGA_I2C_RESET_SHARED;
	}
	return 0;
}

struct micas_fpga_i2c {
	void __iomem *csr;
	void __iomem *reset;
	u32 reset_mask;
};

/* Serializes pulses on the reset register that several controllers share. */
static DEFINE_MUTEX(micas_fpga_i2c_reset_lock);

static int micas_fpga_i2c_read(void *io, u32 reg, u8 *buf, size_t len)
{
	struct micas_fpga_i2c *fi = io;
	size_t i, j;
	u32 val;

	if (reg % 4 || reg + len > MICAS_FPGA_I2C_BLK_SIZE)
		return -EINVAL;

	for (i = 0; i < len; i += 4) {
		val = readl(fi->csr + reg + i);
		for (j = 0; j < 4 && i + j < len; j++)
			buf[i + j] = val >> (8 * j);
	}
	return 0;
}

static int micas_fpga_i2c_write(void *io, u32 reg, const u8 *buf, size_t len)
{
	struct micas_fpga_i2c *fi = io;
	size_t i, j;
	u32 val;

	if (reg % 4 || reg + len > MICAS_FPGA_I2C_BLK_SIZE)
		return -EINVAL;

	for (i = 0; i < len; i += 4) {
		val = 0;
		for (j = 0; j < 4 && i + j < len; j++)
			val |= (u32)buf[i + j] << (8 * j);
		writel(val, fi->csr + reg + i);
	}
	return 0;
}

static void micas_fpga_i2c_reset(void *io)
{
	struct micas_fpga_i2c *fi = io;

	mutex_lock(&micas_fpga_i2c_reset_lock);
	writel(fi->reset_mask, fi->reset);
	usleep_range(MICAS_FPGA_RESET_HOLD_US, 2 * MICAS_FPGA_RESET_HOLD_US);
	writel(0, fi->reset);
	usleep_range(MICAS_FPGA_RESET_HOLD_US, 2 * MICAS_FPGA_RESET_HOLD_US);
	mutex_unlock(&micas_fpga_i2c_reset_lock);
}

static const struct micas_i2c_io_ops micas_fpga_i2c_io_ops = {
	.read = micas_fpga_i2c_read,
	.write = micas_fpga_i2c_write,
	.reset = micas_fpga_i2c_reset,
};

static int micas_fpga_i2c_probe(struct auxiliary_device *auxdev,
				const struct auxiliary_device_id *id)
{
	struct fbiob_aux_adapter *aux =
		container_of(auxdev, struct fbiob_aux_adapter, auxdev);
	struct device *dev = &auxdev->dev;
	struct micas_i2c_config cfg = {};
	struct micas_fpga_i2c *fi;
	resource_size_t bar, csr_bus;
	struct pci_dev *pdev;
	u32 csr, reset_reg;
	char *name;

	if (!dev->parent || !dev_is_pci(dev->parent))
		return -ENODEV;
	pdev = to_pci_dev(dev->parent);

	/* The offsets and reset lines below are those of one FPGA. */
	if (pdev->vendor != PCI_VENDOR_ID_XILINX ||
	    pdev->device != MICAS_FPGA_M2W6940_MAC)
		return dev_err_probe(dev, -ENODEV,
				     "FPGA %04x:%04x is not known\n",
				     pdev->vendor, pdev->device);

	/* fboss_iob_pci has turned the offset into a bus address. */
	bar = pci_resource_start(pdev, 0);
	csr_bus = aux->data.csr_offset;
	if (csr_bus < bar || csr_bus - bar + MICAS_FPGA_I2C_BLK_SIZE >
			     pci_resource_len(pdev, 0))
		return dev_err_probe(dev, -EINVAL,
				     "register block outside BAR 0\n");
	csr = csr_bus - bar;

	fi = devm_kzalloc(dev, sizeof(*fi), GFP_KERNEL);
	if (!fi)
		return -ENOMEM;

	/*
	 * Nothing tells an I2C controller from another function of the FPGA,
	 * so only the offsets known to hold one are taken.
	 */
	reset_reg = micas_fpga_i2c_reset_line(csr, &fi->reset_mask);
	if (!reset_reg)
		return dev_err_probe(dev, -EINVAL,
				     "no I2C controller at offset 0x%x\n", csr);

	if (!devm_request_mem_region(dev, csr_bus, MICAS_FPGA_I2C_BLK_SIZE,
				     dev_name(dev)))
		return dev_err_probe(dev, -EBUSY,
				     "register block at offset 0x%x is in use\n",
				     csr);

	fi->csr = devm_ioremap(dev, csr_bus, MICAS_FPGA_I2C_BLK_SIZE);
	if (!fi->csr)
		return -ENOMEM;

	/* Controllers share a reset register, so it is mapped, not claimed. */
	fi->reset = devm_ioremap(dev, bar + reset_reg, 4);
	if (!fi->reset)
		return -ENOMEM;

	name = devm_kasprintf(dev, GFP_KERNEL, "micas-i2c %s.%u at 0x%x",
			      auxdev->name, auxdev->id, csr);
	if (!name)
		return -ENOMEM;

	cfg.name = name;
	cfg.owner = THIS_MODULE;
	cfg.ops = &micas_fpga_i2c_io_ops;
	cfg.io = fi;
	cfg.buf_reg = MICAS_FPGA_I2C_BUF_REG;
	cfg.buf_len = MICAS_FPGA_I2C_BUF_LEN;
	return devm_micas_i2c_add(dev, &cfg);
}

static const struct auxiliary_device_id micas_fpga_i2c_ids[] = {
	{ .name = FBOSS_IOB_PCI_DRIVER ".i2c_master_micas" },
	{},
};
MODULE_DEVICE_TABLE(auxiliary, micas_fpga_i2c_ids);

struct auxiliary_driver micas_i2c_fpga_driver = {
	.name = "fpga",
	.probe = micas_fpga_i2c_probe,
	.id_table = micas_fpga_i2c_ids,
};
