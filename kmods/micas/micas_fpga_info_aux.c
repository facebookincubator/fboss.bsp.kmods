// SPDX-License-Identifier: GPL-2.0+
/*
 * Version of the MAC FPGA of Micas switches.
 *
 * The register comes from the Micas platform modules for SONiC,
 * Copyright (C) 2024 Micas Networks Inc.
 *
 * The FPGA is bound to the FBOSS driver fboss_iob_pci; platform_manager
 * creates the auxiliary device "fpga_info_iob" on it. The files are those of
 * the FBOSS BSP API: fpga_ver, fpga_sub_ver and fw_ver.
 *
 * platform_manager takes only a few fixed names for such a device, and this
 * one is also the name of the device of Meta's own FPGAs (fboss_iob_info).
 * That driver reads other registers and must not be loaded on this board;
 * the package of the board does not contain it.
 *
 * The FPGA has one version register of 32 bits. The vendor shows it as one
 * hexadecimal number and gives its parts no meaning. Here the upper half is
 * the major and the lower half the minor version.
 */

#include <linux/auxiliary_bus.h>
#include <linux/device.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/pci.h>
#include <linux/sysfs.h>

#include "fbiob-auxdev.h"

#define MICAS_FPGA_INFO_VERSION		0x00
#define MICAS_FPGA_INFO_SIZE		0x04

static u32 micas_fpga_info_major(struct device *dev)
{
	void __iomem *base = dev_get_drvdata(dev);

	return readl(base + MICAS_FPGA_INFO_VERSION) >> 16;
}

static u32 micas_fpga_info_minor(struct device *dev)
{
	void __iomem *base = dev_get_drvdata(dev);

	return readl(base + MICAS_FPGA_INFO_VERSION) & 0xffff;
}

static ssize_t fpga_ver_show(struct device *dev,
			     struct device_attribute *dattr, char *buf)
{
	return sysfs_emit(buf, "%u\n", micas_fpga_info_major(dev));
}
static DEVICE_ATTR_RO(fpga_ver);

static ssize_t fpga_sub_ver_show(struct device *dev,
				 struct device_attribute *dattr, char *buf)
{
	return sysfs_emit(buf, "%u\n", micas_fpga_info_minor(dev));
}
static DEVICE_ATTR_RO(fpga_sub_ver);

static ssize_t fw_ver_show(struct device *dev, struct device_attribute *dattr,
			   char *buf)
{
	return sysfs_emit(buf, "%u.%u\n", micas_fpga_info_major(dev),
			  micas_fpga_info_minor(dev));
}
static DEVICE_ATTR_RO(fw_ver);

static struct attribute *micas_fpga_info_attrs[] = {
	&dev_attr_fpga_ver.attr,
	&dev_attr_fpga_sub_ver.attr,
	&dev_attr_fw_ver.attr,
	NULL
};
ATTRIBUTE_GROUPS(micas_fpga_info);

static int micas_fpga_info_probe(struct auxiliary_device *auxdev,
				 const struct auxiliary_device_id *id)
{
	struct fbiob_aux_adapter *aux =
		container_of(auxdev, struct fbiob_aux_adapter, auxdev);
	struct device *dev = &auxdev->dev;
	resource_size_t bar, addr;
	void __iomem *base;

	if (!dev->parent || !dev_is_pci(dev->parent))
		return -ENODEV;

	/* fboss_iob_pci has turned the offset into a bus address. */
	bar = pci_resource_start(to_pci_dev(dev->parent), 0);
	addr = aux->data.csr_offset;
	if (addr < bar || addr - bar + MICAS_FPGA_INFO_SIZE >
			  pci_resource_len(to_pci_dev(dev->parent), 0))
		return dev_err_probe(dev, -EINVAL,
				     "version register outside BAR 0\n");

	if (!devm_request_mem_region(dev, addr, MICAS_FPGA_INFO_SIZE,
				     dev_name(dev)))
		return dev_err_probe(dev, -EBUSY,
				     "version register is in use\n");

	base = devm_ioremap(dev, addr, MICAS_FPGA_INFO_SIZE);
	if (!base)
		return -ENOMEM;

	dev_set_drvdata(dev, base);
	return 0;
}

static const struct auxiliary_device_id micas_fpga_info_ids[] = {
	{ .name = FBOSS_IOB_PCI_DRIVER ".fpga_info_iob" },
	{},
};
MODULE_DEVICE_TABLE(auxiliary, micas_fpga_info_ids);

static struct auxiliary_driver micas_fpga_info_driver = {
	.driver = {
		.dev_groups = micas_fpga_info_groups,
	},
	.probe = micas_fpga_info_probe,
	.id_table = micas_fpga_info_ids,
};
module_auxiliary_driver(micas_fpga_info_driver);

MODULE_DESCRIPTION("Micas MAC FPGA version driver");
MODULE_LICENSE("GPL");
MODULE_VERSION(BSP_VERSION);
