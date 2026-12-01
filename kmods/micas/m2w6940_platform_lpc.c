// SPDX-License-Identifier: GPL-2.0+
/*
 * Devices of the Micas M2-W6940-64OC that are on no bus the kernel can
 * enumerate.
 *
 * Derived from wb_io_dev.c, wb_indirect_dev.c and the board files
 * wb_io_dev_device.c, wb_indirect_dev_device.c, wb_fpga_i2c_bus_device.c
 * and wb_i2c_gpio_device.c, Copyright (C) 2024 Micas Networks Inc.
 *
 * The CPU reaches two CPLDs through I/O ports on the LPC bus:
 *
 *   m2w6940_basecpld	BASE CPLD, ports 0x900-0x9ff: state of the power
 *			supplies, cause of the last reset, the chassis LEDs
 *			and four I2C controllers. Power supplies, fans, the
 *			management CPLD and a part of the sensors are on the
 *			buses of these controllers.
 *   m2w6940_cpucpld	CPU CPLD, ports 0xa00-0xaff: only its version is shown.
 *
 * It reaches the system EEPROM through two pins of the SoC that are driven
 * as an I2C bus by the kernel driver i2c-gpio.
 *
 * platform_manager creates devices on PCI and on I2C only, so this module
 * creates the three platform devices itself when it is loaded. It does not
 * look for the hardware first and must be loaded on this board only.
 */

#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/gpio/machine.h>
#include <linux/io.h>
#include <linux/ioport.h>
#include <linux/kernel.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_data/i2c-gpio.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>

#include "micas_cpld.h"
#include "micas_i2c.h"

enum {
	M2W6940_BASECPLD,
	M2W6940_CPUCPLD,
};

/*
 * I/O ports. Of the CPU CPLD only the version registers are used: the
 * firmware lays claim to several ranges in 0xa00-0xaff, and a request for
 * ports that span them is refused.
 */
#define M2W6940_BASECPLD_PORT		0x900
#define M2W6940_BASECPLD_PORTS		0x100
#define M2W6940_CPUCPLD_PORT		0xa00
#define M2W6940_CPUCPLD_PORTS		0x004

/* BASE CPLD */
#define M2W6940_BASECPLD_REBOOT_CAUSE	0x1d
#define M2W6940_BASECPLD_BMC_UART	0x41
#define   M2W6940_BASECPLD_BMC_UART_OPEN	0x01
#define M2W6940_BASECPLD_PSU_STATUS	0x58
#define M2W6940_BASECPLD_SYS_LED	0xd2
#define M2W6940_BASECPLD_PSU_LED	0xd3
#define M2W6940_BASECPLD_FAN_LED	0xd4

/*
 * The registers of an I2C controller in the BASE CPLD are reached through a
 * window of eleven ports: four data bytes to write, the address of the
 * register, four data bytes read, and the operation, which starts the access.
 */
#define M2W6940_LPC_WIN_WR_DATA		0x0
#define M2W6940_LPC_WIN_ADDR_LOW	0x4
#define M2W6940_LPC_WIN_ADDR_HIGH	0x5
#define M2W6940_LPC_WIN_RD_DATA		0x6
#define M2W6940_LPC_WIN_OP		0xa
#define   M2W6940_LPC_WIN_OP_WRITE	0x2
#define   M2W6940_LPC_WIN_OP_READ	0x3

/* Behind a window: the controller, its reset register and its data buffer. */
#define M2W6940_LPC_I2C_SIZE		0x230
#define M2W6940_LPC_I2C_RESET		0x7c
#define M2W6940_LPC_I2C_BUF_REG		0x100
#define M2W6940_LPC_I2C_BUF_LEN		0x100

#define M2W6940_LPC_I2C_RESET_HOLD_US	50

/* The pins of the system EEPROM bus on the GPIO controller of the SoC. */
#define M2W6940_SOC_GPIO		"INTC3001:00"
#define M2W6940_SOC_GPIO_SDA		181
#define M2W6940_SOC_GPIO_SCL		180

struct m2w6940_lpccpld {
	u16 base;
};

struct m2w6940_lpc_i2c {
	struct mutex lock;	/* one access through the window at a time */
	u16 win;
};

/* The adapter names are what platform_manager finds the buses by. */
static const struct {
	const char *name;
	u8 win;
} m2w6940_basecpld_i2c[] = {
	{ "Micas BASE CPLD I2C master 1", 0x70 },
	{ "Micas BASE CPLD I2C master 2", 0x80 },
	{ "Micas BASE CPLD I2C master 3", 0x90 },
	{ "Micas BASE CPLD I2C master 4", 0xa0 },
};

/*
 * The state of a power supply is three bits of one register: no alert,
 * output good and, active low, present.
 */
static const struct micas_cpld_attr m2w6940_basecpld_attrs[] = {
	{
		.name = "psu1_present", .reg = M2W6940_BASECPLD_PSU_STATUS,
		.shift = 2, .width = 1, .flags = MICAS_CPLD_F_INVERT,
	}, {
		.name = "psu1_output_ok", .reg = M2W6940_BASECPLD_PSU_STATUS,
		.shift = 1, .width = 1,
	}, {
		.name = "psu1_alert", .reg = M2W6940_BASECPLD_PSU_STATUS,
		.shift = 0, .width = 1, .flags = MICAS_CPLD_F_INVERT,
	}, {
		.name = "psu2_present", .reg = M2W6940_BASECPLD_PSU_STATUS,
		.shift = 6, .width = 1, .flags = MICAS_CPLD_F_INVERT,
	}, {
		.name = "psu2_output_ok", .reg = M2W6940_BASECPLD_PSU_STATUS,
		.shift = 5, .width = 1,
	}, {
		.name = "psu2_alert", .reg = M2W6940_BASECPLD_PSU_STATUS,
		.shift = 4, .width = 1, .flags = MICAS_CPLD_F_INVERT,
	}, {
		.name = "reboot_cause",
		.reg = M2W6940_BASECPLD_REBOOT_CAUSE, .width = 8,
	},
};

static const struct micas_cpld_led m2w6940_basecpld_leds[] = {
	{ "sys_led", M2W6940_BASECPLD_SYS_LED },
	{ "psu_led", M2W6940_BASECPLD_PSU_LED },
	{ "fan_led", M2W6940_BASECPLD_FAN_LED },
};

static int m2w6940_lpccpld_reg_read(void *context, unsigned int reg,
				    unsigned int *val)
{
	struct m2w6940_lpccpld *cpld = context;

	*val = inb(cpld->base + reg);
	return 0;
}

static int m2w6940_lpccpld_reg_write(void *context, unsigned int reg,
				     unsigned int val)
{
	struct m2w6940_lpccpld *cpld = context;

	outb(val, cpld->base + reg);
	return 0;
}

static const struct regmap_config m2w6940_lpccpld_regmap_config[] = {
	[M2W6940_BASECPLD] = {
		.reg_bits = MICAS_CPLD_REG_BITS,
		.val_bits = MICAS_CPLD_VAL_BITS,
		.max_register = M2W6940_BASECPLD_PORTS - 1,
		.reg_read = m2w6940_lpccpld_reg_read,
		.reg_write = m2w6940_lpccpld_reg_write,
	},
	[M2W6940_CPUCPLD] = {
		.reg_bits = MICAS_CPLD_REG_BITS,
		.val_bits = MICAS_CPLD_VAL_BITS,
		.max_register = M2W6940_CPUCPLD_PORTS - 1,
		.reg_read = m2w6940_lpccpld_reg_read,
		.reg_write = m2w6940_lpccpld_reg_write,
	},
};

static void m2w6940_lpc_i2c_op(struct m2w6940_lpc_i2c *li, u32 reg, u8 op)
{
	outb(reg & 0xff, li->win + M2W6940_LPC_WIN_ADDR_LOW);
	outb(reg >> 8, li->win + M2W6940_LPC_WIN_ADDR_HIGH);
	outb(op, li->win + M2W6940_LPC_WIN_OP);
}

static int m2w6940_lpc_i2c_read(void *io, u32 reg, u8 *buf, size_t len)
{
	struct m2w6940_lpc_i2c *li = io;
	size_t i, j;

	if (reg % 4 || reg + len > M2W6940_LPC_I2C_SIZE)
		return -EINVAL;

	mutex_lock(&li->lock);
	for (i = 0; i < len; i += 4) {
		m2w6940_lpc_i2c_op(li, reg + i, M2W6940_LPC_WIN_OP_READ);
		for (j = 0; j < 4 && i + j < len; j++)
			buf[i + j] = inb(li->win + M2W6940_LPC_WIN_RD_DATA + j);
	}
	mutex_unlock(&li->lock);
	return 0;
}

static int m2w6940_lpc_i2c_write(void *io, u32 reg, const u8 *buf, size_t len)
{
	struct m2w6940_lpc_i2c *li = io;
	size_t i, j;

	if (reg % 4 || reg + len > M2W6940_LPC_I2C_SIZE)
		return -EINVAL;

	mutex_lock(&li->lock);
	for (i = 0; i < len; i += 4) {
		for (j = 0; j < 4 && i + j < len; j++)
			outb(buf[i + j],
			     li->win + M2W6940_LPC_WIN_WR_DATA + j);
		m2w6940_lpc_i2c_op(li, reg + i, M2W6940_LPC_WIN_OP_WRITE);
	}
	mutex_unlock(&li->lock);
	return 0;
}

static void m2w6940_lpc_i2c_reset(void *io)
{
	static const u8 on[4] = { 1 };
	static const u8 off[4] = { 0 };

	m2w6940_lpc_i2c_write(io, M2W6940_LPC_I2C_RESET, on, sizeof(on));
	usleep_range(M2W6940_LPC_I2C_RESET_HOLD_US,
		     2 * M2W6940_LPC_I2C_RESET_HOLD_US);
	m2w6940_lpc_i2c_write(io, M2W6940_LPC_I2C_RESET, off, sizeof(off));
	usleep_range(M2W6940_LPC_I2C_RESET_HOLD_US,
		     2 * M2W6940_LPC_I2C_RESET_HOLD_US);
}

static const struct micas_i2c_io_ops m2w6940_lpc_i2c_io_ops = {
	.read = m2w6940_lpc_i2c_read,
	.write = m2w6940_lpc_i2c_write,
	.reset = m2w6940_lpc_i2c_reset,
};

static int m2w6940_basecpld_add_i2c(struct device *dev,
				    struct m2w6940_lpccpld *cpld)
{
	struct micas_i2c_config cfg = {
		.owner = THIS_MODULE,
		.ops = &m2w6940_lpc_i2c_io_ops,
		.buf_reg = M2W6940_LPC_I2C_BUF_REG,
		.buf_len = M2W6940_LPC_I2C_BUF_LEN,
	};
	struct m2w6940_lpc_i2c *li;
	unsigned int i;
	int ret;

	li = devm_kcalloc(dev, ARRAY_SIZE(m2w6940_basecpld_i2c), sizeof(*li),
			  GFP_KERNEL);
	if (!li)
		return -ENOMEM;

	for (i = 0; i < ARRAY_SIZE(m2w6940_basecpld_i2c); i++, li++) {
		mutex_init(&li->lock);
		li->win = cpld->base + m2w6940_basecpld_i2c[i].win;

		cfg.name = m2w6940_basecpld_i2c[i].name;
		cfg.io = li;
		ret = devm_micas_i2c_add(dev, &cfg);
		if (ret)
			return ret;
	}
	return 0;
}

static int m2w6940_basecpld_init(struct device *dev,
				 struct m2w6940_lpccpld *cpld,
				 struct regmap *map)
{
	int ret;

	/*
	 * The vendor opens the serial port between the CPU and the BMC at
	 * every boot, before anything else is done with the board.
	 */
	ret = regmap_write(map, M2W6940_BASECPLD_BMC_UART,
			   M2W6940_BASECPLD_BMC_UART_OPEN);
	if (ret)
		return ret;

	ret = devm_micas_cpld_add_attrs(dev, m2w6940_basecpld_attrs,
					ARRAY_SIZE(m2w6940_basecpld_attrs));
	if (ret)
		return ret;

	ret = devm_micas_cpld_add_leds(dev, m2w6940_basecpld_leds,
				       ARRAY_SIZE(m2w6940_basecpld_leds));
	if (ret)
		return ret;

	return m2w6940_basecpld_add_i2c(dev, cpld);
}

static int m2w6940_lpccpld_probe(struct platform_device *pdev)
{
	const struct platform_device_id *id = platform_get_device_id(pdev);
	struct device *dev = &pdev->dev;
	struct m2w6940_lpccpld *cpld;
	struct resource *res;
	struct regmap *map;
	kernel_ulong_t type;

	/* No entry of the table: bound by name through driver_override. */
	if (!id)
		return -ENODEV;
	type = id->driver_data;

	res = platform_get_resource(pdev, IORESOURCE_IO, 0);
	if (!res)
		return -ENODEV;
	if (!devm_request_region(dev, res->start, resource_size(res),
				 dev_name(dev)))
		return dev_err_probe(dev, -EBUSY, "%pR is in use\n", res);

	cpld = devm_kzalloc(dev, sizeof(*cpld), GFP_KERNEL);
	if (!cpld)
		return -ENOMEM;
	cpld->base = res->start;

	map = devm_regmap_init(dev, NULL, cpld,
			       &m2w6940_lpccpld_regmap_config[type]);
	if (IS_ERR(map))
		return PTR_ERR(map);

	if (type == M2W6940_BASECPLD)
		return m2w6940_basecpld_init(dev, cpld, map);

	return devm_micas_cpld_add_attrs(dev, NULL, 0);
}

static const struct platform_device_id m2w6940_lpccpld_ids[] = {
	{ "m2w6940_basecpld", M2W6940_BASECPLD },
	{ "m2w6940_cpucpld", M2W6940_CPUCPLD },
	{},
};

static struct platform_driver m2w6940_lpccpld_driver = {
	.driver = {
		.name = "m2w6940_lpccpld",
	},
	.probe = m2w6940_lpccpld_probe,
	.id_table = m2w6940_lpccpld_ids,
};

static const struct resource m2w6940_basecpld_res =
	DEFINE_RES_IO(M2W6940_BASECPLD_PORT, M2W6940_BASECPLD_PORTS);

static const struct resource m2w6940_cpucpld_res =
	DEFINE_RES_IO(M2W6940_CPUCPLD_PORT, M2W6940_CPUCPLD_PORTS);

static struct gpiod_lookup_table m2w6940_i2c_gpio_lookup = {
	.dev_id = "i2c-gpio",
	.table = {
		GPIO_LOOKUP(M2W6940_SOC_GPIO, M2W6940_SOC_GPIO_SDA, "sda",
			    GPIO_ACTIVE_HIGH | GPIO_OPEN_DRAIN),
		GPIO_LOOKUP(M2W6940_SOC_GPIO, M2W6940_SOC_GPIO_SCL, "scl",
			    GPIO_ACTIVE_HIGH | GPIO_OPEN_DRAIN),
		{}
	},
};

/* Half a clock period in microseconds, as the vendor sets it. */
static const struct i2c_gpio_platform_data m2w6940_i2c_gpio_pdata = {
	.udelay = 2,
};

static struct platform_device *m2w6940_basecpld_pdev;
static struct platform_device *m2w6940_cpucpld_pdev;
static struct platform_device *m2w6940_i2c_gpio_pdev;

static int __init m2w6940_platform_init(void)
{
	struct platform_device *pdev;
	int ret;

	ret = platform_driver_register(&m2w6940_lpccpld_driver);
	if (ret)
		return ret;

	pdev = platform_device_register_simple("m2w6940_basecpld",
					       PLATFORM_DEVID_NONE,
					       &m2w6940_basecpld_res, 1);
	if (IS_ERR(pdev)) {
		ret = PTR_ERR(pdev);
		goto err_driver;
	}
	m2w6940_basecpld_pdev = pdev;

	pdev = platform_device_register_simple("m2w6940_cpucpld",
					       PLATFORM_DEVID_NONE,
					       &m2w6940_cpucpld_res, 1);
	if (IS_ERR(pdev)) {
		ret = PTR_ERR(pdev);
		goto err_basecpld;
	}
	m2w6940_cpucpld_pdev = pdev;

	/* With no device number the bus gets the next free I2C bus number. */
	gpiod_add_lookup_table(&m2w6940_i2c_gpio_lookup);
	pdev = platform_device_register_data(NULL, "i2c-gpio",
					     PLATFORM_DEVID_NONE,
					     &m2w6940_i2c_gpio_pdata,
					     sizeof(m2w6940_i2c_gpio_pdata));
	if (IS_ERR(pdev)) {
		ret = PTR_ERR(pdev);
		goto err_cpucpld;
	}
	m2w6940_i2c_gpio_pdev = pdev;
	return 0;

err_cpucpld:
	gpiod_remove_lookup_table(&m2w6940_i2c_gpio_lookup);
	platform_device_unregister(m2w6940_cpucpld_pdev);
err_basecpld:
	platform_device_unregister(m2w6940_basecpld_pdev);
err_driver:
	platform_driver_unregister(&m2w6940_lpccpld_driver);
	return ret;
}
module_init(m2w6940_platform_init);

static void __exit m2w6940_platform_exit(void)
{
	platform_device_unregister(m2w6940_i2c_gpio_pdev);
	gpiod_remove_lookup_table(&m2w6940_i2c_gpio_lookup);
	platform_device_unregister(m2w6940_cpucpld_pdev);
	platform_device_unregister(m2w6940_basecpld_pdev);
	platform_driver_unregister(&m2w6940_lpccpld_driver);
}
module_exit(m2w6940_platform_exit);

MODULE_DESCRIPTION("Micas M2-W6940-64OC LPC CPLD and system EEPROM bus driver");
MODULE_LICENSE("GPL");
MODULE_SOFTDEP("post: i2c-gpio");
MODULE_VERSION(BSP_VERSION);
