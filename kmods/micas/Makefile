#!/bin/make -f
# SPDX-License-Identifier: GPL-2.0+
#
# Micas platforms.
#
# Common:
#   micas_i2c         I2C controller of the MAC FPGA and the BASE CPLD, and the
#                     multiplexers it operates
#   micas_cpld        sysfs files and LEDs of CPLD registers
#   micas_fpga_info   MAC FPGA version
#
# M2-W6940-64OC (TH5, 64 x 800G + 2 x 25G):
#   m2w6940_platform  BASE and CPU CPLD on the LPC bus, with the four I2C
#                     controllers in the BASE CPLD, and the system EEPROM bus
#   m2w6940_cpld      MAC CPLD A, B and C and MGMT CPLD (transceiver control,
#                     ASIC temperature, supply voltages)
#   m2w6940_fancpld   FAN CPLD (fan speed and faults, PWM, presence, supply
#                     voltages, LEDs)
#
# Hardware monitoring chips on Micas boards that have no driver in the kernel:
#   ct7148               Sensylink CT7318 temperature sensor
#   wb_csu550            power supply units (PMBus)
#   wb_ucd9081           TI UCD9081 voltage monitor
#   wb_xdpe132g5c_pmbus  Infineon XDPE132G5C / XDPE1A2G5B core regulators (PMBus)

obj-m += micas_i2c.o
micas_i2c-objs := micas/micas_i2c_core.o micas/micas_i2c_fpga.o micas/micas_i2c_mux.o
obj-m += micas_cpld.o
micas_cpld-objs := micas/micas_cpld_core.o
obj-m += micas_fpga_info.o
micas_fpga_info-objs := micas/micas_fpga_info_aux.o

obj-m += m2w6940_platform.o
m2w6940_platform-objs := micas/m2w6940_platform_lpc.o
obj-m += m2w6940_cpld.o
m2w6940_cpld-objs := micas/m2w6940_cpld_i2c.o
obj-m += m2w6940_fancpld.o
m2w6940_fancpld-objs := micas/m2w6940_fancpld_i2c.o

obj-m += ct7148.o
ct7148-objs := micas/ct7148.o
obj-m += wb_csu550.o
wb_csu550-objs := micas/wb_csu550.o
obj-m += wb_ucd9081.o
wb_ucd9081-objs := micas/wb_ucd9081.o
obj-m += wb_xdpe132g5c_pmbus.o
wb_xdpe132g5c_pmbus-objs := micas/wb_xdpe132g5c_pmbus.o
