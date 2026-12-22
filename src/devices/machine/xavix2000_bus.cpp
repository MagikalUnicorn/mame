// license:BSD-3-Clause
// copyright-holders:David Haywood, MagikalUnicorn
// XaviX2000 priority registers. Bus arbitration has yet to be measured.

#include "emu.h"
#include "xavix_bus.h"

DEFINE_DEVICE_TYPE(XAVIX2000_BUS, xavix2000_bus_device, "xavix2000_bus", "XaviX2000 Bus Arbitration Controller")

xavix2000_bus_device::xavix2000_bus_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock)
	: xavix_bus_device_base(mconfig, XAVIX2000_BUS, tag, owner, clock, 0x01)
{
}
