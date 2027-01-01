// license:BSD-3-Clause
// copyright-holders:David Haywood, MagikalUnicorn
// XaviX2000 CPU read timing and priority registers. Bus arbitration has yet to be measured.

#include "emu.h"
#include "xavix_bus.h"

#include "cpu/m6502/xavix2000.h"

DEFINE_DEVICE_TYPE(XAVIX2000_BUS, xavix2000_bus_device, "xavix2000_bus", "XaviX2000 Bus Arbitration Controller")

xavix2000_bus_device::xavix2000_bus_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock)
	: xavix_bus_device_base(mconfig, XAVIX2000_BUS, tag, owner, clock, 0x01)
{
}

void xavix2000_bus_device::device_start()
{
	xavix_bus_device_base::device_start();
	save_item(NAME(m_read_phase));
}

void xavix2000_bus_device::device_reset()
{
	xavix_bus_device_base::device_reset();
	m_read_phase = 0;
}

u8 xavix2000_bus_device::cpu_read_cycles(u8 clocks)
{
	// The CPU runs at half the master clock. Carry odd external read
	// lengths across accesses without charging a whole extra cycle.
	constexpr u8 divider = xavix2000_device::CLOCK_DIVIDER;
	if (clocks <= divider)
		return 1;
	clocks += m_read_phase;
	m_read_phase = clocks % divider;
	return clocks / divider;
}
