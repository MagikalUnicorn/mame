// license:BSD-3-Clause
// copyright-holders:David Haywood, MagikalUnicorn

#ifndef MAME_CPU_M6502_XAVIX_BUS_TIMING_H
#define MAME_CPU_M6502_XAVIX_BUS_TIMING_H

#pragma once

#include "emucore.h"

class xavix_bus_timing
{
public:
	// High banks are external throughout the 64 KiB window. Low banks split at 0x8000.
	static constexpr bool external_access(u32 address) { return BIT(address, 23) || BIT(address, 15); }

	// XaviX and XaviX2000 select area A or B by A22 or A23
	// (US6070205A, figs. 10 and 11). SuperXaviX splits area B in two.
	static constexpr u8 mapped_region(u32 address, u8 map_control)
	{
		return BIT(address, BIT(map_control, 0) ? 22 : 23);
	}

	static constexpr u8 fixed_region(u32 address)
	{
		u8 const region = BIT(address, 21, 2);
		return region < 2 ? 0 : region - 1;
	}

	// XaviX adds two turnaround clocks to CPU and DMA reads. XaviX2000
	// uses the programmed duration directly. Zero denotes an internal access.
	static constexpr u8 read_clocks_with_turnaround(u8 access) { return access ? access + 2 : 0; }

	// The three-bit access code selects byte-wide transfers without
	// page timing when written through the SuperXaviX compatibility registers.
	static constexpr xavix_bus_timing from_access_code(u8 code) { return xavix_bus_timing((code & 7) << 1); }
	explicit constexpr xavix_bus_timing(u8 control) : m_control(control) { }

	constexpr u8 raw_control() const { return m_control; }
	constexpr u8 access_code() const { return BIT(m_control, 1, 3); }

	constexpr u8 access_clocks() const
	{
		u8 const code = access_code();
		return code ? code : 8;
	}

	constexpr u8 burst_clocks(u32 address, u32 next) const
	{
		u8 const page = BIT(m_control, 4, 2);
		if (!page || ((address ^ next) & ~util::make_bitmask<u32>(page + 1)))
			return access_clocks();
		u8 const clocks = BIT(m_control, 6, 2);
		return clocks ? clocks : 4;
	}

	constexpr u8 lanes() const { return BIT(m_control, 0) ? 2 : 1; }
	constexpr u8 lane_mask(u32 address) const { return lanes() == 2 ? 3 : 1U << BIT(address, 0); }
	constexpr u8 transfer_bytes(u32 address) const { return lanes() == 2 ? 2 - BIT(address, 0) : 1; }

private:
	u8 const m_control;
};

#endif // MAME_CPU_M6502_XAVIX_BUS_TIMING_H
