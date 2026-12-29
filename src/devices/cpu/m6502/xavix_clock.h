// license:BSD-3-Clause
// copyright-holders:David Haywood, MagikalUnicorn

#ifndef MAME_CPU_M6502_XAVIX_CLOCK_H
#define MAME_CPU_M6502_XAVIX_CLOCK_H

#pragma once

// XaviX peripherals run from the master clock. Use the calling device's
// clock so changes to its configured frequency are reflected immediately.
class xavix_clock
{
public:
	static constexpr u32 ORIGINAL_CPU_DIVIDER = 3;

	explicit xavix_clock(device_t const &source) : m_source(source) { }

	// Rounding avoids losing a divider edge when an interval spans a whole second.
	u64 rounded_master_clocks(attotime duration) const
	{
		return (m_source.attotime_to_clocks(duration * 2) + 1) / 2;
	}

	u64 now() const { return rounded_master_clocks(m_source.machine().time()); }

	// Round an original XaviX peripheral deadline up to a whole CPU cycle.
	attotime cpu_cycle_delay(u64 clocks) const
	{
		return attotime::from_ticks((clocks + ORIGINAL_CPU_DIVIDER - 1) / ORIGINAL_CPU_DIVIDER, m_source.clock() / ORIGINAL_CPU_DIVIDER);
	}

private:
	device_t const &m_source;
};

#endif // MAME_CPU_M6502_XAVIX_CLOCK_H
