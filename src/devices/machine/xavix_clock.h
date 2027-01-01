// license:BSD-3-Clause
// copyright-holders:David Haywood, MagikalUnicorn

#ifndef MAME_MACHINE_XAVIX_CLOCK_H
#define MAME_MACHINE_XAVIX_CLOCK_H

#pragma once

// XaviX peripherals run from the master clock. Use the calling device's
// clock so changes to its configured frequency are reflected immediately.
class xavix_clock
{
public:
	explicit xavix_clock(device_t const &source) : m_source(source) { }

	// Rounding avoids losing a divider edge when an interval spans a whole second.
	u64 rounded_master_clocks(attotime duration) const
	{
		return (m_source.attotime_to_clocks(duration * 2) + 1) / 2;
	}

	u64 now() const { return rounded_master_clocks(m_source.machine().time()); }

private:
	device_t const &m_source;
};

#endif // MAME_MACHINE_XAVIX_CLOCK_H
