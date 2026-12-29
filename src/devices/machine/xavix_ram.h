// license:BSD-3-Clause
// copyright-holders:MagikalUnicorn

#ifndef MAME_MACHINE_XAVIX_RAM_H
#define MAME_MACHINE_XAVIX_RAM_H

#pragma once

// On one original XaviX, most SRAM bits returned to the same state at
// power-up. About 2.6% of work RAM and 2.7% of voice RAM bits differed
// between starts, often at the same locations. Use the measured bias of
// each bank and repeat one power-up for deterministic input playback.
// Assume the same biases on XaviX2000 and SuperXaviX.
class xavix_ram_initializer
{
public:
	explicit xavix_ram_initializer(running_machine &machine) : m_machine(machine) { }

	u8 byte(u32 set_percent) const
	{
		u8 data = 0;
		for (u32 bit = 0; bit < 8; ++bit)
		{
			if (m_machine.rand() % 100 < set_percent)
				data |= 1U << bit;
		}
		return data;
	}

private:
	running_machine &m_machine;
};

#endif // MAME_MACHINE_XAVIX_RAM_H
