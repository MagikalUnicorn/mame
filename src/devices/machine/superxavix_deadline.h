// license:BSD-3-Clause
// copyright-holders:MagikalUnicorn

#ifndef MAME_MACHINE_SUPERXAVIX_DEADLINE_H
#define MAME_MACHINE_SUPERXAVIX_DEADLINE_H

#pragma once

#include "emucore.h"

// Order zero leaves the event to the MAME scheduler. Local events on
// the same master clock run in the order the peripherals requested them.
struct superxavix_deadline
{
	constexpr superxavix_deadline(u64 when, u64 sequence)
		: clock(sequence ? when : ~u64(0)), order(sequence)
	{
	}

	constexpr bool operator<=(superxavix_deadline const &other) const
	{
		return clock == other.clock ? order <= other.order : clock < other.clock;
	}

	u64 const clock;
	u64 const order;
};

#endif // MAME_MACHINE_SUPERXAVIX_DEADLINE_H
