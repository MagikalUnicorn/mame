// license:BSD-3-Clause
// copyright-holders:David Haywood, MagikalUnicorn
/***************************************************************************

    XaviX arithmetic unit. Provides signed or unsigned 8-bit multiplication,
    optional accumulation into a 16-bit result, and an 8-bit shifter.
    Original XaviX shifts in place independently of the multiplier. XaviX2000 and
    SuperXaviX are modelled with shared operand and result registers.
    Software can also write the product bytes directly.

    On original XaviX the next load sees the completed result. Consecutive
    writes in a read-modify-write instruction can overlap. The multiplier
    still uses the previous accumulator and the shifter has only partly
    applied the first command. Later generations use immediate results.

***************************************************************************/

#include "emu.h"
#include "xavix_math.h"

#include "xavix_clock.h"

#include <algorithm>
#include <bit>
#include <cstdlib>

#define VERBOSE 0
#include "logmacro.h"

DEFINE_DEVICE_TYPE(XAVIX_MATH, xavix_math_device, "xavix_math", "XaviX Math Unit")

xavix_math_device::xavix_math_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock, xavix_generation generation)
	: device_t(mconfig, XAVIX_MATH, tag, owner, clock)
	, m_generation(generation)
	, m_open_bus_cb(*this, 0)
{
}

void xavix_math_device::map(address_map &map)
{
	if (m_generation == xavix_generation::ORIGINAL)
	{
		map(0x0, 0x0).lr8(NAME([this] () -> u8 { return m_shift_ctrl | (m_open_bus_cb() & 0x30); })).w(FUNC(xavix_math_device::original_shift_w));
		map(0x1, 0x1).lrw8(NAME([this] () { return m_shift_data; }), NAME([this] (u8 data)
		{
			m_shift_data = data;
			m_shift_clock = 0;
		}));
	}
	else
	{
		map(0x0, 0x0).rw(FUNC(xavix_math_device::shift_ctrl_r), FUNC(xavix_math_device::shift_ctrl_w));
		map(0x1, 0x1).rw(FUNC(xavix_math_device::shift_result_r), FUNC(xavix_math_device::multiplicand_w));
	}

	map(0x2, 0x2).rw(FUNC(xavix_math_device::multiplier_ctrl_r), FUNC(xavix_math_device::multiplier_ctrl_w));
	map(0x3, 0x3).rw(FUNC(xavix_math_device::multiplicand_r), FUNC(xavix_math_device::multiplicand_w));
	map(0x4, 0x4).rw(FUNC(xavix_math_device::multiplier_r), FUNC(xavix_math_device::multiplier_w));
	map(0x5, 0x6).rw(FUNC(xavix_math_device::product_r), FUNC(xavix_math_device::product_w));
}

void xavix_math_device::device_start()
{
	if (m_generation == xavix_generation::ORIGINAL)
	{
		save_item(NAME(m_shift_clock));
		save_item(NAME(m_multiply_clock));
		save_item(NAME(m_accumulator));
		save_item(NAME(m_shift_input));
		save_item(NAME(m_shift_ctrl));
		save_item(NAME(m_shift_data));
	}

	save_item(NAME(m_multiplier_ctrl));
	save_item(NAME(m_multiplicand));
	save_item(NAME(m_multiplier));
	save_item(NAME(m_result));
}

void xavix_math_device::device_reset()
{
	m_shift_clock = 0;
	m_multiply_clock = 0;
	m_accumulator = 0;
	m_shift_input = 0;
	m_shift_ctrl = 0;
	m_shift_data = 0;
	m_multiplier_ctrl = 0;
	m_multiplicand = 0;
	m_multiplier = 0;
	m_result = 0;
}

// An original XaviX internal write takes three master clocks, or four
// with a wait state.
bool xavix_math_device::consecutive_writes(u64 clocks)
{
	return clocks == 3 || clocks == 4;
}

// A signed four-bit count selects the direction. Seven arithmetic right
// shifts already fill the byte with its sign.
u8 xavix_math_device::shift_distance(u8 control)
{
	u8 const distance = std::abs(util::sext(control, 4));
	return BIT(control, 7) ? std::min<u8>(distance, 7) : distance;
}

u8 xavix_math_device::shift(u8 value, u8 control, u8 distance)
{
	bool const right = BIT(control, 3);
	if (BIT(control, 7))
	{
		if (right)
			return s8(value) >> distance;
		return (value & 0x80) | ((value << distance) & 0x7f);
	}
	if (BIT(control, 6))
		return std::rotl(value, right ? -distance : distance);
	return right ? (value >> distance) : (value << distance);
}

// In its 3D stages epo_guru loads $7ff1 before shifting and reads the result there.
void xavix_math_device::original_shift_w(u8 data)
{
	LOG("%s: original_shift_w %02x\n", machine().describe_context(), data);
	u8 const distance = shift_distance(data);
	u64 const now = xavix_clock(*this).now();
	u64 const elapsed = now - m_shift_clock;
	if (consecutive_writes(elapsed))
	{
		// Only the low two bits of the distance contribute to a partial
		// shift. Up to two steps finish before the next write. A step on
		// the write boundary uses the new mode and direction.
		u8 const steps = shift_distance(m_shift_ctrl) & 3;
		u8 const done = std::min<u8>(steps, elapsed - 2);
		m_shift_data = shift(m_shift_input, m_shift_ctrl, done);
		if (steps > done && (distance & 3))
			m_shift_data = shift(m_shift_data, data, 1);
	}

	m_shift_clock = now;
	m_shift_ctrl = data & 0xcf;
	m_shift_input = m_shift_data;
	m_shift_data = shift(m_shift_input, data, distance);
}

u8 xavix_math_device::shift_ctrl_r()
{
	return (BIT(m_multiplier_ctrl, 1) << 7) | (m_multiplier & 0x4f);
}

void xavix_math_device::shift_ctrl_w(u8 data)
{
	// The shift count and input share the multiplier's operand registers.
	// Starting a shift selects its input sign and disables accumulation.
	LOG("%s: shift_ctrl_w %02x\n", machine().describe_context(), data);
	m_multiplier_ctrl = BIT(data, 7) << 1;
	m_multiplier = data;
	// A signed four-bit count selects the low or high byte of this result.
	s16 const value = BIT(m_multiplier_ctrl, 1) ? s8(m_multiplicand) : m_multiplicand;
	m_result = u16(value * (1 << BIT(m_multiplier, 0, 3)));
}

u8 xavix_math_device::shift_result_r()
{
	u8 const lower = m_result;
	u8 const upper = m_result >> 8;
	u8 const result = BIT(m_multiplier, 6) ? upper ^ lower : BIT(m_multiplier, 3) ? upper : lower;

	if (!machine().side_effects_disabled())
		LOG("%s: shift_result_r %02x\n", machine().describe_context(), result);
	return result;
}

u8 xavix_math_device::multiplier_ctrl_r()
{
	return (m_multiplier_ctrl & 0x83) | (m_open_bus_cb() & 0x7c);
}

void xavix_math_device::multiplier_ctrl_w(u8 data)
{
	// Bit 7 adds to the previous result; bits 1/0 select signed operands.
	LOG("%s: multiplier_ctrl_w %02x\n", machine().describe_context(), data);
	m_multiplier_ctrl = data & (m_generation == xavix_generation::ORIGINAL ? 0xc3 : 0x83);
}

u8 xavix_math_device::multiplicand_r()
{
	return m_multiplicand;
}

void xavix_math_device::multiplicand_w(u8 data)
{
	LOG("%s: multiplicand_w %02x\n", machine().describe_context(), data);
	m_multiplicand = data;
}

u8 xavix_math_device::multiplier_r()
{
	return m_multiplier;
}

void xavix_math_device::multiplier_w(u8 data)
{
	LOG("%s: multiplier_w %02x\n", machine().describe_context(), data);
	m_multiplier = data;
	multiply();
}

u8 xavix_math_device::product_r(offs_t offset)
{
	u8 const result = BIT(m_result, 8 * offset, 8);
	if (!machine().side_effects_disabled())
		LOG("%s: product_r %d %02x\n", machine().describe_context(), offset, result);
	return result;
}

void xavix_math_device::product_w(offs_t offset, u8 data)
{
	m_multiply_clock = 0;

	// rad_madf writes the base address here before adding an indexed offset.
	LOG("%s: product_w %d %02x\n", machine().describe_context(), offset, data);
	if (offset)
		m_result = (m_result & 0x00ff) | (u16(data) << 8);
	else
		m_result = (m_result & 0xff00) | data;
}

void xavix_math_device::multiply()
{
	// On original XaviX, $80 feeds back the high byte of the product and
	// $c0 uses the operand written to $7ff3, as in epo_quiz.
	// Bit 6 selects the operand even though it doesn't read back.
	bool const accumulate = BIT(m_multiplier_ctrl, 7);
	u16 accumulator = m_result;
	if (m_generation == xavix_generation::ORIGINAL && accumulate)
	{
		// Both writes of a read-modify-write operation use the same
		// accumulator, including the high byte fed back as an operand.
		u64 const now = xavix_clock(*this).now();
		u64 const elapsed = now - m_multiply_clock;
		if (consecutive_writes(elapsed))
			accumulator = m_accumulator;
		m_multiply_clock = now;
		m_accumulator = accumulator;
	}

	bool const feedback = m_generation == xavix_generation::ORIGINAL && accumulate && !BIT(m_multiplier_ctrl, 6);
	u8 const operand = feedback ? (accumulator >> 8) : m_multiplicand;
	s16 const multiplicand = BIT(m_multiplier_ctrl, 1) ? s8(operand) : operand;
	s16 const multiplier = BIT(m_multiplier_ctrl, 0) ? s8(m_multiplier) : m_multiplier;
	u16 const result = u16(multiplicand * multiplier);

	m_result = accumulate ? accumulator + result : result;
}
