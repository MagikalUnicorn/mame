// license:BSD-3-Clause
// copyright-holders:David Haywood, MagikalUnicorn
/***************************************************************************

    XaviX general-purpose timer. Implements an 8-bit counter with a programmable
    prescaler, reload value and terminal-count interrupt. The original timer
    counts down and resumes the held count on Run. Later models support
    selectable counting modes. Timer events and register accesses advance
    the same clock-based counter state.

    On original XaviX a rising edge of the selected prescaler bit clocks
    the counter. Disabling the interrupt also clears its pending request.

***************************************************************************/

#include "emu.h"
#include "xavix_timer.h"

#include "xavix_soc.h"

#include "cpu/m6502/xavix.h"

#define LOG_TIMER (1U << 1)
#define VERBOSE 0
#include "logmacro.h"

DEFINE_DEVICE_TYPE(XAVIX_TIMER, xavix_timer_device, "xavix_timer", "XaviX General Timer")

xavix_timer_device::xavix_timer_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock, xavix_generation generation)
	: device_t(mconfig, XAVIX_TIMER, tag, owner, clock)
	, m_irq_cb(*this)
	, m_access_phase_cb(*this, 0)
	, m_generation(generation)
{
}

void xavix_timer_device::map(address_map &map)
{
	map(0x00, 0x00).rw(FUNC(xavix_timer_device::status_r), FUNC(xavix_timer_device::ctrl_w));
	map(0x01, 0x01).rw(FUNC(xavix_timer_device::reload_r), FUNC(xavix_timer_device::reload_w));
	map(0x02, 0x02).rw(FUNC(xavix_timer_device::prescaler_r), FUNC(xavix_timer_device::prescaler_w));
	map(0x03, 0x03).r(FUNC(xavix_timer_device::count_r));
	// On original XaviX the timer counts down after writing 0, 1, 2 or 3 to $7c04.
	if (m_generation == xavix_generation::ORIGINAL)
		map(0x04, 0x04).noprw();
	else
		map(0x04, 0x04).rw(FUNC(xavix_timer_device::mode_r), FUNC(xavix_timer_device::mode_w));
}

void xavix_timer_device::device_start()
{
	m_irq_cb.resolve_safe();
	m_timer = timer_alloc(FUNC(xavix_timer_device::timer_expired), this);

	save_item(NAME(m_ctrl));
	save_item(NAME(m_reload));
	save_item(NAME(m_prescaler));
	save_item(NAME(m_count));
	save_item(NAME(m_mode));
	save_item(NAME(m_prescaler_count));
	save_item(NAME(m_last_clock));
}

void xavix_timer_device::device_reset()
{
	m_ctrl = 0;
	m_reload = 0;
	m_prescaler = 0;
	// Reading COUNT immediately after reset on original XaviX returned $ff.
	// Zero interrupts ddrfammt, rad_bb2 and evio before their handlers are installed.
	// TODO: Check power-on variation. A separate startup returned $e1.
	m_count = (m_generation == xavix_generation::ORIGINAL) ? 0xff : 0;
	m_mode = 0;
	m_prescaler_count = 0;
	m_last_clock = current_clock();
	m_timer->enable(false);
	update_irq();
}

u32 xavix_timer_device::divisor() const
{
	return 1U << (m_prescaler + 2);
}

u32 xavix_timer_device::prescaler_phase() const
{
	// With tiles disabled, original XaviX measurements at settings 4 and 5
	// put the first decrement half a period plus two master clocks after the aligned reload edge.
	return m_prescaler_count - 2;
}

u32 xavix_timer_device::clocks_to_tick() const
{
	if (m_generation == xavix_generation::ORIGINAL)
	{
		// The next rising edge is halfway through a prescaler period.
		u32 const period = divisor();
		return period - ((prescaler_phase() + period / 2) & (period - 1));
	}
	return m_prescaler_count + 1;
}

u64 xavix_timer_device::current_clock() const
{
	return xavix_soc_device_base::rounded_master_clocks(*this, machine().time());
}

u8 xavix_timer_device::access_phase(read_or_write access)
{
	// SuperXaviX samples reads before the counter advances. Writes take
	// effect on that edge, so their results are visible one clock later.
	if (m_generation == xavix_generation::SUPER_XAVIX)
		return access == read_or_write::WRITE ? 1 : 0;

	// Only CPU accesses include the partial cycle carried over from bus waits.
	if (m_generation == xavix_generation::ORIGINAL && machine().scheduler().currently_executing())
		return m_access_phase_cb();

	return 0;
}

u64 xavix_timer_device::terminal_clock() const
{
	return m_last_clock + clocks_to_tick() + u64(terminal_ticks(m_count) - 1) * divisor();
}

u32 xavix_timer_device::terminal_ticks(u8 count) const
{
	// Down-counting modes terminate at zero or one; up-counting modes
	// terminate at the preset. Include the terminal count itself.
	return u8(m_mode < 2 ? count - m_mode : m_reload - count) + 1;
}

auto xavix_timer_device::current_counter(u64 now) const -> counter_state
{
	counter_state state{m_ctrl, m_count, m_prescaler_count};
	// A timer callback can run a few clocks ahead of the next CPU access.
	// Retain its processed counter state until CPU time catches up.
	if (now <= m_last_clock)
		return state;
	u64 const clocks = now - m_last_clock;

	if (!BIT(state.control, 0))
	{
		// On later models an empty prescaler reloads even when stopped.
		if (m_generation != xavix_generation::ORIGINAL && !state.prescaler_count)
			state.prescaler_count = divisor() - 1;
		return state;
	}

	u32 const first = clocks_to_tick();
	if (m_generation == xavix_generation::ORIGINAL)
		state.prescaler_count += u32(clocks);
	else if (clocks < first)
		state.prescaler_count -= clocks;
	else
		state.prescaler_count = divisor() - 1 - (clocks - first) % divisor();

	if (clocks >= first)
		advance_ticks(state.control, state.count, 1 + (clocks - first) / divisor());
	return state;
}

void xavix_timer_device::advance_ticks(u8 &control, u8 &count, u64 ticks) const
{
	u32 const terminal = terminal_ticks(count);
	if (ticks >= terminal)
	{
		if (m_generation != xavix_generation::ORIGINAL || BIT(control, 6))
			control |= 0x80;
		ticks -= terminal;
		count = m_mode < 2 ? m_reload : 1;
		ticks %= terminal_ticks(count);
	}
	count = m_mode < 2 ? count - ticks : count + ticks;
}

void xavix_timer_device::synchronize(u8 phase, bool notify_irq)
{
	u64 const now = current_clock() + phase;
	if (now <= m_last_clock)
		return;

	counter_state const state = current_counter(now);
	bool const expired = state.control != m_ctrl;
	u64 const elapsed_clocks = expired ? now - terminal_clock() : 0;
	m_ctrl = state.control;
	m_count = state.count;
	m_prescaler_count = state.prescaler_count;
	m_last_clock = now;
	if (expired && notify_irq)
		update_irq(elapsed_clocks);
}

void xavix_timer_device::update_irq(u64 elapsed_clocks)
{
	m_irq_cb((m_ctrl & 0xc0) == 0xc0, elapsed_clocks);
}

void xavix_timer_device::schedule_timer(u8 phase)
{
	// Masked and already-pending periods can be advanced arithmetically
	// on the next register access, without scheduling every counter tick.
	if ((m_ctrl & 0xc1) == 0x41)
	{
		if (m_generation == xavix_generation::ORIGINAL)
		{
			// Latch the timer request on the first CPU cycle at or after underflow.
			// A callback between cycles can otherwise advance COUNT before the
			// preceding CPU read, making the counter depend on the IRQ enable bit.
			u64 const clocks = terminal_clock() - (current_clock() + phase);
			m_timer->adjust(xavix_device::cpu_cycle_delay(clock(), clocks), phase);
		}
		else
		{
			m_timer->adjust(clocks_to_attotime(terminal_clock()) - machine().time());
		}
	}
	else
		m_timer->enable(false);
}

u8 xavix_timer_device::status_r()
{
	if (machine().side_effects_disabled())
		return current_counter(current_clock()).control;
	synchronize(access_phase(read_or_write::READ));
	LOGMASKED(LOG_TIMER, "%s: status_r %02x\n", machine().describe_context(), m_ctrl);
	return m_ctrl;
}

void xavix_timer_device::ctrl_w(u8 data)
{
	LOGMASKED(LOG_TIMER, "%s: ctrl_w %02x\n", machine().describe_context(), data);
	u8 const phase = access_phase(read_or_write::WRITE);
	// A SuperXaviX acknowledgement on the terminal edge wins over the new request.
	synchronize(phase, m_generation != xavix_generation::SUPER_XAVIX);

	bool const start = (m_generation != xavix_generation::ORIGINAL) && !BIT(m_ctrl, 0) && BIT(data, 0);
	// XaviX2000 CIS firmware restarts mode-0 measurements with Run alone.
	// TODO: Distinguish Run from preset/divider-write effects on hardware.
	bool const retrigger = (m_generation == xavix_generation::XAVIX_2000) && (m_mode == 0) && BIT(data, 0);
	bool const reload = m_mode == 1 ? BIT(data, 0) : (start || retrigger || BIT(data, 1));
	bool const reset_prescaler = m_mode == 1 ? BIT(data, 0) : (BIT(data, 1) || (start && m_mode >= 2));
	if (reload)
		m_count = m_mode < 2 ? m_reload : 1;
	if (reset_prescaler)
	{
		m_prescaler_count = (m_generation == xavix_generation::ORIGINAL) ? 0 : (divisor() - 1);
		// An odd number of CPU cycles between reloads reverses the observed
		// phase on original XaviX. Assume reloads align to even master clocks.
		if (m_generation == xavix_generation::ORIGINAL)
			m_last_clock += BIT(m_last_clock, 0);
	}

	bool const clear = BIT(data, 7) || (m_generation == xavix_generation::ORIGINAL && !BIT(data, 6));
	m_ctrl = (clear ? 0 : (m_ctrl & 0x80)) | (data & 0x41);
	update_irq();
	schedule_timer(phase);
}

u8 xavix_timer_device::reload_r()
{
	return m_reload;
}

void xavix_timer_device::reload_w(u8 data)
{
	LOGMASKED(LOG_TIMER, "%s: reload_w %02x\n", machine().describe_context(), data);
	u8 const phase = access_phase(read_or_write::WRITE);
	synchronize(phase);
	// A new preset takes effect at the next reload, preserving this interval.
	m_reload = data;
	schedule_timer(phase);
}

u8 xavix_timer_device::prescaler_r()
{
	return m_prescaler;
}

void xavix_timer_device::prescaler_w(u8 data)
{
	LOGMASKED(LOG_TIMER, "%s: prescaler_w %02x\n", machine().describe_context(), data);
	u8 const phase = access_phase(read_or_write::WRITE);
	synchronize(phase);
	u8 const divider = data & 0x0f;
	// Switching from a low tap to a high one is itself a rising edge.
	if (m_generation == xavix_generation::ORIGINAL && BIT(m_ctrl, 0)
			&& !BIT(prescaler_phase(), m_prescaler + 1) && BIT(prescaler_phase(), divider + 1))
	{
		advance_ticks(m_ctrl, m_count, 1);
		update_irq();
	}
	m_prescaler = divider;
	schedule_timer(phase);
}

u8 xavix_timer_device::count_r()
{
	if (machine().side_effects_disabled())
		return current_counter(current_clock()).count;
	synchronize(access_phase(read_or_write::READ));
	return m_count;
}

u8 xavix_timer_device::mode_r()
{
	return m_mode;
}

void xavix_timer_device::mode_w(u8 data)
{
	u8 const phase = access_phase(read_or_write::WRITE);
	synchronize(phase);
	m_mode = data & 0x03;
	schedule_timer(phase);
}

TIMER_CALLBACK_MEMBER(xavix_timer_device::timer_expired)
{
	// A wait state can move a CPU access back across the scheduled
	// boundary. Do not advance the counter past that access.
	u8 const phase = param ? std::min<u8>(param, m_access_phase_cb()) : 0;
	synchronize(phase);
	schedule_timer(phase);
}
