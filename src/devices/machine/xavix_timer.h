// license:BSD-3-Clause
// copyright-holders:David Haywood, MagikalUnicorn

#ifndef MAME_MACHINE_XAVIX_TIMER_H
#define MAME_MACHINE_XAVIX_TIMER_H

#pragma once

#include "xavix_generation.h"

#include <utility>

class xavix_timer_device : public device_t
{
public:
	xavix_timer_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock, xavix_generation generation = xavix_generation::SUPER_XAVIX);

	template <typename... T> void set_irq_callback(T &&... args) { m_irq_cb.set(std::forward<T>(args)...); }
	auto access_phase_callback() { return m_access_phase_cb.bind(); }
	void map(address_map &map) ATTR_COLD;

protected:
	// device_t implementation
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

private:
	struct counter_state
	{
		u8 control;
		u8 count;
		u32 prescaler_count;
	};

	u8 status_r();
	void ctrl_w(u8 data);
	u8 reload_r();
	void reload_w(u8 data);
	u8 prescaler_r();
	void prescaler_w(u8 data);
	u8 count_r();
	u8 mode_r();
	void mode_w(u8 data);
	u32 divisor() const;
	u32 prescaler_phase() const;
	u32 clocks_to_tick() const;
	u64 current_clock() const;
	u8 access_phase(read_or_write access);
	u64 terminal_clock() const;
	u32 terminal_ticks(u8 count) const;
	void advance_ticks(u8 &control, u8 &count, u64 ticks) const;
	counter_state current_counter(u64 now) const;
	void synchronize(u8 phase, bool notify_irq = true);
	void update_irq(u64 elapsed_clocks = 0);
	void schedule_timer(u8 phase);
	TIMER_CALLBACK_MEMBER(timer_expired);

	device_delegate<void (int, u64)> m_irq_cb;
	devcb_read8 m_access_phase_cb;
	xavix_generation const m_generation;
	emu_timer *m_timer;
	u8 m_ctrl;
	u8 m_reload;
	u8 m_prescaler;
	u8 m_count;
	u8 m_mode;
	u32 m_prescaler_count;
	u64 m_last_clock;
};

DECLARE_DEVICE_TYPE(XAVIX_TIMER, xavix_timer_device)

#endif // MAME_MACHINE_XAVIX_TIMER_H
