// license:BSD-3-Clause
// copyright-holders:David Haywood, MagikalUnicorn

#ifndef MAME_MACHINE_XAVIX_ADC_H
#define MAME_MACHINE_XAVIX_ADC_H

#pragma once

#include "superxavix_deadline.h"
#include "xavix_generation.h"

#include <array>
#include <utility>

class xavix_adc_device : public device_t, public device_sound_interface
{
public:
	xavix_adc_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock, xavix_generation generation = xavix_generation::SUPER_XAVIX);

	template <typename... T> void set_wait_callback(T &&... args) { m_wait_cb.set(std::forward<T>(args)...); }
	template <typename... T> void set_update_callback(T &&... args) { m_update_cb.set(std::forward<T>(args)...); }

	void set_audio_channel(u8 channel) { set_audio_input(0, channel); }
	void set_audio_input(u32 input, u8 channel)
	{
		assert(input < m_audio_channel.size() && channel < m_audio_channel.size());
		m_audio_channel[input] = channel;
		if (m_audio_input_count <= input)
			m_audio_input_count = input + 1;
	}
	auto irq_callback() { return m_irq_cb.bind(); }

	template <u32 Channel> auto input_callback() { return m_input_cb[Channel].bind(); }

	void map(address_map &map) ATTR_COLD;
	void synchronize_result();

	// SuperXaviX peripheral scheduling
	superxavix_deadline next_update() const { return { m_next_conversion, m_update_order }; }
	void internal_update(u64 now);

protected:
	// device_t implementation
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

	// device_sound_interface implementation
	virtual void sound_stream_update(sound_stream &stream) override;

private:
	// Master clocks from Start to the first rising edge for each rate.
	static constexpr std::array<u16, 8> ORIGINAL_HALF_PERIODS = { 128, 256, 512, 4, 8, 16, 32, 64 };
	static constexpr u32 ORIGINAL_CONVERSION_EDGES = 9;
	static constexpr std::array<u16, 8> XAVIX2000_RELOAD_COUNTS = { 511, 1024, 2047, 22, 31, 63, 127, 255 };
	static constexpr u32 HOLD_STATE = 2;
	static constexpr u32 RESULT_STATE = 10;

	struct access_time
	{
		u64 begin;
		u64 end;
	};

	void begin_step();
	TIMER_CALLBACK_MEMBER(conversion_tick);
	u8 data_r();
	u8 status() const;
	u8 ctrl_r();
	void latch_control(u8 data);
	u8 rate_select_r();
	u8 tablet_ctrl_r();
	void tablet_ctrl_w(u8 data);
	u8 sample_input();
	void update_irq();

	// Original XaviX
	access_time original_access_clocks(read_or_write access);
	void original_ctrl_w(u8 data);
	void original_rate_select_w(u8 data);
	void start_original(bool busy);
	std::pair<u32, u32> original_period_and_phase() const;
	void change_original_rate(u8 previous);
	void schedule_original_completion();
	void check_original_completion(u64 now);
	void synchronize_original(u64 now);
	void schedule_original_timer();

	// XaviX2000 and SuperXaviX
	u64 access_clock() const;
	void ctrl_w(u8 data);
	void rate_select_w(u8 data);
	u32 clocks_to_phase(u32 phase) const;
	u32 clocks_to_completion() const;
	void advance(u64 clocks);
	void synchronize(u64 now, bool notify_irq = true);
	void schedule_conversion();

	device_delegate<bool (read_or_write)> m_wait_cb;
	devcb_write_line m_irq_cb;
	devcb_read8::array<8> m_input_cb;

	xavix_generation const m_generation;
	u32 const m_converter_clock_divider;
	u8 m_result;
	u8 m_converter_result;
	u8 m_converter_sample;
	u8 m_ctrl;
	u8 m_rate_select;
	u8 m_tablet_ctrl;
	u16 m_countdown;
	bool m_request_pending;
	bool m_result_pending;
	bool m_capture_edge;
	u64 m_last_update_ticks;
	emu_timer *m_conversion_timer;

	// Original XaviX
	u16 m_original_phase;
	u64 m_original_completion_clock;

	// XaviX2000 and SuperXaviX
	u8 m_converter_state;
	u8 m_clock_phase;
	bool m_conversion_pulse;

	// SuperXaviX peripheral scheduling
	device_delegate<u64 (u64)> m_update_cb;
	u64 m_update_order;
	u64 m_next_conversion;

	sound_stream *m_audio_stream;
	std::array<u8, 8> m_audio_channel;
	std::array<u8, 8> m_audio_sample;
	u32 m_audio_input_count;
};

DECLARE_DEVICE_TYPE(XAVIX_ADC, xavix_adc_device)

#endif // MAME_MACHINE_XAVIX_ADC_H
