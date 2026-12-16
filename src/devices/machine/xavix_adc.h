// license:BSD-3-Clause
// copyright-holders:David Haywood, MagikalUnicorn

#ifndef MAME_MACHINE_XAVIX_ADC_H
#define MAME_MACHINE_XAVIX_ADC_H

#pragma once

#include "xavix_generation.h"

#include <array>

class xavix_adc_device : public device_t, public device_sound_interface
{
public:
	xavix_adc_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock, xavix_generation generation = xavix_generation::SUPER_XAVIX);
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

protected:
	// device_t implementation
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

	// device_sound_interface implementation
	virtual void sound_stream_update(sound_stream &stream) override;

private:
	static constexpr std::array<u8, 8> ORIGINAL_RATE_DIVIDERS = { 32, 64, 128, 1, 2, 4, 8, 16 };
	// One unit per master clock at the slowest rate. Faster rates advance
	// by multiples of this, preserving fractional periods across rate writes.
	static constexpr u32 ORIGINAL_PERIOD = 4 * 128;
	static constexpr u32 ORIGINAL_CONVERSION = 17 * ORIGINAL_PERIOD;
	static constexpr u32 ORIGINAL_HOLD = ORIGINAL_CONVERSION - ORIGINAL_PERIOD;
	static constexpr std::array<u16, 8> XAVIX2000_RELOAD_COUNTS = { 511, 1024, 2047, 22, 31, 63, 127, 255 };

	u8 data_r();
	u8 ctrl_r();
	void ctrl_w(u8 data);
	u8 rate_select_r();
	void rate_select_w(u8 data);
	u8 tablet_ctrl_r();
	void tablet_ctrl_w(u8 data);

	u8 sample_input();
	u32 original_increment() const;
	void schedule_original_completion();
	void advance_original(u64 clocks);
	u32 clocks_to_completion() const;
	void advance(u64 clocks);
	void start_conversion();
	void synchronize();
	void schedule_conversion();
	void update_irq();
	u8 status() const;
	TIMER_CALLBACK_MEMBER(conversion_tick);
	TIMER_CALLBACK_MEMBER(original_conversion_complete);

	devcb_write_line m_irq_cb;
	devcb_read8::array<8> m_input_cb;

	xavix_generation const m_generation;
	u32 const m_converter_clock_divider;
	u8 m_result;
	u8 m_converter_result;
	u8 m_converter_sample;
	u8 m_converter_state;
	u8 m_ctrl;
	u8 m_rate_select;
	u8 m_tablet_ctrl;
	u8 m_clock_phase;
	u16 m_countdown;
	bool m_request_pending;
	bool m_conversion_pulse;
	bool m_result_pending;
	bool m_capture_edge;
	u64 m_last_update_ticks;
	emu_timer *m_conversion_timer;
	emu_timer *m_original_completion_timer;
	sound_stream *m_audio_stream;
	std::array<u8, 8> m_audio_channel;
	std::array<u8, 8> m_audio_sample;
	u32 m_audio_input_count;
};

DECLARE_DEVICE_TYPE(XAVIX_ADC, xavix_adc_device)

#endif // MAME_MACHINE_XAVIX_ADC_H
