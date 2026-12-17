// license:BSD-3-Clause
// copyright-holders:David Haywood, MagikalUnicorn
/***************************************************************************

    XaviX analogue-to-digital converter. Implements input selection, clocked
    conversion sequencing, completion status and interrupts, accepting
    analogue input values or routed microphone audio.

    Converter sampling and the software-visible result use separate timing
    stages. Reset retains the converter's held sample and output while
    resetting the control registers and completion sequence.

    TODO:
    - Verify the assumed divide-by-four converter clock on original XaviX and XaviX2000.
    - Measure the gain of AN0 and AN1 with control bits 2 and 3 respectively.
    - Measure the exact hold edge and how much progress a repeated Start retains
      on original XaviX.
    - Determine when changing the rate from 2 to 1 ends conversion early
      with only the high bits of the result available on original XaviX.
    - Implement tablet-mode analogue routing.

***************************************************************************/

#include "emu.h"
#include "xavix_adc.h"

#include <algorithm>
#include <limits>

#define VERBOSE 0
#include "logmacro.h"

DEFINE_DEVICE_TYPE(XAVIX_ADC, xavix_adc_device, "xavix_adc", "XaviX ADC")

xavix_adc_device::xavix_adc_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock, xavix_generation generation)
	: device_t(mconfig, XAVIX_ADC, tag, owner, clock)
	, device_sound_interface(mconfig, *this)
	, m_irq_cb(*this)
	, m_input_cb(*this, 0xff)
	, m_generation(generation)
	, m_converter_clock_divider(generation == xavix_generation::SUPER_XAVIX ? 8 : 4)
	, m_converter_result(0)
	, m_converter_sample(0)
	, m_converter_state(0)
	, m_audio_channel{ 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff }
	, m_audio_input_count(0)
{
}

void xavix_adc_device::map(address_map &map)
{
	map(0x0, 0x0).r(FUNC(xavix_adc_device::data_r)).nopw();
	map(0x1, 0x1).rw(FUNC(xavix_adc_device::ctrl_r), FUNC(xavix_adc_device::ctrl_w));
	map(0x2, 0x2).rw(FUNC(xavix_adc_device::rate_select_r), FUNC(xavix_adc_device::rate_select_w));
	map(0x4, 0x4).rw(FUNC(xavix_adc_device::tablet_ctrl_r), FUNC(xavix_adc_device::tablet_ctrl_w));
}

void xavix_adc_device::device_start()
{
	assert(clock());

	m_conversion_timer = timer_alloc(FUNC(xavix_adc_device::conversion_tick), this);
	if (m_generation == xavix_generation::ORIGINAL)
	{
		m_original_completion_timer = timer_alloc(FUNC(xavix_adc_device::original_conversion_complete), this);
		save_item(NAME(m_original_phase));
	}
	if (m_audio_input_count)
		m_audio_stream = stream_alloc(m_audio_input_count, 0, SAMPLE_RATE_INPUT_ADAPTIVE);

	save_item(NAME(m_ctrl));
	save_item(NAME(m_result));
	save_item(NAME(m_converter_result));
	save_item(NAME(m_converter_sample));
	save_item(NAME(m_converter_state));
	save_item(NAME(m_rate_select));
	save_item(NAME(m_tablet_ctrl));
	save_item(NAME(m_clock_phase));
	save_item(NAME(m_countdown));
	save_item(NAME(m_request_pending));
	save_item(NAME(m_conversion_pulse));
	save_item(NAME(m_result_pending));
	save_item(NAME(m_capture_edge));
	save_item(NAME(m_last_update_ticks));
	save_item(NAME(m_audio_sample));
}

void xavix_adc_device::device_reset()
{
	m_ctrl = 0;
	m_result = 0;
	m_rate_select = 0;
	m_tablet_ctrl = 0;
	m_clock_phase = 0;
	m_countdown = 0;
	m_request_pending = false;
	m_conversion_pulse = false;
	// Reset holds the converter clock low, retaining its sample and output.
	// The register copies that output on the next clock. Cold output is zero.
	m_result_pending = true;
	m_capture_edge = false;
	m_last_update_ticks = current_clock();
	m_audio_sample.fill(0x80);
	update_irq();
	// An initial conversion supplies the result that epo_quiz polls at boot.
	start_conversion();
	schedule_conversion();
}

void xavix_adc_device::start_conversion()
{
	m_request_pending = true;
	if (m_generation == xavix_generation::ORIGINAL)
	{
		// A repeated Start before the hold edge takes a full conversion.
		// Afterwards it finishes sooner. Assume it restarts the divider
		// with the edges already accepted by the converter.
		// TODO: Verify the held value when restarting on another channel.
		m_original_phase = 0;
		if (!m_countdown)
			m_countdown = ORIGINAL_CONVERSION_EDGES;
		schedule_original_completion();
	}
}

u32 xavix_adc_device::original_half_period(u8 rate) const
{
	return m_converter_clock_divider * ORIGINAL_RATE_DIVIDERS[rate];
}

void xavix_adc_device::schedule_original_completion()
{
	// The selected divider bit rises after a half-period, then once per
	// period. Publish one master clock after the last edge, rounded up
	// to the CPU boundary where DATA, DONE and IRQ become visible.
	u32 const half = original_half_period(m_rate_select);
	u32 const phase = (m_original_phase + half) % (2 * half);
	u32 const clocks = m_countdown ? m_countdown * 2 * half - phase + 1 : 1;
	m_original_completion_timer->adjust(attotime::from_ticks((clocks + 2) / 3, clock() / 3));
}

void xavix_adc_device::advance_original(u64 clocks)
{
	m_capture_edge = false;
	if (m_result_pending)
	{
		m_result = m_converter_result;
		m_result_pending = false;
	}
	if (!m_countdown)
		return;

	u32 const half = original_half_period(m_rate_select);
	u32 const phase = (m_original_phase + half) % (2 * half);
	u64 const edges = (phase + clocks) / (2 * half);
	if (edges && m_request_pending)
	{
		m_request_pending = false;
		m_converter_sample = sample_input();
		m_capture_edge = phase + clocks == 2 * half;
	}
	m_original_phase += clocks;
	m_countdown -= std::min<u64>(m_countdown, edges);
}

u32 xavix_adc_device::clocks_to_completion() const
{
	// DONE is latched one master clock after the counter reaches one.
	return m_countdown == 1 ? 1 : (m_countdown - 1) * m_converter_clock_divider - m_clock_phase + 1;
}

void xavix_adc_device::advance(u64 clocks)
{
	u32 const phase_mask = m_converter_clock_divider - 1;
	u32 const half_period = m_converter_clock_divider / 2;

	// The request and converter finish within a few divider periods. Once
	// idle, the independent completion timer can advance in one operation.
	while (clocks && (m_request_pending || m_conversion_pulse || m_result_pending || m_converter_state))
	{
		m_capture_edge = false;
		if (m_result_pending)
		{
			m_result = m_converter_result;
			m_result_pending = false;
		}
		bool const converting = m_conversion_pulse;
		if (m_countdown == 1)
			m_ctrl |= 0x80;
		if (m_clock_phase == phase_mask)
		{
			if (converting)
			{
				// SuperXaviX drops the low counter bit with the slower clock.
				m_countdown = XAVIX2000_RELOAD_COUNTS[m_rate_select];
				if (m_generation == xavix_generation::SUPER_XAVIX)
					m_countdown >>= 1;
			}
			else if (m_countdown)
				m_countdown--;
		}
		if (m_clock_phase == half_period - 1)
		{
			if (converting)
				m_converter_state = 1;
			else if (m_converter_state)
			{
				// Track the selected input through the first two converter
				// periods, then hold it until the result becomes available.
				if (m_converter_state == 2)
				{
					m_converter_sample = sample_input();
					m_capture_edge = true;
				}
				if (m_converter_state == 10)
				{
					m_converter_result = m_converter_sample;
					m_result_pending = true;
				}
				m_converter_state = (m_converter_state + 1) & 15;
			}
		}
		if (m_clock_phase == half_period)
			m_conversion_pulse = m_request_pending;
		if (converting)
			m_request_pending = false;
		m_clock_phase = (m_clock_phase + 1) & phase_mask;
		clocks--;
	}
	if (clocks)
	{
		m_capture_edge = false;
		if (m_countdown && clocks >= clocks_to_completion())
			m_ctrl |= 0x80;
		u64 const ticks = (clocks + m_clock_phase) / m_converter_clock_divider;
		m_countdown = ticks < m_countdown ? m_countdown - ticks : 0;
		m_clock_phase = (m_clock_phase + clocks) & phase_mask;
	}
}

TIMER_CALLBACK_MEMBER(xavix_adc_device::original_conversion_complete)
{
	m_countdown = 0;
	m_converter_result = m_converter_sample;
	m_result = m_converter_result;
	m_ctrl |= 0x80;
	update_irq();
}

u64 xavix_adc_device::current_clock() const
{
	// Round original XaviX CPU accesses to the nearest master clock. Truncation
	// can lose a divider edge when a conversion straddles a whole second.
	if (m_generation == xavix_generation::ORIGINAL)
		return (attotime_to_clocks(machine().time() * 2) + 1) / 2;
	return attotime_to_clocks(machine().time());
}

void xavix_adc_device::synchronize()
{
	u64 const now = current_clock();
	// A CPU register access can precede a timer callback that already ran a
	// few clocks ahead. Keep the synchronized position monotonic.
	if (now > m_last_update_ticks)
	{
		if (m_generation == xavix_generation::ORIGINAL)
			advance_original(now - m_last_update_ticks);
		else
			advance(now - m_last_update_ticks);
		m_last_update_ticks = now;
	}
	update_irq();
}

void xavix_adc_device::schedule_conversion()
{
	u32 const phase_mask = m_converter_clock_divider - 1;
	u32 const half_period = m_converter_clock_divider / 2;

	u32 clocks = std::numeric_limits<u32>::max();
	if (m_request_pending || m_conversion_pulse)
		clocks = ((half_period - m_clock_phase) & phase_mask) + 1;
	if (m_converter_state || m_conversion_pulse)
		clocks = std::min<u32>(clocks, ((half_period - 1 - m_clock_phase) & phase_mask) + 1);
	if (m_generation == xavix_generation::ORIGINAL)
	{
		if (m_request_pending && !m_result_pending)
		{
			// Synchronise the hold on a CPU boundary so the timer cannot
			// run ahead of a write immediately preceding the first edge.
			u32 const remaining = original_half_period(m_rate_select) - m_original_phase;
			m_conversion_timer->adjust(attotime::from_ticks((remaining + 2) / 3, clock() / 3));
			return;
		}
	}
	else if (m_countdown && !BIT(m_ctrl, 7))
	{
		clocks = std::min(clocks, clocks_to_completion());
	}
	if (m_result_pending)
		clocks = 1;
	if (clocks != std::numeric_limits<u32>::max())
		m_conversion_timer->adjust(clocks_to_attotime(m_last_update_ticks + clocks) - machine().time());
	else
		m_conversion_timer->adjust(attotime::never);
}

TIMER_CALLBACK_MEMBER(xavix_adc_device::conversion_tick)
{
	synchronize();
	schedule_conversion();
}

u8 xavix_adc_device::data_r()
{
	if (!machine().side_effects_disabled())
		LOG("%s: data_r %02x\n", machine().describe_context(), m_result);
	return m_result;
}

u8 xavix_adc_device::status() const
{
	if (m_generation == xavix_generation::ORIGINAL)
		return (m_ctrl & 0x3f) | (m_original_completion_timer->enabled() ? 0x40 : 0x80);
	return m_ctrl | ((m_conversion_pulse || !BIT(m_ctrl, 7)) ? 0x40 : 0);
}

u8 xavix_adc_device::ctrl_r()
{
	if (!machine().side_effects_disabled())
		LOG("%s: ctrl_r %02x\n", machine().describe_context(), status());
	return status();
}

void xavix_adc_device::ctrl_w(u8 data)
{
	LOG("%s: ctrl_w %02x\n", machine().describe_context(), data);
	synchronize();
	// Bit 7 acknowledges the pending IRQ. Start alone leaves it pending.
	m_ctrl = (BIT(data, 7) ? 0 : (m_ctrl & 0x80)) | (data & 0x3f);
	if (BIT(data, 6))
		start_conversion();
	// A selection write on the final tracking edge participates in the sample.
	if (m_capture_edge)
		m_converter_sample = sample_input();
	update_irq();
	schedule_conversion();
}

void xavix_adc_device::sound_stream_update(sound_stream &stream)
{
	for (u32 input = 0; input < m_audio_input_count; ++input)
	{
		sound_stream::sample_t const sample = stream.get(input, stream.samples() - 1);
		m_audio_sample[input] = std::clamp<int>(int(sample * 128.0F) + 128, 0, 255);
	}
}

u8 xavix_adc_device::rate_select_r()
{
	return m_rate_select;
}

void xavix_adc_device::rate_select_w(u8 data)
{
	LOG("%s: rate_select_w %02x\n", machine().describe_context(), data);
	synchronize();
	data &= 0x07;
	if (m_rate_select != data)
	{
		u8 const previous = m_rate_select;
		m_rate_select = data;
		if (m_generation == xavix_generation::ORIGINAL && m_countdown)
		{
			// Changing taps preserves the divider. Count a rising edge
			// and end tracking if the new hold interval has elapsed.
			u32 const old_half = original_half_period(previous);
			u32 const half = original_half_period(data);
			if (m_request_pending && m_original_phase >= half)
			{
				m_request_pending = false;
				m_converter_sample = sample_input();
				m_capture_edge = true;
				--m_countdown;
			}
			else if (m_original_phase & half)
			{
				// Switching from rate 2 to 1 can advance conversion by one
				// period even with both taps high. Measurements fit a brief
				// low level if either intermediate selection (0 or 3) is low.
				bool const intermediate_low = (previous == 2) && (data == 1)
						&& (!(m_original_phase & original_half_period(0)) || !(m_original_phase & original_half_period(3)));
				if (!(m_original_phase & old_half) || intermediate_low)
					--m_countdown;
			}
			schedule_original_completion();
		}
	}
	schedule_conversion();
}

u8 xavix_adc_device::tablet_ctrl_r()
{
	return m_tablet_ctrl;
}

void xavix_adc_device::tablet_ctrl_w(u8 data)
{
	// TODO: Apply tablet-mode analogue routing.
	m_tablet_ctrl = data & 0x01;
}

u8 xavix_adc_device::sample_input()
{
	u8 const input = (m_ctrl & 0x03) | (BIT(m_ctrl, 4) << 2);
	for (u32 audio_input = 0; audio_input < m_audio_input_count; ++audio_input)
	{
		if (input == m_audio_channel[audio_input])
		{
			m_audio_stream->update();
			return m_audio_sample[audio_input];
		}
	}
	return m_input_cb[input]();
}

void xavix_adc_device::update_irq()
{
	m_irq_cb((m_ctrl & 0xa0) == 0xa0);
}
