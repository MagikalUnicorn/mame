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
    - Determine when changing the rate from 2 to 1 ends conversion early
      with only the high bits of the result available on original XaviX.
    - Implement tablet-mode analogue routing.

***************************************************************************/

#include "emu.h"
#include "xavix_adc.h"

#include "cpu/m6502/xavix_clock.h"

#include <algorithm>
#include <bit>
#include <limits>

#define VERBOSE 0
#include "logmacro.h"

DEFINE_DEVICE_TYPE(XAVIX_ADC, xavix_adc_device, "xavix_adc", "XaviX ADC")

xavix_adc_device::xavix_adc_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock, xavix_generation generation)
	: device_t(mconfig, XAVIX_ADC, tag, owner, clock)
	, device_sound_interface(mconfig, *this)
	, m_wait_cb(*this, 0)
	, m_access_phase_cb(*this, 0)
	, m_irq_cb(*this)
	, m_input_cb(*this, 0xff)
	, m_generation(generation)
	, m_converter_clock_divider(generation == xavix_generation::SUPER_XAVIX ? 8 : 4)
	, m_converter_result(0)
	, m_converter_sample(0)
	, m_conversion_timer(nullptr)
	, m_original_completion_clock(0)
	, m_converter_state(0)
	, m_update_cb(*this)
	, m_update_order(0)
	, m_next_conversion(~u64(0))
	, m_audio_channel{ 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff }
	, m_audio_input_count(0)
{
}

void xavix_adc_device::map(address_map &map)
{
	map(0x0, 0x0).r(FUNC(xavix_adc_device::data_r)).nopw();
	if (m_generation == xavix_generation::ORIGINAL)
	{
		map(0x1, 0x1).rw(FUNC(xavix_adc_device::ctrl_r), FUNC(xavix_adc_device::original_ctrl_w));
		map(0x2, 0x2).rw(FUNC(xavix_adc_device::rate_select_r), FUNC(xavix_adc_device::original_rate_select_w));
	}
	else
	{
		map(0x1, 0x1).rw(FUNC(xavix_adc_device::ctrl_r), FUNC(xavix_adc_device::ctrl_w));
		map(0x2, 0x2).rw(FUNC(xavix_adc_device::rate_select_r), FUNC(xavix_adc_device::rate_select_w));
	}
	map(0x4, 0x4).rw(FUNC(xavix_adc_device::tablet_ctrl_r), FUNC(xavix_adc_device::tablet_ctrl_w));
}

void xavix_adc_device::device_start()
{
	assert(clock());

	m_conversion_timer = timer_alloc(FUNC(xavix_adc_device::conversion_tick), this);
	if (m_generation == xavix_generation::SUPER_XAVIX)
	{
		m_update_cb.resolve_safe(0);
		save_item(NAME(m_update_order));
		save_item(NAME(m_next_conversion));
	}
	if (m_generation == xavix_generation::ORIGINAL)
	{
		save_item(NAME(m_original_completion_clock));
		save_item(NAME(m_original_phase));
	}
	else
	{
		save_item(NAME(m_converter_state));
		save_item(NAME(m_clock_phase));
		save_item(NAME(m_conversion_pulse));
	}
	if (m_audio_input_count)
		m_audio_stream = stream_alloc(m_audio_input_count, 0, SAMPLE_RATE_INPUT_ADAPTIVE);

	save_item(NAME(m_ctrl));
	save_item(NAME(m_result));
	save_item(NAME(m_converter_result));
	save_item(NAME(m_converter_sample));
	save_item(NAME(m_rate_select));
	save_item(NAME(m_tablet_ctrl));
	save_item(NAME(m_countdown));
	save_item(NAME(m_request_pending));
	save_item(NAME(m_result_pending));
	save_item(NAME(m_capture_edge));
	save_item(NAME(m_last_update_ticks));
	save_item(NAME(m_audio_sample));
}

void xavix_adc_device::device_reset()
{
	if (m_generation == xavix_generation::ORIGINAL)
	{
		m_original_completion_clock = 0;
	}
	else
	{
		// Reset retains the conversion stage reached before the clock stops.
		if (m_converter_state)
			synchronize(xavix_clock(*this).now());
		m_clock_phase = 0;
		m_conversion_pulse = false;
	}

	m_ctrl = 0;
	m_result = 0;
	m_rate_select = 0;
	m_tablet_ctrl = 0;
	m_countdown = 0;
	m_request_pending = false;
	// Reset holds the converter clock low, retaining its sample and output.
	// The register copies that output on the next clock. Cold output is zero.
	m_result_pending = true;
	m_capture_edge = false;
	m_last_update_ticks = xavix_clock(*this).now();
	m_audio_sample.fill(0x80);
	update_irq();

	// An initial conversion supplies the result that epo_quiz polls at boot.
	if (m_generation == xavix_generation::ORIGINAL)
	{
		start_original(false);
		schedule_original_timer();
	}
	else
	{
		m_request_pending = true;
		schedule_conversion();
	}
}

void xavix_adc_device::begin_step()
{
	m_capture_edge = false;
	if (m_result_pending)
	{
		m_result = m_converter_result;
		m_result_pending = false;
	}
}

// Original XaviX clocks the converter from the selected divider tap.

xavix_adc_device::access_time xavix_adc_device::original_access_clocks()
{
	u64 const now = xavix_clock(*this).now();
	// DMA can also access these registers, outside a CPU cycle.
	if (!machine().scheduler().currently_executing())
		return { now, now };

	u64 const begin = now + m_access_phase_cb();
	return { begin, begin + m_wait_cb() };
}

void xavix_adc_device::synchronize_result()
{
	if (m_original_completion_clock)
		check_original_completion(original_access_clocks().end);
}

void xavix_adc_device::original_ctrl_w(u8 data)
{
	LOG("%s: ctrl_w %02x\n", machine().describe_context(), data);
	// Start tests BUSY before the forced wait. The divider resets on the
	// later edge, even if the previous conversion was still busy.
	access_time const access = original_access_clocks();
	bool const busy = access.begin < m_original_completion_clock;
	synchronize_original(access.end);
	if (BIT(data, 6))
		start_original(busy);
	latch_control(data);
	update_irq();
	schedule_original_timer();
}

void xavix_adc_device::original_rate_select_w(u8 data)
{
	LOG("%s: rate_select_w %02x\n", machine().describe_context(), data);
	synchronize_original(original_access_clocks().end);
	u8 const previous = std::exchange(m_rate_select, data & 0x07);
	if (m_countdown && m_rate_select != previous)
		change_original_rate(previous);
	schedule_original_timer();
}

void xavix_adc_device::start_original(bool busy)
{
	// Start resets the divider. Once the input is held, another
	// Start preserves both the sample and the conversion progress.
	m_original_phase = 0;
	if (!busy)
	{
		m_request_pending = true;
		m_countdown = ORIGINAL_CONVERSION_EDGES;
	}
	if (m_countdown)
		schedule_original_completion();
}

u32 xavix_adc_device::original_half_period(u8 rate) const
{
	return m_converter_clock_divider * ORIGINAL_RATE_DIVIDERS[rate];
}

std::pair<u32, u32> xavix_adc_device::original_period_and_phase() const
{
	// Measure phase from the rising edge of the selected divider bit.
	u32 const half = original_half_period(m_rate_select);
	return { 2 * half, (m_original_phase + half) % (2 * half) };
}

void xavix_adc_device::change_original_rate(u8 previous)
{
	// Changing taps preserves the divider. Count a rising edge
	// and end tracking if the new hold interval has elapsed.
	u32 const old_half = original_half_period(previous);
	u32 const half = original_half_period(m_rate_select);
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
		bool const intermediate_low = (previous == 2) && (m_rate_select == 1)
				&& (!(m_original_phase & original_half_period(0)) || !(m_original_phase & original_half_period(3)));
		if (!(m_original_phase & old_half) || intermediate_low)
			--m_countdown;
	}
	else if ((previous == 0) && (m_rate_select == 3) && !m_request_pending)
	{
		// Switching from rate 0 to 3 also clocks the converter with
		// both taps low, unless the old tap just fell on this clock.
		if (!(m_original_phase & old_half) && !((m_original_phase - 1) & old_half))
			--m_countdown;
	}
	schedule_original_completion();
}

void xavix_adc_device::schedule_original_completion()
{
	// DATA, DONE and IRQ become visible one master clock after the final edge.
	auto const [period, phase] = original_period_and_phase();
	u32 const clocks = m_countdown ? m_countdown * period - phase + 1 : 1;
	m_original_completion_clock = m_last_update_ticks + clocks;
}

void xavix_adc_device::check_original_completion(u64 now)
{
	if (!m_original_completion_clock || now < m_original_completion_clock)
		return;

	m_original_completion_clock = 0;
	m_countdown = 0;
	m_converter_result = m_converter_sample;
	m_result = m_converter_result;
	m_ctrl |= 0x80;
	update_irq();
}

void xavix_adc_device::synchronize_original(u64 now)
{
	// A CPU register access can precede a timer callback that already ran a
	// few clocks ahead. Keep the synchronized position monotonic.
	if (now <= m_last_update_ticks)
		return;

	begin_step();
	if (m_countdown)
	{
		u64 const clocks = now - m_last_update_ticks;
		auto const [period, phase] = original_period_and_phase();
		u64 const edges = (phase + clocks) / period;
		if (edges && m_request_pending)
		{
			m_request_pending = false;
			m_converter_sample = sample_input();
			m_capture_edge = phase + clocks == period;
		}
		m_original_phase += clocks;
		m_countdown -= std::min<u64>(m_countdown, edges);
	}
	check_original_completion(now);
	m_last_update_ticks = now;
}

void xavix_adc_device::schedule_original_timer()
{
	// The scheduler advances in whole CPU cycles. Register accesses also
	// check the exact master clock within the current cycle.
	if (m_result_pending)
	{
		m_conversion_timer->adjust(clocks_to_attotime(m_last_update_ticks + 1) - machine().time());
		return;
	}

	u64 const when = m_request_pending
			? m_last_update_ticks + original_half_period(m_rate_select) - m_original_phase
			: m_original_completion_clock;
	if (when)
	{
		xavix_clock const master(*this);
		m_conversion_timer->adjust(master.cpu_cycle_delay(when - master.now()));
	}
	else
	{
		m_conversion_timer->adjust(attotime::never);
	}
}

// XaviX2000 and SuperXaviX latch requests separately from the conversion counter.

u64 xavix_adc_device::access_clock() const
{
	u64 const now = xavix_clock(*this).now();
	// On SuperXaviX the converter samples the previous request on the
	// write edge. A simultaneous Start waits for the next request latch.
	return (m_generation == xavix_generation::SUPER_XAVIX) ? (now + 1) : now;
}

void xavix_adc_device::ctrl_w(u8 data)
{
	LOG("%s: ctrl_w %02x\n", machine().describe_context(), data);
	// Publish only the final IRQ level if completion and acknowledgement coincide.
	synchronize(access_clock(), false);
	if (BIT(data, 6))
		m_request_pending = true;
	u8 const previous = m_ctrl;
	latch_control(data);
	if (BIT(previous | m_ctrl, 5))
		update_irq();
	schedule_conversion();
}

void xavix_adc_device::rate_select_w(u8 data)
{
	LOG("%s: rate_select_w %02x\n", machine().describe_context(), data);
	synchronize(access_clock());
	m_rate_select = data & 0x07;
	schedule_conversion();
}

u32 xavix_adc_device::clocks_to_phase(u32 phase) const
{
	// The request latch follows the converter edge by one master clock.
	return ((phase - m_clock_phase) & (m_converter_clock_divider - 1)) + 1;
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

	while (clocks)
	{
		// Split at the request latch. Between latches, advance both sides of
		// the divider together, including any interrupted conversion.
		u32 const latch = clocks_to_phase(half_period);
		u64 const step = (m_request_pending || m_conversion_pulse) ? std::min<u64>(clocks, latch) : clocks;
		u32 const phase = (m_clock_phase + step) & phase_mask;
		u64 const ticks = (m_clock_phase + step) >> std::countr_zero(m_converter_clock_divider);
		u64 const edges = ticks + (phase >= half_period) - (m_clock_phase >= half_period);

		begin_step();

		if (m_conversion_pulse)
		{
			if (m_countdown == 1)
				m_ctrl |= 0x80;
			if (ticks)
			{
				// SuperXaviX drops the low counter bit with the slower clock.
				m_countdown = XAVIX2000_RELOAD_COUNTS[m_rate_select];
				if (m_generation == xavix_generation::SUPER_XAVIX)
					m_countdown >>= 1;
			}
			if (edges)
				m_converter_state = 1;
		}
		else
		{
			if (m_countdown && step >= clocks_to_completion())
				m_ctrl |= 0x80;
			m_countdown = ticks < m_countdown ? m_countdown - ticks : 0;
			if (m_converter_state && edges)
			{
				// Hold the input after two periods and publish the result one
				// master clock after the tenth edge, even across a long step.
				u64 const next = m_converter_state + edges;
				if (m_converter_state <= HOLD_STATE && next > HOLD_STATE)
				{
					m_converter_sample = sample_input();
					m_capture_edge = next == HOLD_STATE + 1 && phase == half_period;
				}
				if (m_converter_state <= RESULT_STATE && next > RESULT_STATE)
				{
					m_converter_result = m_converter_sample;
					m_result_pending = next == RESULT_STATE + 1 && phase == half_period;
					if (!m_result_pending)
						m_result = m_converter_result;
				}
				m_converter_state = next < 16 ? next : 0;
			}
		}

		// An active pulse clears the request on its first clock. Only a
		// coincident latch can see a new request during the pulse.
		bool const converting = m_conversion_pulse;
		if (step == latch)
			m_conversion_pulse = m_request_pending && (!converting || step == 1);
		if (converting)
			m_request_pending = false;
		m_clock_phase = phase;
		clocks -= step;
	}
}

void xavix_adc_device::synchronize(u64 now, bool notify_irq)
{
	if (now > m_last_update_ticks)
	{
		advance(now - m_last_update_ticks);
		m_last_update_ticks = now;
	}
	// A masked conversion cannot change the IRQ line. Reasserting its
	// inactive level on every camera sample would synchronise the CPU.
	if (notify_irq && BIT(m_ctrl, 5))
		update_irq();
}

void xavix_adc_device::schedule_conversion()
{
	u32 const half_period = m_converter_clock_divider / 2;

	u32 clocks = std::numeric_limits<u32>::max();
	if (m_request_pending || m_conversion_pulse)
		clocks = clocks_to_phase(half_period);
	if (m_converter_state || m_conversion_pulse)
	{
		u32 const edge = clocks_to_phase(half_period - 1);
		if (m_conversion_pulse)
			clocks = std::min(clocks, edge);
		else if (m_converter_state <= RESULT_STATE)
		{
			// Only the hold and result edges are visible outside the converter.
			// Control and rate writes advance any intermediate states first.
			u32 const next = m_converter_state <= HOLD_STATE ? HOLD_STATE : RESULT_STATE;
			clocks = std::min(clocks, edge + (next - m_converter_state) * m_converter_clock_divider);
		}
	}
	if (m_countdown && !BIT(m_ctrl, 7))
	{
		clocks = std::min(clocks, clocks_to_completion());
	}
	if (m_result_pending)
		clocks = 1;
	m_update_order = 0;
	if (clocks == std::numeric_limits<u32>::max())
	{
		if (m_generation == xavix_generation::SUPER_XAVIX)
			m_conversion_timer->enable(false);
		else
			m_conversion_timer->adjust(attotime::never);
		return;
	}

	u64 const when = m_last_update_ticks + clocks;
	if (m_generation == xavix_generation::SUPER_XAVIX && !BIT(m_ctrl, 5) && !m_audio_input_count && !m_conversion_timer->enabled())
	{
		m_next_conversion = when;
		m_update_order = m_update_cb(when);
	}
	if (!m_update_order)
		m_conversion_timer->adjust(clocks_to_attotime(when) - machine().time());
}

TIMER_CALLBACK_MEMBER(xavix_adc_device::conversion_tick)
{
	internal_update(xavix_clock(*this).now());
}

void xavix_adc_device::internal_update(u64 now)
{
	if (m_generation == xavix_generation::ORIGINAL)
	{
		synchronize_original(now);
		schedule_original_timer();
	}
	else
	{
		m_update_order = 0;
		synchronize(now);
		schedule_conversion();
	}
}

u8 xavix_adc_device::data_r()
{
	if (!machine().side_effects_disabled())
	{
		synchronize_result();
		LOG("%s: data_r %02x\n", machine().describe_context(), m_result);
	}
	return m_result;
}

u8 xavix_adc_device::status() const
{
	if (m_generation == xavix_generation::ORIGINAL)
		return (m_ctrl & 0x3f) | (m_original_completion_clock ? 0x40 : 0x80);
	return m_ctrl | ((m_conversion_pulse || !BIT(m_ctrl, 7)) ? 0x40 : 0);
}

u8 xavix_adc_device::ctrl_r()
{
	if (!machine().side_effects_disabled())
	{
		synchronize_result();
		LOG("%s: ctrl_r %02x\n", machine().describe_context(), status());
	}
	return status();
}

void xavix_adc_device::latch_control(u8 data)
{
	// Bit 7 acknowledges the pending IRQ. Start alone leaves it pending.
	m_ctrl = (BIT(data, 7) ? 0 : (m_ctrl & 0x80)) | (data & 0x3f);
	// A selection write on the final tracking edge participates in the sample.
	if (m_capture_edge)
		m_converter_sample = sample_input();
}

u8 xavix_adc_device::rate_select_r()
{
	// Returning the rate latch is provisional. Original XaviX can return
	// the same byte as $7b83 and $7b84 at all eight rates.
	return m_rate_select;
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

void xavix_adc_device::sound_stream_update(sound_stream &stream)
{
	for (u32 input = 0; input < m_audio_input_count; ++input)
	{
		sound_stream::sample_t const sample = stream.get(input, stream.samples() - 1);
		m_audio_sample[input] = std::clamp<int>(int(sample * 128.0F) + 128, 0, 255);
	}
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
