// license:BSD-3-Clause
// copyright-holders:ramacat, David Haywood, MagikalUnicorn
/***************************************************************************

    XaviX 16-voice sound device. Each voice holds its live registers and command
    state; the device coordinates voice/control scanning, memory callbacks and
    tempo. Each wave update and output slot is followed by one control phase
    for a selected voice. After the full scan, that voice advances its command
    state and the next frame selects the next control voice, preserving
    parameter-load and voice-ending timing.

    The output stage holds shared sample/gain latches, output controls and four
    lanes of sample, gain and stereo volume. It integrates the clipped stereo
    level between latch changes within each slot and averages the frame into
    PCM. Stream samples and CPU register accesses both advance the sequencer
    to their respective master clock positions.

***************************************************************************/

#include "emu.h"
#include "xavix_sound.h"

#include "xavix_clock.h"
#include "xavix_ram.h"

#include <algorithm>
#include <functional>
#include <span>

#define LOG_CFG        (1U << 1)
#define LOG_TEMPO      (1U << 2)
#define LOG_VOICE      (1U << 3)
#define LOG_WAVE       (1U << 4)
#define LOG_CLIP       (1U << 5)

#define VERBOSE (0)
#include "logmacro.h"

DEFINE_DEVICE_TYPE(XAVIX_SOUND, xavix_sound_device, "xavix_sound", "XaviX Sound")

xavix_sound_device::xavix_sound_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock, xavix_generation generation)
	: device_t(mconfig, XAVIX_SOUND, tag, owner, clock)
	, device_sound_interface(mconfig, *this)
	, device_memory_interface(mconfig, *this)
	, m_generation(generation)
	, m_bus_timer(nullptr)
	, m_update_cb(*this)
	, m_clock_cb(*this)
	, m_update_order(0)
	, m_next_request(~u64(0))
	, m_request_clock(SCAN_END_CLOCK)
	, m_work_page(0x02)
	, m_descriptor_config("descriptors", ENDIANNESS_LITTLE, 8, 14)
	, m_host_space(*this, finder_base::DUMMY_TAG, -1, 8)
	, m_bus_request_cb(*this)
	, m_sample_read_cb(*this, 0x80)
	, m_irq_cb(*this)
{
}

void xavix_sound_device::map(address_map &map)
{
	map(0x000, 0x17f).rw(FUNC(xavix_sound_device::voice_register_r), FUNC(xavix_sound_device::voice_register_w));
	map(0x1f0, 0x1f3).rw(FUNC(xavix_sound_device::voice_command_r), FUNC(xavix_sound_device::voice_command_w));
	map(0x1f4, 0x1f5).r(FUNC(xavix_sound_device::voice_status_r));
	map(0x1f6, 0x1f6).rw(FUNC(xavix_sound_device::master_volume_r), FUNC(xavix_sound_device::master_volume_w));
	map(0x1f7, 0x1f7).rw(FUNC(xavix_sound_device::work_page_r), FUNC(xavix_sound_device::work_page_w));
	map(0x1f8, 0x1f8).rw(FUNC(xavix_sound_device::rate_divider_r), FUNC(xavix_sound_device::rate_divider_w));
	map(0x1f9, 0x1f9).rw(FUNC(xavix_sound_device::mixer_control_r), FUNC(xavix_sound_device::mixer_control_w));
	map(0x1fa, 0x1fd).rw(FUNC(xavix_sound_device::tempo_rate_r), FUNC(xavix_sound_device::tempo_rate_w));
	map(0x1fe, 0x1fe).rw(FUNC(xavix_sound_device::irq_status_r), FUNC(xavix_sound_device::irq_status_w));
	map(0x1ff, 0x1ff).rw(FUNC(xavix_sound_device::dac_control_r), FUNC(xavix_sound_device::dac_control_w));
}

device_memory_interface::space_config_vector xavix_sound_device::memory_space_config() const
{
	return { { AS_PROGRAM, &m_descriptor_config } };
}

void xavix_sound_device::init_voice_ram()
{
	// On original XaviX, the bias alternates every 64 bytes (two registers).
	// Five of the six blocks measured near 60% or 40% set. The first block
	// measured higher. Use the repeating pattern throughout, including the
	// tempo counters that some cartridges enable before initialising them.
	xavix_ram_initializer const ram(machine());
	for (u32 reg = 0; reg < REGISTER_COUNT; ++reg)
	{
		u8 const percent = BIT(reg, 1) ? 40 : 60;
		for (u32 voice = 0; voice < VOICE_COUNT; ++voice)
			voice_register(voice, reg) = ram.byte(percent);
		for (u32 voice = 0; voice < VOICE_COUNT; ++voice)
			voice_register(voice, reg) |= u16(ram.byte(percent)) << 8;
	}
}

void xavix_sound_device::device_start()
{
	init_voice_ram();
	space(AS_PROGRAM).cache(m_descriptors);
	if (uses_bus_grants())
	{
		m_bus_request_cb.resolve();
		if (m_bus_request_cb.isnull())
			throw emu_fatalerror("%s: Missing SuperXaviX sound bus request callback", tag());

		m_bus_timer = timer_alloc(FUNC(xavix_sound_device::request_tick), this);
		m_update_cb.resolve_safe(0);
		m_clock_cb.resolve();
		save_item(NAME(m_update_order));
		save_item(NAME(m_next_request));
		save_item(NAME(m_request_clock));
		save_item(NAME(m_previous_output));
		save_item(NAME(m_output_clock));
		save_item(NAME(m_wave_address));
		save_item(NAME(m_envelope_address));
		save_item(NAME(m_wave_pending));
		save_item(NAME(m_envelope_request));
		save_item(NAME(m_envelope_data));
		save_item(NAME(m_wave_latch));
		save_item(NAME(m_wave_target));
		save_item(NAME(m_frame_clocks));
		save_item(NAME(m_envelope.carry));
		save_item(NAME(m_envelope.mode));
		save_item(NAME(m_frame_total.left));
		save_item(NAME(m_frame_total.right));
	}

	save_item(NAME(m_envelope_latch));
	save_item(NAME(m_slot_divider));
	save_item(NAME(m_control_step));
	save_item(NAME(m_control_value));
	save_item(NAME(m_control_mode));
	save_item(NAME(m_control_borrow));
	save_item(NAME(m_tempo_enable_clock));
	save_item(NAME(m_previous_tempo_enable));
	save_item(NAME(m_last_tempo_irq_clock));
	save_item(NAME(m_last_tempo_irq));
	save_item(NAME(m_tempo_irq_was_set));

	// At reset each voice slot spans 16 master clocks. One complete scan
	// produces one stream sample (about 167.8 kHz with the NTSC clock).
	m_stream = stream_alloc(0, OUTPUT_CHANNEL_COUNT, clock() / (VOICE_COUNT * STREAM_TICKS_PER_SAMPLE));
	for (u32 index = 0; index < std::size(m_tempo_timer); index++)
		m_tempo_timer[index] = timer_alloc(FUNC(xavix_sound_device::tempo_timer_tick), this);

	save_item(STRUCT_MEMBER(m_voice, wave_control));
	save_item(STRUCT_MEMBER(m_voice, wave_position));
	save_item(STRUCT_MEMBER(m_voice, wave_loop));
	save_item(STRUCT_MEMBER(m_voice, wave_data));
	save_item(STRUCT_MEMBER(m_voice, envelope_control));
	save_item(STRUCT_MEMBER(m_voice, envelope_address));
	save_item(STRUCT_MEMBER(m_voice, envelope_state));
	save_item(STRUCT_MEMBER(m_voice, volume));
	save_item(STRUCT_MEMBER(m_voice, volume_latch));
	save_item(STRUCT_MEMBER(m_voice, pitch_counter));
	save_item(STRUCT_MEMBER(m_voice, tempo_counter));
	save_item(STRUCT_MEMBER(m_voice, command));
	save_item(STRUCT_MEMBER(m_voice, output_ready));
	save_item(STRUCT_MEMBER(m_voice, active));
	save_item(STRUCT_MEMBER(m_voice, parameters_pending));
	save_item(NAME(m_voice_read_latch));
	save_item(NAME(m_tempo_rate));
	save_item(NAME(m_irq_status));
	save_item(NAME(m_work_page));
	save_item(NAME(m_rate_divider));
	save_item(NAME(m_control_slot));
	save_item(NAME(m_frame_phase));
	save_item(NAME(m_next_phase));
	save_item(NAME(m_output));
	save_item(NAME(m_output_stage.sample_latch));
	save_item(NAME(m_output_stage.gain_latch));
	save_item(STRUCT_MEMBER(m_output_stage.lane, sample));
	save_item(STRUCT_MEMBER(m_output_stage.lane, gain));
	save_item(STRUCT_MEMBER(m_output_stage.lane, volume));
	save_item(NAME(m_output_stage.mono_swap));
	save_item(NAME(m_output_stage.master_volume));
	save_item(NAME(m_output_stage.mixer_control));
	save_item(NAME(m_output_stage.dac_control));
	update_descriptor_tap();
}

void xavix_sound_device::device_reset()
{
	// Soft reset retains the voice register words and output lane holds.
	for (voice_state &voice : m_voice)
	{
		voice.command = COMMAND_STOPPED;
		voice.output_ready = false;
		voice.active = false;
		voice.parameters_pending = false;
	}

	if (uses_bus_grants())
	{
		m_update_order = 0;
		m_next_request = ~u64(0);
		m_bus_timer->enable(false);
	}
	m_wave_address = 0;
	m_envelope_address = 0;
	m_wave_pending = false;
	m_envelope_request = NO_REQUEST;
	m_envelope_data = 0;
	m_wave_latch = 0;
	m_wave_target = VOICE_COUNT;
	m_envelope_latch = 0;
	m_envelope = {};
	m_frame_total = {};

	m_voice_read_latch = 0;
	std::ranges::fill(m_tempo_rate, 0);
	m_irq_status = 0;
	m_work_page = 0x02; // rad_bb relies on this default without initializing the register
	m_rate_divider = 0x0f;
	m_slot_divider = m_rate_divider;
	m_control_step = 0;
	m_control_value = 0;
	m_control_mode = ENVELOPE_DIRECT;
	m_control_borrow = false;
	m_tempo_enable_clock = 0;
	m_previous_tempo_enable = 0;
	m_last_tempo_irq_clock = 0;
	m_last_tempo_irq = 0;
	m_tempo_irq_was_set = false;
	m_frame_clocks = 0;
	m_control_slot = 0;
	m_frame_phase = 0;
	m_next_phase = current_clock() + m_rate_divider + 1;
	m_next_descriptor_read = 0;
	std::ranges::fill(m_output, 0);
	std::ranges::fill(m_previous_output, 0);
	m_output_clock = 0;
	m_output_stage.reset_controls();
	update_descriptor_tap();

	for (emu_timer *timer : m_tempo_timer)
		timer->adjust(attotime::never);
	update_irq();

	LOGMASKED(LOG_CFG, "[cfg] reset divider=%02x amp=%u gain=%d\n",
		m_rate_divider, BIT(m_output_stage.mixer_control, 0, 3), m_output_stage.amplifier_gain());
}

void xavix_sound_device::device_post_load()
{
	m_next_descriptor_read = 0;
	m_output_stage.update_latch_clocks();
	update_descriptor_tap();
}

//-------------------------------------------------
//  Register Interface
//-------------------------------------------------

u64 xavix_sound_device::current_clock() const
{
	if (uses_bus_grants())
		return m_clock_cb(*this);

	// Truncation can move a CPU acknowledgement one clock before the tempo borrow.
	return xavix_clock(*this).now();
}

void xavix_sound_device::synchronize()
{
	m_next_descriptor_read = 0;
	m_stream->update();
	advance_to(current_clock());
}

// Direct waves read one descriptor byte per voice scan. The two
// envelope reads occur only on the scan controlling that voice.
// Muting the mixer leaves these work RAM accesses running.
bool xavix_sound_device::descriptor_read(u64 now)
{
	if (now < m_next_descriptor_read)
		return false;

	u32 const period = m_rate_divider + 1;
	u32 const frame = period * VOICE_COUNT;
	constexpr u32 control_phases = VOICE_COUNT * VOICE_COUNT;
	auto const &order = voice_order();
	u64 next = ~u64(0);
	auto const reserve = [this, now, period, &next] (u32 phases, u32 count, u32 interval)
	{
		// A divider write takes effect on the next reload.
		if (!phases && m_slot_divider >= count && m_next_phase >= now + count)
		{
			next = std::min(next, m_next_phase - count);
			return;
		}
		if (m_rate_divider < count)
			return;

		u64 edge = m_next_phase + (phases ? phases * period : interval);
		if (edge < now + count)
			edge += ((now + count - edge - 1) / interval + 1) * interval;
		next = std::min(next, edge - count);
	};

	for (u32 i = 0; i < VOICE_COUNT; ++i)
	{
		voice_state const &voice = m_voice[order[i]];
		if (!voice.active)
			continue;

		if (voice.output_ready && wave_mode(voice.wave_control & 3) == WAVE_DIRECT)
			reserve((i + VOICE_COUNT - m_frame_phase) % VOICE_COUNT, WAVE_CLOCK, frame);
		if (envelope_mode(BIT(voice.envelope_control, 4, 2)) == ENVELOPE_DIRECT)
		{
			u32 const phase = (i + VOICE_COUNT - m_control_slot) * VOICE_COUNT - m_frame_phase;
			reserve((phase + UPDATE_LEFT_ENVELOPE_PHASE) % control_phases, ENVELOPE_CLOCK, frame * VOICE_COUNT);
			reserve((phase + UPDATE_RIGHT_ENVELOPE_PHASE) % control_phases, ENVELOPE_CLOCK, frame * VOICE_COUNT);
		}
	}
	m_next_descriptor_read = next;
	return next == now;
}

void xavix_sound_device::update_descriptor_tap()
{
	m_descriptor_write_tap.remove();
	offs_t const base = offs_t(m_work_page) << 8;
	m_descriptor_write_tap = m_host_space->install_write_tap(base, base | 0xff, "sound_descriptors",
		[this] (offs_t offset, u8 &data, u8 mem_mask) { synchronize(); });
}

u16 &xavix_sound_device::voice_register(u32 voice, u32 index)
{
	voice_state &state = m_voice[voice];
	switch (index)
	{
	case WAVE_CONTROL: return state.wave_control;
	case WAVE_POSITION: return state.wave_position;
	case WAVE_LOOP: return state.wave_loop;
	case WAVE_DATA: return state.wave_data;
	case ENVELOPE_CONTROL: return state.envelope_control;
	case ENVELOPE_ADDRESS_LEFT: return state.envelope_address[OUTPUT_LEFT];
	case ENVELOPE_ADDRESS_RIGHT: return state.envelope_address[OUTPUT_RIGHT];
	case ENVELOPE_STATE: return state.envelope_state;
	case VOLUME: return state.volume;
	case VOLUME_LATCH: return state.volume_latch;
	case PITCH_COUNTER: return state.pitch_counter;
	case TEMPO_COUNTER: return state.tempo_counter;
	default: throw emu_fatalerror("%s: invalid voice register %u", tag(), index);
	}
}

u8 xavix_sound_device::voice_register_r(offs_t offset)
{
	if (!machine().side_effects_disabled())
		synchronize();
	const u32 index = offset >> 5;
	const u32 voice = offset & (VOICE_COUNT - 1);
	if (index >= REGISTER_COUNT)
		return 0;

	const u8 data = voice_register(voice, index) >> (BIT(offset, 4) ? 8 : 0);
	// All voice registers share a one-access read pipeline.
	return machine().side_effects_disabled() ? data : std::exchange(m_voice_read_latch, data);
}

void xavix_sound_device::voice_register_w(offs_t offset, u8 data)
{
	synchronize();
	const u32 index = offset >> 5;
	const u32 voice = offset & (VOICE_COUNT - 1);
	if (index >= REGISTER_COUNT)
		return;

	u16 &value = voice_register(voice, index);
	const u32 shift = BIT(offset, 4) * 8;
	// The shared read latch captures the byte before the write completes.
	m_voice_read_latch = value >> shift;
	value = (value & ~(0xff << shift)) | (u16(data) << shift);

	if (index == TEMPO_COUNTER && voice < std::size(m_tempo_timer))
		reschedule_tempo_timers(1U << voice);
	else if (uses_bus_grants() && (index == WAVE_CONTROL || index == PITCH_COUNTER) && m_voice[voice].needs_wave_read())
		check_wave_read(voice);
}

u8 xavix_sound_device::voice_command_r(offs_t offset)
{
	if (!machine().side_effects_disabled())
		synchronize();
	const u32 first = BIT(offset, 0) ? 8 : 0;
	u8 result = 0;
	for (u32 bit = 0; bit < 8; bit++)
	{
		const command_state command = command_state(m_voice[first + bit].command);
		const bool asserted = offset < 2
			? command != COMMAND_STOPPED
			: command == COMMAND_UPDATE_PENDING;
		result |= asserted ? u8(1U << bit) : 0;
	}
	return result;
}

void xavix_sound_device::voice_command_w(offs_t offset, u8 data)
{
	synchronize();
	const u32 first = BIT(offset, 0) ? 8 : 0;

	for (u32 bit = 0; bit < 8; bit++)
	{
		voice_state &voice = m_voice[first + bit];
		if (offset < 2)
		{
			if (!BIT(data, bit))
				voice.command = COMMAND_STOPPED;
			else if (voice.command == COMMAND_STOPPED)
				voice.command = COMMAND_START_PENDING;
		}
		else if (BIT(data, bit) && voice.command == COMMAND_RUNNING)
		{
			voice.command = COMMAND_UPDATE_PENDING;
		}
	}

	if (uses_bus_grants())
		schedule_request(current_clock());
	LOGMASKED(LOG_VOICE, "%s: [voice] command offset=%02x data=%02x\n", machine().describe_context(), offset, data);
}

u8 xavix_sound_device::voice_status_r(offs_t offset)
{
	if (!machine().side_effects_disabled())
		synchronize();
	const u32 first = BIT(offset, 0) ? 8 : 0;
	u8 result = 0;
	for (u32 bit = 0; bit < 8; bit++)
	{
		const voice_state &voice = m_voice[first + bit];
		result |= (voice.active || voice.parameters_pending) ? u8(1U << bit) : 0;
	}
	return result;
}

u8 xavix_sound_device::work_page_r()
{
	return m_work_page;
}

void xavix_sound_device::work_page_w(u8 data)
{
	synchronize();
	data &= 0x3f;
	if (m_work_page != data)
	{
		m_work_page = data;
		update_descriptor_tap();
	}
}

u8 xavix_sound_device::tempo_rate_r(offs_t offset)
{
	return m_tempo_rate[offset];
}

void xavix_sound_device::tempo_rate_w(offs_t offset, u8 data)
{
	synchronize();
	m_tempo_rate[offset] = data;
	reschedule_tempo_timers(1U << offset);
	LOGMASKED(LOG_TEMPO, "%s: [tempo] rate %02x=%02x\n", machine().describe_context(), offset, data);
}

u8 xavix_sound_device::irq_status_r()
{
	// UK e-kara carts check the upper nibble for sound-timer IRQ source.
	if (!machine().side_effects_disabled())
		synchronize();
	// A stream update can already have processed the next borrow while
	// the CPU is finishing an earlier bus access.
	if (current_clock() < m_last_tempo_irq_clock && !m_tempo_irq_was_set)
		return m_irq_status & ~m_last_tempo_irq;
	return m_irq_status;
}

void xavix_sound_device::irq_status_w(u8 data)
{
	// Bring the timer state current before changing pending/enables; retain counter phase.
	synchronize();
	u64 const now = current_clock();
	u8 const old_enable = m_irq_status & 0x0f;
	u8 const new_enable = data & 0x0f;
	if (old_enable != new_enable)
	{
		m_previous_tempo_enable = old_enable;
		m_tempo_enable_clock = now;
	}
	m_irq_status = (m_irq_status & 0xf0) | new_enable;
	reschedule_tempo_timers();

	// An acknowledgement clears a borrow on the clock it
	// becomes visible. Preserve any later borrow processed by the stream.
	u8 clear_mask = data & 0xf0;
	if ((clear_mask & m_last_tempo_irq) && (now < m_last_tempo_irq_clock))
	{
		m_tempo_irq_was_set = false;
		clear_mask &= ~m_last_tempo_irq;
	}
	m_irq_status &= ~clear_mask;
	LOGMASKED(LOG_TEMPO, "%s: [irq] status_w %02x old_en=%02x new_en=%02x clear=%02x pending=%02x\n",
		machine().describe_context(), data, old_enable, new_enable, clear_mask >> 4, m_irq_status >> 4);
	update_irq();
}

void xavix_sound_device::update_irq()
{
	const u8 enable = m_irq_status & 0x0f;
	const u8 pending = m_irq_status >> 4;
	m_irq_cb((enable & pending) != 0);
	LOGMASKED(LOG_TEMPO, "[irq] line %s enable=%02x pending=%02x\n",
		(enable & pending) ? "assert" : "clear", enable, pending);
}

u8 xavix_sound_device::rate_divider_r()
{
	return m_rate_divider;
}

void xavix_sound_device::rate_divider_w(u8 data)
{
	synchronize();
	m_rate_divider = data;
	if (uses_bus_grants())
		schedule_request(current_clock());
	reschedule_tempo_timers();
	LOGMASKED(LOG_TEMPO, "%s: [rate] divider=%02x\n", machine().describe_context(), data);
}

u8 xavix_sound_device::master_volume_r()
{
	if (!machine().side_effects_disabled())
		synchronize();
	return m_output_stage.master_volume;
}

void xavix_sound_device::master_volume_w(u8 data)
{
	synchronize();
	m_output_stage.master_volume = data;
}

u8 xavix_sound_device::mixer_control_r()
{
	if (!machine().side_effects_disabled())
		synchronize();
	return m_output_stage.mixer_control;
}

void xavix_sound_device::mixer_control_w(u8 data)
{
	synchronize();
	m_output_stage.mixer_control = data & 0xb7;
}

u8 xavix_sound_device::dac_control_r()
{
	if (!machine().side_effects_disabled())
		synchronize();
	return m_output_stage.dac_control;
}

void xavix_sound_device::dac_control_w(u8 data)
{
	synchronize();
	m_output_stage.dac_control = data;
	m_output_stage.update_latch_clocks();
	if (uses_bus_grants())
		schedule_request(current_clock());
	reschedule_tempo_timers();
}

//-------------------------------------------------
//  SuperXaviX sound bus
//-------------------------------------------------

void xavix_sound_device::advance_bus(u64 now)
{
	// A late grant can cross the frame edge before the next timer tick.
	// Flush the old output before the final slot replaces it.
	if (now >= m_next_phase + (VOICE_COUNT - 1 - m_frame_phase) * (m_rate_divider + 1))
		m_stream->update();
	advance_to(now);
}

bool xavix_sound_device::voice_state::needs_parameter_read(u32 phase) const
{
	if (!parameters_pending)
		return false;

	// Each phase fetches one descriptor byte. Only the bank fields
	// occupy a single byte. An update reloads just three words.
	if (!output_ready)
		return phase != DESCRIPTOR_SAMPLE_BANK + 1 && phase != DESCRIPTOR_ENVELOPE_BANK + 1;
	u32 const field = phase & ~1U;
	return field == DESCRIPTOR_WAVE_CONTROL || field == DESCRIPTOR_WAVE_LOOP || field == DESCRIPTOR_ENVELOPE_CONTROL;
}

bool xavix_sound_device::voice_state::needs_wave_read() const
{
	if (!output_ready || !active)
		return false;

	// A pending control reload can change mode and pitch before this
	// voice's turn. Otherwise only direct waves and pitch borrows fetch.
	wave_mode const mode = wave_mode(wave_control & 3);
	return parameters_pending || mode == WAVE_DIRECT
			|| (mode != WAVE_NOISE && (pitch_counter & 0xfffc) < (wave_control & 0xfffc));
}

void xavix_sound_device::check_wave_read(u32 voice)
{
	// A register write can introduce a read in a previously skipped slot.
	// Leave any earlier wakeup alone. It will recheck following slots.
	auto const &order = voice_order();
	auto const first = std::begin(order) + m_frame_phase;
	auto const target = std::find(first, std::end(order), voice);
	if (target == std::end(order) || (target == first ? m_slot_divider : m_rate_divider) < WAVE_CLOCK)
		return;

	u64 const when = m_next_phase + (target - first) * (m_rate_divider + 1) - WAVE_CLOCK;
	if (clocks_to_attotime(when) > machine().time() && when < m_next_request)
		arm_request(when, WAVE_CLOCK);
}

void xavix_sound_device::arm_request(u64 when, request_clock count)
{
	m_next_request = when;
	m_request_clock = count;
	m_update_order = m_bus_timer->enabled() ? 0 : m_update_cb(when);
	if (!m_update_order)
		m_bus_timer->adjust(clocks_to_attotime(when) - machine().time());
}

// Wake for bus requests even when the host isn't producing audio.
void xavix_sound_device::schedule_request(u64 now)
{
	auto const &order = voice_order();
	auto const &control = m_voice[order[m_control_slot]];
	u64 edge = m_next_phase;
	for (u32 phase = m_frame_phase; phase < VOICE_COUNT; ++phase, edge += m_rate_divider + 1)
	{
		auto const &wave = m_voice[order[phase]];
		// A divider write only changes the next reload.
		u64 const remaining = phase == m_frame_phase ? edge - std::min(edge, now) : m_rate_divider + 1;
		request_clock count;
		if (remaining > PARAMETER_CLOCK && control.needs_parameter_read(phase))
			count = PARAMETER_CLOCK;
		else if (remaining > WAVE_CLOCK && wave.needs_wave_read())
			count = WAVE_CLOCK;
		else if (remaining > ENVELOPE_CLOCK && control.active && phase >= UPDATE_LEFT_ENVELOPE_PHASE)
		{
			// The mode and borrow are fixed for this scan after phase 7.
			bool const latched = m_frame_phase > BEGIN_ENVELOPE_PHASE;
			if (phase == UPDATE_LEFT_ENVELOPE_PHASE || phase == UPDATE_RIGHT_ENVELOPE_PHASE)
			{
				if (latched && !m_envelope.needs_read())
					continue;
			}
			else if ((phase != WRITE_LEFT_ENVELOPE_ADDRESS_PHASE && phase != FINISH_ENVELOPE_PHASE)
					|| (latched && m_envelope.mode != ENVELOPE_LOOPING))
				continue;
			count = ENVELOPE_CLOCK;
		}
		else
			continue;

		arm_request(edge - count, count);
		return;
	}

	// A command can activate another voice at the end of this scan.
	if (std::ranges::any_of(m_voice, [] (voice_state const &v) { return v.command == COMMAND_START_PENDING || v.active || v.parameters_pending; }))
		arm_request(edge - (m_rate_divider + 1), SCAN_END_CLOCK);
	else
	{
		m_update_order = 0;
		m_next_request = ~u64(0);
		m_bus_timer->enable(false);
	}
}

TIMER_CALLBACK_MEMBER(xavix_sound_device::request_tick)
{
	internal_update(current_clock());
}

void xavix_sound_device::internal_update(u64 now)
{
	m_update_order = 0;
	m_next_request = ~u64(0);
	u8 const count = m_request_clock;
	advance_bus(now);
	u32 const index = voice_order()[count == WAVE_CLOCK ? m_frame_phase : m_control_slot];
	voice_state const &voice = m_voice[index];
	if (count == PARAMETER_CLOCK && voice.parameters_pending && (!voice.output_ready || voice.active))
	{
		request_access(BIT(m_frame_phase, 0) ? ENVELOPE_READ_HIGH : ENVELOPE_READ_LOW, descriptor_address(index, m_frame_phase));
	}
	else if (count == WAVE_CLOCK && voice.active && voice.output_ready)
	{
		wave_mode const mode = wave_mode(voice.wave_control & 3);
		if (mode == WAVE_DIRECT)
		{
			request_access(WAVE_READ, descriptor_address(index, DESCRIPTOR_WAVE_POSITION));
		}
		else if ((mode == WAVE_LOOPING_SAMPLE || mode == WAVE_ONE_SHOT_SAMPLE)
				&& (voice.pitch_counter & 0xfffc) < (voice.wave_control & 0xfffc))
		{
			bool const end = (voice.wave_data >> 8) == SAMPLE_END;
			if (!end || mode == WAVE_LOOPING_SAMPLE)
				request_access(WAVE_READ, (u32(voice.wave_data & 0xff) << 16) | (end ? voice.wave_loop : voice.wave_position));
		}
	}
	else if (count == ENVELOPE_CLOCK && voice.active)
	{
		bool const right = m_frame_phase == UPDATE_RIGHT_ENVELOPE_PHASE || m_frame_phase == FINISH_ENVELOPE_PHASE;
		u16 const address = voice.envelope_address[right ? OUTPUT_RIGHT : OUTPUT_LEFT];
		u16 const descriptor = descriptor_address(index, right ? DESCRIPTOR_ENVELOPE_RIGHT : DESCRIPTOR_ENVELOPE_LEFT);
		if (m_frame_phase == WRITE_LEFT_ENVELOPE_ADDRESS_PHASE || m_frame_phase == FINISH_ENVELOPE_PHASE)
		{
			if (m_envelope.mode == ENVELOPE_LOOPING)
				request_access(ENVELOPE_WRITE, descriptor, u8(address));
		}
		else if (m_envelope.needs_read())
		{
			u32 const source = m_envelope.mode == ENVELOPE_DIRECT
				? descriptor
				: (u32(voice.envelope_state & 0xff) << 16) | address;
			request_access(right ? ENVELOPE_READ_HIGH : ENVELOPE_READ_LOW, source);
		}
	}
	schedule_request(now);
}

void xavix_sound_device::request_access(request_type type, u32 address, u8 data)
{
	// Each port holds one request until the bus services it.
	bool const envelope = type != WAVE_READ;
	if (envelope)
	{
		if (m_envelope_request != NO_REQUEST)
			return;
		m_envelope_request = type;
		m_envelope_address = address;
		m_envelope_data = data;
	}
	else
	{
		if (m_wave_pending)
			return;
		m_wave_pending = true;
		m_wave_address = address;
	}

	m_bus_request_cb(envelope, address);
}

void xavix_sound_device::accept_access(bool envelope)
{
	u64 const now = current_clock();
	advance_bus(now);
	if (envelope)
	{
		switch (std::exchange(m_envelope_request, NO_REQUEST))
		{
		case ENVELOPE_WRITE:
			m_descriptors.write_byte(m_envelope_address, m_envelope_data);
			break;
		case ENVELOPE_READ_HIGH:
			m_envelope_latch = (m_envelope_latch & 0x00ff) | (u16(m_sample_read_cb(m_envelope_address)) << 8);
			break;
		case ENVELOPE_READ_LOW:
			m_envelope_latch = (m_envelope_latch & 0xff00) | m_sample_read_cb(m_envelope_address);
			break;
		}
	}
	else
	{
		m_wave_pending = false;
		m_wave_latch = m_sample_read_cb(m_wave_address);
		// The mixer advances in whole slots. A late read can still
		// reach the previous voice until count 7 of the following slot.
		if (m_wave_target < VOICE_COUNT && now + 7 < m_next_phase)
			m_voice[m_wave_target].wave_data = (u16(m_wave_latch) << 8) | u8(m_voice[m_wave_target].wave_data);
		m_wave_target = VOICE_COUNT;
	}
}

//-------------------------------------------------
//  Voice Rendering
//-------------------------------------------------

void xavix_sound_device::sound_stream_update(sound_stream &stream)
{
	for (int output_sample = 0; output_sample < stream.samples(); output_sample++)
	{
		// A grant can finish a mix just ahead of the stream's sample boundary.
		u64 const sample = attotime_to_clocks(stream.sample_to_time(stream.start_index() + output_sample));
		advance_to(sample);
		auto const &level = sample < m_output_clock ? m_previous_output : m_output;
		stream.put_int(OUTPUT_LEFT, output_sample, level[OUTPUT_LEFT], 32768);
		stream.put_int(OUTPUT_RIGHT, output_sample, level[OUTPUT_RIGHT], 32768);
	}
}

// The sequencer runs between stream samples. Each control voice takes 16
// divider periods. A rate write affects the next reload, not the current one.
void xavix_sound_device::advance_to(u64 now)
{
	if (now < m_next_phase)
		return;

	u32 const period = u32(m_rate_divider) + 1;
	u64 const elapsed = (now - m_next_phase) / period + 1;
	m_next_phase += elapsed * period;

	u64 phases = m_frame_phase + elapsed;
	for (;;)
	{
		if (short_control_slot() || (m_frame_phase <= BEGIN_ENVELOPE_PHASE && phases > TEMPO_PHASE))
		{
			u64 const clock = phases > TEMPO_PHASE ? m_next_phase - (phases - TEMPO_PHASE) * period : 0;
			advance_tempo(voice_order()[m_control_slot], m_frame_phase, u32(std::min<u64>(phases, VOICE_COUNT)), clock);
		}
		if (phases < VOICE_COUNT)
		{
			if (uses_bus_grants() && phases > m_frame_phase)
				render_slots(0, m_frame_phase, phases);
			break;
		}

		u64 const next_frame = m_next_phase - (phases - VOICE_COUNT + 1) * period;
		render_slots(next_frame, uses_bus_grants() ? m_frame_phase : 0, VOICE_COUNT);
		phases -= VOICE_COUNT;
		m_frame_phase = 0;
	}
	m_frame_phase = phases;
	m_slot_divider = m_rate_divider;
}

bool xavix_sound_device::short_control_slot() const
{
	// A divider change takes effect at the next reload.
	return m_slot_divider < 3 || m_rate_divider < 3;
}

void xavix_sound_device::advance_tempo(u32 voice_index, u32 first, u32 end, u64 clock)
{
	voice_state const &voice = m_voice[voice_index];
	u16 const step = u16(m_tempo_rate[voice_index & (TEMPO_TIMER_COUNT - 1)]) << 6;
	if (!short_control_slot())
	{
		if (first <= TEMPO_PHASE && end > TEMPO_PHASE)
			commit_tempo(voice_index, voice.tempo_counter - step, voice.tempo_counter < step, clock, m_rate_divider);
		if (first <= BEGIN_ENVELOPE_PHASE && end > BEGIN_ENVELOPE_PHASE)
		{
			m_control_mode = BIT(voice.envelope_control, 4, 2);
			m_control_borrow = voice.envelope_state < (voice.envelope_control & 0xff00);
		}
		return;
	}

	// Short slots skip operand loads. The arithmetic continues between
	// tempo writes and even when a timer's counter write is disabled.
	voice_state const &previous = m_voice[voice_order()[(m_control_slot - 1U) & (VOICE_COUNT - 1)]];
	for (u32 phase = first; phase < end; phase++)
	{
		u8 const divider = phase == first ? m_slot_divider : m_rate_divider;
		if (!divider)
		{
			// With a single clock, the counter write uses the following
			// phase's data and the preceding borrow is still present.
			if (phase == TEMPO_PHASE)
				commit_tempo(voice_index, voice.active ? m_control_value : u8(m_envelope_latch), m_control_borrow, clock, divider);
			continue;
		}
		if (divider >= 3)
		{
			// A read on the reload clock still uses the previous phase.
			u32 const source = (phase - (divider == 3 ? 1U : 0U)) & (VOICE_COUNT - 1);
			voice_state const &input = source > phase ? previous : voice;
			u16 const control = source > BEGIN_ENVELOPE_PHASE ? input.volume : input.envelope_control;
			if (phase <= BEGIN_ENVELOPE_PHASE)
			{
				m_control_step = BIT(phase, 0) ? (control & 0xff00) : step;
				m_control_mode = BIT(control, 4, 2);
			}
			else
				m_control_step = control;
		}

		if (divider >= 2)
		{
			// At divider 2, phase 6 reads the envelope state selected in phase 5.
			u32 const source = (phase - (divider == 2 ? 1U : 0U)) & (VOICE_COUNT - 1);
			voice_state const &input = source > phase ? previous : voice;
			if (source <= BEGIN_ENVELOPE_PHASE)
				m_control_value = BIT(source, 0) ? input.envelope_state : input.tempo_counter;
			else if (BIT(source, 0) && m_control_mode == ENVELOPE_DECAY)
				m_control_value = input.volume;
			else
				m_control_value = input.envelope_address[BIT(source, 0)];
		}

		if (phase <= BEGIN_ENVELOPE_PHASE)
		{
			m_control_borrow = m_control_value < m_control_step;
			m_control_value -= m_control_step;
			if (phase == TEMPO_PHASE)
				commit_tempo(voice_index, m_control_value, m_control_borrow, clock, divider);
		}
		else if (m_control_mode == ENVELOPE_DECAY)
			m_control_value = decay_pair(m_control_value);
		else if (m_control_borrow)
		{
			if (m_control_mode == ENVELOPE_LOOPING)
				m_control_value = (m_control_value & 0xfff0) | ((m_control_value + 1) & 0x000f);
			else if (m_control_mode != ENVELOPE_ONE_SHOT || u8(m_control_step >> (BIT(phase, 0) * 8)))
				m_control_value++;
		}
	}
}

void xavix_sound_device::commit_tempo(u32 voice_index, u16 value, bool borrow, u64 borrow_clock, u8 slot_divider)
{
	u32 const timer = voice_index & (TEMPO_TIMER_COUNT - 1);

	// The counter samples its enable two clocks before a borrow becomes
	// visible. At divider zero the write slips one clock, so it samples
	// the same enable as the pending flag.
	u64 const elapsed = borrow_clock - m_tempo_enable_clock;
	u32 const counter_lead = slot_divider ? 2 : 1;
	bool const write_counter = BIT((elapsed <= counter_lead) ? m_previous_tempo_enable : m_irq_status, timer);
	bool const set_pending = BIT((elapsed <= 1) ? m_previous_tempo_enable : m_irq_status, timer);

	if (write_counter)
		m_voice[voice_index].tempo_counter = value;
	if (voice_index < std::size(m_tempo_timer) && borrow && set_pending)
	{
		m_last_tempo_irq_clock = borrow_clock;
		m_last_tempo_irq = 0x10 << voice_index;
		m_tempo_irq_was_set = bool(m_irq_status & m_last_tempo_irq);
		m_irq_status |= m_last_tempo_irq;
		LOGMASKED(LOG_TEMPO, "[tempo] %u latch pending=%02x\n", voice_index, m_irq_status >> 4);
		update_irq();
	}
}

void xavix_sound_device::render_slots(u64 next_frame, u32 first, u32 end)
{
	const auto &order = voice_order();
	const u32 control_voice = order[m_control_slot & (VOICE_COUNT - 1)];

	if (!first)
	{
		m_frame_clocks = 0;
		m_frame_total = {};
		m_envelope = {};
	}
	stereo_output &total = m_frame_total;
	// Controls are fixed for this batch.
	output_mix mix;
	m_output_stage.refresh_mix(mix);

	u32 const period = u32(m_rate_divider) + 1;
	for (u32 phase = first; phase < end; phase++)
	{
		// Capacity affects only output latches; every voice continues advancing.
		const u32 voice = order[phase];
		// Original XaviX replays completed reads in the next scan.
		// SuperXaviX has already issued them through the arbiter.
		u64 const edge = next_frame + (phase + 1) * period;
		m_sample_bus_clock = edge - std::min<u32>(WAVE_CLOCK, period);
		if (m_wave_pending)
			m_wave_target = VOICE_COUNT;
		const voice_output output = advance_wave(voice);
		u8 const divider = uses_bus_grants() ? m_slot_divider : m_rate_divider;
		m_output_stage.mix_slot(voice, output, divider, mix, total);
		m_frame_clocks += divider + 1;
		m_slot_divider = m_rate_divider;
		m_sample_bus_clock = edge - ENVELOPE_CLOCK;
		run_control_phase(control_voice, phase, m_envelope);
	}
	if (end < VOICE_COUNT)
		return;

	m_voice[control_voice].advance_command();
	m_next_descriptor_read = 0;
	if (m_control_slot == VOICE_COUNT - 1)
		m_output_stage.mono_swap = !m_output_stage.mono_swap;
	m_control_slot = (m_control_slot + 1) & (VOICE_COUNT - 1);

	const s64 frame_clocks = m_frame_clocks;
	auto frame_average = [frame_clocks] (s64 value)
	{
		return (value + (value < 0 ? -frame_clocks : frame_clocks)) / (frame_clocks * 2);
	};

	total.left = frame_average(total.left);
	total.right = frame_average(total.right);
	if (total.left > 32767 || total.left < -32768 || total.right > 32767 || total.right < -32768)
		LOGMASKED(LOG_CLIP, "[clip] L=%lld R=%lld\n", (long long)total.left, (long long)total.right);

	if (uses_bus_grants())
	{
		m_output_clock = next_frame;
		std::ranges::copy(m_output, m_previous_output);
	}
	m_output[OUTPUT_LEFT] = std::clamp<s64>(total.left, -32768, 32767);
	m_output[OUTPUT_RIGHT] = std::clamp<s64>(total.right, -32768, 32767);
}

xavix_sound_device::voice_output xavix_sound_device::advance_wave(u32 voice_index)
{
	voice_state &voice = m_voice[voice_index];
	if (!voice.output_ready || !voice.active)
		return {};

	const wave_mode mode = wave_mode(voice.wave_control & 3);
	const u16 pitch = voice.wave_control & 0xfffc;
	const u16 old_counter = voice.pitch_counter & 0xfffc;
	const bool carry = old_counter < pitch;
	voice.pitch_counter = old_counter - pitch;

	const u8 raw = voice.wave_data >> 8;
	voice_output result{ .active = true, .gain = u8(voice.envelope_control & 0x0f), .sample = raw };

	// A one-shot sentinel stops between the shared sample and gain latch clocks.
	if (mode == WAVE_ONE_SHOT_SAMPLE && raw == SAMPLE_END)
	{
		result.last_active_clock = 12;
		voice.active = false;
		LOGMASKED(LOG_WAVE, "[wave] voice %u one-shot end\n", voice_index);
		return result;
	}

	const u8 bank = voice.wave_data;
	const u16 base = (mode != WAVE_NOISE && raw == SAMPLE_END) ? voice.wave_loop : voice.wave_position;
	u16 next_position = base + carry;
	u8 next_raw = raw;

	switch (mode)
	{
	case WAVE_DIRECT:
		next_raw = uses_bus_grants() ? m_wave_latch : descriptor_byte_r(voice_index, DESCRIPTOR_WAVE_POSITION);
		break;

	case WAVE_NOISE:
		if (carry)
			next_position = (base >> 1) ^ (BIT(base, 0) ? 0 : voice.wave_loop);
		next_raw = BIT(next_position, 0) ? 0x81 : 0x7f;
		break;

	case WAVE_LOOPING_SAMPLE:
	case WAVE_ONE_SHOT_SAMPLE:
		if (carry)
			next_raw = uses_bus_grants() ? m_wave_latch : m_sample_read_cb((u32(bank) << 16) | base);
		break;
	}

	voice.wave_position = next_position;

	const u16 volume = (mode == WAVE_LOOPING_SAMPLE && raw != 0x00 && raw != SAMPLE_END)
		? voice.volume_latch
		: voice.volume;

	// A zero envelope stops after the shared sample/gain latches, before
	// committing the voice's held volume or next sample.
	if (volume == 0)
	{
		result.last_active_clock = 5;
		voice.active = false;
		return result;
	}

	voice.volume_latch = volume;
	result.volume[OUTPUT_LEFT] = u8(volume);
	result.volume[OUTPUT_RIGHT] = u8(volume >> 8);
	if (m_wave_pending && (mode == WAVE_DIRECT || (mode >= WAVE_LOOPING_SAMPLE && carry)))
		m_wave_target = voice_index;
	voice.wave_data = (u16(next_raw) << 8) | bank;
	return result;
}

void xavix_sound_device::run_control_phase(u32 voice_index, u32 phase, envelope_update &envelope)
{
	voice_state &voice = m_voice[voice_index];
	const bool active = voice.active;
	const bool preset = !voice.output_ready && voice.parameters_pending;
	const bool update = voice.active && voice.parameters_pending;

	// A start loads voice parameters; an update reloads wave/envelope controls
	// and loop/noise feedback.  A voice may end between control phases.
	switch (phase)
	{
	case PRESET_VOLUME_PHASE:
		if (preset)
			voice.volume = 0xffff;
		break;

	case LOAD_WAVE_CONTROL_PHASE:
		if (preset || update)
			voice.wave_control = descriptor_word_r(voice_index, DESCRIPTOR_WAVE_CONTROL);
		break;

	case CLEAR_VOLUME_LATCH_PHASE:
		if (preset)
			voice.volume_latch = 0x0000;
		break;

	case LOAD_WAVE_POSITION_PHASE:
		if (preset)
			voice.wave_position = descriptor_word_r(voice_index, DESCRIPTOR_WAVE_POSITION);
		break;

	case CLEAR_PITCH_COUNTER_PHASE:
		if (preset)
			voice.pitch_counter = 0x0000;
		break;

	case LOAD_WAVE_LOOP_PHASE:
		if (preset || update)
			voice.wave_loop = descriptor_word_r(voice_index, DESCRIPTOR_WAVE_LOOP);
		break;

	case BEGIN_ENVELOPE_PHASE:
	{
		// The envelope mode is sampled before a pending control update.
		envelope.mode = envelope_mode(BIT(voice.envelope_control, 4, 2));
		const u8 rate = voice.envelope_control >> 8;
		const u8 phase_counter = voice.envelope_state >> 8;
		envelope.carry = phase_counter < rate;
		if (active)
			voice.envelope_state = (voice.envelope_state & 0x00ff) | (u16(u8(phase_counter - rate)) << 8);
		if (preset)
			voice.wave_data = uses_bus_grants() ? u8(m_envelope_latch) : descriptor_byte_r(voice_index, DESCRIPTOR_SAMPLE_BANK);
		break;
	}

	case LOAD_ENVELOPE_CONTROL_PHASE:
		if (preset || update)
			voice.envelope_control = descriptor_word_r(voice_index, DESCRIPTOR_ENVELOPE_CONTROL);
		break;

	case UPDATE_LEFT_ENVELOPE_PHASE:
		if (active)
			advance_envelope(voice_index, OUTPUT_LEFT, envelope, voice.envelope_address[OUTPUT_LEFT]);
		break;

	case LOAD_LEFT_ENVELOPE_ADDRESS_PHASE:
		if (preset)
			voice.envelope_address[OUTPUT_LEFT] = descriptor_word_r(voice_index, DESCRIPTOR_ENVELOPE_LEFT);
		break;

	case WRITE_LEFT_ENVELOPE_ADDRESS_PHASE:
		if (!uses_bus_grants() && active && envelope.mode == ENVELOPE_LOOPING)
			descriptor_byte_w(voice_index, DESCRIPTOR_ENVELOPE_LEFT, u8(voice.envelope_address[OUTPUT_LEFT]));
		break;

	case UPDATE_RIGHT_ENVELOPE_PHASE:
		if (active)
		{
			// Right decay uses stereo volume; left decay uses its address word.
			advance_envelope(voice_index, OUTPUT_RIGHT, envelope, voice.volume);
		}
		if (preset)
			voice.envelope_address[OUTPUT_RIGHT] = descriptor_word_r(voice_index, DESCRIPTOR_ENVELOPE_RIGHT);
		break;

	case FINISH_ENVELOPE_PHASE:
		if (!uses_bus_grants() && active && envelope.mode == ENVELOPE_LOOPING)
			descriptor_byte_w(voice_index, DESCRIPTOR_ENVELOPE_RIGHT, u8(voice.envelope_address[OUTPUT_RIGHT]));

		if (active && envelope.carry)
		{
			if (envelope.mode == ENVELOPE_DECAY)
			{
				voice.volume = decay_pair(voice.volume);
			}
			else
			{
				const u8 left = u8(voice.volume) ? (uses_bus_grants() ? u8(m_envelope_latch) : envelope.volume[OUTPUT_LEFT]) : 0;
				const u8 right = u8(voice.volume >> 8) ? (uses_bus_grants() ? u8(m_envelope_latch >> 8) : envelope.volume[OUTPUT_RIGHT]) : 0;
				voice.volume = (u16(right) << 8) | left;
			}
		}
		if (preset)
		{
			if (!uses_bus_grants())
				m_envelope_latch = descriptor_byte_r(voice_index, DESCRIPTOR_ENVELOPE_BANK);
			voice.envelope_state = u8(m_envelope_latch);
		}
		break;

	default:
		break;
	}
}

void xavix_sound_device::advance_envelope(u32 voice_index, output_channel channel, envelope_update &envelope, u16 decay_source)
{
	voice_state &voice = m_voice[voice_index];
	u16 &address = voice.envelope_address[channel];
	u8 &volume = envelope.volume[channel];

	switch (envelope.mode)
	{
	case ENVELOPE_DIRECT:
		if (!uses_bus_grants())
			volume = descriptor_byte_r(voice_index, channel == OUTPUT_LEFT ? DESCRIPTOR_ENVELOPE_LEFT : DESCRIPTOR_ENVELOPE_RIGHT);
		address += envelope.carry;
		break;

	case ENVELOPE_LOOPING:
	case ENVELOPE_ONE_SHOT:
		if (envelope.carry)
		{
			if (!uses_bus_grants())
				volume = m_sample_read_cb((u32(voice.envelope_state & 0xff) << 16) | address);
			if (envelope.mode == ENVELOPE_LOOPING)
				address = (address & 0xfff0) | ((address + 1) & 0x000f);
			else if (u8(voice.volume >> (channel * 8)) != 0)
				address++;
		}
		break;

	case ENVELOPE_DECAY:
		address = decay_pair(decay_source);
		break;
	}

	if (!uses_bus_grants() && channel == OUTPUT_LEFT && envelope.needs_read())
		m_envelope_latch = volume;
}

constexpr u16 xavix_sound_device::decay_pair(u16 value)
{
	const auto decay = [] (u8 value) { return value * 15 / 16; };
	return u16(decay(value >> 8)) << 8 | decay(value);
}

void xavix_sound_device::voice_state::advance_command()
{
	const bool running_command = command == COMMAND_UPDATE_PENDING || command == COMMAND_RUNNING;

	// Command acceptance, activation, and output readiness occur on successive
	// control passes.  The priority matters when a stop or update coincides with
	// a voice reaching one of those boundaries.
	if (command == COMMAND_STOPPED || command == COMMAND_START_PENDING)
	{
		output_ready = false;
		active = false;
		parameters_pending = command == COMMAND_START_PENDING;
	}
	else if (running_command && (active || parameters_pending))
	{
		const bool reload_parameters = command == COMMAND_UPDATE_PENDING && output_ready && active;
		output_ready = active;
		active = true;
		parameters_pending = reload_parameters;
	}

	if (command == COMMAND_START_PENDING || command == COMMAND_UPDATE_PENDING)
		command = COMMAND_RUNNING;
}

//-------------------------------------------------
//  Output Mixing
//-------------------------------------------------

void xavix_sound_device::output_stage::reset_controls()
{
	sample_latch = 0;
	gain_latch = 0;
	mono_swap = true;
	master_volume = 0;
	mixer_control = 0x02;
	dac_control = 0;
	update_latch_clocks();
}

void xavix_sound_device::output_stage::update_latch_clocks()
{
	gain_clock = 3 + BIT(dac_control, 2, 3);
	sample_clock = 3 - BIT(dac_control, 0, 2);
	blank_clock = sample_clock + BIT(dac_control, 5, 2);
	latch_clocks = { SAMPLE_LATCH_CLOCK, GAIN_LATCH_CLOCK, gain_clock, VOLUME_CLOCK, sample_clock, blank_clock };
	std::ranges::sort(latch_clocks, std::greater<int>());
	latch_count = std::unique(latch_clocks.begin(), latch_clocks.end()) - latch_clocks.begin();
}

void xavix_sound_device::output_stage::mix_slot(u32 voice, const voice_output &output, u8 rate_divider, output_mix &mix, stereo_output &total)
{
	const stereo_output &held = mix.held;
	if (voice >= voice_limit())
	{
		total.left += held.left * (int(rate_divider) + 1);
		total.right += held.right * (int(rate_divider) + 1);
		return;
	}

	std::span<output_lane> lanes(lane);
	if (!parallel())
		lanes = lanes.subspan(voice & (OUTPUT_LANE_COUNT - 1), 1);

	// A complete inactive slot silences its lanes at the first output
	// latch. Subsequent zero writes cannot change the held level.
	if (!output.active && rate_divider >= SAMPLE_LATCH_CLOCK)
	{
		const int first = std::max(gain_clock, blank_clock);
		total.left += held.left * (rate_divider - first);
		total.right += held.right * (rate_divider - first);
		sample_latch = gain_latch = 0;
		bool changed = false;
		for (output_lane &target : lanes)
		{
			changed |= target.sample && target.gain;
			target = {};
		}
		if (changed)
			update_mix(mix, voice, true);
		total.left += held.left * (first + 1);
		total.right += held.right * (first + 1);
		return;
	}

	// Slot clocks count down to zero; held levels are constant between latch events.
	int cursor = rate_divider;
	for (const int clock : std::span(latch_clocks).first(latch_count))
	{
		if (clock > rate_divider)
			continue;

		total.left += held.left * (cursor - clock);
		total.right += held.right * (cursor - clock);

		const bool active = output.active_at(clock);
		const bool latch_gain = clock == gain_clock;
		const bool latch_volume = clock == VOLUME_CLOCK;
		const bool latch_sample = clock == sample_clock || clock == blank_clock;
		if (latch_gain || latch_volume || latch_sample)
		{
			for (output_lane &target : lanes)
			{
				if (latch_gain)
					target.gain = active ? gain_latch : 0;
				if (latch_volume)
				{
					target.volume[OUTPUT_LEFT] = active ? output.volume[OUTPUT_LEFT] : 0;
					target.volume[OUTPUT_RIGHT] = active ? output.volume[OUTPUT_RIGHT] : 0;
					if (BIT(mixer_control, 7) && mono_swap)
						std::swap(target.volume[OUTPUT_LEFT], target.volume[OUTPUT_RIGHT]);
				}
				if (latch_sample)
				{
					const bool blank = !active || clock != sample_clock;
					target.sample = blank || sample_latch == SAMPLE_END ? 0 : s8(sample_latch);
				}
			}
			update_mix(mix, voice, clock == sample_clock && rate_divider >= gain_clock);
		}

		// Output lanes see the previous shared latch value when clocks coincide.
		if (clock == SAMPLE_LATCH_CLOCK)
			sample_latch = active ? output.sample : 0;
		if (clock == GAIN_LATCH_CLOCK)
			gain_latch = active ? output.gain : 0;

		cursor = clock;
	}

	// Each event clock uses the new lane values; include clock zero.
	total.left += held.left * (cursor + 1);
	total.right += held.right * (cursor + 1);
}

xavix_sound_device::stereo_output xavix_sound_device::output_stage::contribution(const output_lane &target) const
{
	const s64 scaled = (s64(target.sample) * target.gain * master_volume) / 255;
	return { (scaled * target.volume[OUTPUT_LEFT]) / 255, (scaled * target.volume[OUTPUT_RIGHT]) / 255 };
}

void xavix_sound_device::output_stage::amplify(output_mix &mix) const
{
	mix.held.left = std::clamp<s64>(mix.sum.left * amplifier_gain() * 3, CLIP_MIN_X2, CLIP_MAX_X2);
	mix.held.right = std::clamp<s64>(mix.sum.right * amplifier_gain() * 3, CLIP_MIN_X2, CLIP_MAX_X2);
}

void xavix_sound_device::output_stage::refresh_mix(output_mix &mix) const
{
	mix.sum = {};
	if (master_volume)
	{
		for (u32 i = 0; i < OUTPUT_LANE_COUNT; i++)
		{
			const stereo_output level = contribution(lane[i]);
			if (!parallel())
				mix.lane[i] = level;
			mix.sum.left += level.left;
			mix.sum.right += level.right;
		}
		amplify(mix);
	}
	else
		mix.held = {};
}

void xavix_sound_device::output_stage::update_mix(output_mix &mix, u32 voice, bool identical) const
{
	if (!master_volume)
		return;

	// Only the selected multiplexed lane changes between latch clocks.
	if (!parallel())
	{
		const u32 index = voice & (OUTPUT_LANE_COUNT - 1);
		const stereo_output level = contribution(lane[index]);
		mix.sum.left += level.left - mix.lane[index].left;
		mix.sum.right += level.right - mix.lane[index].right;
		mix.lane[index] = level;
		amplify(mix);
	}
	else if (identical || mix.uniform)
	{
		// Once all three latches have been written in parallel the lanes
		// stay identical for the rest of this render.
		mix.uniform = true;
		const stereo_output level = contribution(lane[0]);
		mix.sum = { level.left * OUTPUT_LANE_COUNT, level.right * OUTPUT_LANE_COUNT };
		amplify(mix);
	}
	else
		refresh_mix(mix);
}

s32 xavix_sound_device::output_stage::amplifier_gain() const
{
	return GAIN[BIT(mixer_control, 0, 3)];
}

//-------------------------------------------------
//  Tempo Timers
//-------------------------------------------------

void xavix_sound_device::reschedule_tempo_timers(u8 timer_mask)
{
	for (u32 index = 0; index < std::size(m_tempo_timer); index++)
	{
		if (!BIT(timer_mask, index))
			continue;

		const u16 step = u16(m_tempo_rate[index]) << 6;
		if (!BIT(m_irq_status, index) || (!step && !short_control_slot()))
		{
			m_tempo_timer[index]->adjust(attotime::never, index);
			continue;
		}

		// Audio is normally rendered in batches.  Wake the stream at the next
		// counter borrow so the CPU can observe and acknowledge every timer edge.
		const auto &order = voice_order();
		const u32 target_slot = std::ranges::find(order, index) - std::begin(order);

		// The tempo counter commits at the end of phase 6. Commands finish at phase 15.
		constexpr u32 scan_phases = VOICE_COUNT * VOICE_COUNT;
		u32 const target = target_slot * VOICE_COUNT + TEMPO_PHASE;
		u32 const current = m_control_slot * VOICE_COUNT + m_frame_phase;
		u64 const phases = ((target - current) & (scan_phases - 1))
			+ (short_control_slot() ? 0 : u64(m_voice[index].tempo_counter) / step) * scan_phases;
		u64 const deadline = m_next_phase + phases * (m_rate_divider + 1);

		m_tempo_timer[index]->adjust(clocks_to_attotime(deadline) - machine().time(), index);
	}
}

TIMER_CALLBACK_MEMBER(xavix_sound_device::tempo_timer_tick)
{
	// Re-arm after the sequencer has processed the borrow and raised the IRQ.
	synchronize();
	reschedule_tempo_timers(1U << param);
}
