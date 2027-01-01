// license:BSD-3-Clause
// copyright-holders:ramacat, David Haywood, MagikalUnicorn
#ifndef MAME_MACHINE_XAVIX_SOUND_H
#define MAME_MACHINE_XAVIX_SOUND_H

#pragma once

#include "superxavix_deadline.h"
#include "xavix_generation.h"

#include <array>
#include <iterator>
#include <span>
#include <utility>

class xavix_sound_device : public device_t, public device_sound_interface, public device_memory_interface
{
public:
	xavix_sound_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock, xavix_generation generation = xavix_generation::SUPER_XAVIX);

	template <typename... T> void set_update_callback(T &&... args) { m_update_cb.set(std::forward<T>(args)...); }
	template <typename... T> void set_clock_callback(T &&... args) { m_clock_cb.set(std::forward<T>(args)...); }

	template <typename... T> void set_bus_request_callback(T &&... args) { m_bus_request_cb.set(std::forward<T>(args)...); }
	void accept_access(bool envelope);

	auto sample_read_callback() { return m_sample_read_cb.bind(); }
	auto irq_callback() { return m_irq_cb.bind(); }

	void map(address_map &map) ATTR_COLD;
	template <typename T> void set_host_space(T &&tag, int spacenum) { m_host_space.set_tag(std::forward<T>(tag), spacenum); }

	void synchronize();
	bool descriptor_read(u64 now);
	u64 sample_bus_clock() const { return m_sample_bus_clock; }

	// SuperXaviX peripheral scheduling
	superxavix_deadline next_update() const { return { m_next_request, m_update_order }; }
	void internal_update(u64 now);

protected:
	// device_t implementation
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;
	virtual void device_post_load() override ATTR_COLD;

	// device_sound_interface implementation
	virtual void sound_stream_update(sound_stream &stream) override;

	// device_memory_interface implementation
	virtual space_config_vector memory_space_config() const override ATTR_COLD;

private:
	static constexpr u32 VOICE_COUNT = 16;
	static constexpr u32 TEMPO_TIMER_COUNT = 4;
	static constexpr u32 OUTPUT_LANE_COUNT = 4;
	static constexpr u32 STREAM_TICKS_PER_SAMPLE = 16;
	static constexpr u8 SAMPLE_END = 0x80;
	static constexpr u8 MULTIPLEX_VOICE_ORDER[] = { 0x0, 0xa, 0x7, 0xd, 0xc, 0x6, 0xb, 0x1, 0x4, 0xe, 0x3, 0x9, 0x8, 0x2, 0xf, 0x5 };
	static constexpr u8 PARALLEL_VOICE_ORDER[] = { 0x0, 0x8, 0x4, 0xc, 0x2, 0xa, 0x6, 0xe, 0x1, 0x9, 0x5, 0xd, 0x3, 0xb, 0x7, 0xf };
	static_assert(std::size(MULTIPLEX_VOICE_ORDER) == VOICE_COUNT);
	static_assert(std::size(PARALLEL_VOICE_ORDER) == VOICE_COUNT);

	enum register_index : u32
	{
		WAVE_CONTROL = 0,
		WAVE_POSITION,
		WAVE_LOOP,
		WAVE_DATA,
		ENVELOPE_CONTROL,
		ENVELOPE_ADDRESS_LEFT,
		ENVELOPE_ADDRESS_RIGHT,
		ENVELOPE_STATE,
		VOLUME,
		VOLUME_LATCH,
		PITCH_COUNTER,
		TEMPO_COUNTER,
		REGISTER_COUNT
	};

	enum descriptor_offset : u32
	{
		DESCRIPTOR_WAVE_CONTROL = 0x00,
		DESCRIPTOR_WAVE_POSITION = 0x02,
		DESCRIPTOR_WAVE_LOOP = 0x04,
		DESCRIPTOR_SAMPLE_BANK = 0x06,
		DESCRIPTOR_ENVELOPE_CONTROL = 0x08,
		DESCRIPTOR_ENVELOPE_LEFT = 0x0a,
		DESCRIPTOR_ENVELOPE_RIGHT = 0x0c,
		DESCRIPTOR_ENVELOPE_BANK = 0x0e
	};

	enum control_phase : u32
	{
		PRESET_VOLUME_PHASE = 0,
		LOAD_WAVE_CONTROL_PHASE = 1,
		CLEAR_VOLUME_LATCH_PHASE = 2,
		LOAD_WAVE_POSITION_PHASE = 3,
		CLEAR_PITCH_COUNTER_PHASE = 4,
		LOAD_WAVE_LOOP_PHASE = 5,
		TEMPO_PHASE = 6,
		BEGIN_ENVELOPE_PHASE = 7,
		LOAD_ENVELOPE_CONTROL_PHASE = 9,
		UPDATE_LEFT_ENVELOPE_PHASE = 10,
		LOAD_LEFT_ENVELOPE_ADDRESS_PHASE = 11,
		WRITE_LEFT_ENVELOPE_ADDRESS_PHASE = 12,
		UPDATE_RIGHT_ENVELOPE_PHASE = 13,
		FINISH_ENVELOPE_PHASE = 15
	};

	enum command_state : u8
	{
		COMMAND_STOPPED = 0,
		COMMAND_START_PENDING,
		COMMAND_UPDATE_PENDING,
		COMMAND_RUNNING
	};

	enum wave_mode : u8
	{
		WAVE_DIRECT = 0,
		WAVE_NOISE,
		WAVE_LOOPING_SAMPLE,
		WAVE_ONE_SHOT_SAMPLE
	};

	enum envelope_mode : u8
	{
		ENVELOPE_DIRECT = 0,
		ENVELOPE_LOOPING,
		ENVELOPE_ONE_SHOT,
		ENVELOPE_DECAY
	};

	enum output_channel : u32
	{
		OUTPUT_LEFT = 0,
		OUTPUT_RIGHT,
		OUTPUT_CHANNEL_COUNT
	};

	struct voice_state
	{
		u16 wave_control = 0;
		u16 wave_position = 0; // sample address or noise shift state
		u16 wave_loop = 0; // sample restart address or noise feedback
		u16 wave_data = 0; // sample in high byte, bank in low byte
		u16 envelope_control = 0;
		u16 envelope_address[OUTPUT_CHANNEL_COUNT]{};
		u16 envelope_state = 0; // counter in high byte, bank in low byte
		u16 volume = 0; // stereo volume words pack left low, right high
		u16 volume_latch = 0;
		u16 pitch_counter = 0;
		u16 tempo_counter = 0;
		u8 command = COMMAND_STOPPED;
		bool output_ready = false;
		bool active = false;
		bool parameters_pending = false;

		void advance_command();
		bool needs_parameter_read(u32 phase) const;
		bool needs_wave_read() const;
	};

	struct voice_output
	{
		bool active = false;
		s8 last_active_clock = -1; // inclusive cutoff as clocks count down; -1 means no cutoff
		u8 gain = 0;
		u8 volume[OUTPUT_CHANNEL_COUNT]{};
		u8 sample = 0;

		bool active_at(u32 clock) const
		{
			return active && (last_active_clock < 0 || clock >= u32(last_active_clock));
		}
	};

	struct envelope_update
	{
		bool carry = false;
		u8 mode = ENVELOPE_DIRECT;
		std::array<u8, OUTPUT_CHANNEL_COUNT> volume{};

		bool needs_read() const { return mode == ENVELOPE_DIRECT || (carry && mode != ENVELOPE_DECAY); }
	};

	// Bus requests are issued as the slot counts down to zero.
	enum request_clock : u8
	{
		SCAN_END_CLOCK = 0,
		ENVELOPE_CLOCK = 1,
		WAVE_CLOCK = 9,
		PARAMETER_CLOCK = 13
	};

	enum request_type : u8
	{
		NO_REQUEST,
		WAVE_READ,
		ENVELOPE_READ_LOW,
		ENVELOPE_READ_HIGH,
		ENVELOPE_WRITE
	};

	struct output_lane
	{
		s16 sample = 0;
		u8 gain = 0;
		u8 volume[OUTPUT_CHANNEL_COUNT]{};
	};

	struct stereo_output
	{
		s64 left = 0;
		s64 right = 0;
	};

	struct output_mix
	{
		stereo_output held;
		stereo_output sum;
		stereo_output lane[OUTPUT_LANE_COUNT];
		bool uniform = false;
	};

	struct output_stage
	{
		u8 sample_latch = 0;
		u8 gain_latch = 0;
		output_lane lane[OUTPUT_LANE_COUNT]{};
		bool mono_swap = false;
		u8 master_volume = 0;
		u8 mixer_control = 0x02;
		u8 dac_control = 0;

		void reset_controls();
		void update_latch_clocks();
		void mix_slot(u32 voice, const voice_output &output, u8 rate_divider, output_mix &mix, stereo_output &total);
		void refresh_mix(output_mix &mix) const;
		u32 voice_limit() const { return BIT(mixer_control, 5) ? 4 : BIT(mixer_control, 4) ? 8 : VOICE_COUNT; }
		bool parallel() const { return BIT(dac_control, 7); }
		s32 amplifier_gain() const;

	private:
		// This calibration maps the centred analogue voltage to doubled PCM units,
		// allowing interval clipping without changing the final rounding step.
		static constexpr s64 CLIP_MIN_X2 = -((1'650'000LL - 400'000) * 3'000 / (255 * 255));
		static constexpr s64 CLIP_MAX_X2 = (2'600'000LL - 1'650'000) * 3'000 / (255 * 255);
		static constexpr s32 GAIN[8] = { 2, 4, 8, 12, 16, 20, 20, 20 };
		static constexpr int SAMPLE_LATCH_CLOCK = 13;
		static constexpr int GAIN_LATCH_CLOCK = 9;
		static constexpr int VOLUME_CLOCK = 3;

		stereo_output contribution(const output_lane &target) const;
		void update_mix(output_mix &mix, u32 voice, bool identical) const;
		void amplify(output_mix &mix) const;

		int gain_clock;
		int sample_clock;
		int blank_clock;
		std::array<int, 6> latch_clocks;
		u8 latch_count;
	};

	void init_voice_ram() ATTR_COLD;
	u8 voice_register_r(offs_t offset);
	void voice_register_w(offs_t offset, u8 data);
	u8 voice_command_r(offs_t offset);
	void voice_command_w(offs_t offset, u8 data);
	u8 voice_status_r(offs_t offset);
	u8 master_volume_r();
	void master_volume_w(u8 data);
	u8 work_page_r();
	void work_page_w(u8 data);
	u8 rate_divider_r();
	void rate_divider_w(u8 data);
	u8 mixer_control_r();
	void mixer_control_w(u8 data);
	u8 tempo_rate_r(offs_t offset);
	void tempo_rate_w(offs_t offset, u8 data);
	u8 irq_status_r();
	void irq_status_w(u8 data);
	u8 dac_control_r();
	void dac_control_w(u8 data);
	void update_descriptor_tap();
	void update_irq();

	bool uses_bus_grants() const { return m_generation == xavix_generation::SUPER_XAVIX; }
	auto const &voice_order() const { return m_output_stage.parallel() ? PARALLEL_VOICE_ORDER : MULTIPLEX_VOICE_ORDER; }
	u16 &voice_register(u32 voice, u32 index);
	u16 descriptor_address(u32 voice, u32 field) const { return (u16(m_work_page) << 8) | (voice << 4) | field; }
	u8 descriptor_byte_r(u32 voice, u32 field) { return m_descriptors.read_byte(descriptor_address(voice, field)); }
	u16 descriptor_word_r(u32 voice, u32 field) { return uses_bus_grants() ? m_envelope_latch : u16(descriptor_byte_r(voice, field)) | (u16(descriptor_byte_r(voice, field + 1)) << 8); }
	void descriptor_byte_w(u32 voice, u32 field, u8 data) { m_descriptors.write_byte(descriptor_address(voice, field), data); }

	u64 current_clock() const;
	void advance_bus(u64 now);
	void arm_request(u64 when, request_clock count);
	void schedule_request(u64 now);
	void check_wave_read(u32 voice);
	TIMER_CALLBACK_MEMBER(request_tick);
	void request_access(request_type type, u32 address, u8 data = 0);
	void advance_to(u64 now);
	bool short_control_slot() const;
	void advance_tempo(u32 voice_index, u32 first, u32 end, u64 clock);
	void commit_tempo(u32 voice_index, u16 value, bool borrow, u64 borrow_clock, u8 slot_divider);
	void render_slots(u64 next_frame, u32 first, u32 end);
	voice_output advance_wave(u32 voice);
	void run_control_phase(u32 voice, u32 phase, envelope_update &envelope);
	void advance_envelope(u32 voice, output_channel channel, envelope_update &envelope, u16 decay_source);
	static constexpr u16 decay_pair(u16 value);

	void reschedule_tempo_timers(u8 timer_mask = 0x0f);
	TIMER_CALLBACK_MEMBER(tempo_timer_tick);

	xavix_generation const m_generation;
	sound_stream *m_stream;
	emu_timer *m_tempo_timer[TEMPO_TIMER_COUNT];

	emu_timer *m_bus_timer;
	device_delegate<u64 (u64)> m_update_cb;
	device_delegate<u64 (device_t const &)> m_clock_cb;
	u64 m_update_order;
	u64 m_next_request;
	u8 m_request_clock;
	u32 m_wave_address;
	u32 m_envelope_address;
	bool m_wave_pending;
	u8 m_envelope_request;
	u8 m_envelope_data;
	u8 m_wave_latch;
	u8 m_wave_target;
	u8 m_slot_divider;
	u16 m_frame_clocks;
	u16 m_envelope_latch;
	envelope_update m_envelope;
	stereo_output m_frame_total;

	voice_state m_voice[VOICE_COUNT];
	u8 m_voice_read_latch;
	u8 m_tempo_rate[TEMPO_TIMER_COUNT];
	u16 m_control_step;
	u16 m_control_value;
	u8 m_control_mode;
	bool m_control_borrow;
	u64 m_tempo_enable_clock;
	u8 m_previous_tempo_enable;
	u64 m_last_tempo_irq_clock;
	u8 m_last_tempo_irq;
	bool m_tempo_irq_was_set;
	u8 m_irq_status;
	u8 m_work_page;
	u8 m_rate_divider;
	u8 m_control_slot;
	u8 m_frame_phase;
	u64 m_next_phase;
	u64 m_next_descriptor_read;
	u64 m_sample_bus_clock; // only valid during a sample read callback
	s32 m_output[OUTPUT_CHANNEL_COUNT];
	s32 m_previous_output[OUTPUT_CHANNEL_COUNT];
	u64 m_output_clock;
	output_stage m_output_stage;

	address_space_config m_descriptor_config;
	memory_access<14, 0, 0, ENDIANNESS_LITTLE>::cache m_descriptors;
	required_address_space m_host_space;
	memory_passthrough_handler m_descriptor_write_tap;
	device_delegate<void (bool, u32)> m_bus_request_cb;
	devcb_read8 m_sample_read_cb;
	devcb_write_line m_irq_cb;
};

DECLARE_DEVICE_TYPE(XAVIX_SOUND, xavix_sound_device)

#endif // MAME_MACHINE_XAVIX_SOUND_H
