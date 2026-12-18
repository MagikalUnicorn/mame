// license:BSD-3-Clause
// copyright-holders:David Haywood, MagikalUnicorn

#ifndef MAME_MACHINE_XAVIX_BUS_H
#define MAME_MACHINE_XAVIX_BUS_H

#pragma once

#include "xavix_generation.h"
#include "xavix_video.h"

#include <array>

class superxavix_plotter_device;
class xavix_dma_device;
class xavix_sound_device;

class xavix_bus_device : public device_t
{
public:
	xavix_bus_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock, xavix_generation generation = xavix_generation::SUPER_XAVIX);

	void set_clients(
			required_device<xavix_video_device> const &video,
			required_device<xavix_sound_device> const &sound,
			required_device<xavix_dma_device> const &dma) ATTR_COLD;
	auto cpu_phase_callback() { return m_cpu_phase_cb.bind(); }
	auto external_read_clocks_callback() { return m_external_read_clocks_cb.bind(); }
	auto graphics_read_callback() { return m_graphics_read_cb.bind(); }

	void map(address_map &map) ATTR_COLD;

	// Super XaviX bus clients
	void set_plotter(required_device<superxavix_plotter_device> const &plotter) ATTR_COLD;
	void schedule_bus();
	auto memory_control_callback() { return m_memory_control_cb.bind(); }
	s32 cpu_grant(bool instruction, bool write, u32 clocks, u32 first);
	u32 cpu_burst_clocks(u32 sequential, u32 first, u32 &data_clocks);
	void sound_request(bool envelope, bool external, u32 address);
	void video_request(superxavix_video_device::fetch_type type, bool external, u32 address, u8 bytes);
	void dma_request();
	void sprite_request();

	int cpu_wait_r() const;
	u8 cpu_access(bool external, u8 read_clocks);
	void before_cpu_read(u8 clocks);
	u32 dma_read_clocks(offs_t source, bool start);
	u8 dma_completion_clocks(offs_t source);
	u8 dma_sample_r(u8 last_data);
	void sprite_access();
	void sound_read(offs_t address, u8 data);
	void update_bus_demand();

protected:
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

private:
	static constexpr u8 LOW_READ_CLOCKS = 4;
	static constexpr u8 MIN_WAIT_READ_CLOCKS = 6;
	static constexpr u32 COLUMN_CLOCKS = 8 * xavix_video_device::PICTURE_PIXEL_CLOCKS;

	enum : u16
	{
		WAVE = 0x001,
		ENVELOPE = 0x002,
		BITMAP = 0x004,
		PIXEL = 0x008,
		SPRITE = 0x020,
		MAP1 = 0x040,
		MAP2 = 0x080,
		PLOTTER = 0x100,
		DMA = 0x200,
		CPU_DATA = 0x400,
		CPU_INSTRUCTION = 0x800
	};

	// Sound, video, plotter, DMA, data and instructions. Sprite and tile map
	// readers use only the internal bus.
	static constexpr std::array<u16, 4> VIDEO_CLIENTS = { BITMAP, PIXEL, MAP1, MAP2 };
	static constexpr u16 INTERNAL_PRIORITY[4] = { 0, 0x1fc, DMA, CPU_DATA | CPU_INSTRUCTION };
	static constexpr u16 EXTERNAL_PRIORITY[4] = { 0, 0x01c, PLOTTER | DMA, CPU_DATA | CPU_INSTRUCTION };

	static u16 select_request(u16 requests, u8 mode, bool external);
	u8 internal_priority(u64 cycle) const;
	TIMER_CALLBACK_MEMBER(bus_scanline);
	TIMER_CALLBACK_MEMBER(super_bus_tick);
	u64 current_clock() const;
	u16 pending_requests(u16 pending, u64 cycle) const;
	u16 internal_requests(u64 cycle) const;

	struct external_transfer
	{
		u64 ready;
		u32 address;
		u16 client;
		u8 remaining;
		u8 control;
	};

	static u8 access_clocks(u8 control);
	static u8 next_clocks(u8 control, u32 address, u32 next);
	u16 external_requests(u64 cycle) const;
	void begin_transfer(external_transfer &transfer, u16 client, u64 cycle);
	u8 steal_cycle(u64 cycle);
	void complete_transfer(external_transfer &transfer, u64 cycle);
	void service_external(u64 cycle);
	void arm_bus(u64 now);
	void request(u16 client, bool external, u32 address, u8 bytes);
	void complete_request(u16 client, u8 count, u64 cycle);
	void advance_internal_slot() { m_internal_arbiter_slot = (m_internal_arbiter_slot + 1) & 0x0f; }
	bool dma_pending() const;
	u8 arbitrate_dma(u8 read_clocks, u8 phase, bool cpu_first);
	u8 external_wait(u8 clocks, u32 idle);
	u32 dma_grant(u8 clocks, u8 launch);
	void advance_column();
	u8 internal_arbiter_select_r(offs_t offset);
	void internal_arbiter_select_w(offs_t offset, u8 data);
	u8 internal_arbiter_ctrl_r();
	void internal_arbiter_ctrl_w(u8 data);
	u8 external_arbiter_select_r(offs_t offset);
	void external_arbiter_select_w(offs_t offset, u8 data);
	u8 external_arbiter_ctrl_r();
	void external_arbiter_ctrl_w(u8 data);

	xavix_generation const m_generation;
	required_device<xavix_video_device> m_video;
	required_device<xavix_sound_device> m_sound;
	required_device<xavix_dma_device> m_dma;
	optional_device<superxavix_plotter_device> m_plotter;
	devcb_read8 m_cpu_phase_cb;
	devcb_read8 m_external_read_clocks_cb;
	devcb_read8 m_graphics_read_cb;
	devcb_read8 m_memory_control_cb;

	std::array<u8, 16> m_internal_arbiter_select;
	u8 m_internal_arbiter_ctrl;
	std::array<u8, 8> m_external_arbiter_select;
	u8 m_external_arbiter_ctrl;

	emu_timer *m_grant_timer;
	bool m_dispatching;
	u64 m_next_grant;
	u64 m_request_clock;
	u16 m_new_requests;
	u64 m_internal_cpu;
	u64 m_internal_last;
	u64 m_external_cpu;
	u64 m_release_end;
	u64 m_sprite_ready;
	u64 m_read_ready;
	u64 m_write_ready;
	u16 m_internal_pending;
	u16 m_external_pending;
	u16 m_internal_blocked;
	u64 m_external_last;
	std::array<u32, 4> m_request_address;
	std::array<u8, 4> m_request_bytes;
	external_transfer m_burst;
	external_transfer m_steal;

	emu_timer *m_bus_timer;
	u32 m_line_clocks;
	u32 m_sound_reads;
	u32 m_line_sound_reads;
	std::array<u8, 256> m_sound_data;
	std::array<u64, 256> m_sound_clock;
	std::array<u8, 256> m_sound_length;
	u8 m_sound_position;
	u8 m_sound_head;
	xavix_video_device::fetch_addresses m_graphics_fetches;
	u64 m_grid_start;
	u64 m_graphics_ready;
	offs_t m_graphics_address;
	u8 m_column;
	u64 m_bus_free;
	offs_t m_sample_address;
	bool m_sample_sound;
	u8 m_sample_byte;
	u32 m_tilemap_reads;
	std::array<u32, 6> m_isolated_wait;
	std::array<u32, 6> m_sustained_wait;
	u32 m_internal_phase;
	u32 m_external_phase;
	u8 m_external_arbiter_slot;
	u32 m_row_bytes;
	u32 m_external_idle;
	u8 m_internal_arbiter_slot;
	u8 m_cpu_wait_clocks;
	bool m_first_dma_byte;
	u8 m_low_dma_irq_clocks;
	u8 m_sprite_dma_phase;
	bool m_sprite_dma_requested;
};

DECLARE_DEVICE_TYPE(XAVIX_BUS, xavix_bus_device)

#endif // MAME_MACHINE_XAVIX_BUS_H
