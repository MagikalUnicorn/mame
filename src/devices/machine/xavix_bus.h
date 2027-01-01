// license:BSD-3-Clause
// copyright-holders:David Haywood, MagikalUnicorn

#ifndef MAME_MACHINE_XAVIX_BUS_H
#define MAME_MACHINE_XAVIX_BUS_H

#pragma once

#include "superxavix_deadline.h"
#include "xavix_video.h"

#include <array>
#include <optional>
#include <utility>

class superxavix_plotter_device;
class xavix_device;
class xavix_dma_device;
class xavix_sound_device;

class xavix_bus_device_base : public device_t
{
public:
	void map(address_map &map) ATTR_COLD;

protected:
	static constexpr u32 COLUMN_CLOCKS = xavix_video_device::FETCH_WIDTH * xavix_video_device::PICTURE_PIXEL_CLOCKS;

	enum : u16
	{
		WAVE = 0x001,
		ENVELOPE = 0x002,
		DISPLAY = 0x008,
		SPRITE = 0x020,
		PLOTTER = 0x100,
		DMA = 0x200
	};

	static constexpr u8 VIDEO_PRIORITY = 1;
	static constexpr u8 CPU_PRIORITY = 3;
	// CPU grants check CPU_PRIORITY directly. These masks select peripheral requests only.
	static constexpr u16 INTERNAL_PRIORITY[4] = { 0, DISPLAY | SPRITE | PLOTTER, DMA, 0 };
	static constexpr u16 EXTERNAL_PRIORITY[4] = { 0, DISPLAY, PLOTTER | DMA, 0 };

	// The two buses cycle through their priority tables independently.
	template <u32 Slots>
	struct priority_table
	{
		std::array<u8, Slots> select;
		u8 control;

		u8 gated_priority(u8 slot) const { return BIT(control, 0) ? select[slot] : 0; }
		u8 previous_priority(u8 slot) const { return select[(slot - 1) & (Slots - 1)]; }
		static void advance(u8 &slot, u32 count = 1) { slot = (slot + count) & (Slots - 1); }
	};

	xavix_bus_device_base(const machine_config &mconfig, device_type type, const char *tag, device_t *owner, u32 clock, u8 internal_control_mask);

	// device_t implementation
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

	virtual void external_arbiter_ctrl_w(u8 data);

	// Ties and unclaimed slots use the fixed priority order (low bit first).
	static u16 select_request(u16 requests, u8 mode, bool external)
	{
		u16 const preferred = requests & (external ? EXTERNAL_PRIORITY[mode] : INTERNAL_PRIORITY[mode]);
		u16 const eligible = preferred ? preferred : requests;
		return eligible & -eligible;
	}

	priority_table<16> m_internal;
	priority_table<8> m_external;

private:
	u8 internal_arbiter_select_r(offs_t offset);
	void internal_arbiter_select_w(offs_t offset, u8 data);
	u8 internal_arbiter_ctrl_r();
	void internal_arbiter_ctrl_w(u8 data);
	u8 external_arbiter_select_r(offs_t offset);
	void external_arbiter_select_w(offs_t offset, u8 data);
	u8 external_arbiter_ctrl_r();

	u8 const m_internal_control_mask;
};

class xavix_bus_device : public xavix_bus_device_base
{
public:
	xavix_bus_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock);

	void set_clients(
			required_device<xavix_device> const &cpu,
			required_device<xavix_video_device> const &video,
			required_device<xavix_sound_device> const &sound,
			required_device<xavix_dma_device> const &dma) ATTR_COLD;

	auto external_access_clocks_callback() { return m_external_access_clocks_cb.bind(); }
	auto graphics_read_callback() { return m_graphics_read_cb.bind(); }

	void fast_read_w(int state) { m_fast_read = state; }
	u8 cpu_read_clocks() const { return m_fast_read ? 2 : NORMAL_ACCESS_CLOCKS; }

	bool cpu_wait(read_or_write access) const
	{
		// A fast read fits in a shared two-clock sprite slot.
		return BIT(m_internal.control, 1)
			|| (!BIT(m_internal.control, 0) && (access == read_or_write::WRITE || !m_fast_read) && m_video->sprite_dma_active());
	}
	// Writes sample the wait input before they can start DMA.
	u8 cpu_access(u8 external_clocks, read_or_write direction, bool write_wait = false);
	void before_external_access(u8 access_clocks);
	u32 dma_read_clocks(offs_t source, bool start);
	u8 dma_completion_clocks(offs_t source);

	// What the CPU can observe before the access completes.
	struct read_sample
	{
		u8 timer_delay;
		s8 sprite_offset;
		bool dma_wait;
	};
	read_sample cpu_read_sample();
	s8 sprite_dma_counter_offset();

	u16 idle_ram_address();
	u8 undriven_r(u8 last_data, u8 access_clocks);
	u8 sample_external_r(u8 last_data);
	void sprite_dma_access();
	void sound_read(offs_t address, u8 data);
	void update_bus_demand();
	void synchronize_display();
	void update_external_timing();
	int request_sprite_row(offs_t address, u8 bytes, int start_clock);

protected:
	// device_t implementation
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

	virtual void external_arbiter_ctrl_w(u8 data) override;

private:
	static constexpr u8 NORMAL_ACCESS_CLOCKS = 3;
	static constexpr u8 WAIT_ACCESS_CLOCKS = NORMAL_ACCESS_CLOCKS + 1;
	static constexpr u32 RAM_SCAN_CLOCKS = 168;
	// The first tile grant is 36 clocks into the scan modulo 42 on NTSC.
	// Only the relative phase is known. Use the earliest matching scan.
	static constexpr u32 RAM_SCAN_START = 16;
	static constexpr u32 TILEMAP_FIRST_CLOCK = COLUMN_CLOCKS - xavix_video_device::PICTURE_PIXEL_CLOCKS;
	static constexpr u32 MIDPOINT_OFFSET = 3;
	static constexpr u32 STRIP_SETUP_CLOCKS = 5;
	static constexpr u32 SPRITE_SETUP_CLOCKS = 4;
	static constexpr u8 LOW_READ_CLOCKS = 4;
	static constexpr u8 MIN_WAIT_READ_CLOCKS = 6;

	struct sound_access
	{
		u64 clock;
		u8 length;
		u8 data;
	};

	struct cpu_transaction
	{
		u64 start;
		u8 clocks;
		u8 external_clocks;
		bool cpu_first;
		bool forced_wait;
		u8 wait = 0;

		u8 duration() const { return clocks + wait; }
		u64 grant_clock() const { return start + wait; }
	};

	struct sprite_slot
	{
		u64 start;
		bool cpu_first;
		u8 wait;
		s8 extra_grants;

		// A lost grant exposes the previous byte. With two grants the CPU
		// samples on the retry, after the first byte has transferred.
		read_sample sample() const { return { u8(extra_grants > 0 ? wait : 0), extra_grants, false }; }
	};

	struct ram_read
	{
		u64 start;
		u16 address;
		u8 length;
	};

	struct display_read
	{
		u16 start;
		u16 clocks;
	};

	struct sprite_read
	{
		offs_t address;
		u16 start;
		u8 bytes;
		u8 clocks;
	};

	struct display_queue
	{
		std::array<display_read, xavix_video_device::FETCH_COLUMNS + 1> tiles;
		std::array<sprite_read, 256> sprites;
		u8 tile_head;
		u8 tile_count;
		u8 sprite_head;
		u8 sprite_count;
		bool scanning;
	};

	// DMA always uses the full two-clock turnaround. Zero denotes an internal read.
	static constexpr u8 clocks_with_turnaround(u8 access) { return access ? access + 2 : 0; }
	static u16 ram_scan_address(u64 clock);
	static u16 tile_data_clock(u32 slot);
	u8 sprite_read_clocks(offs_t address, u8 bytes);
	void set_bus_demand(xavix_video_device::fetch_demand const &fetches);
	void set_external_demand(xavix_video_device::fetch_demand const &fetches);
	TIMER_CALLBACK_MEMBER(bus_scanline);
	cpu_transaction cpu_request(u8 external_clocks, read_or_write direction, bool write_wait) const;
	u8 arbitrate_dma(cpu_transaction const &access);
	void arbitrate_internal(cpu_transaction &access);
	static u32 clocks_to_ram_scan(u64 start);
	sprite_slot const &sprite_dma_slot(cpu_transaction const &access);
	u32 external_sprite_grants(cpu_transaction &access, bool shared);
	void arbitrate_sprite_dma(cpu_transaction &access);
	u32 display_wait(display_queue &line, u64 base, u64 now, u64 end);
	void end_scan();
	u8 external_wait(cpu_transaction const &access);
	u32 service_external_requests(u64 now, std::optional<u8> dma_access = {}, u8 launch = 0);
	u64 cpu_access_clock() const;
	bool ram_slot_busy(u64 clock, u8 slot_clocks = NORMAL_ACCESS_CLOCKS);
	int tilemap_slot(u64 clock, u32 width) const;
	void advance_column();

	required_device<xavix_device> m_cpu;
	required_device<xavix_video_device> m_video;
	required_device<xavix_sound_device> m_sound;
	required_device<xavix_dma_device> m_dma;
	devcb_read8 m_external_access_clocks_cb;
	devcb_read8 m_graphics_read_cb;

	emu_timer *m_scanline_timer;
	u8 m_internal_slot;
	u8 m_external_slot;
	u32 m_line_clocks;
	std::array<u32, 4> m_sound_reads;
	std::array<u32, 4> m_line_sound_reads;
	bool m_has_sound_reads;
	std::array<sound_access, 256> m_sound_queue;
	u8 m_sound_tail;
	u8 m_sound_head;
	xavix_video_device::fetch_addresses m_graphics_fetches;
	u64 m_grid_start;
	u64 m_graphics_ready;
	u64 m_graphics_commands;
	offs_t m_graphics_address;
	u8 m_column;
	u64 m_bus_free;
	offs_t m_sample_address;
	bool m_sample_sound;
	u8 m_sample_byte;
	u64 m_cpu_origin;
	bool m_fast_read;
	xavix_video_device::tilemap_slots m_tilemap_planes;
	u8 m_max_tilemap_planes;
	// At least 14 clocks between rows, up to one split row
	// per 168 clocks for the RAM scan, plus four rows in flight at blanking.
	std::array<ram_read, 256> m_ram_queue;
	u8 m_ram_head;
	u8 m_ram_tail;
	u32 m_isolated_wait;
	u32 m_external_busy_ratio;
	std::array<display_queue, 2> m_display;
	u8 m_display_line;
	u64 m_display_free;
	u64 m_display_ready;
	u32 m_external_phase;
	u32 m_row_clocks;
	u32 m_row_bytes;
	u32 m_external_idle;
	bool m_first_dma_byte;
	u8 m_low_dma_irq_clocks;
	u8 m_sprite_dma_phase;

	// Derived only from the access clock and priority. A mapped counter
	// read can request this slot before the CPU finishes its access.
	sprite_slot m_sprite_slot;
};

class xavix2000_bus_device : public xavix_bus_device_base
{
public:
	xavix2000_bus_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock);

	u8 cpu_read_cycles(u8 clocks);

protected:
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

private:
	u8 m_read_phase;
};

class superxavix_bus_device : public xavix_bus_device_base
{
public:
	superxavix_bus_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock);

	void set_clients(
			required_device<xavix_video_device> const &video,
			required_device<xavix_sound_device> const &sound,
			required_device<xavix_dma_device> const &dma,
			required_device<superxavix_plotter_device> const &plotter) ATTR_COLD;
	template <typename... T> void set_update_callback(T &&... args) { m_update_cb.set(std::forward<T>(args)...); }
	template <typename... T> void set_clock_callback(T &&... args) { m_clock_cb.set(std::forward<T>(args)...); }
	template <typename... T> void set_memory_control_callback(T &&... args) { m_memory_control_cb.set(std::forward<T>(args)...); }

	void schedule_bus();
	bool cpu_internal_grant(u64 now);
	bool cpu_internal_block_grant(u32 accesses, u32 clocks);
	s32 cpu_external_grant(bool write, u32 clocks, u32 first, u64 now);
	u32 cpu_burst_clocks(u32 sequential, u32 first, u32 &data_clocks);
	void sound_request(bool envelope, u32 address);
	void dma_request();
	void sprite_dma_request();

	// Peripheral scheduling
	superxavix_deadline next_update() const { return { m_next_grant, m_update_order }; }
	void internal_update(u64 now);

protected:
	// device_t implementation
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

	virtual void external_arbiter_ctrl_w(u8 data) override;

private:
	struct grant_state
	{
		u64 last;
		u8 slot;
		u8 display_clocks;

		// Back-to-back grants see the slot preceding the last acknowledgement.
		template <u32 Slots>
		u8 priority(priority_table<Slots> const &table, u64 cycle) const
		{
			return table.select[(slot - (cycle == last + 1)) & (Slots - 1)];
		}

		u32 display_wait(u64 cycle) const
		{
			u32 const phase = cycle & (COLUMN_CLOCKS - 1);
			return phase < display_clocks ? display_clocks - phase : 0;
		}
	};

	struct external_transfer
	{
		u64 ready;
		u32 address;
		u16 client;
		u8 remaining;
		u8 control;
	};

	TIMER_CALLBACK_MEMBER(bus_scanline);
	TIMER_CALLBACK_MEMBER(bus_tick);
	u64 current_clock() const;
	bool grant_pending() const { return m_update_order || m_grant_timer->enabled(); }
	u16 pending_requests(u16 pending, u64 cycle) const;
	u16 internal_requests(u64 cycle) const;
	u16 external_requests(u64 cycle) const;
	void begin_transfer(external_transfer &transfer, u16 client, u64 cycle);
	u8 steal_cycle(u64 cycle);
	void complete_transfer(external_transfer &transfer, u64 cycle);
	void service_external(u64 cycle);
	void arm_bus(u64 now);
	void complete_sound_access(u16 client);

	required_device<superxavix_video_device> m_video;
	required_device<xavix_sound_device> m_sound;
	required_device<xavix_dma_device> m_dma;
	required_device<superxavix_plotter_device> m_plotter;
	device_delegate<u8 (offs_t)> m_memory_control_cb;
	device_delegate<u64 (u64)> m_update_cb;
	device_delegate<u64 (device_t const &)> m_clock_cb;

	emu_timer *m_scanline_timer;
	emu_timer *m_grant_timer;
	grant_state m_internal_grant;
	grant_state m_external_grant;
	u64 m_update_order;
	bool m_dispatching;
	u64 m_next_grant;
	u64 m_request_clock;
	u16 m_new_requests;
	u64 m_internal_cpu;
	u64 m_external_cpu;
	u64 m_release_end;
	u64 m_sprite_dma_ready;
	u64 m_read_ready;
	u64 m_write_ready;
	u16 m_internal_pending;
	u16 m_external_pending;
	u16 m_internal_blocked;
	std::array<u32, 2> m_sound_address;
	external_transfer m_burst;
	external_transfer m_steal;
};

DECLARE_DEVICE_TYPE(XAVIX_BUS, xavix_bus_device)
DECLARE_DEVICE_TYPE(XAVIX2000_BUS, xavix2000_bus_device)
DECLARE_DEVICE_TYPE(SUPERXAVIX_BUS, superxavix_bus_device)

#endif // MAME_MACHINE_XAVIX_BUS_H
