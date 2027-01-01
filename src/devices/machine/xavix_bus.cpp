// license:BSD-3-Clause
// copyright-holders:David Haywood, MagikalUnicorn
/***************************************************************************

    XaviX internal and external bus arbitration. The two priority tables
    advance independently. A CPU read from cartridge ROM leaves the internal
    bus available for sprite DMA.

    Original XaviX timing is inferred from transfer counts on hardware.
    CPU reads compete with tile and sprite fetches on the external bus.
    External sound traffic is estimated from the previous scanline.
    Direct waves and envelopes share work RAM with the CPU.

***************************************************************************/

#include "emu.h"
#include "xavix_bus.h"

#include "xavix_clock.h"
#include "xavix_dma.h"
#include "xavix_sound.h"

#include "cpu/m6502/xavix.h"
#include "cpu/m6502/xavix_bus_timing.h"

#include <algorithm>
#include <bit>
#include <limits>
#include <utility>

#define VERBOSE 0
#include "logmacro.h"

DEFINE_DEVICE_TYPE(XAVIX_BUS, xavix_bus_device, "xavix_bus", "XaviX Bus Arbitration Controller")

xavix_bus_device_base::xavix_bus_device_base(const machine_config &mconfig, device_type type, const char *tag, device_t *owner, u32 clock, u8 internal_control_mask)
	: device_t(mconfig, type, tag, owner, clock)
	, m_internal_control_mask(internal_control_mask)
{
}

void xavix_bus_device_base::map(address_map &map)
{
	map(0x00, 0x0f).rw(FUNC(xavix_bus_device_base::internal_arbiter_select_r), FUNC(xavix_bus_device_base::internal_arbiter_select_w));
	map(0x10, 0x10).rw(FUNC(xavix_bus_device_base::internal_arbiter_ctrl_r), FUNC(xavix_bus_device_base::internal_arbiter_ctrl_w));
	map(0x80, 0x87).rw(FUNC(xavix_bus_device_base::external_arbiter_select_r), FUNC(xavix_bus_device_base::external_arbiter_select_w));
	map(0x88, 0x88).rw(FUNC(xavix_bus_device_base::external_arbiter_ctrl_r), FUNC(xavix_bus_device_base::external_arbiter_ctrl_w));
}

void xavix_bus_device_base::device_start()
{
	save_item(NAME(m_internal.select));
	save_item(NAME(m_internal.control));
	save_item(NAME(m_external.select));
	save_item(NAME(m_external.control));
}

void xavix_bus_device_base::device_reset()
{
	m_internal = {};
	m_external = {};
}

//-------------------------------------------------
//  Priority tables and control
//-------------------------------------------------

u8 xavix_bus_device_base::internal_arbiter_select_r(offs_t offset)
{
	return m_internal.select[offset];
}

void xavix_bus_device_base::internal_arbiter_select_w(offs_t offset, u8 data)
{
	m_internal.select[offset] = data & 0x03;
}

u8 xavix_bus_device_base::internal_arbiter_ctrl_r()
{
	return m_internal.control;
}

void xavix_bus_device_base::internal_arbiter_ctrl_w(u8 data)
{
	LOG("%s: internal_arbiter_ctrl_w %02x\n", machine().describe_context(), data);
	m_internal.control = data & m_internal_control_mask;
}

u8 xavix_bus_device_base::external_arbiter_select_r(offs_t offset)
{
	return m_external.select[offset];
}

void xavix_bus_device_base::external_arbiter_select_w(offs_t offset, u8 data)
{
	m_external.select[offset] = data & 0x03;
}

u8 xavix_bus_device_base::external_arbiter_ctrl_r()
{
	return m_external.control;
}

void xavix_bus_device_base::external_arbiter_ctrl_w(u8 data)
{
	m_external.control = data & 0x03;
}

//-------------------------------------------------
//  Original XaviX bus
//-------------------------------------------------

xavix_bus_device::xavix_bus_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock)
	: xavix_bus_device_base(mconfig, XAVIX_BUS, tag, owner, clock, 0x03)
	, m_cpu(*this, finder_base::DUMMY_TAG)
	, m_video(*this, finder_base::DUMMY_TAG)
	, m_sound(*this, finder_base::DUMMY_TAG)
	, m_dma(*this, finder_base::DUMMY_TAG)
	, m_external_access_clocks_cb(*this, 0)
	, m_graphics_read_cb(*this, 0xff)
	, m_scanline_timer(nullptr)
	, m_sprite_slot{ ~u64(0), false, 0, 0 }
{
}

void xavix_bus_device::set_clients(
		required_device<xavix_device> const &cpu,
		required_device<xavix_video_device> const &video,
		required_device<xavix_sound_device> const &sound,
		required_device<xavix_dma_device> const &dma)
{
	m_cpu.set_tag(cpu);
	m_video.set_tag(video);
	m_sound.set_tag(sound);
	m_dma.set_tag(dma);
}

void xavix_bus_device::device_start()
{
	xavix_bus_device_base::device_start();

	m_scanline_timer = timer_alloc(FUNC(xavix_bus_device::bus_scanline), this);

	save_item(NAME(m_fast_read));
	save_item(NAME(m_internal_slot));
	save_item(NAME(m_external_slot));
	save_item(NAME(m_line_clocks));
	save_item(NAME(m_sound_reads));
	save_item(NAME(m_has_sound_reads));
	save_item(NAME(m_line_sound_reads));
	save_item(STRUCT_MEMBER(m_sound_queue, clock));
	save_item(STRUCT_MEMBER(m_sound_queue, length));
	save_item(STRUCT_MEMBER(m_sound_queue, data));
	save_item(NAME(m_sound_tail));
	save_item(NAME(m_sound_head));
	save_item(STRUCT_MEMBER(m_graphics_fetches, first));
	save_item(STRUCT_MEMBER(m_graphics_fetches, last));
	save_item(STRUCT_MEMBER(m_graphics_fetches, header_end));
	save_item(STRUCT_MEMBER(m_graphics_fetches, commands));
	save_item(NAME(m_graphics_commands));
	save_item(NAME(m_grid_start));
	save_item(NAME(m_graphics_ready));
	save_item(NAME(m_graphics_address));
	save_item(NAME(m_column));
	save_item(NAME(m_bus_free));
	save_item(NAME(m_sample_address));
	save_item(NAME(m_sample_sound));
	save_item(NAME(m_sample_byte));
	save_item(NAME(m_cpu_origin));
	save_item(NAME(m_tilemap_planes));
	save_item(NAME(m_max_tilemap_planes));
	save_item(STRUCT_MEMBER(m_ram_queue, start));
	save_item(STRUCT_MEMBER(m_ram_queue, address));
	save_item(STRUCT_MEMBER(m_ram_queue, length));
	save_item(NAME(m_ram_head));
	save_item(NAME(m_ram_tail));
	save_item(NAME(m_isolated_wait));
	save_item(NAME(m_external_busy_ratio));
	for (u32 i = 0; i < m_display.size(); ++i)
	{
		auto &line = m_display[i];
		save_item(STRUCT_MEMBER(line.tiles, start), i);
		save_item(STRUCT_MEMBER(line.tiles, clocks), i);
		save_item(STRUCT_MEMBER(line.sprites, address), i);
		save_item(STRUCT_MEMBER(line.sprites, start), i);
		save_item(STRUCT_MEMBER(line.sprites, bytes), i);
		save_item(STRUCT_MEMBER(line.sprites, clocks), i);
		save_item(NAME(line.tile_head), i);
		save_item(NAME(line.tile_count), i);
		save_item(NAME(line.sprite_head), i);
		save_item(NAME(line.sprite_count), i);
		save_item(NAME(line.scanning), i);
	}
	save_item(NAME(m_display_line));
	save_item(NAME(m_display_free));
	save_item(NAME(m_display_ready));
	save_item(NAME(m_external_phase));
	save_item(NAME(m_row_clocks));
	save_item(NAME(m_row_bytes));
	save_item(NAME(m_external_idle));
	save_item(NAME(m_first_dma_byte));
	save_item(NAME(m_low_dma_irq_clocks));
	save_item(NAME(m_sprite_dma_phase));
}

void xavix_bus_device::device_reset()
{
	xavix_bus_device_base::device_reset();

	m_fast_read = false;
	m_internal_slot = 0;
	m_external_slot = 0;
	m_sound_reads.fill(0);
	m_line_sound_reads.fill(0);
	m_has_sound_reads = false;
	m_sound_queue.fill({});
	m_sound_tail = 0;
	m_sound_head = 0;
	m_graphics_fetches = {};
	m_grid_start = 0;
	m_graphics_ready = 0;
	m_graphics_commands = 0;
	m_graphics_address = 0;
	m_column = 0;
	m_bus_free = 0;
	m_sample_address = 0;
	m_sample_sound = false;
	m_sample_byte = 0;
	m_cpu_origin = xavix_clock(*this).now();
	m_tilemap_planes.fill(0);
	m_max_tilemap_planes = 0;
	m_ram_queue.fill({});
	m_ram_head = 0;
	m_ram_tail = 0;
	m_isolated_wait = 0;
	m_external_busy_ratio = 0;
	m_display = {};
	m_display_line = 0;
	m_display_free = 0;
	m_display_ready = 0;
	m_external_phase = 0;
	m_row_clocks = 0;
	m_row_bytes = 0;
	m_first_dma_byte = false;
	m_low_dma_irq_clocks = NORMAL_ACCESS_CLOCKS;
	m_sprite_dma_phase = 0;
	screen_device &screen = m_video->screen();
	m_line_clocks = xavix_clock(*this).rounded_master_clocks(screen.scan_period());
	m_external_idle = m_line_clocks;
	m_scanline_timer->adjust(screen.time_until_pos((screen.vpos() + 1) % screen.height()), 0, screen.scan_period());
	m_dma->external_release_w(0);
}

void xavix_bus_device::external_arbiter_ctrl_w(u8 data)
{
	xavix_bus_device_base::external_arbiter_ctrl_w(data);
	m_dma->external_release_w(BIT(data, 1));
}

//-------------------------------------------------
//  Original XaviX scanline demand
//-------------------------------------------------

void xavix_bus_device::sound_read(offs_t address, u8 data)
{
	m_sound_queue[m_sound_tail] = { m_sound->sample_bus_clock(), m_external_access_clocks_cb(address), data };
	++m_sound_tail;
	if (m_sound_head == m_sound_tail)
		++m_sound_head;
	++m_sound_reads[BIT(address, 22, 2)];
}

TIMER_CALLBACK_MEMBER(xavix_bus_device::bus_scanline)
{
	// Use the last line's sample and envelope reads, including muted voices.
	m_sound->synchronize();
	m_line_sound_reads = std::exchange(m_sound_reads, {});
	u64 const start = xavix_clock(*this).now();
	if (m_display[m_display_line].scanning)
	{
		display_wait(m_display[m_display_line], m_grid_start, start, m_grid_start + m_line_clocks);
		end_scan();
	}

	// The sprite scanner and periodic RAM reads share the master clock.
	// Rounding each scanline timestamp can move them a clock apart.
	m_grid_start = m_grid_start ? m_grid_start + m_line_clocks : start + m_video->fetch_origin();
	// Keep total_cycles() relative to machine time across resets and suspension.
	m_cpu_origin = xavix_clock(*this).rounded_master_clocks(m_cpu->local_time()) - m_cpu->total_cycles();
	while (m_sound_head != m_sound_tail && m_sound_queue[m_sound_head].clock < start)
		++m_sound_head;
	m_column = 0;
	m_graphics_address = 0;
	m_sample_address = 0;
	m_sample_sound = false;

	// A long queue can spill into blanking. Keep any unfinished sprite reads.
	while ((m_ram_head != m_ram_tail) && (m_ram_queue[m_ram_head].start + m_ram_queue[m_ram_head].length <= start))
		++m_ram_head;

	// The timer can run before the new fetch grid starts. Retain the
	// preceding line for reads in the intervening part of blanking.
	m_display_line ^= 1;
	auto &line = m_display[m_display_line];
	line.tile_head = line.tile_count = 0;
	line.sprite_head = line.sprite_count = 0;
	line.scanning = false;
	auto const fetches = m_video->begin_scanline(m_line_clocks);
	set_bus_demand(fetches);
	if (line.tile_count && line.sprite_count && !fetches.internal_sprites)
	{
		// When tiles and sprites compete, release scanner slots on actual
		// grants. RAM reads must already be queued for internal accesses.
		line.sprite_count = 0;
		line.scanning = true;
		m_video->start_sprite_requests();
	}
}

u8 xavix_bus_device::sprite_read_clocks(offs_t address, u8 bytes)
{
	// Byte-addressed rows can straddle two timing areas or the internal bus.
	u32 const remaining = 0x8000 - (address & 0x7fff);
	u8 const access = m_external_access_clocks_cb(address);
	if (bytes <= remaining)
		return bytes * access;

	return remaining * access + (bytes - remaining) * m_external_access_clocks_cb(address + remaining);
}

int xavix_bus_device::request_sprite_row(offs_t address, u8 bytes, int start_clock)
{
	if (u8 const clocks = sprite_read_clocks(address, bytes))
	{
		// The scanner can launch the same sprite row more than once.
		auto &line = m_display[m_display_line];
		line.sprites[line.sprite_count++] = { address, u16(start_clock), bytes, clocks };
		return line.scanning ? 0 : SPRITE_SETUP_CLOCKS + clocks;
	}

	if ((address & 0x7fff) < 0x4000)
	{
		// RAM transfers start about four pixels before the raster
		// comparison point. The initial scan phase is unknown.
		u64 const first = m_grid_start - 4 * xavix_video_device::PICTURE_PIXEL_CLOCKS + start_clock;
		u16 const base = address & 0x3fff;
		u8 const clocks = 2 * std::min<int>(bytes, 0x4000 - base);
		// A periodic RAM scan during a sprite transfer delays the next
		// byte by one clock. Finish any byte already in progress.
		u32 const gap = (RAM_SCAN_START + RAM_SCAN_CLOCKS - first % RAM_SCAN_CLOCKS) % RAM_SCAN_CLOCKS;
		u32 const prefix = (gap + 1) & ~1U;
		if (prefix < clocks)
		{
			if (prefix)
			{
				m_ram_queue[m_ram_tail++] = { first, base, u8(prefix) };
				assert(m_ram_head != m_ram_tail);
			}
			m_ram_queue[m_ram_tail++] = { first + prefix + 1, u16(base + prefix / 2), u8(clocks - prefix) };
		}
		else
		{
			m_ram_queue[m_ram_tail++] = { first, base, clocks };
		}
		assert(m_ram_head != m_ram_tail);
	}
	return 3 + bytes * 2;
}

void xavix_bus_device::update_bus_demand()
{
	// Layer enables can change part way through a line. Count requests even
	// when the host skips drawing the field.
	set_bus_demand(m_video->scanline_fetches());
}

void xavix_bus_device::set_bus_demand(xavix_video_device::fetch_demand const &fetches)
{
	m_tilemap_planes = fetches.planes;
	m_max_tilemap_planes = *std::max_element(m_tilemap_planes.begin(), m_tilemap_planes.end());
	set_external_demand(fetches);
	m_graphics_fetches = xavix_video_device::fetch_slot(m_column).next_row ? m_video->scanline_fetches(1).graphics : fetches.graphics;
	m_graphics_address = 0;
	m_graphics_commands = 0;
}

void xavix_bus_device::synchronize_display()
{
	// Only transfers granted before a timing write keep the old rate.
	u64 const now = xavix_clock(*this).now();
	display_wait(m_display[m_display_line], m_grid_start, now, std::min(now, m_grid_start + m_line_clocks));
}

void xavix_bus_device::update_external_timing()
{
	auto &line = m_display[m_display_line];
	for (u32 i = line.sprite_head; i < line.sprite_count; ++i)
	{
		auto &row = line.sprites[i];
		row.clocks = sprite_read_clocks(row.address, row.bytes);
	}
	if (m_row_bytes || line.sprite_count || m_has_sound_reads)
	{
		// A tile already requested may still be waiting behind a sprite.
		u8 const head = line.tile_head;
		set_external_demand(m_video->scanline_fetches());
		line.tile_head = std::min(head, line.tile_count);
	}
}

// CPU and DMA share the same tile schedule. The closing fetch of
// column zero starts three clocks after the last column.
u16 xavix_bus_device::tile_data_clock(u32 slot)
{
	constexpr u32 midpoint = xavix_video_device::FETCH_MIDPOINT;
	u32 const column = slot < midpoint ? slot + 1 : slot;
	return column * COLUMN_CLOCKS + (slot == midpoint ? MIDPOINT_OFFSET : 0);
}

void xavix_bus_device::set_external_demand(xavix_video_device::fetch_demand const &fetches)
{
	// A cartridge can run code from one area while displaying graphics
	// from the other. Charge the fetches at their own programmed rate.
	u32 first = 0, occupied = 0, residual = 0, sound_clocks = 0;
	bool has_headers = false;
	u32 tiles = 0, tile_bytes = 0, tile_clocks = 0;
	u32 sprites = 0, sprite_bytes = 0, sprite_clocks = 0;
	u32 extra_sprite_clocks = 0;
	std::array<u16, xavix_video_device::FETCH_COLUMNS + 1> lengths{};
	for (u32 i = 0; i < fetches.external.size(); ++i)
	{
		auto const &region = fetches.external[i];
		// A single-byte sprite row costs about three single-byte tile reads.
		u32 const singles = m_line_sound_reads[i] + region.header_bytes;
		u32 const reads = singles + region.tile_bytes + region.sprite_bytes + 2 * region.sprite_rows;
		if (!reads)
			continue;

		u32 const length = m_external_access_clocks_cb((i << 22) | 0x8000);
		u32 const clocks = length * reads;
		sound_clocks += length * m_line_sound_reads[i];
		occupied += clocks;
		residual += clocks * (length + 1);
		first += singles + region.tile_rows + 3 * region.sprite_rows;
		tiles += region.tile_rows;
		sprites += region.sprite_rows;
		tile_clocks += length * region.tile_bytes;
		if (region.tile_bytes)
		{
			for (u64 mask = fetches.tile_start_mask; mask; mask &= mask - 1)
			{
				int const slot = std::countr_zero(mask);
				lengths[slot] += length * region.tile_lengths[slot];
			}
		}
		sprite_clocks += length * region.sprite_bytes;
		extra_sprite_clocks += length * (region.sprite_bytes - region.sprite_rows);
		tile_bytes += region.tile_bytes;
		sprite_bytes += region.sprite_bytes;
		if (region.header_bytes)
			has_headers = true;
	}
	m_row_bytes = std::max({ has_headers ? 1U : 0U, tile_bytes / std::max(1U, tiles), sprite_bytes / std::max(1U, sprites) });
	m_row_clocks = std::max(tile_clocks / std::max(1U, tiles), sprite_clocks / std::max(1U, sprites));

	// An isolated read sees the remaining part of the transfer in progress.
	m_isolated_wait = (u64(residual) << 15) / std::max(occupied, m_line_clocks);
	// Cache the ratio of occupied to free clocks in 16.16 format.
	// Limit this estimate to twelve times the unstalled access time.
	auto const busy_ratio = [] (u32 clocks, u32 period)
	{
		constexpr u32 limit = 12;
		clocks = std::min(clocks, period * (limit - 1) / limit);
		return (clocks << 16) / (period - clocks);
	};

	m_has_sound_reads = sound_clocks != 0;
	auto &line = m_display[m_display_line];
	line.tile_count = 0;
	// Short-row tests with sprites, sound or programmed priority still
	// favour the combined demand estimate over individual grants.
	bool const wide = fetches.map_reads_16 && !fetches.map_reads_8;
	bool const plain = !fetches.map_reads_16 && !sprites && !line.sprite_count && !sound_clocks && !BIT(m_external.control, 0);
	if (tiles && !has_headers && (wide || plain)
			&& (tiles == u32(std::popcount(fetches.tile_start_mask))))
	{
		for (u32 slot = 0; slot < lengths.size(); ++slot)
		{
			if (lengths[slot])
				line.tiles[line.tile_count++] = { tile_data_clock(slot), lengths[slot] };
		}
	}
	line.tile_head = 0;
	if (line.tile_count)
	{
		u64 const now = xavix_clock(*this).now();
		u64 const elapsed = now - std::min(m_grid_start, now);
		while ((line.tile_head < line.tile_count) && (line.tiles[line.tile_head].start < elapsed))
			++line.tile_head;
	}
	if (line.tile_count || (!tiles && !has_headers && line.sprite_count))
	{
		m_external_busy_ratio = busy_ratio(sound_clocks, m_line_clocks);
		return;
	}

	// Overlapping tile maps and inline commands still use aggregate timing.
	end_scan();
	line.sprite_head = line.sprite_count = 0;
	u32 const queued = 2 * first * std::min(occupied, m_line_clocks) / m_line_clocks;
	u32 busy = occupied - extra_sprite_clocks;
	busy = busy - std::min(busy, 2 * first) + queued;
	if (extra_sprite_clocks && (busy < m_line_clocks))
	{
		// At low load each additional sprite byte delays the CPU about
		// four times as much as a tile byte. Overlap limits this at high load.
		u32 const free = m_line_clocks - busy;
		busy += 4 * extra_sprite_clocks * free / (free + 4 * sprite_clocks);
	}
	m_external_busy_ratio = busy_ratio(busy, m_line_clocks);
}

//-------------------------------------------------
//  External bus
//-------------------------------------------------

u8 xavix_bus_device::sample_external_r(u8 last_data)
{
	if (m_sample_address)
	{
		auto const dis = machine().disable_side_effects();
		return m_graphics_read_cb(m_sample_address);
	}
	return m_sample_sound ? m_sample_byte : last_data;
}

u8 xavix_bus_device::undriven_r(u8 last_data, u8 access_clocks)
{
	// An unselected read can see a display fetch between CPU accesses.
	// Passive reads include the graphics lookup itself. DMA already
	// advances the queue to its next grant, potentially ahead of the CPU.
	if (machine().side_effects_disabled() || m_dma->active() || !m_external_idle)
		return last_data;

	u64 const now = xavix_clock(*this).now();
	service_external_requests(now);
	u8 const data = m_bus_free + m_external_idle > now ? sample_external_r(last_data) : last_data;
	if (access_clocks)
	{
		// An unselected CPU read still occupies the bus. Leave requests
		// issued during it queued for the next grant.
		m_bus_free = std::max(m_bus_free, now + access_clocks);
		m_sample_address = 0;
		m_sample_sound = false;
	}
	return data;
}

u32 xavix_bus_device::service_external_requests(u64 now, std::optional<u8> dma_access, u8 launch)
{
	// A CPU sample observes earlier requests without joining the queue.
	// DMA requests a grant even for a low source (zero external clocks).
	u64 const issue = now + launch;
	u64 grant = std::max(issue, m_bus_free);
	u8 const priority = m_external.gated_priority(m_external_slot);
	if (dma_access)
		m_external.advance(m_external_slot);

	for (;;)
	{
		u64 graphics = ~u64(0);
		offs_t address = 0;
		u32 index = 0;
		while (m_column <= xavix_video_device::FETCH_COLUMNS)
		{
			u64 const slot = m_grid_start + tile_data_clock(m_column);
			if (!dma_access && slot >= now)
				break;
			index = xavix_video_device::fetch_slot(m_column).column;
			if (!m_graphics_address && !m_graphics_commands)
			{
				m_graphics_address = m_graphics_fetches[index].first;
				m_graphics_commands = m_graphics_fetches[index].commands;
			}
			if (m_graphics_address || m_graphics_commands)
			{
				graphics = std::max(m_graphics_ready, slot);
				address = m_graphics_commands
						? (m_graphics_fetches[index].header_end - std::bit_width(m_graphics_commands)) & 0x07ffffff
						: m_graphics_address;
				break;
			}
			advance_column();
		}

		// Service older requests first. Once the bus is busy, sound can
		// contend with a queued graphics read. DMA joins at its issue time.
		u64 const sound = m_has_sound_reads && (m_sound_head != m_sound_tail) ? m_sound_queue[m_sound_head].clock : ~u64(0);
		u64 const next = std::min(graphics, sound);
		if (!dma_access && std::max(next, m_bus_free) >= now)
			return 0;

		u16 client = DMA;
		if (next <= grant)
		{
			u16 requests = sound < graphics ? WAVE : DISPLAY;
			if (sound <= m_bus_free)
				requests |= WAVE;
			if (next >= issue)
				requests |= DMA;
			client = select_request(requests, priority, true);
		}
		if (client == DMA)
		{
			assert(dma_access);
			u8 const access_clocks = *dma_access;
			// Replaying earlier display and sound requests must not replace
			// a byte driven more recently by the CPU.
			if (launch && !access_clocks && (m_bus_free + m_external_idle <= now))
			{
				m_sample_address = 0;
				m_sample_sound = false;
			}

			// A low-source read leaves the address undriven. It can see
			// the first byte of a burst beginning on the following clock.
			if (!access_clocks && graphics <= sound && graphics == grant + 1)
				m_sample_address = address;
			if (access_clocks)
				m_bus_free = grant + access_clocks;
			return grant - issue;
		}

		if (client == WAVE)
		{
			m_sample_sound = true;
			m_sample_address = 0;
			m_sample_byte = m_sound_queue[m_sound_head].data;
			m_bus_free = std::max(m_bus_free, sound) + m_sound_queue[m_sound_head++].length;
		}
		else if (client == DISPLAY)
		{
			if (m_graphics_commands)
			{
				// DMA can sample individual commands. Estimate two clocks
				// between pairs of reads and four before the pixel data.
				m_graphics_commands ^= std::bit_floor(m_graphics_commands);
				m_sample_address = address;
				m_bus_free = std::max(m_bus_free, graphics) + m_external_access_clocks_cb(address);
				int const fetched = std::popcount(m_graphics_fetches[index].commands ^ m_graphics_commands);
				m_graphics_ready = m_bus_free + (m_graphics_commands ? (BIT(fetched, 0) ? 0 : 2) : 4);
				if (!m_graphics_commands && !m_graphics_address)
					advance_column();
			}
			else
			{
				// Consecutive bytes in a strip have the same request time.
				// The CPU can sample part way through the strip. Batch
				// bytes only for a DMA grant and stop for competing sound.
				u64 const start = std::max(m_bus_free, graphics);
				offs_t const last = m_graphics_fetches[index].last;
				u32 const length = m_external_access_clocks_cb(m_graphics_address);
				u32 count = std::min(last, m_graphics_address | 0x7fffU) - m_graphics_address + 1;
				if (!dma_access || (priority != VIDEO_PRIORITY && sound < start + count * length))
					count = 1;
				m_bus_free = start + count * length;
				m_graphics_address += count;
				m_sample_address = m_graphics_address - 1;
				if (m_sample_address == last)
				{
					// Inline commands already account for strip setup.
					m_graphics_ready = m_bus_free + (m_graphics_fetches[index].commands ? 0 : STRIP_SETUP_CLOCKS);
					advance_column();
				}
			}
		}
		grant = std::max(issue, m_bus_free);
	}
}

void xavix_bus_device::advance_column()
{
	m_graphics_address = 0;
	if (++m_column == xavix_video_device::FETCH_MIDPOINT + 1)
		m_graphics_fetches = m_video->scanline_fetches(1).graphics;
}

void xavix_bus_device::before_external_access(u8 access_clocks)
{
	auto const transfer = m_dma->pending_transfer();
	if (!transfer || !transfer->reading)
		return;

	// At setting 2 the CPU samples the previous byte. If the DMA read
	// is already on the bus, latch it before the CPU replaces that byte.
	u8 const source = m_external_access_clocks_cb(transfer->source);
	if (source && (access_clocks == 2 || source == 2)
			&& transfer->clocks < clocks_with_turnaround(source))
		m_dma->latch_source();
}

void xavix_bus_device::end_scan()
{
	auto &line = m_display[m_display_line];
	if (line.scanning)
	{
		line.scanning = false;
		if (line.sprite_head < line.sprite_count)
		{
			auto const &row = line.sprites[line.sprite_head];
			m_video->grant_sprite_row(row.start, row.clocks + SPRITE_SETUP_CLOCKS);
		}
	}
}

u32 xavix_bus_device::display_wait(display_queue &line, u64 base, u64 now, u64 end)
{
	while ((line.tile_head < line.tile_count) || (line.sprite_head < line.sprite_count))
	{
		// The display wins a simultaneous request. A CPU data phase
		// delays the display, but its two turnaround clocks are free.
		u32 const tile = (line.tile_head < line.tile_count) ? line.tiles[line.tile_head].start : m_line_clocks;
		u32 const sprite = (line.sprite_head < line.sprite_count) ? line.sprites[line.sprite_head].start : m_line_clocks;
		u64 const due = base + std::min(tile, sprite);
		if (now < due)
			break;

		u64 const release = std::max(due, m_display_free);
		u64 const start = std::max(release, m_display_ready);

		// The CPU can use the bus while the next display read is still being set up.
		if ((start >= end) || (start > now + 1))
			break;

		// A sprite can precede a tile until the next column is due.
		// Measured burst times favour giving the last tile priority
		// as soon as it is due. Sample at bus release, before setup.
		u32 const deadline = (line.tile_head + 1 < line.tile_count) ? line.tiles[line.tile_head + 1].start : tile;
		if ((base + tile <= start) && ((base + sprite > start) || (base + deadline <= release)))
		{
			m_display_free = start + line.tiles[line.tile_head++].clocks;
			m_display_ready = m_display_free + STRIP_SETUP_CLOCKS;
		}
		else
		{
			auto const &row = line.sprites[line.sprite_head++];
			m_display_free = start + row.clocks;
			m_display_ready = m_display_free + SPRITE_SETUP_CLOCKS;
			if (line.scanning)
				m_video->grant_sprite_row(start - base, row.clocks + SPRITE_SETUP_CLOCKS);
		}
		if (now <= m_display_free + 2)
			break;
	}
	return m_display_free > now ? m_display_free - now : 0;
}

u8 xavix_bus_device::external_wait(cpu_transaction const &access)
{
	u8 const priority = m_external.gated_priority(m_external_slot);
	m_external.advance(m_external_slot);
	if (access.external_clocks < 3)
		return 0;

	u64 const now = access.start;
	u8 const clocks = access.clocks;

	u32 const idle = m_external_idle;
	u32 const isolated = m_isolated_wait;
	u32 wait = clocks * m_external_busy_ratio;
	// A granted tile row can occupy the bus for 16 reads of eight
	// clocks each, even when the CPU reads from a faster area.
	u32 const limit = u32(std::numeric_limits<u8>::max() - clocks) << 16;
	bool const previous = now < m_grid_start;
	auto &line = m_display[previous ? (m_display_line ^ 1) : m_display_line];
	if (line.tile_count || line.sprite_count)
	{
		u64 const base = previous ? m_grid_start - m_line_clocks : m_grid_start;
		wait = std::min(wait + (display_wait(line, base, now, base + m_line_clocks) << 16), limit);
	}
	else if (idle)
	{
		u32 const elapsed = m_row_clocks + clocks + idle;
		if (m_row_bytes <= 1)
			wait = isolated;
		else if (elapsed < COLUMN_CLOCKS)
			wait = std::min(wait, isolated + ((COLUMN_CLOCKS - elapsed) << 16));
	}

	// The priority extremes favour the CPU or the display when both
	// request the bus during a multi-byte transfer.
	if (m_row_bytes > 1)
	{
		if (priority == CPU_PRIORITY)
			wait = std::min(wait, idle ? isolated : 2 * isolated);
		else if (priority == VIDEO_PRIORITY)
			wait = std::min(wait + 2 * isolated, limit);
	}

	m_external_phase += wait;
	u8 const delay = m_external_phase >> 16;
	m_external_phase &= 0xffff;
	return delay;
}

//-------------------------------------------------
//  General DMA grants
//-------------------------------------------------

u32 xavix_bus_device::dma_read_clocks(offs_t source, bool start)
{
	// With $7810 bit 1 set, allow one turnaround clock between
	// reads and at least two four-clock CPU cycles per byte.
	u8 const access = m_external_access_clocks_cb(source);
	u8 const clocks = clocks_with_turnaround(access);
	u8 launch = 2;
	u32 read = clocks ? clocks : LOW_READ_CLOCKS;
	if (BIT(m_internal.control, 1))
	{
		// The first read already includes the wait-state turnaround.
		launch = 0;
		read = std::max<u8>(MIN_WAIT_READ_CLOCKS, clocks + 1);
	}
	else if (m_video->sprite_dma_active() && (m_internal.gated_priority(m_internal_slot) != CPU_PRIORITY))
	{
		// The start write shares a slot with sprite DMA. Subsequent
		// destination writes occupy alternate clocks.
		++launch;
		read += BIT(read, 0);
	}

	m_first_dma_byte = start;
	if (start)
	{
		read += launch;

		// On low-source transfers the last byte is visible before Done and IRQ.
		m_low_dma_irq_clocks = BIT(m_internal.control, 1) ? 1 : NORMAL_ACCESS_CLOCKS;
	}

	// A single tile byte fits in the turnaround between DMA reads.
	// A low source samples the bus without driving an address.
	if (m_row_bytes > (clocks ? 1 : 0) || m_has_sound_reads)
	{
		if (m_has_sound_reads)
			m_sound->synchronize();
		read += service_external_requests(xavix_clock(*this).now(), access, start ? launch : 0);
	}
	return read;
}

u8 xavix_bus_device::dma_completion_clocks(offs_t source)
{
	return m_external_access_clocks_cb(source) ? 2 : m_low_dma_irq_clocks;
}

//-------------------------------------------------
//  CPU requests and read sampling
//-------------------------------------------------

inline ATTR_FORCE_INLINE auto xavix_bus_device::cpu_request(u8 external_clocks, read_or_write direction, bool write_wait) const -> cpu_transaction
{
	// $7ff9 bit 1 shortens CPU reads, including instruction fetches.
	// External accesses replace one internal clock with the programmed length.
	u8 const clocks = direction == read_or_write::READ ? cpu_read_clocks() : NORMAL_ACCESS_CLOCKS;
	return {
		cpu_access_clock(),
		u8(external_clocks ? clocks - 1 + external_clocks : clocks),
		external_clocks,
		m_internal.gated_priority(m_internal_slot) == CPU_PRIORITY,
		!external_clocks && (direction == read_or_write::READ ? cpu_wait(direction) : write_wait)
	};
}

auto xavix_bus_device::sprite_dma_slot(cpu_transaction const &access) -> sprite_slot const &
{
	if (m_sprite_slot.start == access.start && m_sprite_slot.cpu_first == access.cpu_first)
		return m_sprite_slot;

	// A scan in the first half can cost the sprite engine a grant.
	// A scan in the second half can force the CPU to retry instead.
	u32 const scan = clocks_to_ram_scan(access.start);
	m_sprite_slot = { access.start, access.cpu_first, 0, 0 };
	if (scan < WAIT_ACCESS_CLOCKS)
	{
		if (access.cpu_first && (scan < 2))
		{
			m_sprite_slot.extra_grants = -1;
		}
		else if (!access.cpu_first && (scan >= 2))
		{
			m_sprite_slot.wait = WAIT_ACCESS_CLOCKS;
			m_sprite_slot.extra_grants = 1;
		}
		else
		{
			m_sprite_slot.wait = 2;
		}
	}
	return m_sprite_slot;
}

auto xavix_bus_device::cpu_read_sample() -> read_sample
{
	if (!m_video->sprite_dma_active() || machine().side_effects_disabled()
			|| machine().scheduler().currently_executing() != m_cpu.target())
		return { };

	cpu_transaction const access = cpu_request(0, read_or_write::READ, false);
	if (!BIT(m_internal.control, 1))
	{
		// A normal CPU read shares two-clock slots with sprite DMA.
		// Fast reads fit in one slot and CPU-first grants bypass the wait.
		return { 0, 0, (access.clocks == NORMAL_ACCESS_CLOCKS) && !access.cpu_first };
	}

	return m_video->sprite_dma_granted() ? sprite_dma_slot(access).sample() : read_sample{};
}

s8 xavix_bus_device::sprite_dma_counter_offset()
{
	// A shared read can cross a general DMA source read as well.
	read_sample const sample = cpu_read_sample();
	return sample.dma_wait ? m_dma->counter_advances(read_or_write::READ) : sample.sprite_offset;
}

u8 xavix_bus_device::arbitrate_dma(cpu_transaction const &access)
{
	auto const transfer = m_dma->pending_transfer();
	if (!transfer)
		return 0;

	int const source_clocks = clocks_with_turnaround(m_external_access_clocks_cb(transfer->source));
	bool const slow = BIT(m_internal.control, 1);
	bool const sprite = m_video->sprite_dma_active();
	int const remaining = transfer->clocks;
	int const to_write = transfer->clocks_to_write();
	if (!access.external_clocks && access.cpu_first && (!slow || sprite))
	{
		// CPU-first grants leave no internal slot for general DMA when the
		// CPU and sprite engine both make consecutive two-clock requests.
		// A later read can continue beyond the two occupied slots.
		if (slow && (remaining <= WAIT_ACCESS_CLOCKS))
			m_dma->delay_transfer(WAIT_ACCESS_CLOCKS);
		else if (!slow && m_first_dma_byte)
		{
			// The CPU takes the first clock. The completion signal
			// follows the last byte by one clock.
			m_dma->delay_transfer(1);
			m_low_dma_irq_clocks = 1;
			m_first_dma_byte = false;
		}
		return 0;
	}
	if (!access.external_clocks && sprite)
	{
		// The first sprite fetch shares the start write. Finish the
		// current two-clock slot before resuming general DMA.
		if (!slow && !m_video->sprite_dma_granted() && m_video->sprite_dma_cpu_started())
		{
			m_dma->delay_transfer(2 - (to_write & 1));
			return 0;
		}

		// A write already in its last clock fits in the sprite wait.
		// Only a full destination slot needs another CPU delay.
		// At normal speed a low source still has two launch clocks
		// before its first read enters the four-clock window.
		bool const low = !source_clocks && (slow || !m_first_dma_byte || (remaining <= 4));
		if (low || (to_write >= 2 && to_write <= 4))
		{
			if (slow && source_clocks)
				m_dma->delay_transfer(1);
			return slow ? 5 : 3;
		}
		return 1;
	}

	// Low sources and reads that fit in two wait-state CPU cycles can
	// interleave with internal accesses. Longer CPU accesses extend the byte.
	if (!source_clocks || (slow && source_clocks + 1 <= MIN_WAIT_READ_CLOCKS))
	{
		int const cycle = slow ? WAIT_ACCESS_CLOCKS : NORMAL_ACCESS_CLOCKS;
		if (access.external_clocks && access.clocks > cycle)
			m_dma->delay_transfer(access.clocks - cycle);
		return 0;
	}
	if (!access.external_clocks && slow)
	{
		// Compare the start of the two-clock DMA write with the CPU
		// request two clocks into its cycle. Use the same reference
		// whether the source read or the write is pending.
		int const start = to_write - 4;
		if (start == 3)
			m_dma->delay_transfer(1);
		return (start == 1 || start == 2) ? start + 1 : 0;
	}

	int const period = source_clocks + 2;
	int const slot = (to_write + period) % period + 1;

	if (!access.external_clocks)
	{
		// Only consecutive internal accesses lose a clock on a byte
		// boundary. An external access already includes the turnaround.
		return !m_first_dma_byte && m_external_idle && slot == period;
	}

	// On a tie for the external bus the CPU can take the first slot.
	// Both reads still share the two turnaround clocks.
	if ((slot == period) && (m_external.gated_priority(m_external_slot) == CPU_PRIORITY))
	{
		m_dma->delay_transfer(access.clocks - 2);
		return 0;
	}

	// With two external requests model both as sharing turnaround time.
	// In steady traffic one pair takes the sum of the programmed lengths.
	int const overlap = slot - 4;
	u8 const wait = std::max(0, overlap);
	// With internal waits the CPU can overlap one more turnaround
	// clock unless sprite DMA occupies the internal bus.
	int const turnaround = MIN_WAIT_READ_CLOCKS + (slow && !sprite && (access.clocks >= MIN_WAIT_READ_CLOCKS));
	int const delay = std::max(0, access.clocks - turnaround + std::max(0, -overlap));
	if (delay)
		m_dma->delay_transfer(delay);
	return wait;
}

//-------------------------------------------------
//  CPU and sprite grants
//-------------------------------------------------

u64 xavix_bus_device::cpu_access_clock() const
{
	// At the normal clock each CPU cycle is one master clock. Use
	// scheduler time if the CPU clock is scaled independently.
	if (m_cpu->clock() != clock())
		return xavix_clock(*this).now();

	return m_cpu_origin + m_cpu->total_cycles();
}

int xavix_bus_device::tilemap_slot(u64 clock, u32 width) const
{
	// Tagged single-plane reads locate the first grant eight clocks
	// before the column boundary. RAM loops with several planes fit
	// a start one clock later and two clocks per byte.
	u64 const elapsed = clock - m_grid_start - TILEMAP_FIRST_CLOCK - (m_max_tilemap_planes == 1 ? 0 : 1);
	if (elapsed >= xavix_video_device::FETCH_COLUMNS * COLUMN_CLOCKS)
		return -1;

	constexpr int midpoint = xavix_video_device::FETCH_MIDPOINT;
	int const column = elapsed / COLUMN_CLOCKS;
	int slot = column < midpoint ? column : column + 1;
	u32 phase = elapsed % COLUMN_CLOCKS;
	if (column == midpoint - 1)
	{
		// One idle clock separates the last column from column zero.
		u32 const wrap = 2U * m_tilemap_planes[slot] + 1;
		if (phase >= wrap)
		{
			phase -= wrap;
			++slot;
		}
	}

	// Only single-plane maps supply a known RAM readback address.
	if (m_max_tilemap_planes == 1)
		return m_tilemap_planes[slot] && (phase < width) ? slot : -1;
	return !BIT(phase, 0) && (phase < 2U * m_tilemap_planes[slot]) ? slot : -1;
}

u16 xavix_bus_device::idle_ram_address()
{
	// A read on a grant waits one clock and sees the same byte as a read
	// on the next clock. If both fetches coincide, the CPU sees the tile map byte.
	u64 const now = xavix_clock(*this).now();
	if (m_max_tilemap_planes == 1)
	{
		// Allow one more clock of readback when a RAM scan coincides with the map fetch.
		int const slot = tilemap_slot(now, now % RAM_SCAN_CLOCKS == RAM_SCAN_START + 2 ? 3 : 2);
		if (slot >= 0)
		{
			offs_t const address = m_video->tilemap_fetch_address(slot);
			if (address < 0x4000)
				return address;
		}
	}

	// Each work RAM byte drives the bus for two clocks.
	for (u8 i = m_ram_head; i != m_ram_tail; ++i)
	{
		ram_read const &read = m_ram_queue[i];
		if (now < read.start)
			break;
		if (now - read.start < read.length)
			return read.address + ((now - read.start) >> 1);
	}

	// Idle reads normally see RAM[0]. The scan visits the first 32 bytes
	// of each 1 KiB bank.
	if ((now < RAM_SCAN_START) || ((now - RAM_SCAN_START) % RAM_SCAN_CLOCKS > 1))
		return 0;

	return ram_scan_address(now);
}

u16 xavix_bus_device::ram_scan_address(u64 clock)
{
	u64 const slot = (clock - RAM_SCAN_START) / RAM_SCAN_CLOCKS;
	return (BIT(slot, 5, 4) << 10) | BIT(slot, 0, 5);
}

void xavix_bus_device::sprite_dma_access()
{
	m_internal.advance(m_internal_slot);
}

u32 xavix_bus_device::external_sprite_grants(cpu_transaction &access, bool shared)
{
	// Carry a partial sprite slot from the preceding CPU access.
	u32 const period = shared ? 2 : 3;
	u32 const length = access.duration();
	u32 elapsed = length + m_sprite_dma_phase;
	if (!shared && m_dma->active())
	{
		// A general DMA write takes one of the internal clocks.
		auto const transfer = m_dma->pending_transfer();
		if (transfer && (transfer->clocks_to_write() <= int(length)))
			--elapsed;
	}

	u32 grants = elapsed / period;
	if (!shared && m_external_idle && !m_dma->active() && m_video->sprite_dma_granted())
	{
		// On the first external access the RAM scan can displace a grant
		// or delay the turnaround. With sprite priority a scan has to
		// coincide with the start of the access or a sprite slot.
		u32 const scan = clocks_to_ram_scan(access.start);
		bool const slot = ((scan + m_sprite_dma_phase) % period) == 0;
		bool const displaced = (scan < length) && (access.cpu_first || !scan || slot);
		if (displaced && grants)
			--grants;

		// A coincident scan absorbs the CPU turnaround clock.
		u32 turnaround;
		if (access.cpu_first)
			turnaround = (scan > length) ? 1 : 0;
		else if (displaced)
			turnaround = 0;
		else
			turnaround = (scan < length + 2) ? 2 : 1;
		access.wait += std::min<u32>(turnaround, std::numeric_limits<u8>::max() - length);
	}
	m_sprite_dma_phase = elapsed % period;
	return grants;
}

u32 xavix_bus_device::clocks_to_ram_scan(u64 start)
{
	// In wait-state mode sprite DMA sees the scan one clock before
	// the CPU tests the end of its four-clock slot.
	u32 const phase = start % RAM_SCAN_CLOCKS;
	return (RAM_SCAN_START + NORMAL_ACCESS_CLOCKS + RAM_SCAN_CLOCKS - phase) % RAM_SCAN_CLOCKS;
}

void xavix_bus_device::arbitrate_sprite_dma(cpu_transaction &access)
{
	bool const granted = m_video->sprite_dma_granted();
	// A CPU launch shares its first slot with the control write. Keep
	// granting during CPU accesses so an odd external access cannot add a byte.
	if (!m_video->sprite_dma_cpu_started() && !m_internal.control && !m_dma->active())
	{
		m_video->run_sprite_dma();
		return;
	}

	bool const shared = !BIT(m_internal.control, 1);
	u32 grants = 1;
	if (access.external_clocks)
	{
		grants = external_sprite_grants(access, shared);
	}
	else if (shared && granted && access.forced_wait && !access.cpu_first && !m_dma->active())
	{
		// A sprite fetch needs one free clock in a two-clock slot. The
		// CPU needs the last two clocks of its four-clock slot. A RAM
		// scan or sound read can stall either requester independently.
		u32 next = (m_sprite_dma_phase == 1) ? 1 : 2;
		u32 end = access.duration();
		// An odd external access already supplied the alignment clock.
		if (!m_external_idle && (next == 1))
			--end;

		grants = 0;
		for (u32 tick = 1; tick <= end; ++tick)
		{
			if ((tick != next) && (tick + 1 < end))
				continue;
			if (ram_slot_busy(access.start + tick))
			{
				if (tick == next)
					++next;
				end = std::max(end, tick + 2);
			}
			else if (tick == next)
			{
				++grants;
				next += 2;
			}
		}
		m_sprite_dma_phase = end + 2 - next;
		access.wait = end - access.clocks;
	}
	else
	{
		// A CPU-first grant leaves one clock of a two-clock sprite slot.
		m_sprite_dma_phase = access.cpu_first ? 1 : (shared ? 0 : 2);
		if (granted && !access.cpu_first)
		{
			// The initiating write grants just one byte. Later accesses
			// occupy whole two-clock slots, or four clocks per byte with
			// wait states. General DMA can extend the access further.
			u8 const period = (shared || !access.forced_wait) ? 2 : WAIT_ACCESS_CLOCKS;
			access.wait = std::max<u8>((period == 2) ? (access.clocks & 1) : (period - access.clocks), access.wait);
			grants = access.duration() / period;
		}

		if (!shared && granted)
		{
			sprite_slot const &slot = sprite_dma_slot(access);
			access.wait += slot.wait;
			grants += slot.extra_grants;
		}
	}

	m_video->grant_sprite_dma(grants, access.duration(), shared);
}

// Check the RAM scan relative to the end of the CPU cycle, including
// the extra clock in wait-state mode. Sound requests its descriptor
// one clock before reading it.
bool xavix_bus_device::ram_slot_busy(u64 clock, u8 slot_clocks)
{
	return (clock % RAM_SCAN_CLOCKS == RAM_SCAN_START + slot_clocks)
			|| m_sound->descriptor_read(clock + 1);
}

inline ATTR_FORCE_INLINE void xavix_bus_device::arbitrate_internal(cpu_transaction &access)
{
	if (access.forced_wait)
		access.wait = std::max<u8>(1, access.wait);

	// Retire pending sprite reads even when the CPU already has to wait.
	u64 const now = access.start;
	bool const check_map = !access.wait && m_max_tilemap_planes;
	while (m_ram_head != m_ram_tail)
	{
		ram_read const &read = m_ram_queue[m_ram_head];
		if (now < read.start + read.length)
		{
			if ((now >= read.start) && !BIT(now - read.start, 0))
				access.wait = std::max<u8>(1, access.wait);
			break;
		}
		++m_ram_head;
	}

	// A write changing the wait setting finishes with the previous timing.
	bool const sprite = m_video->sprite_dma_active();
	bool const slow = sprite ? BIT(m_internal.control, 1) : access.forced_wait;

	// The launch write still uses an ordinary wait-state CPU slot.
	if (!sprite || (slow && !m_video->sprite_dma_granted()))
	{
		// Fast reads use the earlier clock. Wait-state mode needs both clocks free.
		u64 const end = now + access.clocks;
		if (slow)
		{
			while (ram_slot_busy(end + access.wait - 1, WAIT_ACCESS_CLOCKS)
					|| ram_slot_busy(end + access.wait, WAIT_ACCESS_CLOCKS))
				++access.wait;
		}
		else
		{
			u64 const sample = m_fast_read ? (end - 1) : end;
			u8 const initial = access.wait;
			while (ram_slot_busy(sample + access.wait))
				++access.wait;

			// The deferred sprite byte can take the first slot after a RAM scan.
			u64 const retry = access.grant_clock();
			if ((access.wait > initial) && (m_ram_head != m_ram_tail) && (m_ram_queue[m_ram_head].start == retry)
					&& (retry % RAM_SCAN_CLOCKS == RAM_SCAN_START + 1))
				++access.wait;
		}
	}

	// A RAM scan or sound read can delay the CPU into a tilemap fetch.
	if (check_map)
	{
		while (tilemap_slot(access.grant_clock(), 1) >= 0)
			++access.wait;
	}
}

u8 xavix_bus_device::cpu_access(u8 external_clocks, read_or_write direction, bool write_wait)
{
	cpu_transaction access = cpu_request(external_clocks, direction, write_wait);
	if (m_dma->active())
		access.wait = arbitrate_dma(access);
	if (external_clocks)
		access.wait = std::max(access.wait, external_wait(access));
	else
		arbitrate_internal(access);

	if (m_video->sprite_dma_active())
		arbitrate_sprite_dma(access);

	if (external_clocks)
	{
		m_external_idle = 0;
		// A CPU-priority grant can interrupt a display transfer.
		// Preserve its remaining data clocks.
		if (access.grant_clock() < m_display_free)
		{
			m_display_free += external_clocks;
			m_display_ready += external_clocks;
		}
		else
			m_display_free = access.grant_clock() + external_clocks;
	}
	else
	{
		// Low-bus accesses and sprite source reads advance the same table.
		m_internal.advance(m_internal_slot);
		m_external_idle = std::min(m_line_clocks, m_external_idle + access.duration());
	}

	return access.duration();
}
