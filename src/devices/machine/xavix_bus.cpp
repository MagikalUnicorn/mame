// license:BSD-3-Clause
// copyright-holders:David Haywood, MagikalUnicorn
/***************************************************************************

    XaviX internal and external bus arbitration. The two priority tables
    advance independently. A CPU read from cartridge ROM leaves the internal
    bus available for sprite DMA.

    Original XaviX timing is inferred from transfer counts on hardware.
    Graphics and sound contention is estimated from scanline demand and
    the spacing of external reads.

***************************************************************************/

#include "emu.h"
#include "xavix_bus.h"

#include "xavix_dma.h"
#include "xavix_sound.h"

#include "cpu/m6502/xavix.h"
#include "cpu/m6502/xavix_bus_timing.h"

#include <algorithm>
#include <bit>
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
	save_item(NAME(m_ram_scan_phase));
	save_item(NAME(m_tilemap_slot_mask));
	save_item(STRUCT_MEMBER(m_ram_queue, start));
	save_item(STRUCT_MEMBER(m_ram_queue, address));
	save_item(STRUCT_MEMBER(m_ram_queue, length));
	save_item(NAME(m_ram_head));
	save_item(NAME(m_ram_tail));
	save_item(NAME(m_tilemap_wait));
	save_item(NAME(m_isolated_wait));
	save_item(NAME(m_display_busy_ratio));
	save_item(NAME(m_blanking_busy_ratio));
	save_item(NAME(m_internal_phase));
	save_item(NAME(m_external_phase));
	save_item(NAME(m_row_clocks));
	save_item(NAME(m_tile_fetch_mask));
	save_item(NAME(m_tile_wrap_clock));
	save_item(NAME(m_row_bytes));
	save_item(NAME(m_wide_map_with_sprites));
	save_item(NAME(m_external_idle));
	save_item(NAME(m_cpu_read_clocks));
	save_item(NAME(m_cpu_wait_clocks));
	save_item(NAME(m_first_dma_byte));
	save_item(NAME(m_low_dma_irq_clocks));
	save_item(NAME(m_sprite_dma_phase));
	save_item(NAME(m_sprite_dma_slots));
	save_item(NAME(m_sprite_dma_requested));
}

void xavix_bus_device::device_reset()
{
	xavix_bus_device_base::device_reset();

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
	set_cpu_origin(xavix_clock(*this).now(), 0);
	m_tilemap_slot_mask = 0;
	m_ram_queue.fill({});
	m_ram_head = 0;
	m_ram_tail = 0;
	m_tilemap_wait = 0;
	m_isolated_wait = 0;
	m_display_busy_ratio = 0;
	m_blanking_busy_ratio = 0;
	m_internal_phase = 0;
	m_external_phase = 0;
	m_row_clocks = 0;
	m_tile_fetch_mask = 0;
	m_tile_wrap_clock = 0;
	m_wide_map_with_sprites = false;
	m_row_bytes = 0;
	m_cpu_wait_clocks = 0;
	m_first_dma_byte = false;
	m_low_dma_irq_clocks = xavix_device::CLOCK_DIVIDER;
	m_sprite_dma_phase = 0;
	m_sprite_dma_slots = 0;
	m_sprite_dma_requested = false;
	screen_device &screen = m_video->screen();
	m_line_clocks = xavix_clock(*this).rounded_master_clocks(screen.scan_period());
	m_external_idle = m_line_clocks;
	m_cpu_read_clocks = 0;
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
	// The sprite scanner and periodic RAM reads share the master clock.
	// Rounding each scanline timestamp can move them a clock apart.
	m_grid_start = m_grid_start ? m_grid_start + m_line_clocks : start + m_video->fetch_origin();
	// Anchor CPU cycles to the master clock once per line. This also
	// accounts for rounding in the derived CPU frequency.
	set_cpu_origin(xavix_clock(*this).rounded_master_clocks(m_cpu->local_time()), m_cpu->total_cycles());
	while (m_sound_head != m_sound_tail && m_sound_queue[m_sound_head].clock < start)
		++m_sound_head;
	m_column = 0;
	m_graphics_address = 0;
	m_sample_address = 0;
	m_sample_sound = false;

	// A long queue can spill into blanking. Keep any unfinished RAM reads.
	while ((m_ram_head != m_ram_tail) && (m_ram_queue[m_ram_head].start + m_ram_queue[m_ram_head].length <= start))
		++m_ram_head;
	set_bus_demand(m_video->begin_scanline(m_line_clocks));
}

int xavix_bus_device::request_sprite_row(offs_t address, u8 bytes, int start_clock)
{
	int const access = m_external_access_clocks_cb(address);
	if (access)
		return 4 + bytes * access;

	if ((address & 0x7fff) < 0x4000)
	{
		// RAM transfers start about four pixels before the raster
		// comparison point. The initial scan phase is unknown.
		u64 const first = m_grid_start - 4 * xavix_video_device::PICTURE_PIXEL_CLOCKS + start_clock;
		u16 const base = address & 0x3fff;
		u8 const clocks = 2 * std::min<int>(bytes, 0x4000 - base);
		m_ram_queue[m_ram_tail++] = { first, base, clocks };
		assert(m_ram_head != m_ram_tail);

		// A coincident RAM scan waits until the first free byte slot.
		u32 const gap = (RAM_SCAN_START + RAM_SCAN_CLOCKS - first % RAM_SCAN_CLOCKS) % RAM_SCAN_CLOCKS;
		if ((gap < clocks) && !BIT(gap, 0))
		{
			m_ram_queue[m_ram_tail++] = { first + clocks, ram_scan_address(first + gap), 2 };
			assert(m_ram_head != m_ram_tail);
		}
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
	set_internal_demand(fetches);
	set_external_demand(fetches);
	m_graphics_fetches = xavix_video_device::fetch_slot(m_column).next_row ? m_video->scanline_fetches(1).graphics : fetches.graphics;
	m_graphics_address = 0;
	m_graphics_commands = 0;
}

void xavix_bus_device::set_internal_demand(xavix_video_device::fetch_demand const &fetches)
{
	// Interpolate for rows with only some attribute bytes fetched.
	auto const cost = [] (auto const &table, u32 reads, u32 columns) -> u32
	{
		u32 const planes = reads / columns;
		if (planes >= table.size() - 1)
			return table.back();
		return table[planes] + ((table[planes + 1] - table[planes]) * (reads % columns) + columns / 2) / columns;
	};

	// With mixed widths the sixteen-pixel map joins every second fetch.
	constexpr int columns = xavix_video_device::FETCH_COLUMNS;
	u32 const narrow = fetches.map_reads_8;
	u32 const wide = fetches.map_reads_16;
	m_tilemap_slot_mask = fetches.tilemap_slot_mask;
	m_tilemap_wait = narrow
		? (cost(TILE8_WAIT_CLOCKS, narrow, columns) + cost(TILE8_WAIT_CLOCKS, narrow + wide * 2, columns) + 1) / 2
		: cost(TILE16_WAIT_CLOCKS, wide, columns / 2);
}

void xavix_bus_device::update_external_timing()
{
	// A timing change does not restart the current display burst.
	if (m_row_bytes || m_has_sound_reads)
		set_external_demand(m_video->scanline_fetches());
}

void xavix_bus_device::set_external_demand(xavix_video_device::fetch_demand const &fetches)
{
	// A cartridge can run code from one area while displaying graphics
	// from the other. Charge the fetches at their own programmed rate.
	u32 first = 0, occupied = 0, residual = 0, sound_clocks = 0;
	bool has_headers = false;
	u32 tiles = 0, tile_bytes = 0, tile_clocks = 0;
	u32 sprites = 0, sprite_bytes = 0, sprite_clocks = 0;
	u32 extra_sprite_clocks = 0, strip_clocks = 0;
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
		sprite_clocks += length * region.sprite_bytes;
		extra_sprite_clocks += length * (region.sprite_bytes - region.sprite_rows);
		strip_clocks += length * region.extra_sprite_strips;
		tile_bytes += region.tile_bytes;
		sprite_bytes += region.sprite_bytes;
		if (region.header_bytes)
			has_headers = true;
	}
	m_row_bytes = std::max({ has_headers ? 1U : 0U, tile_bytes / std::max(1U, tiles), sprite_bytes / std::max(1U, sprites) });
	m_row_clocks = std::max(tile_clocks / std::max(1U, tiles), sprite_clocks / std::max(1U, sprites));

	// With only tiles on the bus, the wait depends on the fetch column.
	// Model both strips of a sixteen-pixel tile in the second slot.
	// Use the combined scanline demand when transfers can overlap.
	m_tile_fetch_mask = 0;
	m_tile_wrap_clock = 0;
	if (tiles && !has_headers && !sprites && !sound_clocks && !(fetches.map_reads_8 && fetches.map_reads_16)
			&& (m_row_clocks <= COLUMN_CLOCKS) && (tiles == u32(std::popcount(fetches.tile_start_mask))))
	{
		m_tile_fetch_mask = std::rotr(fetches.tile_start_mask, xavix_video_device::FETCH_MIDPOINT - (fetches.map_reads_16 ? 1 : 0));
		// Column zero follows the final tile. Its data can extend
		// beyond the column boundary on a sixteen-pixel map.
		if (BIT(fetches.tile_start_mask, 0))
			m_tile_wrap_clock = BIT(m_tile_fetch_mask, xavix_video_device::FETCH_MIDPOINT - 1)
					? m_row_clocks + STRIP_SETUP_CLOCKS : xavix_device::CLOCK_DIVIDER;
	}

	// An isolated read sees the remaining part of the transfer in progress.
	m_isolated_wait = (u64(residual) << 15) / std::max(occupied, m_line_clocks);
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

	// Cache the ratio of occupied to free clocks in 16.16 format. Bound
	// unmeasured loads at the largest observed CPU read stretch.
	auto const busy_ratio = [] (u32 clocks, u32 period)
	{
		constexpr u32 limit = xavix_device::MAX_READ_STRETCH;
		clocks = std::min(clocks, period * (limit - 1) / limit);
		return (clocks << 16) / (period - clocks);
	};

	// With a sixteen-pixel map and sprites, measured CPU stalls cluster
	// in the visible columns and the initial prefetch. Estimate two more
	// setup reads per additional sprite strip. Sound runs throughout.
	m_has_sound_reads = sound_clocks != 0;
	m_wide_map_with_sprites = fetches.map_reads_16 && sprites;
	if (m_wide_map_with_sprites)
	{
		busy += 2 * strip_clocks;
		busy -= std::min(busy, sound_clocks * (m_line_clocks - DISPLAY_FETCH_CLOCKS) / m_line_clocks);
		m_display_busy_ratio = busy_ratio(busy, DISPLAY_FETCH_CLOCKS);
		// In blanking, allow for sound and up to half an outstanding transfer.
		u32 const sound = sound_clocks ? busy_ratio(sound_clocks, m_line_clocks) : 0;
		m_blanking_busy_ratio = std::max(sound, std::min(m_display_busy_ratio, 1U << 15));
	}
	else
	{
		m_display_busy_ratio = busy_ratio(busy, m_line_clocks);
		m_blanking_busy_ratio = m_display_busy_ratio;
	}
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

	u64 const now = xavix_clock(*this).now() + m_cpu->bus_phase();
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

	// Sparse maps expose a three-clock offset at the midpoint even
	// when the preceding column is empty.
	for (;;)
	{
		u64 graphics = ~u64(0);
		offs_t address = 0;
		u32 index = 0;
		while (m_column <= xavix_video_device::FETCH_COLUMNS)
		{
			u64 const slot = m_grid_start + (m_column + (m_column < xavix_video_device::FETCH_MIDPOINT)) * COLUMN_CLOCKS;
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
				graphics = std::max(m_graphics_ready, slot + (m_column == xavix_video_device::FETCH_MIDPOINT ? xavix_device::CLOCK_DIVIDER : 0));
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

void xavix_bus_device::before_cpu_access(u8 clocks)
{
	auto const transfer = m_dma->pending_transfer();
	if (!transfer || !transfer->reading)
		return;

	// A four-clock read sees the previous external byte. If the DMA read
	// is already on the bus, latch it before the CPU replaces that byte.
	u8 const source_clocks = xavix_bus_timing::clocks_with_turnaround(m_external_access_clocks_cb(transfer->source));
	if (source_clocks && (clocks == 4 || source_clocks == 4)
			&& transfer->clocks - m_cpu->bus_phase() - m_cpu_wait_clocks < source_clocks)
		m_dma->latch_source();
}

u8 xavix_bus_device::external_wait(u8 access_clocks, u32 idle)
{
	u8 const priority = m_external.gated_priority(m_external_slot);
	m_external.advance(m_external_slot);
	if (access_clocks < 3)
		return 0;

	// A multi-byte row can keep the bus occupied across intervening RAM accesses.
	// Estimate the queued time from the line load. The observed priority extremes
	// favour the CPU (3) or the display (1) when both request the bus.
	u32 const isolated = m_isolated_wait;
	u32 const clocks = xavix_bus_timing::clocks_with_turnaround(access_clocks);
	u32 wait = clocks * m_display_busy_ratio;
	if (m_row_bytes > 1)
	{
		if (m_tile_fetch_mask && !priority)
		{
			// On original XaviX, CPU stalls start about one pixel into the column.
			u64 const elapsed = cpu_access_clock() - m_grid_start - TILE_DATA_FIRST_CLOCK;
			if (elapsed >= xavix_video_device::FETCH_COLUMNS * COLUMN_CLOCKS)
				return 0;

			// Column zero can start after a gap or continue into the next slot.
			u32 const wrap = u32(elapsed) - (xavix_video_device::FETCH_MIDPOINT - 1) * COLUMN_CLOCKS - m_tile_wrap_clock;
			u32 phase = BIT(m_tile_fetch_mask, elapsed / COLUMN_CLOCKS) ? elapsed % COLUMN_CLOCKS : COLUMN_CLOCKS;
			if (m_tile_wrap_clock && (wrap < phase))
				phase = wrap;
			if (phase == COLUMN_CLOCKS)
				return 0;

			// A tile requested during the preceding CPU read has to wait
			// for the data bus. The two turnaround clocks are free.
			u32 const available = idle + clocks - access_clocks;
			if ((phase >= available) && (phase - available < m_cpu_read_clocks))
				phase = available;
			return (phase < m_row_clocks) ? std::min(m_row_clocks - phase, clocks * (xavix_device::MAX_READ_STRETCH - 1)) : 0;
		}
		if (m_wide_map_with_sprites)
		{
			// Successive strips can keep the queue full across RAM accesses.
			// Approximate the delay by at most one row, even on crowded lines.
			if ((cpu_access_clock() - m_grid_start) < DISPLAY_FETCH_CLOCKS)
			{
				wait = std::min(wait, m_row_clocks << 16);
				if (idle)
				{
					// The two strips of a wide tile share a fetch interval.
					constexpr u32 interval = 2 * COLUMN_CLOCKS;
					u32 const remaining = m_row_clocks * interval / (interval + idle);
					wait = std::min(wait, std::max(isolated, remaining << 16));
				}
			}
			else
			{
				wait = clocks * m_blanking_busy_ratio;
			}
		}
		else if (idle)
		{
			// Estimate how much of the queue can drain before the next column.
			u32 const elapsed = m_row_clocks + clocks + idle;
			if (elapsed < COLUMN_CLOCKS)
				wait = std::min(wait, isolated + ((COLUMN_CLOCKS - elapsed) << 16));
		}

		if (priority == CPU_PRIORITY)
			wait = std::min(wait, idle ? isolated : 2 * isolated);
		else if (priority == VIDEO_PRIORITY)
			wait = std::min(wait + 2 * isolated, (clocks * (xavix_device::MAX_READ_STRETCH - 1)) << 16);
	}
	else if (idle)
	{
		wait = isolated;
	}

	m_external_phase += wait;
	u8 const delay = m_external_phase >> 16;
	m_external_phase &= 0xffff;
	return delay;
}

//-------------------------------------------------
//  General DMA grants
//-------------------------------------------------

bool xavix_bus_device::dma_pending() const
{
	return m_cpu_wait_clocks || m_dma->active();
}

u32 xavix_bus_device::dma_read_clocks(offs_t source, bool start)
{
	// With $7810 bit 1 set, allow one turnaround clock between
	// reads and at least two four-clock CPU cycles per byte.
	u8 const access = m_external_access_clocks_cb(source);
	u8 const clocks = xavix_bus_timing::clocks_with_turnaround(access);
	u8 launch = 2;
	u32 read = clocks ? clocks : LOW_READ_CLOCKS;
	if (BIT(m_internal.control, 1))
	{
		// Internal and external sources have the same launch delay.
		launch = 1;
		read = std::max<u8>(MIN_WAIT_READ_CLOCKS, clocks + 1);
	}
	m_first_dma_byte = start;
	if (start)
	{
		u8 const phase = m_cpu->bus_phase();
		launch += phase;
		read += launch;

		// After N low-source bytes a poll at cycle 2N sees the last write.
		// In normal mode Done and IRQ appear one CPU cycle later. In
		// wait-state mode the same poll already sees both signals.
		m_low_dma_irq_clocks = BIT(m_internal.control, 1) ? 1 : xavix_device::CLOCK_DIVIDER + 1 - phase;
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

u8 xavix_bus_device::arbitrate_dma(u8 cpu_clocks, u8 phase, bool cpu_first)
{
	auto const transfer = m_dma->pending_transfer();
	if (!transfer)
		return std::exchange(m_cpu_wait_clocks, 0);

	// A pending source read still has the two-clock destination write ahead of it.
	int const source_clocks = xavix_bus_timing::clocks_with_turnaround(m_external_access_clocks_cb(transfer->source));
	bool const slow = BIT(m_internal.control, 1);
	bool const sprite = m_video->sprite_dma_active();
	int const remaining = transfer->clocks;
	int const to_write = remaining + (transfer->reading ? 2 : 0);
	if (!cpu_clocks && cpu_first && (!slow || sprite))
	{
		// CPU-first grants leave no internal slot for general DMA when the
		// CPU and sprite engine both make consecutive two-clock requests.
		// Reserve ahead by the two clocks of the internal write phase.
		if (slow && (remaining - phase <= 4 + 2))
			m_dma->delay_transfer(4);
		else if (!slow && m_first_dma_byte)
		{
			// CPU priority defers the data by one cycle, leaving just
			// the final clock before the completion signal.
			m_dma->delay_transfer(xavix_device::CLOCK_DIVIDER);
			m_low_dma_irq_clocks = 1;
			m_first_dma_byte = false;
		}
		return std::exchange(m_cpu_wait_clocks, 0);
	}
	if (!cpu_clocks && sprite)
	{
		// With both engines active each DMA write reserves an extra slot.
		// In wait-state mode it also displaces the next sprite access.
		int const grant = to_write - phase;
		u8 wait = std::exchange(m_cpu_wait_clocks, 0);
		if (!source_clocks || (grant > 0 && grant <= 4))
		{
			wait += slow ? 4 : 2;
			if (slow && source_clocks)
				m_dma->delay_transfer(1);
		}
		return wait + 1;
	}

	// Low sources and reads that fit in two wait-state CPU cycles can
	// interleave with internal accesses. Longer CPU accesses extend the byte.
	if (!source_clocks || (slow && source_clocks + 1 <= MIN_WAIT_READ_CLOCKS))
	{
		int const cycle = slow ? 4 : 3;
		if (cpu_clocks > cycle)
			m_dma->delay_transfer(cpu_clocks - cycle);
		return std::exchange(m_cpu_wait_clocks, 0);
	}
	if (!cpu_clocks && slow)
	{
		// Compare the start of the two-clock DMA write with the CPU
		// request two clocks into its cycle. Use the same reference
		// whether the source read or the write is pending.
		int const start = to_write - phase - m_cpu_wait_clocks - 4;
		u8 wait = std::exchange(m_cpu_wait_clocks, 0);
		if (start == 3)
			m_dma->delay_transfer(1);
		else if (start == 1 || start == 2)
			wait += start;
		return wait ? wait + 1 : 0;
	}

	int const period = source_clocks + 2;
	int const slot = (to_write + period - phase - m_cpu_wait_clocks) % period + 1;

	if (!cpu_clocks)
	{
		// Only consecutive internal accesses lose a clock on a byte
		// boundary. An external access already includes the turnaround.
		// Charge whole CPU cycles during the burst and carry the remainder
		// to the next external access or the end of the transfer.
		if (!m_first_dma_byte && m_external_idle && slot == period)
			++m_cpu_wait_clocks;
		if (m_cpu_wait_clocks < 3)
			return 0;
		return std::exchange(m_cpu_wait_clocks, 0);
	}

	// With two external requests model both as sharing turnaround time.
	// In steady traffic one pair takes the sum of the programmed lengths.
	int const overlap = slot - 4;
	u8 const wait = std::exchange(m_cpu_wait_clocks, 0) + std::max(0, overlap);
	int const delay = std::max(0, cpu_clocks - 6 + std::max(0, -overlap));
	if (delay)
		m_dma->delay_transfer(delay);
	return wait;
}

//-------------------------------------------------
//  CPU and sprite grants
//-------------------------------------------------

void xavix_bus_device::set_cpu_origin(u64 master_clock, u64 cpu_cycles)
{
	// RAM scans repeat on one subcycle of the CPU clock. Derive it from
	// the same timestamp as the CPU origin, including any clock rounding.
	constexpr u32 divider = xavix_device::CLOCK_DIVIDER;
	static_assert(RAM_SCAN_CLOCKS % divider == 0);
	m_cpu_origin = master_clock - cpu_cycles * divider;
	m_ram_scan_phase = (RAM_SCAN_START + divider - master_clock % divider) % divider;
}

u64 xavix_bus_device::cpu_access_clock() const
{
	// A separately scaled CPU does not run at the hardware divider.
	if (m_cpu->clock() == clock() / xavix_device::CLOCK_DIVIDER)
		return m_cpu_origin + m_cpu->total_cycles() * xavix_device::CLOCK_DIVIDER + m_cpu->bus_phase();

	return xavix_clock(*this).now() + m_cpu->bus_phase();
}

int xavix_bus_device::tilemap_slot(u64 clock, u32 width) const
{
	// Column zero is also read three clocks after the last column,
	// before the prefetch for the following row.
	u64 const elapsed = clock - m_grid_start - TILEMAP_FIRST_CLOCK;
	if (elapsed >= xavix_video_device::FETCH_COLUMNS * COLUMN_CLOCKS)
		return -1;

	constexpr int midpoint = xavix_video_device::FETCH_MIDPOINT;
	int const slot = elapsed / COLUMN_CLOCKS;
	if (!BIT(m_tilemap_slot_mask, slot))
		return -1;

	u32 const phase = elapsed % COLUMN_CLOCKS;
	if (phase < width)
		return slot < midpoint ? slot : slot + 1;
	if ((slot == midpoint - 1) && (phase >= xavix_device::CLOCK_DIVIDER) && (phase < xavix_device::CLOCK_DIVIDER + width))
		return midpoint;
	return -1;
}

u16 xavix_bus_device::idle_ram_address()
{
	// A read on a grant waits one clock and sees the same byte as a read
	// on the next clock. If both fetches coincide, the CPU sees the tile map byte.
	u64 const now = cpu_access_clock();
	if (m_tilemap_slot_mask)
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

u8 xavix_bus_device::arbitrate_sprite_dma(u8 cpu_clocks, u8 wait, bool cpu_first, bool forced_wait)
{
	bool const was_requested = std::exchange(m_sprite_dma_requested, true);
	// A CPU launch shares its first slot with the control write. Keep
	// granting during CPU accesses so an odd external access cannot add a byte.
	if (!m_video->sprite_dma_cpu_started() && !m_internal.control && !dma_pending())
	{
		m_video->run_sprite_dma();
		return wait;
	}

	bool const shared = !BIT(m_internal.control, 1);
	u32 grants = 1;
	if (cpu_clocks)
	{
		// The preceding internal grant fixes the phase of the first
		// external access. Carry fractional slots through a burst.
		u32 const period = shared ? 2 : 3;
		u32 const clocks = cpu_clocks + wait + m_sprite_dma_phase;
		grants = clocks / period;
		m_sprite_dma_phase = clocks % period;
	}
	else
	{
		// A CPU-first grant leaves one clock of a two-clock sprite
		// slot. Otherwise the two transfers share all four clocks
		// or interleave with the CPU, leaving one whole slot.
		m_sprite_dma_phase = cpu_first ? 1 : (shared ? 0 : 2);
		if (was_requested && !cpu_first)
		{
			// The initiating write grants just one byte.
			wait = std::max<u8>(1, wait);
			// Switching to wait states cannot withdraw an outstanding shared grant.
			u32 const period = (shared || !forced_wait) ? 2 : 4;
			grants = (xavix_device::CLOCK_DIVIDER + wait) / period;
		}
	}

	// With wait states, sustained internal transfers lose one of every
	// 42 four-clock slots to the higher priority client. Count from the
	// first contention because the initial hardware phase is unknown.
	if (!was_requested || shared || cpu_clocks || !forced_wait)
	{
		m_sprite_dma_slots = 0;
	}
	else if (++m_sprite_dma_slots == 42)
	{
		m_sprite_dma_slots = 0;
		if (cpu_first)
		{
			grants = 0;
		}
		else
		{
			// The CPU retries in the following slot.
			wait += 4;
			++grants;
			++m_sprite_dma_slots;
		}
	}

	// CPU bus callbacks run on whole cycles. Include the fraction
	// carried from earlier waits when scheduling the granted bytes.
	u32 const divider = xavix_device::CLOCK_DIVIDER;
	u32 const clocks = std::max<u32>(divider, cpu_clocks) + wait + m_cpu->bus_phase();
	m_video->grant_sprite_dma(grants, clocks / divider * divider, shared);
	return wait;
}

u8 xavix_bus_device::cpu_internal_access(bool forced_wait)
{
	u8 const slot = m_internal_slot;
	u8 wait = 0;
	if (dma_pending())
		wait = arbitrate_dma(0, m_cpu->bus_phase(), m_internal.gated_priority(slot) == CPU_PRIORITY);

	// Overlapping requests share a wait. Account for the average tile
	// cost even if another client has already taken this slot.
	if (!m_tilemap_slot_mask)
	{
		m_internal_phase += xavix_device::CLOCK_DIVIDER * m_tilemap_wait;
		if (m_internal_phase >= m_line_clocks)
		{
			m_internal_phase -= m_line_clocks;
			wait = std::max<u8>(1, wait);
		}
	}
	if (forced_wait)
		wait = std::max<u8>(1, wait);

	// A scaled CPU can meet a RAM scan on any subcycle. Retire pending
	// sprite reads even when the CPU already has to wait.
	bool const check_scan = (m_cpu->bus_phase() == m_ram_scan_phase) || (m_cpu->clock() != clock() / xavix_device::CLOCK_DIVIDER);
	if ((m_ram_head != m_ram_tail) || (!wait && (m_tilemap_slot_mask || check_scan)))
	{
		u64 const now = cpu_access_clock();
		if ((now % RAM_SCAN_CLOCKS == RAM_SCAN_START) || (m_tilemap_slot_mask && (tilemap_slot(now, 1) >= 0)))
			wait = std::max<u8>(1, wait);

		while (m_ram_head != m_ram_tail)
		{
			ram_read const &read = m_ram_queue[m_ram_head];
			if (now < read.start + read.length)
			{
				if ((now >= read.start) && !BIT(now - read.start, 0))
					wait = std::max<u8>(1, wait);
				break;
			}
			++m_ram_head;
		}
	}

	// The slot sequence continues between transfers and across control
	// changes. Each CPU low-bus access and sprite source read advances it.
	m_internal.advance(m_internal_slot);

	if (m_video->sprite_dma_active())
		wait = arbitrate_sprite_dma(0, wait, m_internal.gated_priority(slot) == CPU_PRIORITY, forced_wait);
	else
		m_sprite_dma_requested = false;
	m_external_idle = std::min(m_line_clocks, m_external_idle + xavix_device::CLOCK_DIVIDER + wait);
	return wait;
}

u8 xavix_bus_device::cpu_external_access(u8 access_clocks)
{
	u8 const clocks = xavix_bus_timing::clocks_with_turnaround(access_clocks);
	u8 wait = 0;
	if (dma_pending())
		wait = arbitrate_dma(clocks, m_cpu->bus_phase(), m_internal.gated_priority(m_internal_slot) == CPU_PRIORITY);
	wait = std::max(wait, external_wait(access_clocks, m_external_idle));
	if (m_video->sprite_dma_active())
		wait = arbitrate_sprite_dma(clocks, wait, m_internal.gated_priority(m_internal_slot) == CPU_PRIORITY, false);
	else
		m_sprite_dma_requested = false;

	// The CPU has already counted one internal cycle.
	m_external_idle = 0;
	m_cpu_read_clocks = access_clocks;
	return wait + clocks - xavix_device::CLOCK_DIVIDER;
}
