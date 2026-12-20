// license:BSD-3-Clause
// copyright-holders:David Haywood, MagikalUnicorn
/***************************************************************************

    Picture timing and interrupt scheduling for the XaviX video devices.
    Maintains raster counters, arena boundaries and video-field timing,
    schedules NMI and raster/arena IRQ events, and implements the picture
    position and timing registers used by the renderer.

    TODO:
    - Align partial updates with the retained picture counters.
    - Confirm XaviX2000 NTSC and original XaviX PAL field periods, output
      phase and PAL-M/PAL-N selection/status encoding.

***************************************************************************/

#include "emu.h"
#include "xavix_video.h"

#include "util/multibyte.h"

#include <algorithm>
#include <array>
#include <bit>

#define LOG_IRQ (1U << 5)

#define VERBOSE 0
#include "logmacro.h"

//-------------------------------------------------
//  Screen Timing and Geometry
//-------------------------------------------------

constexpr std::array<u8, 0x1a> superxavix_video_device::TIMING_MASK =
{
	0x7f, 0x00, 0x7f, 0xff, 0xff, 0x01, 0xff, 0x01,
	0xff, 0x00, 0xff, 0x03, 0xff, 0x07, 0x7f, 0x00,
	0x7f, 0x00, 0x0f, 0x0f, 0x0f, 0x1f, 0x1f, 0x1f,
	0x3f, 0x7f
};

constexpr std::array<u8, 8> superxavix_video_device::POSITION_MASK =
{
	0xff, 0x0f, 0xff, 0x01, 0xff, 0x0f, 0xff, 0x01
};

constexpr std::array<u8, 0x1a> superxavix_video_device::TIMING_NTSC_DEFAULT =
{
	0x29, 0x00, 0x40, 0xa3, 0x0a, 0x01, 0x24, 0x01,
	0x90, 0x00, 0xe3, 0x01, 0x03, 0x04, 0x4a, 0x00,
	0x0d, 0x00, 0x03, 0x03, 0x03, 0x09, 0x0f, 0x03,
	0x2b, 0x2b
};

constexpr std::array<u8, 0x1a> superxavix_video_device::TIMING_PAL_DEFAULT =
{
	0x23, 0x00, 0x3f, 0xa3, 0x07, 0x01, 0x2d, 0x01,
	0x8d, 0x00, 0x3e, 0x02, 0x01, 0x04, 0x51, 0x00,
	0x73, 0x00, 0x03, 0x02, 0x03, 0x08, 0x0d, 0x03,
	0x14, 0x35
};

void xavix_video_device::configure_raster(int width, int height, rectangle const &visible, attotime period)
{
	m_raster_visible = visible;
	rectangle picture = picture_area() & visible;
	if (picture.empty())
		picture = rectangle(0, 0, 0, 0);
	if ((screen().width() != width) || (screen().height() != height)
			|| (screen().visible_area() != picture) || (screen().frame_period() != period))
	{
		// Changing the visible bottom shifts the screen's beam coordinates.
		// Retain the beam position while selecting the displayed picture.
		int const row = screen().vpos();
		int const pixel = screen().hpos();
		screen().configure(width, height, picture, period);
		screen().reset_origin(row - picture.top(), pixel);
	}
	m_vblank_start_timer->adjust(screen().time_until_pos(0), 1);
	m_vblank_end_timer->adjust(screen().time_until_pos(m_raster_visible.top()), 0);
}

void xavix_video_device::reset_raster_origin(int row)
{
	screen().reset_origin(row - screen().visible_area().top(), 0);
	m_vblank_start_timer->adjust(screen().time_until_pos(0), 1);
	m_vblank_end_timer->adjust(screen().time_until_pos(m_raster_visible.top()), 0);
}

TIMER_CALLBACK_MEMBER(xavix_video_device::raster_vblank)
{
	if (param)
	{
		raster_end();
		configure_raster(screen().width(), screen().height(), m_raster_visible, screen().frame_period());
		// A full-height field has coincident electrical blanking edges.
		m_vblank_end_timer->adjust(m_raster_visible.top() ? screen().time_until_pos(m_raster_visible.top()) : attotime::zero, 0);

		// TODO: Measure the picture NMI position on PAL XaviX and XaviX2000.
		if (!m_picture_nmi_timer)
			raise_vblank_nmi();
	}
	m_vblank_cb(param);
}

void superxavix_video_device::configure_screen(screen_device &screen, u32 master_clock, video_standard standard)
{
	auto const &defaults = (standard == video_standard::PAL) ? TIMING_PAL_DEFAULT : TIMING_NTSC_DEFAULT;
	// The reset picture origin is even, so field-left parity determines the initial output phase.
	video_timing const timing = calculate_video_timing(defaults.data(), BIT(defaults[TIMING_FIELD_LEFT], 0));
	rectangle const visible = timing.visible_area();
	screen.set_raw(master_clock / OUTPUT_PIXEL_CLOCKS, timing.width(), visible.left(), visible.right() + 1,
			timing.height(), visible.top(), visible.bottom() + 1);
	// Both reset profiles contain whole lines; retain the master-clock field period.
	screen.set_refresh(attotime::from_ticks(u64(timing.horizontal_total) * timing.height(), master_clock));
}

void superxavix_video_device::video_timing_regs_w(offs_t offset, u8 data)
{
	data &= TIMING_MASK[offset];
	LOG("%s video_timing_regs_w %02x %02x\n", machine().describe_context(), offset, data);
	if (((offset == TIMING_HORIZONTAL_TOTAL) || (offset == TIMING_FIELD_LEFT)
			|| (offset == TIMING_FIELD_LEFT + 1) || (offset == TIMING_FIELD_RIGHT)) && (data != m_video_timing_regs[offset]))
		screen().update_partial(screen().vpos());
	sync_video_counters();
	m_video_timing_regs[offset] = data;
	if ((offset == TIMING_HORIZONTAL_TOTAL) || (offset == TIMING_HALF_LINES))
	{
		schedule_picture_irqs();
		schedule_fetches();
	}
}

void xavix_video_device::reset_video_timing()
{
	counter_config const config = counter_parameters();
	m_video_counters = {};
	m_video_counters.picture_x = config.left;
	m_video_counters.picture_y = (config.top + (config.vertical_period + 2) / 2 - config.vertical_reference - 1) & 0x01ff;
	m_video_counter_ticks = attotime_to_clocks(machine().time());
	schedule_picture_irqs();
}

void superxavix_video_device::reset_video_timing()
{
	bool const pal = m_video_standard == video_standard::PAL;
	auto const &defaults = pal ? TIMING_PAL_DEFAULT : TIMING_NTSC_DEFAULT;
	std::copy(defaults.cbegin(), defaults.cend(), m_video_timing_regs.begin());

	// The horizontal reference selects the end of the second half-line.
	put_u16le(&m_video_position_regs[0], 0x0800 | ((0x0a80 | m_video_timing_regs[TIMING_HORIZONTAL_TOTAL]) / 2));
	counter_config const picture_defaults = xavix_video_device::counter_parameters();
	put_u16le(&m_video_position_regs[2], picture_defaults.vertical_reference);
	// Independent reset preloads for the 12-bit X and 9-bit Y picture coordinates.
	put_u16le(&m_video_position_regs[4], picture_defaults.left);
	put_u16le(&m_video_position_regs[6], picture_defaults.top);
	m_video_timing = calculate_video_timing();
	apply_video_timing();
	xavix_video_device::reset_video_timing();
	reset_raster_origin(screen().height() - m_video_timing.vertical_origin);
}

superxavix_video_device::video_timing superxavix_video_device::calculate_video_timing() const
{
	return calculate_video_timing(&m_video_timing_regs[0], output_sample_phase_clocks());
}

superxavix_video_device::video_timing superxavix_video_device::calculate_video_timing(u8 const *registers, int output_sample_phase_clocks)
{
	video_timing timing{
		.horizontal_total = u16((0x0a80 | registers[TIMING_HORIZONTAL_TOTAL]) + 1),
		.half_lines = u16((0x0200 | registers[TIMING_HALF_LINES]) + 1),
		.active_width = MAX_ACTIVE_WIDTH
	};

	u16 const half_clocks = (timing.horizontal_total + 1) / 2;
	u16 const half_limit = (timing.horizontal_total - 1) / 2;
	u16 const field_left = get_u16le(&registers[TIMING_FIELD_LEFT]);
	u16 const field_right = 0x0500 | registers[TIMING_FIELD_RIGHT];

	if ((field_left <= half_limit) && (field_right <= half_limit))
	{
		// Display blanking counts output samples independently of the picture-column layout.
		int const active_clocks = half_clocks + field_right - field_left - output_sample_phase_clocks;
		timing.active_width = std::max(1, (active_clocks + OUTPUT_PIXEL_CLOCKS - 1) / OUTPUT_PIXEL_CLOCKS);
		timing.horizontal_start = (field_left + output_sample_phase_clocks + OUTPUT_PIXEL_CLOCKS - 1) / OUTPUT_PIXEL_CLOCKS;
	}

	u16 const field_bottom = registers[TIMING_FIELD_BOTTOM];
	u16 const field_top = registers[TIMING_FIELD_TOP];
	u16 const active_half_lines = (field_top == field_bottom)
			? timing.half_lines
			: (field_bottom + timing.half_lines - field_top) % timing.half_lines;
	timing.active_height = std::max<u16>(1, (active_half_lines + 1) / 2);
	timing.vertical_origin = (field_bottom + 1) / 2;

	return timing;
}

rectangle superxavix_video_device::video_timing::visible_area() const
{
	int const visible_left = std::min<int>(width() - 1, horizontal_start);
	int const visible_right = std::min<int>(width() - 1, visible_left + active_width - 1);
	int const visible_top = std::max<int>(0, height() - active_height);
	return rectangle(visible_left, visible_right, visible_top, height() - 1);
}

void superxavix_video_device::apply_video_timing()
{
	// Odd half-line totals retain the exact field period on a rounded-up host raster.
	attotime const period = attotime::from_ticks(
			u64(m_video_timing.horizontal_total) * m_video_timing.half_lines,
			clock() * 2);

	configure_raster(m_video_timing.width(), m_video_timing.height(), m_video_timing.visible_area(), period);
	if (m_arena_ctrl & ARENA_IRQ_ENABLE)
		schedule_arena_irq();
}

//-------------------------------------------------
//  Picture Counters
//-------------------------------------------------

auto xavix_video_device::counter_parameters() const -> counter_config
{
	bool const pal = m_video_standard == video_standard::PAL;
	// Assume XaviX2000 shares the 263-line NTSC field measured on original XaviX.
	u16 const period = (pal ? PAL_LINE_CLOCKS : NTSC_LINE_CLOCKS) - 1;
	return { period, u16((pal ? PAL_FIELD_HALF_LINES : NTSC_FIELD_HALF_LINES) - 1), u16(0x0800 | (period / 2)), 3,
			u16((pal ? -586 : -574) & 0x0fff), u16((pal ? -41 : -13) & 0x01ff) };
}

auto superxavix_video_device::counter_parameters() const -> counter_config
{
	return { u16(0x0a80 | m_video_timing_regs[TIMING_HORIZONTAL_TOTAL]),
			u16(0x0200 | m_video_timing_regs[TIMING_HALF_LINES]),
			get_u16le(&m_video_position_regs[0]), get_u16le(&m_video_position_regs[2]),
			get_u16le(&m_video_position_regs[4]), get_u16le(&m_video_position_regs[6]) };
}

u32 xavix_video_device::counter_interval(counter_config const &config, video_counters const &counters)
{
	u32 ticks = (((config.horizontal_period >> 1) - ((counters.horizontal & 0x0fff) >> 1)) & 0x07ff) + 1;
	if (BIT(counters.horizontal, 12) == BIT(config.horizontal_reference, 11))
		ticks = std::min<u32>(ticks, (((config.horizontal_reference & 0x07ff) - ((counters.horizontal & 0x0fff) >> 1)) & 0x07ff) + 1);
	return ticks;
}

void xavix_video_device::advance_counter_interval(counter_config const &config, video_counters &counters, u32 elapsed)
{
	u16 const horizontal = (counters.horizontal & 0x1000) | ((counters.horizontal + 2 * (elapsed - 1)) & 0x0fff);
	u16 const vertical = counters.vertical;
	counters.picture_x = (counters.picture_x + elapsed) & 0x0fff;
	if ((horizontal >> 1) == config.horizontal_reference)
	{
		counters.picture_x = config.left;
		counters.picture_y = ((vertical >> 1) == config.vertical_reference)
				? config.top
				: (counters.picture_y + 1) & 0x01ff;
	}

	if (((horizontal & 0x0fff) >> 1) == (config.horizontal_period >> 1))
	{
		counters.horizontal = (horizontal ^ 0x1000) & 0x1000;
		counters.horizontal |= BIT(horizontal, 0) + 1 - BIT(config.horizontal_period, 0);
		counters.vertical = (vertical == config.vertical_period) ? 0 : (vertical + 1) & 0x03ff;
	}
	else
	{
		counters.horizontal = (horizontal & 0x1000) | ((horizontal + 2) & 0x0fff);
	}
}

void xavix_video_device::advance_counters(counter_config const &config, video_counters &counters, u64 ticks)
{
	u32 interval = counter_interval(config, counters);
	while (ticks >= interval)
	{
		advance_counter_interval(config, counters, interval);
		ticks -= interval;
		interval = counter_interval(config, counters);
	}
	counters.horizontal = (counters.horizontal & 0x1000) | ((counters.horizontal + 2 * ticks) & 0x0fff);
	counters.picture_x = (counters.picture_x + ticks) & 0x0fff;
}

void xavix_video_device::sync_video_counters()
{
	u64 const ticks = attotime_to_clocks(machine().time());
	if (ticks <= m_video_counter_ticks)
		return;
	bool const edge = advance_arena(counter_parameters(), m_video_counters, m_arena, ticks - m_video_counter_ticks);
	m_video_counter_ticks = ticks;
	if (edge && (m_arena_ctrl & ARENA_IRQ_ENABLE) && !m_arena_irq_pending)
	{
		m_arena_irq_pending = true;
		update_video_irq_source();
	}
}

u32 xavix_video_device::arena_interval(counter_config const &config, video_counters const &counters, arena_state const &arena) const
{
	u32 const x = counters.picture_x;
	u32 const boundary = 8 * (arena.flag ? m_arena_end : m_arena_start);
	bool const active_line = counters.picture_y >= PICTURE_FIRST_ROW && counters.picture_y < PICTURE_END_ROW;
	bool const match = active_line && !BIT(x, 11) && (x / PICTURE_PIXEL_CLOCKS == boundary / PICTURE_PIXEL_CLOCKS);
	if (arena.compare || match)
		return 1;

	// Skip only stable stretches, stopping at a counter reload, selected boundary
	// or output-latch update. Blanking presets the flag from the side control.
	u32 ticks = counter_interval(config, counters);
	if (active_line)
		ticks = std::min<u32>(ticks, ((boundary - x) & 0x0fff) + 1);
	bool const side = bool(m_arena_ctrl & ARENA_SIDE);
	if ((arena.output != arena.flag) || (BIT(x, 11) && (arena.flag != side)))
		ticks = std::min<u32>(ticks, ((x & 7) == 7) ? 1 : ((6 - x) & 7) + 1);
	else if (arena.flag != side)
		ticks = std::min<u32>(ticks, ((0x0806 - x) & 0x0fff) + 1);
	return ticks;
}

bool xavix_video_device::advance_arena(counter_config const &config, video_counters &counters, arena_state &arena, u64 ticks) const
{
	bool edge = false;
	while (ticks)
	{
		u32 const elapsed = std::min<u64>(ticks, arena_interval(config, counters, arena));
		// The interval cannot cross a picture counter reload. Compare the
		// last clock with the arena boundary before applying that reload.
		u32 const x = (counters.picture_x + elapsed - 1) & 0x0fff;
		bool const match = (counters.picture_y >= PICTURE_FIRST_ROW) && (counters.picture_y < PICTURE_END_ROW)
				&& !BIT(x, 11) && ((x >> 3) == (arena.flag ? m_arena_end : m_arena_start));
		edge |= arena.compare && !match;
		arena.compare = match;
		if ((x & 7) >= 6)
		{
			// The colour-effects gate takes the previous flag, not the new comparison result.
			arena.output = arena.flag;
			if (BIT(x, 11))
				arena.flag = bool(m_arena_ctrl & ARENA_SIDE);
			else if (match)
				arena.flag = !arena.flag;
		}
		advance_counter_interval(config, counters, elapsed);
		ticks -= elapsed;
	}
	return edge;
}

xavix_video_device::picture_event_delays xavix_video_device::predict_picture_delays(u32 events) const
{
	counter_config const config = counter_parameters();
	u64 const now = std::max(m_video_counter_ticks, attotime_to_clocks(machine().time()));
	video_counters counters = m_video_counters;
	arena_state arena = m_arena;
	if (events & PREDICT_ARENA)
		advance_arena(config, counters, arena, now - m_video_counter_ticks);
	else
		advance_counters(config, counters, now - m_video_counter_ticks);
	picture_event_delays result;
	u64 elapsed = 0;
	while (true)
	{
		u32 const interval = (events & PREDICT_ARENA) ? arena_interval(config, counters, arena) : counter_interval(config, counters);
		auto const compare = [this, &events, &counters, interval, now, &elapsed] (u32 event, u32 x, u32 y, attotime &delay)
		{
			if (events & event)
			{
				u32 const target = (counters.picture_x == 8 * x + 7) ? 1 : ((8 * x + 6 - counters.picture_x) & 0x0fff) + 1;
				if ((counters.picture_y == y) && (target <= interval))
				{
					delay = clocks_to_attotime(now + elapsed + target) - machine().time();
					events &= ~event;
				}
			}
		};

		compare(PREDICT_NMI, 256, PICTURE_END_ROW - 1, result.nmi);
		compare(PREDICT_RASTER, m_raster_irq_x[0], m_raster_irq_y[0], result.raster);
		if (!events)
			return result;

		u16 const vertical = counters.vertical;
		if (events & PREDICT_ARENA)
		{
			if (advance_arena(config, counters, arena, interval))
			{
				result.arena = clocks_to_attotime(now + elapsed + interval) - machine().time();
				events &= ~PREDICT_ARENA;
				if (!events)
					return result;
			}
		}
		else
		{
			advance_counter_interval(config, counters, interval);
		}
		elapsed += interval;
		if (vertical && !counters.vertical)
		{
			result.field = clocks_to_attotime(now + elapsed) - machine().time();
			return result;
		}
	}
}

//-------------------------------------------------
//  Super XaviX display fetches
//-------------------------------------------------

// Both picture maps run ahead of the beam. The bitmap has its own clock
// and uses the raw horizontal and vertical counters. Neither depends on
// the screen update callback or on which part of the field is drawn.
u64 superxavix_video_device::fetch_clock() const
{
	attotime const time = machine().time();
	u64 const period = clocks_to_attotime(1).attoseconds();
	return u64(time.seconds()) * clock() + (time.attoseconds() + period / 2) / period;
}

void superxavix_video_device::schedule_fetches()
{
	if (!m_fetch_request_cb.isnull())
	{
		// New counter settings can invalidate a projected sprite scan.
		u64 const first = fetch_clock() + 1;
		if (!m_scan_bytes && m_scan_time > first)
		{
			m_scan_index -= u8(m_scan_time - first);
			m_scan_time = first;
		}

		// A register write must not postpone a pending counter reload.
		m_fetch_next = 0;
		attotime const interval = clocks_to_attotime(1);
		if (!m_fetch_timer->enabled() || m_fetch_timer->remaining() > interval)
			m_fetch_timer->adjust(interval);
	}
}

TIMER_CALLBACK_MEMBER(superxavix_video_device::fetch_tick)
{
	sync_video_counters();
	update_fetches(m_fetch_next ? m_fetch_next : fetch_clock());
}

void superxavix_video_device::update_fetches(u64 now)
{
	counter_config const config = counter_parameters();
	video_counters beam = m_video_counters;
	if (now > m_video_counter_ticks)
		advance_counters(config, beam, now - m_video_counter_ticks);

	// Between reloads the beam advances one clock at a time. Only active
	// tile maps need a wake-up at each eight-pixel column boundary.
	m_fetch_phase = u16(beam.picture_x - now);
	m_fetch_y = beam.picture_y;
	m_fetch_widths = map_widths();
	u32 delay = counter_interval(config, beam);
	if ((beam.picture_y >= PICTURE_FIRST_ROW - 1 && beam.picture_y < PICTURE_END_ROW)
			&& ((m_tilemap1_regs[TILEMAP_CTRL] | m_tilemap2_regs[TILEMAP_CTRL]) & TILEMAP_ENABLE))
		delay = std::min<u32>(delay, 64 - (beam.picture_x & 63));
	fetch_bitmap(now, beam, delay);
	fetch_graphics(now, beam, delay);
	set_fetch_time(now + delay);
}

void superxavix_video_device::set_fetch_time(u64 when)
{
	if (m_fetch_next != when)
	{
		m_fetch_next = when;
		m_fetch_timer->adjust(clocks_to_attotime(when) - machine().time());
	}
}

void superxavix_video_device::fetch_complete(fetch_type type, u8 bytes, u64 now)
{
	// Between scheduled events each transfer only needs to advance its
	// own buffer, unless a completed strip or map entry releases another.
	bool const between = now < m_fetch_next && m_fetch_widths == map_widths();
	if (type == fetch_type::BITMAP)
	{
		assert(bytes <= m_bitmap_request);
		// Horizontal restart takes priority over a simultaneous return.
		if (m_bitmap_restart != now)
			m_fetch_column = (m_fetch_column + bytes) & 0x03ff;
		m_bitmap_request -= bytes;
		if (between)
		{
			if (!m_bitmap_request)
			{
				u32 delay = m_fetch_next - now;
				refill_bitmap(now, delay);
				set_fetch_time(now + delay);
			}
			return;
		}
	}
	else if (type == fetch_type::PIXEL)
	{
		assert(bytes <= m_pixel_request && m_pixel_request <= m_pixel_remaining);
		m_pixel_address = (m_pixel_address + bytes) & 0x07ffffff;
		m_pixel_remaining -= bytes;
		m_pixel_request -= bytes;
		if (between && m_pixel_request)
		{
			decode_bytes(now);
			return;
		}
	}
	else
	{
		u32 const layer = (type == fetch_type::MAP1) ? 0 : 1;
		map_fetch &map = m_map_fetch[layer];
		map.pending = false;
		// Only map data affects subsequent addresses. The renderer samples
		// colour and priority separately, including the attribute plane.
		if (map.plane)
		{
			auto const dis = machine().disable_side_effects();
			u32 const shift = (map.plane - 1) * 8;
			map.entry = (map.entry & ~(0xffU << shift)) | (u32(m_video_read_cb(map.address)) << shift);
		}

		u8 const mode = (layer ? m_tilemap2_regs : m_tilemap1_regs)[TILEMAP_CTRL] & 7;
		u8 const last = !mode ? 1 : ((mode == 4 || mode == 7) ? 3 : 2);
		if (map.plane >= last)
		{
			// The zero filter sees retained high bytes in modes 5 and 6.
			u32 const mask = !mode ? 0xff : ((mode < 4) ? 0xffff : 0xffffff);
			map.valid = bool(map.entry & mask);
			if (!map.valid)
				advance_map(layer);
		}
		else
			++map.plane;

		if (between && !map.valid)
		{
			video_counters beam;
			beam.picture_x = (m_fetch_phase + now) & 0x0fff;
			beam.picture_y = m_fetch_y;
			request_map(layer, beam);
			return;
		}
	}
	update_fetches(now);
}

void superxavix_video_device::advance_map(u32 layer)
{
	map_fetch &map = m_map_fetch[layer];
	bool const wide = BIT((layer ? m_tilemap2_regs : m_tilemap1_regs)[TILEMAP_FORMAT], 4);
	// The extra column fetches the wrapped tile before changing row parity.
	u8 const step = BIT(map.grid, 5) ? 32 : (wide ? 2 : 1);
	map.grid = (map.grid + step) & (wide ? 0x7e : 0x7f);
	map.plane = 4;
	map.valid = false;
}

auto superxavix_video_device::map_coordinates(u32 layer, video_counters const &beam) const -> map_position
{
	u8 const *const regs = layer ? m_tilemap2_regs : m_tilemap1_regs;
	int const xshift = 3 + BIT(regs[TILEMAP_FORMAT], 4);
	int const yshift = 3 + BIT(regs[TILEMAP_FORMAT], 5);
	int const width = 1 << xshift;
	int const height = 1 << yshift;
	int const column = beam.picture_x >> 6;
	int const target = (beam.picture_y + (BIT(column, 4) ^ BIT(column, 5))) & 0x01ff;
	bool const active = (target >= PICTURE_FIRST_ROW) && (target < PICTURE_END_ROW);
	int const row = active ? target : PICTURE_END_ROW;
	int const head = !active ? 0 : (BIT(column, 5) ? 16 : (column ^ 16));

	// Only the low bit of the row is held in the grid. Compare its head
	// with the display's half-line lookahead in a six-bit signed ring.
	u8 const grid = m_map_fetch[layer].grid;
	int const position = (BIT(grid, 6) << 5) | (BIT(grid, 5) ? 31 : (grid & 31));
	int const limit = ((row & 1) << 5) | (head & ((width == 16) ? 30 : 31));
	int const source_x = ((grid * 8 - regs[TILEMAP_SCROLL_X]) & 0x01ff) & -width;
	int const source_y = (row - ((row ^ BIT(grid, 6)) & 1) + regs[TILEMAP_SCROLL_Y]) & (0x100 - height);
	return {
		.index = u16(((source_y >> yshift) << (8 - xshift)) | ((source_x & 0xff) >> xshift)),
		.x = u16((source_x + regs[TILEMAP_SCROLL_X]) & 0x01ff),
		.y = u8((source_y - regs[TILEMAP_SCROLL_Y]) & 31),
		.displacement = u8((position - limit) & 63)
	};
}

void superxavix_video_device::request_map(u32 layer, video_counters const &beam)
{
	map_fetch &map = m_map_fetch[layer];
	if (map.pending || map.valid)
		return;
	u8 const *const regs = layer ? m_tilemap2_regs : m_tilemap1_regs;
	u8 const control = regs[TILEMAP_CTRL];
	if (!(control & TILEMAP_ENABLE))
		return;
	map_position const pos = map_coordinates(layer, beam);
	if (!BIT(pos.displacement, 5))
		return;

	// The attribute plane precedes the address bytes. Page zero is RAM.
	if (map.plane == 4)
		map.plane = (BIT(control, 3, 2) == 1) ? 0 : 1;
	u8 const page = regs[map.plane ? u32(map.plane - 1) : u32(TILEMAP_PLANE_HIGH)];
	map.address = ((u32(page) << 8) + pos.index) & 0x7fff;
	map.pending = true;
	m_fetch_request_cb(layer ? fetch_type::MAP2 : fetch_type::MAP1, false, map.address, 1);
}

void superxavix_video_device::scan_sprites(u64 now, video_counters const &beam, u32 &delay)
{
	// Sprite RAM has its own scanner. It advances one descriptor per clock
	// and stops on a selected descriptor until the address generator takes it.
	u64 const end = now + delay;
	if (m_scan_bytes || m_scan_time >= end)
		return;

	// Build the vertical candidate set once per row. Sprite Y writes patch
	// individual bits so the scanner can skip runs of absent descriptors.
	bool const active = beam.picture_y >= PICTURE_FIRST_ROW - 1 && beam.picture_y < PICTURE_END_ROW;
	if (active && m_scan_row != beam.picture_y)
	{
		m_scan_row = beam.picture_y;
		for (u32 group = 0; group < m_scan_mask.size(); ++group)
		{
			u64 mask = 0;
			for (u32 i = 0; i < 64; ++i)
				mask |= u64(sprite_on_row(group * 64 + i)) << i;
			m_scan_mask[group] = mask;
		}
	}
	if (!active || !(m_scan_mask[0] | m_scan_mask[1] | m_scan_mask[2] | m_scan_mask[3]))
	{
		m_scan_index += u8(end - m_scan_time);
		m_scan_time = end;
		return;
	}

	for (u32 step; m_scan_time < end; m_scan_time += step, m_scan_index += step)
	{
		u32 const bit = m_scan_index & 63;
		u64 const mask = m_scan_mask[m_scan_index >> 6] >> bit;
		if (!(mask & 1))
		{
			step = std::min<u64>(end - m_scan_time, std::min<u32>(64 - bit, std::countr_zero(mask)));
			continue;
		}
		u32 const position = (beam.picture_x + (m_scan_time - now) + 4 * PICTURE_PIXEL_CLOCKS) & 0x0fff;
		if (BIT(position, 11))
		{
			step = std::min<u64>(end - m_scan_time, 0x1000 - position);
			continue;
		}
		step = 1;
		int const ahead = position / PICTURE_PIXEL_CLOCKS;

		sprite_data const sprite = decode_sprite(m_scan_index);
		if (sprite.x <= -sprite.tile.width || sprite.x >= TILEMAP_WRAP_WIDTH
				|| sprite.y <= PICTURE_FIRST_ROW - sprite.tile.height || sprite.y >= PICTURE_END_ROW)
			continue;
		bool const next = (ahead >= 128) && (sprite.x < ahead - 128);
		if (!next && (sprite.x < ahead || sprite.x >= ahead + 128))
			continue;
		int const y = beam.picture_y + (next ? 1 : 0);
		int const row = y - sprite.y;
		if (y < PICTURE_FIRST_ROW || y >= PICTURE_END_ROW || row < 0 || row >= sprite.tile.height)
			continue;
		if (m_scan_time > now)
		{
			delay = m_scan_time - now;
			return;
		}

		m_scan_address = sprite.tile.address;
		m_scan_x = sprite.x & 0x01ff;
		m_scan_y = sprite.y & 31;
		m_scan_bytes = sprite.tile.width * sprite.tile.bpp / 8;
		m_scan_width = sprite.tile.width;
		m_scan_height = sprite.tile.height;
		m_scan_flip_y = sprite.tile.layout.flip_y;
		++m_scan_index;
		return;
	}
}

void superxavix_video_device::select_strip(u64 now, video_counters const &beam, u32 layer)
{
	// The address generator takes three clocks and the row selector one.
	// It can prepare a strip while the previous pixel request is in flight.
	m_strip_ready = now + 4;
	tile_data tile{};
	int x, y;
	if (layer == m_map_fetch.size())
	{
		tile.address = m_scan_address;
		tile.width = m_scan_width;
		tile.height = m_scan_height;
		tile.bpp = m_scan_bytes * 8 / tile.width;
		tile.layout.flip_y = m_scan_flip_y;
		x = m_scan_x;
		y = m_scan_y;
		m_scan_bytes = 0;
		m_scan_time = now + 1;
	}
	else
	{
		map_position const pos = map_coordinates(layer, beam);
		x = pos.x;
		y = pos.y;
		u8 const *const regs = layer ? m_tilemap2_regs : m_tilemap1_regs;
		u8 const format = regs[TILEMAP_FORMAT];
		u8 const mode = regs[TILEMAP_CTRL] & 7;
		u32 const mask = !mode ? 0xff : ((mode == 4 || mode == 7) ? 0xffffff : 0xffff);
		u32 const entry = m_map_fetch[layer].entry & mask;
		advance_map(layer);

		tile.bpp = BIT(format, 1, 3) + 1;
		tile.width = BIT(format, 4) ? 16 : 8;
		tile.height = BIT(format, 5) ? 16 : 8;
		tile.layout = decode_pixel_layout(BIT(format, 6, 2));
		// Use the renderer's segment mapping. There is no separate inline header read.
		tile.address = graphics_address(graphics_source::TILEMAP, mode, entry, tile.width * tile.height * tile.bpp / 8);
	}

	// The row selector uses the beam at the end of address conversion.
	// A sprite held waiting for the converter can miss its original row.
	video_counters target = beam;
	advance_counters(counter_parameters(), target, 3);
	bool const next = ((x + 128) & 0x01ff) < (((target.picture_x >> 3) + 96) & 0x01ff);
	int const row = (target.picture_y + (next ? 1 : 0) - y) & 31;
	if (row < tile.height)
	{
		m_strip_address = tile.row_address(row);
		m_strip_bytes = tile.width * tile.bpp / 8;
		m_strip_width = tile.width;
	}
}

void superxavix_video_device::decode_bytes(u64 now)
{
	// Returned bytes feed an eight-byte buffer. Track when the decoder
	// takes each byte of this strip, without scheduling individual pixels.
	// A byte fetch and a pixel output use separate decoder clocks.
	while (m_pixel_returned < m_pixel_bytes - m_pixel_remaining)
	{
		u32 const index = m_pixel_returned++;
		m_decoder_clock = std::max(m_decoder_clock, now + 1);
		m_decoder_reads[index] = m_decoder_clock;
		u32 const pixels = ((index + 1) * 8) / m_pixel_bpp - (index * 8) / m_pixel_bpp;
		// The display holds an occupied output register once per picture pixel.
		u32 const phase = (m_fetch_phase + m_decoder_clock) & 0x0fff;
		u32 const hold = ((3 - phase) & 7) + 1;
		m_decoder_clock += 1 + pixels + (!BIT(phase, 11) && hold > 1 && hold <= pixels);
	}
}

void superxavix_video_device::fetch_graphics(u64 now, video_counters const &beam, u32 &delay)
{
	decode_bytes(now);
	if (m_strip_bytes && !m_pixel_remaining)
	{
		// Parameters stay occupied until the decoder takes the last byte.
		u64 const ready = m_pixel_returned ? std::max(m_strip_ready, m_decoder_reads[m_pixel_returned - 1] + 1) : m_strip_ready;
		if (ready <= now)
		{
			m_pixel_address = m_strip_address;
			m_pixel_bytes = m_pixel_remaining = std::exchange(m_strip_bytes, 0);
			m_pixel_returned = 0;
			m_pixel_bpp = m_pixel_bytes * 8 / m_strip_width;
		}
		else
		{
			delay = std::min<u64>(delay, ready - now);
		}
	}

	scan_sprites(now, beam, delay);
	if (!m_strip_bytes && now >= m_strip_ready)
	{
		// Each text producer can preempt the one ahead of it when its
		// grid is falling behind. Otherwise sprites precede map 2 and map 1.
		u32 selected = m_map_fetch.size();
		bool valid = bool(m_scan_bytes);
		for (u32 i = m_map_fetch.size(); i-- > 0; )
		{
			if (!m_map_fetch[i].valid)
				continue;
			u8 const distance = map_coordinates(i, beam).displacement;
			if (!valid || (distance >= 32 && distance < 56))
			{
				selected = i;
				valid = true;
			}
		}
		if (valid)
		{
			select_strip(now, beam, selected);
			if (selected == m_map_fetch.size())
				scan_sprites(now, beam, delay);
		}
	}
	if (now < m_strip_ready && (!m_strip_bytes || !m_pixel_remaining))
		delay = std::min<u64>(delay, m_strip_ready - now);

	for (u32 i = 0; i < m_map_fetch.size(); ++i)
		request_map(i, beam);
	if (m_pixel_remaining && !m_pixel_request)
	{
		// Pixel addresses use the CPU's low-bus aliases. An external
		// request cannot cross an eight-byte boundary of the fetch buffer.
		u32 const bytes = std::min<u32>(m_pixel_remaining, 8 - (m_pixel_address & 7));
		u32 queued = 0;
		while (queued < m_pixel_returned && m_decoder_reads[m_pixel_returned - queued - 1] > now)
			++queued;
		// The capacity comparison uses four-bit arithmetic even for 8+8.
		if (((queued + bytes) & 15) > 8)
		{
			u64 const ready = m_decoder_reads[m_pixel_returned + bytes - 9];
			delay = std::min<u64>(delay, ready - now);
			return;
		}
		bool const external = BIT(m_pixel_address, 23) || BIT(m_pixel_address, 15);
		m_pixel_request = external ? bytes : 1;
		m_fetch_request_cb(fetch_type::PIXEL, external, m_pixel_address, m_pixel_request);
	}
}

void superxavix_video_device::advance_bitmap_pixels(u64 now)
{
	// Advance whole spans of the horizontal gate between pixel strobes.
	// The read pointer follows the horizontal gate even on blank lines.
	u32 const period = BIT(m_bitmap_params[BITMAP_RESOLUTION], 4, 4) + 1;
	u32 const bpp = BIT(m_bitmap_params[BITMAP_CTRL], 1, 3) + 1;
	u32 const left = get_u16le(&m_bitmap_params[BITMAP_LEFT]);
	u32 const right = get_u16le(&m_bitmap_params[BITMAP_RIGHT]);
	while (m_bitmap_pixel_clock <= now)
	{
		u32 const limit = m_bitmap_horizontal_gate ? right : left;
		u32 const pixels = std::min<u64>(1 + (now - m_bitmap_pixel_clock) / period, 1 + ((limit - m_bitmap_x) & 0x03ff));
		if (m_bitmap_horizontal_gate)
			m_bitmap_bits += pixels * bpp;
		m_bitmap_pixel_clock += pixels * period;
		m_bitmap_x = (m_bitmap_x + pixels) & 0x03ff;
		u32 const last = (m_bitmap_x - 1) & 0x03ff;
		if (last == right)
			m_bitmap_horizontal_gate = false;
		else if (last == left)
			m_bitmap_horizontal_gate = true;
	}
}

void superxavix_video_device::fetch_bitmap(u64 now, video_counters const &beam, u32 &delay)
{
	u8 const resolution = m_bitmap_params[BITMAP_RESOLUTION];
	u32 const restart = BIT(resolution, 0, 4);
	u32 const horizontal = beam.horizontal >> 1;
	if (horizontal < restart)
		delay = std::min(delay, restart - horizontal);
	else if ((horizontal == restart) && (now != m_bitmap_restart))
	{
		advance_bitmap_pixels(now);
		m_bitmap_restart = now;
		m_bitmap_pixel_clock = now + BIT(resolution, 4, 4) + 1;
		m_bitmap_x = m_bitmap_bits = 0;
		m_fetch_column = get_u16le(&m_bitmap_params[BITMAP_ADDRESS_LEFT]);
		advance_bitmap_row((beam.vertical >> 1) == 20, m_fetch_position, m_fetch_row);
	}
	refill_bitmap(now, delay);
}

void superxavix_video_device::refill_bitmap(u64 now, u32 &delay)
{
	u8 const mode = m_bitmap_params[BITMAP_CTRL];
	if (!BIT(mode, 0) || !m_fetch_row.enabled || m_bitmap_request
			|| m_fetch_column < get_u16le(&m_bitmap_params[BITMAP_ADDRESS_LEFT])
			|| m_fetch_column >= get_u16le(&m_bitmap_params[BITMAP_ADDRESS_RIGHT]))
		return;

	// The sixteen-byte ring has five-bit pointers. Refill when no more
	// than eight bytes are queued, even before horizontal display starts.
	advance_bitmap_pixels(now);
	u32 const fill = (m_fetch_column - (m_bitmap_bits >> 3)) & 31;
	if (fill <= 8)
	{
		u32 const base = u32(get_u16le(&m_bitmap_params[BITMAP_BASE])) << 11;
		u32 const address = (base + m_fetch_row.offset + m_fetch_column) & 0x07ffffff;
		bool const external = address >= 0x8000;
		m_bitmap_request = external ? 8 : 1;
		m_fetch_request_cb(fetch_type::BITMAP, external, address, m_bitmap_request);
	}
	else
	{
		u32 const left = get_u16le(&m_bitmap_params[BITMAP_LEFT]);
		u32 const wait = m_bitmap_horizontal_gate ? 0 : ((left - m_bitmap_x) & 0x03ff) + 1;
		u32 const period = BIT(m_bitmap_params[BITMAP_RESOLUTION], 4, 4) + 1;
		u32 const bits = (fill - 8) * 8 - (m_bitmap_bits & 7);
		u32 const pixels = (bits - 1) / (BIT(mode, 1, 3) + 1);
		delay = std::min<u64>(delay, m_bitmap_pixel_clock - now + (wait + pixels) * period);
	}
}

//-------------------------------------------------
//  Picture Timing and Interrupt Scheduling
//-------------------------------------------------

void xavix_video_device::schedule_picture_irqs()
{
	// Picture counters schedule the arena IRQ. Other video interrupts
	// and partial updates use the raster position.
	u32 const arena = ((m_arena_ctrl & ARENA_IRQ_ENABLE) && !m_arena_irq_pending) ? PREDICT_ARENA : 0;
	picture_event_delays const next = predict_picture_delays(PREDICT_FIELD | arena);
	m_video_counter_timer->adjust(next.field);
	if (!m_arena_irq_timer->enabled() || !m_arena_irq_timer->remaining().is_zero())
		m_arena_irq_timer->adjust(next.arena);
}

void superxavix_video_device::schedule_picture_irqs()
{
	u32 const arena = ((m_arena_ctrl & ARENA_IRQ_ENABLE) && !m_arena_irq_pending) ? PREDICT_ARENA : 0;
	picture_event_delays const next = predict_picture_delays(PREDICT_FIELD | PREDICT_NMI | PREDICT_RASTER | arena);

	// Reconsider unreachable comparisons at the next field boundary, without
	// cancelling a comparison that occurs on the boundary itself.
	m_video_counter_timer->adjust(next.field);
	if (!m_picture_nmi_timer->enabled() || !m_picture_nmi_timer->remaining().is_zero())
		m_picture_nmi_timer->adjust(next.nmi);
	if (!m_video_field_timer->enabled() || !m_video_field_timer->remaining().is_zero())
		m_video_field_timer->adjust(next.field);
	if (!m_raster_irq_timer->enabled() || !m_raster_irq_timer->remaining().is_zero())
		m_raster_irq_timer->adjust(next.raster, 0);
	if (!m_arena_irq_timer->enabled() || !m_arena_irq_timer->remaining().is_zero())
		m_arena_irq_timer->adjust(next.arena);
}

TIMER_CALLBACK_MEMBER(xavix_video_device::counter_field_start)
{
	sync_video_counters();
	schedule_picture_irqs();
}

TIMER_CALLBACK_MEMBER(superxavix_video_device::picture_nmi)
{
	sync_video_counters();
	// Finish this native field before software replaces its picture data.
	// TODO: Align partial updates with the picture counters rather than the approximate raster origin.
	update_bitmap_rows(screen().vpos());
	screen().update_partial(screen().visible_area().bottom());
	raise_vblank_nmi();
	m_picture_nmi_timer->adjust(predict_picture_delays(PREDICT_NMI).nmi);
}

void superxavix_video_device::schedule_raster_irq()
{
	m_raster_irq_timer->adjust(predict_picture_delays(PREDICT_RASTER).raster, 0);
}

TIMER_CALLBACK_MEMBER(superxavix_video_device::video_field_start)
{
	sync_video_counters();
	m_video_field_phase = BIT(m_video_counters.horizontal, 12) ^ BIT(m_video_counters.vertical, 0);
	m_video_field_timer->adjust(predict_picture_delays(PREDICT_FIELD).field);

	// Sample presentation geometry at the native field boundary. An independent
	// screen callback can catch a temporary blanking-line period adjustment and
	// incorrectly apply it to every line, resizing the displayed picture.
	video_timing const timing = calculate_video_timing();
	if (timing != m_video_timing)
	{
		m_video_timing = timing;
		apply_video_timing();
	}
}

void superxavix_video_device::video_position_regs_w(offs_t offset, u8 data)
{
	data &= POSITION_MASK[offset];
	LOG("%s video_position_regs_w %02x %02x\n", machine().describe_context(), offset, data);
	if (data != m_video_position_regs[offset])
		screen().update_partial(screen().vpos());
	sync_video_counters();
	m_video_position_regs[offset] = data;
	schedule_picture_irqs();
	schedule_fetches();
}

//-------------------------------------------------
//  Video Status and Control
//-------------------------------------------------

u8 xavix_video_device::video_status_r()
{
	// Bit 4 is the original one-bit video-system selector: clear for NTSC and set for PAL.
	// Monster Truck selects between separate PAL and NTSC test-screen graphics at 0x1854c;
	// Card Night likewise has separate regional tilesets.  Both test bit 4.
	return (m_video_standard == video_standard::PAL) ? 0x10 : 0x00;
}

u8 superxavix_video_device::video_status_r()
{
	// Bit 4 reports the video-system input. Bit 7 independently selects PAL colour
	// mode and initially matches bit 4; only these default values are returned here.
	// Super XaviX PAL startup code checks both bits together.
	return (m_video_standard == video_standard::PAL) ? 0x90 : 0x00;
}

TIMER_CALLBACK_MEMBER(xavix_video_device::fixed_picture_nmi)
{
	// Finish this field before the handler can replace tile or sprite data.
	screen().update_partial(screen().vpos());
	raise_vblank_nmi();
}

void xavix_video_device::raise_vblank_nmi()
{
	if (m_video_ctrl & VIDEO_VBLANK_NMI_ENABLE)
	{
		m_nmi_cb(1);
		m_video_ctrl |= VIDEO_VBLANK_NMI_PENDING;
	}
}

u8 xavix_video_device::video_ctrl_r()
{
	// Bits 7 and 6 report pending vertical and raster interrupts;
	// bits 5 and 4 enable the respective sources. Bits 3-0 read as zero.

	if (!machine().side_effects_disabled())
		LOGMASKED(LOG_IRQ, "%s: video_ctrl_r %02x\n", machine().describe_context(), m_video_ctrl);
	return m_video_ctrl;
}

void xavix_video_device::video_ctrl_w(u8 data)
{
	u8 const old_ctrl = m_video_ctrl;

	// Pending flags are read-only status with write-one-to-clear semantics.
	// Preserve enabled requests across writes that do not acknowledge them.
	m_video_ctrl = (m_video_ctrl & (VIDEO_RASTER_IRQ_PENDING | VIDEO_VBLANK_NMI_PENDING))
			| (data & (VIDEO_RASTER_IRQ_ENABLE | VIDEO_VBLANK_NMI_ENABLE));

	// Acknowledging or disabling either source clears its pending request.
	if ((data & VIDEO_RASTER_IRQ_PENDING) || !(data & VIDEO_RASTER_IRQ_ENABLE))
		m_video_ctrl &= ~VIDEO_RASTER_IRQ_PENDING;

	if ((data & VIDEO_VBLANK_NMI_PENDING) || !(data & VIDEO_VBLANK_NMI_ENABLE))
	{
		m_video_ctrl &= ~VIDEO_VBLANK_NMI_PENDING;
		m_nmi_cb(0);
	}

	update_video_irq_source();

	LOGMASKED(LOG_IRQ, "%s: [irq] display control %02x -> %02x beam=%d,%d\n",
			machine().describe_context(), old_ctrl, m_video_ctrl, screen().vpos(), screen().hpos());
}

//-------------------------------------------------
//  Video IRQ Output and Raster Interrupts
//-------------------------------------------------

void xavix_video_device::update_video_irq_source()
{
	m_irq_cb((m_video_ctrl & VIDEO_RASTER_IRQ_PENDING)
			|| (m_arena_irq_pending && (m_arena_ctrl & ARENA_IRQ_ENABLE))
			|| (m_sprite_dma_ctrl & SPRITE_DMA_COMPLETE));
}

TIMER_CALLBACK_MEMBER(xavix_video_device::raster_irq_gen)
{
	if (m_video_ctrl & VIDEO_RASTER_IRQ_ENABLE)
	{
		LOGMASKED(LOG_IRQ, "[irq] raster compare beam=%d,%d target=%02x,%02x\n",
				screen().vpos(), screen().hpos(), m_raster_irq_y[0], m_raster_irq_x[0]);
		m_video_ctrl |= VIDEO_RASTER_IRQ_PENDING;
		update_video_irq_source();

		// The comparison uses picture rows, which need not share the screen's
		// scanline origin. Finish that row before software changes the tilemaps.
		screen().update_partial(m_raster_irq_y[0] - counter_offset().second + render_offset().second);
	}
	schedule_raster_irq();
}

void xavix_video_device::schedule_raster_irq()
{
	auto const [xoffset, yoffset] = counter_offset();
	int const row = m_raster_irq_y[0] - yoffset;
	// Off-field comparisons must not wrap to row zero and render the next field during sprite DMA.
	m_raster_irq_timer->adjust((row >= 0 && row < screen().height())
			? screen().time_until_pos(row, m_raster_irq_x[0] - xoffset) : attotime::never, 0);
}

void xavix_video_device::raster_irq_x_w(u8 data)
{
	LOG("%s: raster_irq_x_w %02x\n", machine().describe_context(), data);
	m_raster_irq_x[0] = data;
	schedule_raster_irq();
}

void xavix_video_device::raster_irq_y_w(u8 data)
{
	LOG("%s: raster_irq_y_w %02x\n", machine().describe_context(), data);
	m_raster_irq_y[0] = data;

	schedule_raster_irq();
}

//-------------------------------------------------
//  Arena Interrupts
//-------------------------------------------------

u8 xavix_video_device::arena_start_r()
{
	if (!machine().side_effects_disabled())
		LOGMASKED(LOG_IRQ, "%s: arena_start_r %02x\n", machine().describe_context(), m_arena_start);
	return m_arena_start;
}

void xavix_video_device::arena_start_w(u8 data)
{
	LOG("%s: arena_start_w %02x\n", machine().describe_context(), data);
	sync_video_counters();
	if (data != m_arena_start)
	{
		screen().update_partial(screen().vpos());
		m_arena_start = data;
	}
	schedule_arena_irq();
}

u8 xavix_video_device::arena_end_r()
{
	if (!machine().side_effects_disabled())
		LOG("%s: arena_end_r\n", machine().describe_context());
	return m_arena_end;
}

void xavix_video_device::arena_end_w(u8 data)
{
	LOG("%s: arena_end_w %02x\n", machine().describe_context(), data);
	sync_video_counters();
	if (data != m_arena_end)
	{
		screen().update_partial(screen().vpos());
		m_arena_end = data;
	}
	schedule_arena_irq();
}

u8 xavix_video_device::arena_ctrl_r()
{
	// Debugger reads predict the current state without advancing IRQs or saved counters.
	video_counters counters = m_video_counters;
	arena_state arena = m_arena;
	bool pending = m_arena_irq_pending;
	if (machine().side_effects_disabled())
	{
		u64 const ticks = attotime_to_clocks(machine().time());
		if (ticks > m_video_counter_ticks)
			pending |= advance_arena(counter_parameters(), counters, arena, ticks - m_video_counter_ticks) && (m_arena_ctrl & ARENA_IRQ_ENABLE);
	}
	else
	{
		sync_video_counters();
		arena = m_arena;
		pending = m_arena_irq_pending;
	}
	return m_arena_ctrl | (arena.flag ? ARENA_STATUS_ACTIVE : 0) | (pending ? ARENA_STATUS_PENDING : 0);
}

void xavix_video_device::arena_ctrl_w(u8 data)
{
	sync_video_counters();
	u8 const control = data & (ARENA_SIDE | ARENA_IRQ_ENABLE);
	if ((control ^ m_arena_ctrl) & ARENA_SIDE)
		screen().update_partial(screen().vpos());
	m_arena_ctrl = control;
	if ((data & ARENA_STATUS_PENDING) || !(control & ARENA_IRQ_ENABLE))
		m_arena_irq_pending = false;
	update_video_irq_source();
	schedule_arena_irq();
}

TIMER_CALLBACK_MEMBER(xavix_video_device::arena_irq_gen)
{
	sync_video_counters();
	schedule_arena_irq();
}

void xavix_video_device::schedule_arena_irq()
{
	// Preserve a comparison due now when presentation timing changes or a state is loaded.
	sync_video_counters();
	m_arena_irq_timer->adjust(((m_arena_ctrl & ARENA_IRQ_ENABLE) && !m_arena_irq_pending)
			? predict_picture_delays(PREDICT_ARENA).arena : attotime::never);
}
