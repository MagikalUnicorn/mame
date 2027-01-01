// license:BSD-3-Clause
// copyright-holders:David Haywood, MagikalUnicorn
/***************************************************************************

    Graphics decoding and rendering for the XaviX video devices. Implements
    tile and sprite decoding, layer composition, bitmap mixing and RGB output,
    including palette transparency, colour effects and noise. Graphics data
    is fetched through the configured bus callbacks.

    TODO:
    - Retain intra-line arena gate history for live writes and counter
      reloads.
    - Account for retained picture-row phase in progressive modes and
      per-line counter changes.
    - Verify output delay, sampling phase and NTSC/PAL bitmap origins on
      hardware.
    - Recheck the remaining arena-boundary discrepancies in Monster
      Truck, Snowboard and Taito Nostalgia.

***************************************************************************/

#include "emu.h"
#include "xavix_video.h"

#include "cpu/m6502/xavix_bus_timing.h"
#include "drawgfx.h"

#include "util/multibyte.h"

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <numbers>

#define LOG_TILEMAP       (1U << 1)
#define LOG_INLINE_HEADER (1U << 2)
#define LOG_SPRITES       (1U << 3)

#define VERBOSE 0
#include "logmacro.h"


u8 xavix_video_device::packed_reader::read(u32 bits)
{
	assert(bits >= 1 && bits <= 8);
	// Retain unused low-first bits, fetching each mapped byte only when needed.
	if (m_bits < bits)
	{
		m_data |= u32(m_read(m_address++ & 0x07ffffff)) << m_bits;
		m_bits += 8;
	}
	u8 const data = BIT(m_data, 0, bits);
	m_data >>= bits;
	m_bits -= bits;
	return data;
}

void xavix_video_device::packed_reader::skip(u32 bits)
{
	if (bits <= m_bits)
	{
		m_data >>= bits;
		m_bits -= bits;
		return;
	}

	// Advance the packed stream while preserving the callback order.
	bits -= m_bits;
	while (bits >= 8)
	{
		m_read(m_address++ & 0x07ffffff);
		bits -= 8;
	}
	m_bits = bits ? 8 - bits : 0;
	m_data = bits ? (m_read(m_address++ & 0x07ffffff) >> bits) : 0;
}

//-------------------------------------------------
//  Colour Conversion and Output
//-------------------------------------------------

u16 xavix_video_device::replace_pen_lightness(u16 palette_data, u16 lightness)
{
	lightness &= 0x3f;
	palette_data &= ~0x1f00;
	palette_data &= ~0x8000;
	palette_data |= (lightness & 0x3e) << 7;
	palette_data |= (lightness & 0x01) << 15;
	return palette_data;
}

u16 xavix_video_device::replace_pen_saturation(u16 palette_data, u16 saturation)
{
	saturation &= 0x0f;
	palette_data &= ~0x00e0;
	palette_data &= ~0x4000;
	palette_data |= (saturation & 0x0e) << 4;
	palette_data |= (saturation & 0x01) << 14;
	return palette_data;
}

u16 xavix_video_device::replace_pen_hue(u16 palette_data, u16 hue)
{
	hue &= 0x3f;
	palette_data &= ~0x001f;
	palette_data &= ~0x2000;
	palette_data |= (hue & 0x3e) >> 1;
	palette_data |= (hue & 0x01) << 13;
	return palette_data;
}

u8 xavix_video_device::pen_lightness(u16 palette_data)
{
	return bitswap<6>(palette_data, 12, 11, 10, 9, 8, 15);
}

u8 xavix_video_device::pen_saturation(u16 palette_data)
{
	return bitswap<4>(palette_data, 7, 6, 5, 14);
}

u8 xavix_video_device::pen_hue(u16 palette_data)
{
	return bitswap<6>(palette_data, 4, 3, 2, 1, 0, 13);
}

const std::array<std::array<double, 2>, 48> xavix_video_device::HUE_IQ = []
{
	std::array<std::array<double, 2>, 48> result;
	for (u32 hue = 0; hue < result.size(); ++hue)
	{
		double const angle = (18.0 - 7.5 * hue) * (std::numbers::pi / 180.0);
		result[hue] = { std::cos(angle), std::sin(angle) };
	}
	return result;
}();

rgb_t xavix_video_device::pen_color(u16 palette_data)
{
	u8 const lightness = pen_lightness(palette_data);
	u8 const saturation = pen_saturation(palette_data);
	u8 const hue = pen_hue(palette_data) % HUE_IQ.size();

	double const y = lightness / 47.0;
	double const chroma = (2.0 * saturation) / 47.0;
	auto const [i_scale, q_scale] = HUE_IQ[hue];
	double const i = chroma * i_scale;
	double const q = chroma * q_scale;
	double const r = y + 0.9563 * i + 0.6210 * q;
	double const g = y - 0.2721 * i - 0.6474 * q;
	double const b = y - 1.1070 * i + 1.7046 * q;

	auto const component = [] (double value) { return u8(255.0 * std::clamp(value, 0.0, 1.0)); };
	return rgb_t(component(r), component(g), component(b));
}

rectangle xavix_video_device::arena_effect_area() const
{
	// The colour-effects gate applies after composition within picture Y16-239.
	// If the trailing comparison is missed, the gate returns to its preset at counter X256.
	// TODO: Retain intra-line gate history for live writes and active-display counter reloads.

	bool const side = bool(m_arena_ctrl & ARENA_SIDE);
	int const first = side ? m_arena_end : m_arena_start;
	int const second = side ? m_arena_start : m_arena_end;
	auto const [xoffset, yoffset] = counter_offset();
	int end = ((second < first) ? TILEMAP_WRAP_WIDTH : second) * m_video_hres_scale - xoffset;

	// Equal comparisons produce a short pulse. It covers one pixel on original
	// XaviX and the first three of four output samples on SuperXaviX.
	if (first == second)
		end += (m_video_hres_scale == 1) ? 1 : 3;

	return rectangle(first * m_video_hres_scale - xoffset, end - 1,
			PICTURE_FIRST_ROW - yoffset, PICTURE_END_ROW - 1 - yoffset);
}

u16 xavix_video_device::apply_color_effect(u16 data, u8 noise) const
{
	u8 const control = m_color_effect[2];
	u8 hue = pen_hue(data);
	u8 saturation = pen_saturation(data);
	u8 lightness = pen_lightness(data);

	if (control & COLOR_EFFECT_HUE)
		hue = ((m_color_effect[0] & 0x1f) << 1) | BIT(m_color_effect[1], 5);
	if (control & COLOR_EFFECT_INVERT)
	{
		u8 const section = hue >> 3;
		hue = (((section + ((section < 3) ? 3 : 5)) & 7) << 3) | (hue & 7);
	}

	if (control & COLOR_EFFECT_SATURATION)
		saturation = ((m_color_effect[0] >> 5) << 1) | BIT(m_color_effect[1], 6);
	if (control & COLOR_EFFECT_DIM)
		saturation >>= 1;

	if (control & COLOR_EFFECT_LIGHTNESS)
		lightness = ((m_color_effect[1] & 0x1f) << 1) | BIT(m_color_effect[1], 7);
	if (control & COLOR_EFFECT_DIM)
		lightness = BIT(lightness, 1, 4);
	if (control & COLOR_EFFECT_INVERT)
		lightness = (~lightness - 16) & 0x3f;

	// Full noise on original XaviX merges grey levels 16 and 24, and 32 and 40.
	// SuperXaviX applies the mask one bit lower, to lightness bits 0-2.
	noise &= control >> 5;
	lightness ^= (m_noise_mode == noise_mode::SERIAL) ? (noise << 1) : noise;

	data = replace_pen_hue(data, hue);
	data = replace_pen_saturation(data, saturation);
	return replace_pen_lightness(data, lightness);
}

void xavix_video_device::draw_output(screen_device &screen, bitmap_rgb32 &bitmap, const rectangle &cliprect)
{
	if (cliprect.empty())
		return;

	pen_t const *const palette = this->palette().pens();
	bool const side = bool(m_arena_ctrl & ARENA_SIDE);
	rectangle const area = arena_effect_area() & cliprect;
	if (!m_color_effect[2] || (!side && area.empty()))
	{
		for (int y = cliprect.top(); y <= cliprect.bottom(); ++y)
			draw_scanline16(bitmap, cliprect.left(), y, cliprect.width(), &m_pen_bitmap.pix(y, cliprect.left()), palette);
		return;
	}

	// Each row has at most three palette spans; outside the rectangle the gate is preset.
	std::array<int, 4> const edges{
		cliprect.left(),
		area.empty() ? cliprect.left() : area.left(),
		area.empty() ? cliprect.left() : area.right() + 1,
		cliprect.right() + 1
	};
	pen_t const *const outside = side ? m_color_effect_palette.get() : palette;
	pen_t const *const inside = side ? palette : m_color_effect_palette.get();
	auto const span_palette = [&area, inside, outside] (u32 span, int y)
	{
		return ((span == 1) && (y >= area.top()) && (y <= area.bottom())) ? inside : outside;
	};

	u32 const entries = this->palette().entries();
	if (!m_color_effect_palette_valid)
	{
		u32 const noise_levels = (m_color_effect[2] >> 5) ? COLOR_EFFECT_NOISE_LEVELS : 1;
		for (u32 noise = 0; noise < noise_levels; ++noise)
		{
			for (u32 pen = 0; pen < entries; ++pen)
				m_color_effect_palette[noise * entries + pen] = pen_color(apply_color_effect(palette_data(pen), noise));
		}
		m_color_effect_palette_valid = true;
	}

	if (!(m_color_effect[2] >> 5))
	{
		for (u32 span = 0; span < edges.size() - 1; ++span)
		{
			if (edges[span] == edges[span + 1])
				continue;
			for (int y = cliprect.top(); y <= cliprect.bottom(); ++y)
				draw_scanline16(bitmap, edges[span], y, edges[span + 1] - edges[span], &m_pen_bitmap.pix(y, edges[span]), span_palette(span, y));
		}
		return;
	}

	u32 state = video_noise_state();
	u8 noise = 0;
	// Retain fractional master clocks scaled by ATTOSECONDS_PER_SECOND.
	u64 clock_phase = 0;
	u64 const scaled_clocks_per_pixel = u64(screen.pixel_period().as_attoseconds()) * clock();
	auto const next_noise = [this, &state, &noise, &clock_phase, scaled_clocks_per_pixel] ()
	{
		if (m_noise_mode == noise_mode::SERIAL)
			noise = ((noise << 1) | BIT(state, 0)) & (COLOR_EFFECT_NOISE_LEVELS - 1);
		else
			noise = bitswap<COLOR_EFFECT_NOISE_BITS>(state, 11, 7, 0);

		clock_phase += scaled_clocks_per_pixel;
		u32 const clocks = clock_phase / ATTOSECONDS_PER_SECOND;
		clock_phase %= ATTOSECONDS_PER_SECOND;
		state = advance_video_noise_state(state, clocks);
		return noise;
	};

	// Original XaviX noise follows a three-pixel shift pattern. Prime the
	// window even for single-pixel reads. The generator phase is unknown.
	if (m_noise_mode == noise_mode::SERIAL)
	{
		for (u32 i = 1; i < COLOR_EFFECT_NOISE_BITS; ++i)
			next_noise();
	}

	for (int y = cliprect.top(); y <= cliprect.bottom(); ++y)
	{
		u32 *const pixels = &bitmap.pix(y);
		u16 const *const pens = &m_pen_bitmap.pix(y);

		for (u32 span = 0; span < edges.size() - 1; ++span)
		{
			pen_t const *const colors = span_palette(span, y);
			u32 const noise_stride = (colors == palette) ? 0 : entries;
			for (int x = edges[span]; x < edges[span + 1]; ++x)
				pixels[x] = colors[next_noise() * noise_stride + pens[x]];
		}
	}
}

//-------------------------------------------------
//  Graphics Addressing and Tilemaps
//-------------------------------------------------

u32 xavix_video_device::classic_segment_base(u32 segment) const
{
	return u32(get_u16le(&m_segment_regs[segment * 2])) << 8;
}

u32 xavix_video_device::graphics_segment_base(u32 segment) const
{
	return classic_segment_base(segment);
}

u32 superxavix_video_device::graphics_segment_base(u32 segment) const
{
	u32 const base = classic_segment_base(segment);
	// domdance uses both tables concurrently, while ndpmj and ban_bkgj use the
	// extended entry with the ordinary one clear.
	return base ? base : get_u32le(&m_extended_segment_regs[segment * 4]);
}

u32 xavix_video_device::extended_graphics_segment_base(u32 segment) const
{
	u16 const segment_data = get_u16le(&m_segment_regs[segment * 2]);
	return (u32(segment_data & 0x07) << 24) | (u32(segment_data >> 3) << 11);
}

u32 superxavix_video_device::extended_graphics_segment_base(u32 segment) const
{
	return get_u32le(&m_extended_segment_regs[segment * 4]) & 0x07fff800;
}

u32 xavix_video_device::graphics_address(graphics_source source, u8 mode, u32 entry, u32 tile_bytes) const
{
	bool const sprite = source == graphics_source::SPRITE;

	switch (mode)
	{
	case 0x00: // 8-bit tile number
	case 0x01: // 16-bit tile number
		// Tile-number addressing scales by tile dimensions and colour depth.
		entry = entry * tile_bytes + (sprite ? graphics_segment_base(0) : classic_segment_base(0));
		return sprite ? (entry & 0x07ffffff) : entry;

	case 0x02: // Segmented address in eight-byte units
	case 0x03: // Segmented byte address; epo_stad uses this for its dialog backdrop after repeated strikes.
	{
		u32 const shift = (mode == 0x02) ? 16 : 12;
		if (mode == 0x02)
			entry *= 8;
		u32 const segment = BIT(entry, shift, 4);
		// Segmented sprites use the classic table; tilemaps also allow the extended fallback.
		return BIT(entry, 0, shift) + (sprite ? classic_segment_base(segment) : graphics_segment_base(segment));
	}

	case 0x04: // 24-bit byte address
		return entry;

	case 0x05: // Extended-segment tile number
		// ban_bkgj and xavgolf exercise the extended tile-number mode.
		return (entry * tile_bytes + extended_graphics_segment_base(0)) & 0x07ffffff;

	case 0x06: // Extended-segment address in eight-byte units
		return (extended_graphics_segment_base(BIT(entry, 13, 3)) + ((entry & 0x1fff) << 3)) & 0x07ffffff;

	case 0x07: // 24-bit address in eight-byte units
		// anpanmdx exercises the 24-bit eight-byte-aligned path.
		return entry * 8;
	}
	return entry;
}

auto xavix_video_device::decode_inline_header(tile_data &tile) const -> inline_header
{
	// Only original XaviX needs the individual external command addresses.
	// Count back from the end of the header, including skipped bytes.
	bool const original = type() == XAVIX_VIDEO;
	offs_t const start = tile.address;
	u64 commands = 0;
	auto const read_header = [this, &tile, &commands, original] ()
	{
		offs_t const address = tile.address++ & 0x07ffffff;
		if (original)
			commands = (commands << 1) | xavix_bus_timing::external_access(address);
		return m_video_read_cb(address);
	};
	u8 header = read_header();
	// Only the first command supplies palette and orientation attributes.
	tile.palette = header >> 4;
	// Bit 0 enables the horizontal and vertical orientation fields in bits 2 and 3.
	bool const flip_x = BIT(header, 0) && BIT(header, 2);
	bool const flip_y = BIT(header, 0) && BIT(header, 3);
	tile.layout.flip_x ^= flip_x;
	tile.layout.flip_y ^= flip_y;
	LOGMASKED(LOG_INLINE_HEADER, "[inline] first=%02x palette=%x flip=%d,%d\n", header, tile.palette, flip_x, flip_y);

	// Original XaviX terminates a packet with an even format byte.
	// Limit the search in case the map points at unpopulated memory.
	for (int i = 1; i < 32; ++i)
	{
		if (original ? !BIT(header, 0) : ((header & 0x0f) == INLINE_HEADER_END))
			break;

		// Odd commands can skip the following byte without fetching it.
		if (original && BIT(header, 1))
		{
			++tile.address;
			commands <<= 1;
		}
		header = read_header();
		LOGMASKED(LOG_INLINE_HEADER, "[inline] command=%02x\n", header);
	}
	if (original && !BIT(header, 0))
		tile.bpp = BIT(header, 1, 3) + 1;
	return { commands, tile.address - start };
}

auto xavix_video_device::tilemap_layout(int layer) const -> tilemap_geometry
{
	u8 const *const regs = m_tilemap_regs[layer];
	int const width = 8 << BIT(regs[TILEMAP_FORMAT], 4);
	int const height = 8 << BIT(regs[TILEMAP_FORMAT], 5);
	int const scroll_x = regs[TILEMAP_SCROLL_X];
	return { width, height, scroll_x, regs[TILEMAP_SCROLL_Y], TILEMAP_WRAP_WIDTH / width, -scroll_x & (width - 1) };
}

int xavix_video_device::tilemap_geometry::fetch_end(int x) const
{
	// A partial first tile takes a full slot and the last slot ends at the picture edge.
	return std::min((x + phase) | (width - 1), TILEMAP_WRAP_WIDTH - 1);
}

template <typename Visitor>
u32 xavix_video_device::for_each_tile(int layer, tilemap_geometry const &map, int first, int last, Visitor &&visit, tilemap_slots *planes) const
{
	u8 const *const regs = m_tilemap_regs[layer];
	// Bit 7 gates the entire layer.
	if (!(regs[TILEMAP_CTRL] & TILEMAP_ENABLE))
		return 0;

	u8 const format = regs[TILEMAP_FORMAT];
	u8 const mode = regs[TILEMAP_CTRL] & 0x07;
	u8 const attribute_source = regs[TILEMAP_CTRL] & (TILEMAP_ATTRIBUTES | TILEMAP_INLINE_HEADER);
	bool const use_inline_header = attribute_source == TILEMAP_INLINE_HEADER;
	bool const retained_bank = (type() == XAVIX_VIDEO) && !attribute_source && (mode >= 5);

	tile_data const defaults{
		.address = 0,
		.bpp = ((format & 0x0e) >> 1) + 1,
		.width = map.width,
		.height = map.height,
		.palette = regs[TILEMAP_PALETTE_PRIORITY] >> 4,
		.priority = regs[TILEMAP_PALETTE_PRIORITY] & 0x0f,
		.layout = decode_pixel_layout(BIT(format, 6, 2))
	};
	int const yoffset = picture_offset().second;
	LOGMASKED(LOG_TILEMAP, "[tilemap] layer=%d pages=%02x/%02x/%02x format=%02x scroll=%02x,%02x palette=%02x control=%02x\n",
			layer, regs[TILEMAP_PLANE_LOW], regs[TILEMAP_PLANE_MIDDLE], regs[TILEMAP_PLANE_HIGH], format,
			map.scroll_x, map.scroll_y, regs[TILEMAP_PALETTE_PRIORITY], regs[TILEMAP_CTRL]);

	u32 plane_reads = 0;
	for (int line = first; line <= last; ++line)
	{
		int const source_line = (line + yoffset) & 0x01ff;
		int const tile_row = map.row(source_line);
		int const tile_line = (source_line + map.scroll_y) & (map.height - 1);
		// No new tile row is fetched at picture Y240 or below, but a scrolled tile
		// fetched above the boundary can finish.  Test its top before scroll wrapping.
		if (source_line - tile_line >= PICTURE_END_ROW)
			continue;

		// rad_mtrk test mode points the tile planes at the fixed text-array window
		// supplied by the memory map rather than ordinary RAM.
		for (int tile_column = 0; tile_column < map.columns; tile_column++)
		{
			auto const read_plane = [this, &map, tile_row, tile_column, &plane_reads, planes] (u8 page)
			{
				++plane_reads;
				if (planes)
					++(*planes)[tile_column];
				return m_video_read_cb(map.address(page, tile_row, tile_column));
			};

			u32 tile = read_plane(regs[TILEMAP_PLANE_LOW]);

			// The 8-bit tile-number mode has no middle tile plane.
			if (mode != 0x00)
				tile |= u32(read_plane(regs[TILEMAP_PLANE_MIDDLE])) << 8;

			// On original XaviX, modes 5-7 with register attributes use the
			// last bank from mode 4 without fetching a third plane.
			if (retained_bank)
				tile |= u32(m_tilemap_bank[layer]) << 16;
			else if (!use_inline_header && ((mode == 0x04) || (mode == 0x07)))
				tile |= u32(read_plane(regs[TILEMAP_PLANE_HIGH])) << 16;

			// Tile entry zero is empty in every observed mode, and inline mode has no
			// valid data packet there. A separate solid-fill meaning has not been found.
			if (tile == 0)
				continue;

			tile_data data = defaults;
			// Inline tile numbers use the map depth to locate the header.
			// The header then supplies the depth of the pixel data.
			if (!use_inline_header || ((mode == 0x01) && (type() == XAVIX_VIDEO)))
			{
				data.address = retained_bank ? tile : graphics_address(graphics_source::TILEMAP, mode, tile, data.height * data.width * data.bpp / 8);

				// Attribute modes take palette and priority from the third tile plane.
				if (attribute_source == TILEMAP_ATTRIBUTES)
				{
					u8 const attributes = read_plane(regs[TILEMAP_PLANE_HIGH]);
					data.palette = attributes >> 4;
					data.priority = attributes & 0x0f;
				}
			}
			else
			{
				LOGMASKED(LOG_INLINE_HEADER, "[inline] layer=%d entry=%04x position=%d,%d\n",
						layer, tile, ((tile_column * map.width) + map.scroll_x) & (TILEMAP_WRAP_WIDTH - 1),
						(source_line - tile_line) & (TILEMAP_WRAP_HEIGHT - 1));

				if (mode == 0x04)
				{
					// multiplt uses 24-bit inline packets for its 3D driving sections.
					data.address = tile | (u32(read_plane(regs[TILEMAP_PLANE_HIGH])) << 16);
				}
				else
				{
					// rad_mtrk uses 16-bit segmented inline packets.
					u32 const segment = BIT(tile, 12, 4);
					data.address = (tile & 0x0fff)
							+ (u32(get_u16le(&m_segment_regs[segment * 2])) << 8);
				}
			}

			auto const header = use_inline_header ? decode_inline_header(data) : inline_header{};
			visit(data, (tile_column * map.width) + map.scroll_x, line, tile_line, header);
		}
	}
	return plane_reads;
}

void xavix_video_device::draw_tilemaps(const rectangle &cliprect)
{
	int const xoffset = picture_offset().first;
	tilemap_pair const maps{ tilemap_layout(0), tilemap_layout(1) };
	for (int layer = 0; layer < 2; ++layer)
	{
		auto const *const ties = (layer && (type() == XAVIX_VIDEO)) ? &maps : nullptr;
		for_each_tile(layer, maps[layer], cliprect.top(), cliprect.bottom(), [this, &cliprect, xoffset, ties] (tile_data const &tile, int x, int y, int line, inline_header)
		{
			draw_tile_line(cliprect, tile, x, y, line, xoffset, ties);
			// Tilemap X positions wrap at 256 pixels.
			draw_tile_line(cliprect, tile, x - TILEMAP_WRAP_WIDTH, y, line, xoffset, ties);
		});
	}
}

//-------------------------------------------------
//  Pixel Layout and Positioning
//-------------------------------------------------

auto xavix_video_device::decode_pixel_layout(u8 flags) const -> pixel_layout
{
	// Earlier generations use conventional horizontal and vertical orientation.
	return {
		.flip_x = bool(BIT(flags, 0)),
		.flip_y = bool(BIT(flags, 1)),
		.pixel_phase = 0,
		.pixel_width = m_video_hres_scale
	};
}

auto superxavix_video_device::decode_pixel_layout(u8 flags) const -> pixel_layout
{
	// Graphics mode bit 0 leaves layouts 0/1 unflipped; 2/3 select even/odd output columns.
	if (BIT(m_graphics_mode, 0) && BIT(flags, 1))
	{
		return {
			.flip_x = false,
			.flip_y = false,
			.pixel_phase = BIT(flags, 0) * (PAIRED_PIXEL_CLOCKS / OUTPUT_PIXEL_CLOCKS),
			.pixel_width = PAIRED_PIXEL_CLOCKS / OUTPUT_PIXEL_CLOCKS
		};
	}

	return xavix_video_device::decode_pixel_layout(BIT(m_graphics_mode, 0) ? 0 : flags);
}

int xavix_video_device::aligned_output_position(int clocks, int alignment_clocks, int sample_clocks)
{
	// Round towards the next alignment boundary, including negative positions.
	int const position = clocks / alignment_clocks + int(clocks % alignment_clocks > 0);
	return position * (alignment_clocks / sample_clocks);
}

bool superxavix_video_device::horizontal_reload_in_blanking(counter_config const &config) const
{
	u16 const reference = config.horizontal_reference;
	int const position = reference & 0x07ff;
	int const field_right = 0x0500 | m_video_timing_regs[TIMING_FIELD_RIGHT];
	return BIT(reference, 11) && (position <= (config.horizontal_period >> 1)) && (position >= field_right);
}

int superxavix_video_device::output_sample_phase_clocks() const
{
	// Preserve the existing placement in the later paired-column mode until
	// its output sampling is established independently.
	if (BIT(m_graphics_mode, 0))
		return 0;

	counter_config const config = counter_parameters();
	if (!horizontal_reload_in_blanking(config))
		return 0;

	int const field_left = get_u16le(&m_video_timing_regs[TIMING_FIELD_LEFT]);
	// The first unblanked colour latch consumes the preceding even picture
	// clock. Retain every two-clock sample from this common aperture origin.
	return BIT(config.left + (config.horizontal_period >> 1) - (config.horizontal_reference & 0x07ff) + field_left, 0);
}

std::pair<int, int> xavix_video_device::fixed_raster_offset(int delay_clocks) const
{
	counter_config const defaults = xavix_video_device::counter_parameters();
	int const destination_clocks = delay_clocks - util::sext(defaults.left, 12);
	int const destination_x = aligned_output_position(destination_clocks, PICTURE_PIXEL_CLOCKS, PICTURE_PIXEL_CLOCKS);
	return { -destination_x, util::sext(defaults.top, 9) };
}

std::pair<int, int> xavix_video_device::counter_offset() const
{
	// Counter comparisons use the fixed eight-clock raster reference.
	return fixed_raster_offset(RASTER_REFERENCE_DELAY_CLOCKS);
}

std::pair<int, int> superxavix_video_device::counter_offset() const
{
	// Counter comparisons and picture pixels share the local bitmap origin.
	return picture_offset();
}

std::pair<int, int> xavix_video_device::picture_offset() const
{
	// Original chips add a whole-column picture delay to the counter origin.
	return fixed_raster_offset(ORIGINAL_PICTURE_DELAY_CLOCKS);
}

std::pair<int, int> xavix2000_video_device::picture_offset() const
{
	return xavix_video_device::counter_offset();
}

std::pair<int, int> superxavix_video_device::picture_offset() const
{
	bool const pal = m_video_standard == video_standard::PAL;
	// TODO: Account for retained picture-row phase in progressive modes.
	int const field_y_offset = BIT(m_video_timing.half_lines, 0) ? int(m_video_field_phase) - int(pal) : 0;
	counter_config const defaults = xavix_video_device::counter_parameters();
	int const default_top = util::sext(defaults.top, 9);
	counter_config const config = counter_parameters();
	int const field_left = get_u16le(&m_video_timing_regs[TIMING_FIELD_LEFT]);

	// Position picture output relative to the programmed blanking edge.
	// A late second-half reload leaves the remaining clocks before the next line
	// added to the picture preload. Display and palette output follow eight clocks later.
	// TODO: Sample retained counters per line for active-display or unreachable
	// references and write-to-reload latching. Verify the output delay and
	// sampling phase in high-resolution modes.
	if (!horizontal_reload_in_blanking(config))
		return { 0, field_y_offset };

	int const remaining_line_clocks = (config.horizontal_period >> 1) - (config.horizontal_reference & 0x07ff);
	int const destination_clocks = -util::sext(config.left + remaining_line_clocks + field_left
			+ output_sample_phase_clocks() - RASTER_REFERENCE_DELAY_CLOCKS, 12);
	int const destination_x = aligned_output_position(destination_clocks, STREAM_ORIGIN_ALIGNMENT_CLOCKS, OUTPUT_PIXEL_CLOCKS);
	int yoffset = field_y_offset;
	if (config.vertical_reference < defaults.vertical_reference - default_top + PICTURE_FIRST_ROW)
		yoffset += util::sext(config.top - default_top + defaults.vertical_reference - config.vertical_reference, 9);

	// Horizontal source offsets are subtracted when placing graphics in the local bitmap.
	return { -destination_x, yoffset };
}

std::pair<int, int> xavix_video_device::render_offset() const
{
	// Earlier chips render directly in screen raster coordinates.
	return { 0, 0 };
}

std::pair<int, int> superxavix_video_device::render_offset() const
{
	// Place the local picture bitmap within the screen raster.
	bool const pal = m_video_standard == video_standard::PAL;
	counter_config const defaults = xavix_video_device::counter_parameters();
	// Picture Y reloads at the end of the preceding raster row.
	int const row = defaults.vertical_reference - util::sext(defaults.top, 9) + 1
			- int(pal && BIT(m_video_timing.half_lines, 0));
	return { m_video_timing.visible_area().left(), row - m_video_timing.vertical_origin };
}

//-------------------------------------------------
//  Sprites and Tile Rows
//-------------------------------------------------

auto xavix_video_device::decode_sprite_header(tile_data &tile) const -> inline_header
{
	if ((type() != XAVIX_VIDEO) || !BIT(m_sprite_address_mode, 3))
		return {};

	// Inline orientation replaces the sprite's flip bits.
	tile.layout = decode_pixel_layout(0);
	return decode_inline_header(tile);
}

bool xavix_video_device::sprite_in_range(int i, int y, bool lookahead) const
{
	// Reject rows outside even a 16-pixel sprite using just the Y plane.
	int const distance = y - sprite_centre_y(i);
	return (distance >= (lookahead ? -9 : -8)) && (distance < 8);
}

auto xavix_video_device::decode_sprite(int i) const -> sprite_data
{
	/* attribute 0 bits
	   pppp bbbx    p = palette, b = bpp, x = horizontal position high-bit mirror

	   attribute 1 bits
	   zzzz ssYX    z = priority, s = size, YX = sprite layout
	*/

	// Every mode uses the low address plane, all but mode 0 use the middle plane,
	// and the two 24-bit modes also use the high plane.
	u8 const mode = ((type() == XAVIX_VIDEO) && BIT(m_sprite_address_mode, 2))
			? 0x04 : BIT(m_sprite_address_mode, 0, 3);
	u32 entry = m_spriteram[SPRITE_ADDRESS_LOW + i];
	if (mode != 0x00)
		entry |= u32(m_spriteram[SPRITE_ADDRESS_MIDDLE + i]) << 8;
	if ((mode == 0x04) || (mode == 0x07))
		entry |= u32(m_spriteram[SPRITE_ADDRESS_HIGH + i]) << 16;

	u8 const attr0 = m_spriteram[SPRITE_ATTR0 + i];
	u8 const attr1 = m_spriteram[SPRITE_ATTR1 + i];
	// taitons1 uses all four sizes at priority 8 for the XaviX logo.
	// In rad_mtrk's Rally Race, 8x8 sprites at priority 15 mark the player
	// (0xfc) and opponents (0xfd-0xff) on the course map.
	int const bpp = BIT(attr0, 1, 3) + 1;
	int const width = BIT(attr1, 2) ? 16 : 8;
	int const height = BIT(attr1, 3) ? 16 : 8;

	// Positions describe the sprite centre.
	int const xpos = m_spriteram[SPRITE_X + i] | ((m_spriteram[SPRITE_X_HIGH + i] & 1) << 8);
	return {
		.tile = {
			.address = graphics_address(graphics_source::SPRITE, mode, entry, width * height * bpp / 8),
			.bpp = bpp,
			.width = width,
			.height = height,
			.palette = attr0 >> 4,
			.priority = attr1 >> 4,
			.layout = decode_pixel_layout(attr1)
		},
		.x = (xpos ^ 0x100) - 0x80 - (width / 2),
		.y = sprite_centre_y(i) - (height / 2)
	};
}

void xavix_video_device::sprite_scanner::advance(sprite_candidates const &sprites)
{
	u8 const index = sprites.entries[slot].index;
	if (++slot == sprites.count)
		slot = 0;
	time += sprites.count == 1 ? SPRITE_COUNT : u8(sprites.entries[slot].index - index);
}

void xavix_video_device::sprite_scanner::complete(int launch, int length, int width)
{
	// At low bit depths the measured interval is about 14.75 clocks per
	// strip. Higher bit depths can be limited by memory access instead.
	ready_quarters = launch + std::max(length * 4, SPRITE_STRIP_QUARTER_CLOCKS * (width / 8));
	release_quarters[queue_slot] = std::max(ready_quarters, launch + (length + 8) * 4);
	queue_slot = (queue_slot + 1) % SPRITE_QUEUE_DEPTH;
}

void xavix_video_device::scan_sprites(sprite_scanner &scan, std::optional<int> line)
{
	constexpr int scan_clocks = TILEMAP_WRAP_WIDTH * PICTURE_PIXEL_CLOCKS;
	while (scan.time < scan_clocks)
	{
		auto const &sprite = m_candidates.entries[scan.slot];
		int const column = scan.time / PICTURE_PIXEL_CLOCKS;
		bool const next = sprite.left < column;
		offs_t const address = sprite.address[next];
		if ((u8(sprite.left - column) < SPRITE_WINDOW) && (address != sprite_candidate::INACTIVE))
		{
			// Test the window before stalling on a full queue.
			int const release = scan.release_quarters[scan.queue_slot];
			int const accepted = std::max({ scan.time, scan.earliest, (release + 3) / 4 });
			// Let queued reads finish, but stop admitting new rows when
			// the scan window ends, including while waiting for space.
			if (accepted >= scan_clocks)
			{
				scan.cursor -= scan_clocks - scan.time;
				break;
			}
			scan.cursor -= accepted - scan.time;
			scan.time = accepted;
			scan.earliest = accepted + 4;
			int const launch = std::max(scan.ready_quarters, accepted * 4);
			if (line)
				record_sprite_fetch(*line + next, sprite.index, launch - (next ? scan_clocks * 4 : 0));

			// A pending external read resumes here on its bus grant.
			int const length = m_sprite_row_cb(address, sprite.bytes, (launch + 3) / 4);
			if (!length)
				return;
			scan.complete(launch, length, sprite.width);
		}
		scan.advance(m_candidates);
	}
	m_sprite_cursor = scan.cursor;
}

void xavix_video_device::start_sprite_requests()
{
	scan_sprites(m_scanner, std::nullopt);
}

void xavix_video_device::grant_sprite_row(int clock, int length)
{
	// Retain the fractional strip phase if the bus was already free.
	int const earliest = std::max(m_scanner.ready_quarters, m_scanner.time * 4);
	int const launch = (clock == (earliest + 3) / 4) ? earliest : clock * 4;
	m_scanner.complete(launch, length, m_candidates.entries[m_scanner.slot].width);
	m_scanner.advance(m_candidates);
	scan_sprites(m_scanner, std::nullopt);
}

void xavix_video_device::record_sprite_fetch(int line, u8 index, int quarter_clocks)
{
	// A sprite can be fetched repeatedly as the window moves. At one
	// strip per 14.75 clocks the list fits a full line (up to 143 entries)
	// and the lookahead from the previous line (up to 82 entries).
	assert(m_sprite_scan && (line >= PICTURE_FIRST_ROW) && (line < PICTURE_END_ROW));
	auto &scan = m_sprite_scan[line];
	assert(scan.count < scan.index.size());
	scan.index[scan.count] = index;
	scan.launch[scan.count++] = quarter_clocks;
}

void xavix_video_device::draw_sprites(const rectangle &cliprect)
{
	auto const [xoffset, yoffset] = picture_offset();
	LOGMASKED(LOG_SPRITES, "[sprite] address mode=%02x\n", m_sprite_address_mode);

	// A partial update may cover just one line. Decode a descriptor on
	// its first visit, and never keep it across sprite or segment writes.
	std::array<sprite_data, SPRITE_COUNT> sprites;
	std::array<bool, SPRITE_COUNT> decoded{};

	// Keep pixel fetches in scanline order: graphics can come from mapped memory.
	for (int line = cliprect.top(); line <= cliprect.bottom(); ++line)
	{
		int const source_line = (line + yoffset) & 0x01ff;
		// Sprite evaluation is limited to picture rows 16-239, independently of
		// the output field's row origin.
		if ((source_line < PICTURE_FIRST_ROW) || (source_line >= PICTURE_END_ROW))
			continue;

		// First opaque arrival wins equal priorities on original XaviX.
		// Draw in reverse fetch order so the earliest pixel is written last.
		// On later chips retain the lower-index approximation (epo_golf).
		sprite_scan const *const scan = m_sprite_scan ? &m_sprite_scan[source_line] : nullptr;
		for (int slot = (scan ? scan->count : SPRITE_COUNT) - 1; slot >= 0; --slot)
		{
			int const i = scan ? scan->index[slot] : slot;
			if (!scan && !sprite_in_range(i, source_line, false))
				continue;
			if (!decoded[i])
			{
				sprites[i] = decode_sprite(i);
				decoded[i] = true;
			}
			auto const &sprite = sprites[i];
			int const tile_line = source_line - sprite.y;
			if ((tile_line < 0) || (tile_line >= sprite.tile.height))
				continue;

			u8 const ypos = m_spriteram[SPRITE_Y + i];
			if ((tile_line == 0) && (ypos != 0x81) && (ypos != 0x80) && (ypos != 0x00))
			{
				LOGMASKED(LOG_SPRITES, "[sprite] index=%02x y=%02x attr=%02x/%02x x=%02x address=%02x/%02x/%02x\n",
						i, ypos, m_spriteram[SPRITE_ATTR0 + i], m_spriteram[SPRITE_ATTR1 + i], m_spriteram[SPRITE_X + i],
						m_spriteram[SPRITE_ADDRESS_LOW + i], m_spriteram[SPRITE_ADDRESS_MIDDLE + i], m_spriteram[SPRITE_ADDRESS_HIGH + i]);
			}

			tile_data tile = sprite.tile;
			decode_sprite_header(tile);
			std::optional<int> const launch = scan ? std::optional<int>(scan->launch[slot]) : std::nullopt;
			draw_tile_line(cliprect, tile, sprite.x, line, tile_line, xoffset, nullptr, launch);
		}
	}
}

offs_t xavix_video_device::tile_data::row_address(int line) const
{
	int const source_line = layout.flip_y ? (height - 1) - line : line;
	// Row offsets wrap within the low 24 bits, preserving the upper bank.
	return (address & 0x07000000) | ((address + source_line * width * bpp / 8) & 0x00ffffff);
}

void xavix_video_device::tile_data::collect_fetches(int line, int x, fetch_type type, inline_header header, fetch_demand &demand) const
{
	// Wide tiles issue on their second strip, which can wrap after scrolling.
	// Column zero closes this row independently of the next row's first tile.
	bool const sprite = type == fetch_type::SPRITE;
	int slot = -1;
	if (!sprite)
	{
		int const column = tilemap_geometry::fetch_column(x);
		int const last = (column + width / FETCH_WIDTH - 1) % FETCH_COLUMNS;
		if (type == fetch_type::PREFETCH)
		{
			if (last >= FETCH_MIDPOINT)
				return;
			slot = FETCH_MIDPOINT + 1 + last;
		}
		else if (!column)
		{
			slot = FETCH_MIDPOINT;
		}
		else if (last >= FETCH_MIDPOINT)
		{
			slot = last - FETCH_MIDPOINT;
		}
	}

	// The command mask counts backwards from the pixel data. Skipped and
	// internal bytes have clear bits, even in headers spanning two areas.
	if (header.commands && (sprite || (slot >= 0)))
	{
		u32 const tail = address & 0x3fffff;
		u32 const preceding = (tail < header.bytes) ? std::popcount(header.commands >> tail) : 0;
		if (preceding)
			demand.external[BIT(address - header.bytes, 22, 2)].header_bytes += preceding;
		demand.external[BIT(address, 22, 2)].header_bytes += std::popcount(header.commands) - preceding;
	}

	// Even the longest row can cross only one 32 KiB boundary. Clip out
	// internal RAM before charging the external transfer to its timing area.
	offs_t const start = row_address(line);
	offs_t const boundary = (start | 0x7fff) + 1;
	offs_t const first = xavix_bus_timing::external_access(start) ? start : boundary;
	offs_t end = start + width * bpp / 8;
	if ((end > boundary) && !xavix_bus_timing::external_access(boundary))
		end = boundary;

	if ((first < end) && (sprite || (slot >= 0)))
	{
		u32 bytes = end - first;
		if ((first < boundary) && (end > boundary))
		{
			auto &next = demand.external[BIT(boundary, 22, 2)];
			if (sprite)
			{
				next.sprite_bytes += end - boundary;
			}
			else
			{
				next.tile_bytes += end - boundary;
				next.tile_lengths[slot] += end - boundary;
			}
			bytes = boundary - first;
		}
		auto &region = demand.external[BIT(first, 22, 2)];
		if (sprite)
		{
			region.sprite_bytes += bytes;
			++region.sprite_rows;
		}
		else
		{
			region.tile_bytes += bytes;
			++region.tile_rows;
			region.tile_lengths[slot] += bytes;
			demand.tile_start_mask |= u64(1) << slot;
		}
	}

	// The bus switches to the following row's addresses at the midpoint.
	if (type == fetch_type::PREFETCH || ((first >= end) && !header.commands))
		return;

	// DMA and undriven bus reads can observe individual eight-pixel strips.
	for (int i = 0; i < width; i += FETCH_WIDTH)
	{
		offs_t const base = start + i * bpp / 8;
		offs_t const low = std::max(first, base);
		offs_t const high = std::min(end, base + bpp);
		u64 const commands = i ? 0 : header.commands;
		if ((low >= high) && !commands)
			continue;

		int const pixel = x + i;
		if (sprite && ((pixel <= -FETCH_WIDTH) || (pixel >= TILEMAP_WRAP_WIDTH)))
			continue;
		int const column = sprite ? std::max(0, pixel) / FETCH_WIDTH : tilemap_geometry::fetch_column(pixel);
		demand.graphics[column] = { low < high ? low : 0, low < high ? high - 1 : 0, address, commands };
	}
}

template <typename Visitor>
auto xavix_video_device::scanline_graphics(int line, Visitor &&visit, sprite_candidates *sprites, tilemap_slots *slots) const -> tilemap_reads
{
	int const y = line + picture_offset().second;
	bool const current = (y >= PICTURE_FIRST_ROW) && (y < PICTURE_END_ROW);
	bool const next_picture = (y + 1 >= PICTURE_FIRST_ROW) && (y + 1 < PICTURE_END_ROW);
	bool const next = sprites && next_picture;
	bool const prefetch = slots && (y == PICTURE_FIRST_ROW - 1);
	if (!current && !next && !prefetch)
		return {};

	// Count the same rows on skipped fields without drawing the picture.
	tilemap_reads maps;
	int const tile_line = prefetch ? (line + 1) : line;
	bool const lookahead = slots && current && next_picture;
	for (int layer = 0; (current || prefetch) && (layer < 2); ++layer)
	{
		// The two maps fetch together on columns where both need a new tile.
		auto const map = tilemap_layout(layer);
		tilemap_slots planes{};
		u32 &reads = map.width == 16 ? maps.wide : maps.narrow;
		bool const same_row = lookahead && (map.row(y + 1) == map.row(y));
		reads += for_each_tile(layer, map, tile_line, tile_line, [&visit, prefetch, same_row] (tile_data const &tile, int x, int, int row, inline_header header)
		{
			visit(tile, x, row, prefetch ? fetch_type::PREFETCH : fetch_type::TILE, header);
			if (same_row)
				visit(tile, x, row + 1, fetch_type::PREFETCH, header);
		}, slots ? &planes : nullptr);
		if (!slots || !planes[0])
			continue;

		// Each wide tile uses the second slot of its pair. Column zero
		// also closes the current row, even on the last picture line.
		int const end = (y == PICTURE_END_ROW - 1) ? FETCH_MIDPOINT + 1 : FETCH_COLUMNS + 1;
		for (int slot = prefetch ? FETCH_MIDPOINT + 1 : 0; slot < end; ++slot)
		{
			// Only a new tile row needs another pass over the map planes.
			if (lookahead && !same_row && (slot == FETCH_MIDPOINT + 1))
			{
				planes.fill(0);
				for_each_tile(layer, map, line + 1, line + 1, [&visit] (tile_data const &tile, int x, int, int row, inline_header header)
				{
					visit(tile, x, row, fetch_type::PREFETCH, header);
				}, &planes);
			}
			auto const fetch = fetch_slot(slot);
			if ((map.width == 16) && !BIT(fetch.column, 0) && (slot != FETCH_MIDPOINT))
				continue;

			(*slots)[slot] += planes[map.column(fetch.column * FETCH_WIDTH)];
		}
	}

	for (int i = 0; i < SPRITE_COUNT; ++i)
	{
		if (!sprite_in_range(i, y, next))
			continue;

		sprite_data sprite = decode_sprite(i);
		int const row = y - sprite.y;
		bool const active = current && (row >= 0) && (row < sprite.tile.height);
		bool const wrapped = next && (sprite.x < SPRITE_WINDOW) && (row + 1 >= 0) && (row + 1 < sprite.tile.height);
		if ((!active && !wrapped) || (sprite.x + sprite.tile.width <= 0) || (sprite.x >= TILEMAP_WRAP_WIDTH))
			continue;

		auto const header = decode_sprite_header(sprite.tile);
		if (sprites)
		{
			// When the lookahead wraps, the pixels come from the following row.
			offs_t const address = active ? sprite.tile.row_address(row) : sprite_candidate::INACTIVE;
			offs_t const ahead = wrapped ? sprite.tile.row_address(row + 1) : sprite_candidate::INACTIVE;
			if ((active && !xavix_bus_timing::external_access(address)) || (wrapped && !xavix_bus_timing::external_access(ahead)))
				sprites->internal = true;
			sprites->entries[sprites->count++] = {
				{ address, ahead },
				u8(i), s16(sprite.x), u8(sprite.tile.width), u8(sprite.tile.width * sprite.tile.bpp / 8)
			};
		}
		if (active)
			visit(sprite.tile, sprite.x, row, fetch_type::SPRITE, header);
	}
	return maps;
}

offs_t xavix_video_device::tilemap_fetch_address(int slot) const
{
	// Only used for a single tilemap with one byte per tile.
	int const layer = (m_tilemap_regs[0][TILEMAP_CTRL] & TILEMAP_ENABLE) ? 0 : 1;
	auto const map = tilemap_layout(layer);
	auto const fetch = fetch_slot(slot);
	int const y = screen().vpos() + picture_offset().second + fetch.next_row;
	return map.address(m_tilemap_regs[layer][TILEMAP_PLANE_LOW], map.row(y), map.column(fetch.column * FETCH_WIDTH));
}

auto xavix_video_device::begin_scanline(u32 line_clocks) -> fetch_demand
{
	int const line = screen().vpos();
	m_candidates.count = 0;
	m_candidates.internal = false;
	auto demand = collect_fetches(line, &m_candidates);
	demand.internal_sprites = m_candidates.internal;
	int const y = line + picture_offset().second;
	if ((y + 1 >= PICTURE_FIRST_ROW) && (y + 1 < PICTURE_END_ROW))
		m_sprite_scan[y + 1].count = 0;

	// The cursor also advances on empty lines and across field boundaries.
	u8 const cursor = m_sprite_cursor;
	m_sprite_cursor += line_clocks;
	if (m_candidates.count)
	{
		m_scanner = {};
		m_scanner.cursor = m_sprite_cursor;
		while ((m_scanner.slot < m_candidates.count) && (m_candidates.entries[m_scanner.slot].index < cursor))
			++m_scanner.slot;
		if (m_scanner.slot == m_candidates.count)
			m_scanner.slot = 0;
		m_scanner.time = u8(m_candidates.entries[m_scanner.slot].index - cursor);

		// A live register write can flush the whole row before all its
		// reads have been granted. Keep the drawing list independent of
		// when the host draws, retaining the initial state for arbitration.
		sprite_scanner display = m_scanner;
		scan_sprites(display, y);
	}
	return demand;
}

auto xavix_video_device::scanline_fetches(int ahead) const -> fetch_demand
{
	return collect_fetches(screen().vpos() + ahead, nullptr);
}

auto xavix_video_device::collect_fetches(int line, sprite_candidates *sprites) const -> fetch_demand
{
	// Read mapped tile planes and packet headers without side effects.
	auto const dis = machine().disable_side_effects();
	fetch_demand result{};
	auto const maps = scanline_graphics(line, [&result] (tile_data const &tile, int x, int row, fetch_type type, inline_header header)
	{
		tile.collect_fetches(row, x, type, header, result);
	}, sprites, &result.planes);
	result.map_reads_8 = maps.narrow;
	result.map_reads_16 = maps.wide;
	return result;
}

void superxavix_video_device::display_demand::count(u32 address, u32 length, bool rom_a24)
{
	auto const region = [rom_a24] (u32 addr)
	{
		if ((rom_a24 && BIT(addr, 24)) || xavix_bus_timing::external_access(addr))
			return int(xavix_bus_timing::fixed_region(addr));
		return -1;
	};
	auto const add = [this] (int index, u32 size)
	{
		if (index < 0)
			internal += size;
		else
		{
			bytes[index] += size;
			bursts[index] += (size + 7) / 8;
		}
	};

	// Even the longest row can cross only one 32 KiB boundary where
	// the bus or timing region might change.
	int const first = region(address);
	u32 const remaining = 0x8000 - (address & 0x7fff);
	if (length > remaining)
	{
		int const next = region(address + remaining);
		if (next != first)
		{
			add(next, length - remaining);
			length = remaining;
		}
	}
	add(first, length);
}

auto superxavix_video_device::display_reads() -> display_demand
{
	display_demand result{};
	// Tile planes and inline commands use the standard video bus. Only the
	// pixel streams may select additional ROM on A24.
	auto const dis = machine().disable_side_effects();
	bool const rom_a24 = m_graphics_rom_a24_cb();
	int const line = screen().vpos();
	auto const maps = scanline_graphics(line - render_offset().second, [&result, rom_a24] (tile_data const &tile, int, int row, fetch_type, inline_header header)
	{
		if (header.bytes)
			result.count(tile.address - header.bytes, header.bytes, false);
		result.count(tile.row_address(row), tile.width * tile.bpp / 8, rom_a24);
	});
	result.internal += maps.narrow + maps.wide;

	if (BIT(m_bitmap_params[BITMAP_CTRL], 0))
	{
		update_bitmap_rows(line);
		bitmap_row const &row = m_bitmap_rows[line];
		if (row.enabled)
		{
			auto const window = bitmap_source();
			u32 const address = (window.base + row.offset) & 0x07ffffff;
			result.count(address, window.fetch_bytes, rom_a24 && m_bitmap_read_cb.isnull());
		}
	}
	return result;
}

void xavix_video_device::draw_tile_line(const rectangle &cliprect, const tile_data &tile, int xpos, int ypos, int line, int xoffset,
		tilemap_pair const *ties, std::optional<int> launch)
{
	// The backdrop hides priority-zero tiles and sprites on original XaviX.
	if (!tile.priority && (type() == XAVIX_VIDEO))
		return;
	if ((ypos > cliprect.bottom()) || (ypos < cliprect.top()))
		return;

	int const first_x = xpos * m_video_hres_scale + tile.layout.pixel_phase - xoffset;
	int const last_x = first_x + (tile.width - 1) * m_video_hres_scale + tile.layout.pixel_width - 1;
	if ((first_x > cliprect.right()) || (last_x < cliprect.left()))
		return;

	int left = cliprect.left();
	int right = cliprect.right();
	if (launch)
	{
		// On original XaviX the beam overtakes the fetch in either
		// orientation. Its lead grows linearly from left to right, so
		// each visit supplies one interval of dots. Clip only the output
		// to preserve the order of mapped graphics reads.
		assert(m_video_hres_scale == 1 && !tile.layout.pixel_phase && tile.layout.pixel_width == 1);
		constexpr int pixel = PICTURE_PIXEL_CLOCKS * 8;
		constexpr int window = (SPRITE_WINDOW - 1) * pixel;
		int const last = tile.width - 1;
		int const step = pixel + (tile.layout.flip_x ? SPRITE_PIXEL_EIGHTH_CLOCKS : -SPRITE_PIXEL_EIGHTH_CLOCKS);
		int const lead = xpos * pixel - *launch * 2 + SPRITE_LEAD_CLOCKS * 8
				- (tile.layout.flip_x ? last * SPRITE_PIXEL_EIGHTH_CLOCKS : 0);
		if (lead < 0)
			left = std::max(left, first_x + (step - 1 - lead) / step);
		if (lead + last * step > window)
			right = std::min(right, last_x - (lead + last * step - window + step - 1) / step);
	}

	// Palette selectors name 16-colour blocks; wider formats ignore unaligned low bits.
	// ttv_lotr selects 0x0f for 5-bpp data and expects the aligned 0x0e block.
	int const palette_base = (tile.palette << 4) & ~make_bitmask<int>(tile.bpp);
	packed_reader pixels(tile_read_callback(), tile.row_address(line));

	u8 *const priority_line = &screen().priority().pix(ypos);
	u16 *const pen_line = &m_pen_bitmap.pix(ypos);
	int output_x = first_x + (tile.layout.flip_x ? (tile.width - 1) * m_video_hres_scale : 0);
	int const output_step = tile.layout.flip_x ? -m_video_hres_scale : m_video_hres_scale;

	for (int x = 0; x < tile.width; ++x, output_x += output_step)
	{
		u8 const pixel = pixels.read(tile.bpp);
		int const pen = pixel + palette_base;
		// Only the selected transparent pen is discarded before picture priority.
		if (m_transparent_pens[pen >> 4] == pen)
			continue;

		int const first = std::max(output_x, left);
		int const end = std::min(output_x + tile.layout.pixel_width, right + 1);
		for (int destination = first; destination < end; ++destination)
		{
			if (tile.priority < priority_line[destination])
				continue;
			if (ties && (tile.priority == priority_line[destination]))
			{
				// On original XaviX the earlier fetch wins. Simultaneous fetches keep the first layer.
				auto const &maps = *ties;
				int const picture_x = destination + xoffset;
				if (maps[0].fetch_end(picture_x) <= maps[1].fetch_end(picture_x))
					continue;
			}
			pen_line[destination] = pen;
			priority_line[destination] = tile.priority;
		}
	}
}

//-------------------------------------------------
//  Field Composition
//-------------------------------------------------

void xavix_video_device::draw_picture(screen_device &screen, const rectangle &cliprect)
{
	m_pen_bitmap.fill(0, cliprect);
	screen.priority().fill(0, cliprect);
	// Picture-domain clipping precedes placement: shifting the origin must not
	// reveal sprite pixels that lie outside the picture's horizontal range.
	int const xoffset = picture_offset().first;
	rectangle const picture_clip = cliprect & rectangle(-xoffset, TILEMAP_WRAP_WIDTH * m_video_hres_scale - 1 - xoffset, cliprect.top(), cliprect.bottom());
	if (!picture_clip.empty())
	{
		draw_tilemaps(picture_clip);
		draw_sprites(picture_clip);
	}
	mix_bitmap_layer(screen, cliprect);
}

u32 xavix_video_device::screen_update(screen_device &screen, bitmap_rgb32 &bitmap, const rectangle &cliprect)
{
	// The palette and colour effects still apply to the backdrop outside the picture.
	m_pen_bitmap.fill(0, cliprect);
	rectangle const picture_clip = cliprect & picture_area();
	if (!picture_clip.empty())
		draw_picture(screen, picture_clip);
	draw_output(screen, bitmap, cliprect);
	return 0;
}

rectangle xavix_video_device::picture_area() const
{
	// Source rows 16-239 occupy raster rows 29-252 (NTSC) or 57-280 (PAL).
	auto const [xoffset, yoffset] = picture_offset();
	return rectangle(-xoffset, TILEMAP_WRAP_WIDTH - 1 - xoffset, PICTURE_FIRST_ROW - yoffset, PICTURE_END_ROW - 1 - yoffset);
}

rectangle superxavix_video_device::picture_area() const
{
	bool const interlaced = BIT(m_video_timing.half_lines, 0);
	bool const pal = m_video_standard == video_standard::PAL;
	// Keep both native picture intervals, including their different edge rows.
	int const bottom = std::min<int>(PICTURE_END_ROW - 1 + int(interlaced && pal), m_video_timing.active_height - 1);
	int const top = std::min(PICTURE_FIRST_ROW - int(interlaced && !pal), bottom);
	rectangle area(0, m_video_timing.active_width - 1, top, bottom);
	auto const [xoffset, yoffset] = render_offset();
	area.offset(xoffset, yoffset);
	return area;
}

u32 superxavix_video_device::screen_update(screen_device &screen, bitmap_rgb32 &bitmap, const rectangle &cliprect)
{
	bitmap.fill(rgb_t::black(), cliprect);
	auto const [xoffset, yoffset] = render_offset();
	rectangle source_clip = cliprect & picture_area();
	source_clip.offset(-xoffset, -yoffset);
	source_clip &= m_output_bitmap.cliprect();
	if (!source_clip.empty())
	{
		draw_picture(screen, source_clip);
		draw_output(screen, m_output_bitmap, source_clip);
		rectangle destination_clip = source_clip;
		destination_clip.offset(xoffset, yoffset);
		copybitmap(bitmap, m_output_bitmap, 0, 0, xoffset, yoffset, destination_clip);
	}
	return 0;
}

device_delegate<u8 (u32)> &xavix_video_device::tile_read_callback()
{
	return m_video_read_cb;
}

device_delegate<u8 (u32)> &superxavix_video_device::tile_read_callback()
{
	return m_graphics_read_cb;
}

void superxavix_video_device::advance_bitmap_row(bool reference, u16 &position, bitmap_row &row) const
{
	u16 const previous_position = position;
	if (reference)
	{
		row.offset = u32(get_u16le(&m_bitmap_params[BITMAP_ADDRESS_TOP])) << 3;
		position = 0;
	}
	else
	{
		if (row.enabled)
			row.offset = (row.offset + (u32(m_bitmap_params[BITMAP_STRIDE]) << 3)) & 0x7ffff;
		position = (previous_position + 1) & 0x01ff;
	}

	// Compare the previous position, including on the source-reference row.
	// Closing wins when the programmed endpoints coincide.
	if (previous_position == (get_u16le(&m_bitmap_params[BITMAP_BOTTOM]) & 0x01ff))
		row.enabled = false;
	else if (previous_position == (get_u16le(&m_bitmap_params[BITMAP_TOP]) & 0x01ff))
		row.enabled = true;
}

void superxavix_video_device::raster_end()
{
	// Only the cache cursor restarts; the gate, position and source remain live.
	update_bitmap_rows(screen().height() - 1);
	m_bitmap_scanline = -1;
	int const origin = (m_video_standard == video_standard::PAL) ? BITMAP_VERTICAL_ORIGIN_PAL : BITMAP_VERTICAL_ORIGIN_NTSC;
	// The position becomes zero at this reference and compares zero on the next row.
	m_bitmap_reference = PICTURE_FIRST_ROW - origin + render_offset().second - 1;
}

void superxavix_video_device::update_bitmap_rows(int scanline)
{
	// Advance through clipped and disabled rows as well as the rendered picture.
	scanline = std::min(scanline, screen().height() - 1);
	bitmap_row row{ m_bitmap_source_offset, m_bitmap_vertical_gate };
	while (m_bitmap_scanline < scanline)
	{
		++m_bitmap_scanline;
		advance_bitmap_row(m_bitmap_scanline == m_bitmap_reference, m_bitmap_position, row);
		m_bitmap_rows[m_bitmap_scanline] = row;
	}
	m_bitmap_source_offset = row.offset;
	m_bitmap_vertical_gate = row.enabled;
}

auto superxavix_video_device::bitmap_source() const -> bitmap_window
{
	auto const edge = [this] (u32 offset) { return get_u16le(&m_bitmap_params[offset]) & 0x03ff; };
	int const left = edge(BITMAP_LEFT);
	int const width = std::max(0, edge(BITMAP_RIGHT) - left);
	int const address_left = edge(BITMAP_ADDRESS_LEFT);
	int const available = std::max(0, edge(BITMAP_ADDRESS_RIGHT) - address_left);
	int const bpp = BIT(m_bitmap_params[BITMAP_CTRL], 1, 3) + 1;

	// xavgolf and anpanmdx use bases beyond the normal 24-bit data window.
	// For equal or reversed source bounds the renderer uses the full
	// display width, while the bus estimate reserves no bytes.
	return {
		.base = (u32(get_u16le(&m_bitmap_params[BITMAP_BASE])) << 11) + address_left,
		.left = left,
		.bits_per_pixel = bpp,
		.pixels = available ? std::min(width, available * 8 / bpp) : width,
		.fetch_bytes = u32(std::min(available, (width * bpp + 7) / 8))
	};
}

void superxavix_video_device::mix_bitmap_layer(screen_device &screen, const rectangle &cliprect)
{
	u8 const mode = m_bitmap_params[BITMAP_CTRL];
	if (!BIT(mode, 0))
		return;

	auto const window = bitmap_source();
	int const source_width = window.pixels;
	if (!source_width)
		return;

	u8 const resolution = m_bitmap_params[BITMAP_RESOLUTION];
	int const bits_per_pixel = window.bits_per_pixel;
	int const priority = mode >> 4;
	int const pixel_clocks = (resolution >> 4) + 1;
	int const horizontal_origin = get_u16le(&m_video_timing_regs[TIMING_FIELD_LEFT]) + output_sample_phase_clocks();
	int const fine_clocks = resolution & 0x0f;
	// The horizontal gate and colour latch add two bitmap pixel periods.
	int const delay_clocks = BITMAP_OUTPUT_DELAY_PIXELS * pixel_clocks;
	int const first_clock = fine_clocks + window.left * pixel_clocks + delay_clocks - horizontal_origin;
	int const origin_x = aligned_output_position(first_clock, STREAM_ORIGIN_ALIGNMENT_CLOCKS, OUTPUT_PIXEL_CLOCKS);
	// Pixel edges use the finer mode-dependent grid; the stream origin uses
	// the same eight-clock boundary in both modes.
	int const alignment_clocks = BIT(m_graphics_mode, 0) ? PAIRED_PIXEL_CLOCKS : OUTPUT_PIXEL_CLOCKS;
	auto const output_position = [alignment_clocks] (int clocks)
	{
		return ((clocks + alignment_clocks - 1) & -alignment_clocks) / OUTPUT_PIXEL_CLOCKS;
	};
	int const origin_delta = origin_x - output_position(first_clock);

	// Count pixel starts up to each edge by rounding it back to the sample grid.
	auto const pixel_starts = [alignment_clocks, origin_delta, first_clock, pixel_clocks] (int edge)
	{
		int const clocks = ((edge - origin_delta) * OUTPUT_PIXEL_CLOCKS) & -alignment_clocks;
		return std::max(0, clocks - first_clock + pixel_clocks) / pixel_clocks;
	};
	int const first_pixel = std::clamp(pixel_starts(cliprect.left()) - 1, 0, source_width);
	int const end_pixel = std::min(pixel_starts(cliprect.right()), source_width);

	int const yoffset = render_offset().second;
	auto &read = m_bitmap_read_cb.isnull() ? m_graphics_read_cb : m_bitmap_read_cb;
	// A partial update can request rows ahead of the beam. Project them
	// from a local copy of the counters, keeping the latched rows for redraws.
	int preview_scanline = m_bitmap_scanline;
	u16 preview_position = m_bitmap_position;
	bitmap_row preview{ m_bitmap_source_offset, m_bitmap_vertical_gate };
	for (int y = cliprect.top(); y <= cliprect.bottom(); y++)
	{
		int const scanline = y + yoffset;
		while (preview_scanline < scanline)
			advance_bitmap_row(++preview_scanline == m_bitmap_reference, preview_position, preview);
		bitmap_row const &row = (scanline <= m_bitmap_scanline) ? m_bitmap_rows[scanline] : preview;
		if (!row.enabled)
			continue;
		packed_reader pixels(read, window.base + row.offset);
		if (first_pixel)
			pixels.skip(first_pixel * bits_per_pixel);

		u8 const *const priorities = &screen.priority().pix(y);
		u16 *const pens = &m_pen_bitmap.pix(y);
		int source_clock = first_clock + first_pixel * pixel_clocks;
		for (int source_x = first_pixel; source_x < end_pixel; ++source_x, source_clock += pixel_clocks)
		{
			u8 const pen = pixels.read(bits_per_pixel);

			// A transparent bitmap always leaves the completed picture visible,
			// including when both inputs are transparent.
			if ((m_bitmap_palram_sh[pen] & 0x1f) >= TRANSPARENT_HUE_MIN)
				continue;

			int const first_x = std::max(output_position(source_clock) + origin_delta, cliprect.left());
			int const end_x = std::min(output_position(source_clock + pixel_clocks) + origin_delta, cliprect.right() + 1);
			for (int x = first_x; x < end_x; ++x)
			{
				// Picture wins equal depths, unless its final colour is transparent.
				if ((priority > priorities[x]) || ((m_graphics_palram_sh[pens[x]] & 0x1f) >= TRANSPARENT_HUE_MIN))
					pens[x] = pen + PALETTE_BANK_ENTRIES;
			}
		}
		if (end_pixel < source_width)
			pixels.skip((source_width - end_pixel) * bits_per_pixel);
	}
}

//-------------------------------------------------
//  Colour Effects and Noise
//-------------------------------------------------

u32 xavix_video_device::advance_video_noise_state(u32 state, u64 clocks) const
{
	constexpr u32 bits = sizeof(decltype(m_video_noise_feedback)) * 8;
	constexpr u32 mask = make_bitmask<u32>(bits);
	u32 const feedback = get_u24le(m_video_noise_feedback);
	auto const clock = [feedback] (u32 value)
	{
		return ((value >> 1) ^ (BIT(value, 0) ? feedback : 0)) & mask;
	};

	state &= mask;
	if (clocks < bits)
	{
		while (clocks--)
			state = clock(state);
		return state;
	}

	using linear_map = std::array<u32, bits>;
	auto const apply = [] (linear_map const &map, u32 value)
	{
		u32 result = 0;

		while (value)
		{
			result ^= map[std::countr_zero(value)];
			value &= value - 1;
		}

		return result;
	};

	// Exponentiate the one-clock state transition over GF(2).
	linear_map jump;
	for (u32 bit = 0; bit < bits; ++bit)
		jump[bit] = clock(u32(1) << bit);

	while (clocks)
	{
		if (BIT(clocks, 0))
			state = apply(jump, state);

		clocks >>= 1;
		if (clocks)
		{
			linear_map squared;
			for (u32 bit = 0; bit < bits; ++bit)
				squared[bit] = apply(jump, jump[bit]);
			jump = squared;
		}
	}

	return state;
}

u32 xavix_video_device::video_noise_state() const
{
	u64 const ticks = machine().time().as_ticks(clock());
	return ticks > m_video_noise_ticks
		? advance_video_noise_state(m_video_noise_state, ticks - m_video_noise_ticks)
		: m_video_noise_state;
}

void xavix_video_device::sync_video_noise()
{
	u64 const ticks = machine().time().as_ticks(clock());

	if (ticks > m_video_noise_ticks)
		m_video_noise_state = advance_video_noise_state(m_video_noise_state, ticks - m_video_noise_ticks);

	m_video_noise_ticks = ticks;
}

void xavix_video_device::video_noise_feedback_w(offs_t offset, u8 data)
{
	sync_video_noise();

	if (data != m_video_noise_feedback[offset])
	{
		screen().update_partial(screen().vpos());
		m_video_noise_feedback[offset] = data;
	}
}

void xavix_video_device::color_effect_w(offs_t offset, u8 data)
{
	if (data != m_color_effect[offset])
	{
		screen().update_partial(screen().vpos());
		m_color_effect[offset] = data;
		m_color_effect_palette_valid = false;
	}
}

u8 xavix_video_device::video_noise_state_r(offs_t offset)
{
	if (!machine().side_effects_disabled())
		sync_video_noise();

	return BIT(video_noise_state(), offset * 8, 8);
}
