// license:BSD-3-Clause
// copyright-holders:David Haywood, MagikalUnicorn
/***************************************************************************

    XaviX internal and external bus arbitration. The two priority tables
    advance independently. A CPU read from cartridge ROM leaves the internal
    bus available for sprite DMA.

    Original XaviX timing is inferred from transfer counts on hardware.
    Graphics and sound contention is estimated from scanline demand and
    the spacing of external reads. Later generations implement register
    readback only.

***************************************************************************/

#include "emu.h"
#include "xavix_bus.h"

#include "xavix_dma.h"
#include "xavix_sound.h"

#include "cpu/m6502/xavix.h"

#include <algorithm>
#include <utility>

#define VERBOSE 0
#include "logmacro.h"

DEFINE_DEVICE_TYPE(XAVIX_BUS, xavix_bus_device, "xavix_bus", "XaviX Bus Arbitration Controller")

xavix_bus_device::xavix_bus_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock, xavix_generation generation)
	: device_t(mconfig, XAVIX_BUS, tag, owner, clock)
	, m_generation(generation)
	, m_video(*this, finder_base::DUMMY_TAG)
	, m_sound(*this, finder_base::DUMMY_TAG)
	, m_dma(*this, finder_base::DUMMY_TAG)
	, m_cpu_phase_cb(*this, 0)
	, m_external_read_clocks_cb(*this, 0)
	, m_graphics_read_cb(*this, 0xff)
	, m_bus_timer(nullptr)
{
}

void xavix_bus_device::map(address_map &map)
{
	map(0x00, 0x0f).rw(FUNC(xavix_bus_device::internal_arbiter_select_r), FUNC(xavix_bus_device::internal_arbiter_select_w));
	map(0x10, 0x10).rw(FUNC(xavix_bus_device::internal_arbiter_ctrl_r), FUNC(xavix_bus_device::internal_arbiter_ctrl_w));
	map(0x80, 0x87).rw(FUNC(xavix_bus_device::external_arbiter_select_r), FUNC(xavix_bus_device::external_arbiter_select_w));
	map(0x88, 0x88).rw(FUNC(xavix_bus_device::external_arbiter_ctrl_r), FUNC(xavix_bus_device::external_arbiter_ctrl_w));
}

void xavix_bus_device::set_clients(
		required_device<xavix_video_device> const &video,
		required_device<xavix_sound_device> const &sound,
		required_device<xavix_dma_device> const &dma)
{
	m_video.set_tag(video);
	m_sound.set_tag(sound);
	m_dma.set_tag(dma);
}

void xavix_bus_device::device_start()
{
	if (m_generation == xavix_generation::ORIGINAL)
	{
		m_bus_timer = timer_alloc(FUNC(xavix_bus_device::bus_scanline), this);
		save_item(NAME(m_line_clocks));
		save_item(NAME(m_sound_reads));
		save_item(NAME(m_line_sound_reads));
		save_item(NAME(m_sound_data));
		save_item(NAME(m_sound_position));
		save_item(NAME(m_sound_clock));
		save_item(NAME(m_sound_length));
		save_item(NAME(m_sound_head));
		save_item(NAME(m_graphics_fetches.first));
		save_item(NAME(m_graphics_fetches.last));
		save_item(NAME(m_grid_start));
		save_item(NAME(m_graphics_ready));
		save_item(NAME(m_graphics_address));
		save_item(NAME(m_column));
		save_item(NAME(m_bus_free));
		save_item(NAME(m_sample_address));
		save_item(NAME(m_sample_sound));
		save_item(NAME(m_sample_byte));
		save_item(NAME(m_tilemap_reads));
		save_item(NAME(m_isolated_wait));
		save_item(NAME(m_sustained_wait));
		save_item(NAME(m_internal_phase));
		save_item(NAME(m_external_phase));
		save_item(NAME(m_external_arbiter_slot));
		save_item(NAME(m_row_bytes));
		save_item(NAME(m_external_idle));
		save_item(NAME(m_internal_arbiter_slot));
		save_item(NAME(m_cpu_wait_clocks));
		save_item(NAME(m_first_dma_byte));
		save_item(NAME(m_low_dma_irq_clocks));
		save_item(NAME(m_sprite_dma_phase));
		save_item(NAME(m_sprite_dma_requested));
	}
	save_item(NAME(m_internal_arbiter_select));
	save_item(NAME(m_internal_arbiter_ctrl));
	save_item(NAME(m_external_arbiter_select));
	save_item(NAME(m_external_arbiter_ctrl));
}

void xavix_bus_device::device_reset()
{
	if (m_bus_timer)
	{
		m_sound_reads = 0;
		m_line_sound_reads = 0;
		m_sound_data.fill(0);
		m_sound_position = 0;
		m_sound_clock.fill(0);
		m_sound_length.fill(0);
		m_sound_head = 0;
		m_graphics_fetches = {};
		m_grid_start = 0;
		m_graphics_ready = 0;
		m_graphics_address = 0;
		m_column = 0;
		m_bus_free = 0;
		m_sample_address = 0;
		m_sample_sound = false;
		m_sample_byte = 0;
		m_tilemap_reads = 0;
		m_isolated_wait.fill(0);
		m_sustained_wait.fill(0);
		m_internal_phase = 0;
		m_external_phase = 0;
		m_external_arbiter_slot = 0;
		m_row_bytes = 0;
		m_external_idle = COLUMN_CLOCKS;
		m_internal_arbiter_slot = 0;
		m_cpu_wait_clocks = 0;
		m_first_dma_byte = false;
		m_low_dma_irq_clocks = xavix_device::CLOCK_DIVIDER;
		m_sprite_dma_phase = 0;
		m_sprite_dma_requested = false;
		screen_device &screen = m_video->screen();
		m_line_clocks = (attotime_to_clocks(screen.scan_period() * 2) + 1) / 2;
		m_bus_timer->adjust(screen.time_until_pos((screen.vpos() + 1) % screen.height()), 0, screen.scan_period());
	}
	std::ranges::fill(m_internal_arbiter_select, 0);
	m_internal_arbiter_ctrl = 0;
	std::ranges::fill(m_external_arbiter_select, 0);
	external_arbiter_ctrl_w(0);
}

//-------------------------------------------------
//  Scanline demand
//-------------------------------------------------

void xavix_bus_device::sound_read(offs_t address, u8 data)
{
	m_sound_clock[m_sound_position] = m_sound->sample_bus_clock();
	m_sound_length[m_sound_position] = m_external_read_clocks_cb(address) - 2;
	m_sound_data[m_sound_position++] = data;
	if (m_sound_head == m_sound_position)
		++m_sound_head;
	++m_sound_reads;
}

TIMER_CALLBACK_MEMBER(xavix_bus_device::bus_scanline)
{
	// Use the last line's sample and envelope reads, including muted voices.
	m_sound->synchronize();
	m_line_sound_reads = std::exchange(m_sound_reads, 0);
	u64 const start = (attotime_to_clocks(machine().time() * 2) + 1) / 2;
	m_grid_start = start + m_video->fetch_origin();
	while (m_sound_head != m_sound_position && m_sound_clock[m_sound_head] < start)
		++m_sound_head;
	m_column = 0;
	m_graphics_address = 0;
	m_sample_address = 0;
	m_sample_sound = false;
	update_bus_demand();
}

void xavix_bus_device::update_bus_demand()
{
	// Layer enables can change part way through a line. Count requests even
	// when the host skips drawing the field.
	auto const fetches = m_video->scanline_fetches();
	m_tilemap_reads = fetches.map_reads;
	m_graphics_fetches = m_column > 16 ? m_video->scanline_fetches(1).graphics : fetches.graphics;
	m_graphics_address = 0;

	// Single-byte sprite rows cost about three single-byte tiles. Only the
	// first request in a burst can overlap the CPU turnaround.
	u32 const first = m_line_sound_reads + fetches.tile_rows + 3 * fetches.sprite_rows;
	u32 const extra_tile_bytes = fetches.tile_bytes - fetches.tile_rows;
	u32 const extra_sprite_bytes = fetches.sprite_bytes - fetches.sprite_rows;
	u32 const reads = first + extra_tile_bytes + extra_sprite_bytes;

	// Average bytes requested per row, keeping the wider of the two engines.
	m_row_bytes = std::max(fetches.tile_bytes / std::max(1U, fetches.tile_rows),
			fetches.sprite_bytes / std::max(1U, fetches.sprite_rows));

	// Cache the delays at lengths 3..8 in 16.16 clocks.
	for (u32 length = 3; length <= 8; ++length)
	{
		u32 const occupied = std::min(m_line_clocks, reads * length);
		// An isolated read waits half a transfer on average when the bus is occupied.
		m_isolated_wait[length - 3] = (occupied * (length + 1) << 15) / m_line_clocks;

		u32 const queued = 2 * first * occupied / m_line_clocks;
		u32 busy = first * (length - 2) + queued + extra_tile_bytes * length;
		if (extra_sprite_bytes && (busy < m_line_clocks))
		{
			// Wide sprite rows have about four times the effect of tile
			// bursts at low load. Estimate their share of the remaining
			// bandwidth as requests overlap at higher load.
			u32 const free = m_line_clocks - busy;
			busy += 4 * extra_sprite_bytes * length * free / (free + 4 * fetches.sprite_bytes * length);
		}
		// The heaviest measured load leaves about one twelfth of the CPU
		// throughput. Bound unmeasured loads at that point.
		u32 const limit = xavix_device::MAX_READ_STRETCH;
		busy = std::min(busy, m_line_clocks * (limit - 1) / limit);
		m_sustained_wait[length - 3] = (length + 2) * ((busy << 16) / (m_line_clocks - busy));
	}
}

//-------------------------------------------------
//  External bus
//-------------------------------------------------

u8 xavix_bus_device::dma_sample_r(u8 last_data)
{
	if (m_sample_address)
	{
		auto const dis = machine().disable_side_effects();
		return m_graphics_read_cb(m_sample_address);
	}
	return m_sample_sound ? m_sample_byte : last_data;
}

u32 xavix_bus_device::dma_grant(u8 clocks, u8 launch)
{
	// Wave and graphics transfers occupy the programmed number of clocks.
	// CPU and DMA read lengths also include the two turnaround clocks.
	if (m_line_sound_reads)
		m_sound->synchronize();
	u64 const issue = (attotime_to_clocks(machine().time() * 2) + 1) / 2 + launch;
	u64 grant = std::max(issue, m_bus_free);
	u8 const slot = BIT(m_external_arbiter_ctrl, 0) ? m_external_arbiter_select[m_external_arbiter_slot] : 0;
	m_external_arbiter_slot = (m_external_arbiter_slot + 1) & 7;

	// Fetch half a line ahead. The wrap entry at column 32 shares the
	// request time of column 31, then the first half of the next row follows.
	for (;;)
	{
		u64 graphics = ~u64(0);
		offs_t last = 0;
		while (m_column <= 32)
		{
			u32 const index = (m_column + 16) & 31;
			if (!m_graphics_address)
				m_graphics_address = m_graphics_fetches.first[index];
			if (m_graphics_address)
			{
				graphics = std::max(m_graphics_ready, m_grid_start + (m_column + (m_column < 16)) * COLUMN_CLOCKS);
				last = m_graphics_fetches.last[index];
				break;
			}
			advance_column();
		}

		u64 const sound = m_line_sound_reads && (m_sound_head != m_sound_position) ? m_sound_clock[m_sound_head] : ~u64(0);
		bool const wave = sound < graphics || (sound <= m_bus_free && slot != 1);
		u64 const next = std::min(graphics, sound);
		if (next > grant || (slot == 2 && next >= issue))
		{
			// A low-source read leaves the address undriven. It can see
			// the head of a burst beginning during its two-clock aperture.
			if (!clocks && !wave && graphics > grant && graphics - grant <= 2)
				m_sample_address = m_graphics_address;
			break;
		}

		if (wave)
		{
			m_sample_sound = true;
			m_sample_address = 0;
			m_sample_byte = m_sound_data[m_sound_head];
			m_bus_free = std::max(m_bus_free, sound) + m_sound_length[m_sound_head++];
		}
		else
		{
			m_sample_address = m_graphics_address;
			m_bus_free = std::max(m_bus_free, graphics) + m_external_read_clocks_cb(m_graphics_address) - 2;
			if (m_graphics_address >= last)
			{
				// Approximate setup between adjacent strips.
				m_graphics_ready = m_bus_free + 5;
				advance_column();
			}
			else
				++m_graphics_address;
		}
		grant = std::max(issue, m_bus_free);
	}

	if (clocks)
		m_bus_free = grant + clocks - 2;
	return grant - issue;
}

void xavix_bus_device::advance_column()
{
	m_graphics_address = 0;
	if (++m_column == 17)
		m_graphics_fetches = m_video->scanline_fetches(1).graphics;
}

void xavix_bus_device::before_cpu_read(u8 clocks)
{
	auto const transfer = m_dma->pending_transfer();
	if (!transfer || !transfer->reading)
		return;

	// A four-clock read sees the previous external byte. If the DMA read
	// is already on the bus, latch it before the CPU replaces that byte.
	u8 const source_clocks = m_external_read_clocks_cb(transfer->source);
	if (source_clocks && (clocks == 4 || source_clocks == 4)
			&& transfer->clocks - m_cpu_phase_cb() - m_cpu_wait_clocks < source_clocks)
		m_dma->latch_source();
}

u8 xavix_bus_device::external_wait(u8 clocks, u32 idle)
{
	u8 const priority = BIT(m_external_arbiter_ctrl, 0) ? m_external_arbiter_select[m_external_arbiter_slot] : 0;
	m_external_arbiter_slot = (m_external_arbiter_slot + 1) & 7;
	if (clocks < 5)
		return 0;

	// A multi-byte row can keep the bus occupied across intervening RAM accesses.
	// Estimate the queued time from the line load. The observed priority extremes
	// favour the CPU (3) or the display (1) when both request the bus.
	u32 const isolated = m_isolated_wait[clocks - 5];
	u32 wait = (!idle || m_row_bytes > 1) ? m_sustained_wait[clocks - 5] : isolated;
	if (m_row_bytes > 1)
	{
		// Estimate how much of the queue can drain between spaced CPU
		// reads. A new column can request another row every eight pixels.
		u32 const elapsed = m_row_bytes * (clocks - 2) + clocks + idle;
		if (idle && elapsed < COLUMN_CLOCKS)
			wait = std::min(wait, isolated + ((COLUMN_CLOCKS - elapsed) << 16));
		if (priority == 3)
			wait = std::min(wait, idle ? isolated : 2 * isolated);
		else if (priority == 1)
			wait = std::min(wait + 2 * isolated, (clocks * (xavix_device::MAX_READ_STRETCH - 1)) << 16);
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
	u8 const clocks = m_external_read_clocks_cb(source);
	u8 launch = 2;
	u32 read = clocks ? clocks : LOW_READ_CLOCKS;
	if (BIT(m_internal_arbiter_ctrl, 1))
	{
		launch = clocks ? 3 : 1;
		read = std::max<u8>(MIN_WAIT_READ_CLOCKS, clocks + 1);
	}
	m_first_dma_byte = start;
	if (start)
	{
		u8 const phase = m_cpu_phase_cb();
		launch += phase;
		read += launch;

		// After N low-source bytes a poll at cycle 2N sees the last write.
		// In normal mode Done and IRQ appear one CPU cycle later. In
		// wait-state mode the same poll already sees both signals.
		m_low_dma_irq_clocks = BIT(m_internal_arbiter_ctrl, 1) ? 1 : xavix_device::CLOCK_DIVIDER + 1 - phase;
	}

	// A single tile byte fits in the turnaround between DMA reads.
	// A low source samples the bus without driving an address.
	if (m_row_bytes > (clocks ? 1 : 0) || m_line_sound_reads)
		read += dma_grant(clocks, start ? launch : 0);
	return read;
}

u8 xavix_bus_device::dma_completion_clocks(offs_t source)
{
	return m_external_read_clocks_cb(source) ? 2 : m_low_dma_irq_clocks;
}

u8 xavix_bus_device::arbitrate_dma(u8 read_clocks, u8 phase, bool cpu_first)
{
	auto const transfer = m_dma->pending_transfer();
	if (!transfer)
		return std::exchange(m_cpu_wait_clocks, 0);

	// A pending source read still has the two-clock destination write ahead of it.
	int const source_clocks = m_external_read_clocks_cb(transfer->source);
	bool const slow = BIT(m_internal_arbiter_ctrl, 1);
	bool const sprite = m_video->sprite_dma_active();
	int const remaining = transfer->clocks;
	int const to_write = remaining + (transfer->reading ? 2 : 0);
	if (!read_clocks && cpu_first && (!slow || sprite))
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
	if (!read_clocks && sprite)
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
	// interleave with internal accesses. Longer CPU reads extend the byte.
	if (!source_clocks || (slow && source_clocks + 1 <= MIN_WAIT_READ_CLOCKS))
	{
		int const cycle = slow ? 4 : 3;
		if (read_clocks > cycle)
			m_dma->delay_transfer(read_clocks - cycle);
		return std::exchange(m_cpu_wait_clocks, 0);
	}
	if (!read_clocks && slow)
	{
		// Model the CPU using the last two clocks of each four-clock
		// internal access. A two-clock DMA write already granted or
		// starting at the same time holds the CPU. A later one waits.
		int const start = remaining - phase - m_cpu_wait_clocks - 2;
		u8 wait = std::exchange(m_cpu_wait_clocks, 0);
		if (start == 3)
			m_dma->delay_transfer(1);
		else if (start == 1 || start == 2)
			wait += start;
		return wait ? wait + 1 : 0;
	}

	int const period = source_clocks + 2;
	int const slot = (to_write + period - phase - m_cpu_wait_clocks) % period + 1;

	if (!read_clocks)
	{
		// Internal accesses coinciding with a byte boundary lose a clock.
		// Charge whole CPU cycles during the burst and carry the remainder
		// to the next external access or the end of the transfer.
		if (!m_first_dma_byte && slot == period)
			++m_cpu_wait_clocks;
		if (m_cpu_wait_clocks < 3)
			return 0;
		return std::exchange(m_cpu_wait_clocks, 0);
	}

	// With two external requests the read phases share turnaround time.
	// In steady traffic one pair takes the sum of the programmed lengths.
	int const overlap = slot - 4;
	u8 const wait = std::exchange(m_cpu_wait_clocks, 0) + std::max(0, overlap);
	int const delay = std::max(0, read_clocks - 6 + std::max(0, -overlap));
	if (delay)
		m_dma->delay_transfer(delay);
	return wait;
}

//-------------------------------------------------
//  CPU and sprite grants
//-------------------------------------------------

int xavix_bus_device::cpu_wait_r() const
{
	// Bit 1 forces a wait even when idle. With bit 0 alone the current
	// priority slot determines which requester waits.
	return BIT(m_internal_arbiter_ctrl, 1) || (!BIT(m_internal_arbiter_ctrl, 0) && m_video->sprite_dma_active());
}

void xavix_bus_device::sprite_access()
{
	if (m_generation == xavix_generation::ORIGINAL)
		advance_internal_slot();
}

u8 xavix_bus_device::cpu_access(bool external, u8 read_clocks)
{
	bool const cpu_first = BIT(m_internal_arbiter_ctrl, 0) && m_internal_arbiter_select[m_internal_arbiter_slot] == 3;
	u8 dma_wait = 0;
	if (dma_pending() && (read_clocks || !external))
		dma_wait = arbitrate_dma(read_clocks, m_cpu_phase_cb(), cpu_first);

	if (read_clocks)
		dma_wait = std::max(dma_wait, external_wait(read_clocks, m_external_idle));

	if (!external)
	{
		// RAM loops lose about one master clock per tilemap fetch slot.
		// Assume this fits within any wait already imposed by sprite DMA or $7810.
		m_internal_phase += xavix_device::CLOCK_DIVIDER * m_tilemap_reads;
		if (m_internal_phase >= m_line_clocks)
		{
			m_internal_phase -= m_line_clocks;
			dma_wait = std::max<u8>(1, dma_wait);
		}

		// The slot sequence continues between transfers and across control
		// changes. Each CPU low-bus access and sprite source read advances it.
		advance_internal_slot();
	}

	bool const was_requested = std::exchange(m_sprite_dma_requested, m_video->sprite_dma_active());
	// A CPU launch shares its first slot with the control write. Keep
	// granting during CPU accesses so an odd ROM read cannot add a byte.
	if (m_sprite_dma_requested && !m_video->sprite_dma_cpu_started() && !m_internal_arbiter_ctrl && !dma_pending())
		m_video->run_sprite_dma();
	else if (m_sprite_dma_requested)
	{
		bool const shared = !BIT(m_internal_arbiter_ctrl, 1);
		u32 grants = 1;
		if (read_clocks)
		{
			// The preceding internal grant fixes the phase of the first
			// external read. Carry fractional slots through a burst.
			u32 const period = shared ? 2 : 3;
			u32 const clocks = read_clocks + dma_wait + m_sprite_dma_phase;
			grants = clocks / period;
			m_sprite_dma_phase = clocks % period;
		}
		else if (!external)
		{
			// A CPU-first grant leaves one clock of a two-clock sprite
			// slot. Otherwise the two transfers share all four clocks
			// or interleave with the CPU, leaving one whole slot.
			m_sprite_dma_phase = cpu_first ? 1 : (shared ? 0 : 2);
			if (was_requested && !cpu_first)
			{
				// The initiating write grants just one byte.
				dma_wait = std::max<u8>(1, dma_wait);
				grants = (xavix_device::CLOCK_DIVIDER + dma_wait) / (shared ? 2 : 4);
			}
		}

		// CPU bus callbacks run on whole cycles. Include the fraction
		// carried from earlier waits when scheduling the granted bytes.
		u32 const divider = xavix_device::CLOCK_DIVIDER;
		u32 const wait = !external && !shared ? std::max<u8>(1, dma_wait) : dma_wait;
		u32 const clocks = std::max<u32>(divider, read_clocks) + wait + m_cpu_phase_cb();
		m_video->grant_sprite_dma(grants, clocks / divider * divider, shared);
	}

	if (read_clocks)
		m_external_idle = 0;
	else
		m_external_idle = std::min(COLUMN_CLOCKS, m_external_idle + xavix_device::CLOCK_DIVIDER + dma_wait);
	return dma_wait;
}

//-------------------------------------------------
//  Priority tables and control
//-------------------------------------------------

u8 xavix_bus_device::internal_arbiter_select_r(offs_t offset)
{
	return m_internal_arbiter_select[offset];
}

void xavix_bus_device::internal_arbiter_select_w(offs_t offset, u8 data)
{
	m_internal_arbiter_select[offset] = data & 0x03;
}

u8 xavix_bus_device::internal_arbiter_ctrl_r()
{
	return m_internal_arbiter_ctrl;
}

void xavix_bus_device::internal_arbiter_ctrl_w(u8 data)
{
	// On Super XaviX, bit 0 is stored without changing bus priority.
	LOG("%s: internal_arbiter_ctrl_w %02x\n", machine().describe_context(), data);
	m_internal_arbiter_ctrl = data & ((m_generation == xavix_generation::ORIGINAL) ? 0x03 : 0x01);
}

u8 xavix_bus_device::external_arbiter_select_r(offs_t offset)
{
	return m_external_arbiter_select[offset];
}

void xavix_bus_device::external_arbiter_select_w(offs_t offset, u8 data)
{
	m_external_arbiter_select[offset] = data & 0x03;
}

u8 xavix_bus_device::external_arbiter_ctrl_r()
{
	return m_external_arbiter_ctrl;
}

void xavix_bus_device::external_arbiter_ctrl_w(u8 data)
{
	// On Super XaviX, bit 0 is stored without changing bus priority.
	m_external_arbiter_ctrl = data & 0x03;
	if (m_generation == xavix_generation::ORIGINAL)
		m_dma->external_release_w(BIT(data, 1));
}
