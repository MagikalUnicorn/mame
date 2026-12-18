// license:BSD-3-Clause
// copyright-holders:David Haywood, MagikalUnicorn
/***************************************************************************

    XaviX internal and external bus arbitration. The two priority tables
    advance independently. A CPU read from cartridge ROM leaves the internal
    bus available for sprite DMA.

    Original XaviX timing is inferred from transfer counts on hardware.
    Graphics and sound contention is estimated from scanline demand and
    the spacing of external reads. Super XaviX arbitrates CPU accesses,
    sound, display fetches, the plotter and buffered DMA on independent buses.
    XaviX2000 implements priority register readback only.

***************************************************************************/

#include "emu.h"
#include "xavix_bus.h"

#include "xavix_dma.h"
#include "xavix_plotter.h"
#include "xavix_sound.h"

#include "cpu/m6502/xavix.h"

#include <algorithm>
#include <bit>
#include <limits>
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
	, m_plotter(*this, finder_base::DUMMY_TAG)
	, m_cpu_phase_cb(*this, 0)
	, m_external_read_clocks_cb(*this, 0)
	, m_graphics_read_cb(*this, 0xff)
	, m_memory_control_cb(*this, 0)
	, m_grant_timer(nullptr)
	, m_dispatching(false)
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

void xavix_bus_device::set_plotter(required_device<superxavix_plotter_device> const &plotter)
{
	m_plotter.set_tag(plotter);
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
		save_item(NAME(m_row_bytes));
		save_item(NAME(m_external_idle));
		save_item(NAME(m_cpu_wait_clocks));
		save_item(NAME(m_first_dma_byte));
		save_item(NAME(m_low_dma_irq_clocks));
		save_item(NAME(m_sprite_dma_phase));
		save_item(NAME(m_sprite_dma_requested));
	}
	else if (m_generation == xavix_generation::SUPER_XAVIX)
	{
		m_grant_timer = timer_alloc(FUNC(xavix_bus_device::super_bus_tick), this);
		save_item(NAME(m_next_grant));
		save_item(NAME(m_request_clock));
		save_item(NAME(m_new_requests));
		save_item(NAME(m_internal_cpu));
		save_item(NAME(m_internal_last));
		save_item(NAME(m_external_cpu));
		save_item(NAME(m_release_end));
		save_item(NAME(m_sprite_ready));
		save_item(NAME(m_read_ready));
		save_item(NAME(m_write_ready));
		save_item(NAME(m_internal_pending));
		save_item(NAME(m_external_pending));
		save_item(NAME(m_internal_blocked));
		save_item(NAME(m_external_last));
		save_item(NAME(m_request_address));
		save_item(NAME(m_request_bytes));
		save_item(NAME(m_burst.ready));
		save_item(NAME(m_burst.address));
		save_item(NAME(m_burst.client));
		save_item(NAME(m_burst.remaining));
		save_item(NAME(m_burst.control));
		save_item(NAME(m_steal.ready));
		save_item(NAME(m_steal.address));
		save_item(NAME(m_steal.client));
		save_item(NAME(m_steal.remaining));
		save_item(NAME(m_steal.control));
	}
	if (m_generation != xavix_generation::XAVIX_2000)
	{
		save_item(NAME(m_internal_arbiter_slot));
		save_item(NAME(m_external_arbiter_slot));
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
		m_row_bytes = 0;
		m_external_idle = COLUMN_CLOCKS;
		m_cpu_wait_clocks = 0;
		m_first_dma_byte = false;
		m_low_dma_irq_clocks = xavix_device::CLOCK_DIVIDER;
		m_sprite_dma_phase = 0;
		m_sprite_dma_requested = false;
		screen_device &screen = m_video->screen();
		m_line_clocks = (attotime_to_clocks(screen.scan_period() * 2) + 1) / 2;
		m_bus_timer->adjust(screen.time_until_pos((screen.vpos() + 1) % screen.height()), 0, screen.scan_period());
	}
	else if (m_grant_timer)
	{
		m_grant_timer->enable(false);
		m_next_grant = 0;
		m_request_clock = 0;
		m_new_requests = 0;
		m_internal_cpu = 0;
		m_internal_last = 0;
		m_external_cpu = 0;
		m_release_end = 0;
		m_sprite_ready = 0;
		m_read_ready = 0;
		m_write_ready = 0;
		m_internal_pending = 0;
		m_external_pending = 0;
		m_internal_blocked = 0;
		m_external_last = 0;
		m_request_address.fill(0);
		m_request_bytes.fill(0);
		m_burst = {};
		m_steal = {};
	}
	m_internal_arbiter_slot = 0;
	m_external_arbiter_slot = 0;
	std::ranges::fill(m_internal_arbiter_select, 0);
	m_internal_arbiter_ctrl = 0;
	std::ranges::fill(m_external_arbiter_select, 0);
	m_external_arbiter_ctrl = 0;
	if (m_bus_timer)
		m_dma->external_release_w(0);
}

//-------------------------------------------------
//  Super XaviX
//-------------------------------------------------

// In each slot, first consider requests in the selected group. Ties and
// unclaimed slots use the fixed priority order (low bit first).
u16 xavix_bus_device::select_request(u16 requests, u8 mode, bool external)
{
	u16 const preferred = requests & (external ? EXTERNAL_PRIORITY[mode] : INTERNAL_PRIORITY[mode]);
	u16 const eligible = preferred ? preferred : requests;
	return eligible & -eligible;
}

u8 xavix_bus_device::internal_priority(u64 cycle) const
{
	// A back-to-back grant sees the slot before the previous acknowledgement.
	return m_internal_arbiter_select[(m_internal_arbiter_slot - (cycle == m_internal_last + 1)) & 15];
}

u64 xavix_bus_device::current_clock() const
{
	if (m_generation == xavix_generation::SUPER_XAVIX)
		return attotime_to_clocks(machine().time() + attotime(0, clocks_to_attotime(1).attoseconds() / 2));
	return (attotime_to_clocks(machine().time() * 2) + 1) / 2;
}

u16 xavix_bus_device::pending_requests(u16 pending, u64 cycle) const
{
	// Sound and video latch requests on a clock edge. A grant on that
	// same edge can only see earlier requests, regardless of timer order.
	return cycle == m_request_clock ? (pending & ~m_new_requests) : pending;
}

u16 xavix_bus_device::internal_requests(u64 cycle) const
{
	u16 const blocked = cycle == m_internal_last + 1 ? m_internal_blocked : 0;
	u16 const plotter = (m_plotter->requested() && m_plotter->request_address() < 0x8000) ? PLOTTER : 0;
	return ((pending_requests(m_internal_pending, cycle) | plotter) & ~blocked)
			| ((m_video->sprite_dma_active() && cycle >= m_sprite_ready) ? SPRITE : 0)
			| ((m_dma->write_requested() && cycle >= m_write_ready) ? DMA : 0);
}

u16 xavix_bus_device::external_requests(u64 cycle) const
{
	u16 const dma = (m_dma->read_requested() && cycle >= m_read_ready) ? DMA : 0;
	u16 const plotter = (m_plotter->requested() && m_plotter->request_address() >= 0x8000) ? PLOTTER : 0;
	return (pending_requests(m_external_pending, cycle) | dma | plotter) & ~m_burst.client;
}

s32 xavix_bus_device::cpu_grant(bool instruction, bool write, u32 clocks, u32 first)
{
	u16 const cpu = instruction ? CPU_INSTRUCTION : CPU_DATA;
	if (!clocks)
	{
		// The internal data phase follows the request by one clock.
		if (m_grant_timer->enabled())
		{
			u64 const cycle = current_clock() + 1;
			if (select_request(internal_requests(cycle) | cpu, internal_priority(cycle), false) != cpu)
				return 0;
			m_internal_cpu = cycle;
			m_internal_last = cycle;
			m_internal_blocked = 0;
		}
		advance_internal_slot();
		return 1;
	}

	u64 const cycle = current_clock() + 1;
	u8 const slot = (m_external_arbiter_slot - (cycle == m_external_last + 1)) & 7;
	if (m_burst.client || m_steal.client)
	{
		// A CPU read can win the single transfer opened by sound on
		// this edge. The suspended reader retains the rest of its burst.
		if (write || !m_burst.client || !(m_steal.client & (WAVE | ENVELOPE))
				|| cycle + access_clocks(m_steal.control) - 1 != m_steal.ready || m_external_arbiter_select[slot] != 3)
		{
			u64 const ready = m_steal.client ? m_steal.ready : m_burst.ready;
			return ready >= cycle ? -s32(ready - cycle + 1) : 0;
		}
		m_burst.ready = cycle + first + access_clocks(m_burst.control) - 1;
		m_steal.client = 0;
		clocks = first;
		schedule_bus();
	}
	else if (BIT(m_external_arbiter_ctrl, 1))
	{
		// Only an external event can return the pins to the waiting CPU.
		return -std::numeric_limits<s32>::max();
	}
	else if (cycle < m_release_end)
		return -s32(m_release_end - cycle);
	else if (select_request(external_requests(cycle) | cpu, m_external_arbiter_select[slot], true) != cpu)
		return 0;

	m_external_cpu = cycle + clocks;
	m_external_last = write ? cycle : m_external_cpu - 1;
	m_external_arbiter_slot = (m_external_arbiter_slot + 1) & 7;
	return clocks;
}

u32 xavix_bus_device::cpu_burst_clocks(u32 sequential, u32 first, u32 &data_clocks)
{
	u32 clocks = sequential;
	u32 const requested = std::exchange(data_clocks, 0);
	if (m_external_pending & (WAVE | ENVELOPE))
	{
		u64 const now = current_clock();
		if (requested && (pending_requests(m_external_pending, now) & (WAVE | ENVELOPE))
				&& m_external_arbiter_select[(m_external_arbiter_slot - 1) & 7] == 3)
		{
			data_clocks = requested;
			m_external_arbiter_slot = (m_external_arbiter_slot + 1) & 7;
		}
		u32 const stolen = data_clocks ? data_clocks : steal_cycle(now);
		if (stolen)
		{
			clocks = stolen + first;
			m_external_cpu = m_external_cpu - sequential + clocks;
			m_external_last = m_external_cpu - 1;
			if (BIT(m_external_arbiter_ctrl, 1))
				m_release_end = m_external_cpu + 9;
			schedule_bus();
		}
	}
	m_external_arbiter_slot = (m_external_arbiter_slot + 1) & 7;
	return clocks;
}

void xavix_bus_device::schedule_bus()
{
	// Requests issued from inside a grant are considered together at
	// the end of the clock, once both buses have advanced.
	if (!m_dispatching)
		arm_bus(current_clock());
}

void xavix_bus_device::arm_bus(u64 now)
{
	u64 next = std::numeric_limits<u64>::max();
	if (m_internal_pending || m_video->sprite_dma_active() || m_dma->write_requested()
			|| (m_plotter->requested() && m_plotter->request_address() < 0x8000))
	{
		// A client cannot receive another internal grant on the clock
		// immediately following its acknowledgement.
		next = now + ((m_internal_cpu == now + 1 || !internal_requests(now + 1)) ? 2 : 1);
	}

	if (m_steal.client)
		next = std::min(next, m_steal.ready);
	else if (m_burst.client)
		next = std::min(next, m_burst.ready);
	else if (!BIT(m_external_arbiter_ctrl, 1))
	{
		bool const other = m_external_pending || (m_plotter->requested() && m_plotter->request_address() >= 0x8000);
		if (other || m_dma->read_requested())
		{
			u64 const start = std::max(m_release_end, m_external_cpu);
			next = std::min(next, std::max(start, other ? now + 1 : std::max(now + 1, m_read_ready)));
		}
	}

	if (next != std::numeric_limits<u64>::max() && (!m_grant_timer->enabled() || next < m_next_grant))
	{
		m_next_grant = std::max(now + 1, next);
		m_grant_timer->adjust(clocks_to_attotime(m_next_grant - now));
	}
}

void xavix_bus_device::dma_request()
{
	if (m_burst.client != DMA)
		m_read_ready = current_clock() + 2;
	schedule_bus();
}

void xavix_bus_device::sprite_request()
{
	m_sprite_ready = current_clock() + 2;
	schedule_bus();
}

void xavix_bus_device::sound_request(bool envelope, bool external, u32 address)
{
	request(envelope ? ENVELOPE : WAVE, external, address, 1);
}

void xavix_bus_device::video_request(superxavix_video_device::fetch_type type, bool external, u32 address, u8 bytes)
{
	request(VIDEO_CLIENTS[u8(type)], external, address, bytes);
}

void xavix_bus_device::request(u16 client, bool external, u32 address, u8 bytes)
{
	assert(!((m_internal_pending | m_external_pending) & client));
	if (external)
	{
		u32 const index = std::countr_zero(client);
		assert(index < m_request_address.size());
		m_request_address[index] = address;
		m_request_bytes[index] = bytes;
		m_external_pending |= client;
	}
	else
	{
		assert(bytes == 1);
		m_internal_pending |= client;
	}

	u64 const now = m_dispatching ? m_next_grant : current_clock();
	if (now != m_request_clock)
	{
		m_request_clock = now;
		m_new_requests = 0;
	}
	m_new_requests |= client;
	if (!m_dispatching)
		arm_bus(now);
}

void xavix_bus_device::complete_request(u16 client, u8 count, u64 cycle)
{
	if (m_external_pending & client)
	{
		// A display request may receive just one transfer while a
		// different client has a read burst in progress.
		u32 const index = std::countr_zero(client);
		m_request_address[index] += count;
		m_request_bytes[index] -= count;
		if (!m_request_bytes[index])
			m_external_pending &= ~client;
	}
	else
		m_internal_pending &= ~client;

	if (client & (WAVE | ENVELOPE))
		m_sound->grant(client == ENVELOPE);
	else
	{
		auto const entry = std::ranges::find(VIDEO_CLIENTS, client);
		assert(entry != VIDEO_CLIENTS.end());
		downcast<superxavix_video_device &>(*m_video).fetch_complete(superxavix_video_device::fetch_type(entry - VIDEO_CLIENTS.begin()), count, cycle);
	}
}

u8 xavix_bus_device::access_clocks(u8 control)
{
	u8 const clocks = BIT(control, 1, 3);
	return clocks ? clocks : 8;
}

u8 xavix_bus_device::next_clocks(u8 control, u32 address, u32 next)
{
	u8 const page = BIT(control, 4, 2);
	if (!page || ((address ^ next) & ~util::make_bitmask<u32>(page + 1)))
		return access_clocks(control);
	u8 const clocks = BIT(control, 6, 2);
	return clocks ? clocks : 4;
}

void xavix_bus_device::begin_transfer(external_transfer &transfer, u16 client, u64 cycle)
{
	transfer.client = client;
	if (client == DMA)
	{
		// CPU writes to the DMA source affect the next request. The
		// external address latch advances independently within a burst.
		transfer.address = m_dma->source_address();
		transfer.remaining = m_dma->burst_length();
	}
	else if (client == PLOTTER)
	{
		m_plotter->begin_access();
		transfer.address = m_plotter->request_address();
		transfer.remaining = m_plotter->request_bytes();
		if (m_plotter->write_requested())
		{
			// Both bytes are latched on one write grant.
			m_external_last = cycle;
			m_external_arbiter_slot = (m_external_arbiter_slot + 1) & 7;
		}
	}
	else
	{
		u32 const index = std::countr_zero(client);
		transfer.address = m_request_address[index];
		transfer.remaining = m_request_bytes[index];
	}
	u32 const region = BIT(transfer.address, 21, 2);
	transfer.control = m_memory_control_cb(region < 2 ? 0 : region - 1);
	transfer.ready = cycle + access_clocks(transfer.control) - 1;
}

u8 xavix_bus_device::steal_cycle(u64 cycle)
{
	// A pending sound read opens one transfer between successive reads
	// of a burst. The current priority slot still selects the winner.
	// A plotter write needs its own write grant.
	u16 const requests = external_requests(cycle) & ~(m_plotter->write_requested() ? PLOTTER : 0);
	if (!(requests & (WAVE | ENVELOPE)) || m_steal.client)
		return 0;
	u8 const slot = (m_external_arbiter_slot - 1) & 7;
	u16 const client = select_request(requests, m_external_arbiter_select[slot], true);
	begin_transfer(m_steal, client, cycle + 1);
	return access_clocks(m_steal.control);
}

void xavix_bus_device::complete_transfer(external_transfer &transfer, u64 cycle)
{
	bool const write = transfer.client == PLOTTER && m_plotter->write_requested();
	bool const word = !write && BIT(transfer.control, 0);
	u8 const lanes = word ? 2 : 1;
	u8 const count = word ? 2 - BIT(transfer.address, 0) : 1;
	if (!write)
	{
		m_external_last = std::max(m_external_last, cycle);
		m_external_arbiter_slot = (m_external_arbiter_slot + 1) & 7;
	}
	if (transfer.client == PLOTTER)
		m_plotter->accept(std::min(transfer.remaining, count));
	else if (transfer.client == DMA)
	{
		if (!m_dma->write_requested())
			m_write_ready = cycle + 2;
		m_dma->accept_read(transfer.address, lanes);
	}
	else
		complete_request(transfer.client, std::min(transfer.remaining, count), cycle);

	// DMA checks both enabled lanes for termination, even on an odd
	// source. Display bursts count only bytes from the requested address.
	bool const done = transfer.client == DMA ? (transfer.remaining <= lanes || !m_dma->active()) : (transfer.remaining <= count);
	if (&transfer == &m_steal || done)
	{
		transfer.client = 0;
		if (&transfer == &m_burst && BIT(m_external_arbiter_ctrl, 1))
			m_release_end = cycle + 10;
	}
	else
	{
		u32 const next = transfer.address + count;
		u8 const stolen = write ? 0 : steal_cycle(cycle);
		// Only uninterrupted reads can use page timing.
		transfer.ready = cycle + ((write || stolen)
				? stolen + access_clocks(transfer.control)
				: next_clocks(transfer.control, transfer.address, next));
		transfer.address = next;
		transfer.remaining -= count;
	}
}

void xavix_bus_device::service_external(u64 cycle)
{
	if (m_steal.client)
	{
		if (cycle >= m_steal.ready)
			complete_transfer(m_steal, cycle);
		return;
	}
	if (!m_burst.client)
	{
		if (cycle < m_external_cpu || cycle < m_release_end || BIT(m_external_arbiter_ctrl, 1))
			return;
		u8 const slot = (m_external_arbiter_slot - (cycle == m_external_last + 1)) & 7;
		u16 const client = select_request(external_requests(cycle), m_external_arbiter_select[slot], true);
		if (!client)
			return;
		begin_transfer(m_burst, client, cycle);
	}
	if (cycle >= m_burst.ready)
		complete_transfer(m_burst, cycle);
}

TIMER_CALLBACK_MEMBER(xavix_bus_device::super_bus_tick)
{
	u64 const cycle = m_next_grant;
	m_dispatching = true;
	if (cycle != m_internal_cpu)
	{
		u16 const client = select_request(internal_requests(cycle), internal_priority(cycle), false);
		if (client)
		{
			m_internal_last = cycle;
			m_internal_blocked = client;
			advance_internal_slot();
			switch (client)
			{
			case SPRITE:
				m_video->accept_sprite_read();
				m_sprite_ready = cycle + 2;
				break;
			case PLOTTER:
				m_plotter->accept(1);
				break;
			case DMA:
				m_dma->accept_write();
				m_write_ready = cycle + 2;
				if (m_burst.client != DMA && !m_dma->write_requested())
					m_read_ready = cycle + 3;
				break;
			default:
				complete_request(client, 1, cycle);
				break;
			}
		}
	}
	service_external(cycle);
	m_dispatching = false;
	arm_bus(cycle);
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
	u64 const start = current_clock();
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
	u64 const issue = current_clock() + launch;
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
	u8 const previous = std::exchange(m_external_arbiter_ctrl, data & 0x03);
	if (m_bus_timer)
		m_dma->external_release_w(BIT(data, 1));
	else if (m_grant_timer && BIT(previous ^ data, 1))
	{
		// FREE is sampled at a burst boundary. A pulse entirely inside a
		// burst has no effect. Releasing the pins takes eight clocks.
		u64 const now = current_clock();
		if (!m_burst.client)
		{
			if (BIT(data, 1))
				m_release_end = std::max(now + 1, m_external_cpu) + 9;
			else if (now < m_external_cpu)
				m_release_end = 0;
			else
				m_release_end = std::max(m_release_end, now + 3);
		}
		if (!BIT(data, 1))
			schedule_bus();
	}
}
