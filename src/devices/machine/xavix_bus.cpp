// license:BSD-3-Clause
// copyright-holders:David Haywood, MagikalUnicorn
/***************************************************************************

    XaviX internal and external bus arbitration. The two priority tables
    advance independently. A CPU read from cartridge ROM leaves the internal
    bus available for sprite DMA.

    Original XaviX timing is inferred from transfer counts on hardware.
    Graphics and sound contention is estimated from scanline demand and
    the spacing of external reads. SuperXaviX arbitrates CPU accesses,
    sound, the plotter and buffered DMA on independent buses, reserving
    a share of each bus for the display once per scanline. This avoids
    the significant host CPU cost of scheduling each display fetch.

    XaviX2000 implements priority register readback only.

***************************************************************************/

#include "emu.h"
#include "xavix_bus.h"

#include "xavix_dma.h"
#include "xavix_plotter.h"
#include "xavix_soc.h"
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

xavix_bus_device::xavix_bus_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock, xavix_generation generation)
	: device_t(mconfig, XAVIX_BUS, tag, owner, clock)
	, m_generation(generation)
	, m_video(*this, finder_base::DUMMY_TAG)
	, m_sound(*this, finder_base::DUMMY_TAG)
	, m_dma(*this, finder_base::DUMMY_TAG)
	, m_plotter(*this, finder_base::DUMMY_TAG)
	, m_cpu_phase_cb(*this, 0)
	, m_external_access_clocks_cb(*this, 0)
	, m_graphics_read_cb(*this, 0xff)
	, m_memory_control_cb(*this)
	, m_grant_timer(nullptr)
	, m_update_cb(*this)
	, m_clock_cb(*this)
	, m_update_order(0)
	, m_dispatching(false)
	, m_scanline_timer(nullptr)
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

bool xavix_bus_device::cpu_internal_block_grant(u32 accesses, u32 clocks)
{
	if (m_internal_pending)
		return false;
	if (!m_update_order && (m_grant_timer->enabled() || m_video->sprite_dma_active() || m_dma->active()
			|| m_dma->write_requested() || m_plotter->requested()))
		return false;

	if (m_update_order || m_internal.display_clocks)
	{
		// Use bus time for both execution backends, including on multi-CPU
		// boards. Fall back to individual grants across a display window.
		u64 const now = current_clock();
		if (m_internal.display_clocks)
		{
			u32 const phase = now & (COLUMN_CLOCKS - 1);
			if (phase < m_internal.display_clocks || phase + clocks > COLUMN_CLOCKS)
				return false;
		}
		m_internal_cpu = m_internal.last = now + clocks - 1;
		m_internal_blocked = 0;
	}
	m_internal.advance(accesses);
	return true;
}

void xavix_bus_device::device_start()
{
	if (m_generation == xavix_generation::ORIGINAL)
	{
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
		save_item(NAME(m_graphics_fetches.header_end));
		save_item(NAME(m_graphics_fetches.commands));
		save_item(NAME(m_graphics_commands));
		save_item(NAME(m_grid_start));
		save_item(NAME(m_graphics_ready));
		save_item(NAME(m_graphics_address));
		save_item(NAME(m_column));
		save_item(NAME(m_bus_free));
		save_item(NAME(m_sample_address));
		save_item(NAME(m_sample_sound));
		save_item(NAME(m_sample_byte));
		save_item(NAME(m_tilemap_wait));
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
		save_item(NAME(m_sprite_dma_slots));
		save_item(NAME(m_sprite_dma_requested));
	}
	else if (m_generation == xavix_generation::SUPER_XAVIX)
	{
		m_grant_timer = timer_alloc(FUNC(xavix_bus_device::super_bus_tick), this);
		m_update_cb.resolve_safe(0);
		m_clock_cb.resolve();
		save_item(NAME(m_update_order));
		m_memory_control_cb.resolve_safe(0);
		save_item(NAME(m_next_grant));
		save_item(NAME(m_request_clock));
		save_item(NAME(m_new_requests));
		save_item(NAME(m_internal_cpu));
		save_item(NAME(m_internal.last));
		save_item(NAME(m_external_cpu));
		save_item(NAME(m_release_end));
		save_item(NAME(m_sprite_ready));
		save_item(NAME(m_read_ready));
		save_item(NAME(m_write_ready));
		save_item(NAME(m_internal_pending));
		save_item(NAME(m_external_pending));
		save_item(NAME(m_internal_blocked));
		save_item(NAME(m_external.last));
		save_item(NAME(m_sound_address));
		save_item(NAME(m_internal.display_clocks));
		save_item(NAME(m_external.display_clocks));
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
		m_scanline_timer = timer_alloc(FUNC(xavix_bus_device::bus_scanline), this);
		save_item(NAME(m_internal.slot));
		save_item(NAME(m_external.slot));
	}
	save_item(NAME(m_internal.select));
	save_item(NAME(m_internal.control));
	save_item(NAME(m_external.select));
	save_item(NAME(m_external.control));
}

void xavix_bus_device::device_reset()
{
	if (m_generation == xavix_generation::ORIGINAL)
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
		m_graphics_commands = 0;
		m_graphics_address = 0;
		m_column = 0;
		m_bus_free = 0;
		m_sample_address = 0;
		m_sample_sound = false;
		m_sample_byte = 0;
		m_tilemap_wait = 0;
		m_isolated_wait.fill(0);
		m_sustained_wait.fill(0);
		m_internal_phase = 0;
		m_external_phase = 0;
		m_row_bytes = 0;
		m_cpu_wait_clocks = 0;
		m_first_dma_byte = false;
		m_low_dma_irq_clocks = xavix_device::CLOCK_DIVIDER;
		m_sprite_dma_phase = 0;
		m_sprite_dma_slots = 0;
		m_sprite_dma_requested = false;
		screen_device &screen = m_video->screen();
		m_line_clocks = xavix_soc_device::rounded_master_clocks(*this, screen.scan_period());
		m_external_idle = m_line_clocks;
		m_scanline_timer->adjust(screen.time_until_pos((screen.vpos() + 1) % screen.height()), 0, screen.scan_period());
	}
	else if (m_generation == xavix_generation::SUPER_XAVIX)
	{
		screen_device &screen = m_video->screen();
		m_scanline_timer->adjust(screen.time_until_pos((screen.vpos() + 1) % screen.height(), 1));
		m_update_order = 0;
		m_grant_timer->enable(false);
		m_next_grant = 0;
		m_request_clock = 0;
		m_new_requests = 0;
		m_internal_cpu = 0;
		m_external_cpu = 0;
		m_release_end = 0;
		m_sprite_ready = 0;
		m_read_ready = 0;
		m_write_ready = 0;
		m_internal_pending = 0;
		m_external_pending = 0;
		m_internal_blocked = 0;
		m_sound_address.fill(0);
		m_burst = {};
		m_steal = {};
	}
	m_internal = {};
	m_external = {};
	if (m_generation == xavix_generation::ORIGINAL)
		m_dma->external_release_w(0);
}

//-------------------------------------------------
//  Bus grants
//-------------------------------------------------

// In each slot, first consider requests in the selected group. Ties and
// unclaimed slots use the fixed priority order (low bit first).
u16 xavix_bus_device::select_request(u16 requests, u8 mode, bool external)
{
	u16 const preferred = requests & (external ? EXTERNAL_PRIORITY[mode] : INTERNAL_PRIORITY[mode]);
	u16 const eligible = preferred ? preferred : requests;
	return eligible & -eligible;
}

u64 xavix_bus_device::current_clock() const
{
	if (m_generation == xavix_generation::SUPER_XAVIX)
		return m_clock_cb(*this);
	return xavix_soc_device::rounded_master_clocks(*this, machine().time());
}

u16 xavix_bus_device::pending_requests(u16 pending, u64 cycle) const
{
	// Sound requests latch on a clock edge. A grant on that
	// same edge can only see earlier requests, regardless of timer order.
	return cycle == m_request_clock ? (pending & ~m_new_requests) : pending;
}

inline ATTR_FORCE_INLINE u16 xavix_bus_device::internal_requests(u64 cycle) const
{
	if (!m_internal_pending && !m_plotter->requested() && !m_video->sprite_dma_active() && !m_dma->write_requested())
		return 0;
	u16 const blocked = cycle == m_internal.last + 1 ? m_internal_blocked : 0;
	u16 const plotter = (m_plotter->requested() && m_plotter->request_address() < 0x8000) ? PLOTTER : 0;
	u16 const requests = ((pending_requests(m_internal_pending, cycle) | plotter) & ~blocked)
			| ((m_video->sprite_dma_active() && cycle >= m_sprite_ready) ? SPRITE : 0)
			| ((m_dma->write_requested() && cycle >= m_write_ready) ? DMA : 0);
	if (m_internal.display_wait(cycle) && select_request(requests | DISPLAY, m_internal.priority(cycle), false) == DISPLAY)
		return 0;
	return requests;
}

u16 xavix_bus_device::external_requests(u64 cycle) const
{
	u16 const dma = (m_dma->active() && cycle >= m_read_ready && m_dma->read_requested()) ? DMA : 0;
	u16 const plotter = (m_plotter->requested() && m_plotter->request_address() >= 0x8000) ? PLOTTER : 0;
	u16 const requests = (pending_requests(m_external_pending, cycle) | dma | plotter) & ~m_burst.client;
	if (m_external.display_wait(cycle) && select_request(requests | DISPLAY, m_external.priority(cycle), true) == DISPLAY)
		return 0;
	return requests;
}

bool xavix_bus_device::cpu_internal_grant(u64 now)
{
	// The internal data phase follows the request by one clock.
	if (m_internal.display_clocks || grant_pending())
	{
		u64 const cycle = (now == std::numeric_limits<u64>::max() ? current_clock() : now) + 1;
		if (m_internal.priority(cycle) != CPU_PRIORITY && (m_internal.display_wait(cycle) || internal_requests(cycle)))
			return false;
		m_internal_cpu = cycle;
		m_internal.last = cycle;
		m_internal_blocked = 0;
	}
	m_internal.advance();
	return true;
}

s32 xavix_bus_device::cpu_external_grant(bool write, u32 clocks, u32 first, u64 now)
{
	u64 const cycle = (now == std::numeric_limits<u64>::max() ? current_clock() : now) + 1;
	u8 const priority = m_external.priority(cycle);
	if (m_burst.client || m_steal.client)
	{
		// A CPU read can win the single transfer opened by sound on
		// this edge. The suspended reader retains the rest of its burst.
		if (write || !m_burst.client || !(m_steal.client & (WAVE | ENVELOPE))
				|| cycle + xavix_bus_timing(m_steal.control).access_clocks() - 1 != m_steal.ready || priority != CPU_PRIORITY)
		{
			u64 const ready = m_steal.client ? m_steal.ready : m_burst.ready;
			return ready >= cycle ? -s32(ready - cycle + 1) : 0;
		}
		m_burst.ready = cycle + first + xavix_bus_timing(m_burst.control).access_clocks() - 1;
		m_steal.client = 0;
		clocks = first;
		schedule_bus();
	}
	else if (BIT(m_external.control, 1))
	{
		// Only an external event can return the pins to the waiting CPU.
		return -std::numeric_limits<s32>::max();
	}
	else if (cycle < m_release_end)
		return -s32(m_release_end - cycle);
	else if (priority != CPU_PRIORITY)
	{
		if (u32 const wait = m_external.display_wait(cycle))
		{
			// A change of priority can allow the CPU through before the
			// end of the window. Otherwise skip directly to its end.
			if (std::ranges::find(m_external.select, CPU_PRIORITY) != m_external.select.end())
				return 0;
			return -s32(wait);
		}
		if (external_requests(cycle))
			return 0;
	}

	m_external_cpu = cycle + clocks;
	m_external.last = write ? cycle : m_external_cpu - 1;
	m_external.advance();
	return clocks;
}

u32 xavix_bus_device::cpu_burst_clocks(u32 sequential, u32 first, u32 &data_clocks)
{
	u32 clocks = sequential;
	u32 const requested = std::exchange(data_clocks, 0);
	if (m_external_pending)
	{
		u64 const now = current_clock();
		if (requested && pending_requests(m_external_pending, now)
				&& m_external.previous_priority() == CPU_PRIORITY)
		{
			data_clocks = requested;
			m_external.advance();
		}
		u32 const stolen = data_clocks ? data_clocks : steal_cycle(now);
		if (stolen)
		{
			clocks = stolen + first;
			m_external_cpu = m_external_cpu - sequential + clocks;
			m_external.last = m_external_cpu - 1;
			if (BIT(m_external.control, 1))
				m_release_end = m_external_cpu + 9;
			schedule_bus();
		}
	}
	m_external.advance();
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
	bool const internal_dma = m_video->sprite_dma_active() || m_dma->write_requested();
	bool const plotter = m_plotter->requested();
	bool const synchronize = internal_dma || m_dma->active() || plotter;

	// A new request cannot displace the current beat. A sound request
	// can still open a transfer when that beat returns.
	u64 next = std::numeric_limits<u64>::max();
	if (m_steal.client)
		next = m_steal.ready;
	else if (m_burst.client)
		next = m_burst.ready;
	else if (!BIT(m_external.control, 1))
	{
		bool const other = m_external_pending || (plotter && m_plotter->request_address() >= 0x8000);
		if (other || (m_dma->active() && m_dma->read_requested()))
		{
			u64 const start = std::max(m_release_end, m_external_cpu);
			next = std::max(start, other ? now + 1 : std::max(now + 1, m_read_ready));
		}
	}

	// Internal requests can only bring the grant forward to the next
	// clock or the one after it. Keep an earlier timer in its original
	// position among other events on that edge.
	if (next > now + 1 && (m_internal_pending || internal_dma || (plotter && m_plotter->request_address() < 0x8000)))
	{
		u16 const blocked = (m_internal.last == now) ? m_internal_blocked : 0;
		u16 const ready = (internal_dma || plotter)
				? internal_requests(now + 1)
				: (pending_requests(m_internal_pending, now + 1) & ~blocked);
		next = now + ((m_internal_cpu == now + 1 || !ready) ? 2 : 1);
	}

	// DMA and plotter writes can reach mapped devices. Keep the earliest
	// pending grant on the scheduler until the last buffered write drains.
	if (synchronize && m_update_order)
		next = std::min(next, m_next_grant);
	else if (grant_pending() && next >= m_next_grant)
		return;
	if (next != std::numeric_limits<u64>::max())
	{
		m_next_grant = std::max(now + 1, next);
		m_update_order = !synchronize && !m_grant_timer->enabled() ? m_update_cb(m_next_grant) : 0;
		if (!m_update_order)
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
	u16 const client = envelope ? ENVELOPE : WAVE;
	assert(!((m_internal_pending | m_external_pending) & client));
	if (external)
	{
		m_sound_address[envelope] = address;
		m_external_pending |= client;
	}
	else
		m_internal_pending |= client;

	u64 const now = m_dispatching ? m_next_grant : current_clock();
	if (now != m_request_clock)
	{
		m_request_clock = now;
		m_new_requests = 0;
	}
	m_new_requests |= client;
	// Requests latched on this edge can share the next grant timer.
	if (!m_dispatching && (!grant_pending() || m_next_grant > now + 1))
		arm_bus(now);
}

void xavix_bus_device::complete_sound_read(u16 client)
{
	assert(client == WAVE || client == ENVELOPE);
	m_external_pending &= ~client;
	m_internal_pending &= ~client;
	m_sound->grant(client == ENVELOPE);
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
			m_external.last = cycle;
			m_external.advance();
		}
	}
	else
	{
		transfer.address = m_sound_address[client == ENVELOPE];
		transfer.remaining = 1;
	}
	transfer.control = m_memory_control_cb(xavix_bus_timing::fixed_region(transfer.address));
	transfer.ready = cycle + xavix_bus_timing(transfer.control).access_clocks() - 1;
}

u8 xavix_bus_device::steal_cycle(u64 cycle)
{
	// A pending sound read opens one transfer between successive reads
	// of a burst. The current priority slot still selects the winner.
	// A plotter write needs its own write grant.
	if (!m_external_pending || m_steal.client)
		return 0;
	u16 const requests = external_requests(cycle) & ~(m_plotter->write_requested() ? PLOTTER : 0);
	if (!(requests & (WAVE | ENVELOPE)))
		return 0;
	u16 const client = select_request(requests, m_external.previous_priority(), true);
	begin_transfer(m_steal, client, cycle + 1);
	return xavix_bus_timing(m_steal.control).access_clocks();
}

void xavix_bus_device::complete_transfer(external_transfer &transfer, u64 cycle)
{
	bool const write = transfer.client == PLOTTER && m_plotter->write_requested();
	xavix_bus_timing const timing(transfer.control);
	u8 const lanes = timing.lanes();
	u8 const count = write ? 1 : timing.transfer_bytes(transfer.address);
	if (!write)
	{
		m_external.last = std::max(m_external.last, cycle);
		m_external.advance();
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
		complete_sound_read(transfer.client);

	// DMA checks both enabled lanes for termination, even on an odd
	// source. The plotter counts bytes from the requested address.
	bool const done = transfer.client == DMA ? (transfer.remaining <= lanes || !m_dma->active()) : (transfer.remaining <= count);
	if (&transfer == &m_steal || done)
	{
		transfer.client = 0;
		if (&transfer == &m_burst && BIT(m_external.control, 1))
			m_release_end = cycle + 10;
	}
	else
	{
		u32 const next = transfer.address + count;
		u8 const stolen = write ? 0 : steal_cycle(cycle);
		// Only uninterrupted reads can use page timing.
		transfer.ready = cycle + ((write || stolen)
				? stolen + timing.access_clocks()
				: timing.burst_clocks(transfer.address, next));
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
		if (cycle < m_external_cpu || cycle < m_release_end || BIT(m_external.control, 1))
			return;
		u16 const requests = external_requests(cycle);
		if (!requests)
			return;
		u16 const client = select_request(requests, m_external.priority(cycle), true);
		begin_transfer(m_burst, client, cycle);
	}
	if (cycle >= m_burst.ready)
		complete_transfer(m_burst, cycle);
}

TIMER_CALLBACK_MEMBER(xavix_bus_device::super_bus_tick)
{
	internal_update(m_next_grant);
}

void xavix_bus_device::internal_update(u64 cycle)
{
	m_update_order = 0;
	m_dispatching = true;
	if (cycle != m_internal_cpu)
	{
		u16 const requests = internal_requests(cycle);
		if (requests)
		{
			u16 const client = select_request(requests, m_internal.priority(cycle), false);
			m_internal.last = cycle;
			m_internal_blocked = client;
			m_internal.advance();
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
				complete_sound_read(client);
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
	m_sound_length[m_sound_position] = m_external_access_clocks_cb(address);
	m_sound_data[m_sound_position++] = data;
	if (m_sound_head == m_sound_position)
		++m_sound_head;
	++m_sound_reads;
}

TIMER_CALLBACK_MEMBER(xavix_bus_device::bus_scanline)
{
	if (m_generation == xavix_generation::SUPER_XAVIX)
	{
		// Spread tile, sprite and bitmap traffic over the line in eight-pixel
		// columns. Leave one grant opportunity even on an oversubscribed bus.
		screen_device &screen = m_video->screen();
		u32 const clocks = xavix_soc_device::rounded_master_clocks(*this, screen.scan_period());
		auto const share = [clocks] (u32 demand)
		{
			return std::min(COLUMN_CLOCKS - 1, (demand * COLUMN_CLOCKS + clocks / 2) / clocks);
		};

		auto const reads = downcast<superxavix_video_device &>(*m_video).display_reads();
		u32 external = 0;
		for (u32 region = 0; region < reads.bytes.size(); ++region)
		{
			if (reads.bytes[region])
			{
				xavix_bus_timing const timing(m_memory_control_cb(region));
				u32 const lanes = timing.lanes();
				u32 const first = reads.bursts[region];
				u32 const transfers = (reads.bytes[region] + lanes - 1) / lanes;
				external += first * timing.access_clocks();
				external += (std::max(first, transfers) - first) * timing.burst_clocks(0, lanes);
			}
		}
		m_internal.display_clocks = share(reads.internal);
		m_external.display_clocks = share(external);
		// Sample just after the raster origin so row zero sees the new field.
		m_scanline_timer->adjust(screen.time_until_pos((screen.vpos() + 1) % screen.height(), 1));
		return;
	}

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
	// Original XaviX RAM loops give these extra master clocks per 910
	// internal accesses for zero to six planes at each tile spacing.
	// Interpolate for rows with only some attribute bytes fetched.
	static constexpr std::array<u8, 7> TILE8_WAIT_CLOCKS = { 0, 33, 36, 39, 49, 89, 96 };
	static constexpr std::array<u8, 7> TILE16_WAIT_CLOCKS = { 0, 13, 17, 30, 37, 45, 49 };
	auto const cost = [] (auto const &table, u32 reads, u32 columns) -> u32
	{
		u32 const planes = reads / columns;
		if (planes >= table.size() - 1)
			return table.back();
		return table[planes] + ((table[planes + 1] - table[planes]) * (reads % columns) + columns / 2) / columns;
	};

	// With mixed widths the sixteen-pixel map joins every second fetch.
	u32 const narrow = fetches.map_reads_8;
	u32 const wide = fetches.map_reads_16;
	m_tilemap_wait = narrow
		? (cost(TILE8_WAIT_CLOCKS, narrow, 32) + cost(TILE8_WAIT_CLOCKS, narrow + wide * 2, 32) + 1) / 2
		: cost(TILE16_WAIT_CLOCKS, wide, 16);
	m_graphics_fetches = m_column > 16 ? m_video->scanline_fetches(1).graphics : fetches.graphics;
	m_graphics_address = 0;
	m_graphics_commands = 0;

	// Single-byte sprite rows cost about three single-byte tiles. Only the
	// first request in a burst can overlap the CPU turnaround.
	u32 const first = m_line_sound_reads + fetches.header_bytes + fetches.tile_rows + 3 * fetches.sprite_rows;
	u32 const extra_tile_bytes = fetches.tile_bytes - fetches.tile_rows;
	u32 const extra_sprite_bytes = fetches.sprite_bytes - fetches.sprite_rows;
	u32 const reads = first + extra_tile_bytes + extra_sprite_bytes;

	// Average bytes requested per row, keeping the wider of the two engines.
	m_row_bytes = std::max({ fetches.tile_bytes / std::max(1U, fetches.tile_rows),
			fetches.sprite_bytes / std::max(1U, fetches.sprite_rows), fetches.header_bytes ? 1U : 0U });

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
		m_sustained_wait[length - 3] = xavix_bus_timing::clocks_with_turnaround(length) * ((busy << 16) / (m_line_clocks - busy));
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

	u64 const now = current_clock() + m_cpu_phase_cb();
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
	u8 const priority = m_external.gated_priority();
	if (dma_access)
		m_external.advance();

	// Fetch half a line ahead. Column zero is fetched at the end of
	// this row and again at the start of the next. Sparse maps expose
	// a three-clock offset even when column 31 is empty.
	for (;;)
	{
		u64 graphics = ~u64(0);
		offs_t address = 0;
		u32 index = 0;
		while (m_column <= 32)
		{
			u64 const slot = m_grid_start + (m_column + (m_column < 16)) * COLUMN_CLOCKS;
			if (!dma_access && slot >= now)
				break;
			index = (m_column <= 16) ? (m_column + 16) & 31 : m_column - 17;
			if (!m_graphics_address && !m_graphics_commands)
			{
				m_graphics_address = m_graphics_fetches.first[index];
				m_graphics_commands = m_graphics_fetches.commands[index];
			}
			if (m_graphics_address || m_graphics_commands)
			{
				graphics = std::max(m_graphics_ready, slot + (m_column == 16 ? xavix_device::CLOCK_DIVIDER : 0));
				address = m_graphics_commands
						? (m_graphics_fetches.header_end[index] - std::bit_width(m_graphics_commands)) & 0x07ffffff
						: m_graphics_address;
				break;
			}
			advance_column();
		}

		// Service older requests first. Once the bus is busy, sound can
		// contend with a queued graphics read. DMA joins at its issue time.
		u64 const sound = m_line_sound_reads && (m_sound_head != m_sound_position) ? m_sound_clock[m_sound_head] : ~u64(0);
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
			m_sample_byte = m_sound_data[m_sound_head];
			m_bus_free = std::max(m_bus_free, sound) + m_sound_length[m_sound_head++];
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
				int const fetched = std::popcount(m_graphics_fetches.commands[index] ^ m_graphics_commands);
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
				offs_t const last = m_graphics_fetches.last[index];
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
					m_graphics_ready = m_bus_free + (m_graphics_fetches.commands[index] ? 0 : 5);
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
	if (++m_column == 17)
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
			&& transfer->clocks - m_cpu_phase_cb() - m_cpu_wait_clocks < source_clocks)
		m_dma->latch_source();
}

u8 xavix_bus_device::external_wait(u8 access_clocks, u32 idle)
{
	u8 const priority = m_external.gated_priority();
	m_external.advance();
	if (access_clocks < 3)
		return 0;

	// A multi-byte row can keep the bus occupied across intervening RAM accesses.
	// Estimate the queued time from the line load. The observed priority extremes
	// favour the CPU (3) or the display (1) when both request the bus.
	u32 const isolated = m_isolated_wait[access_clocks - 3];
	u32 wait = (!idle || m_row_bytes > 1) ? m_sustained_wait[access_clocks - 3] : isolated;
	if (m_row_bytes > 1)
	{
		// Estimate how much of the queue can drain between spaced CPU
		// reads. A new column can request another row every eight pixels.
		u32 const clocks = xavix_bus_timing::clocks_with_turnaround(access_clocks);
		u32 const elapsed = m_row_bytes * access_clocks + clocks + idle;
		if (idle && elapsed < COLUMN_CLOCKS)
			wait = std::min(wait, isolated + ((COLUMN_CLOCKS - elapsed) << 16));
		if (priority == CPU_PRIORITY)
			wait = std::min(wait, idle ? isolated : 2 * isolated);
		else if (priority == VIDEO_PRIORITY)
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
		u8 const phase = m_cpu_phase_cb();
		launch += phase;
		read += launch;

		// After N low-source bytes a poll at cycle 2N sees the last write.
		// In normal mode Done and IRQ appear one CPU cycle later. In
		// wait-state mode the same poll already sees both signals.
		m_low_dma_irq_clocks = BIT(m_internal.control, 1) ? 1 : xavix_device::CLOCK_DIVIDER + 1 - phase;
	}

	// A single tile byte fits in the turnaround between DMA reads.
	// A low source samples the bus without driving an address.
	if (m_row_bytes > (clocks ? 1 : 0) || m_line_sound_reads)
	{
		if (m_line_sound_reads)
			m_sound->synchronize();
		read += service_external_requests(current_clock(), access, start ? launch : 0);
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

int xavix_bus_device::cpu_wait_r() const
{
	// Bit 1 forces a wait even when idle. With bit 0 alone the current
	// priority slot determines which requester waits.
	return BIT(m_internal.control, 1) || (!BIT(m_internal.control, 0) && m_video->sprite_dma_active());
}

void xavix_bus_device::sprite_access()
{
	if (m_generation == xavix_generation::ORIGINAL)
		m_internal.advance();
}

u8 xavix_bus_device::cpu_access(u8 access_clocks, bool forced_wait)
{
	u8 const cpu_clocks = xavix_bus_timing::clocks_with_turnaround(access_clocks);
	bool const cpu_first = m_internal.gated_priority() == CPU_PRIORITY;
	u8 wait = 0;
	if (dma_pending())
		wait = arbitrate_dma(cpu_clocks, m_cpu_phase_cb(), cpu_first);

	if (cpu_clocks)
		wait = std::max(wait, external_wait(access_clocks, m_external_idle));
	else
	{
		if (forced_wait)
			wait = std::max<u8>(1, wait);

		// Spread the display waits over RAM accesses. A wait imposed
		// by sprite DMA or $7810 can cover the same clock.
		m_internal_phase += xavix_device::CLOCK_DIVIDER * m_tilemap_wait;
		if (m_internal_phase >= m_line_clocks)
		{
			m_internal_phase -= m_line_clocks;
			wait = std::max<u8>(1, wait);
		}

		// The slot sequence continues between transfers and across control
		// changes. Each CPU low-bus access and sprite source read advances it.
		m_internal.advance();
	}

	bool const was_requested = std::exchange(m_sprite_dma_requested, m_video->sprite_dma_active());
	// A CPU launch shares its first slot with the control write. Keep
	// granting during CPU accesses so an odd external access cannot add a byte.
	if (m_sprite_dma_requested && !m_video->sprite_dma_cpu_started() && !m_internal.control && !dma_pending())
		m_video->run_sprite_dma();
	else if (m_sprite_dma_requested)
	{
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
		u32 const clocks = std::max<u32>(divider, cpu_clocks) + wait + m_cpu_phase_cb();
		m_video->grant_sprite_dma(grants, clocks / divider * divider, shared);
	}

	if (cpu_clocks)
	{
		m_external_idle = 0;
		// Loads and stores both occupy the bus for the programmed length
		// plus turnaround. The CPU has already counted one internal cycle.
		wait += cpu_clocks - xavix_device::CLOCK_DIVIDER;
	}
	else
		m_external_idle = std::min(m_line_clocks, m_external_idle + xavix_device::CLOCK_DIVIDER + wait);
	return wait;
}

//-------------------------------------------------
//  Priority tables and control
//-------------------------------------------------

u8 xavix_bus_device::internal_arbiter_select_r(offs_t offset)
{
	return m_internal.select[offset];
}

void xavix_bus_device::internal_arbiter_select_w(offs_t offset, u8 data)
{
	m_internal.select[offset] = data & 0x03;
}

u8 xavix_bus_device::internal_arbiter_ctrl_r()
{
	return m_internal.control;
}

void xavix_bus_device::internal_arbiter_ctrl_w(u8 data)
{
	LOG("%s: internal_arbiter_ctrl_w %02x\n", machine().describe_context(), data);
	m_internal.control = data & ((m_generation == xavix_generation::ORIGINAL) ? 0x03 : 0x01);
}

u8 xavix_bus_device::external_arbiter_select_r(offs_t offset)
{
	return m_external.select[offset];
}

void xavix_bus_device::external_arbiter_select_w(offs_t offset, u8 data)
{
	m_external.select[offset] = data & 0x03;
}

u8 xavix_bus_device::external_arbiter_ctrl_r()
{
	return m_external.control;
}

void xavix_bus_device::external_arbiter_ctrl_w(u8 data)
{
	u8 const previous = std::exchange(m_external.control, data & 0x03);
	if (m_generation == xavix_generation::ORIGINAL)
		m_dma->external_release_w(BIT(data, 1));
	else if (m_generation == xavix_generation::SUPER_XAVIX && BIT(previous ^ data, 1))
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
