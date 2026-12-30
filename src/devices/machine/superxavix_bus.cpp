// license:BSD-3-Clause
// copyright-holders:David Haywood, MagikalUnicorn
/***************************************************************************

    SuperXaviX arbitrates CPU accesses, sound, the plotter and buffered DMA
    on independent buses, reserving a share of each bus for the display
    once per scanline. This avoids the significant host CPU cost of
    scheduling each display fetch.

***************************************************************************/

#include "emu.h"
#include "xavix_bus.h"

#include "xavix_dma.h"
#include "xavix_plotter.h"
#include "xavix_sound.h"

#include "cpu/m6502/xavix_bus_timing.h"
#include "cpu/m6502/xavix_clock.h"

#include <algorithm>
#include <limits>
#include <utility>

DEFINE_DEVICE_TYPE(SUPERXAVIX_BUS, superxavix_bus_device, "superxavix_bus", "SuperXaviX Bus Arbitration Controller")

superxavix_bus_device::superxavix_bus_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock)
	: xavix_bus_device_base(mconfig, SUPERXAVIX_BUS, tag, owner, clock, 0x01)
	, m_video(*this, finder_base::DUMMY_TAG)
	, m_sound(*this, finder_base::DUMMY_TAG)
	, m_dma(*this, finder_base::DUMMY_TAG)
	, m_plotter(*this, finder_base::DUMMY_TAG)
	, m_memory_control_cb(*this)
	, m_update_cb(*this)
	, m_clock_cb(*this)
	, m_scanline_timer(nullptr)
	, m_grant_timer(nullptr)
	, m_update_order(0)
	, m_dispatching(false)
	, m_next_grant(0)
{
}

void superxavix_bus_device::set_clients(
		required_device<xavix_video_device> const &video,
		required_device<xavix_sound_device> const &sound,
		required_device<xavix_dma_device> const &dma,
		required_device<superxavix_plotter_device> const &plotter)
{
	m_video.set_tag(video);
	m_sound.set_tag(sound);
	m_dma.set_tag(dma);
	m_plotter.set_tag(plotter);
}

void superxavix_bus_device::device_start()
{
	xavix_bus_device_base::device_start();

	m_grant_timer = timer_alloc(FUNC(superxavix_bus_device::bus_tick), this);
	m_scanline_timer = timer_alloc(FUNC(superxavix_bus_device::bus_scanline), this);
	m_memory_control_cb.resolve_safe(0);
	m_update_cb.resolve_safe(0);
	m_clock_cb.resolve();

	save_item(NAME(m_internal_grant.slot));
	save_item(NAME(m_external_grant.slot));
	save_item(NAME(m_update_order));
	save_item(NAME(m_next_grant));
	save_item(NAME(m_request_clock));
	save_item(NAME(m_new_requests));
	save_item(NAME(m_internal_cpu));
	save_item(NAME(m_internal_grant.last));
	save_item(NAME(m_external_cpu));
	save_item(NAME(m_release_end));
	save_item(NAME(m_sprite_dma_ready));
	save_item(NAME(m_read_ready));
	save_item(NAME(m_write_ready));
	save_item(NAME(m_internal_pending));
	save_item(NAME(m_external_pending));
	save_item(NAME(m_internal_blocked));
	save_item(NAME(m_external_grant.last));
	save_item(NAME(m_sound_address));
	save_item(NAME(m_internal_grant.display_clocks));
	save_item(NAME(m_external_grant.display_clocks));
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

void superxavix_bus_device::device_reset()
{
	xavix_bus_device_base::device_reset();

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
	m_sprite_dma_ready = 0;
	m_read_ready = 0;
	m_write_ready = 0;
	m_internal_pending = 0;
	m_external_pending = 0;
	m_internal_blocked = 0;
	m_sound_address.fill(0);
	m_burst = {};
	m_steal = {};
	m_internal_grant = {};
	m_external_grant = {};
}

void superxavix_bus_device::external_arbiter_ctrl_w(u8 data)
{
	u8 const previous = m_external.control;
	xavix_bus_device_base::external_arbiter_ctrl_w(data);
	if (BIT(previous ^ data, 1))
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

u64 superxavix_bus_device::current_clock() const
{
	return m_clock_cb(*this);
}

//-------------------------------------------------
//  SuperXaviX bus grants
//-------------------------------------------------

u16 superxavix_bus_device::pending_requests(u16 pending, u64 cycle) const
{
	// Sound requests latch on a clock edge. A grant on that
	// same edge can only see earlier requests, regardless of timer order.
	return cycle == m_request_clock ? (pending & ~m_new_requests) : pending;
}

inline ATTR_FORCE_INLINE u16 superxavix_bus_device::internal_requests(u64 cycle) const
{
	if (!m_internal_pending && !m_plotter->access_requested() && !m_video->sprite_dma_active() && !m_dma->write_requested())
		return 0;
	u16 const blocked = cycle == m_internal_grant.last + 1 ? m_internal_blocked : 0;
	u16 const plotter = (m_plotter->access_requested() && m_plotter->request_address() < 0x8000) ? PLOTTER : 0;
	u16 const requests = ((pending_requests(m_internal_pending, cycle) | plotter) & ~blocked)
			| ((m_video->sprite_dma_active() && cycle >= m_sprite_dma_ready) ? SPRITE : 0)
			| ((m_dma->write_requested() && cycle >= m_write_ready) ? DMA : 0);
	if (m_internal_grant.display_wait(cycle)
			&& select_request(requests | DISPLAY, m_internal_grant.priority(m_internal, cycle), false) == DISPLAY)
		return 0;
	return requests;
}

u16 superxavix_bus_device::external_requests(u64 cycle) const
{
	u16 const dma = (m_dma->active() && cycle >= m_read_ready && m_dma->read_requested()) ? DMA : 0;
	u16 const plotter = (m_plotter->access_requested() && m_plotter->request_address() >= 0x8000) ? PLOTTER : 0;
	u16 const requests = (pending_requests(m_external_pending, cycle) | dma | plotter) & ~m_burst.client;
	if (m_external_grant.display_wait(cycle)
			&& select_request(requests | DISPLAY, m_external_grant.priority(m_external, cycle), true) == DISPLAY)
		return 0;
	return requests;
}

bool superxavix_bus_device::cpu_internal_block_grant(u32 accesses, u32 clocks)
{
	if (m_internal_pending)
		return false;
	if (!m_update_order && (m_grant_timer->enabled() || m_video->sprite_dma_active() || m_dma->active()
			|| m_dma->write_requested() || m_plotter->access_requested()))
		return false;

	if (m_update_order || m_internal_grant.display_clocks)
	{
		// Use bus time for both execution backends, including on multi-CPU
		// boards. Fall back to individual grants across a display window.
		u64 const now = current_clock();
		if (m_internal_grant.display_clocks)
		{
			u32 const phase = now & (COLUMN_CLOCKS - 1);
			if (phase < m_internal_grant.display_clocks || phase + clocks > COLUMN_CLOCKS)
				return false;
		}
		m_internal_cpu = m_internal_grant.last = now + clocks - 1;
		m_internal_blocked = 0;
	}
	m_internal.advance(m_internal_grant.slot, accesses);
	return true;
}

bool superxavix_bus_device::cpu_internal_grant(u64 now)
{
	// The internal data phase follows the request by one clock.
	if (m_internal_grant.display_clocks || grant_pending())
	{
		u64 const cycle = (now == std::numeric_limits<u64>::max() ? current_clock() : now) + 1;
		if (m_internal_grant.priority(m_internal, cycle) != CPU_PRIORITY
				&& (m_internal_grant.display_wait(cycle) || internal_requests(cycle)))
			return false;
		m_internal_cpu = cycle;
		m_internal_grant.last = cycle;
		m_internal_blocked = 0;
	}
	m_internal.advance(m_internal_grant.slot);
	return true;
}

s32 superxavix_bus_device::cpu_external_grant(bool write, u32 clocks, u32 first, u64 now)
{
	u64 const cycle = (now == std::numeric_limits<u64>::max() ? current_clock() : now) + 1;
	u8 const priority = m_external_grant.priority(m_external, cycle);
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
		if (u32 const wait = m_external_grant.display_wait(cycle))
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
	m_external_grant.last = write ? cycle : m_external_cpu - 1;
	m_external.advance(m_external_grant.slot);
	return clocks;
}

u32 superxavix_bus_device::cpu_burst_clocks(u32 sequential, u32 first, u32 &data_clocks)
{
	u32 clocks = sequential;
	u32 const requested = std::exchange(data_clocks, 0);
	if (m_external_pending)
	{
		u64 const now = current_clock();
		if (requested && pending_requests(m_external_pending, now)
				&& m_external.previous_priority(m_external_grant.slot) == CPU_PRIORITY)
		{
			data_clocks = requested;
			m_external.advance(m_external_grant.slot);
		}
		u32 const stolen = data_clocks ? data_clocks : steal_cycle(now);
		if (stolen)
		{
			clocks = stolen + first;
			m_external_cpu = m_external_cpu - sequential + clocks;
			m_external_grant.last = m_external_cpu - 1;
			if (BIT(m_external.control, 1))
				m_release_end = m_external_cpu + 9;
			schedule_bus();
		}
	}
	m_external.advance(m_external_grant.slot);
	return clocks;
}

void superxavix_bus_device::schedule_bus()
{
	// Requests issued from inside a grant are considered together at
	// the end of the clock, once both buses have advanced.
	if (!m_dispatching)
		arm_bus(current_clock());
}

void superxavix_bus_device::arm_bus(u64 now)
{
	bool const internal_dma = m_video->sprite_dma_active() || m_dma->write_requested();
	bool const plotter = m_plotter->access_requested();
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
		u16 const blocked = (m_internal_grant.last == now) ? m_internal_blocked : 0;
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

void superxavix_bus_device::dma_request()
{
	if (m_burst.client != DMA)
		m_read_ready = current_clock() + 2;
	schedule_bus();
}

void superxavix_bus_device::sprite_dma_request()
{
	m_sprite_dma_ready = current_clock() + 2;
	schedule_bus();
}

void superxavix_bus_device::sound_request(bool envelope, u32 address)
{
	u16 const client = envelope ? ENVELOPE : WAVE;
	assert(!((m_internal_pending | m_external_pending) & client));
	if (xavix_bus_timing::external_access(address))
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

void superxavix_bus_device::complete_sound_access(u16 client)
{
	assert(client == WAVE || client == ENVELOPE);
	m_external_pending &= ~client;
	m_internal_pending &= ~client;
	m_sound->accept_access(client == ENVELOPE);
}

void superxavix_bus_device::begin_transfer(external_transfer &transfer, u16 client, u64 cycle)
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
			m_external_grant.last = cycle;
			m_external.advance(m_external_grant.slot);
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

u8 superxavix_bus_device::steal_cycle(u64 cycle)
{
	// A pending sound read opens one transfer between successive reads
	// of a burst. The current priority slot still selects the winner.
	// A plotter write needs its own write grant.
	if (!m_external_pending || m_steal.client)
		return 0;
	u16 const requests = external_requests(cycle) & ~(m_plotter->write_requested() ? PLOTTER : 0);
	if (!(requests & (WAVE | ENVELOPE)))
		return 0;
	u16 const client = select_request(requests, m_external.previous_priority(m_external_grant.slot), true);
	begin_transfer(m_steal, client, cycle + 1);
	return xavix_bus_timing(m_steal.control).access_clocks();
}

void superxavix_bus_device::complete_transfer(external_transfer &transfer, u64 cycle)
{
	bool const write = transfer.client == PLOTTER && m_plotter->write_requested();
	xavix_bus_timing const timing(transfer.control);
	u8 const lanes = timing.lanes();
	u8 const count = write ? 1 : timing.transfer_bytes(transfer.address);
	if (!write)
	{
		m_external_grant.last = std::max(m_external_grant.last, cycle);
		m_external.advance(m_external_grant.slot);
	}
	if (transfer.client == PLOTTER)
		m_plotter->accept_access(std::min(transfer.remaining, count));
	else if (transfer.client == DMA)
	{
		if (!m_dma->write_requested())
			m_write_ready = cycle + 2;
		m_dma->accept_read(transfer.address, lanes, cycle);
	}
	else
		complete_sound_access(transfer.client);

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

void superxavix_bus_device::service_external(u64 cycle)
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
		u16 const client = select_request(requests, m_external_grant.priority(m_external, cycle), true);
		begin_transfer(m_burst, client, cycle);
	}
	if (cycle >= m_burst.ready)
		complete_transfer(m_burst, cycle);
}

TIMER_CALLBACK_MEMBER(superxavix_bus_device::bus_tick)
{
	internal_update(m_next_grant);
}

void superxavix_bus_device::internal_update(u64 cycle)
{
	m_update_order = 0;
	m_dispatching = true;
	if (cycle != m_internal_cpu)
	{
		u16 const requests = internal_requests(cycle);
		if (requests)
		{
			u16 const client = select_request(requests, m_internal_grant.priority(m_internal, cycle), false);
			m_internal_grant.last = cycle;
			m_internal_blocked = client;
			m_internal.advance(m_internal_grant.slot);
			switch (client)
			{
			case SPRITE:
				m_video->accept_sprite_dma_read();
				m_sprite_dma_ready = cycle + 2;
				break;
			case PLOTTER:
				m_plotter->accept_access(1);
				break;
			case DMA:
				m_dma->accept_write();
				m_write_ready = cycle + 2;
				if (m_burst.client != DMA && !m_dma->write_requested())
					m_read_ready = cycle + 3;
				break;
			default:
				complete_sound_access(client);
				break;
			}
		}
	}
	service_external(cycle);
	m_dispatching = false;
	arm_bus(cycle);
}

TIMER_CALLBACK_MEMBER(superxavix_bus_device::bus_scanline)
{
	// Spread tile, sprite and bitmap traffic over the line in eight-pixel
	// columns. Leave one grant opportunity even on an oversubscribed bus.
	screen_device &screen = m_video->screen();
	u32 const clocks = xavix_clock(*this).rounded_master_clocks(screen.scan_period());
	auto const share = [clocks] (u32 demand)
	{
		return std::min(COLUMN_CLOCKS - 1, (demand * COLUMN_CLOCKS + clocks / 2) / clocks);
	};

	auto const reads = m_video->display_reads();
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
	m_internal_grant.display_clocks = share(reads.internal);
	m_external_grant.display_clocks = share(external);
	// Sample just after the raster origin so row zero sees the new field.
	m_scanline_timer->adjust(screen.time_until_pos((screen.vpos() + 1) % screen.height(), 1));
}
