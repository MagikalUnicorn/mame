// license:BSD-3-Clause
// copyright-holders:David Haywood, MagikalUnicorn
/***************************************************************************

    XaviX general-purpose DMA controller. Transfers bytes between configured
    source and destination buses, updates the address and length registers,
    and reports completion through status and an optional interrupt. A pending
    destination write is retained separately from the source-read phase.

    Original XaviX ROM transfers take the programmed read time plus two
    master clocks per byte without contention. Low-bus transfers take two
    internal CPU cycles (six or eight clocks). The read/write split and
    shared slots are inferred from transfer progress and polling in RAM
    and ROM, with and without sprite, display and sound activity.
    Later generations retain the approximate four clocks per phase.

    TODO:
    - Measure transfer timing on later generations.

***************************************************************************/

#include "emu.h"
#include "xavix_dma.h"

#include "util/multibyte.h"

#include <algorithm>
#include <utility>

#define VERBOSE 0
#include "logmacro.h"

DEFINE_DEVICE_TYPE(XAVIX_DMA, xavix_dma_device, "xavix_dma", "XaviX DMA Controller")

xavix_dma_device::xavix_dma_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock)
	: device_t(mconfig, XAVIX_DMA, tag, owner, clock)
	, m_cpu_phase_cb(*this, 0)
	, m_cpu_wait_state_cb(*this, 0)
	, m_external_read_clocks_cb(*this, 0)
	, m_external_wait_cb(*this, 0)
	, m_source_read_cb(*this, 0)
	, m_destination_write_cb(*this)
	, m_irq_cb(*this)
	, m_external_release(false)
	, m_completion_timer(nullptr)
{
}

void xavix_dma_device::map(address_map &map)
{
	map(0x0, 0x0).rw(FUNC(xavix_dma_device::ctrl_r), FUNC(xavix_dma_device::ctrl_w));
	map(0x1, 0x3).rw(FUNC(xavix_dma_device::src_r), FUNC(xavix_dma_device::src_w));
	map(0x4, 0x5).rw(FUNC(xavix_dma_device::dst_r), FUNC(xavix_dma_device::dst_w));
	map(0x6, 0x7).rw(FUNC(xavix_dma_device::len_r), FUNC(xavix_dma_device::len_w));
	map(0x8, 0x8).rw(FUNC(xavix_dma_device::mode_r), FUNC(xavix_dma_device::mode_w));
}

void xavix_dma_device::device_start()
{
	m_transfer_timer = timer_alloc(FUNC(xavix_dma_device::transfer_tick), this);

	save_item(NAME(m_src));
	save_item(NAME(m_dst));
	save_item(NAME(m_len));
	save_item(NAME(m_ctrl));
	save_item(NAME(m_mode));
	save_item(NAME(m_pending_data));
	if (!m_external_read_clocks_cb.isunset())
	{
		m_completion_timer = timer_alloc(FUNC(xavix_dma_device::completion_tick), this);
		save_item(NAME(m_wait_clocks));
		save_item(NAME(m_first_byte));
		save_item(NAME(m_external_release));
	}
}

void xavix_dma_device::device_reset()
{
	std::ranges::fill(m_src, 0);
	std::ranges::fill(m_dst, 0);
	std::ranges::fill(m_len, 0);
	m_ctrl = 0;
	m_mode = 0;
	m_pending_data = 0;
	m_wait_clocks = 0;
	m_first_byte = false;
	m_in_destination_callback = false;
	m_destination_written = false;
	m_transfer_timer->enable(false);
	if (m_completion_timer)
		m_completion_timer->enable(false);
	update_irq();
}

u8 xavix_dma_device::ctrl_r()
{
	if (!machine().side_effects_disabled())
		LOG("%s: dma_ctrl_r %02x\n", machine().describe_context(), m_ctrl);
	return m_ctrl;
}

void xavix_dma_device::ctrl_w(u8 data)
{
	LOG("%s: dma_ctrl_w %02x\n", machine().describe_context(), data);

	if (BIT(data, 7) || !BIT(data, 6))
	{
		m_ctrl &= ~0x80;
		if (m_completion_timer)
			m_completion_timer->enable(false);
	}

	// Interrupt enable is a level control; Run and completion are status bits.
	m_ctrl = (m_ctrl & 0x81) | (data & 0x40);
	update_irq();

	if (!BIT(data, 0))
		return;

	if (get_u16le(m_len.data()))
	{
		m_ctrl |= 0x01;
		schedule_transfer(!m_in_destination_callback);
	}
	else if (!m_mode)
		complete_transfer(BIT(data, 7));
}

u8 xavix_dma_device::src_r(offs_t offset)
{
	return m_src[offset];
}

void xavix_dma_device::src_w(offs_t offset, u8 data)
{
	LOG("%s: dma_src_w (%02x) %02x\n", machine().describe_context(), offset, data);
	m_src[offset] = data;
}

u8 xavix_dma_device::dst_r(offs_t offset)
{
	return m_dst[offset];
}

void xavix_dma_device::dst_w(offs_t offset, u8 data)
{
	LOG("%s: dma_dst_w (%02x) %02x\n", machine().describe_context(), offset, data);
	m_dst[offset] = data & (offset ? 0x7f : 0xff);
	if (m_in_destination_callback)
		m_destination_written = true;
}

u8 xavix_dma_device::len_r(offs_t offset)
{
	return m_len[offset];
}

void xavix_dma_device::len_w(offs_t offset, u8 data)
{
	LOG("%s: dma_len_w (%02x) %02x\n", machine().describe_context(), offset, data);
	m_len[offset] = data & (offset ? 0x7f : 0xff);
	schedule_transfer();
}

u8 xavix_dma_device::mode_r()
{
	return m_mode;
}

void xavix_dma_device::mode_w(u8 data)
{
	m_mode = data & 1;
}

u32 xavix_dma_device::source_address() const
{
	return get_u24le(m_src.data());
}

void xavix_dma_device::external_release_w(int state)
{
	// The current byte can finish. A pending request resumes when the bus returns.
	if (std::exchange(m_external_release, bool(state)) && !state && !m_in_destination_callback)
		schedule_transfer();
}

void xavix_dma_device::delay_transfer(u8 clocks)
{
	m_transfer_timer->adjust(m_transfer_timer->remaining() + clocks_to_attotime(clocks), m_transfer_timer->param());
}

u8 xavix_dma_device::cpu_access(u8 read_clocks, bool sprite, bool cpu_first)
{
	if (!BIT(m_ctrl, 0) || !m_transfer_timer->enabled())
		return std::exchange(m_wait_clocks, 0);

	// Estimate the grant relative to the next destination write. A source
	// read still has the two-clock write ahead of it. Round to the nearest
	// master clock and include the current clock at the boundary.
	int const source_clocks = m_external_read_clocks_cb(source_address());
	bool const slow = m_cpu_wait_state_cb();
	int const remaining = (attotime_to_clocks(m_transfer_timer->remaining() * 2) + 1) / 2;
	int const to_write = remaining + (m_transfer_timer->param() ? 2 : 0);
	if (!read_clocks && cpu_first && (!slow || sprite))
	{
		// CPU-first grants leave no internal slot for general DMA when the
		// CPU and sprite engine both make consecutive two-clock requests.
		// Reserve ahead by the two clocks of the internal write phase.
		if (slow && (remaining - m_cpu_phase_cb() <= 4 + 2))
			delay_transfer(4);
		else if (!slow && m_first_byte)
		{
			delay_transfer(3);
			m_first_byte = false;
		}
		return std::exchange(m_wait_clocks, 0);
	}
	if (!read_clocks && sprite)
	{
		// With both engines active each DMA write reserves an extra slot.
		// In wait-state mode it also displaces the next sprite access.
		int const grant = to_write - m_cpu_phase_cb();
		u8 wait = std::exchange(m_wait_clocks, 0);
		if (!source_clocks || (grant > 0 && grant <= 4))
		{
			wait += slow ? 4 : 2;
			if (slow && source_clocks)
				delay_transfer(1);
		}
		return wait + 1;
	}

	// Low sources and reads that fit in two wait-state CPU cycles can
	// interleave with internal accesses. Longer CPU reads extend the byte.
	if (!source_clocks || (slow && source_clocks + 1 <= MIN_WAIT_READ_CLOCKS))
	{
		int const cycle = slow ? 4 : 3;
		if (read_clocks > cycle)
			delay_transfer(read_clocks - cycle);
		return std::exchange(m_wait_clocks, 0);
	}
	if (!read_clocks && slow)
	{
		// Model the CPU using the last two clocks of each four-clock
		// internal access. A two-clock DMA write already granted or
		// starting at the same time holds the CPU. A later one waits.
		int const start = remaining - m_cpu_phase_cb() - m_wait_clocks - 2;
		u8 wait = std::exchange(m_wait_clocks, 0);
		if (start == 3)
			delay_transfer(1);
		else if (start == 1 || start == 2)
			wait += start;
		return wait ? wait + 1 : 0;
	}

	int const period = source_clocks + 2;
	int const slot = (to_write + period - m_cpu_phase_cb() - m_wait_clocks) % period + 1;

	if (!read_clocks)
	{
		// Internal accesses coinciding with a byte boundary lose a clock.
		// Charge whole CPU cycles during the burst and carry the remainder
		// to the next external access or the end of the transfer.
		if (!m_first_byte && slot == period)
			++m_wait_clocks;
		if (m_wait_clocks < 3)
			return 0;
		return std::exchange(m_wait_clocks, 0);
	}

	// With two external requests the read phases share turnaround time.
	// In steady traffic one pair takes the sum of the programmed lengths.
	int const overlap = slot - 4;
	u8 const wait = std::exchange(m_wait_clocks, 0) + std::max(0, overlap);
	int const delay = std::max(0, read_clocks - 6 + std::max(0, -overlap));
	if (delay)
		delay_transfer(delay);
	return wait;
}

void xavix_dma_device::schedule_transfer(bool start)
{
	if (m_external_release || m_transfer_timer->enabled() || !BIT(m_ctrl, 0) || !get_u16le(m_len.data()))
		return;

	// A read carries the following write delay in half-rate ticks.
	// Keep fixed phases on half-rate edges for coincident CPU accesses.
	if (!m_external_read_clocks_cb.isunset())
	{
		// With $7810 bit 1 set, allow one turnaround clock between
		// reads and at least two four-clock CPU cycles per byte.
		u32 const address = source_address();
		u8 const clocks = m_external_read_clocks_cb(address);
		bool const slow = m_cpu_wait_state_cb();
		u8 launch = 2;
		u8 read = clocks ? clocks : LOW_READ_CLOCKS;
		if (slow)
		{
			launch = clocks ? 3 : 1;
			read = std::max<u8>(MIN_WAIT_READ_CLOCKS, clocks + 1);
		}
		u8 const setup = start ? launch + m_cpu_phase_cb() : 0;
		m_first_byte = start;
		m_transfer_timer->adjust(clocks_to_attotime(setup + read + m_external_wait_cb(address)), 1);
	}
	else
		m_transfer_timer->adjust(attotime::from_ticks(2, clock() / 2), 2);
}

void xavix_dma_device::complete_transfer(bool acknowledge)
{
	m_ctrl &= ~0x01;
	if (BIT(m_ctrl, 6) && !acknowledge)
		m_ctrl |= 0x80;
	update_irq();
}

void xavix_dma_device::update_irq()
{
	m_irq_cb((m_ctrl & 0xc0) == 0xc0);
}

TIMER_CALLBACK_MEMBER(xavix_dma_device::completion_tick)
{
	m_ctrl |= 0x80;
	update_irq();
}

TIMER_CALLBACK_MEMBER(xavix_dma_device::transfer_tick)
{
	if (param)
	{
		if (!BIT(m_ctrl, 0) || !get_u16le(m_len.data()))
			return;

		u32 const source = source_address();
		u16 const remaining = get_u16le(m_len.data()) - 1;
		m_pending_data = m_source_read_cb(source);
		put_u24le(m_src.data(), (source + 1) & 0xffffff);
		put_u16le(m_len.data(), remaining);
		if (remaining || !m_completion_timer)
		{
			m_transfer_timer->adjust(attotime::from_ticks(param, clock() / 2));
			if (!remaining)
				complete_transfer();
			return;
		}

		// On original XaviX the last byte is visible when Run clears.
		m_ctrl &= ~0x01;
		if (BIT(m_ctrl, 6))
		{
			// After N low-source bytes, a poll at cycle 2N sees completion
			// in wait-state mode. Otherwise it sees Run clear before IRQ.
			u8 delay = 2;
			if (!m_external_read_clocks_cb(source))
				delay = m_cpu_wait_state_cb() ? 1 : 3;
			m_completion_timer->adjust(clocks_to_attotime(delay));
		}
	}

	u16 const destination = get_u16le(m_dst.data());
	u8 const data = m_pending_data;
	// The destination may be a DMA register. Complete this phase before
	// the callback, giving destination-register writes priority over the
	// counter increment, including writes that leave its value unchanged.
	assert(!m_in_destination_callback);
	m_in_destination_callback = true;
	m_destination_write_cb(destination, data);
	m_in_destination_callback = false;
	if (!m_destination_written)
		put_u16le(m_dst.data(), (destination + 1) & 0x7fff);
	m_destination_written = false;
	schedule_transfer();
}
