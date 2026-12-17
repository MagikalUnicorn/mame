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
	, m_read_clocks_cb(*this)
	, m_completion_clocks_cb(*this, 2)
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
	m_read_clocks_cb.resolve();
	m_transfer_timer = timer_alloc(FUNC(xavix_dma_device::transfer_tick), this);

	save_item(NAME(m_src));
	save_item(NAME(m_dst));
	save_item(NAME(m_len));
	save_item(NAME(m_ctrl));
	save_item(NAME(m_mode));
	save_item(NAME(m_pending_data));
	if (!m_read_clocks_cb.isnull())
	{
		m_completion_timer = timer_alloc(FUNC(xavix_dma_device::completion_tick), this);
		save_item(NAME(m_external_release));
		save_item(NAME(m_source_latched));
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
	m_source_latched = false;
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

std::optional<xavix_dma_device::transfer> xavix_dma_device::pending_transfer() const
{
	if (!active() || !m_transfer_timer->enabled())
		return std::nullopt;

	// Round the time to the next source read or destination write to the nearest master clock.
	int const clocks = (attotime_to_clocks(m_transfer_timer->remaining() * 2) + 1) / 2;
	return transfer{ source_address(), clocks, bool(m_transfer_timer->param()) };
}

void xavix_dma_device::latch_source()
{
	// The data lines can change before the counters advance. Sample the
	// granted read only once, even if a CPU access extends the transfer.
	if (!m_source_latched && get_u16le(m_len.data()))
	{
		m_pending_data = m_source_read_cb(source_address());
		m_source_latched = true;
	}
}

void xavix_dma_device::delay_transfer(u8 clocks)
{
	m_transfer_timer->adjust(m_transfer_timer->remaining() + clocks_to_attotime(clocks), m_transfer_timer->param());
}

void xavix_dma_device::schedule_transfer(bool start)
{
	if (m_external_release || m_transfer_timer->enabled() || !BIT(m_ctrl, 0) || !get_u16le(m_len.data()))
		return;

	// A read carries the following write delay in half-rate ticks.
	// Keep fixed phases on half-rate edges for coincident CPU accesses.
	if (!m_read_clocks_cb.isnull())
		m_transfer_timer->adjust(clocks_to_attotime(m_read_clocks_cb(source_address(), start)), 1);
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
		bool const latched = std::exchange(m_source_latched, false);
		if (!BIT(m_ctrl, 0) || !get_u16le(m_len.data()))
			return;

		u32 const source = source_address();
		u16 const remaining = get_u16le(m_len.data()) - 1;
		if (!latched)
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
			m_completion_timer->adjust(clocks_to_attotime(m_completion_clocks_cb(source)));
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
