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
    XaviX2000 retains the approximate four clocks per phase.

    SuperXaviX fetches up to four bytes at a time. The internal bus
    drains the buffer independently, even after the last source read
    has signalled completion.

    TODO:
    - Measure XaviX2000 transfer timing.

***************************************************************************/

#include "emu.h"
#include "xavix_dma.h"

#include "xavix_clock.h"

#include "util/multibyte.h"

#include <algorithm>
#include <utility>

#define VERBOSE 0
#include "logmacro.h"

DEFINE_DEVICE_TYPE(XAVIX_DMA, xavix_dma_device, "xavix_dma", "XaviX DMA Controller")

xavix_dma_device::xavix_dma_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock, xavix_generation generation)
	: device_t(mconfig, XAVIX_DMA, tag, owner, clock)
	, m_generation(generation)
	, m_bus_request_cb(*this)
	, m_read_clocks_cb(*this)
	, m_counter_wait_cb(*this, 0)
	, m_completion_clocks_cb(*this, 2)
	, m_source_read_cb(*this, 0)
	, m_destination_write_cb(*this)
	, m_irq_cb(*this)
	, m_external_release(false)
	, m_transfer_timer(nullptr)
	, m_completion_timer(nullptr)
	, m_irq_clear_timer(nullptr)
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
	save_item(NAME(m_src));
	save_item(NAME(m_dst));
	save_item(NAME(m_len));
	save_item(NAME(m_ctrl));
	save_item(NAME(m_mode));
	if (!buffered())
	{
		m_transfer_timer = timer_alloc(FUNC(xavix_dma_device::transfer_tick), this);
		save_item(NAME(m_pending_data));
	}
	else
	{
		m_bus_request_cb.resolve();
		if (m_bus_request_cb.isnull())
			throw emu_fatalerror("%s: Missing SuperXaviX DMA bus request callback", tag());

		m_irq_clear_timer = timer_alloc(FUNC(xavix_dma_device::clear_irq), this);
		save_item(NAME(m_buffer));
		save_item(NAME(m_buffer_read));
		save_item(NAME(m_source_read_clock));
		save_item(NAME(m_previous_src));
		save_item(NAME(m_previous_len));
	}
	if (m_generation != xavix_generation::XAVIX_2000)
		m_completion_timer = timer_alloc(FUNC(xavix_dma_device::completion_tick), this);
	if (m_generation == xavix_generation::ORIGINAL)
	{
		m_read_clocks_cb.resolve();
		if (m_read_clocks_cb.isnull())
			throw emu_fatalerror("%s: Missing original XaviX DMA read timing callback", tag());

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
	m_buffer.fill(0);
	m_buffer_read = 0;
	m_source_read_clock = ~u64(0);
	m_previous_src.fill(0);
	m_previous_len.fill(0);
	m_pending_data = 0;
	m_source_latched = false;
	m_in_destination_callback = false;
	m_destination_written = false;
	if (m_transfer_timer)
		m_transfer_timer->enable(false);
	if (m_completion_timer)
		m_completion_timer->enable(false);
	if (m_irq_clear_timer)
		m_irq_clear_timer->enable(false);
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

	// On SuperXaviX the old enable still qualifies completion on the write
	// edge. Disabling without acknowledging clears the flag one edge later.
	if (buffered() && (data & 0xc0))
		m_irq_clear_timer->enable(false);
	if (buffered() && BIT(m_ctrl, 6) && !(data & 0xc0))
	{
		m_irq_clear_timer->adjust(clocks_to_attotime(2));
	}
	else if (BIT(data, 7) || !BIT(data, 6))
	{
		m_ctrl &= ~0x80;
		if (m_completion_timer && m_completion_timer->enabled())
		{
			// On SuperXaviX the completion timer must still clear Run.
			if (buffered())
				m_completion_timer->set_param(1);
			else
				m_completion_timer->enable(false);
		}
	}

	// Interrupt enable is a level control; Run and completion are status bits.
	m_ctrl = (m_ctrl & 0x81) | (data & 0x40);
	update_irq();

	if (!BIT(data, 0))
		return;

	if (get_u16le(m_len.data()))
	{
		m_ctrl |= 0x01;
		if (!buffered())
			schedule_transfer(!m_in_destination_callback);
		else
		{
			m_completion_timer->enable(false);
			if (!m_in_destination_callback)
				m_bus_request_cb();
		}
	}
	else if (!m_mode)
	{
		if (buffered())
			m_completion_timer->adjust(clocks_to_attotime(1), BIT(data, 7));
		else
			complete_transfer(BIT(data, 7));
	}
}

// A CPU register access and an external DMA read can share a clock.
// Reads see the old counters. Writes take priority over the update
// of the addressed counter, including the carry into its other bytes.
bool xavix_dma_device::source_read_this_clock() const
{
	return buffered() && machine().scheduler().currently_executing()
			&& m_source_read_clock == xavix_clock(*this).now();
}

// The CPU samples counters one clock later when it shares a slot with
// sprite DMA. The transfer itself remains on the timer.
bool xavix_dma_device::counter_advances(read_or_write phase)
{
	if (m_generation != xavix_generation::ORIGINAL || machine().side_effects_disabled()
			|| !machine().scheduler().currently_executing())
		return false;

	auto const pending = pending_transfer();
	if (!pending || pending->clocks != 1 || !m_counter_wait_cb(get_u16le(m_dst.data())))
		return false;

	// The last source read also writes the final byte.
	u16 const remaining = get_u16le(m_len.data());
	if (phase == read_or_write::READ)
		return pending->reading && remaining;
	return !pending->reading || remaining == 1;
}

u8 xavix_dma_device::src_r(offs_t offset)
{
	if (counter_advances(read_or_write::READ))
		return (source_address() + 1) >> (offset * 8);
	return source_read_this_clock() ? m_previous_src[offset] : m_src[offset];
}

void xavix_dma_device::src_w(offs_t offset, u8 data)
{
	LOG("%s: dma_src_w (%02x) %02x\n", machine().describe_context(), offset, data);
	if (source_read_this_clock())
		m_src = m_previous_src;
	m_src[offset] = data;
	if (!offset && buffered())
		m_buffer_read = data & 7;
}

u8 xavix_dma_device::dst_r(offs_t offset)
{
	if (counter_advances(read_or_write::WRITE))
		return ((get_u16le(m_dst.data()) + 1) & 0x7fff) >> (offset * 8);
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
	if (counter_advances(read_or_write::READ))
		return (get_u16le(m_len.data()) - 1) >> (offset * 8);
	return source_read_this_clock() ? m_previous_len[offset] : m_len[offset];
}

void xavix_dma_device::len_w(offs_t offset, u8 data)
{
	LOG("%s: dma_len_w (%02x) %02x\n", machine().describe_context(), offset, data);
	if (source_read_this_clock())
		m_len = m_previous_len;
	bool const empty = !get_u16le(m_len.data());
	m_len[offset] = data & (offset ? 0x7f : 0xff);
	if (!buffered())
		schedule_transfer();
	else if (empty && read_requested())
		m_bus_request_cb();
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

bool xavix_dma_device::read_requested() const
{
	return buffered() && active() && !write_requested() && get_u16le(m_len.data()) && !m_completion_timer->enabled();
}

u8 xavix_dma_device::burst_length() const
{
	return std::min<u16>(get_u16le(m_len.data()), 4 - (m_src[0] & 3));
}

void xavix_dma_device::accept_read(u32 address, u8 lanes, u64 cycle)
{
	assert(lanes == 1 || lanes == 2);
	u16 const length = get_u16le(m_len.data());
	if (!buffered() || !active() || !length || m_completion_timer->enabled())
		return;

	// An odd source uses only the upper lane of the first word.
	u32 const source = source_address();
	u8 const count = (lanes == 2 && !BIT(source, 0) && length >= 2) ? 2 : 1;
	// The live pointer selects a buffer word. The external address
	// selects the byte lane, even if software has rewritten the pointer.
	if (lanes == 2)
	{
		m_buffer[source & 2] = m_source_read_cb(address & ~1U);
		m_buffer[(source & 2) | 1] = m_source_read_cb(address | 1);
	}
	else
		m_buffer[(source & 2) | BIT(address, 0)] = m_source_read_cb(address);
	m_source_read_clock = cycle;
	m_previous_src = m_src;
	m_previous_len = m_len;
	put_u24le(m_src.data(), (source + count) & 0xffffff);
	put_u16le(m_len.data(), length - count);

	// Completion tests the enabled lanes before alignment. An odd word
	// with two bytes left therefore completes with one byte outstanding.
	if (length <= lanes)
		m_completion_timer->adjust(clocks_to_attotime(1));
}

void xavix_dma_device::accept_write()
{
	if (!write_requested() || m_in_destination_callback)
		return;

	u8 const data = m_buffer[m_buffer_read & 3];
	m_buffer_read = (m_buffer_read + 1) & 7;
	write_destination(data);
}

void xavix_dma_device::external_release_w(int state)
{
	// The current byte can finish. A pending request resumes when the bus returns.
	if (std::exchange(m_external_release, bool(state)) && !state && !m_in_destination_callback)
		schedule_transfer();
}

std::optional<xavix_dma_device::transfer> xavix_dma_device::pending_transfer() const
{
	if (!m_transfer_timer || !active() || !m_transfer_timer->enabled())
		return std::nullopt;

	// Round the time to the next source read or destination write to the nearest master clock.
	int const clocks = xavix_clock(*this).rounded_master_clocks(m_transfer_timer->remaining());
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
	if (m_transfer_timer)
		m_transfer_timer->adjust(m_transfer_timer->remaining() + clocks_to_attotime(clocks), m_transfer_timer->param());
}

void xavix_dma_device::schedule_transfer(bool start)
{
	if (!m_transfer_timer || m_external_release || m_transfer_timer->enabled() || !BIT(m_ctrl, 0) || !get_u16le(m_len.data()))
		return;

	// Schedule reads on the original master clock or the XaviX2000 CPU clock.
	if (m_generation == xavix_generation::ORIGINAL)
		m_transfer_timer->adjust(clocks_to_attotime(m_read_clocks_cb(source_address(), start)), 1);
	else
		m_transfer_timer->adjust(attotime::from_ticks(2, clock() / 2), 1);
}

void xavix_dma_device::complete_transfer(bool acknowledge)
{
	m_ctrl &= ~0x01;
	if (irq_enabled() && !acknowledge)
		m_ctrl |= 0x80;
	update_irq();
}

bool xavix_dma_device::irq_enabled() const
{
	return BIT(m_ctrl, 6) || (m_irq_clear_timer && m_irq_clear_timer->enabled());
}

void xavix_dma_device::update_irq()
{
	m_irq_cb(BIT(m_ctrl, 7) && irq_enabled());
}

TIMER_CALLBACK_MEMBER(xavix_dma_device::clear_irq)
{
	m_ctrl &= ~0x80;
	update_irq();
}

TIMER_CALLBACK_MEMBER(xavix_dma_device::completion_tick)
{
	if (buffered())
		complete_transfer(param != 0);
	else
	{
		m_ctrl |= 0x80;
		update_irq();
	}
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
		if (remaining || (m_generation == xavix_generation::XAVIX_2000))
		{
			m_transfer_timer->adjust(m_generation == xavix_generation::ORIGINAL ? clocks_to_attotime(2) : attotime::from_ticks(2, clock() / 2));
			if (!remaining)
				complete_transfer();
			return;
		}

		// On original XaviX the last byte is visible when Run clears.
		m_ctrl &= ~0x01;
		if (BIT(m_ctrl, 6))
			m_completion_timer->adjust(clocks_to_attotime(m_completion_clocks_cb(source)));
	}

	write_destination(m_pending_data);
	schedule_transfer();
}

void xavix_dma_device::write_destination(u8 data)
{
	u16 const destination = get_u16le(m_dst.data());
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
}
