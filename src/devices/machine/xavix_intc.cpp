// license:BSD-3-Clause
// copyright-holders:David Haywood, MagikalUnicorn
/***************************************************************************

    XaviX interrupt controller. Combines peripheral IRQ source levels into
    the CPU interrupt line and exposes the source summary and programmable
    IRQ/NMI vector registers used during interrupt entry. Pending sources
    are acknowledged by their owning peripherals.

    Bit 0 of $7ff9 selects the programmable vectors. On original XaviX,
    bit 1 shortens CPU reads but floats on readback.

    TODO:
    - Check readback of bits 1-7 of $7ff9 and the low two IRQ summary bits on XaviX2000.
      They float on original XaviX and read as zero on SuperXaviX.

***************************************************************************/

#include "emu.h"
#include "xavix_intc.h"

#define LOG_IRQ (1U << 1)
#define VERBOSE 0
#include "logmacro.h"

DEFINE_DEVICE_TYPE(XAVIX_INTC, xavix_intc_device, "xavix_intc", "XaviX Interrupt Controller")

xavix_intc_device::xavix_intc_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock, xavix_generation generation)
	: device_t(mconfig, XAVIX_INTC, tag, owner, clock)
	, m_source_update_cb(*this)
	, m_irq_cb(*this)
	, m_fast_read_cb(*this)
	, m_open_bus_cb(*this, 0)
	, m_generation(generation)
	, m_irq_timer(nullptr)
	, m_irq_source(0)
{
}

void xavix_intc_device::map(address_map &map)
{
	map(0x00, 0x00).rw(FUNC(xavix_intc_device::vector_control_r), FUNC(xavix_intc_device::vector_control_w));
	map(0x01, 0x01).rw(FUNC(xavix_intc_device::nmi_vector_lo_r), FUNC(xavix_intc_device::nmi_vector_lo_w)); // popira needs readback when paused with some serial EEPROM cartridges
	map(0x02, 0x02).rw(FUNC(xavix_intc_device::nmi_vector_hi_r), FUNC(xavix_intc_device::nmi_vector_hi_w));
	map(0x03, 0x03).rw(FUNC(xavix_intc_device::irq_source_r), FUNC(xavix_intc_device::irq_source_w));
	map(0x05, 0x05).rw(FUNC(xavix_intc_device::irq_vector_lo_r), FUNC(xavix_intc_device::irq_vector_lo_w)); // rad_opus needs readback
	map(0x06, 0x06).rw(FUNC(xavix_intc_device::irq_vector_hi_r), FUNC(xavix_intc_device::irq_vector_hi_w));
}

void xavix_intc_device::device_start()
{
	m_source_update_cb.resolve();
	if (m_generation == xavix_generation::ORIGINAL)
		m_irq_timer = timer_alloc(FUNC(xavix_intc_device::assert_irq), this);

	save_item(NAME(m_irq_source));
	save_item(NAME(m_vector_enable));
	save_item(NAME(m_nmi_vector_lo));
	save_item(NAME(m_nmi_vector_hi));
	save_item(NAME(m_irq_vector_lo));
	save_item(NAME(m_irq_vector_hi));
}

void xavix_intc_device::device_reset()
{
	// Source devices retain ownership of their input levels across reset.
	m_vector_enable = 0;
	m_nmi_vector_lo = 0;
	m_nmi_vector_hi = 0;
	m_irq_vector_lo = 0;
	m_irq_vector_hi = 0;
	m_irq_cb(m_irq_source && (!m_irq_timer || !m_irq_timer->enabled()));
}

void xavix_intc_device::set_source(u8 mask, int state, u64 elapsed_clocks)
{
	bool const was_active = m_irq_source != 0;
	if (state)
		m_irq_source |= mask;
	else
		m_irq_source &= ~mask;

	if (m_irq_timer)
	{
		// Original XaviX can sample an interrupt two master clocks after
		// the request. A timer rollover may have occurred before this update.
		constexpr u8 IRQ_DELAY = 2;
		bool const ready = elapsed_clocks >= IRQ_DELAY;
		if (was_active == (m_irq_source != 0) && !(ready && m_irq_timer->enabled()))
			return;

		if (m_irq_source && !ready)
		{
			m_irq_timer->adjust(clocks_to_attotime(IRQ_DELAY - elapsed_clocks));
			return;
		}
		if (m_irq_timer->enabled())
		{
			m_irq_timer->enable(false);
			// A request withdrawn before sampling never drove the CPU line.
			if (!m_irq_source)
				return;
		}
	}
	m_irq_cb(m_irq_source != 0);
}

TIMER_CALLBACK_MEMBER(xavix_intc_device::assert_irq)
{
	m_irq_cb(1);
}

u8 xavix_intc_device::irq_source_r()
{
	/* Regular IRQ handlers read this active-high source register before dispatching.
	   rad_mtrk has the broadest observed dispatch, while many handlers give DMA priority.

	   0x80 - Sound tempo-counter IRQ; channel enables and pending flags are in 0x75fe.
	   0x40 - Shared raster-comparator, arena-end and sprite DMA IRQ. Raster status/
	          acknowledge is 0x6ff8 bit 6; arena is 0x6fea bit 7; sprite DMA is 0x6fe0 bit 7.
	   0x20 - DMA completion IRQ.  Main-map DMA is enabled with 0x7980 bit 6 and
	          acknowledged with bit 7.
	   0x10 - General timer terminal-count IRQ, enabled by 0x7c00 bit 6 and acknowledged
	          by writing bit 7 of the timer control register.
	   0x08 - I/O-event IRQ; per-channel enables, status and acknowledgements are bits
	          0-3 of 0x7a80/0x7a81.  rad_mtrk uses channel 3 event cadence and 0x7a00
	          bit 7 to update its wheel accumulator.
	   0x04 - ADC conversion IRQ, enabled and acknowledged through 0x7b81.
	          rad_mtrk checks this source and acknowledges it by reading/writing 0x7b81.
	   0x02, 0x01 - Undriven on original XaviX. */

	// A peripheral can complete within the CPU cycle containing this read.
	if (!machine().side_effects_disabled() && !m_source_update_cb.isnull())
		m_source_update_cb();

	u8 const data = m_irq_source | (m_open_bus_cb() & 0x03);
	if (!machine().side_effects_disabled())
		LOGMASKED(LOG_IRQ, "%s: irq_source_r %02x\n", machine().describe_context(), data);
	return data;
}

void xavix_intc_device::irq_source_w(u8 data)
{
	// rad_mtrk writes zero during startup; no observed code relies on writes changing a pending source.
	LOGMASKED(LOG_IRQ, "%s: irq_source_w %02x\n", machine().describe_context(), data);
}

u8 xavix_intc_device::vector_control_r()
{
	return m_vector_enable | (m_open_bus_cb() & 0xfe);
}

void xavix_intc_device::vector_control_w(u8 data)
{
	LOG("%s: vector_control_w %02x\n", machine().describe_context(), data);
	m_vector_enable = data & 0x01;
	m_fast_read_cb(BIT(data, 1));
}

u8 xavix_intc_device::nmi_vector_lo_r()
{
	return m_nmi_vector_lo;
}

void xavix_intc_device::nmi_vector_lo_w(u8 data)
{
	LOG("%s: nmi_vector_lo_w %02x\n", machine().describe_context(), data);
	m_nmi_vector_lo = data;
}

u8 xavix_intc_device::nmi_vector_hi_r()
{
	return m_nmi_vector_hi;
}

void xavix_intc_device::nmi_vector_hi_w(u8 data)
{
	LOG("%s: nmi_vector_hi_w %02x\n", machine().describe_context(), data);
	m_nmi_vector_hi = data;
}

u8 xavix_intc_device::irq_vector_lo_r()
{
	if (!machine().side_effects_disabled())
		LOG("%s: irq_vector_lo_r\n", machine().describe_context());
	return m_irq_vector_lo;
}

void xavix_intc_device::irq_vector_lo_w(u8 data)
{
	LOG("%s: irq_vector_lo_w %02x\n", machine().describe_context(), data);
	m_irq_vector_lo = data;
}

u8 xavix_intc_device::irq_vector_hi_r()
{
	if (!machine().side_effects_disabled())
		LOG("%s: irq_vector_hi_r\n", machine().describe_context());
	return m_irq_vector_hi;
}

void xavix_intc_device::irq_vector_hi_w(u8 data)
{
	LOG("%s: irq_vector_hi_w %02x\n", machine().describe_context(), data);
	m_irq_vector_hi = data;
}

s16 xavix_intc_device::interrupt_vector_r(int source, int low_byte)
{
	if (!machine().side_effects_disabled())
		LOGMASKED(LOG_IRQ, "interrupt_vector_r %d %d\n", source, low_byte);
	if (m_vector_enable == 0)
		return -1;

	if (source == 0) // NMI
	{
		if (low_byte == 0)
			return m_nmi_vector_hi;
		else
			return m_nmi_vector_lo;
	}
	else
	{
		if (low_byte == 0)
			return m_irq_vector_hi;
		else
			return m_irq_vector_lo;
	}
}
