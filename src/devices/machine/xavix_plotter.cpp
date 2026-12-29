// license:BSD-3-Clause
// copyright-holders:David Haywood, MagikalUnicorn
/***************************************************************************

    SuperXaviX bitmap plotter. Reads and writes packed pixels of one to eight
    bits through a programmable bit address, with incrementing and
    non-incrementing data ports.

    The cursor selects one or both of two cached 16-bit words. The plotter
    requests missing words independently of CPU port accesses. A dirty word
    is written back on replacement or an explicit flush.

***************************************************************************/

#include "emu.h"
#include "xavix_plotter.h"

#include <bit>

DEFINE_DEVICE_TYPE(SUPERXAVIX_PLOTTER, superxavix_plotter_device, "superxavix_plotter", "SuperXaviX Bitmap Plotter")

superxavix_plotter_device::superxavix_plotter_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock) :
	device_t(mconfig, SUPERXAVIX_PLOTTER, tag, owner, clock),
	m_memory_read_cb(*this, 0),
	m_memory_write_cb(*this),
	m_flush_cb(*this),
	m_internal_read_cb(*this, 0),
	m_internal_write_cb(*this),
	m_bus_request_cb(*this)
{
}

void superxavix_plotter_device::map(address_map &map)
{
	map(0x00, 0x00).rw(FUNC(superxavix_plotter_device::ctrl_r), FUNC(superxavix_plotter_device::ctrl_w));
	map(0x01, 0x01).lr8(NAME([] () -> u8 { return 0; })).w(FUNC(superxavix_plotter_device::flush_w));
	map(0x02, 0x02).rw(FUNC(superxavix_plotter_device::data_r<true>), FUNC(superxavix_plotter_device::data_w<true>));
	map(0x03, 0x03).rw(FUNC(superxavix_plotter_device::data_r<false>), FUNC(superxavix_plotter_device::data_w<false>));
	map(0x04, 0x07).rw(FUNC(superxavix_plotter_device::address_r), FUNC(superxavix_plotter_device::address_w));
}

void superxavix_plotter_device::device_start()
{
	m_flush_cb.resolve_safe();
	m_bus_request_cb.resolve_safe();

	save_item(NAME(m_bit_address));
	save_item(NAME(m_mode));
	save_item(NAME(m_word_tag));
	save_item(NAME(m_cache));
	save_item(NAME(m_dirty));
	save_item(NAME(m_flush));
	save_item(NAME(m_request_address));
	save_item(NAME(m_write_data));
	save_item(NAME(m_write));
	save_item(NAME(m_active));
}

void superxavix_plotter_device::device_reset()
{
	m_bit_address = 0;
	m_mode = 0;
	m_word_tag = { TAG_MASK, TAG_MASK | 2 };
	m_cache = 0;
	m_dirty = 0;
	m_flush = false;
	m_request_address = NO_REQUEST;
	m_write_data = 0;
	m_write = false;
	m_active = false;
	update_request();
}

u8 superxavix_plotter_device::ctrl_r()
{
	return m_mode;
}

void superxavix_plotter_device::ctrl_w(u8 data)
{
	m_mode = data & 0x07;
	flush_w(data);
}

void superxavix_plotter_device::flush_w(u8 data)
{
	m_flush = true;
	update_request();
}

template <bool Increment>
u8 superxavix_plotter_device::data_r()
{
	// The CPU port returns the current cache contents even during a fill.
	u8 const result = std::rotr(m_cache, pixel_shift()) & util::make_bitmask<u32>(m_mode + 1);
	if (Increment && !machine().side_effects_disabled())
	{
		m_bit_address = (m_bit_address + m_mode + 1) & BIT_ADDRESS_MASK;
		update_request();
	}
	return result;
}

template <bool Increment>
void superxavix_plotter_device::data_w(u8 data)
{
	u32 const mask = util::make_bitmask<u32>(m_mode + 1);
	u8 const shift = pixel_shift();
	m_cache = (m_cache & ~std::rotl(mask, shift)) | std::rotl(data & mask, shift);
	m_dirty |= selected_words();

	if constexpr (Increment)
		m_bit_address = (m_bit_address + m_mode + 1) & BIT_ADDRESS_MASK;
	update_request();
}

u8 superxavix_plotter_device::address_r(offs_t offset)
{
	return m_bit_address >> (offset * 8);
}

void superxavix_plotter_device::address_w(offs_t offset, u8 data)
{
	u32 const shift = offset * 8;
	m_bit_address = ((m_bit_address & ~(u32(0xff) << shift)) | (u32(data) << shift)) & BIT_ADDRESS_MASK;
	update_request();
}

u8 superxavix_plotter_device::pixel_shift() const
{
	// Even widths align the selected bits, but the cursor retains its low bits.
	u32 const width = m_mode + 1;
	return (m_bit_address & 31) & ~((width & -width) - 1);
}

u8 superxavix_plotter_device::selected_words() const
{
	// The word enables use the unaligned first and last bit positions.
	return (1U << BIT(m_bit_address, 4)) | (1U << BIT(m_bit_address + m_mode, 4));
}

void superxavix_plotter_device::update_request()
{
	if (m_active)
		return;

	if (m_flush && !m_dirty)
	{
		m_flush = false;
		m_flush_cb();
	}

	// When a pixel crosses bit 31, word zero comes from the next group.
	u32 const address = m_bit_address >> 3;
	u32 const target[2] = { (address + 2) & TAG_MASK, (address & TAG_MASK) | 2 };
	u8 const hits = ((m_word_tag[0] == target[0]) ? 1 : 0) | ((m_word_tag[1] == target[1]) ? 2 : 0);
	u8 const missing = selected_words() & ~hits;
	u8 const write = m_flush ? m_dirty : (missing & m_dirty);
	if (!write && !missing)
	{
		m_request_address = NO_REQUEST;
		return;
	}

	// Write-back takes priority over a fill, and word zero wins ties.
	u8 const index = BIT(write ? write : missing, 0) ? 0 : 1;
	u32 const next = write ? m_word_tag[index] : target[index];
	if (m_request_address != next || m_write != bool(write))
	{
		m_request_address = next;
		m_write = bool(write);
		m_bus_request_cb();
	}
}

void superxavix_plotter_device::begin_access()
{
	assert(access_requested());
	if (m_active)
		return;

	m_active = true;
	if (m_write && m_request_address >= 0x8000)
	{
		// The external arbiter takes the whole word on the write grant.
		u8 const index = BIT(m_request_address, 1);
		m_write_data = m_cache >> (index * 16);
		m_dirty &= ~(1U << index);
	}
}

void superxavix_plotter_device::accept_access(u8 bytes)
{
	assert(bytes && bytes <= request_bytes());
	begin_access();
	bool const internal = m_request_address < 0x8000;
	for (u8 i = 0; i < bytes; ++i)
	{
		u32 const address = m_request_address + i;
		u8 const shift = (address & 3) * 8;
		if (m_write)
		{
			if (internal)
				m_internal_write_cb(address, m_cache >> shift);
			else
				m_memory_write_cb(address, m_write_data >> (BIT(address, 0) * 8));
		}
		else
		{
			u8 const data = internal ? m_internal_read_cb(address) : m_memory_read_cb(address);
			m_cache = (m_cache & ~(0xffU << shift)) | (u32(data) << shift);
		}
	}

	if (bytes < request_bytes())
	{
		++m_request_address;
		return;
	}

	u8 const index = BIT(m_request_address, 1);
	if (!m_write)
		m_word_tag[index] = m_request_address & ~1U;
	else if (internal)
		m_dirty &= ~(1U << index);
	m_request_address = NO_REQUEST;
	m_active = false;
	update_request();
}
