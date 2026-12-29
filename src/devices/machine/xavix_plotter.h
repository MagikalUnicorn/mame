// license:BSD-3-Clause
// copyright-holders:David Haywood, MagikalUnicorn

#ifndef MAME_MACHINE_XAVIX_PLOTTER_H
#define MAME_MACHINE_XAVIX_PLOTTER_H

#pragma once

#include <array>
#include <utility>

class superxavix_plotter_device : public device_t
{
public:
	superxavix_plotter_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock = 0);

	// The board decodes the full 27-bit byte address for external accesses.
	auto memory_read_callback() { return m_memory_read_cb.bind(); }
	auto memory_write_callback() { return m_memory_write_cb.bind(); }
	template <typename... T> void set_flush_callback(T &&... args) { m_flush_cb.set(std::forward<T>(args)...); }

	auto internal_read_callback() { return m_internal_read_cb.bind(); }
	auto internal_write_callback() { return m_internal_write_cb.bind(); }
	template <typename... T> void set_bus_request_callback(T &&... args) { m_bus_request_cb.set(std::forward<T>(args)...); }

	void map(address_map &map) ATTR_COLD;

	bool access_requested() const { return m_request_address != NO_REQUEST; }
	u32 request_address() const { return m_request_address; }
	bool write_requested() const { return access_requested() && m_write; }
	u8 request_bytes() const { return access_requested() ? 2 - BIT(m_request_address, 0) : 0; }
	void begin_access();
	void accept_access(u8 bytes);

protected:
	// device_t implementation
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

private:
	static constexpr u32 BIT_ADDRESS_MASK = 0x3fffffff;
	static constexpr u32 TAG_MASK = (BIT_ADDRESS_MASK >> 3) & ~3U;
	static constexpr u32 NO_REQUEST = TAG_MASK + 4;

	u8 ctrl_r();
	void ctrl_w(u8 data);
	void flush_w(u8 data);
	template <bool Increment> u8 data_r();
	template <bool Increment> void data_w(u8 data);
	u8 address_r(offs_t offset);
	void address_w(offs_t offset, u8 data);
	u8 pixel_shift() const;
	u8 selected_words() const;
	void update_request();

	devcb_read8 m_memory_read_cb;
	devcb_write8 m_memory_write_cb;
	device_delegate<void ()> m_flush_cb;
	devcb_read8 m_internal_read_cb;
	devcb_write8 m_internal_write_cb;
	device_delegate<void ()> m_bus_request_cb;

	u32 m_bit_address;
	u8 m_mode;
	std::array<u32, 2> m_word_tag;
	u32 m_cache;
	u8 m_dirty;
	bool m_flush;

	u32 m_request_address;
	u16 m_write_data;
	bool m_write;
	bool m_active;
};

DECLARE_DEVICE_TYPE(SUPERXAVIX_PLOTTER, superxavix_plotter_device)

#endif // MAME_MACHINE_XAVIX_PLOTTER_H
