// license:BSD-3-Clause
// copyright-holders:David Haywood, MagikalUnicorn

#ifndef MAME_MACHINE_XAVIX_DMA_H
#define MAME_MACHINE_XAVIX_DMA_H

#pragma once

#include "xavix_generation.h"

#include <array>
#include <optional>
#include <utility>

class xavix_dma_device : public device_t
{
public:
	xavix_dma_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock, xavix_generation generation = xavix_generation::SUPER_XAVIX);

	template <typename... T> void set_bus_request_callback(T &&... args) { m_bus_request_cb.set(std::forward<T>(args)...); }
	template <typename... T> void set_read_clocks_callback(T &&... args) { m_read_clocks_cb.set(std::forward<T>(args)...); }
	auto counter_wait_callback() { return m_counter_wait_cb.bind(); }
	auto completion_clocks_callback() { return m_completion_clocks_cb.bind(); }
	auto source_read_callback() { return m_source_read_cb.bind(); }
	auto destination_write_callback() { return m_destination_write_cb.bind(); }
	auto irq_callback() { return m_irq_cb.bind(); }

	void map(address_map &map) ATTR_COLD;

	struct transfer
	{
		u32 source;
		int clocks;
		bool reading;

		// A pending read precedes the two-clock destination slot.
		int clocks_to_write() const { return clocks + (reading ? 2 : 0); }
	};

	bool active() const { return BIT(m_ctrl, 0); }
	std::optional<transfer> pending_transfer() const;
	bool counter_advances(read_or_write phase);
	void latch_source();
	void delay_transfer(u8 clocks);
	void external_release_w(int state);

	// SuperXaviX uses separate external read and internal write grants.
	bool read_requested() const;
	// Bit 2 distinguishes a full four-byte buffer from an empty one.
	bool write_requested() const { return buffered() && (m_buffer_read != (m_src[0] & 7)); }
	u32 source_address() const;
	u8 burst_length() const;
	void accept_read(u32 address, u8 lanes, u64 cycle);
	void accept_write();

protected:
	// device_t implementation
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

private:
	bool buffered() const { return m_generation == xavix_generation::SUPER_XAVIX; }
	bool source_read_this_clock() const;
	u8 ctrl_r();
	void ctrl_w(u8 data);
	u8 src_r(offs_t offset);
	void src_w(offs_t offset, u8 data);
	u8 dst_r(offs_t offset);
	void dst_w(offs_t offset, u8 data);
	u8 len_r(offs_t offset);
	void len_w(offs_t offset, u8 data);
	u8 mode_r();
	void mode_w(u8 data);
	void write_destination(u8 data);
	void schedule_transfer(bool start = false);
	void complete_transfer(bool acknowledge = false);
	bool irq_enabled() const;
	void update_irq();
	TIMER_CALLBACK_MEMBER(transfer_tick);
	TIMER_CALLBACK_MEMBER(completion_tick);
	TIMER_CALLBACK_MEMBER(clear_irq);

	xavix_generation const m_generation;
	device_delegate<void ()> m_bus_request_cb;
	device_delegate<u32 (offs_t, bool)> m_read_clocks_cb;
	devcb_read_line m_counter_wait_cb;
	devcb_read8 m_completion_clocks_cb;
	devcb_read8 m_source_read_cb;
	devcb_write8 m_destination_write_cb;
	devcb_write_line m_irq_cb;

	std::array<u8, 3> m_src;
	std::array<u8, 2> m_dst;
	std::array<u8, 2> m_len;
	u8 m_ctrl;
	u8 m_mode;
	std::array<u8, 4> m_buffer;
	u8 m_buffer_read;
	u64 m_source_read_clock;
	std::array<u8, 3> m_previous_src;
	std::array<u8, 2> m_previous_len;
	u8 m_pending_data;
	bool m_external_release;
	bool m_source_latched;
	bool m_in_destination_callback;
	bool m_destination_written;
	emu_timer *m_transfer_timer;
	emu_timer *m_completion_timer;
	emu_timer *m_irq_clear_timer;
};

DECLARE_DEVICE_TYPE(XAVIX_DMA, xavix_dma_device)

#endif // MAME_MACHINE_XAVIX_DMA_H
