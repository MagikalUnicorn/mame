// license:BSD-3-Clause
// copyright-holders:David Haywood, MagikalUnicorn
/***************************************************************************

    SuperXaviX 6502-derived CPU core. It shares the XaviX2000 instruction set,
    with distinct instruction timing, buffered memory accesses and wait states.
    Graphics, sound and the extra video/I/O hardware are outside this device.

    Known Die Markings:
    SSD 2002 NEC 85054-611

***************************************************************************/

#include "emu.h"
#include "superxavix.h"

#include <algorithm>
#include <iterator>

DEFINE_DEVICE_TYPE(SUPERXAVIX, superxavix_device, "superxavix", "SuperXaviX (SSD 2002)")

superxavix_device::superxavix_device(const machine_config &mconfig, const char *tag, device_t *owner, uint32_t clock) :
	xavix2000_device(mconfig, SUPERXAVIX, tag, owner, clock),
	m_memory_control_cb(*this, 0),
	m_bus_grant_cb(*this),
	m_burst_clocks_cb(*this)
{
}

void superxavix_device::device_start()
{
	m_mintf = std::make_unique<mi_superxavix>(*this);
	xavix2000_device::device_start();
	m_bus_grant_cb.resolve();
	m_burst_clocks_cb.resolve();
	save_item(NAME(m_instruction_tag));
	save_item(NAME(m_instruction_cache));
	save_item(NAME(m_instruction_valid));
	save_item(NAME(m_instruction_burst));
	save_item(NAME(m_data_tag));
	save_item(NAME(m_data_cache));
	save_item(NAME(m_data_valid));
	save_item(NAME(m_bus_address));
	save_item(NAME(m_bus_cycle));
	save_item(NAME(m_bus_available));
	save_item(NAME(m_bus_kind));
	save_item(NAME(m_bus_last_kind));
	save_item(NAME(m_bus_remaining));
	save_item(NAME(m_bus_control));
	save_item(NAME(m_bus_write_data));
	save_item(NAME(m_bus_bytes));
	save_item(NAME(m_bus_lanes));
	save_item(NAME(m_data_lanes));
	save_item(NAME(m_access_address));
	save_item(NAME(m_access_start));
	save_item(NAME(m_access_cycle));
	save_item(NAME(m_access_kind));
	save_item(NAME(m_access_data));
	save_item(NAME(m_access_started));
	save_item(NAME(m_operand));
}

void superxavix_device::device_reset()
{
	xavix2000_device::device_reset();
	m_A = m_X = m_Y = 0;
	m_SP = 0x100;
	m_P &= ~F_B;
	m_instruction_tag = m_data_tag = 0;
	std::fill(std::begin(m_instruction_cache), std::end(m_instruction_cache), 0);
	std::fill(std::begin(m_data_cache), std::end(m_data_cache), 0);
	m_instruction_valid = m_data_valid = 0;
	m_instruction_burst = false;
	m_bus_kind = m_bus_last_kind = m_access_kind = access_kind::NONE;
	m_bus_address = m_access_address = 0;
	m_bus_cycle = m_bus_available = m_access_start = m_access_cycle = 0;
	m_bus_remaining = m_bus_control = m_bus_write_data = m_bus_lanes = m_data_lanes = 0;
	m_bus_bytes[0] = m_bus_bytes[1] = 0;
	m_access_data = m_operand = 0;
	m_access_started = false;
}

u32 superxavix_device::execute_max_cycles() const noexcept
{
	// Estimate without contention. External bus release can stall any access
	// to that bus indefinitely. Each of eight steps can wait for up to four
	// outstanding burst transfers and its own access at eight clocks each.
	// Allow four more clocks per step for arbitration, data return and execution.
	return 8 * (5 * 8 + 4);
}

bool superxavix_device::wait_for_cycle(u64 cycle)
{
	u64 const now = total_cycles();
	return cycle > now && access_before_time(cycle, now);
}

void superxavix_device::observe_address(u32 address)
{
	// The data buffer follows the shared address, including instruction accesses.
	if ((address & ~1U) != m_data_tag)
		m_data_valid = 0;
}

u8 superxavix_device::raw_instruction(u32 address)
{
	if (address == 0xfe)
		return m_codebank;
	if (address == 0xff)
		return m_databank;
	return m_mintf->m_cprogram.read_interruptible(address);
}

u32 superxavix_device::burst_cycles(u32 address, u32 next) const
{
	u32 const page = BIT(m_bus_control, 4, 2);
	u32 const mask = page ? util::make_bitmask<u32>(page + 1) : 0;
	return (mask && !((address ^ next) & ~mask)) ? page_cycles(m_bus_control) : access_cycles(m_bus_control);
}

u8 superxavix_device::memory_control(u32 address)
{
	u32 const region = BIT(address, 21, 2);
	return m_memory_control_cb(region < 2 ? 0 : region - 1);
}

u32 superxavix_device::continue_burst(u32 next)
{
	u32 const clocks = burst_cycles(m_bus_address, next);
	if (m_burst_clocks_cb.isnull())
		return clocks;

	// A data miss can take a single interposed transfer while an
	// instruction fill is in progress. Keep the two buffers independent.
	bool const request = m_access_kind == access_kind::DATA && !m_access_started && !internal_address(m_access_address)
			&& !(m_data_tag == (m_access_address & ~1U) && BIT(m_data_valid, m_access_address & 1));
	u8 const control = request ? memory_control(m_access_address) : 0;
	u32 data_clocks = request ? access_cycles(control) : 0;
	u32 const delay = m_burst_clocks_cb(clocks, access_cycles(m_bus_control), data_clocks);
	if (data_clocks)
	{
		m_data_lanes = BIT(control, 0) ? 3 : (1U << BIT(m_access_address, 0));
		m_access_cycle = m_bus_cycle + data_clocks + 1;
		m_access_started = true;
	}
	return delay;
}

bool superxavix_device::advance_external_bus(u64 cycle)
{
	while (m_bus_kind != access_kind::NONE && m_bus_cycle <= cycle)
	{
		if (m_bus_kind == access_kind::WRITE)
		{
			write_banked_data_raw(m_bus_address, m_bus_write_data);
			if (access_to_be_redone_noclear())
				return false;
			m_bus_kind = access_kind::NONE;
			continue;
		}

		u32 const lanes = BIT(m_bus_control, 0) ? 3 : (1U << BIT(m_bus_address, 0));
		for (u32 lane = 0; lane != 2; ++lane)
		{
			if (BIT(lanes, lane) && !BIT(m_bus_lanes, lane))
			{
				u32 const address = (m_bus_address & ~1U) | lane;
				u8 const data = m_bus_kind == access_kind::INSTRUCTION
					? raw_instruction(address)
					: read_banked_data_raw(address);
				if (access_to_be_redone_noclear())
					return false;
				m_bus_bytes[lane] = data;
				m_bus_lanes |= 1U << lane;
				if (m_icount <= 0 && (m_bus_lanes & lanes) != lanes)
				{
					defer_access();
					return false;
				}
			}
		}

		if (m_bus_kind == access_kind::INSTRUCTION)
		{
			for (u32 lane = 0; lane != 2; ++lane)
			{
				if (BIT(lanes, lane))
				{
					u32 const index = (m_bus_address & 2) | lane;
					m_instruction_cache[index] = m_bus_bytes[lane];
					m_instruction_valid |= 1U << index;
				}
			}
		}
		else
		{
			m_data_tag = m_bus_address & ~1U;
			for (u32 lane = 0; lane != 2; ++lane)
			{
				if (BIT(lanes, lane))
					m_data_cache[lane] = m_bus_bytes[lane];
			}
			m_data_valid |= lanes;
		}

		u32 const count = transfer_bytes(m_bus_address);
		if (m_bus_remaining <= count)
		{
			m_bus_kind = access_kind::NONE;
			m_bus_remaining = 0;
		}
		else
		{
			u32 const next = m_bus_address + count;
			m_bus_cycle += continue_burst(next);
			m_bus_address = next;
			m_bus_remaining -= count;
			m_bus_available = m_bus_cycle + 1;
			m_bus_lanes = 0;
		}
	}
	return true;
}

u32 superxavix_device::wait_for_grant(u32 clocks)
{
	for (;;)
	{
		// A negative result gives the earliest retry while another
		// client owns the bus. Earlier timer events still end the slice.
		s32 const granted = m_bus_grant_cb(m_access_kind == access_kind::INSTRUCTION,
				m_access_kind == access_kind::WRITE, clocks, access_cycles(m_bus_control));
		if (granted > 0)
			return granted;
		// An outstanding external burst can progress while an internal request waits.
		if (m_bus_kind != access_kind::NONE && !advance_external_bus(total_cycles()))
			return 0;
		if (wait_for_cycle(total_cycles() + (granted ? -granted : 1)))
			return 0;
	}
}

bool superxavix_device::start_external_access()
{
	bool const instruction = m_access_kind == access_kind::INSTRUCTION;
	u8 bytes = (instruction && m_instruction_burst) ? 4 - (m_access_address & 3) : 1;
	u64 grant = std::max(m_access_start + 1,
			m_bus_available + ((m_bus_last_kind == access_kind::INSTRUCTION && instruction) ? 1 : 0));
	if (!m_bus_grant_cb.isnull() && wait_for_cycle(grant - 1))
		return false;

	m_bus_control = memory_control(m_access_address);
	if (!m_bus_grant_cb.isnull())
	{
		// Request the bus one clock ahead of the first beat so an arriving
		// CPU request competes with DMA on the same edge. Returning the data
		// costs the CPU another clock but leaves the external bus free.
		u32 clocks = access_cycles(m_bus_control);
		u32 address = m_access_address;
		while (address + transfer_bytes(address) < m_access_address + bytes)
		{
			u32 const next = address + transfer_bytes(address);
			clocks += burst_cycles(address, next);
			address = next;
		}
		u32 const granted = wait_for_grant(clocks);
		if (!granted)
			return false;
		if (granted < clocks)
			bytes = 1;
		grant = total_cycles() + 1;
	}

	m_bus_address = m_access_address;
	m_bus_kind = m_bus_last_kind = m_access_kind;
	m_bus_remaining = bytes;
	m_bus_lanes = 0;
	m_bus_write_data = m_access_data;
	m_bus_cycle = grant + access_cycles(m_bus_control) - 1;
	m_bus_available = m_bus_cycle + 1;
	m_access_started = true;
	if (instruction)
	{
		// A miss replaces the whole buffer, even when its tag is unchanged.
		m_instruction_tag = m_access_address & ~3U;
		m_instruction_valid = 0;
		m_instruction_burst = BIT(m_memory_control_cb(3), 0);
	}
	else if (m_access_kind == access_kind::DATA)
	{
		// Data becomes available only after the external response is registered.
		++m_bus_cycle;
	}
	else
	{
		m_access_cycle = grant;
		m_bus_cycle = m_bus_available;
	}
	return true;
}

u8 superxavix_device::memory_access(u32 address, access_kind kind, u8 data)
{
	address &= 0xffffff;
	if (m_access_kind == access_kind::NONE)
	{
		m_access_kind = kind;
		m_access_address = address;
		m_access_start = total_cycles();
		m_access_data = data;
		m_access_started = false;
		observe_address(address);
	}
	assert(m_access_kind == kind && m_access_address == address);

	if (internal_address(address) && !m_access_started)
	{
		if (!m_bus_grant_cb.isnull() && !wait_for_grant(0))
			return 0;
		m_access_cycle = total_cycles() + 1;
		m_access_started = true;
	}

	for (;;)
	{
		if (m_bus_kind != access_kind::NONE && !advance_external_bus(total_cycles()))
			return 0;
		if (internal_address(address))
		{
			if (wait_for_cycle(m_access_cycle))
				return 0;
			if (m_bus_kind != access_kind::NONE && !advance_external_bus(total_cycles()))
				return 0;
			u8 result = 0;
			if (kind == access_kind::WRITE)
				write_banked_data_raw(address, m_access_data);
			else if (kind == access_kind::INSTRUCTION)
				result = raw_instruction(address);
			else
				result = read_banked_data_raw(address);
			if (!access_to_be_redone_noclear())
				m_access_kind = access_kind::NONE;
			return result;
		}

		if (m_data_lanes)
		{
			if (wait_for_cycle(m_access_cycle))
				return 0;
			m_data_tag = address & ~1U;
			while (m_data_lanes)
			{
				u8 const lane = BIT(m_data_lanes, 0) ? 0 : 1;
				u8 const byte = read_banked_data_raw(m_data_tag | lane);
				if (access_to_be_redone_noclear())
					return 0;
				m_data_cache[lane] = byte;
				m_data_valid |= 1U << lane;
				m_data_lanes &= ~(1U << lane);
				if (m_icount <= 0 && m_data_lanes)
				{
					defer_access();
					return 0;
				}
			}
		}

		if (kind == access_kind::INSTRUCTION)
		{
			if (m_instruction_tag == (address & ~3U) && BIT(m_instruction_valid, address & 3))
			{
				m_access_kind = access_kind::NONE;
				return m_instruction_cache[address & 3];
			}
		}
		// A valid data-buffer byte also completes same-word writes without an external transfer.
		else if (m_data_tag == (address & ~1U) && BIT(m_data_valid, address & 1))
		{
			m_access_kind = access_kind::NONE;
			return m_data_cache[address & 1];
		}

		if (kind == access_kind::WRITE && m_access_started)
		{
			if (wait_for_cycle(m_access_cycle))
				return 0;
			m_access_kind = access_kind::NONE;
			return 0;
		}
		if (!m_access_started && m_bus_kind == access_kind::NONE && !start_external_access())
			return 0;
		u64 const next = kind == access_kind::WRITE && m_access_started ? m_access_cycle : m_bus_cycle;
		if (wait_for_cycle(next))
			return 0;
	}
}

u8 superxavix_device::read_vector(bool nmi, bool low)
{
	// DMA can change the vector selection while the CPU is waiting.
	// Retry the outstanding byte on the bus it originally requested.
	if (m_access_kind != access_kind::NONE)
		return memory_access(m_access_address, access_kind::DATA);

	bool const internal = !m_interrupt_vector_callback.isnull() && m_interrupt_vector_callback(nmi ? 0 : 1, low ? 1 : 0) != -1;
	u32 const address = (internal ? 0x7ffa : 0xfffa) + (nmi ? 0 : 4) + (low ? 0 : 1);
	return memory_access(address, access_kind::DATA);
}

void superxavix_device::read_idle(u32 address)
{
	observe_address(address);
	if (m_bus_kind != access_kind::NONE)
		advance_external_bus(total_cycles());
}

u8 superxavix_device::mi_superxavix::read_sync(u16 address)
{
	if (m_cpu.machine().side_effects_disabled())
		return mi_xavix::read_sync(address);
	return m_cpu.memory_access(m_cpu.code_address(address), access_kind::INSTRUCTION);
}

u8 superxavix_device::mi_superxavix::read_arg(u16 address)
{
	if (m_cpu.machine().side_effects_disabled())
		return mi_xavix::read_arg(address);
	return m_cpu.memory_access(m_cpu.code_address(address), access_kind::INSTRUCTION);
}

u8 superxavix_device::mi_superxavix::read_banked(u32 address)
{
	if (m_cpu.machine().side_effects_disabled())
		return mi_xavix::read_banked(address);
	return m_cpu.memory_access(address, access_kind::DATA);
}

void superxavix_device::mi_superxavix::write_banked(u32 address, u8 data)
{
	if (m_cpu.machine().side_effects_disabled())
	{
		mi_xavix::write_banked(address, data);
		return;
	}
	m_cpu.memory_access(address, access_kind::WRITE, data);
}

#include "cpu/m6502/superxavix.hxx"
