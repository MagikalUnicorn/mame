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
#include "xavix_bus_timing.h"

#include <algorithm>
#include <array>
#include <iterator>

#include "superxavixdrc.ipp"

DEFINE_DEVICE_TYPE(SUPERXAVIX, superxavix_device, "superxavix", "SuperXaviX (SSD 2002)")

superxavix_device::superxavix_device(const machine_config &mconfig, const char *tag, device_t *owner, uint32_t clock) :
	xavix2000_device(mconfig, SUPERXAVIX, tag, owner, clock),
	m_drc_ram(*this, finder_base::DUMMY_TAG),
	m_slice_start_cb(*this),
	m_internal_update_cb(*this),
	m_slice_end_cb(*this),
	m_next_event(~u64(0)),
	m_clock_end(0),
	m_cycle_end(0),
	m_local_events(false),
	m_memory_control_cb(*this),
	m_internal_grant_cb(*this),
	m_internal_block_grant_cb(*this),
	m_external_grant_cb(*this),
	m_burst_clocks_cb(*this)
{
}

void superxavix_device::execute_run()
{
	u64 start = ~u64(0);
	bool const aligned = m_slice_start_cb(start, m_next_event);
	m_cycle_end = total_cycles() + m_icount;
	m_local_events = start != ~u64(0);
	m_clock_end = m_local_events ? start + m_icount : m_cycle_end;
	if (!m_drc || !aligned)
	{
		xavix2000_device::execute_run();
	}
	else
	{
		if (m_inst_substate)
			do_exec_partial();

		while (m_icount > 0)
		{
			if (m_inst_state < 0xff00)
			{
				m_PPC = m_NPC;
				m_inst_state = m_IR | m_inst_state_base;
				if (m_NPC < ram_mapping::SIZE && m_drc && m_next_event >= m_clock_end - m_icount + 4 && execute_block())
					continue;
			}
			do_exec_full();
		}
	}
	if (m_local_events)
	{
		m_local_events = false;

		// A callback can shorten the slice. Use the actual stopping point.
		u64 const now = m_clock_end - (m_cycle_end - total_cycles());
		m_slice_end_cb(now);
		m_next_event = ~u64(0);
	}
	m_cycle_end = 0;
}

void superxavix_device::execute_set_input(int inputnum, int state)
{
	if (inputnum == IRQ_LINE || inputnum == NMI_LINE)
	{
		// Preserve both preceding clocks even if a pulse ends on the poll clock.
		u64 const now = total_cycles();
		if (now != m_interrupt_change_cycle)
		{
			m_interrupt_history[0] = (now - m_interrupt_change_cycle == 1) ? m_interrupt_history[1] : interrupt_lines();
			m_interrupt_history[1] = interrupt_lines();
			m_interrupt_change_cycle = now;
		}
	}

	// SuperXaviX detects NMI edges between opcode polls.
	if (inputnum == NMI_LINE)
		m_nmi_state = state == ASSERT_LINE;
	else
		xavix2000_device::execute_set_input(inputnum, state);
}

void superxavix_device::set_status_with_irq_delay(u8 status)
{
	m_irq_mask_delay = ((m_P ^ status) & F_I) ? 2 : 0;
	m_P = status;
}

void superxavix_device::prefetch_end()
{
	// The CPU registers both inputs one clock before accepting the opcode.
	// At the end of the fetch, that sample is two clocks old.
	u64 const age = active_cycle() - m_interrupt_change_cycle;
	u8 const lines = (age < 2) ? m_interrupt_history[age] : interrupt_lines();
	m_irq_sampled = BIT(lines, 0);
	m_nmi_sampled = BIT(lines, 1) && !m_polled_nmi;
	m_polled_nmi = BIT(lines, 1);

	// CLI, SEI and PLP change the interrupt mask after the first step
	// of the following instruction. A single-step instruction polls the old mask.
	bool const masked = bool(m_P & F_I) != bool(m_irq_mask_delay);
	prefetch_end_noirq();
	if (!m_inhibit_interrupts && (m_nmi_sampled || (m_irq_sampled && !masked)))
	{
		m_irq_taken = true;
		m_IR = 0x00;
		m_PC = m_NPC;
	}
}

inline bool superxavix_device::sync_events()
{
	if (m_local_events && m_icount > 0 && m_next_event <= m_clock_end - m_icount)
	{
		m_next_event = m_internal_update_cb(m_clock_end - m_icount);
		if (m_icount <= 0)
		{
			defer_access();
			return false;
		}
	}
	return true;
}

void superxavix_device::device_start()
{
	m_slice_start_cb.resolve_safe(true);
	m_internal_update_cb.resolve();
	m_slice_end_cb.resolve();

	m_mintf = std::make_unique<mi_superxavix>(*this);
	xavix2000_device::device_start();
	m_memory_control_cb.resolve_safe(0);
	m_internal_grant_cb.resolve();
	m_internal_block_grant_cb.resolve();
	m_external_grant_cb.resolve();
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
	save_item(NAME(m_interrupt_change_cycle));
	save_item(NAME(m_interrupt_history));
	save_item(NAME(m_polled_nmi));
	save_item(NAME(m_irq_mask_delay));
	start_drc();
}

void superxavix_device::device_reset()
{
	xavix2000_device::device_reset();
	m_A = m_X = m_Y = 0;
	m_SP = 0x100;
	m_P &= ~F_B;
	m_interrupt_change_cycle = 0;
	m_interrupt_history[0] = m_interrupt_history[1] = 0;
	m_polled_nmi = false;
	m_irq_mask_delay = 0;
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
	u64 now = active_cycle();
	while (cycle > now && m_local_events && m_icount > 0 && m_next_event < m_clock_end)
	{
		u64 const start = m_clock_end - m_icount;
		u64 const distance = std::max(m_next_event, start) - start;
		if (distance > cycle - now)
			break;
		m_icount -= distance;
		now += distance;
		// This deadline is inside the slice and has now been reached.
		m_next_event = m_internal_update_cb(start + distance);
		if (m_icount <= 0)
		{
			defer_access();
			return true;
		}
	}
	return cycle > now && access_before_time(cycle, now);
}

void superxavix_device::observe_address(u32 address)
{
	// The data buffer follows the shared address, including instruction accesses.
	if ((address & ~1U) != m_data_tag)
		m_data_valid = 0;
}

bool superxavix_device::data_buffer_hit(u32 address) const
{
	return m_data_tag == (address & ~1U) && BIT(m_data_valid, address & 1);
}

void superxavix_device::ram_mapping::start(superxavix_device &cpu)
{
	// The SoC forwards instruction reads to the low bus. A program
	// tap invalidates that assumption for all instruction aliases.
	m_program = cpu.space(AS_PROGRAM).add_change_notifier([this] (read_or_write mode)
	{
		if (mode != read_or_write::WRITE)
			m_fetch_disabled = true;
	});
	m_lowbus = cpu.space(AS_LOW_BUS).add_change_notifier([this] (read_or_write mode)
	{
		// An opcode in progress may access RAM again before the next block.
		if (mode != read_or_write::WRITE)
			m_readable = 0;
		if (mode != read_or_write::READ)
			m_writable = 0;
		m_dirty = true;
	});
}

bool superxavix_device::ram_mapping::prepare_block(superxavix_device &cpu)
{
	if (m_fetch_disabled)
		return false;
	if (!m_dirty)
		return true;

	// A handler on any byte excludes its page for that direction.
	// The sound descriptor write tap still permits direct reads.
	address_space &lowbus = cpu.space(AS_LOW_BUS);
	u8 const *const ram = cpu.m_drc_ram.target();
	m_dirty = false;
	m_readable = m_writable = ~u64(0);
	for (u32 i = 0; i < SIZE; ++i)
	{
		if (lowbus.get_write_ptr(i) != ram + i)
			m_writable &= ~page(i);
		if (lowbus.get_read_ptr(i) != ram + i)
			m_readable &= ~page(i);
	}
	return true;
}

inline bool superxavix_device::ram_mapping::allows(u32 address, access_kind kind) const
{
	// Only bank zero overlays the bank registers on the shared RAM.
	u16 const offset = u16(address);
	if (offset >= SIZE || (address & ~1U) == 0xfe || (kind == access_kind::INSTRUCTION && m_fetch_disabled))
		return false;
	return kind == access_kind::WRITE ? writable(page(offset)) : readable(page(offset));
}

u8 superxavix_device::raw_instruction(u32 address)
{
	if (address == 0xfe)
		return m_codebank;
	if (address == 0xff)
		return m_databank;
	return m_mintf->m_cprogram.read_interruptible(address);
}

u8 superxavix_device::memory_control(u32 address)
{
	return m_memory_control_cb(xavix_bus_timing::fixed_region(address));
}

u32 superxavix_device::continue_burst(u32 next)
{
	xavix_bus_timing const timing(m_bus_control);
	u32 const clocks = timing.burst_clocks(m_bus_address, next);
	if (m_burst_clocks_cb.isnull())
		return clocks;

	// A data miss can take a single interposed transfer while an
	// instruction fill is in progress. Keep the two buffers independent.
	bool const request = m_access_kind == access_kind::DATA && !m_access_started && xavix_bus_timing::external_access(m_access_address)
			&& !data_buffer_hit(m_access_address);
	xavix_bus_timing const data_timing(request ? memory_control(m_access_address) : 0);
	u32 data_clocks = request ? data_timing.access_clocks() : 0;
	u32 const delay = m_burst_clocks_cb(clocks, timing.access_clocks(), data_clocks);
	if (data_clocks)
	{
		m_data_lanes = data_timing.lane_mask(m_access_address);
		m_access_cycle = m_bus_cycle + data_clocks + 1;
		m_access_started = true;
	}
	return delay;
}

inline bool superxavix_device::sync_external_bus()
{
	if (m_bus_kind == access_kind::NONE)
		return true;
	u64 const cycle = active_cycle();
	return m_bus_cycle > cycle || advance_external_bus(cycle);
}

bool superxavix_device::advance_external_bus(u64 cycle)
{
	if (m_bus_kind == access_kind::WRITE)
	{
		write_banked_data_raw(m_bus_address, m_bus_write_data);
		if (access_to_be_redone_noclear())
			return false;
		m_bus_kind = access_kind::NONE;
		return true;
	}

	do
	{
		xavix_bus_timing const timing(m_bus_control);
		u32 const lanes = timing.lane_mask(m_bus_address);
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

		u32 const count = timing.transfer_bytes(m_bus_address);
		if (m_bus_remaining <= count)
		{
			m_bus_kind = access_kind::NONE;
			m_bus_remaining = 0;
			return true;
		}

		u32 const next = m_bus_address + count;
		m_bus_cycle += continue_burst(next);
		m_bus_address = next;
		m_bus_remaining -= count;
		m_bus_available = m_bus_cycle + 1;
		m_bus_lanes = 0;
	} while (m_bus_cycle <= cycle);
	return true;
}

inline ATTR_FORCE_INLINE u32 superxavix_device::wait_for_grant(u32 clocks)
{
	for (;;)
	{
		// A negative result gives the earliest retry. A released
		// external bus must wait for the scheduler to return the pins.
		u64 const now = execution_clock();
		s32 const granted = clocks
				? m_external_grant_cb(m_access_kind == access_kind::WRITE, clocks, xavix_bus_timing(m_bus_control).access_clocks(), now)
				: s32(m_internal_grant_cb(now));
		if (granted > 0)
			return granted;
		// An outstanding external burst can progress while an internal request waits.
		if (!sync_external_bus())
			return 0;
		// wait_for_cycle services intervening peripheral events.
		u32 const delay = granted ? -granted : 1;
		if (wait_for_cycle(active_cycle() + delay))
			return 0;
	}
}

bool superxavix_device::start_external_access()
{
	bool const instruction = m_access_kind == access_kind::INSTRUCTION;
	u8 bytes = (instruction && m_instruction_burst) ? 4 - (m_access_address & 3) : 1;
	u64 grant = std::max(m_access_start + 1,
			m_bus_available + ((m_bus_last_kind == access_kind::INSTRUCTION && instruction) ? 1 : 0));
	if (!m_external_grant_cb.isnull() && grant > active_cycle() + 1 && wait_for_cycle(grant - 1))
		return false;

	m_bus_control = memory_control(m_access_address);
	xavix_bus_timing const timing(m_bus_control);
	if (!m_external_grant_cb.isnull())
	{
		// Request the bus one clock ahead of the first beat so an arriving
		// CPU request competes with DMA on the same edge. Returning the data
		// costs the CPU another clock but leaves the external bus free.
		u32 clocks = timing.access_clocks();
		u32 address = m_access_address;
		while (address + timing.transfer_bytes(address) < m_access_address + bytes)
		{
			u32 const next = address + timing.transfer_bytes(address);
			clocks += timing.burst_clocks(address, next);
			address = next;
		}
		u32 const granted = wait_for_grant(clocks);
		if (!granted)
			return false;
		if (granted < clocks)
			bytes = 1;
		grant = active_cycle() + 1;
	}

	m_bus_address = m_access_address;
	m_bus_kind = m_bus_last_kind = m_access_kind;
	m_bus_remaining = bytes;
	m_bus_lanes = 0;
	m_bus_write_data = m_access_data;
	m_bus_cycle = grant + timing.access_clocks() - 1;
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
	if (!sync_events())
		return 0;
	address &= 0xffffff;
	bool const internal = !xavix_bus_timing::external_access(address);
	if (m_access_kind == access_kind::NONE)
	{
		if (m_irq_mask_delay)
			--m_irq_mask_delay;
		m_access_kind = kind;
		m_access_address = address;
		m_access_data = data;
		m_access_started = false;
		if (!internal)
			m_access_start = active_cycle();
		observe_address(address);
	}
	assert(m_access_kind == kind && m_access_address == address);

	if (internal)
	{
		bool const new_request = !m_access_started;
		if (new_request)
		{
			if (!m_internal_grant_cb.isnull() && !wait_for_grant(0))
				return 0;
			m_access_cycle = active_cycle() + 1;
			m_access_started = true;
		}

		// A fresh grant returns data one clock later. Resumed accesses
		// and overlapping external transfers still need the full wait.
		if (new_request && m_bus_kind == access_kind::NONE && m_icount > 1 && m_cycle_end)
		{
			--m_icount;
			if (!sync_events())
				return 0;
		}
		else
		{
			if (!sync_external_bus())
				return 0;
			if (wait_for_cycle(m_access_cycle))
				return 0;
			if (!sync_external_bus())
				return 0;
		}

		// A tap may have changed the mapping while the CPU waited for the data clock.
		if (m_drc && m_ram_mapping.allows(address, kind))
		{
			m_access_kind = access_kind::NONE;
			if (kind != access_kind::WRITE)
				return m_drc_ram[u16(address)];
			m_drc_ram[u16(address)] = m_access_data;
			return 0;
		}

		u8 result = 0;
		if (kind == access_kind::INSTRUCTION)
			result = raw_instruction(address);
		else if (kind == access_kind::WRITE)
		{
			// Bank registers overlay reads, but stores also reach the underlying RAM.
			m_lowbus.write_interruptible(u16(address), m_access_data);
			if (access_to_be_redone_noclear())
				return 0;
			if (address == 0xfe)
				m_codebank = m_access_data;
			else if (address == 0xff)
				m_databank = m_access_data;
		}
		else
			result = read_banked_data_raw(address);
		if (!access_to_be_redone_noclear())
			m_access_kind = access_kind::NONE;
		return result;
	}

	for (;;)
	{
		if (!sync_external_bus())
			return 0;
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
		else if (data_buffer_hit(address))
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
		u64 const now = active_cycle();
		if (m_local_events && next > now && m_icount > 0 && next - now < u32(m_icount)
				&& m_next_event > m_clock_end - m_icount + (next - now))
			m_icount -= next - now;
		else if (next > now && wait_for_cycle(next))
			return 0;
	}
}

u8 superxavix_device::read_vector(bool nmi, bool low)
{
	if (!sync_events())
		return 0;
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
	if (!sync_events())
		return;
	observe_address(address);
	sync_external_bus();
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
