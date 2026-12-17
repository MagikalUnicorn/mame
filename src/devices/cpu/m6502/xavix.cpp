// license:BSD-3-Clause
// copyright-holders:David Haywood, MagikalUnicorn
/***************************************************************************

    Original XaviX 6502-derived CPU core, with custom opcodes for far calls
    and interrupts and independent code/data bank latches. Graphics and
    sound are integrated into the SoC but modelled outside this CPU device.

    Banks 0x00-0x7f use low bus below 0x8000 and external bus above it. Bank
    bit 7 selects external bus throughout the 64 KiB window and is removed
    from the 23-bit address. Zero-page instructions, pointer cycles and stack
    cycles always use low bus; addresses 0xfe and 0xff expose the code and
    data bank latches.

    Known Die Markings:
    SSD 97 PA7270-107 (only seen on Ping Pong)
    SSD 98 PA7351-107
    SSD 98 PL7351-181

    TODO:
    - Verify bank-stack wraparound on hardware IRQ and NMI entry.

***************************************************************************/

#include "emu.h"
#include "xavix.h"
#include "xavixd.h"

#include <algorithm>

DEFINE_DEVICE_TYPE(XAVIX, xavix_device, "xavix", "XaviX (SSD 97 / SSD 98)")

xavix_device::xavix_device(const machine_config &mconfig, const char *tag, device_t *owner, uint32_t clock) :
	xavix_device(mconfig, XAVIX, tag, owner, clock, CLOCK_DIVIDER, false, true)
{
}

xavix_device::xavix_device(const machine_config &mconfig, device_type type, const char *tag, device_t *owner, uint32_t clock, u8 clock_divider, bool full_bank_register_decode, bool use_separate_codebank_stack) :
	m6502_device(mconfig, type, tag, owner, clock),
	m_data_address_mask(0x7fffff),
	m_full_bank_register_decode(full_bank_register_decode),
	m_lowbus_config("lowbus", ENDIANNESS_LITTLE, 8, 15),
	m_extbus_config("extbus", ENDIANNESS_LITTLE, 8, 24),
	m_interrupt_vector_callback(*this),
	m_use_separate_codebank_stack(use_separate_codebank_stack),
	m_clock_divider(clock_divider),
	m_external_read_clocks_cb(*this, 0),
	m_external_data_cb(*this),
	m_bus_access_cb(*this),
	m_lowbus_wait_cb(*this, 0)
{
	m_program_config.m_addr_width = 24;
	m_program_config.m_logaddr_width = 24;
	m_sprogram_config.m_addr_width = 24;
	m_sprogram_config.m_logaddr_width = 24;
	// XaviX specific spaces
	m_lowbus_config.m_addr_width = 15;
	m_lowbus_config.m_logaddr_width = 15;
	m_extbus_config.m_addr_width = 24;
	m_extbus_config.m_logaddr_width = 24;
}



xavix_device::mi_xavix::mi_xavix(xavix_device *_base)
{
	m_base = _base;
}

device_memory_interface::space_config_vector xavix_device::memory_space_config() const
{
	if(has_configured_map(AS_OPCODES))
		return space_config_vector {
			std::make_pair(AS_PROGRAM, &m_program_config),
			std::make_pair(AS_OPCODES, &m_sprogram_config),
			std::make_pair(AS_LOW_BUS, &m_lowbus_config),
			std::make_pair(AS_EXTERNAL_BUS, &m_extbus_config)
		};
	else
		return space_config_vector {
			std::make_pair(AS_PROGRAM, &m_program_config),
			std::make_pair(AS_LOW_BUS, &m_lowbus_config),
			std::make_pair(AS_EXTERNAL_BUS, &m_extbus_config)
		};
}

void xavix_device::device_start()
{
	if (!m_mintf)
		m_mintf = std::make_unique<mi_xavix>(this);

	// bind delegates
	m_interrupt_vector_callback.resolve();
	m_external_data_cb.resolve();
	m_bus_access_cb.resolve();

	init();

	space(AS_LOW_BUS).specific(m_lowbus);
	space(AS_EXTERNAL_BUS).specific(m_extbus);

	state_add(XAVIX_DATABANK, "DATBNK", m_databank).formatstr("%2s");
	state_add(XAVIX_CODEBANK, "CODBNK", m_codebank).formatstr("%2s");

	save_item(NAME(m_databank));
	save_item(NAME(m_codebank));
	if (m_use_separate_codebank_stack)
	{
		save_item(NAME(m_codebank_stack));
		save_item(NAME(m_codebank_stack_pointer));
	}
	if (!m_external_read_clocks_cb.isunset() || !m_lowbus_wait_cb.isunset())
		save_item(NAME(m_external_clock_remainder));
}

void xavix_device::device_reset()
{
	m_external_clock_remainder = 0;
	if (m_use_separate_codebank_stack)
	{
		m_codebank_stack_pointer = CODEBANK_STACK_MASK;
		std::ranges::fill(m_codebank_stack, 0x00);
	}

	set_codebank(0);
	set_databank(0);
	m6502_device::device_reset();
}



std::unique_ptr<util::disasm_interface> xavix_device::create_disassembler()
{
	return std::make_unique<xavix_disassembler>();
}


offs_t xavix_device::pc_to_external(u16 pc)
{
	return code_address(pc);
}

u32 xavix_device::execute_max_cycles() const noexcept
{
	// The longest original XaviX read takes ten clocks before contention.
	// Allow for the fraction carried from the previous access. XaviX2000 uses 8/2.
	u32 const cycles = (10 * MAX_READ_STRETCH + CLOCK_DIVIDER - 1) / CLOCK_DIVIDER;
	return m6502_device::execute_max_cycles() * (m_bus_access_cb.isnull() ? 4 : cycles);
}

void xavix_device::write_codebank_stack(uint32_t addr, uint8_t data)
{
	if (m_use_separate_codebank_stack)
	{
		m_codebank_stack[m_codebank_stack_pointer] = data;
	}
	else
	{
		write_stack(addr, data);
	}
}

void xavix_device::dec_codebank_stack_pointer()
{
	if (m_use_separate_codebank_stack)
	{
		m_codebank_stack_pointer = (m_codebank_stack_pointer - 1) & CODEBANK_STACK_MASK;
	}
	else
	{
		dec_SP();
	}
}

void xavix_device::inc_codebank_stack_pointer()
{
	if (m_use_separate_codebank_stack)
	{
		m_codebank_stack_pointer = (m_codebank_stack_pointer + 1) & CODEBANK_STACK_MASK;
	}
	else
	{
		inc_SP();
	}
}

uint8_t xavix_device::read_codebank_stack(uint32_t addr)
{
	if (m_use_separate_codebank_stack)
	{
		return m_codebank_stack[m_codebank_stack_pointer];
	}
	else
	{
		return read_stack(addr);
	}
}



uint8_t xavix_device::read_banked_data(uint32_t addr)
{
	return downcast<mi_xavix &>(*m_mintf).read_banked(addr);
}

uint8_t xavix_device::read_banked_data_raw(uint32_t addr)
{
	return read_banked_data_raw(BIT(addr, 16, 8), addr & 0xffff);
}

inline uint8_t xavix_device::read_banked_data_raw(uint8_t databank, uint16_t adr)
{
	if (databank < 0x80)
	{
		if (adr < 0x8000)
		{
			if (adr == 0xfe && (!m_full_bank_register_decode || databank == 0))
			{
				return m_codebank;
			}
			else if (adr == 0xff && (!m_full_bank_register_decode || databank == 0))
			{
				return m_databank;
			}

			return m_lowbus.read_interruptible(adr);
		}
		else
		{
			return m_extbus.read_interruptible(((databank << 16) | adr) & m_data_address_mask);
		}
	}
	else
	{
		return m_extbus.read_interruptible(((databank << 16) | adr) & m_data_address_mask);
	}
}

// data reads
inline uint8_t xavix_device::mi_xavix::read(uint16_t adr)
{
	uint8_t databank = m_base->databank();
	return read_banked((uint32_t(databank) << 16) | adr);
}

uint8_t xavix_device::mi_xavix::read_banked(uint32_t adr)
{
	return m_base->finish_read(adr, m_base->read_banked_data_raw(adr));
}

u8 xavix_device::read_interrupt_vector(u16 address)
{
	if (!m_interrupt_vector_callback.isnull())
	{
		// A2 is high for IRQ and low for NMI. The low byte is at the even address.
		s16 const data = m_interrupt_vector_callback(BIT(address, 2), !BIT(address, 0));
		if (data >= 0)
			return finish_read(address & 0x7fff, data);
	}
	return read_arg(address);
}

u8 xavix_device::finish_read(u32 address, u8 data)
{
	if (machine().side_effects_disabled() || access_to_be_redone_noclear())
		return data;

	u8 const clocks = m_external_read_clocks_cb(address);
	if (clocks && !m_external_data_cb.isnull())
		data = m_external_data_cb(clocks, data);

	u8 wait = m_bus_access_cb.isnull() ? 0 : m_bus_access_cb(address, clocks, data);
	if (clocks > m_clock_divider)
		wait += clocks - m_clock_divider;
	else if (!clocks && !wait && m_lowbus_wait_cb())
		wait = 1;
	if (wait)
		add_wait_clocks(wait);
	return data;
}

void xavix_device::add_wait_clocks(u8 clocks)
{
	// The opcode core counts one cycle per access. External reads and low-bus
	// waits share the fractional part of the next CPU cycle.
	u32 const wait = clocks + m_external_clock_remainder;
	access_after_delay(wait / m_clock_divider);
	m_external_clock_remainder = wait % m_clock_divider;
}

// opcode reads
uint8_t xavix_device::mi_xavix::read_sync(uint16_t adr)
{
	if (m_base->m_full_bank_register_decode && m_base->codebank() == 0 && (adr == 0xfe || adr == 0xff))
		return m_base->read_zeropage(adr);

	u32 const address = m_base->code_address(adr);
	return m_base->finish_read(address, m_csprogram.read_interruptible(address));
}

// oprand reads
uint8_t xavix_device::mi_xavix::read_arg(uint16_t adr)
{
	if (m_base->m_full_bank_register_decode && m_base->codebank() == 0 && (adr == 0xfe || adr == 0xff))
		return m_base->read_zeropage(adr);

	u32 const address = m_base->code_address(adr);
	return m_base->finish_read(address, m_cprogram.read_interruptible(address));
}

// data writes
void xavix_device::write_banked_data(uint32_t addr, uint8_t val)
{
	downcast<mi_xavix &>(*m_mintf).write_banked(addr, val);
}

void xavix_device::write_banked_data_raw(uint32_t addr, uint8_t val)
{
	write_banked_data_raw(BIT(addr, 16, 8), addr & 0xffff, val);
}

uint8_t xavix_device::read_stack(uint32_t addr)
{
	// address is always 0x100-0x1ff
	return read_banked_data((addr & 0xff) + 0x100);
}

void xavix_device::write_stack(uint32_t addr, uint8_t val)
{
	// address is always 0x100-0x1ff
	write_banked_data((addr & 0xff) + 0x100, val);
}

uint8_t xavix_device::read_zeropage(uint32_t addr)
{
	// address is always 0x00-0xff
	return read_banked_data(addr & 0xff);
}

void xavix_device::write_zeropage(uint32_t addr, uint8_t val)
{
	// address is always 0x00-0xff
	write_banked_data(addr & 0xff, val);
}


// data writes
inline void xavix_device::write_banked_data_raw(uint8_t databank, uint16_t adr, uint8_t val)
{
	if (databank < 0x80)
	{
		if (adr < 0x8000)
		{
			if (adr == 0xfe && (!m_full_bank_register_decode || databank == 0))
			{
				m_codebank = val;
				return;
			}
			else if (adr == 0xff && (!m_full_bank_register_decode || databank == 0))
			{
				m_databank = val;
				return;
			}

			m_lowbus.write_interruptible(adr, val);
		}
		else
		{
			m_extbus.write_interruptible(((databank << 16) | adr) & m_data_address_mask, val);
		}
	}
	else
	{
		m_extbus.write_interruptible(((databank << 16) | adr) & m_data_address_mask, val);
	}
}

void xavix_device::mi_xavix::write(uint16_t adr, uint8_t val)
{
	uint8_t databank = m_base->databank();
	write_banked((uint32_t(databank) << 16) | adr, val);
}

void xavix_device::mi_xavix::write_banked(uint32_t adr, uint8_t val)
{
	// Sample before the write, which can itself start sprite DMA.
	bool const wait = !BIT(adr, 23) && !BIT(adr, 15) && m_base->m_lowbus_wait_cb();
	m_base->write_banked_data_raw(adr, val);
	if (m_base->machine().side_effects_disabled() || m_base->access_to_be_redone_noclear())
		return;

	u8 const extra = m_base->m_bus_access_cb.isnull() ? 0 : m_base->m_bus_access_cb(adr, 0, val);
	if (wait || extra)
		m_base->add_wait_clocks(extra ? extra : 1);
}

void xavix_device::set_codebank(uint8_t bank)
{
	m_codebank = bank;
}

inline uint8_t xavix_device::codebank()
{
	return m_codebank;
}

inline void xavix_device::set_databank(uint8_t bank)
{
	m_databank = bank;
}

inline uint8_t xavix_device::databank()
{
	return m_databank;
}



void xavix_device::state_import(const device_state_entry &entry)
{
	// Debugger PC imports fetch immediately without advancing the bus.
	auto const guard = machine().disable_side_effects(entry.index() == M6502_PC);
	m6502_device::state_import(entry);
}

void xavix_device::state_string_export(const device_state_entry &entry, std::string &str) const
{
	m6502_device::state_string_export(entry, str);

	switch(entry.index())
	{
	case XAVIX_DATABANK:
		str = string_format("%02x", m_databank);
		break;
	case XAVIX_CODEBANK:
		str = string_format("%02x", m_codebank);
		break;
	}
}



#include "cpu/m6502/xavix.hxx"
