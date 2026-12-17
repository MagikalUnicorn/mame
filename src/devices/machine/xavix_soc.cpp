// license:BSD-3-Clause
// copyright-holders:David Haywood, MagikalUnicorn
/***************************************************************************

    Compound devices for the XaviX, XaviX2000 and SuperXaviX SoCs. Connect the
    CPU, internal RAM and on-chip peripherals, install their shared bus maps,
    and provide the board-facing memory, video, audio and input interfaces.

    Implement system-control registers, watchdog and power requests. Board
    ROM banking and external peripherals remain in the system drivers;
    on-chip operations and state belong to the respective peripheral devices.

    TODO:
    - Determine sleep clock domains, wake sources and retained
      state.
    - Implement the individual power-control disable effects and GPIO
      clock output.
    - Confirm physical RAM power-on contents and backup extent, and
      generation/revision status values.

***************************************************************************/

#include "emu.h"
#include "xavix_soc.h"

#include "xavix_dma.h"
#include "xavix_intc.h"
#include "xavix_math.h"
#include "xavix_sound.h"
#include "xavix_timer.h"

#include "cpu/m6502/superxavix.h"

#include <algorithm>

#define LOG_IO  (1U << 2)
#define VERBOSE 0
#include "logmacro.h"

DEFINE_DEVICE_TYPE(XAVIX_SOC, xavix_soc_device, "xavix_soc", "XaviX SoC")
DEFINE_DEVICE_TYPE(XAVIX2000_SOC, xavix2000_soc_device, "xavix2000_soc", "XaviX2000 SoC")
DEFINE_DEVICE_TYPE(SUPERXAVIX_SOC, superxavix_soc_device, "superxavix_soc", "SuperXaviX SoC")

xavix_soc_device::xavix_soc_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock)
	: xavix_soc_device(mconfig, XAVIX_SOC, tag, owner, clock)
{
}

xavix_soc_device::xavix_soc_device(const machine_config &mconfig, device_type type, const char *tag, device_t *owner, u32 clock)
	: device_t(mconfig, type, tag, owner, clock)
	, device_mixer_interface(mconfig, *this)
	, m_maincpu(*this, "maincpu")
	, m_intc(*this, "intc")
	, m_io(*this, "io")
	, m_adc(*this, "adc")
	, m_anport(*this, "anport")
	, m_math(*this, "math")
	, m_sound(*this, "xavix_sound")
	, m_timer(*this, "timer")
	, m_dma(*this, "dma")
	, m_video(*this, "video")
	, m_screen(*this, finder_base::DUMMY_TAG)
	, m_mainram(*this, "mainram")
	, m_lightgun_read_cb(*this, 0)
	, m_power_read_cb(*this, 0)
	, m_power_off_cb(*this)
	, m_external_bus_ctrl_cb(*this)
	, m_external_code_read_cb(*this)
	, m_external_data_read_cb(*this)
	, m_external_map_device(nullptr)
	, m_bus_timer(nullptr)
{
}

xavix2000_soc_device::xavix2000_soc_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock)
	: xavix2000_soc_device(mconfig, XAVIX2000_SOC, tag, owner, clock)
{
}

xavix2000_soc_device::xavix2000_soc_device(const machine_config &mconfig, device_type type, const char *tag, device_t *owner, u32 clock)
	: xavix_soc_device(mconfig, type, tag, owner, clock)
{
}

superxavix_soc_device::superxavix_soc_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock)
	: xavix2000_soc_device(mconfig, SUPERXAVIX_SOC, tag, owner, clock)
	, m_pio(*this, "pio")
	, m_plotter(*this, "plotter")
{
}

void xavix_soc_device::xavix_map(address_map &map)
{
	// Separate instruction/data views retain disassembly when executing from low-bus RAM.
	map(0x000000, 0xffffff).r(FUNC(xavix_soc_device::code_r));
	map(0x000000, 0x003fff).w(FUNC(xavix_soc_device::program_ram_w));
}

void xavix_soc_device::xavix_extbus_map(address_map &map)
{
	if (!m_external_map.isnull())
		map(0x000000, 0xffffff).m(m_external_map_device, m_external_map);
}

void xavix_soc_device::xavix_lowbus_map(address_map &map)
{
	// Video registers
	map(0x0000, 0x7fff).m(m_video, FUNC(xavix_video_device::map));

	// Main RAM is shared by CPU accesses, sound descriptors and sprite DMA.
	map(0x0000, 0x3fff).ram().share(m_mainram);

	// Light guns / pens 1 and 2
	map(0x6ffc, 0x6fff).r(FUNC(xavix_soc_device::lightgun_r));
	map(0x7b18, 0x7b1b).r(FUNC(xavix_soc_device::lightgun2_r));

	// Sound registers
	map(0x7400, 0x75ff).m(m_sound, FUNC(xavix_sound_device::map));

	// Internal- and external-bus arbitration
	map(0x7800, 0x780f).rw(FUNC(xavix_soc_device::internal_arbiter_select_r), FUNC(xavix_soc_device::internal_arbiter_select_w));
	map(0x7810, 0x7810).rw(FUNC(xavix_soc_device::internal_arbiter_ctrl_r), FUNC(xavix_soc_device::internal_arbiter_ctrl_w));
	map(0x7880, 0x7887).rw(FUNC(xavix_soc_device::external_arbiter_select_r), FUNC(xavix_soc_device::external_arbiter_select_w));
	map(0x7888, 0x7888).rw(FUNC(xavix_soc_device::external_arbiter_ctrl_r), FUNC(xavix_soc_device::external_arbiter_ctrl_w));

	// External-bus control
	map(0x7900, 0x7900).rw(FUNC(xavix_soc_device::rom_access_ctrl_r), FUNC(xavix_soc_device::rom_access_ctrl_w));
	map(0x7901, 0x7901).rw(FUNC(xavix_soc_device::ram_access_ctrl_r), FUNC(xavix_soc_device::ram_access_ctrl_w));
	map(0x7902, 0x7902).rw(FUNC(xavix_soc_device::external_map_ctrl_r), FUNC(xavix_soc_device::external_map_ctrl_w));

	// General DMA
	map(0x7980, 0x7988).m(m_dma, FUNC(xavix_dma_device::map));

	// General-purpose I/O and event interrupts
	map(0x7a00, 0x7a03).m(m_io, FUNC(xavix_io_device::map));
	map(0x7a80, 0x7a81).m(m_io, FUNC(xavix_io_device::event_map));

	// Analogue input ports 0-3 (mouse/trackball in some systems)
	map(0x7b00, 0x7b11).m(m_anport, FUNC(xavix_anport_device::map));

	// Analogue-to-digital converter
	map(0x7b80, 0x7b84).m(m_adc, FUNC(xavix_adc_device::map));

	// Sleep control
	map(0x7b83, 0x7b83).rw(FUNC(xavix_soc_device::sleep_ctrl_r), FUNC(xavix_soc_device::sleep_ctrl_w));

	// General timer
	map(0x7c00, 0x7c04).m(m_timer, FUNC(xavix_timer_device::map));

	// Arithmetic registers
	map(0x7ff0, 0x7ff6).m(m_math, FUNC(xavix_math_device::map));

	// Power control
	map(0x7ff8, 0x7ff8).rw(FUNC(xavix_soc_device::power_status_r), FUNC(xavix_soc_device::power_ctrl_w));

	// Interrupt sources and vectors
	map(0x7ff9, 0x7fff).m(m_intc, FUNC(xavix_intc_device::map));

	// Version and watchdog service
	map(0x7ffd, 0x7ffd).rw(FUNC(xavix_soc_device::version_r), FUNC(xavix_soc_device::watchdog_reset_w));
}

void superxavix_soc_device::superxavix_lowbus_map(address_map &map)
{
	xavix_lowbus_map(map);

	// Bitmap plotter
	map(0x6f60, 0x6f67).m(m_plotter, FUNC(superxavix_plotter_device::map));

	// External memory region access control
	map(0x7889, 0x7889).rw(FUNC(superxavix_soc_device::instruction_burst_ctrl_r), FUNC(superxavix_soc_device::instruction_burst_ctrl_w));
	map(0x7900, 0x7900).rw(FUNC(superxavix_soc_device::external_legacy_access_ctrl_r<0>), FUNC(superxavix_soc_device::external_legacy_access_ctrl_w<0>));
	map(0x7901, 0x7901).rw(FUNC(superxavix_soc_device::external_legacy_access_ctrl_r<1>), FUNC(superxavix_soc_device::external_legacy_access_ctrl_w<1>));
	map(0x7902, 0x7902).lr8(NAME([] () -> u8 { return 0x01; })).nopw();
	map(0x7909, 0x7909).rw(FUNC(superxavix_soc_device::external_region_access_ctrl_r<0>), FUNC(superxavix_soc_device::external_region_access_ctrl_w<0>));
	map(0x790b, 0x790b).rw(FUNC(superxavix_soc_device::external_region_access_ctrl_r<1>), FUNC(superxavix_soc_device::external_region_access_ctrl_w<1>));
	map(0x790d, 0x790d).rw(FUNC(superxavix_soc_device::external_region_access_ctrl_r<2>), FUNC(superxavix_soc_device::external_region_access_ctrl_w<2>));

	// Output clocks
	map(0x7a04, 0x7a05).rw(FUNC(superxavix_soc_device::output_clock_r), FUNC(superxavix_soc_device::output_clock_w));

	// Programmable I/O
	map(0x7a10, 0x7a42).m(m_pio, FUNC(superxavix_pio_device::map));

	// Reserved byte following the 16-bit arithmetic result.
	map(0x7ff7, 0x7ff7).lr8(NAME([] () -> u8 { return 0; }));
	map(0x7ffd, 0x7ffd).r(FUNC(superxavix_soc_device::version_r));
}

void xavix_soc_device::device_add_mconfig(machine_config &config)
{
	XAVIX(config, m_maincpu, DERIVED_CLOCK(1, 3));
	m_maincpu->external_read_clocks_callback().set([this] (offs_t address) { return external_read_clocks(address, 2); });
	m_maincpu->set_external_data_callback(*this, FUNC(xavix_soc_device::sample_external_data));
	XAVIX_VIDEO(config, m_video, DERIVED_CLOCK(1, 1));
	m_video->set_tilemap_enable_callback(*this, FUNC(xavix_soc_device::update_bus_demand));
	// Bit 1 forces a wait even when idle. With bit 0 alone the current
	// priority slot determines which requester waits.
	m_maincpu->lowbus_wait_callback().set([this] () -> int
	{
		return BIT(m_internal_arbiter_ctrl, 1) || (!BIT(m_internal_arbiter_ctrl, 0) && m_video->sprite_dma_active());
	});
	m_maincpu->set_bus_access_callback(*this, FUNC(xavix_soc_device::cpu_bus_access));
	m_maincpu->set_addrmap(xavix_device::AS_LOW_BUS, *this, &xavix_soc_device::xavix_lowbus_map);
	configure_common(config, xavix_generation::ORIGINAL);
	m_math->open_bus_callback().set([this] () { return m_cpu_data; });
	m_intc->open_bus_callback().set([this] () { return m_cpu_data; });
	m_sound->sample_read_callback().set(FUNC(xavix_soc_device::sound_data_r));
	m_dma->cpu_wait_state_callback().set([this] () -> int { return BIT(m_internal_arbiter_ctrl, 1); });
	m_dma->cpu_phase_callback().set(m_maincpu, FUNC(xavix_device::bus_phase));
	m_dma->source_read_callback().set(FUNC(xavix_soc_device::dma_source_r));
	m_dma->external_wait_callback().set(FUNC(xavix_soc_device::dma_wait_clocks));
	m_dma->external_read_clocks_callback().set([this] (offs_t address) { return external_read_clocks(address, 2); });
}

void xavix2000_soc_device::device_add_mconfig(machine_config &config)
{
	XAVIX2000(config, m_maincpu, DERIVED_CLOCK(1, 2));
	m_maincpu->external_read_clocks_callback().set([this] (offs_t address) { return external_read_clocks(address, 0); });
	XAVIX2000_VIDEO(config, m_video, DERIVED_CLOCK(1, 1));
	m_maincpu->set_addrmap(xavix_device::AS_LOW_BUS, *this, &xavix2000_soc_device::xavix_lowbus_map);
	configure_common(config, xavix_generation::XAVIX_2000);
	m_sound->sample_read_callback().set(*this, FUNC(xavix_soc_device::read_banked_data_bypass));
	m_dma->source_read_callback().set(*this, FUNC(xavix_soc_device::read_banked_data_bypass));
}

void superxavix_soc_device::device_add_mconfig(machine_config &config)
{
	superxavix_device &cpu(SUPERXAVIX(config, m_maincpu, DERIVED_CLOCK(1, 1)));
	SUPERXAVIX_VIDEO(config, m_video, DERIVED_CLOCK(1, 1));
	cpu.set_addrmap(xavix_device::AS_LOW_BUS, *this, &superxavix_soc_device::superxavix_lowbus_map);
	configure_common(config, xavix_generation::SUPER_XAVIX);
	m_sound->sample_read_callback().set(*this, FUNC(xavix_soc_device::read_banked_data_bypass));
	m_dma->source_read_callback().set(*this, FUNC(xavix_soc_device::read_banked_data_bypass));

	SUPERXAVIX_PIO(config, m_pio);
	SUPERXAVIX_PLOTTER(config, m_plotter);
	m_pio->legacy_input_callback().set(m_io, FUNC(xavix_io_device::external_input_r));
	m_pio->legacy_output_callback().set(m_io, FUNC(xavix_io_device::external_output_w));
	cpu.memory_control_callback().set(FUNC(superxavix_soc_device::cpu_memory_control_r));
}

void xavix_soc_device::configure_common(machine_config &config, xavix_generation generation)
{
	m_maincpu->set_addrmap(AS_PROGRAM, *this, &xavix_soc_device::xavix_map);
	m_maincpu->set_addrmap(xavix_device::AS_EXTERNAL_BUS, *this, &xavix_soc_device::xavix_extbus_map);

	XAVIX_INTC(config, m_intc, DERIVED_CLOCK(1, 1), generation);
	m_intc->irq_callback().set_inputline(m_maincpu, xavix_device::IRQ_LINE);
	m_maincpu->set_interrupt_vector_callback(m_intc, FUNC(xavix_intc_device::interrupt_vector_r));

	m_video->irq_callback().set(m_intc, FUNC(xavix_intc_device::irq_w<xavix_intc_device::IRQ_VIDEO>));
	m_video->set_video_read_callback(*this, FUNC(xavix_soc_device::read_banked_data_bypass));
	m_video->nmi_callback().set_inputline(m_maincpu, INPUT_LINE_NMI);
	m_video->sprite_dma_source_callback().set([this, generation] (offs_t offset)
	{
		if (generation == xavix_generation::ORIGINAL)
			m_internal_arbiter_slot = (m_internal_arbiter_slot + 1) & 0x0f;
		return m_maincpu->space(xavix_device::AS_LOW_BUS).read_byte(offset);
	});

	configure_io(config);
	m_io->irq_callback().set(m_intc, FUNC(xavix_intc_device::irq_w<xavix_intc_device::IRQ_IO>));

	XAVIX_ADC(config, m_adc, DERIVED_CLOCK(1, 1), generation);
	m_adc->irq_callback().set(m_intc, FUNC(xavix_intc_device::irq_w<xavix_intc_device::IRQ_ADC>));

	XAVIX_ANPORT(config, m_anport);

	XAVIX_MATH(config, m_math, 0, generation);

	XAVIX_TIMER(config, m_timer, DERIVED_CLOCK(1, 1), generation);
	m_timer->set_irq_callback(m_intc, FUNC(xavix_intc_device::timer_irq_w));

	XAVIX_DMA(config, m_dma, DERIVED_CLOCK(1, 1));
	m_dma->destination_write_callback().set([this] (offs_t address, u8 data) { m_maincpu->write_banked_data_raw(address, data); });
	m_dma->irq_callback().set(m_intc, FUNC(xavix_intc_device::irq_w<xavix_intc_device::IRQ_DMA>));

	XAVIX_SOUND(config, m_sound, DERIVED_CLOCK(1, 1));
	m_sound->set_addrmap(AS_PROGRAM, address_map_constructor(
		[this] (address_map &map) { map(0x0000, 0x3fff).ram().share(m_mainram); },
		"sound_descriptors"));
	m_sound->set_host_space(m_maincpu, xavix_device::AS_LOW_BUS);
	m_sound->irq_callback().set(m_intc, FUNC(xavix_intc_device::irq_w<xavix_intc_device::IRQ_SOUND>));
	m_sound->add_route(0, *this, 1.0, 0);
	m_sound->add_route(1, *this, 1.0, 1);
}

void xavix_soc_device::configure_io(machine_config &config)
{
	XAVIX_IO(config, m_io);
}

void superxavix_soc_device::configure_io(machine_config &config)
{
	SUPERXAVIX_IO(config, m_io).set_pio(m_pio);
}

void xavix_soc_device::set_data_address_mask(u32 mask)
{
	m_maincpu.lookup()->set_data_address_mask(mask);
}

void xavix_soc_device::device_start()
{
	m_maincpu->space(xavix_device::AS_LOW_BUS).specific(m_lowbus);
	m_maincpu->space(AS_PROGRAM).specific(m_program);
	m_maincpu->space(xavix_device::AS_EXTERNAL_BUS).specific(m_external);
	m_external_code_read_cb.resolve_safe(0xff);
	m_external_data_read_cb.resolve_safe(0xff);

	// Zero-filled RAM gives rad_crdn/rad_crdnp a false Continue option.
	// Approximate power-on RAM with a repeatable mixed pattern for input replay.
	// This makes tak_hamr's RAM-seeded title background repeat on identical cold boots.
	std::ranges::generate(m_mainram, [this] () { return u8(machine().rand()); });

	m_power_off_cb.resolve_safe();
	m_watchdog_timer = timer_alloc(FUNC(xavix_soc_device::watchdog_expired), this);
	auto const service = [this] (offs_t offset, u8 &data, u8 mem_mask)
	{
		if (m_watchdog_port_mode && !machine().side_effects_disabled())
			service_watchdog();
	};
	m_watchdog_tap = m_maincpu->space(xavix_device::AS_LOW_BUS).install_readwrite_tap(0x7a00, 0x7a01, "watchdog_ports", service, service);

	if (type() == XAVIX_SOC)
	{
		m_bus_timer = timer_alloc(FUNC(xavix_soc_device::bus_scanline), this);
		save_item(NAME(m_external_data));
		save_item(NAME(m_cpu_data));
		save_item(NAME(m_line_clocks));
		save_item(NAME(m_sound_reads));
		save_item(NAME(m_line_sound_reads));
		save_item(NAME(m_sound_data));
		save_item(NAME(m_sound_position));
		save_item(NAME(m_graphics_fetches));
		save_item(NAME(m_tilemap_reads));
		save_item(NAME(m_isolated_wait));
		save_item(NAME(m_sustained_wait));
		save_item(NAME(m_internal_phase));
		save_item(NAME(m_external_phase));
		save_item(NAME(m_external_arbiter_slot));
		save_item(NAME(m_row_bytes));
		save_item(NAME(m_external_idle));
		save_item(NAME(m_internal_arbiter_slot));
		save_item(NAME(m_sprite_dma_phase));
		save_item(NAME(m_sprite_dma_requested));
	}
	save_item(NAME(m_rom_access_ctrl));
	save_item(NAME(m_ram_access_ctrl));
	save_item(NAME(m_external_map_ctrl));
	save_item(NAME(m_internal_arbiter_select));
	save_item(NAME(m_internal_arbiter_ctrl));
	save_item(NAME(m_external_arbiter_select));
	save_item(NAME(m_external_arbiter_ctrl));
	save_item(NAME(m_sleep_ctrl));
	save_item(NAME(m_power_ctrl));
	save_item(NAME(m_watchdog_port_mode));
	save_item(NAME(m_watchdog_count));
	save_item(NAME(m_watchdog_time));
	save_item(NAME(m_watchdog_last_expiry));
}

void superxavix_soc_device::device_start()
{
	xavix_soc_device::device_start();
	save_item(NAME(m_external_region_access_ctrl));
	save_item(NAME(m_instruction_burst_ctrl));
	save_item(NAME(m_output_clock_regs));
}

void xavix_soc_device::device_reset()
{
	m_external_data = 0xff;
	if (m_bus_timer)
	{
		m_cpu_data = 0;
		m_sound_reads = 0;
		m_line_sound_reads = 0;
		m_sound_data.fill(0);
		m_sound_position = 0;
		m_graphics_fetches.fill(0);
		m_tilemap_reads = 0;
		m_isolated_wait.fill(0);
		m_sustained_wait.fill(0);
		m_internal_phase = 0;
		m_external_phase = 0;
		m_external_arbiter_slot = 0;
		m_row_bytes = 0;
		m_external_idle = COLUMN_CLOCKS;
		m_internal_arbiter_slot = 0;
		m_sprite_dma_phase = 0;
		m_sprite_dma_requested = false;
		m_line_clocks = (attotime_to_clocks(m_screen->scan_period() * 2) + 1) / 2;
		m_bus_timer->adjust(m_screen->time_until_pos((m_screen->vpos() + 1) % m_screen->height()), 0, m_screen->scan_period());
	}
	m_rom_access_ctrl = 0;
	m_ram_access_ctrl = 0;
	m_external_map_ctrl = 0;
	std::ranges::fill(m_internal_arbiter_select, 0);
	m_internal_arbiter_ctrl = 0;
	std::ranges::fill(m_external_arbiter_select, 0);
	external_arbiter_ctrl_w(0);
	m_sleep_ctrl = 0;
	m_power_ctrl = 0;
	m_watchdog_port_mode = true;
	m_watchdog_count = 0;
	m_watchdog_time = machine().time();
	m_watchdog_last_expiry = attotime::never;
	schedule_watchdog();
	refresh_external_bus_ctrl();
}

void superxavix_soc_device::device_reset()
{
	xavix_soc_device::device_reset();
	std::ranges::fill(m_external_region_access_ctrl, 0);
	m_instruction_burst_ctrl = 0;
	m_output_clock_regs.fill(0);
}

//-------------------------------------------------
//  Board Interfaces
//-------------------------------------------------

void xavix_soc_device::reset_w(int state)
{
	machine().scheduler().synchronize(timer_expired_delegate(FUNC(xavix_soc_device::reset_changed), this), state);
}

void xavix_soc_device::cpu_reset_w(int state)
{
	m_maincpu->set_input_line(INPUT_LINE_RESET, state);
}

TIMER_CALLBACK_MEMBER(xavix_soc_device::reset_changed)
{
	// Restore reset values on release after clocks have advanced with the CPU held.
	reset();

	m_maincpu->set_input_line(INPUT_LINE_RESET, param ? ASSERT_LINE : CLEAR_LINE);
}

u8 xavix_soc_device::code_r(offs_t address)
{
	return external_access(address) ? m_external_code_read_cb(address & 0x7fffff) : m_lowbus.read_byte(address & 0x7fff);
}

u8 xavix_soc_device::sample_external_data(u8 clocks, u8 data)
{
	// At setting 2 (four master clocks), original XaviX samples the previous
	// external byte before latching the requested one.
	u8 const previous = std::exchange(m_external_data, data);
	return clocks == 4 ? previous : data;
}

u8 xavix_soc_device::dma_source_r(offs_t address)
{
	u8 const clocks = external_read_clocks(address, 2);
	if (clocks)
		return sample_external_data(clocks, m_external_data_read_cb(address));

	// A low source samples the last byte on the external bus. Approximate
	// display fetches at column boundaries and spread the previous line's
	// sound reads across this line, independently of host drawing and audio.
	u32 const elapsed = std::min<u32>(attotime_to_clocks(m_bus_timer->elapsed()), m_line_clocks - 1);
	u32 const column = std::min<u32>(elapsed / COLUMN_CLOCKS, m_graphics_fetches.size() - 1);
	offs_t const graphics = m_graphics_fetches[column];
	if (m_line_sound_reads)
	{
		u32 const sample = elapsed * m_line_sound_reads / m_line_clocks;
		u32 const time = sample * m_line_clocks / m_line_sound_reads;
		if (!graphics || time >= column * COLUMN_CLOCKS)
			return m_sound_data[u8(m_sound_position - m_sound_reads - m_line_sound_reads + sample)];
	}
	if (graphics)
	{
		auto const dis = machine().disable_side_effects();
		return m_external_data_read_cb(graphics);
	}
	return m_external_data;
}

void xavix_soc_device::program_ram_w(offs_t offset, u8 data)
{
	// Program-space writes share RAM without generating a low-bus transaction.
	m_mainram[offset] = data;
}

u8 xavix_soc_device::read_banked_data_bypass(u32 address)
{
	// Code sees the 23-bit external address; data retains board-specific bank qualifiers.
	return external_access(address) ? m_external_data_read_cb(address) : read_low_bus_bypass(address);
}

u8 xavix_soc_device::read_low_bus_bypass(u32 address)
{
	address &= 0x7fff;
	return address < m_mainram.length() ? m_mainram[address] : m_video->read_low_bus_bypass(address);
}

u8 xavix_soc_device::lightgun_r(offs_t offset)
{
	return m_lightgun_read_cb(offset);
}

u8 xavix_soc_device::lightgun2_r(offs_t offset)
{
	return m_lightgun_read_cb(offset + 4);
}

u32 xavix_soc_device::screen_update(screen_device &screen, bitmap_rgb32 &bitmap, const rectangle &cliprect)
{
	// Drawing can read mapped peripherals. Only emulated bus activity may change their state.
	auto const dis = machine().disable_side_effects();
	return m_video->screen_update(screen, bitmap, cliprect);
}

//-------------------------------------------------
//  Memory Access Control
//-------------------------------------------------

u8 xavix_soc_device::external_read_clocks(offs_t address, u8 overhead)
{
	if (!external_access(address))
		return 0;

	// SSD's US6070205A, figs. 10 and 11, selects the external area by A22 or A23.
	// XaviX2000 timing is still inferred from SuperXaviX.
	// TODO: Investigate loss of video after a read at setting 1 on original XaviX.
	bool const area_b = BIT(address, BIT(m_external_map_ctrl, 0) ? 22 : 23);
	u8 const clocks = (area_b ? m_ram_access_ctrl : m_rom_access_ctrl) & 7;
	return (clocks ? clocks : 8) + overhead;
}

u8 xavix_soc_device::rom_access_ctrl_r()
{
	return m_rom_access_ctrl;
}

void xavix_soc_device::rom_access_ctrl_w(u8 data)
{
	LOG("%s: rom_access_ctrl_w %02x\n", machine().describe_context(), data);
	m_rom_access_ctrl = data;
	m_external_bus_ctrl_cb(0, data);
}

u8 xavix_soc_device::ram_access_ctrl_r()
{
	return m_ram_access_ctrl;
}

void xavix_soc_device::ram_access_ctrl_w(u8 data)
{
	// TODO: Measure XaviX2000 writes on hardware. With $7901 = $05, repeating STAPB to area B
	// and two NOPs from internal RAM takes 12 master clocks per sequence if the CPU can
	// continue during the write, or 15 if it waits for completion.
	LOG("%s: ram_access_ctrl_w %02x\n", machine().describe_context(), data);
	m_ram_access_ctrl = data;
	m_external_bus_ctrl_cb(1, data);
}

u8 xavix_soc_device::external_map_ctrl_r()
{
	return m_external_map_ctrl;
}

void xavix_soc_device::external_map_ctrl_w(u8 data)
{
	// Popira and Taiko de Popira cartridges use this bank to select between ROM and other peripherals for data-bus accesses.
	LOG("%s: external_map_ctrl_w %02x\n", machine().describe_context(), data);
	m_external_map_ctrl = data;
	m_external_bus_ctrl_cb(2, data);
}

void xavix_soc_device::refresh_external_bus_ctrl()
{
	m_external_bus_ctrl_cb(0, m_rom_access_ctrl);
	m_external_bus_ctrl_cb(1, m_ram_access_ctrl);
	m_external_bus_ctrl_cb(2, m_external_map_ctrl);
}

//-------------------------------------------------
//  Bus Arbitration
//-------------------------------------------------

u8 xavix_soc_device::sound_data_r(offs_t address)
{
	u8 const data = read_banked_data_bypass(address);
	if (external_access(address))
	{
		m_sound_data[m_sound_position++] = data;
		++m_sound_reads;
	}
	return data;
}

TIMER_CALLBACK_MEMBER(xavix_soc_device::bus_scanline)
{
	// Use the last line's sample and envelope reads, including muted voices.
	m_sound->synchronize();
	m_line_sound_reads = std::exchange(m_sound_reads, 0);
	update_bus_demand();
}

void xavix_soc_device::update_bus_demand()
{
	// Layer enables can change part way through a line. Count requests even
	// when the host skips drawing the field.
	auto const fetches = m_video->scanline_fetches();
	m_tilemap_reads = fetches.map_reads;
	m_graphics_fetches = fetches.graphics;

	// Single-byte sprite rows cost about three single-byte tiles. Only the
	// first request in a burst can overlap the CPU turnaround.
	u32 const first = m_line_sound_reads + fetches.tile_rows + 3 * fetches.sprite_rows;
	u32 const extra_tile_bytes = fetches.tile_bytes - fetches.tile_rows;
	u32 const extra_sprite_bytes = fetches.sprite_bytes - fetches.sprite_rows;
	u32 const reads = first + extra_tile_bytes + extra_sprite_bytes;

	// Average bytes requested per row, keeping the wider of the two engines.
	m_row_bytes = std::max(fetches.tile_bytes / std::max(1U, fetches.tile_rows),
			fetches.sprite_bytes / std::max(1U, fetches.sprite_rows));

	// Cache the delays at lengths 3..8 in 16.16 clocks.
	for (u32 length = 3; length <= 8; ++length)
	{
		u32 const occupied = std::min(m_line_clocks, reads * length);
		// An isolated read waits half a transfer on average when the bus is occupied.
		m_isolated_wait[length - 3] = (occupied * (length + 1) << 15) / m_line_clocks;

		u32 const queued = 2 * first * occupied / m_line_clocks;
		u32 busy = first * (length - 2) + queued + extra_tile_bytes * length;
		if (extra_sprite_bytes && (busy < m_line_clocks))
		{
			// Wide sprite rows have about four times the effect of tile
			// bursts at low load. Estimate their share of the remaining
			// bandwidth as requests overlap at higher load.
			u32 const free = m_line_clocks - busy;
			busy += 4 * extra_sprite_bytes * length * free / (free + 4 * fetches.sprite_bytes * length);
		}
		// The heaviest measured load leaves about one twelfth of the CPU
		// throughput. Bound unmeasured loads at that point.
		u32 const limit = xavix_device::MAX_READ_STRETCH;
		busy = std::min(busy, m_line_clocks * (limit - 1) / limit);
		m_sustained_wait[length - 3] = (length + 2) * ((busy << 16) / (m_line_clocks - busy));
	}
}

u8 xavix_soc_device::dma_wait_clocks(offs_t address)
{
	// A single tile byte fits in the turnaround between DMA reads.
	if (m_row_bytes <= 1 && !m_line_sound_reads)
		return 0;

	// A low source samples the bus without driving an address.
	// Estimate the competing traffic at ROM speed.
	u8 const clocks = external_read_clocks(address, 2);
	return external_wait(clocks ? clocks : external_read_clocks(0x8000, 2), 0);
}

u8 xavix_soc_device::external_wait(u8 clocks, u32 idle)
{
	u8 const priority = BIT(m_external_arbiter_ctrl, 0) ? m_external_arbiter_select[m_external_arbiter_slot] : 0;
	m_external_arbiter_slot = (m_external_arbiter_slot + 1) & 7;
	if (clocks < 5)
		return 0;

	// A multi-byte row can keep the bus occupied across intervening RAM accesses.
	// Estimate the queued time from the line load. The observed priority extremes
	// favour the CPU (3) or the display (1) when both request the bus.
	u32 const isolated = m_isolated_wait[clocks - 5];
	u32 wait = (!idle || m_row_bytes > 1) ? m_sustained_wait[clocks - 5] : isolated;
	if (m_row_bytes > 1)
	{
		// Estimate how much of the queue can drain between spaced CPU
		// reads. A new column can request another row every eight pixels.
		u32 const elapsed = m_row_bytes * (clocks - 2) + clocks + idle;
		if (idle && elapsed < COLUMN_CLOCKS)
			wait = std::min(wait, isolated + ((COLUMN_CLOCKS - elapsed) << 16));
		if (priority == 3)
			wait = std::min(wait, idle ? isolated : 2 * isolated);
		else if (priority == 1)
			wait = std::min(wait + 2 * isolated, (clocks * (xavix_device::MAX_READ_STRETCH - 1)) << 16);
	}

	m_external_phase += wait;
	u8 const delay = m_external_phase >> 16;
	m_external_phase &= 0xffff;
	return delay;
}

u8 xavix_soc_device::cpu_bus_access(u32 address, u8 read_clocks, u8 data)
{
	// Undriven register bits retain the preceding CPU byte, including the
	// dummy read during an indexed page crossing.
	m_cpu_data = data;

	bool const external = external_access(address);
	bool const cpu_first = BIT(m_internal_arbiter_ctrl, 0) && m_internal_arbiter_select[m_internal_arbiter_slot] == 3;
	u8 dma_wait = 0;
	if (m_dma->cpu_wait_pending() && (read_clocks || !external))
		dma_wait = m_dma->cpu_access(read_clocks, m_video->sprite_dma_active(), cpu_first);

	if (read_clocks)
		dma_wait = std::max(dma_wait, external_wait(read_clocks, m_external_idle));

	if (!external)
	{
		// RAM loops lose about one master clock per tilemap fetch slot.
		// Assume this fits within any wait already imposed by sprite DMA or $7810.
		m_internal_phase += xavix_device::CLOCK_DIVIDER * m_tilemap_reads;
		if (m_internal_phase >= m_line_clocks)
		{
			m_internal_phase -= m_line_clocks;
			dma_wait = std::max<u8>(1, dma_wait);
		}

		// The slot sequence continues between transfers and across control
		// changes. Each CPU low-bus access and sprite source read advances it.
		m_internal_arbiter_slot = (m_internal_arbiter_slot + 1) & 0x0f;
	}

	bool const was_requested = std::exchange(m_sprite_dma_requested, m_video->sprite_dma_active());
	if (m_sprite_dma_requested && !m_internal_arbiter_ctrl && !m_dma->cpu_wait_pending())
		m_video->run_sprite_dma();
	else if (m_sprite_dma_requested)
	{
		bool const shared = !BIT(m_internal_arbiter_ctrl, 1);
		u32 grants = 1;
		if (read_clocks)
		{
			// The preceding internal grant fixes the phase of the first
			// external read. Carry fractional slots through a burst.
			u32 const period = shared ? 2 : 3;
			u32 const clocks = read_clocks + dma_wait + m_sprite_dma_phase;
			grants = clocks / period;
			m_sprite_dma_phase = clocks % period;
		}
		else if (!external)
		{
			// A CPU-first grant leaves one clock of a two-clock sprite
			// slot. Otherwise the two transfers share all four clocks
			// or interleave with the CPU, leaving one whole slot.
			m_sprite_dma_phase = cpu_first ? 1 : (shared ? 0 : 2);
			if (was_requested && !cpu_first)
			{
				// The initiating write grants just one byte.
				dma_wait = std::max<u8>(1, dma_wait);
				grants = (xavix_device::CLOCK_DIVIDER + dma_wait) / (shared ? 2 : 4);
			}
		}

		// CPU bus callbacks run on whole cycles. Include the fraction
		// carried from earlier waits when scheduling the granted bytes.
		u32 const divider = xavix_device::CLOCK_DIVIDER;
		u32 const wait = !external && !shared ? std::max<u8>(1, dma_wait) : dma_wait;
		u32 const clocks = std::max<u32>(divider, read_clocks) + wait + m_maincpu->bus_phase();
		m_video->grant_sprite_dma(grants, clocks / divider * divider, shared);
	}

	if (read_clocks)
		m_external_idle = 0;
	else
		m_external_idle = std::min(COLUMN_CLOCKS, m_external_idle + xavix_device::CLOCK_DIVIDER + dma_wait);
	return dma_wait;
}

u8 xavix_soc_device::internal_arbiter_select_r(offs_t offset)
{
	return m_internal_arbiter_select[offset];
}

void xavix_soc_device::internal_arbiter_select_w(offs_t offset, u8 data)
{
	m_internal_arbiter_select[offset] = data & 0x03;
}

u8 xavix_soc_device::internal_arbiter_ctrl_r()
{
	return m_internal_arbiter_ctrl;
}

void xavix_soc_device::internal_arbiter_ctrl_w(u8 data)
{
	// On Super XaviX, bit 0 is stored without changing bus priority.
	LOG("%s: internal_arbiter_ctrl_w %02x\n", machine().describe_context(), data);
	m_internal_arbiter_ctrl = data & ((type() == XAVIX_SOC) ? 0x03 : 0x01);
}

u8 xavix_soc_device::external_arbiter_select_r(offs_t offset)
{
	return m_external_arbiter_select[offset];
}

void xavix_soc_device::external_arbiter_select_w(offs_t offset, u8 data)
{
	m_external_arbiter_select[offset] = data & 0x03;
}

u8 xavix_soc_device::external_arbiter_ctrl_r()
{
	return m_external_arbiter_ctrl;
}

void xavix_soc_device::external_arbiter_ctrl_w(u8 data)
{
	// On Super XaviX, bit 0 is stored without changing bus priority.
	m_external_arbiter_ctrl = data & 0x03;
	if (type() == XAVIX_SOC)
		m_dma->external_release_w(BIT(data, 1));
}

//-------------------------------------------------
//  Power and System Status
//-------------------------------------------------

u8 xavix_soc_device::sleep_ctrl_r()
{
	return m_sleep_ctrl;
}

void xavix_soc_device::sleep_ctrl_w(u8 data)
{
	// Bit 0 enables sleep. The low two bits at 0x7b82 choose master-clock
	// divisors 96, 768, 6144 or 49152.
	// No dumped software has been observed accessing this register.
	// TODO: Implement clock switching, wake sources and state retention.
	LOGMASKED(LOG_IO, "%s: sleep_ctrl_w %02x\n", machine().describe_context(), data);
	m_sleep_ctrl = data & 0x01;
}

u8 xavix_soc_device::power_status_r()
{
	// Software debounces bit 7 and acts on its active-high to inactive transition.
	return (m_power_read_cb() & 0x80) | m_power_ctrl | (m_watchdog_port_mode ? 0x20 : 0);
}

void xavix_soc_device::power_ctrl_w(u8 data)
{
	// Bits 0-3 disable the clock, picture, sound and ADC; bit 6 requests power-off.
	// TODO: Model the individual disable effects once they can be observed.
	synchronize_watchdog();
	// Terminal count has priority over a control write on the same edge.
	m_power_ctrl = (data & 0x4f) | (m_watchdog_last_expiry == m_watchdog_time ? 0x40 : 0);
	LOG("%s: power_ctrl_w %02x\n", machine().describe_context(), data);

	if (BIT(data, 6) && !machine().side_effects_disabled())
		m_power_off_cb();
}

u8 xavix_soc_device::version_r()
{
	// Software uses this to select generation-dependent peripheral paths.
	// Currently returns 0x10 for XaviX/XaviX2000 and 0x20 for SuperXaviX.
	// maxheart also checks 0x21/0x22; anpanmdx accepts the 0x20-0x23 range.
	// hikara checks 0x7f. The corresponding physical chip revisions are unconfirmed.
	return 0x10;
}

u8 superxavix_soc_device::version_r()
{
	return 0x20;
}

//-------------------------------------------------
//  Watchdog
//-------------------------------------------------

void xavix_soc_device::watchdog_reset_w(u8 data)
{
	service_watchdog();
	m_watchdog_port_mode = false;
}

void xavix_soc_device::synchronize_watchdog()
{
	if (!clock())
		return;
	attotime const delta = machine().time() - m_watchdog_time;
	if (delta <= attotime::zero)
		return;
	u64 const elapsed = u64(delta.seconds()) * clock() + delta.attoseconds() / HZ_TO_ATTOSECONDS(clock());
	m_watchdog_time += attotime::from_ticks(elapsed, clock());
	u64 const count = m_watchdog_count + elapsed;
	m_watchdog_count = count & 0xffffff;
	if (count >= 0x1000000)
	{
		m_watchdog_last_expiry = m_watchdog_time - attotime::from_ticks(m_watchdog_count, clock());
		// Supply removal depends on the board; retain the request for readback.
		m_power_ctrl |= 0x40;
	}
}

void xavix_soc_device::schedule_watchdog()
{
	if (clock())
		m_watchdog_timer->adjust(m_watchdog_time + attotime::from_ticks(0x1000000 - m_watchdog_count, clock()) - machine().time());
	else
		m_watchdog_timer->enable(false);
}

void xavix_soc_device::service_watchdog()
{
	synchronize_watchdog();
	m_watchdog_count = 0;
	schedule_watchdog();
}

TIMER_CALLBACK_MEMBER(xavix_soc_device::watchdog_expired)
{
	synchronize_watchdog();
	schedule_watchdog();
}

//-------------------------------------------------
//  SuperXaviX Clock and Memory Control
//-------------------------------------------------

u8 superxavix_soc_device::output_clock_r(offs_t offset)
{
	return m_output_clock_regs[offset];
}

void superxavix_soc_device::output_clock_w(offs_t offset, u8 data)
{
	// 0x7a04 selects the divider; 0x7a05 bit 0 enables clock output on GPIO23.
	// domstepc only clears the rate during startup.
	// TODO: Emulate the clock output when native software enables it.
	LOGMASKED(LOG_IO, "%s: output_clock_w %u %02x\n", machine().describe_context(), u32(offset), data);
	m_output_clock_regs[offset] = data & (offset ? 0x01 : 0xff);
}

u8 superxavix_soc_device::cpu_memory_control_r(offs_t offset)
{
	return offset < m_external_region_access_ctrl.size() ? m_external_region_access_ctrl[offset] : m_instruction_burst_ctrl;
}

u8 superxavix_soc_device::instruction_burst_ctrl_r()
{
	return m_instruction_burst_ctrl;
}

void superxavix_soc_device::instruction_burst_ctrl_w(u8 data)
{
	m_instruction_burst_ctrl = data & 0x01;
}

template <u32 Region>
u8 superxavix_soc_device::external_legacy_access_ctrl_r()
{
	return BIT(m_external_region_access_ctrl[Region], 1, 3);
}

template <u32 Region>
void superxavix_soc_device::external_legacy_access_ctrl_w(u8 data)
{
	// The byte-access aliases clear the bus-width and page-access settings.
	m_external_region_access_ctrl[Region] = (data & 0x07) << 1;
	if constexpr (Region == 1)
		m_external_region_access_ctrl[2] = m_external_region_access_ctrl[1];
}

template <u32 Region>
u8 superxavix_soc_device::external_region_access_ctrl_r()
{
	return m_external_region_access_ctrl[Region];
}

template <u32 Region>
void superxavix_soc_device::external_region_access_ctrl_w(u8 data)
{
	LOG("%s: external_region_access_ctrl_w (region %u) %02x\n", machine().describe_context(), Region, data);
	m_external_region_access_ctrl[Region] = data;
}
