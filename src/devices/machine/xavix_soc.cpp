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
    - Check RAM power-on patterns on later generations and confirm the
      backup extent and generation/revision status values.

***************************************************************************/

#include "emu.h"
#include "xavix_soc.h"

#include "xavix_bus.h"
#include "xavix_dma.h"
#include "xavix_intc.h"
#include "xavix_math.h"
#include "xavix_ram.h"
#include "xavix_sound.h"
#include "xavix_timer.h"

#include "cpu/m6502/superxavix.h"
#include "cpu/m6502/xavix_bus_timing.h"

#include <algorithm>

#define LOG_IO  (1U << 2)
#define VERBOSE 0
#include "logmacro.h"

DEFINE_DEVICE_TYPE(XAVIX_SOC, xavix_soc_device, "xavix_soc", "XaviX SoC")
DEFINE_DEVICE_TYPE(XAVIX2000_SOC, xavix2000_soc_device, "xavix2000_soc", "XaviX2000 SoC")
DEFINE_DEVICE_TYPE(SUPERXAVIX_SOC, superxavix_soc_device, "superxavix_soc", "SuperXaviX SoC")

xavix_soc_device_base::xavix_soc_device_base(const machine_config &mconfig, device_type type, const char *tag, device_t *owner, u32 clock)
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
	, m_mainram(*this, "mainram")
	, m_lightgun_read_cb(*this, 0)
	, m_power_read_cb(*this, 0)
	, m_power_off_cb(*this)
	, m_external_bus_ctrl_cb(*this)
	, m_external_code_read_cb(*this)
	, m_external_data_read_cb(*this)
	, m_program_ram(nullptr)
	, m_program_ram_dirty(true)
	, m_external_map_device(nullptr)
{
}

template <typename Bus>
xavix_soc_bus_device_base<Bus>::xavix_soc_bus_device_base(const machine_config &mconfig, device_type type, const char *tag, device_t *owner, u32 clock)
	: xavix_soc_device_base(mconfig, type, tag, owner, clock)
	, m_bus(*this, "bus")
{
}

xavix_soc_device::xavix_soc_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock)
	: xavix_soc_bus_device_base(mconfig, XAVIX_SOC, tag, owner, clock)
	, m_reading_sound(false)
{
}

xavix2000_soc_device::xavix2000_soc_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock)
	: xavix_soc_bus_device_base(mconfig, XAVIX2000_SOC, tag, owner, clock)
{
}

superxavix_soc_device::superxavix_soc_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock)
	: xavix_soc_bus_device_base(mconfig, SUPERXAVIX_SOC, tag, owner, clock)
	, m_pio(*this, "pio")
	, m_plotter(*this, "plotter")
	, m_wakeup(nullptr)
	, m_order(0)
	, m_dispatch_clock(~u64(0))
	, m_local_scheduling(false)
{
}

void xavix_soc_device_base::legacy_program_map(address_map &map)
{
	// Separate instruction/data views retain disassembly when executing from low-bus RAM.
	map(0x000000, 0xffffff).r(FUNC(xavix_soc_device_base::legacy_code_r));
	map(0x000000, 0x003fff).w(FUNC(xavix_soc_device_base::program_ram_w));
}

void xavix_soc_device_base::program_map(address_map &map)
{
	// SuperXaviX validates direct RAM pages in its execution core.
	map(0x000000, 0xffffff).r(FUNC(xavix_soc_device_base::code_r));
	map(0x000000, 0x003fff).w(FUNC(xavix_soc_device_base::program_ram_w));
}

void xavix_soc_device_base::xavix_extbus_map(address_map &map)
{
	if (!m_external_map.isnull())
		map(0x000000, 0xffffff).m(m_external_map_device, m_external_map);
}

void xavix_soc_device_base::common_lowbus_map(address_map &map)
{
	// Video registers
	map(0x0000, 0x7fff).m(m_video, FUNC(xavix_video_device::map));

	// Main RAM is shared by CPU accesses, sound descriptors and sprite DMA.
	map(0x0000, 0x3fff).ram().share(m_mainram);

	// Light guns / pens 1 and 2
	map(0x6ffc, 0x6fff).r(FUNC(xavix_soc_device_base::lightgun_r));
	map(0x7b18, 0x7b1b).r(FUNC(xavix_soc_device_base::lightgun2_r));

	// Sound registers
	map(0x7400, 0x75ff).m(m_sound, FUNC(xavix_sound_device::map));

	// External-bus control
	map(0x7900, 0x7900).rw(FUNC(xavix_soc_device_base::rom_access_ctrl_r), FUNC(xavix_soc_device_base::rom_access_ctrl_w));
	map(0x7901, 0x7901).rw(FUNC(xavix_soc_device_base::ram_access_ctrl_r), FUNC(xavix_soc_device_base::ram_access_ctrl_w));
	map(0x7902, 0x7902).rw(FUNC(xavix_soc_device_base::external_map_ctrl_r), FUNC(xavix_soc_device_base::external_map_ctrl_w));

	// General DMA
	map(0x7980, 0x7988).m(m_dma, FUNC(xavix_dma_device::map));

	// General-purpose I/O and event interrupts
	map(0x7a00, 0x7a01).rw(FUNC(xavix_soc_device_base::io_data_r), FUNC(xavix_soc_device_base::io_data_w));
	map(0x7a02, 0x7a03).rw(m_io, FUNC(xavix_io_device::direction_r), FUNC(xavix_io_device::direction_w));
	map(0x7a80, 0x7a81).m(m_io, FUNC(xavix_io_device::event_map));

	// Analogue input ports 0-3 (mouse/trackball in some systems)
	map(0x7b00, 0x7b11).m(m_anport, FUNC(xavix_anport_device::map));

	// Analogue-to-digital converter
	map(0x7b80, 0x7b84).m(m_adc, FUNC(xavix_adc_device::map));

	// Sleep control
	map(0x7b83, 0x7b83).rw(FUNC(xavix_soc_device_base::sleep_ctrl_r), FUNC(xavix_soc_device_base::sleep_ctrl_w));

	// General timer
	map(0x7c00, 0x7c04).m(m_timer, FUNC(xavix_timer_device::map));

	// Arithmetic registers
	map(0x7ff0, 0x7ff6).m(m_math, FUNC(xavix_math_device::map));

	// Power control
	map(0x7ff8, 0x7ff8).rw(FUNC(xavix_soc_device_base::power_status_r), FUNC(xavix_soc_device_base::power_ctrl_w));

	// Interrupt sources and vectors
	map(0x7ff9, 0x7fff).m(m_intc, FUNC(xavix_intc_device::map));

	// Version and watchdog service
	map(0x7ffd, 0x7ffd).rw(FUNC(xavix_soc_device_base::version_r), FUNC(xavix_soc_device_base::watchdog_reset_w));
}

template <typename Bus>
void xavix_soc_bus_device_base<Bus>::xavix_lowbus_map(address_map &map)
{
	common_lowbus_map(map);

	// Internal- and external-bus arbitration
	map(0x7800, 0x7888).m(m_bus, FUNC(xavix_bus_device_base::map));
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
	XAVIX_BUS(config, m_bus, DERIVED_CLOCK(1, 1));
	XAVIX(config, m_maincpu, DERIVED_CLOCK(1, xavix_device::CLOCK_DIVIDER));
	m_maincpu->set_bus_read_callback(*this, FUNC(xavix_soc_device::cpu_bus_read));
	XAVIX_VIDEO(config, m_video, DERIVED_CLOCK(1, 1));
	m_video->set_tilemap_enable_callback(m_bus, FUNC(xavix_bus_device::update_bus_demand));
	m_maincpu->write_wait_callback().set(m_bus, FUNC(xavix_bus_device::cpu_wait_r));
	m_maincpu->set_bus_write_callback(*this, FUNC(xavix_soc_device::cpu_bus_write));
	m_maincpu->set_addrmap(AS_PROGRAM, *this, &xavix_soc_device::legacy_program_map);
	m_maincpu->set_addrmap(xavix_device::AS_LOW_BUS, *this, &xavix_soc_device::xavix_lowbus_map);
	configure_common(config, xavix_generation::ORIGINAL);
	m_bus->set_clients(m_video, m_sound, m_dma);
	m_video->sprite_dma_source_callback().set([this] (offs_t offset) -> u8
	{
		m_bus->sprite_access();
		return m_lowbus.read_byte(offset);
	});

	// Bus waits can leave the next CPU access partway through a cycle.
	m_timer->access_phase_callback().set(m_maincpu, FUNC(xavix_device::bus_phase));
	m_adc->access_phase_callback().set(m_maincpu, FUNC(xavix_device::bus_phase));
	m_adc->wait_callback().set(m_bus, FUNC(xavix_bus_device::cpu_wait_r));
	m_math->access_clock_callback().set([this] () { return rounded_master_clocks(*this, machine().time()) + m_maincpu->bus_phase(); });
	m_math->open_bus_callback().set([this] () { return m_cpu_data; });
	m_intc->set_source_update_callback(m_adc, FUNC(xavix_adc_device::synchronize_result));
	m_intc->open_bus_callback().set([this] () { return m_cpu_data; });
	m_sound->sample_read_callback().set(FUNC(xavix_soc_device::sound_data_r));
	m_bus->graphics_read_callback().set(*this, FUNC(xavix_soc_device::read_external_data));
	m_bus->cpu_phase_callback().set(m_maincpu, FUNC(xavix_device::bus_phase));
	m_bus->external_access_clocks_callback().set(FUNC(xavix_soc_device::external_access_clocks));
	m_dma->set_read_clocks_callback(m_bus, FUNC(xavix_bus_device::dma_read_clocks));
	m_dma->completion_clocks_callback().set(m_bus, FUNC(xavix_bus_device::dma_completion_clocks));
	m_dma->source_read_callback().set(FUNC(xavix_soc_device::dma_source_r));
	m_dma->destination_write_callback().set([this] (offs_t address, u8 data)
	{
		// On original XaviX, DMA writes leave the arithmetic registers unchanged.
		if (address < 0x7ff0 || address > 0x7ff6)
			m_maincpu->write_banked_data_raw(address, data);
	});
}

void xavix2000_soc_device::device_add_mconfig(machine_config &config)
{
	XAVIX2000_BUS(config, m_bus, DERIVED_CLOCK(1, 1));
	XAVIX2000(config, m_maincpu, DERIVED_CLOCK(1, xavix2000_device::CLOCK_DIVIDER));
	m_maincpu->set_bus_read_callback(*this, FUNC(xavix2000_soc_device::cpu_bus_read));
	XAVIX2000_VIDEO(config, m_video, DERIVED_CLOCK(1, 1));
	m_maincpu->set_addrmap(AS_PROGRAM, *this, &xavix2000_soc_device::legacy_program_map);
	m_maincpu->set_addrmap(xavix_device::AS_LOW_BUS, *this, &xavix2000_soc_device::xavix_lowbus_map);
	configure_common(config, xavix_generation::XAVIX_2000);
	m_video->sprite_dma_source_callback().set([this] (offs_t offset) -> u8 { return m_lowbus.read_byte(offset); });
	m_sound->sample_read_callback().set(*this, FUNC(xavix_soc_device_base::read_banked_data_bypass));
	m_dma->source_read_callback().set(*this, FUNC(xavix_soc_device_base::read_banked_data_bypass));
	m_dma->destination_write_callback().set([this] (offs_t address, u8 data) { m_maincpu->write_banked_data_raw(address, data); });
}

void superxavix_soc_device::device_add_mconfig(machine_config &config)
{
	SUPERXAVIX_BUS(config, m_bus, DERIVED_CLOCK(1, 1));
	superxavix_device &cpu(SUPERXAVIX(config, m_maincpu, DERIVED_CLOCK(1, 1)));
	superxavix_video_device &video(SUPERXAVIX_VIDEO(config, m_video, DERIVED_CLOCK(1, 1)));
	cpu.set_addrmap(AS_PROGRAM, *this, &superxavix_soc_device::program_map);
	cpu.set_addrmap(xavix_device::AS_LOW_BUS, *this, &superxavix_soc_device::superxavix_lowbus_map);
	configure_common(config, xavix_generation::SUPER_XAVIX);
	video.sprite_dma_source_callback().set([this] (offs_t offset) -> u8 { return m_lowbus.read_byte(offset); });
	for (u32 channel = 0; channel < 4; ++channel)
		m_anport->set_counter_saturation(channel);
	m_sound->sample_read_callback().set(*this, FUNC(xavix_soc_device_base::read_banked_data_bypass));
	// General DMA always drives the external source address, including page zero.
	m_dma->source_read_callback().set([this] (offs_t address) { return read_external_data(address); });
	m_dma->destination_write_callback().set([this] (offs_t address, u8 data) { m_maincpu->space(xavix_device::AS_LOW_BUS).write_byte(address, data); });

	SUPERXAVIX_PIO(config, m_pio);
	SUPERXAVIX_PLOTTER(config, m_plotter);
	m_plotter->internal_read_callback().set([this] (offs_t address) { return m_maincpu->space(xavix_device::AS_LOW_BUS).read_byte(address); });
	m_plotter->internal_write_callback().set([this] (offs_t address, u8 data) { m_maincpu->space(xavix_device::AS_LOW_BUS).write_byte(address, data); });
	m_plotter->set_bus_request_callback(m_bus, FUNC(superxavix_bus_device::schedule_bus));
	m_bus->set_clients(m_video, m_sound, m_dma, m_plotter);
	cpu.set_slice_start_callback(*this, FUNC(superxavix_soc_device::slice_start));
	cpu.set_internal_update_callback(*this, FUNC(superxavix_soc_device::internal_update));
	cpu.set_slice_end_callback(*this, FUNC(superxavix_soc_device::slice_end));
	m_bus->set_update_callback(*this, FUNC(superxavix_soc_device::request_update));
	m_sound->set_update_callback(*this, FUNC(superxavix_soc_device::request_update));
	m_bus->set_clock_callback(*this, FUNC(superxavix_soc_device::peripheral_clock));
	m_sound->set_clock_callback(*this, FUNC(superxavix_soc_device::peripheral_clock));
	m_adc->set_update_callback(*this, FUNC(superxavix_soc_device::request_update));
	m_pio->legacy_input_callback().set(m_io, FUNC(xavix_io_device::external_input_r));
	m_pio->legacy_output_callback().set(m_io, FUNC(xavix_io_device::external_output_w));
	cpu.set_memory_control_callback(*this, FUNC(superxavix_soc_device::memory_control_r));
	cpu.set_drc_ram(m_mainram);
	cpu.set_internal_grant_callback(m_bus, FUNC(superxavix_bus_device::cpu_internal_grant));
	cpu.set_internal_block_grant_callback(m_bus, FUNC(superxavix_bus_device::cpu_internal_block_grant));
	cpu.set_external_grant_callback(m_bus, FUNC(superxavix_bus_device::cpu_external_grant));
	cpu.set_burst_clocks_callback(m_bus, FUNC(superxavix_bus_device::cpu_burst_clocks));
	m_sound->set_bus_request_callback(m_bus, FUNC(superxavix_bus_device::sound_request));
	m_bus->set_memory_control_callback(*this, FUNC(superxavix_soc_device::memory_control_r));
	video.set_sprite_request_callback(m_bus, FUNC(superxavix_bus_device::sprite_request));
	m_dma->set_bus_request_callback(m_bus, FUNC(superxavix_bus_device::dma_request));
}

void xavix_soc_device_base::configure_common(machine_config &config, xavix_generation generation)
{
	m_maincpu->set_addrmap(xavix_device::AS_EXTERNAL_BUS, *this, &xavix_soc_device_base::xavix_extbus_map);

	XAVIX_INTC(config, m_intc, DERIVED_CLOCK(1, 1), generation);
	m_intc->irq_callback().set_inputline(m_maincpu, xavix_device::IRQ_LINE);
	m_maincpu->set_interrupt_vector_callback(m_intc, FUNC(xavix_intc_device::interrupt_vector_r));

	m_video->irq_callback().set(m_intc, FUNC(xavix_intc_device::irq_w<xavix_intc_device::IRQ_VIDEO>));
	m_video->set_video_read_callback(*this, FUNC(xavix_soc_device_base::read_banked_data_bypass));
	m_video->nmi_callback().set_inputline(m_maincpu, INPUT_LINE_NMI);

	configure_io(config);
	m_io->irq_callback().set(m_intc, FUNC(xavix_intc_device::irq_w<xavix_intc_device::IRQ_IO>));

	XAVIX_ADC(config, m_adc, DERIVED_CLOCK(1, 1), generation);
	m_adc->irq_callback().set(m_intc, FUNC(xavix_intc_device::irq_w<xavix_intc_device::IRQ_ADC>));

	XAVIX_ANPORT(config, m_anport);

	XAVIX_MATH(config, m_math, 0, generation);

	XAVIX_TIMER(config, m_timer, DERIVED_CLOCK(1, 1), generation);
	m_timer->set_irq_callback(m_intc, FUNC(xavix_intc_device::timer_irq_w));

	XAVIX_DMA(config, m_dma, DERIVED_CLOCK(1, 1), generation);
	m_dma->irq_callback().set(m_intc, FUNC(xavix_intc_device::irq_w<xavix_intc_device::IRQ_DMA>));

	XAVIX_SOUND(config, m_sound, DERIVED_CLOCK(1, 1), generation);
	m_sound->set_addrmap(AS_PROGRAM, address_map_constructor(
		[this] (address_map &map) { map(0x0000, 0x3fff).ram().share(m_mainram); },
		"sound_descriptors"));
	m_sound->set_host_space(m_maincpu, xavix_device::AS_LOW_BUS);
	m_sound->irq_callback().set(m_intc, FUNC(xavix_intc_device::irq_w<xavix_intc_device::IRQ_SOUND>));
	m_sound->add_route(0, *this, 1.0, 0);
	m_sound->add_route(1, *this, 1.0, 1);
}

void xavix_soc_device_base::configure_io(machine_config &config)
{
	XAVIX_IO(config, m_io);
}

void superxavix_soc_device::configure_io(machine_config &config)
{
	SUPERXAVIX_IO(config, m_io).set_pio(m_pio);
}

void xavix_soc_device_base::set_data_address_mask(u32 mask)
{
	m_maincpu.lookup()->set_data_address_mask(mask);
}

void xavix_soc_device_base::device_start()
{
	m_maincpu->space(xavix_device::AS_LOW_BUS).specific(m_lowbus);
	m_maincpu->space(AS_PROGRAM).specific(m_program);
	m_maincpu->space(xavix_device::AS_EXTERNAL_BUS).specific(m_external);
	m_external_code_read_cb.resolve_safe(0xff);
	m_external_data_read_cb.resolve_safe(0xff);

	init_mainram();

	m_power_off_cb.resolve_safe();
	m_watchdog_timer = timer_alloc(FUNC(xavix_soc_device_base::watchdog_expired), this);

	save_item(NAME(m_rom_access_ctrl));
	save_item(NAME(m_ram_access_ctrl));
	save_item(NAME(m_external_map_ctrl));
	save_item(NAME(m_sleep_ctrl));
	save_item(NAME(m_power_ctrl));
	save_item(NAME(m_watchdog_port_mode));
	save_item(NAME(m_watchdog_count));
	save_item(NAME(m_watchdog_time));
	save_item(NAME(m_watchdog_last_expiry));
}

void xavix_soc_device::device_start()
{
	xavix_soc_device_base::device_start();
	save_item(NAME(m_external_data));
	save_item(NAME(m_cpu_data));
}

void superxavix_soc_device::device_start()
{
	xavix_soc_device_base::device_start();
	m_wakeup = timer_alloc(FUNC(superxavix_soc_device::peripheral_wakeup), this);
	if (machine().debug_flags & DEBUG_FLAG_ENABLED)
		m_local_scheduling = false;
	save_item(NAME(m_order));
	save_item(NAME(m_external_region_access_ctrl));
	save_item(NAME(m_instruction_burst_ctrl));
	save_item(NAME(m_output_clock_regs));
}

void xavix_soc_device_base::init_mainram()
{
	std::ranges::generate(m_mainram, [this] () { return u8(machine().rand()); });
}

void xavix_soc_device::init_mainram()
{
	// The bias alternates every 32 bytes. tak_hamr seeds its title background
	// from RAM. Zero-filled RAM gives rad_crdn/rad_crdnp a false Continue option.
	xavix_ram_initializer const ram(machine());
	for (u32 offset = 0; offset < m_mainram.length(); ++offset)
		m_mainram[offset] = ram.byte(BIT(offset, 5) ? 34 : 57);
}

void xavix_soc_device_base::device_reset()
{
	m_rom_access_ctrl = 0;
	m_ram_access_ctrl = 0;
	m_external_map_ctrl = 0;
	m_sleep_ctrl = 0;
	m_power_ctrl = 0;
	m_watchdog_port_mode = true;
	m_watchdog_count = 0;
	m_watchdog_time = machine().time();
	m_watchdog_last_expiry = attotime::never;
	schedule_watchdog();
	refresh_external_bus_ctrl();
}

void xavix_soc_device::device_reset()
{
	m_external_data = 0xff;
	m_cpu_data = 0;
	xavix_soc_device_base::device_reset();
}

void superxavix_soc_device::device_reset()
{
	xavix_soc_device_base::device_reset();
	std::ranges::fill(m_external_region_access_ctrl, 0);
	m_instruction_burst_ctrl = 0;
	m_output_clock_regs.fill(0);
}

//-------------------------------------------------
//  SuperXaviX peripheral clocks
//-------------------------------------------------

u64 superxavix_soc_device::peripheral_clock(device_t const &source) const
{
	if (source.clock() == clock())
	{
		if (m_dispatch_clock != ~u64(0))
			return m_dispatch_clock;
		u64 const now = downcast<superxavix_device &>(*m_maincpu).execution_clock();
		if (now != ~u64(0))
			return now;
	}
	return rounded_master_clocks(source, machine().time());
}

u64 superxavix_soc_device::shared_clock() const
{
	if (!m_local_scheduling || m_maincpu->clock() != clock() || m_bus->clock() != clock()
			|| m_sound->clock() != clock() || m_adc->clock() != clock())
		return ~u64(0);

	// A clock change can leave the CPU partway through a peripheral cycle.
	u64 const now = rounded_master_clocks(*this, machine().time());
	return m_maincpu->local_time() <= clocks_to_attotime(now) ? now : ~u64(0);
}

auto superxavix_soc_device::next_update() const -> pending_update
{
	// Order requests at the same master clock by their issue sequence.
	auto const bus = m_bus->next_update();
	auto const sound = m_sound->next_update();
	auto const adc = m_adc->next_update();
	if (bus <= sound && bus <= adc)
		return { bus.first, peripheral::BUS };
	if (sound <= adc)
		return { sound.first, peripheral::SOUND };
	return { adc.first, peripheral::ADC };
}

bool superxavix_soc_device::slice_start(u64 &start, u64 &deadline)
{
	// On multi-CPU boards MAME orders all events, including GPIO handshakes.
	if (!m_local_scheduling)
		return true;

	start = shared_clock();
	if (start == ~u64(0))
		return false;

	if (machine().scheduler().first_timer() == m_wakeup)
		m_wakeup->enable(false);
	deadline = next_update().clock;
	return true;
}

void superxavix_soc_device::slice_end(u64 now)
{
	u64 next = next_update().clock;
	if (next <= now && (!m_wakeup->enabled() || m_wakeup->expire() > m_maincpu->local_time()))
		next = internal_update(now);

	// Keep the peripherals running when the CPU stops or a scheduler
	// callback can suspend it before the next clock.
	if (m_maincpu->suspended() || machine().scheduler().first_timer()->expire() < m_maincpu->local_time() + m_maincpu->cycles_to_attotime(1))
		schedule_wakeup(next);
}

// A zero return leaves this event to the MAME scheduler. Requests on the
// slice boundary must stay ordered with other devices on the same edge.
u64 superxavix_soc_device::request_update(u64 when)
{
	auto &cpu = downcast<superxavix_device &>(*m_maincpu);
	if (u64 const end = cpu.slice_end())
	{
		if (when == end)
			return 0;
		if (m_dispatch_clock == ~u64(0))
			cpu.request_update(when);
	}
	else
	{
		if (shared_clock() == ~u64(0))
			return 0;
		if (m_dispatch_clock == ~u64(0))
			schedule_wakeup(std::min(when, next_update().clock));
	}
	return ++m_order;
}

u64 superxavix_soc_device::internal_update(u64 now)
{
	// A sound request can advance a bus grant. Select again after each update.
	for (;;)
	{
		auto const next = next_update();
		if (next.clock > now)
		{
			m_dispatch_clock = ~u64(0);
			return next.clock;
		}

		m_dispatch_clock = next.clock;
		switch (next.source)
		{
		case peripheral::BUS:
			m_bus->internal_update(m_dispatch_clock);
			break;
		case peripheral::SOUND:
			m_sound->internal_update(peripheral_clock(*m_sound));
			break;
		case peripheral::ADC:
			m_adc->internal_update(peripheral_clock(*m_adc));
			break;
		}
	}
}

void superxavix_soc_device::schedule_wakeup(u64 when)
{
	if (when != ~u64(0))
	{
		attotime const expire = clocks_to_attotime(when);
		if (!m_wakeup->enabled() || m_wakeup->expire() != expire)
			m_wakeup->adjust(expire - machine().time());
	}
}

TIMER_CALLBACK_MEMBER(superxavix_soc_device::peripheral_wakeup)
{
	schedule_wakeup(internal_update(rounded_master_clocks(*this, machine().time())));
}

//-------------------------------------------------
//  Board Interfaces
//-------------------------------------------------

void xavix_soc_device_base::reset_w(int state)
{
	machine().scheduler().synchronize(timer_expired_delegate(FUNC(xavix_soc_device_base::reset_changed), this), state);
}

void xavix_soc_device_base::cpu_reset_w(int state)
{
	m_maincpu->set_input_line(INPUT_LINE_RESET, state);
}

TIMER_CALLBACK_MEMBER(xavix_soc_device_base::reset_changed)
{
	// Restore reset values on release after clocks have advanced with the CPU held.
	reset();

	m_maincpu->set_input_line(INPUT_LINE_RESET, param ? ASSERT_LINE : CLEAR_LINE);
}

u8 xavix_soc_device_base::code_r(offs_t address)
{
	return xavix_bus_timing::external_access(address) ? m_external_code_read_cb(address & 0x7fffff) : m_lowbus.read_byte(address & 0x7fff);
}

u8 xavix_soc_device_base::legacy_code_r(offs_t address)
{
	u32 const offset = address & 0x7fff;
	if (!xavix_bus_timing::external_access(address) && offset < m_mainram.length())
	{
		if (m_program_ram_dirty)
			check_program_ram();
		if (m_program_ram)
			return m_program_ram[offset];
	}
	return code_r(address);
}

void xavix_soc_device_base::check_program_ram()
{
	// Mapping notifications precede the change. Resolve the RAM pointer when
	// the new map is first used, and keep mapped reads for RAM with read taps.
	address_space &lowbus = m_maincpu->space(xavix_device::AS_LOW_BUS);
	if (!m_lowbus_change)
	{
		m_lowbus_change = lowbus.add_change_notifier([this] (read_or_write mode)
		{
			if (mode != read_or_write::WRITE)
				m_program_ram_dirty = true;
		});
	}
	u8 const *const ram = m_mainram.target();
	m_program_ram_dirty = false;
	for (u32 offset = 0; offset < m_mainram.length(); ++offset)
	{
		if (lowbus.get_read_ptr(offset) != ram + offset)
		{
			m_program_ram = nullptr;
			return;
		}
	}
	m_program_ram = ram;
}

u8 xavix_soc_device_base::external_bus_data()
{
	return 0xff;
}

u8 xavix_soc_device::external_bus_data()
{
	// The unselected cartridge window is in area B. Sound reads
	// already reserve their own bus time at the sample clock.
	u8 const clocks = m_reading_sound ? 0 : xavix_bus_timing::from_access_code(ram_access_ctrl_r()).access_clocks();
	return m_bus->undriven_r(m_external_data, clocks);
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
	u8 const clocks = xavix_bus_timing::clocks_with_turnaround(external_access_clocks(address));
	if (clocks)
		return sample_external_data(clocks, read_external_data(address));

	// Low-bus sources sample the external data bus, even when the CPU
	// would read internal RAM or the arithmetic registers.
	return m_bus->sample_external_r(m_external_data);
}

void xavix_soc_device_base::program_ram_w(offs_t offset, u8 data)
{
	// Program-space writes share RAM without generating a low-bus transaction.
	m_mainram[offset] = data;
}

u8 xavix_soc_device_base::read_banked_data_bypass(u32 address)
{
	// Code sees the 23-bit external address; data retains board-specific bank qualifiers.
	return xavix_bus_timing::external_access(address) ? m_external_data_read_cb(address) : read_low_bus_bypass(address);
}

u8 xavix_soc_device_base::read_low_bus_bypass(u32 address)
{
	address &= 0x7fff;
	return address < m_mainram.length() ? m_mainram[address] : m_video->read_low_bus_bypass(address);
}

u8 xavix_soc_device_base::lightgun_r(offs_t offset)
{
	return m_lightgun_read_cb(offset);
}

u8 xavix_soc_device_base::lightgun2_r(offs_t offset)
{
	return m_lightgun_read_cb(offset + 4);
}

u32 xavix_soc_device_base::screen_update(screen_device &screen, bitmap_rgb32 &bitmap, const rectangle &cliprect)
{
	// Drawing can read mapped peripherals. Only emulated bus activity may change their state.
	auto const dis = machine().disable_side_effects();
	return m_video->screen_update(screen, bitmap, cliprect);
}

//-------------------------------------------------
//  Memory Access Control
//-------------------------------------------------

u8 xavix_soc_device_base::external_select_bit() const
{
	return xavix_bus_timing::region_select_bit(m_external_map_ctrl);
}

u8 xavix_soc_device_base::external_access_clocks(offs_t address)
{
	if (!xavix_bus_timing::external_access(address))
		return 0;

	// TODO: Investigate loss of video after a read at setting 1 on original XaviX.
	u8 const region = BIT(address, external_select_bit());
	return xavix_bus_timing::from_access_code(region ? m_ram_access_ctrl : m_rom_access_ctrl).access_clocks();
}

u8 xavix_soc_device_base::rom_access_ctrl_r()
{
	// Original XaviX reads back only the timing bits. Keep the full writes
	// for cartridges that use bit 3 of $7901 to select the EEPROM.
	return type() == XAVIX_SOC ? m_rom_access_ctrl & 0x07 : m_rom_access_ctrl;
}

void xavix_soc_device_base::rom_access_ctrl_w(u8 data)
{
	LOG("%s: rom_access_ctrl_w %02x\n", machine().describe_context(), data);
	m_rom_access_ctrl = data;
	m_external_bus_ctrl_cb(0, data);
}

u8 xavix_soc_device_base::ram_access_ctrl_r()
{
	return type() == XAVIX_SOC ? m_ram_access_ctrl & 0x07 : m_ram_access_ctrl;
}

void xavix_soc_device_base::ram_access_ctrl_w(u8 data)
{
	// TODO: Measure XaviX2000 writes on hardware. With $7901 = $05, repeating STAPB to area B
	// and two NOPs from internal RAM takes 12 master clocks per sequence if the CPU can
	// continue during the write, or 15 if it waits for completion.
	LOG("%s: ram_access_ctrl_w %02x\n", machine().describe_context(), data);
	m_ram_access_ctrl = data;
	m_external_bus_ctrl_cb(1, data);
}

u8 xavix_soc_device_base::external_map_ctrl_r()
{
	return m_external_map_ctrl;
}

void xavix_soc_device_base::external_map_ctrl_w(u8 data)
{
	// Popira and Taiko de Popira cartridges use this bank to select between ROM and other peripherals for data-bus accesses.
	LOG("%s: external_map_ctrl_w %02x\n", machine().describe_context(), data);
	m_external_map_ctrl = data;
	m_external_bus_ctrl_cb(2, data);
}

void xavix_soc_device_base::refresh_external_bus_ctrl()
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
	m_reading_sound = true;
	u8 const data = read_banked_data_bypass(address);
	m_reading_sound = false;
	if (xavix_bus_timing::external_access(address))
		m_bus->sound_read(address, data);
	return data;
}

u8 xavix_soc_device::cpu_bus_read(u32 address, u8 &data)
{
	u8 const access = external_access_clocks(address);
	u8 const clocks = xavix_bus_timing::clocks_with_turnaround(access);
	if (clocks)
	{
		if (m_dma->active())
			m_bus->before_cpu_access(clocks);
		data = sample_external_data(clocks, data);
	}
	else if ((u16(address) >= 0x6000) && (u16(address) < 0x6ffc))
	{
		m_video->observe_bus_read(u16(address), data);
	}

	// Undriven register bits retain the preceding CPU byte, including the
	// dummy read during an indexed page crossing.
	m_cpu_data = data;
	return m_bus->cpu_access(access, !access && m_bus->cpu_wait_r());
}

u8 xavix2000_soc_device::cpu_bus_read(u32 address, u8 &)
{
	// XaviX2000 timing is still inferred from SuperXaviX.
	u8 const clocks = external_access_clocks(address);
	return clocks > xavix2000_device::CLOCK_DIVIDER ? clocks - xavix2000_device::CLOCK_DIVIDER : 0;
}

u8 xavix_soc_device::cpu_bus_write(u32 address, u8 data, bool wait)
{
	u8 const access = external_access_clocks(address);
	if (access)
	{
		if (m_dma->active())
			m_bus->before_cpu_access(xavix_bus_timing::clocks_with_turnaround(access));
		// An external write drives the byte sampled by the next four-clock read.
		m_external_data = data;
	}
	m_cpu_data = data;
	return m_bus->cpu_access(access, wait);
}

//-------------------------------------------------
//  Power and System Status
//-------------------------------------------------

u8 xavix_soc_device_base::sleep_ctrl_r()
{
	return m_sleep_ctrl;
}

void xavix_soc_device_base::sleep_ctrl_w(u8 data)
{
	// Bit 0 enables sleep. The low two bits at 0x7b82 choose master-clock
	// divisors 96, 768, 6144 or 49152.
	// No dumped software has been observed accessing this register.
	// TODO: Implement clock switching, wake sources and state retention.
	LOGMASKED(LOG_IO, "%s: sleep_ctrl_w %02x\n", machine().describe_context(), data);
	m_sleep_ctrl = data & 0x01;
}

u8 xavix_soc_device_base::power_status_r()
{
	// Software debounces bit 7 and acts on its active-high to inactive transition.
	return (m_power_read_cb() & 0x80) | m_power_ctrl | (m_watchdog_port_mode ? 0x20 : 0);
}

void xavix_soc_device_base::power_ctrl_w(u8 data)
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

u8 xavix_soc_device_base::version_r()
{
	// Software uses this to select generation-dependent peripheral paths.
	// Currently returns 0x10 for XaviX/XaviX2000 and 0x20 for SuperXaviX.
	// maxheart also checks 0x21/0x22; anpanmdx accepts the 0x20-0x23 range.
	// hikara checks 0x7f. On one original XaviX, direct reads of $7ffd
	// and $7ff8 returned 0x7f, but a page crossing could expose the
	// preceding bus byte. The physical chip revisions remain unconfirmed.
	return 0x10;
}

u8 superxavix_soc_device::version_r()
{
	return 0x20;
}

//-------------------------------------------------
//  Watchdog
//-------------------------------------------------

u8 xavix_soc_device_base::io_data_r(offs_t offset)
{
	u8 const data = m_io->data_r(offset);
	if (m_watchdog_port_mode && !machine().side_effects_disabled())
		service_watchdog();
	return data;
}

void xavix_soc_device_base::io_data_w(offs_t offset, u8 data)
{
	if (m_watchdog_port_mode && !machine().side_effects_disabled())
		service_watchdog();
	m_io->data_w(offset, data);
}

void xavix_soc_device_base::watchdog_reset_w(u8 data)
{
	service_watchdog();
	m_watchdog_port_mode = false;
}

void xavix_soc_device_base::synchronize_watchdog()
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

void xavix_soc_device_base::schedule_watchdog()
{
	if (clock())
		m_watchdog_timer->adjust(m_watchdog_time + attotime::from_ticks(0x1000000 - m_watchdog_count, clock()) - machine().time());
	else
		m_watchdog_timer->enable(false);
}

void xavix_soc_device_base::service_watchdog()
{
	synchronize_watchdog();
	m_watchdog_count = 0;
	schedule_watchdog();
}

TIMER_CALLBACK_MEMBER(xavix_soc_device_base::watchdog_expired)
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

u8 superxavix_soc_device::memory_control_r(offs_t offset)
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
	return xavix_bus_timing(m_external_region_access_ctrl[Region]).access_code();
}

template <u32 Region>
void superxavix_soc_device::external_legacy_access_ctrl_w(u8 data)
{
	// The byte-access aliases clear the bus-width and page-access settings.
	m_external_region_access_ctrl[Region] = xavix_bus_timing::from_access_code(data).raw_control();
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
