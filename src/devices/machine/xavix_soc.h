// license:BSD-3-Clause
// copyright-holders:David Haywood, MagikalUnicorn

#ifndef MAME_MACHINE_XAVIX_SOC_H
#define MAME_MACHINE_XAVIX_SOC_H

#pragma once

#include "xavix_adc.h"
#include "xavix_anport.h"
#include "xavix_generation.h"
#include "xavix_io.h"
#include "xavix_pio.h"
#include "xavix_plotter.h"
#include "xavix_video.h"

#include <array>
#include <span>
#include <string>
#include <utility>

class superxavix_bus_device;
class xavix_bus_device;
class xavix2000_bus_device;
class xavix_device;
class xavix_dma_device;
class xavix_intc_device;
class xavix_math_device;
class xavix_sound_device;
class xavix_timer_device;

class xavix_soc_device_base : public device_t, public device_mixer_interface
{
public:
	enum class system_readback : u8 { REGISTERS, OPEN_BUS };

	template <typename T, typename U> void set_external_map(T &object, void (U::*map)(address_map &))
	{
		m_external_map_device = &object;
		m_external_map = address_map_constructor(map, object.tag(), &downcast<U &>(object));
	}
	template <typename T> void set_screen(T &&tag) { m_video.lookup()->set_screen(std::forward<T>(tag)); }
	template <typename T> void set_palette(T &&tag) { m_video.lookup()->set_palette(std::forward<T>(tag)); }
	template <typename T> void set_gfx_region(T &&tag) { m_video.lookup()->set_gfx_region(std::forward<T>(tag)); }
	void set_video_standard(xavix_video_device::video_standard standard) { m_video.lookup()->set_video_standard(standard); }
	void set_data_address_mask(u32 mask) ATTR_COLD;
	virtual void set_system_readback(system_readback mode) ATTR_COLD;
	virtual u8 external_select_bit() const = 0;
	virtual u8 external_bus_data();
	template <typename... T> void set_external_code_read_callback(T &&... args) { m_external_code_read_cb.set(std::forward<T>(args)...); }
	template <typename... T> void set_external_data_read_callback(T &&... args) { m_external_data_read_cb.set(std::forward<T>(args)...); }
	void use_mapped_code() { m_external_code_read_cb.set(*this, FUNC(xavix_soc_device_base::external_r)); }

	template <u32 Port> auto io_input_callback() { return m_io.lookup()->input_callback<Port>(); }
	template <u32 Port> auto io_output_callback() { return m_io.lookup()->output_callback<Port>(); }
	template <u32 Channel> auto adc_input_callback() { return m_adc.lookup()->input_callback<Channel>(); }
	template <u32 Port> auto anport_input_callback() { return m_anport.lookup()->input_callback<Port>(); }
	void set_adc_audio_channel(u8 channel) { m_adc.lookup()->set_audio_channel(channel); }
	void set_adc_audio_input(u32 input, u8 channel) { m_adc.lookup()->set_audio_input(input, channel); }
	void add_adc_route(device_sound_interface &source, u32 output, double gain, u32 input = 0) { source.add_route(output, *m_adc.lookup(), gain, input); }
	void set_anport_counter_mode(u32 port) { m_anport.lookup()->set_counter_mode(port); }
	void set_anport_counter_saturation(u32 port) { m_anport.lookup()->set_counter_saturation(port); }

	auto lightgun_read_callback() { return m_lightgun_read_cb.bind(); }
	auto power_read_callback() { return m_power_read_cb.bind(); }
	template <typename... T> void set_power_off_callback(T &&... args) { m_power_off_cb.set(std::forward<T>(args)...); }
	auto external_bus_ctrl_callback() { return m_external_bus_ctrl_cb.bind(); }
	template <typename... T> void set_video_read_callback(T &&... args) { m_video.lookup()->set_video_read_callback(std::forward<T>(args)...); }
	auto raster_vblank_callback() { return m_video.lookup()->vblank_callback(); }

	template <u32 Event> void trigger_io_event() { m_io->trigger_event<Event>(); }
	template <u32 Port> u8 io_direction() const { return m_io->direction<Port>(); }
	template <u32 Port> u8 io_data_latch() { return m_io->data_latch<Port>(); }
	std::span<u8> backup_ram() { return { m_mainram.end() - BACKUP_RAM_SIZE, BACKUP_RAM_SIZE }; }
	u8 read_banked_data_bypass(u32 address);
	u8 read_program_byte(offs_t address) { return m_program.read_byte(address); }
	u8 external_r(offs_t address) { return m_external.read_byte(address); }
	void external_w(offs_t address, u8 data) { m_external.write_byte(address, data); }
	void reset_w(int state);
	void cpu_reset_w(int state);
	u32 screen_update(screen_device &screen, bitmap_rgb32 &bitmap, const rectangle &cliprect);

protected:
	xavix_soc_device_base(const machine_config &mconfig, device_type type, const char *tag, device_t *owner, u32 clock);

	// device_t implementation
	virtual void device_add_mconfig(machine_config &config) override ATTR_COLD = 0;
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

	void legacy_program_map(address_map &map) ATTR_COLD;
	void program_map(address_map &map) ATTR_COLD;
	virtual void lowbus_map(address_map &map) ATTR_COLD = 0;
	template <typename Bus> void common_lowbus_map(address_map &map, required_device<Bus> &bus) ATTR_COLD;
	void external_control_changed(offs_t offset, u8 data) { m_external_bus_ctrl_cb(offset, data); }
	u8 read_external_data(offs_t address) { return m_external_data_read_cb(address); }
	void configure_common(machine_config &config, xavix_generation generation) ATTR_COLD;
	virtual void configure_io(machine_config &config) ATTR_COLD;

	required_device<xavix_device> m_maincpu;
	required_device<xavix_intc_device> m_intc;
	required_device<xavix_io_device> m_io;
	required_device<xavix_adc_device> m_adc;
	required_device<xavix_anport_device> m_anport;
	required_device<xavix_math_device> m_math;
	required_device<xavix_sound_device> m_sound;
	required_device<xavix_timer_device> m_timer;
	required_device<xavix_dma_device> m_dma;
	required_device<xavix_video_device> m_video;
	required_shared_ptr<u8> m_mainram;
	memory_access<15, 0, 0, ENDIANNESS_LITTLE>::specific m_lowbus;

private:
	static constexpr u32 BACKUP_RAM_SIZE = 0x1000;

	void extbus_map(address_map &map) ATTR_COLD;
	u8 code_r(offs_t address);
	u8 legacy_code_r(offs_t address);
	void program_ram_w(offs_t offset, u8 data);
	void check_program_ram();
	u8 read_lowbus_bypass(u32 address);
	TIMER_CALLBACK_MEMBER(reset_changed);
	u8 lightgun1_r(offs_t offset);
	u8 lightgun2_r(offs_t offset);
	u8 sleep_ctrl_r();
	void sleep_ctrl_w(u8 data);
	u8 power_status_r();
	void power_ctrl_w(u8 data);
	u8 version_r();
	u8 io_data_r(offs_t offset);
	void io_data_w(offs_t offset, u8 data);
	void watchdog_reset_w(u8 data);
	void service_watchdog();
	void synchronize_watchdog();
	void schedule_watchdog();
	TIMER_CALLBACK_MEMBER(watchdog_expired);

	devcb_read8 m_lightgun_read_cb;
	devcb_read8 m_power_read_cb;
	device_delegate<void ()> m_power_off_cb;
	devcb_write8 m_external_bus_ctrl_cb;
	device_delegate<u8 (offs_t)> m_external_code_read_cb;
	device_delegate<u8 (offs_t)> m_external_data_read_cb;
	memory_access<24, 0, 0, ENDIANNESS_LITTLE>::specific m_program;
	util::notifier_subscription m_lowbus_change;
	u8 const *m_program_ram;
	bool m_program_ram_dirty;
	memory_access<24, 0, 0, ENDIANNESS_LITTLE>::specific m_external;
	device_t *m_external_map_device;
	address_map_constructor m_external_map;

	u8 m_sleep_ctrl;
	u8 m_power_ctrl;
	bool m_watchdog_port_mode;
	u32 m_watchdog_count;
	attotime m_watchdog_time;
	attotime m_watchdog_last_expiry;
	emu_timer *m_watchdog_timer;
};

// XaviX and XaviX2000 share two configurable external memory areas.
template <typename Bus>
class xavix_two_area_soc_device_base : public xavix_soc_device_base
{
public:
	virtual u8 external_select_bit() const override final;

protected:
	xavix_two_area_soc_device_base(const machine_config &mconfig, device_type type, const char *tag, device_t *owner, u32 clock, u8 access_mask);

	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

	virtual void lowbus_map(address_map &map) override ATTR_COLD;

	u8 external_access_clocks(offs_t address);
	u8 area_access_clocks(u8 area) const;

	required_device<Bus> m_bus;

private:
	u8 external_control_r(offs_t offset);
	void external_control_w(offs_t offset, u8 data);

	u8 const m_access_mask;
	std::array<u8, 3> m_external_control;
};

class xavix_soc_device : public xavix_two_area_soc_device_base<xavix_bus_device>
{
public:
	xavix_soc_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock);

	virtual void set_system_readback(system_readback mode) override ATTR_COLD;
	virtual u8 external_bus_data() override;

protected:
	// device_t implementation
	virtual void device_add_mconfig(machine_config &config) override ATTR_COLD;
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

	virtual void lowbus_map(address_map &map) override ATTR_COLD;

private:
	u8 idle_bus_r();
	u8 cpu_open_bus_r();
	u8 sample_external_data(u8 clocks, u8 data);
	u8 dma_source_r(offs_t address);
	u8 sound_data_r(offs_t address);
	u8 cpu_bus_read(u32 address, u8 &data);
	u8 cpu_bus_write(u32 address, u8 data, bool wait);

	system_readback m_system_readback;
	bool m_reading_sound;
	u8 m_external_data;
	u8 m_cpu_data;
};

class xavix2000_soc_device : public xavix_two_area_soc_device_base<xavix2000_bus_device>
{
public:
	xavix2000_soc_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock);

protected:
	// device_t implementation
	virtual void device_add_mconfig(machine_config &config) override ATTR_COLD;

private:
	u8 cpu_bus_read(u32 address, u8 &data);
};

class superxavix_soc_device : public xavix_soc_device_base
{
public:
	superxavix_soc_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock);

	virtual u8 external_select_bit() const override { return 22; }
	void set_local_scheduling(bool enabled) { m_local_scheduling = enabled; }
	template <u32 Port> auto pio_input_callback() { return m_pio.lookup()->input_callback<Port>(); }
	template <u32 Port> auto pio_output_callback() { return m_pio.lookup()->output_callback<Port>(); }
	void set_pio_input_mask(u32 port, u8 mask) { m_pio->set_input_mask(port, mask); }
	void set_pio_legacy_input_mask(u32 port, u8 mask) { m_pio->set_legacy_input_mask(port, mask); }
	template <u32 Port> void set_pio_legacy_output_mask(u8 mask) { m_pio.lookup()->set_legacy_output_mask<Port>(mask); }
	auto plotter_read_callback() { return m_plotter.lookup()->memory_read_callback(); }
	auto plotter_write_callback() { return m_plotter.lookup()->memory_write_callback(); }
	template <typename... T> void set_plotter_flush_callback(T &&... args) { m_plotter.lookup()->set_flush_callback(std::forward<T>(args)...); }
	template <typename... T> void set_graphics_read_callback(T &&... args)
	{ downcast<superxavix_video_device &>(*m_video.lookup()).set_graphics_read_callback(std::forward<T>(args)...); }
	auto graphics_rom_a24_callback() { return downcast<superxavix_video_device &>(*m_video.lookup()).graphics_rom_a24_callback(); }
	template <typename... T> void set_bitmap_read_callback(T &&... args)
	{ downcast<superxavix_video_device &>(*m_video.lookup()).set_bitmap_read_callback(std::forward<T>(args)...); }
	void decode_cartridge_graphics(memory_region &region)
	{ downcast<superxavix_video_device &>(*m_video).decode_cartridge_graphics(region); }

protected:
	// device_t implementation
	virtual void device_add_mconfig(machine_config &config) override ATTR_COLD;
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

	virtual void lowbus_map(address_map &map) override ATTR_COLD;
	virtual void configure_io(machine_config &config) override ATTR_COLD;

private:
	enum class peripheral { BUS, SOUND, ADC };
	struct pending_update
	{
		u64 clock;
		peripheral source;
	};

	u64 peripheral_clock(device_t const &source) const;
	u64 shared_clock() const;
	pending_update next_update() const;
	bool slice_start(u64 &start, u64 &deadline);
	void slice_end(u64 now);
	u64 request_update(u64 when);
	u64 internal_update(u64 now);
	void schedule_wakeup(u64 when);
	TIMER_CALLBACK_MEMBER(peripheral_wakeup);

	u8 version_r();
	u8 memory_control_r(offs_t offset);
	u8 instruction_burst_ctrl_r();
	void instruction_burst_ctrl_w(u8 data);
	template <u32 Region> u8 external_legacy_access_ctrl_r();
	template <u32 Region> void external_legacy_access_ctrl_w(u8 data);
	template <u32 Region> u8 external_region_access_ctrl_r();
	template <u32 Region> void external_region_access_ctrl_w(u8 data);
	u8 output_clock_r(offs_t offset);
	void output_clock_w(offs_t offset, u8 data);

	required_device<superxavix_bus_device> m_bus;
	required_device<superxavix_pio_device> m_pio;
	required_device<superxavix_plotter_device> m_plotter;
	emu_timer *m_wakeup;
	u64 m_order;
	u64 m_dispatch_clock;
	bool m_local_scheduling;

	std::array<u8, 3> m_external_region_access_ctrl;
	u8 m_instruction_burst_ctrl;
	std::array<u8, 2> m_output_clock_regs;
};

DECLARE_DEVICE_TYPE(XAVIX_SOC, xavix_soc_device)
DECLARE_DEVICE_TYPE(XAVIX2000_SOC, xavix2000_soc_device)
DECLARE_DEVICE_TYPE(SUPERXAVIX_SOC, superxavix_soc_device)

#endif // MAME_MACHINE_XAVIX_SOC_H
