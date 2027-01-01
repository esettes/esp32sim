//! Where the S3 mounts the shared link controller (`esp_soc::ble::link_controller`), what gates it
//! and what it costs: nothing until `enable_ble_full`, and then only while it has clock and power.
pub use esp_soc::ble::link_controller::{BleChip, BleLc, BleLcLayout};
use esp_periph::{Device, Dispatch};
use crate::bus::SocBus;
use crate::periph::{Peripherals, CPU_HZ};

pub(crate) const LAYOUT: BleLcLayout = BleLcLayout {
    chip: BleChip::S3,
    half_us_cycles: CPU_HZ / 2_000_000,
    dram_low: crate::bus::DRAM_LOW,
    dram_in_sram: 0x8000,
};

/// The block in `device_set!`.
pub(crate) const BLOCK: u32 = 0x31;
// IDF v5.5.5 soc/esp32s3/register/soc/{syscon,rtc_cntl}_reg.h and hal/esp32s3 clk_gate_ll.h.
const WIFI_CLK_EN: u32 = 0x6002_6014;
const BT_CLOCKS: u32 = 1 << 11 | 1 << 16 | 1 << 17;
const WIFI_RST_EN: u32 = 0x6002_6018;
const BT_RESETS: u32 = 1 << 3 | 1 << 9 | 1 << 10 | 1 << 11 | 1 << 12 | 1 << 13;
const DIG_PWC: u32 = 0x90;
const WIFI_BT_FORCE_PD: u32 = 1 << 17 | 1 << 11;
const DIG_ISO: u32 = 0x94;
const WIFI_BT_FORCE_ISO: u32 = 1 << 28 | 1 << 22;

impl Peripherals {
    /// Mount the link controller, listening to an air with nobody in it.
    pub fn enable_ble_full(&mut self, observe: bool) {
        if !self.ble_lc.enabled() { self.ble_lc.enable(); }
        self.ble_lc.observe(observe);
        self.update_ble_gates();
    }

    /// The block reads 0 in reset, or while its domain is powered down and isolated (measured);
    /// its clock bits are taken from the C3, where they were.
    fn update_ble_gates(&mut self) {
        let syscon = |offset: u32| self.misc.generic.get(&0x26).map_or(0, |block| block.read(offset));
        let in_reset = syscon(WIFI_RST_EN & 0xfff) & BT_RESETS != 0;
        let powered = self.rtc.ram.read(DIG_PWC) & WIFI_BT_FORCE_PD == 0 && self.rtc.ram.read(DIG_ISO) & WIFI_BT_FORCE_ISO == 0;
        let accessible = syscon(WIFI_CLK_EN & 0xfff) & BT_CLOCKS == BT_CLOCKS && !in_reset && powered;
        if in_reset || !powered { self.ble_lc.reset_controller(); }
        self.ble_lc.accessible = accessible;
        self.refresh_optional(BLOCK);
    }
}

impl SocBus {
    /// After a write to the link controller, or to a block that gates it.
    #[cold]
    #[inline(never)]
    pub(crate) fn after_ble_write(&mut self, addr: u32) {
        if !self.periph.ble_lc.enabled() { return; }
        match addr {
            WIFI_CLK_EN | WIFI_RST_EN => self.periph.update_ble_gates(),
            _ if addr & !0xfff == 0x6000_8000 => if matches!(addr & 0xfff, DIG_PWC | DIG_ISO) { self.periph.update_ble_gates(); },
            _ => self.ble_step(),
        }
        self.irq_dirty = true;
    }

    /// Run the scan windows up to now and report what the model does not do.
    #[cold]
    #[inline(never)]
    pub(crate) fn ble_step(&mut self) {
        let before = self.periph.ble_lc.irq_sources();
        self.periph.ble_lc.service(&mut self.sram);
        if self.periph.ble_lc.irq_sources() != before {
            self.periph.refresh_optional(BLOCK);
            self.irq_dirty = true;
        }
        if let Some(what) = self.periph.ble_lc.take_unmodelled() { self.periph.misc.unmodelled("ble-lc", what, "the event is aborted or the register keeps the value"); }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use emu_core::Bus;

    const LC: u32 = 0x6003_1000;

    #[test]
    fn a_strict_run_stops_at_the_block_until_it_is_mounted() {
        let mut m = crate::machine([0; 6]);
        m.bus.periph.misc.strict = true;
        m.bus.periph.write32(LC + 0x204, 1);
        assert!(m.bus.periph.misc.strict_fault.take().is_some());
        m.bus.periph.enable_ble_full(false);
        m.bus.periph.write32(LC + 0x204, 1);
        assert!(m.bus.periph.misc.strict_fault.is_none());
    }

    #[test]
    fn clock_reset_and_power_gate_the_block() {
        let mut m = crate::machine([0; 6]);
        m.bus.periph.enable_ble_full(false);
        let identity = |m: &mut crate::bus::SocBus| m.read32(LC + 4).unwrap();
        for (address, open, shut) in [(WIFI_CLK_EN, 0xffff_ffff, !(1 << 16)), (WIFI_RST_EN, 0, 1 << 9), (0x6000_8090, 0, 1 << 17), (0x6000_8094, 0, 1 << 28)] {
            for (address, value) in [(WIFI_CLK_EN, 0xffff_ffff), (WIFI_RST_EN, 0), (0x6000_8090, 0), (0x6000_8094, 0)] { m.bus.write32(address, value).unwrap(); }
            assert_eq!(identity(&mut m.bus), 0x0900_1b00);
            assert_eq!(m.bus.periph.misc.active_optional, [BLOCK]);
            m.bus.write32(address, shut).unwrap();
            assert_eq!(identity(&mut m.bus), 0, "{address:#x}");
            assert!(m.bus.periph.misc.active_optional.is_empty());
            m.bus.write32(address, open).unwrap();
            assert_eq!(identity(&mut m.bus), 0x0900_1b00);
        }
    }

    #[test]
    fn an_unmeasured_event_stops_a_strict_run_and_a_reboot_keeps_the_model() {
        let mut m = crate::machine([0; 6]);
        m.bus.periph.enable_ble_full(false);
        for (address, value) in [(WIFI_CLK_EN, 0xffff_ffff), (0x6000_8090, 0), (0x6000_8094, 0)] { m.bus.write32(address, value).unwrap(); }
        m.bus.periph.misc.strict = true;
        m.bus.write32(LC + 0x100, 1 << 31).unwrap();
        assert!(m.bus.periph.misc.strict_fault.take().is_some());
        m.reboot();
        assert!(m.bus.periph.ble_lc.enabled());
    }
}
