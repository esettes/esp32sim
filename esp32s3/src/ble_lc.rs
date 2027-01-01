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
/// Half of SYSTEM_BT_LC_EN. Measured: without this bit writes are lost and reads still work;
/// SYSTEM_BT_BASEBAND_EN (11) and the other half (17) change neither.
const LC_CLOCK: u32 = 1 << 16;
const WIFI_RST_EN: u32 = 0x6002_6018;
/// SYSTEM_RW_BTMAC_REG_RST. Measured: of the module's resets, the only one that hides and clears the registers.
const REGISTER_RESET: u32 = 1 << 11;
const OTHER_BT_RESETS: u32 = 1 << 3 | 1 << 9 | 1 << 10 | 1 << 12 | 1 << 13;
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

    /// The block reads 0 in reset, or while its domain is powered down and isolated, and loses writes
    /// without its clock (docs/evidence/ble-s3-listening/README.md). What a lost clock or one of the
    /// other resets does to a controller that is running was not measured.
    fn update_ble_gates(&mut self) {
        let syscon = |offset: u32| self.misc.generic.get(&0x26).map_or(0, |block| block.read(offset));
        let resets = syscon(WIFI_RST_EN & 0xfff);
        let in_reset = resets & REGISTER_RESET != 0;
        let clocked = syscon(WIFI_CLK_EN & 0xfff) & LC_CLOCK != 0;
        let powered = self.rtc.ram.read(DIG_PWC) & WIFI_BT_FORCE_PD == 0 && self.rtc.ram.read(DIG_ISO) & WIFI_BT_FORCE_ISO == 0;
        if in_reset || !powered {
            self.ble_lc.reset_controller();
        } else if self.ble_lc.running() && (!clocked || resets & OTHER_BT_RESETS != 0) {
            self.misc.unmodelled("ble-lc", "BLE link controller without its clock, or with part of it in reset, while it runs".into(), "it stops with its clock and ignores the reset");
        }
        self.ble_lc.accessible = !in_reset && powered;
        self.ble_lc.clocked = clocked;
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
        for (address, open, shut) in [(WIFI_RST_EN, 0, 1 << 11), (0x6000_8090, 0, 1 << 17), (0x6000_8094, 0, 1 << 28)] {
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

    fn open(m: &mut crate::Machine) {
        m.bus.periph.enable_ble_full(false);
        for (address, value) in [(WIFI_CLK_EN, 0xffff_ffff), (WIFI_RST_EN, 0), (0x6000_8090, 0), (0x6000_8094, 0)] { m.bus.write32(address, value).unwrap(); }
    }

    /// Each bit alone, as the probe flipped them on the chip.
    #[test]
    fn one_clock_bit_gates_writes_and_one_reset_bit_the_registers() {
        let mut m = crate::machine([0; 6]);
        open(&mut m);
        for (address, bits) in [(WIFI_CLK_EN, 0xff87_d850u32), (WIFI_RST_EN, 0x3e08)] {
            let normal = m.bus.read32(address).unwrap();
            for bit in (0..32).filter(|bit| bits >> bit & 1 != 0) {
                m.bus.write32(LC + 0x120, 0x1111).unwrap();
                m.bus.write32(address, normal ^ 1 << bit).unwrap();
                let hidden = m.bus.read32(LC + 4).unwrap() == 0;
                m.bus.write32(address, normal).unwrap();
                let cleared = m.bus.read32(LC + 0x120).unwrap() != 0x1111;
                m.bus.write32(address, normal ^ 1 << bit).unwrap();
                m.bus.write32(LC + 0x120, 0x2222).unwrap();
                m.bus.write32(address, normal).unwrap();
                let lost = m.bus.read32(LC + 0x120).unwrap() != 0x2222;
                let reset = address == WIFI_RST_EN && bit == 11;
                assert_eq!((hidden, cleared, lost), (reset, reset, reset || address == WIFI_CLK_EN && bit == 16), "{address:#x} bit {bit}");
            }
        }
    }

    #[test]
    fn gating_a_running_controller_is_reported() {
        for (address, value) in [(WIFI_CLK_EN, !LC_CLOCK), (WIFI_RST_EN, 1 << 9)] {
            let mut m = crate::machine([0; 6]);
            open(&mut m);
            m.bus.write32(LC, 0x0010_070f).unwrap();
            m.bus.periph.misc.strict = true;
            m.bus.write32(address, value).unwrap();
            assert!(m.bus.periph.misc.strict_fault.take().is_some(), "{address:#x}");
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

    /// The same call feeds the full controller when it is mounted and the VHCI peer otherwise, and a reboot keeps the devices.
    #[test]
    fn devices_around_go_to_the_controller_that_is_mounted() {
        use esp_soc::{ble::peer::Nearby, SocBus};
        let list = || vec![Nearby::parse("name=Lamp").unwrap()];
        let mut m = crate::machine([0; 6]);
        assert!(m.bus.ble_nearby(list()).is_err());
        m.bus.periph.enable_ble_full(false);
        m.bus.ble_nearby(list()).unwrap();
        m.reboot();
        m.bus.ble_nearby(list()).unwrap();
    }
}
