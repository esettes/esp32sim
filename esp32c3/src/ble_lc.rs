//! Where the C3 mounts the shared link controller (`esp_soc::ble::link_controller`).
pub use esp_soc::ble::link_controller::{BleChip, BleLc, BleLcLayout};

pub(crate) const LAYOUT: BleLcLayout = BleLcLayout {
    chip: BleChip::C3,
    half_us_cycles: crate::periph::CPU_HZ / 2_000_000,
    dram_low: crate::bus::DRAM_LOW,
    dram_in_sram: crate::bus::DRAM_IN_SRAM,
};

#[cfg(test)]
mod tests {
    use esp_periph::Device;
    use super::LAYOUT;

    const REQUEST: u32 = 1 << 31;
    const TIMER: u32 = 1 << 11;
    const HALF_US_CYCLES: u64 = LAYOUT.half_us_cycles;

    #[test]
    fn host_configuration_survives_machine_reboot() {
        let mut m = crate::machine([0;6], 4 << 20);
        m.bus.periph.enable_ble_full(false);
        let d = &mut m.bus.periph.ble_lc;
        d.scan(true); d.command("connect").unwrap();
        d.command("read-uuid 4fafc201-1fb5-459e-8fcc-c5c9c331914b beb5483e-36e1-4688-b7f5-ea07361b26a8").unwrap();
        m.reboot();
        assert!(m.bus.periph.ble_lc.scanning());
        assert_eq!(m.bus.periph.ble_lc.pending_commands(), 2);
    }

    #[test]
    fn gated_writes_are_ignored_and_bt_reset_cancels_work() {
        let mut p = crate::periph::Peripherals::new([0; 6]);
        p.enable_ble_full(false);
        p.write32(0x6003108c, 12);
        p.write32(0x60026014, 0xffff_ffdf);
        assert_eq!(p.read32(0x6003108c), 0);
        for bit in [3, 9, 10, 11, 12, 13] {
            p.write32(0x6003108c, 34);
            p.write32(0x6003101c, REQUEST);
            p.write32(0x600310ec, 100);
            p.write32(0x600310f0, 624);
            p.write32(0x60026018, 1 << bit);
            p.write32(0x6003108c, 56);
            p.write32(0x60026018, 0);
            assert_eq!(p.read32(0x6003108c), 0);
            assert_eq!(p.ble_lc.next_deadline(), None);
            assert_eq!(p.read32(0x60031014), 0);
        }
    }

    #[test]
    fn reboot_keeps_the_controller_mounted() {
        let mut m = crate::machine([0; 6], 4 << 20);
        m.bus.periph.enable_ble_full(false);
        m.reboot();
        assert!(m.bus.periph.work_pending);
        assert_eq!(m.bus.periph.misc.active_optional, [0x31]);
    }

    #[test]
    fn silicon_readbacks_follow_configuration_and_power_state() {
        let mut p = crate::periph::Peripherals::new([0; 6]);
        p.enable_ble_full(false);
        assert_eq!(p.read32(0x60026014), 0xfffc_e030);
        assert_eq!(p.read32(0x600c0024), 0x0200_1001);
        assert_eq!(p.read32(0x60031004), 0);
        p.write32(0x60026014, 0xffff_ffdf);
        assert_eq!(p.read32(0x60031004), 0x0900_1b00);
        for (addr, mask) in [(0x60026014, 1 << 16), (0x60026018, 1 << 11),
            (0x60008088, 1 << 11), (0x6000808c, 1 << 22)] {
            let before = p.read32(addr);
            p.write32(addr, before ^ mask);
            assert_eq!(p.read32(0x60031004), 0);
            p.write32(addr, before);
            assert_eq!(p.read32(0x60031004), 0x0900_1b00);
        }
        assert_eq!(p.read32(0x60031008), 0x0f22_d0b0);
        assert_eq!(p.read32(0x6003107c), 0xe400_e400);
        let config = p.read32(0x60031048);
        p.write32(0x60031048, config | 0x1f0);
        assert_eq!(p.read32(0x60031048), 0x0003_fff7);
        p.write32(0x60031070, 0);
        assert_eq!(p.read32(0x60031070), 2);
        p.write32(0x6003108c, 0x0064_0064);
        assert_eq!(p.read32(0x6003108c), 100);
        for (value, expected) in [(0x331, 0x331), (0x221, 0x1221), (0x1220, 0x220)] {
            p.write32(0x600310f8, value);
            assert_eq!(p.read32(0x600310f8), expected);
        }
    }

    #[test]
    fn optional_device_routes_source_eight_only_when_enabled() {
        let mut p = crate::periph::Peripherals::new([0; 6]);
        assert_eq!(p.ble_lc.clock(), None);
        assert!(!p.ble_lc.has_deadline());
        p.write32(0x6003101c, REQUEST);
        p.tick(1000);
        assert_eq!(p.read32(0x6003101c), REQUEST);
        assert!(p.misc.active_optional.is_empty());
        p.enable_ble_full(false);
        assert!(p.work_pending);
        assert_eq!(p.misc.active_optional, [0x31]);
        p.write32(0x60026014, 0xffff_ffdf);
        p.write32(0x600c2020, 9);
        p.write32(0x6003100c, TIMER);
        p.write32(0x600310ec, 1);
        p.write32(0x600310f0, 624);
        p.tick(625 * HALF_US_CYCLES);
        p.refresh_lines();
        assert_eq!(p.source_status()[0] & (1 << 8), 1 << 8);
        assert_ne!(p.intc.lines.level & (1 << 9), 0);
        p.write32(0x60031018, TIMER);
        p.write32(0x600312d8, 1);
        p.refresh_lines();
        assert_eq!(p.intc.lines.level & (1 << 9), 0);
    }
}
