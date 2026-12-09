//! The first nine SENSITIVE registers (0x600C_1000-0x600C_1020): the assignment of internal SRAM
//! banks to the caches, `CACHE_DATAARRAY_CONNECT_1` (+0x004) and `INTERNAL_SRAM_USAGE_1` (+0x014),
//! and seven registers that ESP-IDF v5.5.4 does not touch on the watch's boot path
//! (`CACHE_DATAARRAY_CONNECT_0`, `APB_PERIPHERAL_ACCESS_0/1`, `INTERNAL_SRAM_USAGE_0/2/3/4`:
//! locks, APB split burst, trace, MAC dump and log memory). Those seven read as measured; a write
//! to one is reported as unmodelled.
//!
//! The ROM functions `Cache_Occupy_ICache_MEMORY` and `Cache_Occupy_DCache_MEMORY` set them with a
//! read-modify-write; ESP-IDF v5.5.4 calls them from `components/spi_flash/cache_utils.c`
//! (`esp_config_instruction_cache_mode`, `esp_config_data_cache_mode`) with the banks of the
//! configured cache sizes. Field layout, from the ROM code (esp32s3_rev0_rom.elf, 0x4004f664 and
//! 0x4004f6a8) and `rom/cache.h` (`cache_array_t`: bank n = bit n):
//!
//! - CONNECT_1 bits 1:0 / 3:2: bank of the instruction cache's low / high half; bits 5:4 / 7:6:
//!   bank of the data cache's low / high half (0 = none).
//! - USAGE_1 bits 1:0: the two 16 KiB instruction banks (SRAM0, from 0x4037_0000), bits 3:2: the
//!   two 32 KiB data banks (SRAM2, from 0x3FCF_0000); a bit is set while the CPU keeps its bank.
//!   Bits 10:4 (`CPU_USAGE`) are never written by the ROM or ESP-IDF.
//!
//! The emulator's memory map is fixed: the 16 KiB instruction cache in bank 0 and the 32 KiB data
//! cache in bank 1, ESP-IDF's default sizes. These registers do not move memory; they record the
//! assignment, and a write that assigns the banks any other way is reported as unmodelled. Reset
//! values and the default assignment were measured on the watch (ESP32-S3 v0.2,
//! engine-memory-cache-usage probe): the same after power-on, CPU and system resets.

/// Offset of `CACHE_DATAARRAY_CONNECT_1` in the SENSITIVE block.
pub const CONNECT_1: u32 = 0x004;
/// Offset of `INTERNAL_SRAM_USAGE_1` in the SENSITIVE block.
pub const USAGE_1: u32 = 0x014;
/// The offsets this model decodes: 0x000 to `LAST`, one register per word.
pub const LAST: u32 = 0x020;
const NAMES: [&str; 9] = [
    "CACHE_DATAARRAY_CONNECT_0", "CACHE_DATAARRAY_CONNECT_1", "APB_PERIPHERAL_ACCESS_0", "APB_PERIPHERAL_ACCESS_1",
    "INTERNAL_SRAM_USAGE_0", "INTERNAL_SRAM_USAGE_1", "INTERNAL_SRAM_USAGE_2", "INTERNAL_SRAM_USAGE_3", "INTERNAL_SRAM_USAGE_4",
];

/// Measured reset values, the same after power-on, CPU and system resets (bits the ROM
/// overwrites before any read take the header's defaults: CONNECT_1 bits 7:4, USAGE_1 bits 3:2).
const RESET: [u32; 9] = [0, 0xFF, 0, 1, 0, 0x7FF, 0, 0, 0];
const CONNECT_1_RESET: u32 = RESET[1];
const USAGE_1_RESET: u32 = RESET[5];
/// Assignment the memory map reproduces: instruction bank 0 (low), data bank 1 (low). Measured
/// after ESP-IDF start-up: CONNECT_1 0x21, USAGE_1 0x7f6.
const CONNECT_1_MODELLED: u32 = 0x21;
const USAGE_1_MODELLED: u32 = 0x7F6;
/// The register's fields, each of which must hold its reset value or the modelled assignment;
/// the ROM sets one cache's fields at a time.
const CONNECT_1_FIELDS: [u32; 2] = [0x0F, 0xF0];
const USAGE_1_FIELDS: [u32; 3] = [0x003, 0x00C, 0x7F0];

/// The SENSITIVE registers from +0x000 to [`LAST`]: the cache bank assignment and its neighbours.
pub struct SramUsage {
    regs: [u32; 9],
    unsupported: Option<String>,
}

impl Default for SramUsage {
    fn default() -> Self { Self::new() }
}

impl SramUsage {
    /// The registers at their measured reset values.
    pub fn new() -> Self { SramUsage { regs: RESET, unsupported: None } }

    /// The register index of a word offset routed here; `None` for any other offset.
    fn index(off: u32) -> Option<usize> {
        (off <= LAST && off.is_multiple_of(4)).then_some((off / 4) as usize)
    }

    /// The register at block offset `off`; 0 for an offset not routed here.
    pub fn read(&self, off: u32) -> u32 { Self::index(off).map_or(0, |index| self.regs[index]) }

    /// Store `v`. A cache bank assignment the memory map does not reproduce, or any write to the
    /// other registers, is kept for [`take_unsupported`](Self::take_unsupported).
    pub fn write(&mut self, off: u32, v: u32) {
        let Some(index) = Self::index(off) else {
            if self.unsupported.is_none() { self.unsupported = Some(format!("SENSITIVE+{off:#x} = {v:#x}: not a register of the cache bank assignment")); }
            return;
        };
        self.regs[index] = v;
        let name = NAMES[index];
        let what = match off {
            CONNECT_1 | USAGE_1 => {
                let (fields, reset, modelled) = if off == CONNECT_1 {
                    (&CONNECT_1_FIELDS[..], CONNECT_1_RESET, CONNECT_1_MODELLED)
                } else {
                    (&USAGE_1_FIELDS[..], USAGE_1_RESET, USAGE_1_MODELLED)
                };
                let all: u32 = fields.iter().fold(0, |a, f| a | f);
                let supported = v & !all == 0 && fields.iter().all(|&f| v & f == reset & f || v & f == modelled & f);
                (!supported).then(|| format!(
                    "SENSITIVE {name} = {v:#x}: a cache bank assignment other than the 16 KiB instruction / 32 KiB data cache layout the memory map reproduces (reset {reset:#x}, layout {modelled:#x})"
                ))
            }
            _ => Some(format!("SENSITIVE {name} = {v:#x}: writes to this register are not modelled (measured reset value {:#x})", RESET[index])),
        };
        if self.unsupported.is_none() { self.unsupported = what; }
    }

    /// The first unsupported assignment written since the last call.
    pub fn take_unsupported(&mut self) -> Option<String> { self.unsupported.take() }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reset_values_and_the_boot_sequence_measured_on_the_watch() {
        let mut s = SramUsage::new();
        assert_eq!((s.read(CONNECT_1), s.read(USAGE_1)), (0xFF, 0x7FF));
        // The ROM's data-cache call before the bootloader: the watch reads 0x2f / 0x7f7 there.
        s.write(CONNECT_1, (s.read(CONNECT_1) & !0xF0) | 0x20);
        s.write(USAGE_1, (s.read(USAGE_1) & !0xC) | 0x4);
        assert_eq!((s.read(CONNECT_1), s.read(USAGE_1)), (0x2F, 0x7F7));
        // ESP-IDF's instruction-cache call (16 KiB): the application reads 0x21 / 0x7f6.
        s.write(CONNECT_1, (s.read(CONNECT_1) & !0xF) | 0x1);
        s.write(USAGE_1, (s.read(USAGE_1) & !0x3) | 0x2);
        assert_eq!((s.read(CONNECT_1), s.read(USAGE_1)), (0x21, 0x7F6));
        assert!(s.take_unsupported().is_none());
    }

    #[test]
    fn the_other_registers_read_as_measured_and_refuse_writes() {
        let mut s = SramUsage::new();
        let values: Vec<u32> = (0..=LAST).step_by(4).map(|off| s.read(off)).collect();
        assert_eq!(values, [0, 0xFF, 0, 1, 0, 0x7FF, 0, 0, 0], "the watch at bootloader start, before the ROM's writes to +0x004 and +0x014");
        s.write(0x018, 1);
        let what = s.take_unsupported().expect("a write to INTERNAL_SRAM_USAGE_2 is not modelled");
        assert!(what.contains("INTERNAL_SRAM_USAGE_2 = 0x1"), "{what}");
    }

    #[test]
    fn other_cache_sizes_are_unsupported() {
        // A 32 KiB instruction cache occupies banks 0 and 1 (Cache_Occupy_ICache_MEMORY(IBANK0, IBANK1)).
        let mut s = SramUsage::new();
        s.write(CONNECT_1, 0xF9);
        let what = s.take_unsupported().expect("a 32 KiB instruction cache is not the modelled layout");
        assert!(what.contains("CACHE_DATAARRAY_CONNECT_1 = 0xf9"), "{what}");
        assert_eq!(s.read(CONNECT_1), 0xF9, "the register still holds what was written");
        // A 64 KiB data cache leaves the CPU neither data bank.
        s.write(USAGE_1, 0x7F2);
        assert!(s.take_unsupported().is_some());
        // CPU_USAGE is never written by the ROM or ESP-IDF; changing it is not modelled.
        s.write(USAGE_1, 0x006);
        assert!(s.take_unsupported().is_some());
    }
}
