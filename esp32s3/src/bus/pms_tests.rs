//! The permission control and the refused-access behaviour as the CPU sees them through the bus
//! (the watch measurements of the engine-memory-pms-detail probe).
use super::*;

const SENSITIVE: u32 = 0x600C_1000;
const EXTMEM: u32 = 0x600C_4000;
/// An IBUS split line inside SRAM1 and its data-bus alias.
const SPLIT: u32 = 0x4038_2D00;
const DSPLIT: u32 = SPLIT - 0x6F_0000;

fn bus() -> SocBus { SocBus::new(65536, 65536, [0; 6]) }

/// ESP-IDF's default layout with every line at `SPLIT`, unlocked, monitors enabled and cleared.
fn restrict(bus: &mut SocBus) {
    let level = (SPLIT - 0x4037_0000) >> 16;
    let mut line = ((SPLIT >> 8) & 0xFF) << 14;
    for k in 0..7 { line |= if k < level { 0 } else if k == level { 2 } else { 3 } << (2 * k); }
    for off in [0xC4, 0xC8, 0xCC, 0xD0, 0xD4] { bus.write32(SENSITIVE + off, line).unwrap(); }
    bus.write32(SENSITIVE + 0xE0, 5 | 5 << 3 | 5 << 6 | 5 << 15 | 7 << 18).unwrap();
    bus.write32(SENSITIVE + 0x100, 1 | 3 << 2 | 3 << 4 | 3 << 6 | 3 << 24 | 0xFFF << 12).unwrap();
    for off in [0xE8, 0x108, 0x1A0] { bus.write32(SENSITIVE + off, 3).unwrap(); bus.write32(SENSITIVE + off, 2).unwrap(); }
}

#[test]
fn narrow_instruction_ram_access_is_a_load_store_error_without_a_record() {
    let mut bus = bus();
    restrict(&mut bus);
    assert_eq!(bus.read8(0x4037_7DB4), Err(Fault::LoadStoreError));
    assert_eq!(bus.read16(SPLIT), Err(Fault::LoadStoreError));
    assert_eq!(bus.write8(0x4038_0000, 1), Err(Fault::LoadStoreError));
    assert_eq!(bus.read32(SENSITIVE + 0xEC), Ok(0));
    // DMA and host accesses are not the CPU's
    assert_eq!(bus.read8_unpriced(0x4037_7DB4), Ok(0));
}

#[test]
fn ibus_load_above_the_split_is_held_then_reads_zero() {
    let mut bus = bus();
    restrict(&mut bus);
    bus.sram[(DSPLIT - DRAM_LOW + 0x8000) as usize..][..4].copy_from_slice(&0xA55A_5AA5u32.to_le_bytes());
    assert_eq!(bus.read32(SPLIT - 4), Ok(0));
    assert_eq!(bus.read32(SPLIT), Err(Fault::Held));
    assert_eq!(bus.read32(SENSITIVE + 0xEC).unwrap() & 7, 5);
    assert_ne!(bus.interrupt_lines(), None);
    assert_eq!(bus.read32(SPLIT), Ok(0), "the record is latched: the next load reads 0");
    // the data bus still reaches the word: DRAM0 area 1 is readable and writable
    assert_eq!(bus.read32(DSPLIT), Ok(0xA55A_5AA5));
    // CLR held: the IBUS load stalls
    bus.write32(SENSITIVE + 0xE8, 3).unwrap();
    assert_eq!(bus.read32(SPLIT), Err(Fault::Stalled));
    bus.write32(SENSITIVE + 0xE8, 2).unwrap();
    assert_eq!(bus.read32(SPLIT), Err(Fault::Held));
}

#[test]
fn refused_stores_are_dropped_and_fetches_blocked() {
    let mut bus = bus();
    restrict(&mut bus);
    let word = DSPLIT - 0x100;
    bus.write32_unpriced(word, 0x1234_5678).unwrap();
    assert_eq!(bus.read32(word), Ok(0x1234_5678), "DRAM0 area 0 is readable");
    assert_eq!(bus.read32(SENSITIVE + 0x10C), Ok(0));
    assert_eq!(bus.write32(word, 0), Ok(()));
    assert_eq!(bus.read32(word), Ok(0x1234_5678), "dropped");
    assert_eq!(bus.read32(SENSITIVE + 0x10C).unwrap() & 1, 1);
    assert_eq!(bus.fetch(SPLIT), Err(Fault::Blocked));
    assert_eq!(bus.fetch_ahead(SPLIT), None);
    assert!(bus.fetch_ahead(SPLIT - 4).is_some());
}

#[test]
fn restriction_invalidates_published_mappings_and_decoded_code() {
    let mut bus = bus();
    let page = bus.code_page(SPLIT);
    let before = bus.page_versions()[page as usize];
    assert_eq!(bus.read32(SPLIT), Ok(0));
    restrict(&mut bus);
    assert_ne!(bus.page_versions()[page as usize], before);
    assert_eq!(bus.read32(SPLIT), Err(Fault::Held));
}

#[test]
fn reserved_gap_reads_zero_and_ignores_writes_for_the_cpu_only() {
    let mut bus = bus();
    assert_eq!(bus.write32(0x3FD0_0000, 0x1357_9BDF), Ok(()));
    assert_eq!(bus.read32(0x3FD0_0000), Ok(0));
    assert_eq!(bus.read8(0x3FEF_FFFF), Ok(0));
    assert_eq!(bus.read32_unpriced(0x3FD0_0000), Err(Fault::Unmapped));
}

#[test]
fn invalid_mmu_entry_raises_the_cache_illegal_access_status() {
    let mut bus = bus();
    assert_eq!(bus.read32(0x3C83_0000), Ok(0));
    assert_eq!(bus.read32(EXTMEM + 0xE4), Ok(1 << 5), "status is raw");
    assert_eq!(bus.periph.source_status()[1] & 1 << (crate::periph::SRC_CACHE_IA - 32), 0, "ENA 0: no interrupt");
    bus.write32(EXTMEM + 0xDC, 1 << 5).unwrap();
    assert_ne!(bus.periph.source_status()[1] & 1 << (crate::periph::SRC_CACHE_IA - 32), 0);
    bus.write32(EXTMEM + 0xE0, 1 << 5).unwrap();
    assert_eq!(bus.read32(EXTMEM + 0xE4), Ok(0));
    assert_eq!(bus.read32(EXTMEM + 0xE0), Ok(0), "CLR is write-only");
    assert_eq!(bus.write32(0x3C83_0000, 1), Ok(()));
    assert_eq!(bus.read32_unpriced(0x3C83_0000), Err(Fault::Unmapped));
}

#[test]
fn dma_ignores_cpu_permissions() {
    let mut bus = bus();
    restrict(&mut bus);
    let word = DSPLIT - 0x100;
    assert_eq!(bus.write32_unpriced(word, 0xCAFE_F00D), Ok(()));
    assert_eq!(bus.read32(word), Ok(0xCAFE_F00D));
}
