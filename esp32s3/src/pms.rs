//! ESP32-S3 permission control for CPU accesses: the World0 permissions of IRAM0, DRAM0 and RTC
//! FAST (PIF), their split lines, and the per-core violation monitors with their interrupt
//! sources. All of it lives in the SENSITIVE block (`DR_REG_SENSITIVE_BASE`, 0x600C_1000).
//!
//! Register layout: IDF v5.5.4 `components/soc/esp32s3/register/soc/sensitive_reg.h`; permission
//! bit values: `components/soc/esp32s3/include/soc/memprot_defs.h`; split-line encoding:
//! `components/hal/esp32s3/include/hal/memprot_ll.h`. What a refused access does (value, drop,
//! stall, interrupt, record) was measured on the watch (ESP32-S3 v0.2) by the
//! engine-memory-pms-detail probe; anything it did not measure is reported as unmodelled rather
//! than guessed. World1, DMA permissions, the PIF peripheral constraints and the other SENSITIVE
//! registers are not modelled: their offsets are not decoded here.
//!
//! The bus asks [`Pms::check`] about every CPU access its software TLB cannot vouch for, and
//! publishes a TLB mapping only over a range [`Pms::window`] reports as uniformly allowed.

/// Interrupt sources (IDF v5.5.4 `soc/interrupts.h`), by core: IRAM0, DRAM0, PIF.
pub const SRC_PMS: [[usize; 3]; 2] = [[85, 86, 87], [89, 90, 91]];

/// IBUS view of internal SRAM, its first SRAM1 address, and the DBUS view.
const IBUS_SRAM: core::ops::Range<u32> = 0x4037_0000..0x403E_0000;
const IBUS_SRAM1: u32 = 0x4037_8000;
/// The second instruction-cache data array (ICACHE_1) as measured with ESP-IDF's 16 KiB
/// instruction cache; below it is ICACHE_0.
const IBUS_CACHE1: u32 = 0x4037_4000;
const DBUS_SRAM: core::ops::Range<u32> = 0x3FC8_8000..0x3FD0_0000;
/// Split-line levels are 64 KiB segments from these bases (memprot_ll.h, `SRAM_RG3_LEVEL_HLIMITS`).
const IBUS_LEVEL_BASE: u32 = 0x4037_0000;
const DBUS_LEVEL_BASE: u32 = 0x3FC8_0000;
const IROM: core::ops::Range<u32> = 0x4000_0000..0x4006_0000;
const DROM: core::ops::Range<u32> = 0x3FF0_0000..0x3FF2_0000;
const RTC_FAST: core::ops::Range<u32> = 0x600F_E000..0x6010_0000;

/// Monitor registers, by core and kind (IRAM0, DRAM0, PIF): lock, control (EN bit 1, CLR bit 0),
/// then one or two status registers.
const MONITOR_BASE: [[u32; 3]; 2] = [[0xE4, 0x104, 0x19C], [0xF0, 0x114, 0x248]];
const MONITOR_STATUS_REGS: [u32; 3] = [1, 2, 2];
/// PIF constraint lock, RTC FAST split (CONSTRAIN_9) and permissions (CONSTRAIN_10), by core.
const PIF_LOCK: [u32; 2] = [0x124, 0x1D0];
const PIF_SPLIT: [u32; 2] = [0x148, 0x1F4];
const PIF_PERM: [u32; 2] = [0x14C, 0x1F8];

/// The register ranges this model decodes; the rest of the block is not modelled.
pub const DECODED: [(u32, u32); 7] = [(0xC0, 0x120), (0x124, 0x124), (0x148, 0x14C), (0x19C, 0x1A8), (0x1D0, 0x1D0), (0x1F4, 0x1F8), (0x248, 0x254)];

/// Values seen by the application after the ROM and bootloader (watch, PMS_RESET_VALUES).
const IRAM0_PERM_RESET: u32 = 0x1F_FFFF;
const DRAM0_PERM_RESET: u32 = 0x0FFF_FFFF;
const PIF_SPLIT_RESET: u32 = 0x3F_FFFF;
const PIF_PERM_RESET: u32 = 0xFFF;
const MONITOR_CTRL_RESET: u32 = 3;
const LINE_MASK: u32 = 0x3F_FFFF;

/// What a CPU access is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// a data load
    Load,
    /// a data store
    Store,
    /// an instruction fetch
    Fetch,
}

/// Read, write and execute rights.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Perm {
    /// loads allowed
    pub r: bool,
    /// stores allowed
    pub w: bool,
    /// instruction fetches allowed
    pub x: bool,
}
impl Perm {
    const ALL: Perm = Perm { r: true, w: true, x: true };
    fn allows(self, kind: Kind) -> bool { match kind { Kind::Load => self.r, Kind::Store => self.w, Kind::Fetch => self.x } }
    fn and(self, o: Perm) -> Perm { Perm { r: self.r && o.r, w: self.w && o.w, x: self.x && o.x } }
}

/// What the bus does with a CPU access.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Verdict {
    /// the access completes normally
    Allowed,
    /// refused load: it completes with 0
    Load0,
    /// refused store: dropped
    Dropped,
    /// refused fetch: zero bytes (`Fault::Blocked`)
    Blocked,
    /// recorded, interrupt raised; the access waits for it (`Fault::Held`)
    Held,
    /// the access waits for the monitor's CLR to be released (`Fault::Stalled`)
    Stalled,
    /// a refused access whose behaviour was not measured
    Unmodelled(String),
}

/// One violation monitor.
#[derive(Clone, Copy, Debug, Default)]
struct Monitor { lock: bool, ctrl: u32, status: [u32; 2] }
impl Monitor {
    fn new() -> Self { Monitor { lock: false, ctrl: MONITOR_CTRL_RESET, status: [0; 2] } }
    fn enabled(&self) -> bool { self.ctrl & 2 != 0 }
    fn clear_held(&self) -> bool { self.ctrl & 1 != 0 }
    fn intr(&self) -> bool { self.status[0] & 1 != 0 }
    /// Only the first violation is latched, and nothing is while the monitor is off or cleared.
    fn recordable(&self) -> bool { self.enabled() && !self.clear_held() && !self.intr() }
}

#[derive(Clone, Copy)]
enum MonitorKind { Iram0 = 0, Dram0 = 1, Pif = 2 }

/// Where an address sits for the permission control.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Region { None, Iram, Irom, Dram, Drom, RtcFast }

/// The SENSITIVE block's CPU permission control: split lines, World0 permissions, the PIF
/// (RTC FAST) constraints, the per-core violation monitors and their locks.
pub struct Pms {
    split_lock: bool,
    /// main, IRAM0 line 0, IRAM0 line 1, DRAM0 line 0, DRAM0 line 1 (0xC4..=0xD4)
    lines: [u32; 5],
    iram0_lock: bool,
    /// World1 (0xDC) and World0 (0xE0) permissions
    iram0_perm: [u32; 2],
    dram0_lock: bool,
    dram0_perm: u32,
    pif_lock: [bool; 2],
    pif_split: [u32; 2],
    pif_perm: [u32; 2],
    monitors: [[Monitor; 3]; 2],
    /// a register write changed which accesses are allowed (`take_config_changed`)
    config_changed: bool,
}
impl Default for Pms { fn default() -> Self { Self::new() } }

impl Pms {
    /// The permission control as the application finds it after the ROM and bootloader: every
    /// access allowed, monitors enabled with CLR set, nothing locked.
    pub fn new() -> Self {
        Pms {
            split_lock: false, lines: [0; 5], iram0_lock: false, iram0_perm: [IRAM0_PERM_RESET; 2], dram0_lock: false, dram0_perm: DRAM0_PERM_RESET,
            pif_lock: [false; 2], pif_split: [PIF_SPLIT_RESET; 2], pif_perm: [PIF_PERM_RESET; 2], monitors: [[Monitor::new(); 3]; 2], config_changed: false,
        }
    }

    /// True once after a write that changed permissions or split lines: published mappings and
    /// decoded code that relied on the old ones must go.
    pub fn take_config_changed(&mut self) -> bool { std::mem::take(&mut self.config_changed) }

    /// Every access allowed (the values the application starts with): nothing to narrow.
    pub fn unrestricted(&self) -> bool {
        self.iram0_perm[1] & IRAM0_PERM_RESET == IRAM0_PERM_RESET && self.dram0_perm & 0xFFF_0FFF == 0xFFF_0FFF
            && self.pif_perm.iter().all(|p| p & 0x3F == 0x3F)
    }

    fn monitor_at(off: u32) -> Option<(usize, usize, u32)> {
        for (core, bases) in MONITOR_BASE.iter().enumerate() {
            for (kind, &base) in bases.iter().enumerate() {
                if (base..=base + 4 + 4 * MONITOR_STATUS_REGS[kind]).contains(&off) { return Some((core, kind, (off - base) / 4)); }
            }
        }
        None
    }

    /// A register read at block offset `off`; offsets outside `DECODED` read 0.
    pub fn read(&self, off: u32) -> u32 {
        match off {
            0xC0 => self.split_lock as u32,
            0xC4..=0xD4 => self.lines[((off - 0xC4) / 4) as usize],
            0xD8 => self.iram0_lock as u32,
            0xDC => self.iram0_perm[0],
            0xE0 => self.iram0_perm[1],
            0xFC => self.dram0_lock as u32,
            0x100 => self.dram0_perm,
            _ => {
                if let Some(core) = PIF_LOCK.iter().position(|&o| o == off) { return self.pif_lock[core] as u32; }
                if let Some(core) = PIF_SPLIT.iter().position(|&o| o == off) { return self.pif_split[core]; }
                if let Some(core) = PIF_PERM.iter().position(|&o| o == off) { return self.pif_perm[core]; }
                match Self::monitor_at(off) {
                    Some((core, kind, 0)) => self.monitors[core][kind].lock as u32,
                    Some((core, kind, 1)) => self.monitors[core][kind].ctrl,
                    Some((core, kind, i)) => self.monitors[core][kind].status[i as usize - 2],
                    None => 0,
                }
            }
        }
    }

    /// A register write. A set lock ignores every later write to itself and to the registers it
    /// guards (measured: writing 0 to the lock does not release it); only a reset does.
    pub fn write(&mut self, off: u32, v: u32) {
        let config = |locked: bool, reg: &mut u32, value: u32, changed: &mut bool| {
            if !locked && *reg != value { *reg = value; *changed = true; }
        };
        let changed = &mut self.config_changed;
        match off {
            0xC0 => self.split_lock |= v & 1 != 0,
            0xC4..=0xD4 => config(self.split_lock, &mut self.lines[((off - 0xC4) / 4) as usize], v & LINE_MASK, changed),
            0xD8 => self.iram0_lock |= v & 1 != 0,
            0xDC => config(self.iram0_lock, &mut self.iram0_perm[0], v & IRAM0_PERM_RESET, changed),
            0xE0 => config(self.iram0_lock, &mut self.iram0_perm[1], v & IRAM0_PERM_RESET, changed),
            0xFC => self.dram0_lock |= v & 1 != 0,
            0x100 => config(self.dram0_lock, &mut self.dram0_perm, v & DRAM0_PERM_RESET, changed),
            _ => {
                if let Some(core) = PIF_LOCK.iter().position(|&o| o == off) { self.pif_lock[core] |= v & 1 != 0; return; }
                if let Some(core) = PIF_SPLIT.iter().position(|&o| o == off) { config(self.pif_lock[core], &mut self.pif_split[core], v & PIF_SPLIT_RESET, changed); return; }
                if let Some(core) = PIF_PERM.iter().position(|&o| o == off) { config(self.pif_lock[core], &mut self.pif_perm[core], v & PIF_PERM_RESET, changed); return; }
                let Some((core, kind, i)) = Self::monitor_at(off) else { return };
                let m = &mut self.monitors[core][kind];
                match i {
                    0 => m.lock |= v & 1 != 0,
                    1 if !m.lock => {
                        m.ctrl = v & 3;
                        // CLR clears the record and the interrupt, and keeps them clear while set.
                        if m.clear_held() { m.status = [0; 2]; }
                    }
                    _ => {}                                     // status registers are read-only
                }
            }
        }
    }

    /// Interrupt sources, in `SRC_PMS` order (core 0 IRAM0, DRAM0, PIF, then core 1).
    pub fn irq_sources(&self) -> u64 {
        let mut bits = 0u64;
        for (core, monitors) in self.monitors.iter().enumerate() {
            for (kind, m) in monitors.iter().enumerate() { if m.intr() { bits |= 1 << (core * 3 + kind); } }
        }
        bits
    }

    fn region(addr: u32) -> Region {
        if IBUS_SRAM.contains(&addr) { Region::Iram }
        else if DBUS_SRAM.contains(&addr) { Region::Dram }
        else if RTC_FAST.contains(&addr) { Region::RtcFast }
        else if IROM.contains(&addr) { Region::Irom }
        else if DROM.contains(&addr) { Region::Drom }
        else { Region::None }
    }

    /// Whether `addr` lies below the split line `reg` (memprot_ll.h): its 64 KiB level's category
    /// says below (0) or above (3) the line, or that the line is in this level (2), when address
    /// bits 15:8 are compared with the line's. Addresses past level 6 lie above every line.
    fn below(reg: u32, addr: u32, base: u32) -> Result<bool, String> {
        let level = (addr - base) >> 16;
        if level > 6 { return Ok(false); }
        match (reg >> (2 * level)) & 3 {
            0 => Ok(true),
            3 => Ok(false),
            2 => Ok((addr >> 8) & 0xFF < (reg >> 14) & 0xFF),
            _ => Err(format!("SENSITIVE split line {reg:#x}: reserved category 1 for level {level}")),
        }
    }

    /// World0 rights at `addr` for `core`.
    fn perm(&self, addr: u32, core: usize) -> Result<Perm, String> {
        let iram = |bits: u32| Perm { r: bits & 1 != 0, w: bits & 2 != 0, x: bits & 4 != 0 };
        // DRAM0 rights do not govern fetches (a data-bus fetch is not a PMS matter).
        let dram = |bits: u32| Perm { r: bits & 1 != 0, w: bits & 2 != 0, x: true };
        let w0 = self.iram0_perm[1];
        Ok(match Self::region(addr) {
            Region::None => Perm::ALL,
            Region::Iram => {
                let field = if addr < IBUS_CACHE1 { 4 } else if addr < IBUS_SRAM1 { 5 }
                    else if Self::below(self.lines[1], addr, IBUS_LEVEL_BASE)? { 0 }
                    else if Self::below(self.lines[2], addr, IBUS_LEVEL_BASE)? { 1 }
                    else if Self::below(self.lines[0], addr, IBUS_LEVEL_BASE)? { 2 } else { 3 };
                iram(w0 >> (3 * field))
            }
            Region::Irom => iram(w0 >> 18),
            Region::Dram => {
                let area = if Self::below(self.lines[0], addr, DBUS_LEVEL_BASE)? { 0 }
                    else if Self::below(self.lines[3], addr, DBUS_LEVEL_BASE)? { 1 }
                    else if Self::below(self.lines[4], addr, DBUS_LEVEL_BASE)? { 2 } else { 3 };
                dram(self.dram0_perm >> (2 * area))
            }
            Region::Drom => Perm { x: true, ..dram(self.dram0_perm >> 24) },
            Region::RtcFast => {
                let line = RTC_FAST.start + ((self.pif_split[core] & 0x7FF) << 2);
                let bits = self.pif_perm[core] >> if addr < line { 0 } else { 3 };
                Perm { r: bits & 2 != 0, w: bits & 1 != 0, x: bits & 4 != 0 }
            }
        })
    }

    /// The range around `addr`, inside `[lo, hi)`, over which both cores have the same rights,
    /// and those rights. The rights only change at a region's ends, the cache/SRAM1 boundaries,
    /// a 64 KiB level's ends and the split lines that fall inside a level, so the range runs
    /// between the nearest of those points (computed, not searched: TLB refills stay cheap). SRAM
    /// points are 256-byte aligned. RTC FAST lines are word-grained: a caller must not publish a
    /// restricted RTC FAST range from this.
    pub fn window(&self, addr: u32, lo: u32, hi: u32) -> (u32, u32, Perm) {
        let rights = |a: u32| -> Option<Perm> { Some(self.perm(a, 0).ok()?.and(self.perm(a, 1).ok()?)) };
        let Some(p) = rights(addr) else { return (addr, addr, Perm { r: false, w: false, x: false }) };
        let region = Self::region(addr);
        if self.unrestricted() { return (lo, hi, p); }
        let (start, end) = match region {
            Region::Iram => (IBUS_SRAM.start, IBUS_SRAM.end),
            Region::Dram => (DBUS_SRAM.start, DBUS_SRAM.end),
            Region::RtcFast => (RTC_FAST.start, RTC_FAST.end),
            Region::Irom => (IROM.start, IROM.end),
            Region::Drom => (DROM.start, DROM.end),
            Region::None => return (lo, hi, p),
        };
        let (mut a, mut b) = (lo, hi);
        let mut cut = |point: u32| { if point <= addr { a = a.max(point); } else { b = b.min(point); } };
        cut(start);
        cut(end);
        let level = addr & !0xFFFF;
        let split = |reg: u32, base: u32| -> Option<u32> {
            let index = (level - base) >> 16;
            (index <= 6 && (reg >> (2 * index)) & 3 == 2).then_some(level | ((reg >> 14) & 0xFF) << 8)
        };
        match region {
            Region::Iram => {
                cut(IBUS_CACHE1);
                cut(IBUS_SRAM1);
                cut(level);
                cut(level + 0x10000);
                for &reg in &self.lines[..3] { if let Some(point) = split(reg, IBUS_LEVEL_BASE) { cut(point); } }
            }
            Region::Dram => {
                cut(level);
                cut(level + 0x10000);
                for reg in [self.lines[0], self.lines[3], self.lines[4]] { if let Some(point) = split(reg, DBUS_LEVEL_BASE) { cut(point); } }
            }
            Region::RtcFast => for split in self.pif_split { cut(RTC_FAST.start + ((split & 0x7FF) << 2)); },
            _ => {}
        }
        (a, b, p)
    }

    /// Whether `core` may make this access, without recording anything (a read-ahead).
    pub fn allows(&self, addr: u32, kind: Kind, core: usize) -> bool { self.perm(addr, core).is_ok_and(|p| p.allows(kind)) }

    /// Decide a CPU access of `width` bytes by `core`, recording a refused one in that core's
    /// monitor as measured on the watch.
    pub fn check(&mut self, addr: u32, width: u32, kind: Kind, core: usize) -> Verdict {
        let region = Self::region(addr);
        if region == Region::None { return Verdict::Allowed; }
        let perm = match self.perm(addr, core) { Ok(p) => p, Err(what) => return Verdict::Unmodelled(what) };
        if perm.allows(kind) { return Verdict::Allowed; }
        let what = |m: &str| Verdict::Unmodelled(format!("{kind:?} of {width} bytes at {addr:#010x} by core {core} refused by PMS ({m}): not measured"));
        match region {
            Region::Irom | Region::Drom => what("ROM permissions"),
            Region::Iram => {
                let m = self.monitors[core][MonitorKind::Iram0 as usize];
                if m.recordable() {
                    let status = 1 | (u32::from(kind == Kind::Store) << 1) | (u32::from(kind != Kind::Fetch) << 2) | (1 << 3) | ((addr >> 2) & 0xFF_FFFF) << 5;
                    self.record(core, MonitorKind::Iram0, [status, 0]);
                    return match kind { Kind::Load => Verdict::Held, Kind::Store => Verdict::Dropped, Kind::Fetch => Verdict::Blocked };
                }
                match kind {
                    Kind::Load if m.clear_held() && m.enabled() => Verdict::Stalled,
                    Kind::Load if m.clear_held() => what("IRAM0 monitor disabled with CLR set"),
                    Kind::Load => Verdict::Load0,
                    Kind::Store => Verdict::Dropped,
                    Kind::Fetch => Verdict::Blocked,
                }
            }
            Region::Dram => {
                if kind == Kind::Fetch { return Verdict::Allowed; }   // data-bus fetches are not PMS's
                if self.monitors[core][MonitorKind::Dram0 as usize].recordable() {
                    let status = 1 | (1 << 2) | ((addr - 0x3C00_0000) >> 4 & 0x3F_FFFF) << 4;
                    let enables = ((1u32 << width) - 1) << (addr & 15) & 0xFFFF;
                    self.record(core, MonitorKind::Dram0, [status, u32::from(kind == Kind::Store) | enables << 1]);
                }
                if kind == Kind::Load { Verdict::Load0 } else { Verdict::Dropped }
            }
            Region::RtcFast => {
                let m = self.monitors[core][MonitorKind::Pif as usize];
                match kind {
                    Kind::Load => what("RTC FAST load"),
                    Kind::Store => {
                        if m.recordable() {
                            let size = match width { 1 => 0, 2 => 1, _ => 2 };
                            self.record(core, MonitorKind::Pif, [1 | (1 << 1) | (size << 2) | (1 << 5) | (1 << 6), addr]);
                        }
                        Verdict::Dropped
                    }
                    Kind::Fetch if m.recordable() => { self.record(core, MonitorKind::Pif, [1 | (2 << 2) | (1 << 6), addr]); Verdict::Held }
                    Kind::Fetch if m.clear_held() => what("RTC FAST fetch with the PIF monitor's CLR set"),
                    Kind::Fetch => Verdict::Blocked,
                }
            }
            Region::None => Verdict::Allowed,
        }
    }

    fn record(&mut self, core: usize, kind: MonitorKind, status: [u32; 2]) { self.monitors[core][kind as usize].status = status; }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// ESP-IDF's default layout (`ESP_MEMPROT_DEFAULT_CONFIG`) with every line at `split`, as the
    /// probe programs it: IRAM0 areas 0-2 RX, area 3 none, ICACHE_0 none, ICACHE_1 RX; DRAM0
    /// area 0 R, areas 1-3 RW; RTC FAST low RX, high RW.
    fn idf_layout(split: u32, rtc_split: u32) -> Pms {
        let mut p = Pms::new();
        let level = (split - IBUS_LEVEL_BASE) >> 16;
        let mut line = ((split >> 8) & 0xFF) << 14;
        for k in 0..7 { line |= if k < level { 0 } else if k == level { 2 } else { 3 } << (2 * k); }
        for off in [0xC4, 0xC8, 0xCC, 0xD0, 0xD4] { p.write(off, line); }
        p.write(0xE0, 5 | 5 << 3 | 5 << 6 | 5 << 15 | 7 << 18);
        p.write(0x100, 1 | 3 << 2 | 3 << 4 | 3 << 6 | 3 << 24 | 0xFFF << 12);
        p.write(0x148, (rtc_split >> 2) & 0x7FF);
        p.write(0x14C, 0b011_110);   // PIF bits: W 1, R 2, F 4
        for base in MONITOR_BASE.iter().flatten() { p.write(base + 4, 1); p.write(base + 4, 2); }
        p
    }
    const SPLIT: u32 = 0x4038_2D00;
    const DSPLIT: u32 = SPLIT - 0x6F_0000;

    #[test]
    fn reset_values_allow_everything() {
        let mut p = Pms::new();
        assert!(p.unrestricted());
        assert_eq!(p.read(0xE0), 0x1F_FFFF);
        assert_eq!(p.read(0x100), 0x0FFF_FFFF);
        assert_eq!(p.read(0xE8), 3);
        assert_eq!(p.read(0x148), 0x3F_FFFF);
        assert_eq!(p.read(0x14C), 0xFFF);
        for (addr, kind) in [(SPLIT, Kind::Load), (0x4037_4000, Kind::Store), (0x3FC9_0000, Kind::Store), (0x600F_E000, Kind::Fetch)] {
            assert_eq!(p.check(addr, 4, kind, 0), Verdict::Allowed);
        }
    }

    #[test]
    fn ibus_load_above_the_split_is_held_and_recorded_like_the_watch() {
        let mut p = idf_layout(SPLIT, 0x600F_E014);
        assert_eq!(p.check(SPLIT - 4, 4, Kind::Load, 0), Verdict::Allowed);
        // case load_area3_routed: MONITOR_2 0x01c2230d for the IBUS alias 0x40384460
        assert_eq!(p.check(0x4038_4460, 4, Kind::Load, 0), Verdict::Held);
        assert_eq!(p.read(0xEC), 0x01C2_230D);
        assert_eq!(p.irq_sources(), 1);
        // the record holds the first violation; a second load reads 0 (case two_violations)
        assert_eq!(p.check(0x4038_5000, 4, Kind::Load, 0), Verdict::Load0);
        assert_eq!(p.read(0xEC), 0x01C2_230D);
        p.write(0xE8, 3);
        assert_eq!(p.read(0xEC), 0);
        assert_eq!(p.irq_sources(), 0);
        // CLR held: the load stalls (case load_area3_clear_held)
        assert_eq!(p.check(0x4038_4460, 4, Kind::Load, 0), Verdict::Stalled);
        p.write(0xE8, 2);
        assert_eq!(p.check(0x4038_4460, 4, Kind::Load, 0), Verdict::Held);
    }

    #[test]
    fn refused_stores_fetches_and_disabled_monitors() {
        let mut p = idf_layout(SPLIT, 0x600F_E014);
        // case store32_dbus_area0_unrouted: 0x03c92c15, 0x000001e1
        assert_eq!(p.check(0x3FC9_2C14, 4, Kind::Store, 0), Verdict::Dropped);
        assert_eq!((p.read(0x10C), p.read(0x110)), (0x03C9_2C15, 0x1E1));
        assert_eq!(p.irq_sources(), 2);
        // fetch above the split: zeros, recorded as a fetch
        assert_eq!(p.check(SPLIT, 4, Kind::Fetch, 1), Verdict::Blocked);
        assert_eq!(p.read(0xF8) & 7, 1);
        assert_eq!(p.irq_sources(), 2 | 1 << 3);
        // ICACHE_1 store with EN=0: dropped, not recorded
        p.write(0xE8, 0);
        assert_eq!(p.check(0x4037_7DB4, 4, Kind::Store, 0), Verdict::Dropped);
        assert_eq!(p.read(0xEC), 0);
        // RTC FAST: low-area store recorded by the PIF monitor, high-area fetch held (0x49)
        assert_eq!(p.check(0x600F_E000, 4, Kind::Store, 0), Verdict::Dropped);
        assert_eq!(p.read(0x1A4), 0x6B);
        p.write(0x1A0, 3);
        p.write(0x1A0, 2);
        assert_eq!(p.check(0x600F_E014, 4, Kind::Fetch, 0), Verdict::Held);
        assert_eq!((p.read(0x1A4), p.read(0x1A8)), (0x49, 0x600F_E014));
        assert!(matches!(p.check(0x600F_E000, 4, Kind::Load, 0), Verdict::Allowed));
        assert!(matches!(p.check(0x600F_E020, 4, Kind::Load, 0), Verdict::Allowed));
    }

    #[test]
    fn locks_ignore_every_later_write() {
        let mut p = idf_layout(SPLIT, 0x600F_E014);
        let line = p.read(0xC4);
        p.write(0xC0, 1);
        p.write(0xC4, 0);
        p.write(0xC0, 0);
        assert_eq!((p.read(0xC0), p.read(0xC4)), (1, line));
        p.write(0xE4, 1);
        p.write(0xE8, 3);
        assert_eq!(p.read(0xE8), 2);
    }

    #[test]
    fn windows_stop_at_the_split_line() {
        let p = idf_layout(SPLIT, 0x600F_E014);
        let (lo, hi, perm) = p.window(SPLIT - 4, 0x4038_0000, 0x4039_0000);
        assert_eq!((lo, hi, perm), (IBUS_SRAM1.max(0x4038_0000), SPLIT, Perm { r: true, w: false, x: true }));
        let (lo, hi, perm) = p.window(DSPLIT + 0x100, 0x3FC9_0000, 0x3FCA_0000);
        assert_eq!((lo, hi, perm), (DSPLIT, 0x3FCA_0000, Perm { r: true, w: true, x: true }));
        assert_eq!(Pms::new().window(SPLIT, 0x4038_0000, 0x4039_0000).1, 0x4039_0000);
    }
}
