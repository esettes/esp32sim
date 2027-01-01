//! Scan windows of the ESP32-S3's link controller with nobody on the air, as measured on an S3
//! rev v0.2 with passive and active scans (docs/evidence/ble-s3-listening/README.md). The measurement
//! polled every 2 us, so the times below are good to about 2 us.
use super::{half, put_half, BleLc, PERIOD};

/// Registers with a reset value other than zero, read with the block clocked and out of reset.
pub(super) const RESET: &[(u32, u32)] = &[
    (0x00c, 0x00e0_003f), (0x048, 0x0003_fff7), (0x078, 0xc800_0100), (0x07c, 0xe400_e400), (0x0e0, 0x01fe_0096),
    (0x0f8, 0x0000_0211), (0x124, 0x0001_0001), (0x148, 0x0000_0010), (0x150, 0x0000_0010), (0x15c, 0x3489_adef),
    (0x160, 0x3000_00dc), (0x178, 0x003f_0f0f), (0x17c, 0x0030_f0f0), (0x184, 0x000a_0000), (0x1a4, 0x000a_0000),
    (0x1c4, 0x000a_0000), (0x2d4, 0x0000_0102), (0x310, 0x0001_efef), (0x364, 0xc000_7900), (0x378, 0x0200_6241),
    (0x380, 0x3fc8_8000), (0x384, 0x0000_0007), (0x3fc, 0xffff_8210),
];

/// The registers below this offset were read on the chip; the others were not.
pub(super) const SURVEYED: u32 = 0x600;

/// What the guest reads from a register it wrote: some bits are requests that read 0 once taken,
/// and two registers read 0 altogether. Bit 24 of `+000` was clear at the first poll, 98 cycles on.
pub(super) fn readback(off: u32, stored: u32) -> u32 {
    match off {
        0x000 => stored & !(1 << 24),
        0x178 | 0x17c => stored & !(1 << 31),
        0x38c | 0x530 => 0,
        _ => stored,
    }
}

/// Half microseconds from the radio's start (event state 2) to the programmed time.
const LEAD: u64 = 300;
/// Half microseconds by which a window ends before its length has passed since the programmed time.
const EARLY_END: u64 = 194;
/// Half microseconds in the 625 us unit of a window's length.
const LENGTH_UNIT: u64 = 1250;

const START: u32 = 1 << 4;
const END: u32 = 1 << 5;
/// Event states, bits 5:3 of an entry's first halfword.
const ACCEPTED: u16 = 1;
const ACTIVE: u16 = 2;
const DONE: u16 = 3;
const ABORTED: u16 = 4;

/// Byte offsets in the control structure.
const FORMAT: usize = 0;
const CHANNEL: usize = 22;
const LENGTH_CONFIGURED: usize = 26;
/// The length the hardware follows: writing 1 here is how the library stops a window.
const LENGTH: usize = 32;
const CONTROL_BYTES: usize = 90;
/// Channel halfword, bit 15: move to the next advertising channel after each window.
const HOP: u16 = 1 << 15;

/// Whether the controller library writes this register (ESP-IDF v5.5.5's, advertising aside).
pub(super) fn is_written_by_the_library(off: u32) -> bool {
    matches!(off, 0x000 | 0x00c | 0x018 | 0x01c | 0x024 | 0x048 | 0x050 | 0x070..=0x09c | 0x0d0 | 0x0e0 | 0x0ec..=0x0f8 | 0x100
        | 0x120 | 0x124 | 0x130..=0x13c | 0x148..=0x160 | 0x170..=0x17c | 0x204..=0x2a0 | 0x2c4 | 0x2c8 | 0x2d4 | 0x2d8
        | 0x32c | 0x364 | 0x38c | 0x530)
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Phase { Accepted, Active, Started }

/// The event entry being run.
pub(super) struct Window {
    entry: usize,
    control: usize,
    /// The programmed time and the next thing to do, in CPU cycles of the controller's clock.
    target: u64,
    pub(super) due: u64,
    phase: Phase,
}

fn set_state(sram: &mut [u8], entry: usize, state: u16) {
    let value = (half(sram, entry) & !0x38) | (state << 3);
    put_half(sram, entry, value);
}

impl BleLc {
    /// Advance the scan windows to the controller's present time.
    pub(super) fn listen(&mut self, sram: &mut [u8]) {
        if !self.accessible { return }
        loop {
            let Some(s) = &mut self.state else { return };
            let window = s.listening.take();
            if let Some(index) = s.kicks.pop_front() {
                if window.is_some() { s.unmodelled(|| "BLE event programmed while another one runs".into()); }
                match self.accept(u32::from(index) * 16, sram) {
                    Ok(window) => if let Some(s) = &mut self.state { s.listening = Some(window); },
                    Err(what) => if let Some(s) = &mut self.state { s.unmodelled(|| what); },
                }
                continue;
            }
            let Some(mut window) = window else { return };
            let now = s.cycles;
            let half_us = self.layout.half_us_cycles;
            if window.phase == Phase::Started {
                // The library shortens a window that is running; nothing else tells the hardware.
                window.due = window.target + (u64::from(half(sram, window.control + LENGTH)) * LENGTH_UNIT).saturating_sub(EARLY_END) * half_us;
            }
            if window.due > now {
                s.listening = Some(window);
                return;
            }
            match window.phase {
                Phase::Accepted => {
                    set_state(sram, window.entry, ACTIVE);
                    window.phase = Phase::Active;
                    window.due = window.target;
                }
                Phase::Active => {
                    let enabled = self.ram.read(0x00c) & START != 0;
                    if enabled { s.raise(START); } else { s.raw |= START; }
                    window.phase = Phase::Started;
                }
                Phase::Started => {
                    let channel = half(sram, window.control + CHANNEL);
                    s.observe(|| format!("[ble-scan] end_hus={} channel={} heard=0", now / half_us, channel & 63));
                    let next = match channel & 63 { 37 => 38, 38 => 39, _ => 37 };
                    put_half(sram, window.control + CHANNEL, (channel & !63) | next);
                    set_state(sram, window.entry, DONE);
                    s.raise(END);
                    continue;
                }
            }
            s.listening = Some(window);
        }
    }

    /// Check a newly programmed entry; an entry that is not a measured kind of window is aborted.
    fn accept(&mut self, offset: u32, sram: &mut [u8]) -> Result<Window, String> {
        let half_us = self.layout.half_us_cycles;
        let now = self.state.as_ref().map_or(0, |s| s.cycles);
        let entry = self.mapped(offset, 16, sram).ok_or("BLE event entry outside the mapped exchange memory")?;
        let fail = |model: &mut Self, sram: &mut [u8], what: String| { model.complete(entry, ABORTED, sram); Err(what) };
        let Some(control) = self.mapped(u32::from(half(sram, entry + 8)) * 2, CONTROL_BYTES, sram) else {
            return fail(self, sram, "BLE control structure outside the mapped exchange memory".into());
        };
        // 8 is a passive scan. 9 is an active one: it transmits only in answer to an advertiser, and
        // without one its windows were measured to run as the passive ones do.
        let format = half(sram, control + FORMAT) & 31;
        if !matches!(format, 8 | 9) {
            return fail(self, sram, format!("BLE event of format {format}: only scanning (8 and 9) is modelled"));
        }
        let channel = half(sram, control + CHANNEL);
        let (configured, length) = (half(sram, control + LENGTH_CONFIGURED), half(sram, control + LENGTH));
        if channel & HOP == 0 || !(37..=39).contains(&(channel & 63)) || configured != 0x8000 | length || length == 0 {
            return fail(self, sram, format!("BLE scan window with channel {channel:#06x} and lengths {configured:#06x}/{length:#06x}: only hopping windows in 625 us units were measured"));
        }
        let coarse = u64::from(half(sram, entry + 2)) | (u64::from(half(sram, entry + 4) & 0xfff) << 16);
        let target = coarse * 625 + 624u64.saturating_sub(u64::from(half(sram, entry + 6)));
        let now_hus = now / half_us;
        let ahead = (target + PERIOD - now_hus % PERIOD) % PERIOD;
        if !(LEAD..PERIOD / 2).contains(&ahead) {
            return fail(self, sram, "BLE scan window programmed less than 150 us ahead, or in the past".into());
        }
        set_state(sram, entry, ACCEPTED);
        let target = (now_hus + ahead) * half_us;
        Ok(Window { entry, control, target, due: target - LEAD * half_us, phase: Phase::Accepted })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use super::super::{BleChip, BleLcLayout, REQUEST};
    use esp_periph::Device;

    const HALF_US: u64 = 120;
    const IN_SRAM: usize = 0x8000;
    const LAYOUT: BleLcLayout = BleLcLayout { chip: BleChip::S3, half_us_cycles: HALF_US, dram_low: 0x3fc8_8000, dram_in_sram: IN_SRAM };
    const ENTRY: usize = IN_SRAM;
    const CONTROL: usize = IN_SRAM + 0x400;
    /// The programmed time of `programmed`'s window, in half microseconds.
    const TARGET: u64 = 10 * 625;

    /// A controller with entry 0 programmed as the library does for a scan of `length` units.
    fn programmed(format: u16, length: u16) -> (BleLc, Vec<u8>) {
        let mut d = BleLc::new(LAYOUT);
        d.enable();
        for (i, start) in [(0, 0), (1, 0x400u32)] { d.write(0x204 + i * 4, (start / 4) << 18 | (0x22000 + start / 4)); }
        d.write(0x00c, END);
        let mut sram = vec![0; 0x10000];
        for (offset, value) in [(0, 0x2802), (2, 10), (6, 624), (8, 0x200)] { put_half(&mut sram, ENTRY + offset, value); }
        for (offset, value) in [(FORMAT, format), (CHANNEL, 0x8027), (LENGTH_CONFIGURED, 0x8000 | length), (LENGTH, length)] { put_half(&mut sram, CONTROL + offset, value); }
        d.write(0x100, REQUEST);
        (d, sram)
    }
    fn run_to(d: &mut BleLc, sram: &mut [u8], half_us: u64) {
        d.tick(half_us * HALF_US - d.state.as_ref().unwrap().cycles);
        d.service(sram);
    }
    fn state(sram: &[u8]) -> u16 { (half(sram, ENTRY) >> 3) & 7 }

    #[test]
    fn a_window_follows_the_measured_times_and_moves_to_the_next_channel() {
        for (format, length) in [(0x0208, 160), (0x0208, 48), (0x0209, 16)] {
            let (mut d, mut sram) = programmed(format, length);
            d.service(&mut sram);
            assert_eq!((state(&sram), d.read(0x100)), (ACCEPTED, 0));
            assert_eq!(d.next_deadline(), Some((TARGET - LEAD) * HALF_US));
            run_to(&mut d, &mut sram, TARGET - LEAD);
            assert_eq!((state(&sram), d.read(0x14) & START), (ACTIVE, 0));
            run_to(&mut d, &mut sram, TARGET);
            assert_eq!((state(&sram), d.read(0x14), d.read(0x10)), (ACTIVE, START, 0)); // not enabled: raw only
            let end = TARGET + u64::from(length) * LENGTH_UNIT - EARLY_END;
            run_to(&mut d, &mut sram, end - 1);
            assert_eq!((state(&sram), half(&sram, CONTROL + CHANNEL)), (ACTIVE, 0x8027));
            run_to(&mut d, &mut sram, end);
            assert_eq!((state(&sram), half(&sram, CONTROL + CHANNEL)), (DONE, 0x8025));
            assert_eq!((d.read(0x10), d.read(0x2d8) >> 10, d.irq_sources()), (END, END, 1));
            assert!(!d.busy());
            assert_eq!(d.take_unmodelled(), None);
        }
    }

    #[test]
    fn a_shortened_window_ends_at_once() {
        let (mut d, mut sram) = programmed(0x0208, 1600);
        d.service(&mut sram);
        run_to(&mut d, &mut sram, TARGET + 200_000);
        assert_eq!(state(&sram), ACTIVE);
        put_half(&mut sram, CONTROL + LENGTH, 1);
        d.service(&mut sram);
        assert_eq!((state(&sram), half(&sram, CONTROL + CHANNEL)), (DONE, 0x8025));
    }

    #[test]
    fn what_was_not_measured_is_reported_and_aborted() {
        let cases: [(usize, u16); 5] = [(CONTROL + FORMAT, 4), (CONTROL + FORMAT, 3), (CONTROL + CHANNEL, 0x0027), (CONTROL + LENGTH, 0), (ENTRY + 2, 0)];
        for (at, value) in cases {
            let (mut d, mut sram) = programmed(0x0208, 160);
            put_half(&mut sram, at, value);
            d.service(&mut sram);
            assert!(d.take_unmodelled().is_some(), "{at:#x}={value:#x}");
            assert_eq!((state(&sram), d.irq_sources()), (ABORTED, 1));
        }
        let (mut d, mut sram) = programmed(0x0208, 160);
        d.service(&mut sram);
        d.write(0x100, REQUEST | 1);
        d.service(&mut sram);
        assert!(d.take_unmodelled().is_some());
        let (mut d, _) = programmed(0x0208, 160);
        d.write(0x104, 1);
        assert!(d.take_unmodelled().is_some());
        assert_eq!(d.take_unmodelled(), None);
        d.read(SURVEYED);
        assert!(d.take_unmodelled().is_some());
        d.write(0x0ec, 0); d.write(0x0f0, 624);
        assert_eq!(d.take_unmodelled(), None); // due now, not past
        d.tick(10 * HALF_US);
        d.write(0x0f0, 624);
        assert!(d.take_unmodelled().is_some());
    }

    #[test]
    fn reset_takes_five_half_microseconds_and_ends_the_window() {
        let (mut d, mut sram) = programmed(0x0208, 160);
        d.service(&mut sram);
        d.write(0x000, REQUEST);
        d.tick(5 * HALF_US - 1);
        assert_eq!(d.read(0x000), REQUEST);
        d.tick(1);
        assert_eq!(d.read(0x000), 0);
        assert!(!d.busy());
        d.reset_controller();
        for &(off, value) in RESET { assert_eq!(d.read(off), value, "{off:#x}"); }
        assert_eq!(d.state.as_ref().unwrap().cycles, 0);
    }
}
