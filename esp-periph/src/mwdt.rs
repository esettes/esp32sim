//! ESP32-S3 timer-group main watchdog (MWDT): four timed stages counted on APB_CLK divided by
//! TIMG_WDT_CLK_PRESCALE, a feed register and a write-protect key.
//!
//! Sources (ESP-IDF v5.5.4): components/soc/esp32s3/register/soc/timer_group_reg.h (WDTCONFIG0-5,
//! WDTFEED, WDTWPROTECT, INT bit 2 and the reset values), components/hal/esp32s3/include/hal/mwdt_ll.h
//! (the key, APB as the only clock source, and the S3 having no CONF_UPDATE_EN: fields take effect
//! when written), components/soc/esp32s3/include/soc/reset_reasons.h (causes 7 and 8).
//!
//! Measured on the watch (probe engine-watchdog-stages, ESP32-S3 v0.2, docs/evidence/milestone-7):
//! - A stage whose action is OFF is skipped without taking its time.
//! - After stage 3 the count wraps to stage 0 and the stages repeat until a feed.
//! - RESET_CPU resets only the cores selected by PROCPU_RESET_EN and APPCPU_RESET_EN; the timer
//!   group keeps its configuration and the count goes on to the next stage. With no core
//!   selected the stage takes its time and does nothing. The reset cause of a reset core is
//!   TG0WDT_CPU_RESET 0x0B or TG1WDT_CPU_RESET 0x11 (reset_reasons.h).
//! - After a RESET_CPU stage the next stage starts 8 counts late: 4 ms at a 500 us count and
//!   0.4 ms at a 50 us count, with CPU_RESET_LENGTH 0. The reset itself comes at the hold: the
//!   reset core stopped 100.0 ms after the arming of a 100 ms stage.
//! - Flash-boot protection: after a system reset WDTCONFIG0 holds its reset value (EN clear,
//!   every stage OFF, FLASHBOOT_MOD_EN set), and TIMG0 still resets the system (cause 7) once the
//!   stage 0 hold has elapsed, unless the bootloader clears FLASHBOOT_MOD_EN first. Here the
//!   watchdog counts as if stage 0 were RESET_SYSTEM and the others OFF while FLASHBOOT_MOD_EN is
//!   set and EN is clear (TIMG0 only, as ESP-IDF's bootloader_init.c describes). The watch reset about 1.26 s after the system reset with the reset holds
//!   (26 000 000 counts at prescale 1): its APB clock runs from the crystal at that point, which
//!   the chip's fixed clock tree does not reproduce (see the chip's capability notes).
//!
//! What this model does not claim yet, and how it reports it instead of guessing:
//! - A zero stage timeout, a zero prescaler, RESET_CPU with a CPU_RESET_LENGTH other than 0 and
//!   FLASHBOOT_MOD_EN together with EN are behaviours neither the sources above nor the watch
//!   settle. Reaching one sets `unverified` with the context, and the watchdog stops counting: the
//!   chip turns it into a strict-mode fault.
//! - Whether a feed also clears the prescaler's partial count is not documented; it does here.

use crate::wdt_stages::{AfterLastStage, OffStage, StagePolicy, StageStop, WatchdogStages};
pub use crate::wdt_stages::WDT_KEY as MWDT_KEY;

const EN: u32 = 1 << 31;
const PROCPU_RESET_EN: u32 = 1 << 13;
const CPU_RESET_LENGTH_SHIFT: u32 = 18;
const RESET_LENGTH_MASK: u32 = 7;
/// Counts between a RESET_CPU stage's action and the next stage, measured with CPU_RESET_LENGTH 0
/// (module documentation).
const RESET_CPU_SETTLE_COUNTS: u64 = 8;
const APPCPU_RESET_EN: u32 = 1 << 12;
const FLASHBOOT_MOD_EN: u32 = 1 << 14;
/// Reset value (timer_group_reg.h): FLASHBOOT_MOD_EN, SYS_RESET_LENGTH 1 and CPU_RESET_LENGTH 1.
const CONFIG0_RESET: u32 = FLASHBOOT_MOD_EN | (1 << 15) | (1 << 18);
const HOLD_RESET: [u32; 4] = [26_000_000, 134_217_727, 1_048_575, 1_048_575];
/// Writable bits of WDTCONFIG0: [31:12]; [11:0] are reserved.
const CONFIG0_MASK: u32 = 0xffff_f000;

/// Stage action field values (WDTCONFIG0 STGn).
const ACTION_INT: u32 = 1;
const ACTION_RESET_CPU: u32 = 2;
const ACTION_RESET_SYSTEM: u32 = 3;

/// As measured on the watch (module documentation); a zero timeout is still reported.
const POLICY: StagePolicy = StagePolicy {
    after_last: AfterLastStage::WrapToFirst,
    off_stage: OffStage::SkipWithoutCounting,
    zero_timeout_fires: false,
    settle_after_action: Some((ACTION_RESET_CPU, RESET_CPU_SETTLE_COUNTS)),
};

pub struct Mwdt {
    /// Timer group index: selects the reset cause (TG0WDT_SYS_RESET 7, TG1WDT_SYS_RESET 8).
    group: usize,
    config0: u32,
    prescale: u32,
    hold: [u32; 4],
    key: u32,
    stages: WatchdogStages,
    /// An INT action fired; the timer group moves it to INT_RAW bit 2.
    pub int_pending: bool,
    /// A RESET_SYSTEM action fired: the reset cause the chip must apply.
    pub reset_request: Option<u32>,
    /// A RESET_CPU action fired: bit n set means core n must be reset alone, with `cpu_reset_cause`.
    pub cpu_reset_request: u8,
    /// A behaviour this model does not reproduce was reached (see the module documentation); the
    /// chip takes the message.
    pub unverified: Option<String>,
    /// Counting stopped at that behaviour, until the next feed or the watchdog's re-enabling.
    halted: bool,
    /// APB ticks `tick` has counted but not yet handed to `stages` (see `tick`).
    pending: u64,
    /// `tick` was called since `stages` last advanced.
    pending_calls: bool,
    /// APB ticks from the last advance of `stages` until they next have something to report
    /// (`WatchdogStages::ticks_to_expiry`), or `None` when every tick must advance them.
    quiet: Option<u64>,
}

impl Mwdt {
    pub fn new(group: usize) -> Self {
        let mut w = Mwdt { group, config0: CONFIG0_RESET, prescale: 1, hold: HOLD_RESET, key: MWDT_KEY, stages: WatchdogStages::default(),
                           int_pending: false, reset_request: None, cpu_reset_request: 0, unverified: None, halted: false,
                           pending: 0, pending_calls: false, quiet: None };
        w.refresh_quiet();
        w
    }

    fn unlocked(&self) -> bool { self.key == MWDT_KEY }
    /// Flash-boot protection is in force: TIMG0's reset configuration, before the bootloader clears
    /// it. ESP-IDF's bootloader_init.c names only "RWDT and MWDT0" as protected, and clears only
    /// MWDT0's bit; TIMG1's bit, also set at reset, is taken to do nothing.
    fn flash_boot(&self) -> bool { self.group == 0 && self.config0 & (EN | FLASHBOOT_MOD_EN) == FLASHBOOT_MOD_EN }
    fn counting(&self) -> bool { (self.config0 & EN != 0 || self.flash_boot()) && !self.halted && self.reset_request.is_none() }
    fn cpu_reset_length(&self) -> u32 { (self.config0 >> CPU_RESET_LENGTH_SHIFT) & RESET_LENGTH_MASK }
    fn feed(&mut self) { self.stages.feed(); self.halted = false; }
    fn timeouts(&self) -> [u64; 4] { self.hold.map(u64::from) }
    fn actions(&self) -> [u32; 4] {
        if self.flash_boot() { return [ACTION_RESET_SYSTEM, 0, 0, 0]; }
        std::array::from_fn(|stage| (self.config0 >> (29 - 2 * stage as u32)) & 3)
    }

    /// The reset cause a core reset alone by this watchdog reports: TG0WDT_CPU_RESET 0x0B or
    /// TG1WDT_CPU_RESET 0x11.
    pub fn cpu_reset_cause(&self) -> u32 { if self.group == 0 { 0x0b } else { 0x11 } }

    fn cpu_reset_targets(&self) -> u8 {
        u8::from(self.config0 & PROCPU_RESET_EN != 0) | u8::from(self.config0 & APPCPU_RESET_EN != 0) << 1
    }

    /// True for the timer-group offsets this model owns (WDTCONFIG0..WDTWPROTECT).
    pub fn owns(off: u32) -> bool { (0x48..=0x64).contains(&off) }

    pub fn read(&self, off: u32) -> u32 {
        match off {
            0x48 => self.config0,
            0x4c => self.prescale << 16,
            0x50..=0x5c => self.hold[((off - 0x50) / 4) as usize],
            0x60 => 0,   // WDTFEED is write-only
            0x64 => self.key,
            _ => unreachable!("not an MWDT register: {off:#x}"),
        }
    }

    pub fn write(&mut self, off: u32, v: u32) {
        // The stages must see the ticks counted so far under the configuration they ran with.
        self.catch_up();
        self.write_register(off, v);
        self.refresh_quiet();
    }

    fn write_register(&mut self, off: u32, v: u32) {
        if off == 0x64 { self.key = v; return; }
        // "If the register contains a different value than its reset value, write protection is
        // enabled" (timer_group_reg.h, TIMG_WDT_WKEY).
        if !self.unlocked() { return; }
        match off {
            0x48 => {
                let v = v & CONFIG0_MASK;
                if (v ^ self.config0) & EN != 0 { self.feed(); }   // enabling or disabling restarts at stage 0
                self.config0 = v;
                if self.group == 0 && v & (EN | FLASHBOOT_MOD_EN) == EN | FLASHBOOT_MOD_EN {
                    self.stop_unverified("enabled with FLASHBOOT_MOD_EN still set");
                }
            }
            0x4c => { self.prescale = v >> 16; self.stages.clear_fraction(); }
            0x50..=0x5c => self.hold[((off - 0x50) / 4) as usize] = v,
            0x60 => self.feed(),
            _ => unreachable!("not an MWDT register: {off:#x}"),
        }
    }

    fn stop_unverified(&mut self, what: &str) {
        self.halted = true;
        self.unverified = Some(format!("TIMG{} watchdog: {what} (WDTCONFIG0={:#010x}); this behaviour is not modelled yet", self.group, self.config0));
    }

    /// Advance by `apb_ticks` of APB_CLK.
    ///
    /// The stages only change what can be observed when one of them expires (or reaches a case the
    /// policy reports), so the ticks are summed in `pending` and handed to the stages in one go
    /// once `quiet` ticks have passed, or before a register write. `WatchdogStages::advance` gives
    /// the same state for one call over a sum of ticks as for several calls over its parts, as long
    /// as no stage expires before the last part. When nothing can ever expire (`quiet` is `None`:
    /// every stage OFF) every call still advances the stages, as each call moves their index.
    pub fn tick(&mut self, apb_ticks: u64) {
        if !self.counting() { return; }
        if self.prescale == 0 { self.stop_unverified("enabled with a zero clock prescaler"); return; }
        self.pending += apb_ticks;
        self.pending_calls = true;
        if let Some(quiet) = self.quiet { if self.pending < quiet { return; } }
        self.advance_stages();
    }

    /// Hand the ticks counted by `tick` to the stages, if `tick` was called since they last advanced.
    fn catch_up(&mut self) {
        if self.pending_calls { self.advance_stages(); }
    }

    /// `quiet` for the stages' current state and the current configuration.
    fn refresh_quiet(&mut self) {
        self.quiet = if self.prescale == 0 { None } else {
            self.stages.ticks_to_expiry(u64::from(self.prescale), self.timeouts(), self.actions(), POLICY)
        };
    }

    /// Advance the stages by the pending ticks and act on what expires.
    fn advance_stages(&mut self) {
        let apb_ticks = std::mem::take(&mut self.pending);
        self.pending_calls = false;
        let reset_cpu_length = self.cpu_reset_length();
        let (timeouts, actions) = (self.timeouts(), self.actions());
        let reset_cause = if self.group == 0 { 7 } else { 8 };
        let targets = self.cpu_reset_targets();
        let (mut int, mut reset, mut cpu_reset, mut unmeasured_length) = (false, None, 0u8, false);
        let stop = self.stages.advance(apb_ticks, u64::from(self.prescale), timeouts, actions, POLICY, |_, action| match action {
            ACTION_INT => { int = true; false }
            ACTION_RESET_SYSTEM => { reset = Some(reset_cause); true }
            ACTION_RESET_CPU if reset_cpu_length != 0 => { unmeasured_length = true; true }
            ACTION_RESET_CPU => { cpu_reset |= targets; false }
            _ => unreachable!("OFF stages are the policy's"),
        });
        self.int_pending |= int;
        self.reset_request = reset;
        self.cpu_reset_request |= cpu_reset;
        if unmeasured_length { self.stop_unverified(&format!("RESET_CPU with CPU_RESET_LENGTH {reset_cpu_length}")); }
        if let Some(StageStop::Unverified(what)) = stop { self.stop_unverified(&what); }
        self.refresh_quiet();
    }

    /// APB ticks until the watchdog next has something to report, if it is counting. With the
    /// ticks still pending, this is what `WatchdogStages::ticks_to_expiry` would give after them.
    pub fn next_deadline(&self) -> Option<u64> {
        if !self.counting() || self.prescale == 0 { return None; }
        self.quiet.map(|quiet| quiet - self.pending)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The task watchdog as ESP-IDF v5.5.4 sets it up (task_wdt_impl_timergroup.c, wdt_hal_iram.c):
    /// prescaler 40000 (500 µs at 80 MHz), stage 0 INT after 5 s, stage 1 RESET_SYSTEM after 10 s.
    fn task_wdt(group: usize) -> Mwdt {
        let mut w = Mwdt::new(group);
        w.write(0x64, MWDT_KEY);
        w.write(0x48, 0);
        w.write(0x4c, 40_000 << 16);
        w.write(0x50, 10_000);
        w.write(0x54, 20_000);
        w.write(0x48, EN | ACTION_INT << 29 | ACTION_RESET_SYSTEM << 27);
        w.write(0x64, 0);
        w
    }
    const APB_PER_MS: u64 = 80_000;

    #[test]
    fn reset_values_match_the_register_header() {
        let w = Mwdt::new(0);
        assert_eq!(w.read(0x48), 0x0004_c000);
        assert_eq!(w.read(0x4c), 1 << 16);
        assert_eq!([w.read(0x50), w.read(0x54), w.read(0x58), w.read(0x5c)], HOLD_RESET);
        assert_eq!(w.read(0x64), MWDT_KEY);
        assert_eq!(w.next_deadline(), Some(26_000_000), "TIMG0's flash-boot protection counts stage 0's hold");
        assert_eq!(Mwdt::new(1).next_deadline(), None, "TIMG1's does nothing");
    }

    #[test]
    fn flash_boot_protection_resets_the_system_unless_the_bootloader_clears_it() {
        let mut w = Mwdt::new(0);
        w.tick(25_999_999);
        assert_eq!(w.reset_request, None);
        w.tick(1);
        assert_eq!(w.reset_request, Some(7), "TG0WDT_SYS_RESET, as the watch reported");

        let mut w = Mwdt::new(0);
        w.tick(1_000_000);
        w.write(0x48, CONFIG0_RESET & !FLASHBOOT_MOD_EN);   // what ESP-IDF's bootloader writes
        assert_eq!(w.next_deadline(), None);
        w.tick(30_000_000);
        assert_eq!(w.reset_request, None);

        let mut w = Mwdt::new(0);
        w.write(0x48, CONFIG0_RESET | EN);
        assert!(w.unverified.as_deref().unwrap().contains("FLASHBOOT_MOD_EN"), "not measured");
    }

    #[test]
    fn stage_zero_interrupts_after_its_timeout_and_stage_one_resets_the_system() {
        let mut w = task_wdt(1);
        assert_eq!(w.next_deadline(), Some(5_000 * APB_PER_MS));
        w.tick(5_000 * APB_PER_MS - 1);
        assert!(!w.int_pending);
        w.tick(1);
        assert!(w.int_pending);
        assert_eq!(w.next_deadline(), Some(10_000 * APB_PER_MS));
        w.tick(10_000 * APB_PER_MS - 1);
        assert_eq!(w.reset_request, None);
        w.tick(1);
        assert_eq!(w.reset_request, Some(8), "TG1WDT_SYS_RESET");
        assert_eq!(w.next_deadline(), None);
    }

    #[test]
    fn a_long_tick_crosses_both_stages_and_group_zero_reports_cause_seven() {
        let mut w = task_wdt(0);
        w.tick(20_000 * APB_PER_MS);
        assert!(w.int_pending);
        assert_eq!(w.reset_request, Some(7), "TG0WDT_SYS_RESET");
    }

    #[test]
    fn a_feed_restarts_stage_zero_only_when_unlocked() {
        let mut w = task_wdt(0);
        w.tick(4_000 * APB_PER_MS);
        w.write(0x60, 1);   // locked: ignored
        w.tick(1_000 * APB_PER_MS);
        assert!(w.int_pending);
        let mut w = task_wdt(0);
        w.tick(4_000 * APB_PER_MS);
        w.write(0x64, MWDT_KEY);
        w.write(0x60, 1);
        w.write(0x64, 0);
        w.tick(4_999 * APB_PER_MS);
        assert!(!w.int_pending);
        assert_eq!(w.next_deadline(), Some(APB_PER_MS));
    }

    #[test]
    fn locked_configuration_writes_are_ignored() {
        let mut w = task_wdt(0);
        w.write(0x48, 0);
        w.write(0x50, 1);
        assert_eq!(w.read(0x48) & EN, EN);
        assert_eq!(w.read(0x50), 10_000);
    }

    #[test]
    fn disabling_stops_counting_and_enabling_restarts_at_stage_zero() {
        let mut w = task_wdt(0);
        w.write(0x64, MWDT_KEY);
        w.tick(4_000 * APB_PER_MS);
        let config = w.read(0x48);
        w.write(0x48, config & !EN);
        w.tick(10_000 * APB_PER_MS);
        assert!(!w.int_pending);
        w.write(0x48, config);
        assert_eq!(w.next_deadline(), Some(5_000 * APB_PER_MS));
    }

    #[test]
    fn reset_cpu_resets_only_the_selected_cores_and_counting_goes_on() {
        let mut w = Mwdt::new(0);
        for off in [0x50, 0x54, 0x58, 0x5c] { w.write(off, 10); }
        w.write(0x48, EN | ACTION_RESET_CPU << 29 | ACTION_INT << 27 | PROCPU_RESET_EN);
        w.tick(10);
        assert_eq!(w.cpu_reset_request, 0b01, "PROCPU only, at the hold");
        assert_eq!((w.reset_request, w.unverified.as_deref()), (None, None));
        assert_eq!(w.cpu_reset_cause(), 0x0b, "TG0WDT_CPU_RESET");
        assert_eq!(w.next_deadline(), Some(RESET_CPU_SETTLE_COUNTS + 10), "stage 1 runs next, 8 counts late");
        w.tick(RESET_CPU_SETTLE_COUNTS + 9);
        assert!(!w.int_pending);
        w.tick(1);
        assert!(w.int_pending);

        let mut w = Mwdt::new(1);
        w.write(0x50, 10);
        w.write(0x48, EN | ACTION_RESET_CPU << 29 | PROCPU_RESET_EN | APPCPU_RESET_EN);
        w.tick(10);
        assert_eq!(w.cpu_reset_request, 0b11);
        assert_eq!(w.cpu_reset_cause(), 0x11, "TG1WDT_CPU_RESET");

        let mut w = Mwdt::new(0);
        w.write(0x50, 10);
        w.write(0x48, EN | ACTION_RESET_CPU << 29 | APPCPU_RESET_EN);
        w.tick(10);
        assert_eq!(w.cpu_reset_request, 0b10, "APPCPU only");

        let mut w = Mwdt::new(0);
        w.write(0x50, 10);
        w.write(0x48, EN | ACTION_RESET_CPU << 29 | PROCPU_RESET_EN | 7 << CPU_RESET_LENGTH_SHIFT);
        w.tick(10);
        assert_eq!(w.cpu_reset_request, 0);
        assert!(w.unverified.as_deref().unwrap().contains("CPU_RESET_LENGTH 7"), "measured with 0 only");
    }

    #[test]
    fn reset_cpu_without_a_selected_core_only_takes_its_time() {
        // The watch's reset_cpu_no_target_int_int_int at a 500 us count: holds of 100, 150, 200 and
        // 250 ms, interrupts at 254, 454, 704, 958, 1158, 1408, 1662 and 1862 ms.
        let mut w = Mwdt::new(0);
        for (off, hold) in [(0x50, 200), (0x54, 300), (0x58, 400), (0x5c, 500)] { w.write(off, hold); }
        w.write(0x48, EN | ACTION_RESET_CPU << 29 | ACTION_INT << 27 | ACTION_INT << 25 | ACTION_INT << 23);
        let ms: Vec<u64> = interrupt_times(&mut w, 4_000).iter().map(|ticks| ticks / 2).collect();
        assert_eq!(ms, [254, 454, 704, 958, 1158, 1408, 1662, 1862]);
        assert_eq!(w.cpu_reset_request, 0);
    }

    /// Interrupt times, in ticks, over `window` ticks: what the probe's ISR records.
    fn interrupt_times(w: &mut Mwdt, window: u64) -> Vec<u64> {
        let mut times = Vec::new();
        let mut now = 0;
        while let Some(step) = w.next_deadline() {
            if now + step > window { break; }
            w.tick(step);
            now += step;
            if std::mem::take(&mut w.int_pending) { times.push(now); }
        }
        times
    }

    #[test]
    fn off_stages_are_skipped_and_the_stages_wrap_as_on_the_watch() {
        let holds = [(0x50, 100), (0x54, 150), (0x58, 200), (0x5c, 250)];
        let arm = |config: u32| { let mut w = Mwdt::new(0); for (off, hold) in holds { w.write(off, hold); } w.write(0x48, EN | config); w };
        let all = ACTION_INT << 29 | ACTION_INT << 27 | ACTION_INT << 25 | ACTION_INT << 23;
        assert_eq!(interrupt_times(&mut arm(all), 2000), [100, 250, 450, 700, 800, 950, 1150, 1400, 1500, 1650, 1850]);
        let int_off_int_off = ACTION_INT << 29 | ACTION_INT << 25;
        assert_eq!(interrupt_times(&mut arm(int_off_int_off), 2000), [100, 300, 400, 600, 700, 900, 1000, 1200, 1300, 1500, 1600, 1800, 1900]);
        let off_int_int_int = ACTION_INT << 27 | ACTION_INT << 25 | ACTION_INT << 23;
        assert_eq!(interrupt_times(&mut arm(off_int_int_int), 2000), [150, 350, 600, 750, 950, 1200, 1350, 1550, 1800, 1950]);
    }

    #[test]
    fn zero_timeouts_and_a_zero_prescaler_are_reported_not_guessed() {
        let mut w = Mwdt::new(0);
        w.write(0x4c, 0);
        w.write(0x48, EN | ACTION_INT << 29);
        w.tick(1);
        assert!(w.unverified.as_deref().unwrap().contains("zero clock prescaler"));
        assert_eq!(w.next_deadline(), None, "stops counting");

        let mut w = Mwdt::new(0);
        w.write(0x50, 0);
        w.write(0x48, EN | ACTION_INT << 29);
        w.tick(1);
        assert!(w.unverified.as_deref().unwrap().contains("zero timeout"));
        assert_eq!(w.next_deadline(), None, "stops counting");
        w.unverified = None;   // taken by the chip
        assert_eq!(w.next_deadline(), None, "and stays stopped once the message is taken");
        w.write(0x50, 10);
        w.write(0x60, 1);
        assert_eq!(w.next_deadline(), Some(10), "until a feed");
    }

    #[test]
    fn the_prescaler_keeps_partial_counts_between_ticks() {
        let mut w = Mwdt::new(0);
        w.write(0x4c, 40_000 << 16);
        w.write(0x50, 10);
        w.write(0x48, EN | ACTION_INT << 29);
        for _ in 0..(400_000 / 7) { w.tick(7); }
        assert!(!w.int_pending);
        w.tick(400_000 % 7);
        assert!(w.int_pending);
    }

    /// Every observable output of a watchdog that counts lazily (`tick`) matches one that hands
    /// every tick to its stages at once, as `tick` did before it summed them: interrupts, resets,
    /// core resets, unverified reports and the deadline, after every call, over random tick sizes
    /// and configurations (OFF stages, RESET_CPU settling, wrap, feeds and writes in between).
    #[test]
    fn counting_lazily_reports_exactly_what_counting_every_tick_reports() {
        let mut seed = 0x2545_f491_4f6c_dd1du64;
        let mut next = move |n: u64| { seed ^= seed << 13; seed ^= seed >> 7; seed ^= seed << 17; seed % n };
        for case in 0..200 {
            let mut lazy = Mwdt::new(case % 2);
            let mut eager = Mwdt::new(case % 2);
            let prescale = 1 + next(4) as u32;
            let holds = [1 + next(40) as u32, 1 + next(40) as u32, next(3) as u32 * 7, 1 + next(40) as u32];
            let actions = [next(4) as u32, next(4) as u32, next(3) as u32, next(4) as u32];
            let targets = if next(2) == 0 { PROCPU_RESET_EN } else { 0 };
            let config = EN | targets | actions[0] << 29 | actions[1] << 27 | actions[2] << 25 | actions[3] << 23;
            let mut setup = vec![(0x64, MWDT_KEY), (0x48, 0), (0x4c, prescale << 16)];
            setup.extend((0..4).map(|i| (0x50 + 4 * i as u32, holds[i])));
            setup.push((0x48, config));
            for &(off, v) in &setup { lazy.write(off, v); eager.write(off, v); }
            for step in 0..400 {
                if step % 97 == 96 {
                    let (off, v) = if next(2) == 0 { (0x60, 1) } else { (0x48, config ^ (next(4) as u32) << 29) };
                    lazy.write(off, v); eager.write(off, v);
                }
                let ticks = next(30);
                lazy.tick(ticks);
                eager.tick(ticks);
                eager.catch_up();
                assert_eq!(lazy.next_deadline(), eager.next_deadline(), "case {case} step {step}: deadline");
                assert_eq!(std::mem::take(&mut lazy.int_pending), std::mem::take(&mut eager.int_pending), "case {case} step {step}: interrupt");
                assert_eq!(lazy.reset_request.take(), eager.reset_request.take(), "case {case} step {step}: reset");
                assert_eq!(std::mem::take(&mut lazy.cpu_reset_request), std::mem::take(&mut eager.cpu_reset_request), "case {case} step {step}: core reset");
                assert_eq!(lazy.unverified.take(), eager.unverified.take(), "case {case} step {step}: unverified");
            }
            lazy.catch_up();
            assert_eq!(lazy.stages, eager.stages, "case {case}: stage state");
        }
    }
}
