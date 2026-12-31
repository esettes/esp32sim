//! Sleep requests and wake sources of the RTC controller, for the chips whose RTC_CNTL follows the
//! ESP32 layout (the classic ESP32 and the ESP32-S3). `SleepRegs` says where a chip keeps each
//! register; the controller state lives in `RtcCntl`, which keeps running while the chip sleeps.
//! What powering down does to the rest of the chip (memories, cores, digital clocks, USB) stays
//! with the chip, which takes the entry and wake events from here.
//!
//! Sources: ESP-IDF v5.5.4 esp_hw_support/port/{esp32,esp32s3}/rtc_sleep.c (`rtc_sleep_start` sets
//! WAKEUP_ENA and SLEEP_EN, then polls the wake and reject interrupt bits),
//! soc/{esp32,esp32s3}/register/soc/rtc_cntl_reg.h and esp_hw_support/port/*/include/soc/rtc.h
//! (trigger bits).
use crate::rtc_cntl::RtcCntl;

/// Wake triggers, as bits of WAKEUP_ENA and of the wake cause (soc/rtc.h RTC_*_TRIG_EN).
pub const TRIG_EXT0: u32 = 1 << 0;
pub const TRIG_EXT1: u32 = 1 << 1;
pub const TRIG_TIMER: u32 = 1 << 3;
/// The reset cause a deep-sleep wake reports (DEEPSLEEP_RESET).
pub const RST_DEEPSLEEP: u32 = 5;

/// STATE0.SLEEP_EN and DIG_PWC.DG_WRAP_PD_EN, bit 31 on both chips.
const SLEEP_EN: u32 = 1 << 31;
const DG_WRAP_PD_EN: u32 = 1 << 31;
/// PWC: the RTC peripheral domain's FORCE_PD, FORCE_PU and PD_EN, bits 18, 19 and 20 on both chips
/// (classic rtc_cntl_reg.h:1161-1171; S3 rtc_cntl_reg.h:1650-1680).
const RTC_PERIPH_FORCE_PD: u32 = 1 << 18;
const RTC_PERIPH_FORCE_PU: u32 = 1 << 19;
const RTC_PERIPH_PD_EN: u32 = 1 << 20;
/// EXT_WAKEUP_CONF.EXT_WAKEUP0_LV: EXT0 wakes on a high level when set.
const EXT_WAKEUP0_LV: u32 = 1 << 30;
/// S3 INT_RAW bits: SLP_WAKEUP 0, SLP_REJECT 1, MAIN_TIMER 10 (rtc_cntl_reg.h:707-835).
const INT_SLP_WAKEUP: u32 = 1 << 0;
const INT_MAIN_TIMER: u32 = 1 << 10;
/// S3 SLP_REJECT_CONF: DEEP_SLP_REJECT_EN 31, LIGHT_SLP_REJECT_EN 30, SLEEP_REJECT_ENA [29:12].
const DEEP_SLP_REJECT_EN: u32 = 1 << 31;
const LIGHT_SLP_REJECT_EN: u32 = 1 << 30;
const SLEEP_REJECT_ENA_SHIFT: u32 = 12;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SleepKind {
    /// DG_WRAP_PD_EN set: the digital domain powers down and the wake is a chip reset.
    Deep,
    /// DG_WRAP_PD_EN clear: the cores and digital clocks stop and resume where they were.
    Light,
}

/// Where a chip keeps its sleep registers (offsets in `RtcCntl::ram`).
pub struct SleepRegs {
    pub state0: u32,
    pub dig_pwc: u32,
    pub pwc: u32,
    /// SLP_TIMER0 (low word) and SLP_TIMER1 (high 16 bits) of the RTC timer's wake target.
    pub slp_timer: (u32, u32),
    /// WAKEUP_ENA: register and the bit trigger 0 sits at.
    pub wakeup_ena: (u32, u32),
    /// The wake cause: register and mask. Read-only to the guest; the wake writes it.
    pub wakeup_cause: (u32, u32),
    pub ext_wakeup_conf: u32,
    /// WDTCONFIG0.WDT_PAUSE_IN_SLP, "pause WDT in sleep" (rtc_cntl_reg.h). ESP-IDF's
    /// `wdt_hal_init` sets it for the watchdog that guards a light sleep.
    pub wdt_pause_in_sleep: u32,
    pub ext1: Option<Ext1Regs>,
    /// `None`: a SLEEP_EN without DG_WRAP_PD_EN is stored and nothing else happens (light sleep
    /// not modelled on that chip).
    pub light: Option<LightRegs>,
}

/// EXT1: a mask of RTC pads that wake together.
pub struct Ext1Regs {
    /// EXT_WAKEUP1: SEL in the low bits (`pads`), STATUS_CLR at `status_clr`.
    pub sel: u32,
    pub pads: u32,
    pub status_clr: u32,
    /// EXT_WAKEUP1_STATUS: the selected pads that woke the chip.
    pub status: u32,
    /// EXT_WAKEUP_CONF bit holding EXT_WAKEUP1_LV. On the S3, set: any selected pad high wakes;
    /// clear: any selected pad low wakes (ESP_EXT1_WAKEUP_ANY_LOW, measured on the watch).
    pub lv_bit: u32,
}

/// The interrupt registers a light sleep reports through, and the reject configuration.
pub struct LightRegs {
    pub int_ena: u32,
    pub int_raw: u32,
    pub int_st: u32,
    pub int_clr: u32,
    pub reject_conf: u32,
}

/// Sleep state of the RTC controller.
pub struct Sleep {
    regs: &'static SleepRegs,
    asleep: Option<SleepKind>,
    entered: Option<SleepKind>,
    woke: Option<(SleepKind, u32)>,
}

impl Sleep {
    pub fn new(regs: &'static SleepRegs) -> Self { Sleep { regs, asleep: None, entered: None, woke: None } }
}

impl RtcCntl {
    /// Give the controller a sleep model laid out as `regs`.
    pub fn with_sleep(mut self, regs: &'static SleepRegs) -> Self {
        self.sleep = Some(Sleep::new(regs));
        self
    }

    pub fn asleep(&self) -> Option<SleepKind> { self.sleep.as_ref().and_then(|s| s.asleep) }

    /// Whether the RTC watchdog stands still now: the chip sleeps and WDTCONFIG0 (`conf0`) asks
    /// for the pause.
    pub(crate) fn watchdog_paused(&self, conf0: u32) -> bool {
        self.sleep.as_ref().is_some_and(|s| s.asleep.is_some() && conf0 & s.regs.wdt_pause_in_sleep != 0)
    }

    /// The sleep the guest started since the last call, for the chip to power its domains down.
    pub fn take_sleep_entry(&mut self) -> Option<SleepKind> { self.sleep.as_mut().and_then(|s| s.entered.take()) }

    /// The wake since the last call, with its cause, for the chip to power its domains up.
    pub fn take_wake(&mut self) -> Option<(SleepKind, u32)> { self.sleep.as_mut().and_then(|s| s.woke.take()) }

    /// The enabled wake triggers (WAKEUP_ENA).
    pub fn wake_enables(&self) -> u32 {
        let Some(s) = &self.sleep else { return 0 };
        self.ram.read(s.regs.wakeup_ena.0) >> s.regs.wakeup_ena.1
    }

    /// RTC slow ticks left on the main timer, while asleep with it as a wake source. ESP-IDF
    /// v5.5.4 rtc_cntl_ll_set_wakeup_timer writes SLP_TIMER0/1 (the high word 16 bits wide) and
    /// leaves MAIN_TIMER_ALARM_EN clear; WAKEUP_ENA's RTC_TIMER_TRIG_EN is what arms it. A target
    /// of 0 means none was written (WAKEUP_ENA resets with the timer bit set): a model choice,
    /// since what silicon does with an unwritten target is not measured.
    pub fn sleep_ticks_left(&self) -> Option<u64> {
        let s = self.sleep.as_ref()?;
        if s.asleep.is_none() || self.wake_enables() & TRIG_TIMER == 0 { return None; }
        let target = u64::from(self.ram.read(s.regs.slp_timer.1) & 0xffff) << 32 | u64::from(self.ram.read(s.regs.slp_timer.0));
        (target != 0).then(|| target.saturating_sub(self.slow_ticks))
    }

    /// The wake triggers whose condition holds now, with the EXT1 pads that meet it.
    /// `ext0_level`: the level of the pad EXT0 selects (`None`: no pad selected); `ext1_levels`:
    /// the levels of the RTC pads, bit n = RTC pad n.
    fn wake_conditions(&self, ext0_level: Option<bool>, ext1_levels: u32) -> (u32, u32) {
        let Some(s) = &self.sleep else { return (0, 0) };
        let regs = s.regs;
        let enabled = self.wake_enables();
        let mut active = 0;
        if enabled & TRIG_TIMER != 0 && self.sleep_ticks_left() == Some(0) { active |= TRIG_TIMER; }
        let conf = self.ram.read(regs.ext_wakeup_conf);
        // EXT0 is sensed in the RTC peripheral domain; EXT1 in the always-on RTC controller, so
        // it works with that domain off and its pads held (ESP-IDF v5.5.4 `ext1_wakeup_prepare`).
        let pwc = self.ram.read(regs.pwc);
        let rtc_periph_off = pwc & RTC_PERIPH_FORCE_PD != 0 || pwc & RTC_PERIPH_PD_EN != 0 && pwc & RTC_PERIPH_FORCE_PU == 0;
        if !rtc_periph_off && enabled & TRIG_EXT0 != 0 && ext0_level == Some(conf & EXT_WAKEUP0_LV != 0) { active |= TRIG_EXT0; }
        let mut ext1_pads = 0;
        if let (Some(ext1), true) = (&regs.ext1, enabled & TRIG_EXT1 != 0) {
            let sel = self.ram.read(ext1.sel) & ext1.pads;
            let high = conf & (1 << ext1.lv_bit) != 0;
            ext1_pads = sel & if high { ext1_levels } else { !ext1_levels };
            if ext1_pads != 0 { active |= TRIG_EXT1; }
        }
        (active, ext1_pads)
    }

    /// Wake triggers enabled for rejection whose condition already holds as the chip enters the
    /// sleep (SLP_REJECT_CONF). Silicon would refuse the sleep; that path is not measured.
    pub fn sleep_rejection(&self, kind: SleepKind, ext0_level: Option<bool>, ext1_levels: u32) -> u32 {
        let Some(light) = self.sleep.as_ref().and_then(|s| s.regs.light.as_ref()) else { return 0 };
        let conf = self.ram.read(light.reject_conf);
        let enabled = match kind { SleepKind::Deep => conf & DEEP_SLP_REJECT_EN != 0, SleepKind::Light => conf & LIGHT_SLP_REJECT_EN != 0 };
        if !enabled { return 0; }
        let (active, _) = self.wake_conditions(ext0_level, ext1_levels);
        active & (conf >> SLEEP_REJECT_ENA_SHIFT)
    }

    /// Wake the chip if a wake condition holds. The chip calls this whenever the RTC clock or an
    /// RTC pad level may have moved it. Returns whether it woke.
    pub fn poll_wake(&mut self, ext0_level: Option<bool>, ext1_levels: u32) -> bool {
        if self.asleep().is_none() { return false; }
        let (cause, ext1_pads) = self.wake_conditions(ext0_level, ext1_levels);
        if cause == 0 { return false; }
        self.wake(cause, ext1_pads);
        true
    }

    fn wake(&mut self, cause: u32, ext1_pads: u32) {
        let Some(s) = &mut self.sleep else { return };
        let Some(kind) = s.asleep.take() else { return };
        s.woke = Some((kind, cause));
        let regs = s.regs;
        let (cause_reg, cause_mask) = regs.wakeup_cause;
        self.ram.write(cause_reg, (self.ram.read(cause_reg) & !cause_mask) | (cause & cause_mask));
        self.ram.write(regs.state0, self.ram.read(regs.state0) & !SLEEP_EN);
        if let (Some(ext1), true) = (&regs.ext1, cause & TRIG_EXT1 != 0) { self.ram.write(ext1.status, ext1_pads); }
        if let Some(light) = &regs.light {
            // MAIN_TIMER_INT_RAW was measured set after a timer-woken light sleep on the watch.
            let timer = if cause & TRIG_TIMER != 0 { INT_MAIN_TIMER } else { 0 };
            let wake = if kind == SleepKind::Light { INT_SLP_WAKEUP } else { 0 };
            self.ram.write(light.int_raw, self.ram.read(light.int_raw) | timer | wake);
        }
        if kind == SleepKind::Deep { self.request_reset(RST_DEEPSLEEP); }
    }

    /// A guest write the sleep model owns; `false` when the register is not one of them.
    pub(crate) fn sleep_write(&mut self, off: u32, v: u32) -> bool {
        let Some(s) = &self.sleep else { return false };
        let regs = s.regs;
        if off == regs.state0 {
            self.ram.write(off, v);
            if v & SLEEP_EN != 0 && self.asleep().is_none() {
                let kind = if self.ram.read(regs.dig_pwc) & DG_WRAP_PD_EN != 0 { SleepKind::Deep } else { SleepKind::Light };
                if kind == SleepKind::Deep || regs.light.is_some() {
                    let s = self.sleep.as_mut().expect("sleep model present");
                    s.asleep = Some(kind);
                    s.entered = Some(kind);
                }
            }
            return true;
        }
        // A cause register of its own is read-only; one shared with WAKEUP_ENA is the chip's.
        if off == regs.wakeup_cause.0 && off != regs.wakeup_ena.0 { return true; }
        if let Some(ext1) = &regs.ext1 {
            if off == ext1.status { return true; }
            if off == ext1.sel {
                if v & (1 << ext1.status_clr) != 0 { self.ram.write(ext1.status, 0); }
                self.ram.write(off, v & !(1 << ext1.status_clr));
                return true;
            }
        }
        if let Some(light) = &regs.light {
            if off == light.int_clr { self.ram.write(light.int_raw, self.ram.read(light.int_raw) & !v); return true; }
            if off == light.int_st { return true; }
        }
        false
    }

    /// A guest read the sleep model answers.
    pub(crate) fn sleep_read(&self, off: u32) -> Option<u32> {
        let light = self.sleep.as_ref()?.regs.light.as_ref()?;
        (off == light.int_st).then(|| self.ram.read(light.int_raw) & self.ram.read(light.int_ena))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The ESP32-S3 layout (rtc_cntl_reg.h v5.5.4), as the S3 chip mounts it.
    const REGS: SleepRegs = SleepRegs {
        state0: 0x18, dig_pwc: 0x90, pwc: 0x88, slp_timer: (0x04, 0x08), wakeup_ena: (0x3c, 15),
        wakeup_cause: (0x130, 0x1ffff), ext_wakeup_conf: 0x64, wdt_pause_in_sleep: 1 << 9,
        ext1: Some(Ext1Regs { sel: 0xe0, pads: 0x3f_ffff, status_clr: 22, status: 0xe4, lv_bit: 31 }),
        light: Some(LightRegs { int_ena: 0x40, int_raw: 0x44, int_st: 0x48, int_clr: 0x4c, reject_conf: 0x68 }),
    };

    fn rtc() -> RtcCntl { RtcCntl::new().with_sleep(&REGS) }

    fn sleep(r: &mut RtcCntl, deep: bool, triggers: u32) {
        r.write(0x3c, triggers << 15);
        r.write(0x90, if deep { 1 << 31 } else { 0 });
        r.write(0x18, 1 << 31);
    }

    #[test]
    fn sleep_en_enters_deep_or_light_sleep_by_dg_wrap_pd_en() {
        let mut r = rtc();
        sleep(&mut r, true, TRIG_TIMER);
        assert_eq!(r.take_sleep_entry(), Some(SleepKind::Deep));
        assert_eq!(r.asleep(), Some(SleepKind::Deep));
        let mut r = rtc();
        sleep(&mut r, false, TRIG_TIMER);
        assert_eq!(r.take_sleep_entry(), Some(SleepKind::Light));
        assert_eq!(r.take_sleep_entry(), None, "an entry is taken once");
    }

    #[test]
    fn the_rtc_timer_wakes_a_deep_sleep_with_a_deepsleep_reset() {
        let mut r = rtc();
        r.write(0x04, 1000);
        sleep(&mut r, true, TRIG_TIMER);
        r.slow_ticks = 999;
        assert!(!r.poll_wake(None, 0));
        assert_eq!(r.sleep_ticks_left(), Some(1));
        r.slow_ticks = 1000;
        assert!(r.poll_wake(None, 0));
        assert_eq!(r.take_wake(), Some((SleepKind::Deep, TRIG_TIMER)));
        assert_eq!(r.read(0x130), 0x8, "SLP_WAKEUP_CAUSE, as measured after a timer wake");
        assert_eq!(r.read(0x18) & (1 << 31), 0, "SLEEP_EN clears");
        assert!(r.sw_reset);
        assert_eq!(r.reset_cause, RST_DEEPSLEEP);
        assert_eq!(r.read(0x3c), TRIG_TIMER << 15, "WAKEUP_ENA is kept (measured 0x00040000)");
    }

    #[test]
    fn a_light_sleep_wake_raises_the_wake_interrupt_and_resets_nothing() {
        let mut r = rtc();
        r.write(0x04, 10);
        sleep(&mut r, false, TRIG_TIMER);
        r.slow_ticks = 10;
        assert!(r.poll_wake(None, 0));
        assert!(!r.sw_reset);
        assert_eq!(r.read(0x44), 1 | 1 << 10, "SLP_WAKEUP_INT_RAW and MAIN_TIMER_INT_RAW");
        r.write(0x4c, 1);
        assert_eq!(r.read(0x44), 1 << 10, "INT_CLR clears the bits written");
        r.write(0x40, 1 << 10);
        assert_eq!(r.read(0x48), 1 << 10, "INT_ST is RAW & ENA");
    }

    #[test]
    fn the_rtc_watchdog_stands_still_in_a_sleep_only_when_told_to_pause() {
        const WDTCONFIG0: u32 = 0x98;
        const ENABLED_RESET_RTC: u32 = 1 << 31 | 4 << 28;
        for (pause, resets) in [(1 << 9, false), (0, true)] {
            let mut r = rtc();
            r.write(WDTCONFIG0 + 0x18, crate::wdt_stages::WDT_KEY);
            r.write(WDTCONFIG0 + 4, 100);
            r.write(WDTCONFIG0, ENABLED_RESET_RTC | pause);
            r.wdt_tick(60);
            r.write(0x04, 10_000);
            sleep(&mut r, false, TRIG_TIMER);
            r.wdt_tick(500);
            assert_eq!(r.sw_reset, resets, "pause {pause:#x}");
            if resets { continue; }
            r.slow_ticks = 10_000;
            assert!(r.poll_wake(None, 0));
            r.wdt_tick(39);
            assert!(!r.sw_reset, "the count goes on after the wake from where it stood");
            r.wdt_tick(1);
            assert!(r.sw_reset);
        }
    }

    #[test]
    fn ext0_wakes_on_its_level_and_ext1_records_the_pads() {
        let mut r = rtc();
        sleep(&mut r, true, TRIG_EXT0);
        assert!(!r.poll_wake(Some(true), 0), "EXT0_LV clear: a low level wakes");
        assert!(r.poll_wake(Some(false), 0));
        assert_eq!(r.read(0x130), 0x1);
        let mut r = rtc();
        r.write(0xe0, 1);
        sleep(&mut r, true, TRIG_EXT1);
        assert!(!r.poll_wake(None, 0x3f_ffff));
        assert!(r.poll_wake(None, 0x3f_fffe), "ANY_LOW: pad 0 low wakes");
        assert_eq!(r.read(0x130), 0x2);
        assert_eq!(r.read(0xe4), 0x1, "EXT_WAKEUP1_STATUS, as measured");
        r.write(0x130, 0);
        r.write(0xe4, 0);
        assert_eq!((r.read(0x130), r.read(0xe4)), (0x2, 0x1), "both read-only");
        r.write(0xe0, 1 | 1 << 22);
        assert_eq!((r.read(0xe4), r.read(0xe0)), (0, 1), "STATUS_CLR clears the status and is not stored");
    }

    #[test]
    fn a_powered_down_rtc_peripheral_domain_stops_ext0_but_not_ext1() {
        let mut r = rtc();
        r.write(0x88, RTC_PERIPH_PD_EN);
        sleep(&mut r, true, TRIG_EXT0);
        assert!(!r.poll_wake(Some(false), 0));
        r.write(0x88, RTC_PERIPH_PD_EN | RTC_PERIPH_FORCE_PU);
        assert!(r.poll_wake(Some(false), 0));
        let mut r = rtc();
        r.write(0x88, RTC_PERIPH_PD_EN);
        r.write(0xe0, 1);
        sleep(&mut r, true, TRIG_EXT1);
        assert!(r.poll_wake(None, 0x3f_fffe), "EXT1 lives in the always-on domain");
    }

    #[test]
    fn rejection_reports_an_enabled_source_already_active() {
        let mut r = rtc();
        r.write(0x04, 5);
        r.slow_ticks = 10;
        r.write(0x68, LIGHT_SLP_REJECT_EN | TRIG_TIMER << SLEEP_REJECT_ENA_SHIFT);
        sleep(&mut r, false, TRIG_TIMER);
        assert_eq!(r.sleep_rejection(SleepKind::Light, None, 0), TRIG_TIMER);
        assert_eq!(r.sleep_rejection(SleepKind::Deep, None, 0), 0, "deep-sleep rejection not enabled");
    }

    #[test]
    fn without_a_sleep_model_sleep_en_is_only_stored() {
        let mut r = RtcCntl::new();
        r.write(0x90, 1 << 31);
        r.write(0x18, 1 << 31);
        assert_eq!(r.take_sleep_entry(), None);
        assert_eq!(r.read(0x18), 1 << 31);
    }
}
