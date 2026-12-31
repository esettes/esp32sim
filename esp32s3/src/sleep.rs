//! ESP32-S3 sleep: what a deep or light sleep does to the chip around the RTC controller, whose
//! own side (entry, wake sources, wake cause) is the shared `esp_periph::rtc_sleep`.
//!
//! Measured on a T-Watch Ultra (ESP32-S3 v0.2, ESP-IDF v5.5.4 probe engine-sleep-detail):
//! - deep sleep loses internal RAM, whose contents after the wake are neither zeros nor ones;
//!   a software CPU reset keeps it;
//! - a deep-sleep wake reports DEEPSLEEP (5) for both CPUs, SLP_WAKEUP_CAUSE 0x8 (timer), 0x1
//!   (EXT0) or 0x2 (EXT1), and RESET_STATE 0x0020f145;
//! - in a light sleep (crystal not forced on) the timer-group watchdog and the systimer stop and
//!   resume where they were, while the RTC clock goes on;
//! - after a light sleep the USB Serial/JTAG console does not come back until a deep sleep;
//! - BOOT (GPIO0) held low through a deep-sleep wake does not select download mode.
//!
//! What was not measured is a strict-mode fault here, not a guess.
use crate::bus::{SocBus, SRC_PSRAM, SRC_SRAM};
use crate::periph::Peripherals;
use emu_core::ClockDomain;
use esp_periph::{Device, Ext1Regs, LightRegs, SleepKind, SleepRegs, TRIG_EXT0, TRIG_EXT1, TRIG_TIMER};

/// ESP-IDF v5.5.4 soc/esp32s3/register/soc/rtc_cntl_reg.h: STATE0 0x18, SLP_TIMER0/1 0x04/0x08,
/// WAKEUP_STATE 0x3c (WAKEUP_ENA [31:15]), INT_ENA/RAW/ST/CLR 0x40-0x4c, EXT_WAKEUP_CONF 0x64,
/// SLP_REJECT_CONF 0x68, PWC 0x88, DIG_PWC 0x90, EXT_WAKEUP1 0xe0 (SEL [21:0], STATUS_CLR 22),
/// EXT_WAKEUP1_STATUS 0xe4, SLP_WAKEUP_CAUSE 0x130 [16:0]; EXT_WAKEUP1_LV is bit 31.
pub(crate) static S3_SLEEP: SleepRegs = SleepRegs {
    state0: 0x18, dig_pwc: 0x90, pwc: 0x88, slp_timer: (0x04, 0x08), wakeup_ena: (0x3c, 15),
    wakeup_cause: (0x130, 0x1_ffff), ext_wakeup_conf: 0x64, wdt_pause_in_sleep: 1 << 9,
    ext1: Some(Ext1Regs { sel: EXT_WAKEUP1, pads: 0x3f_ffff, status_clr: 22, status: 0xe4, lv_bit: 31 }),
    light: Some(LightRegs { int_ena: 0x40, int_raw: 0x44, int_st: 0x48, int_clr: 0x4c, reject_conf: 0x68 }),
};

/// WAKEUP_STATE's reset value: WAKEUP_ENA = 0b1100 (rtc_cntl_reg.h:571; measured 0x00060000).
pub(crate) const WAKEUP_STATE_RESET: u32 = 0b1100 << 15;
/// RTC_IO_EXT_WAKEUP0 (DR_REG_RTCIO_BASE + 0xdc, inside the RTC block): SEL [31:27], an RTC GPIO.
const RTCIO_EXT_WAKEUP0: u32 = 0x4dc;
/// RTC GPIO n is GPIO n for n = 0..21 on the S3 (soc/esp32s3/rtc_io_periph.c).
const RTC_PADS: u64 = 0x3f_ffff;
/// RTC_CNTL_EXT_WAKEUP1 (EXT1 pad selection, bits 21:0).
const EXT_WAKEUP1: u32 = 0xe0;
const MODELLED_TRIGGERS: u32 = TRIG_TIMER | TRIG_EXT0 | TRIG_EXT1;
/// OPTIONS0.XTL_FORCE_PU (bit 13); DIG_PWC CPU_TOP_PD_EN (29) and DG_PERI_PD_EN (28).
const OPTIONS0_XTL_FORCE_PU: u32 = 1 << 13;
const DIG_PWC_CPU_TOP_PD_EN: u32 = 1 << 29;
const DIG_PWC_DG_PERI_PD_EN: u32 = 1 << 28;
/// PWC FASTMEM_FORCE_LPU (8) and SLOWMEM_FORCE_LPU (11): RTC memories powered through the sleep.
const PWC_RTC_MEM_FORCE_LPU: u32 = (1 << 8) | (1 << 11);
/// SDIO_CONF (0x7c): XPD_SDIO 31, SDIO_FORCE 22, SDIO_PD_EN 21 (the VDD_SPI regulator, which
/// powers the flash and the in-package PSRAM).
const SDIO_CONF: u32 = 0x7c;
const SDIO_XPD: u32 = 1 << 31;
const SDIO_FORCE: u32 = 1 << 22;
const SDIO_PD_EN: u32 = 1 << 21;
/// RESET_STATE bits the watch reads after every reset it was measured through: STAT_VECTOR_SEL
/// for both CPUs (12-13) and RESET_FLAG for both CPUs (14-15) (rtc_cntl_reg.h:473-571).
pub(crate) const RESET_STATE_FLAGS: u32 = 0xf << 12;
/// RESET_FLAG_JTAG_APPCPU (bit 21), measured set after every deep-sleep wake and clear before
/// the first one. Why the wake sets it is not known.
pub(crate) const RESET_STATE_DEEP_SLEEP_JTAG_FLAG: u32 = 1 << 21;
/// Seed of the contents that powered-down RAM shows after a deep-sleep wake, combined with the
/// wake's ordinal so that every wake differs. Silicon's contents are undefined (measured: not
/// kept, not zeros, not ones); these are deterministic so that runs reproduce.
pub(crate) const LOST_RAM_SEED: u64 = 0x5EE9_D5EE_9000_0001;

impl Peripherals {
    /// The level of the pad EXT0 selects, and the RTC pads' levels (bit n = RTC GPIO n).
    fn rtc_pad_levels(&self) -> (Option<bool>, u32) {
        let pad = u64::from(self.rtc.ram.read(RTCIO_EXT_WAKEUP0) >> 27);
        let ext0 = (pad < 22).then(|| self.gpio.input & (1 << pad) != 0);
        (ext0, (self.gpio.input & RTC_PADS) as u32)
    }

    /// Wake if a wake condition holds; true when it woke.
    pub(crate) fn poll_sleep_wake(&mut self) -> bool {
        if self.rtc.asleep().is_none() { return false; }
        let (ext0, ext1) = self.rtc_pad_levels();
        self.rtc.poll_wake(ext0, ext1)
    }

    /// After a write to the RTC block: check a sleep the guest started against what is modelled,
    /// then wake at once if a wake condition already holds.
    pub(crate) fn after_rtc_write(&mut self) {
        let Some(kind) = self.rtc.take_sleep_entry() else { return };
        self.check_sleep_entry(kind);
        self.poll_sleep_wake();
    }

    fn check_sleep_entry(&mut self, kind: SleepKind) {
        let other = self.rtc.wake_enables() & !MODELLED_TRIGGERS;
        if other != 0 {
            self.misc.unmodelled("sleep", format!("{kind:?} sleep with wake triggers {other:#x} (WAKEUP_ENA): only the RTC timer, EXT0 and EXT1 are modelled"), "those triggers never wake it");
        }
        self.check_wake_pads(kind);
        let (ext0, ext1) = self.rtc_pad_levels();
        let rejected = self.rtc.sleep_rejection(kind, ext0, ext1);
        if rejected != 0 {
            self.misc.unmodelled("sleep", format!("{kind:?} sleep rejected by triggers {rejected:#x} already active: sleep rejection is not modelled"), "the chip sleeps and wakes at once");
        }
        let ram = &self.rtc.ram;
        match kind {
            SleepKind::Deep => {
                let pwc = ram.read(0x88);
                if pwc & PWC_RTC_MEM_FORCE_LPU != PWC_RTC_MEM_FORCE_LPU {
                    self.misc.unmodelled("sleep", format!("deep sleep with the RTC memories not forced on (PWC {pwc:#x}): their retention is not modelled"), "RTC memory is kept");
                }
                if self.vdd_spi_kept_in_deep_sleep() {
                    let conf = self.rtc.ram.read(SDIO_CONF);
                    self.misc.unmodelled("sleep", format!("deep sleep with VDD_SPI kept on (SDIO_CONF {conf:#x}): PSRAM retention is not modelled"), "PSRAM contents are lost");
                }
            }
            SleepKind::Light => {
                let dig_pwc = ram.read(0x90);
                if dig_pwc & (DIG_PWC_CPU_TOP_PD_EN | DIG_PWC_DG_PERI_PD_EN) != 0 {
                    self.misc.unmodelled("sleep", format!("light sleep powering down the CPUs or digital peripherals (DIG_PWC {dig_pwc:#x}) is not modelled"), "they keep their state");
                }
                if ram.read(0x0) & OPTIONS0_XTL_FORCE_PU != 0 {
                    self.misc.unmodelled("sleep", "light sleep with the crystal kept on (OPTIONS0.XTL_FORCE_PU) is not measured".into(), "digital clocks stop as with the crystal off");
                }
            }
        }
    }

    /// EXT0 or EXT1 waiting on a pad whose driver the board does not model would never wake.
    /// RTC pad n is GPIO n on the S3.
    fn check_wake_pads(&mut self, kind: SleepKind) {
        let enabled = self.rtc.wake_enables();
        let mut pads = 0u64;
        if enabled & TRIG_EXT0 != 0 {
            pads |= 1 << (self.rtc.ram.read(RTCIO_EXT_WAKEUP0) >> 27);
        }
        if enabled & TRIG_EXT1 != 0 {
            pads |= u64::from(self.rtc.ram.read(EXT_WAKEUP1)) & RTC_PADS;
        }
        let waited: Vec<(u8, &'static str)> = self.unmodelled_wake_pins.iter().copied().filter(|&(pin, _)| pads & (1 << pin) != 0).collect();
        for (pin, device) in waited {
            self.misc.unmodelled("sleep", format!("{kind:?} sleep woken by GPIO{pin}, driven by {device}, whose wake signal is not modelled"), "it never wakes the chip");
        }
    }

    /// VDD_SPI stays on through a deep sleep when software forces it on (SDIO_FORCE with
    /// XPD_SDIO), or when the sleep state machine is told not to power it down (SDIO_PD_EN clear).
    pub(crate) fn vdd_spi_kept_in_deep_sleep(&self) -> bool {
        let conf = self.rtc.ram.read(SDIO_CONF);
        if conf & SDIO_FORCE != 0 { conf & SDIO_XPD != 0 } else { conf & SDIO_PD_EN == 0 }
    }

    /// Device time while asleep: the crystal and PLL are off, so every digital clock stops (the
    /// timer groups and the systimer were measured stopped); the RTC slow clock goes on.
    pub(crate) fn tick_asleep(&mut self, cycles: u64) -> bool {
        let mut rtc_ticks = 0;
        self.clock_advance(cycles, |domain, ticks| if domain == ClockDomain::RtcSlow { rtc_ticks += ticks });
        Device::tick(&mut self.rtc, rtc_ticks);
        self.poll_sleep_wake()
    }

    /// CPU cycles until the RTC timer's wake target, the one device event while asleep.
    pub(crate) fn cycles_until_wake(&self) -> u32 {
        let div = esp_periph::__divider(&Self::CLOCKS, ClockDomain::RtcSlow);
        self.rtc.sleep_ticks_left().map_or(u32::MAX, |ticks| ticks.saturating_mul(div).min(u64::from(u32::MAX)) as u32)
    }
}

impl SocBus {
    /// Wake on a pad level the host or the board changed.
    pub(crate) fn poll_sleep_wake(&mut self) {
        if self.periph.poll_sleep_wake() { self.irq_dirty = true; }
    }

    /// Internal SRAM, and the PSRAM when VDD_SPI went down, lose their contents in a deep sleep:
    /// fill them with deterministic data that is neither the old contents nor a constant.
    pub(crate) fn lose_powered_down_memory(&mut self, psram_lost: bool) {
        self.deep_sleep_wakes += 1;
        let mut state = LOST_RAM_SEED ^ self.deep_sleep_wakes;
        fill_undefined(&mut self.sram, &mut state);
        self.note_written(SRC_SRAM, 0, self.sram.len());
        if psram_lost {
            fill_undefined(&mut self.psram, &mut state);
            self.note_written(SRC_PSRAM, 0, self.psram.len());
        }
    }
}

/// splitmix64 (Steele, Lea and Flood, 2014): a fast, well-mixed sequence from one seed.
fn fill_undefined(memory: &mut [u8], state: &mut u64) {
    for chunk in memory.chunks_mut(8) {
        *state = state.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = *state;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^= z >> 31;
        chunk.copy_from_slice(&z.to_le_bytes()[..chunk.len()]);
    }
}

