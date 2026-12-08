//! ESP32-S3 deep and light sleep against what was measured on a T-Watch Ultra (ESP-IDF v5.5.4
//! probe engine-sleep-detail): the registers are programmed as ESP-IDF's `rtc_sleep_init` and
//! `rtc_sleep_start` leave them, without a ROM.
use emu_core::{Bus, Core};
use esp_soc::{SocBus as _, Stop};

const IRAM: u32 = 0x4037_0000;
const RESET: u32 = 0x4000_0400;
const SPIN: [u8; 3] = [0x06, 0xff, 0xff]; // j .
const RTC: u32 = 0x6000_8000;
const TIMG0: u32 = 0x6001_f000;
/// RTC slow clock: 150 kHz, 1600 CPU cycles per tick at 240 MHz.
const CYCLES_PER_RTC_TICK: u64 = 1600;
const TRIG_EXT0: u32 = 1 << 0;
const TRIG_EXT1: u32 = 1 << 1;
const TRIG_GPIO: u32 = 1 << 2;
const TRIG_TIMER: u32 = 1 << 3;
const DRAM_WORD: u32 = 0x3fc9_5654;
const RTC_SLOW_WORD: u32 = 0x5000_0000;

fn machine() -> esp32s3::Machine {
    let mut m = esp32s3::machine([1, 2, 3, 4, 5, 6]);
    m.console.capture = true;
    m.bus.load_bytes(IRAM, &SPIN).unwrap();
    m.cores[0].pc = IRAM;
    m.cores[0].ps = 0;
    m
}

/// What `rtc_sleep_init` and `rtc_sleep_start` write before SLEEP_EN: the RTC memories forced on,
/// VDD_SPI powered down in deep sleep, the wake triggers, the timer's target `ticks` from now.
fn prepare(m: &mut esp32s3::Machine, deep: bool, triggers: u32, ticks: u64) {
    m.bus.write32(RTC + 0x88, (1 << 8) | (1 << 11)).unwrap();
    m.bus.write32(RTC + 0x7c, 1 << 21).unwrap();
    m.bus.flush_ticks();
    let target = m.bus.periph.rtc.slow_ticks + ticks;
    m.bus.write32(RTC + 0x04, target as u32).unwrap();
    m.bus.write32(RTC + 0x08, (target >> 32) as u32).unwrap();
    m.bus.write32(RTC + 0x3c, triggers << 15).unwrap();
    m.bus.write32(RTC + 0x90, if deep { 1 << 31 } else { 0 }).unwrap();
}

fn sleep_now(m: &mut esp32s3::Machine) { m.bus.write32(RTC + 0x18, 1 << 31).unwrap(); }

#[test]
fn a_timer_deep_sleep_stops_both_cores_and_wakes_through_a_deepsleep_reset() {
    let mut m = machine();
    m.bus.write32(DRAM_WORD, 0xc0de_0000).unwrap();
    m.bus.write32(RTC_SLOW_WORD, 0x1234_5678).unwrap();
    m.bus.psram[..4].copy_from_slice(&[1, 2, 3, 4]);
    prepare(&mut m, true, TRIG_TIMER, 150);
    sleep_now(&mut m);
    let (insns, ccount, start) = (m.insns(), m.cores[0].ccount, m.bus.cycles);
    m.max_cycles = start + 10 * 150 * CYCLES_PER_RTC_TICK;
    assert!(matches!(m.run(u64::MAX), Stop::SwReset));
    let slept = m.bus.cycles - start;
    assert!((150 * CYCLES_PER_RTC_TICK..151 * CYCLES_PER_RTC_TICK).contains(&slept), "woke after {slept} cycles");
    assert_eq!((m.insns(), m.cores[0].ccount), (insns, ccount), "the stopped cores neither ran nor counted");
    assert_eq!(m.bus.read32(RTC + 0x130).unwrap(), 0x8, "SLP_WAKEUP_CAUSE: timer");
    assert_eq!(m.reboot(), 5, "DEEPSLEEP_RESET");
    assert_eq!(m.bus.read32(RTC + 0x38).unwrap(), 0x0020_f145, "RESET_STATE, as measured after a deep-sleep wake");
    assert_eq!(m.bus.read32(RTC + 0x3c).unwrap(), TRIG_TIMER << 15, "WAKEUP_STATE, as measured");
    assert_eq!(m.cores[0].pc(), RESET);
    assert_eq!(m.bus.read32(RTC_SLOW_WORD).unwrap(), 0x1234_5678, "RTC memory forced on is kept");
    let ram = m.bus.read32(DRAM_WORD).unwrap();
    assert!(![0xc0de_0000, 0, u32::MAX].contains(&ram), "internal RAM is lost, neither zeros nor ones (measured): {ram:#x}");
    assert_ne!(&m.bus.psram[..4], &[1, 2, 3, 4], "VDD_SPI went down with the PSRAM's contents");
}

#[test]
fn every_deep_sleep_leaves_different_but_reproducible_contents() {
    let after_wakes = |wakes: usize| {
        let mut m = machine();
        let mut words = Vec::new();
        for _ in 0..wakes {
            prepare(&mut m, true, TRIG_TIMER, 1);
            sleep_now(&mut m);
            m.max_cycles = m.bus.cycles + 4 * CYCLES_PER_RTC_TICK;
            assert!(matches!(m.run(u64::MAX), Stop::SwReset));
            m.reboot();
            words.push(m.bus.read32(DRAM_WORD).unwrap());
            m.cores[0].pc = IRAM;
        }
        words
    };
    let twice = after_wakes(2);
    assert_ne!(twice[0], twice[1]);
    assert_eq!(after_wakes(2), twice, "the same run gives the same contents");
}

#[test]
fn a_light_sleep_freezes_cores_timer_groups_and_systimer_while_the_rtc_clock_runs() {
    let mut m = machine();
    m.bus.write32(TIMG0, (1 << 31) | (1 << 30) | (2 << 13)).unwrap(); // T0: on, counting up, APB/2
    m.max_cycles = 10_000;
    m.run(u64::MAX);
    prepare(&mut m, false, TRIG_TIMER, 75); // 0.5 ms
    sleep_now(&mut m);
    m.bus.flush_ticks();
    let p = &m.bus.periph;
    let (systimer, timer, rtc) = (p.systimer.unit[0], p.timg[0].t[0].count, p.rtc.slow_ticks);
    let (insns, pc, ccount, start) = (m.insns(), m.cores[0].pc(), m.cores[0].ccount, m.bus.cycles);
    m.max_cycles = start + 70 * CYCLES_PER_RTC_TICK;
    assert!(matches!(m.run(u64::MAX), Stop::Halted));
    m.bus.flush_ticks();
    let p = &m.bus.periph;
    assert_eq!(p.rtc.asleep(), Some(esp_periph::SleepKind::Light));
    assert_eq!((p.systimer.unit[0], p.timg[0].t[0].count), (systimer, timer), "digital timers stopped");
    assert!(p.rtc.slow_ticks >= rtc + 69, "the RTC clock goes on");
    assert_eq!((m.insns(), m.cores[0].pc(), m.cores[0].ccount), (insns, pc, ccount), "cores frozen");
    m.max_cycles = start + 200 * CYCLES_PER_RTC_TICK;
    assert!(matches!(m.run(u64::MAX), Stop::Halted), "a light sleep's wake resets nothing");
    m.bus.flush_ticks();
    let p = &m.bus.periph;
    assert_eq!(p.rtc.asleep(), None);
    assert_eq!(p.rtc.ram.read(0x44) & 1, 1, "SLP_WAKEUP_INT_RAW for rtc_sleep_start's poll");
    assert_eq!(p.rtc.ram.read(0x130), 0x8);
    let awake = 125 * CYCLES_PER_RTC_TICK;
    let counted = p.systimer.unit[0] - systimer;
    assert!(counted.abs_diff(awake / 15) < 200, "systimer counted only while awake: {counted}");
    assert!(m.insns() > insns, "core 0 runs again");
    assert_eq!(m.cores[0].pc(), IRAM, "where it was");
}

#[test]
fn boot_held_low_wakes_through_ext0_and_ext1() {
    for (trigger, cause) in [(TRIG_EXT0, 0x1), (TRIG_EXT1, 0x2)] {
        let mut m = machine();
        m.bus.gpio_set_input(0, true);
        m.bus.write32(RTC + 0x4dc, 0).unwrap(); // EXT0: RTC GPIO 0 (GPIO0)
        m.bus.write32(RTC + 0xe0, 1).unwrap(); // EXT1: GPIO0
        m.bus.write32(RTC + 0x64, 0).unwrap(); // both wake on a low level (ANY_LOW for EXT1)
        prepare(&mut m, true, trigger | TRIG_TIMER, 300 * 150_000);
        sleep_now(&mut m);
        m.max_cycles = m.bus.cycles + 100_000;
        assert!(matches!(m.run(u64::MAX), Stop::Halted), "released: asleep");
        m.bus.gpio_set_input(0, false);
        m.max_cycles = m.bus.cycles + 100_000;
        assert!(matches!(m.run(u64::MAX), Stop::SwReset));
        assert_eq!(m.bus.read32(RTC + 0x130).unwrap(), cause);
        m.reboot();
        assert_eq!(m.bus.gpio_input() & 1, 0, "the button is still held");
        if trigger == TRIG_EXT1 { assert_eq!(m.bus.read32(RTC + 0xe4).unwrap(), 0x1, "EXT1 status: GPIO0"); }
    }
}

#[test]
fn an_unmeasured_sleep_configuration_stops_a_strict_run() {
    let cases: [(&str, bool, u32, u32, u32); 3] = [
        ("wake triggers 0x4", true, TRIG_TIMER | TRIG_GPIO, 0, 0),
        ("crystal kept on", false, TRIG_TIMER, 0x0, 1 << 13),
        ("CPUs or digital peripherals", false, TRIG_TIMER, 0x90, 1 << 29),
    ];
    for (what, deep, triggers, reg, bit) in cases {
        let mut m = machine();
        m.bus.periph.misc.strict = true;
        prepare(&mut m, deep, triggers, 100);
        if bit != 0 { let v = m.bus.read32(RTC + reg).unwrap() | bit; m.bus.write32(RTC + reg, v).unwrap(); }
        assert!(m.bus.periph.misc.strict_fault.is_none());
        sleep_now(&mut m);
        let fault = m.bus.periph.misc.strict_fault.clone().unwrap_or_default();
        assert!(fault.contains(what), "{what}: {fault}");
    }
}

#[test]
fn waiting_on_a_pad_whose_driver_is_not_modelled_stops_a_strict_run() {
    for (trigger, select) in [(TRIG_EXT0, RTC + 0x4dc), (TRIG_EXT1, RTC + 0xe0)] {
        let mut m = machine();
        m.bus.periph.misc.strict = true;
        m.bus.periph.unmodelled_wake_pins = vec![(7, "a PMU interrupt line")];
        m.bus.write32(select, if trigger == TRIG_EXT0 { 7 << 27 } else { 1 << 7 }).unwrap();
        prepare(&mut m, true, trigger | TRIG_TIMER, 100);
        sleep_now(&mut m);
        let fault = m.bus.periph.misc.strict_fault.clone().unwrap_or_default();
        assert!(fault.contains("GPIO7, driven by a PMU interrupt line"), "{fault}");
    }
    let mut m = machine();
    m.bus.periph.misc.strict = true;
    m.bus.periph.unmodelled_wake_pins = vec![(7, "a PMU interrupt line")];
    m.bus.write32(RTC + 0xe0, 1).unwrap();
    prepare(&mut m, true, TRIG_EXT1 | TRIG_TIMER, 100);
    sleep_now(&mut m);
    assert!(m.bus.periph.misc.strict_fault.is_none(), "another pad is fine");
}

#[test]
fn a_usb_link_dropped_by_the_guest_comes_back_only_through_a_deep_sleep() {
    let mut m = machine();
    m.bus.write32(0x6003_8018, 0).unwrap(); // USB_SERIAL_JTAG_CONF0: pad disabled
    m.bus.write32(0x6003_8018, 1 << 14).unwrap();
    assert!(!m.bus.periph.usb.connected);
    m.bus.write32(RTC, 1 << 31).unwrap(); // RTC_CNTL_SW_SYS_RST
    m.max_cycles = m.bus.cycles + 1000;
    assert!(matches!(m.run(u64::MAX), Stop::SwReset));
    m.reboot();
    assert!(!m.bus.periph.usb.connected, "a software reset does not revive it (measured, ENG-G10)");
    m.cores[0].pc = IRAM;
    prepare(&mut m, true, TRIG_TIMER, 1);
    sleep_now(&mut m);
    m.max_cycles = m.bus.cycles + 4 * CYCLES_PER_RTC_TICK;
    assert!(matches!(m.run(u64::MAX), Stop::SwReset));
    m.reboot();
    assert!(m.bus.periph.usb.connected, "a deep sleep does (measured)");
}
