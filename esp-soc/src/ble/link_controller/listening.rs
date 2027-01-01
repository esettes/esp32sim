//! Scan windows of the ESP32-S3's link controller and what they receive, as measured on an S3
//! rev v0.2 with passive and active scans (docs/evidence/ble-s3-listening/README.md). The measurement
//! polled every 2 us, so the times below are good to about 2 us.
use super::air::Packet;
use super::{half, hex, put_half, BleLc, Received, PERIOD};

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

/// Half microseconds from the last bit of a packet to its receive descriptor and RX interrupt.
const DELIVERY: u64 = 10;
/// Half microseconds from a scan response's descriptor to the end of a window it held open.
const RESPONSE_TO_END: u64 = 10;

const RX: u32 = 1 << 2;
const START: u32 = 1 << 4;
const END: u32 = 1 << 5;
/// Event states, bits 5:3 of an entry's first halfword.
const ACCEPTED: u16 = 1;
const ACTIVE: u16 = 2;
const DONE: u16 = 3;
const ABORTED: u16 = 4;

/// Byte offsets in the control structure.
const FORMAT: usize = 0;
const FILTER: usize = 20;
const CHANNEL: usize = 22;
const LENGTH_CONFIGURED: usize = 26;
/// The length the hardware follows: writing 1 here is how the library stops a window.
const LENGTH: usize = 32;
const CONTROL_BYTES: usize = 90;
/// Channel halfword, bit 15: move to the next advertising channel after each window.
const HOP: u16 = 1 << 15;
const ACTIVE_SCAN: u16 = 9;
/// Filter halfword, bit 8: only the devices of the accept list are heard.
const ONLY_ACCEPTED: u16 = 1 << 8;

/// Status halfword of a packet received without errors, and the bit that the accept list adds.
const RECEIVED: u16 = 0x1000;
const ON_ACCEPT_LIST: u16 = 0x0800;

/// The accept list: 12 entries of a flags halfword and an address (r_lld_white_list_add and
/// lld_wl_search of ESP-IDF v5.5.5's libbtdm_app.a for the S3).
const ACCEPT_LIST: u32 = 0xc00;
const ACCEPT_ENTRIES: usize = 12;
/// Entry flags: in use, and on the accept list (the resolving list shares the entries' layout).
const ACCEPT_VALID: u16 = 1 << 15 | 1 << 1;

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
    channel: u16,
    /// Offset of the next receive descriptor. The register with the list's head only moves when the window ends.
    receive: u32,
    heard: u32,
    /// The packet that arrives next. It and the two times below are in half microseconds.
    packet: Option<Packet>,
    /// The receiver is free for a packet that starts from here on.
    free_from: u64,
    /// A scan response holds the window open until here.
    held_until: u64,
}

impl Window {
    /// The devices around have changed: look for the next packet again.
    pub(super) fn forget_packet(&mut self) { self.packet = None; }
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
            let mut arrives = None;
            if window.phase == Phase::Started {
                // The library shortens a window that is running; nothing else tells the hardware.
                let end = window.target / half_us + (u64::from(half(sram, window.control + LENGTH)) * LENGTH_UNIT).saturating_sub(EARLY_END);
                if window.packet.is_none() && !s.host.air.is_empty() { window.packet = s.host.air.next_advertisement(window.channel, window.free_from); }
                // An advertisement still on the air when the window ends is lost; a response is waited for.
                arrives = window.packet.filter(|p| p.is_response || p.end + DELIVERY <= end);
                window.due = arrives.map_or(end.max(window.held_until), |p| p.end + DELIVERY) * half_us;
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
                    window.receive = self.ram.read(0x024) & 0x7fff;
                    window.free_from = window.target / half_us;
                }
                Phase::Started if arrives.is_some() => if let Some(packet) = arrives { self.hear(&mut window, packet, sram); }
                Phase::Started => {
                    let channel = half(sram, window.control + CHANNEL);
                    s.observe(|| format!("[ble-scan] end_hus={} channel={} heard={}", now / half_us, channel & 63, window.heard));
                    if window.heard != 0 { self.ram.write(0x024, window.receive); }
                    let next = match channel & 63 { 37 => 38, 38 => 39, _ => 37 };
                    put_half(sram, window.control + CHANNEL, (channel & !63) | next);
                    set_state(sram, window.entry, DONE);
                    s.raise(END);
                    continue;
                }
            }
            if let Some(s) = &mut self.state { s.listening = Some(window); }
        }
    }

    /// Take a packet that has arrived whole and, in an active scan, wait for the response to it.
    fn hear(&mut self, window: &mut Window, packet: Packet, sram: &mut [u8]) {
        window.packet = None;
        window.free_from = packet.end;
        let Some(s) = &self.state else { return };
        let (pdu, rssi) = (s.host.air.pdu(packet), s.host.air.rssi(packet));
        let mut status = RECEIVED;
        if half(sram, window.control + FILTER) & ONLY_ACCEPTED != 0 {
            if !self.accepts(&pdu[2..8], s.host.air.addr_type(packet), sram) { return }
            status |= ON_ACCEPT_LIST;
        }
        let received = Received { status, activity: half(sram, window.control + 2) & 31, channel: window.channel as u8, rssi, start: packet.start, pdu };
        let delivered = self.deliver(window.receive, &received, sram);
        let line = s.pub_log.then(|| format!("[ble-scan] hus={} channel={} rssi={rssi} pdu={}", packet.start, window.channel, hex(pdu)));
        let asks = !packet.is_response && half(sram, window.control + FORMAT) & 31 == ACTIVE_SCAN;
        let response = asks.then(|| s.host.air.response_to(packet));
        let enabled = self.ram.read(0x00c) & RX != 0;
        let Some(s) = &mut self.state else { return };
        match delivered {
            Ok(next) => {
                window.receive = next;
                window.heard += 1;
                if enabled { s.raise(RX); } else { s.raw |= RX; }
                if let Some(line) = line { s.observe(|| line); }
            }
            Err(what) => s.unmodelled(|| format!("BLE packet that cannot be received: {what}")),
        }
        window.packet = response;
        if packet.is_response { window.held_until = packet.end + DELIVERY + RESPONSE_TO_END; }
    }

    /// Whether the accept list in the exchange memory holds this address.
    fn accepts(&self, address: &[u8], addr_type: u8, sram: &[u8]) -> bool {
        let Some(list) = self.mapped(ACCEPT_LIST, ACCEPT_ENTRIES * 8, sram) else { return false };
        sram[list..list + ACCEPT_ENTRIES * 8].as_chunks::<8>().0.iter().any(|entry| {
            let flags = half(entry, 0);
            flags & ACCEPT_VALID == ACCEPT_VALID && (flags >> 14 & 1) as u8 == addr_type && entry[2..8] == *address
        })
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
        Ok(Window {
            entry, control, target, due: target - LEAD * half_us, phase: Phase::Accepted,
            channel: channel & 63, receive: 0, heard: 0, packet: None, free_from: 0, held_until: 0,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use super::super::air::Air;
    use super::super::{BleChip, BleLcLayout, Nearby, REQUEST};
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

    const RING: usize = IN_SRAM + 0x1000;
    const BUFFERS: u16 = 0x7800;
    /// `programmed` with a ring of three receive descriptors and these devices around.
    fn receiving(format: u16, length: u16, devices: &[&str]) -> (BleLc, Vec<u8>) {
        let (mut d, mut sram) = programmed(format, length);
        for (i, start) in [(2, 0xc00), (3, 0x1000u32), (18, 0x7800)] { d.write(0x204 + i * 4, (start / 4) << 18 | (0x22000 + start / 4)); }
        d.write(0x024, 0x1000);
        for i in 0..3u16 {
            let rx = RING + usize::from(i) * 20;
            put_half(&mut sram, rx, 0x1000 + (i + 1) % 3 * 20);
            put_half(&mut sram, rx + 18, BUFFERS + i * 40);
        }
        let devices: Vec<_> = devices.iter().map(|spec| Nearby::parse(spec).unwrap()).collect();
        d.set_nearby(&devices).unwrap();
        (d, sram)
    }
    /// When the first packet on channel 39 after the window opens starts and ends, and the response to it.
    fn first_packet(devices: &[&str]) -> (Packet, Packet) {
        let mut air = Air::new(&devices.iter().map(|spec| Nearby::parse(spec).unwrap()).collect::<Vec<_>>());
        let packet = air.next_advertisement(39, TARGET).unwrap();
        (packet, air.response_to(packet))
    }
    const THERMO: &str = "name=Thermo,rssi=-70,addr=c4:aa:01:02:03:04,rsp=03030918";

    #[test]
    fn an_active_scan_receives_the_advertisement_and_then_the_response() {
        let (mut d, mut sram) = receiving(0x0209, 400, &[THERMO]);
        d.write(0x00c, RX | END);
        d.service(&mut sram);
        let (advertisement, response) = first_packet(&[THERMO]);
        run_to(&mut d, &mut sram, advertisement.end + DELIVERY - 1);
        assert_eq!((half(&sram, RING) & 0x8000, d.irq_sources()), (0, 0));
        run_to(&mut d, &mut sram, advertisement.end + DELIVERY);
        assert_eq!((half(&sram, RING), d.irq_sources()), (0x8000 | 0x1014, 1));
        // Status, header (ADV_SCAN_IND from a random address, 17 bytes), channel 39 and -70 dBm.
        assert_eq!([2, 4, 6].map(|at| half(&sram, RING + at)), [RECEIVED, 0x1146, 0x27ba]);
        let buffer = IN_SRAM + usize::from(BUFFERS);
        assert_eq!(&sram[buffer..buffer + 9], [4, 3, 2, 1, 0xaa, 0xc4, 2, 1, 6]);
        assert_eq!((d.read(0x2d8) >> 10 & RX, d.read(0x024)), (RX, 0x1000)); // the register waits for the end
        run_to(&mut d, &mut sram, response.end + DELIVERY);
        assert_eq!([2, 4, 6].map(|at| half(&sram, RING + 20 + at)), [RECEIVED, 0x0a44, 0x27ba]);
        assert_eq!(&sram[buffer + 46..buffer + 50], [3, 3, 9, 0x18]);
        assert_eq!(half(&sram, RING + 40) & 0x8000, 0);
        put_half(&mut sram, CONTROL + LENGTH, 1);
        d.service(&mut sram);
        run_to(&mut d, &mut sram, response.end + DELIVERY + RESPONSE_TO_END);
        assert_eq!((state(&sram), d.read(0x024)), (DONE, 0x1028));
        assert_eq!(d.take_unmodelled(), None);
    }

    #[test]
    fn a_window_waits_for_a_response_but_not_for_an_advertisement() {
        let (advertisement, response) = first_packet(&[THERMO]);
        // The length in units that ends the window just after the advertisement came, and the time it would end.
        let length = (advertisement.end + DELIVERY + EARLY_END - TARGET).div_ceil(LENGTH_UNIT);
        let end = TARGET + length * LENGTH_UNIT - EARLY_END;
        assert!(end < response.end);
        for (format, length, heard, ends) in [(9, length, 2, response.end + DELIVERY + RESPONSE_TO_END), (8, length, 1, end), (9, length - 1, 0, end - LENGTH_UNIT)] {
            let (mut d, mut sram) = receiving(format, length as u16, &[THERMO]);
            d.service(&mut sram);
            run_to(&mut d, &mut sram, ends - 1);
            assert_eq!(state(&sram), ACTIVE);
            run_to(&mut d, &mut sram, ends);
            assert_eq!((state(&sram), d.read(0x024)), (DONE, 0x1000 + heard * 20), "format {format} length {length}");
        }
    }

    #[test]
    fn only_the_accept_list_is_heard_when_the_window_asks_for_it() {
        let other = "name=Other,addr=c4:aa:01:02:03:05";
        for (flags, heard) in [(0xc002u16, true), (0xc000, false), (0x4002, false), (0x8002, false)] {
            let (mut d, mut sram) = receiving(8, 400, &[THERMO, other]);
            put_half(&mut sram, CONTROL + FILTER, 0x0041 | ONLY_ACCEPTED);
            let entry = IN_SRAM + ACCEPT_LIST as usize + 3 * 8;
            put_half(&mut sram, entry, flags);
            sram[entry + 2..entry + 8].copy_from_slice(&[4, 3, 2, 1, 0xaa, 0xc4]);
            d.service(&mut sram);
            run_to(&mut d, &mut sram, TARGET + 400 * LENGTH_UNIT);
            let filled: Vec<_> = (0..3).map(|i| RING + i * 20).filter(|&rx| half(&sram, rx) & 0x8000 != 0).collect();
            assert_eq!(!filled.is_empty(), heard, "{flags:#x}");
            for rx in filled { assert_eq!((half(&sram, rx + 2), half(&sram, rx + 6) as u8 as i8), (RECEIVED | ON_ACCEPT_LIST, -70)); }
            assert_eq!(d.take_unmodelled(), None);
        }
    }

    #[test]
    fn a_full_ring_is_reported_and_the_devices_can_change_while_listening() {
        let (mut d, mut sram) = receiving(8, 1600, &[THERMO, "name=Scale"]);
        d.service(&mut sram);
        run_to(&mut d, &mut sram, TARGET + 500_000);
        assert!(d.take_unmodelled().is_some_and(|what| what.contains("still owned by guest")));
        let (mut d, mut sram) = receiving(8, 1600, &["name=Scale", THERMO]);
        d.service(&mut sram);
        run_to(&mut d, &mut sram, TARGET);
        d.set_nearby(&[]).unwrap();
        run_to(&mut d, &mut sram, TARGET + 1600 * LENGTH_UNIT);
        assert_eq!((state(&sram), d.read(0x024), half(&sram, RING) & 0x8000), (DONE, 0x1000, 0));
    }

    #[test]
    fn the_devices_around_outlive_a_reset_and_start_over_with_the_clock() {
        let (mut d, _) = receiving(8, 160, &[THERMO]);
        let first = |d: &mut BleLc| d.state.as_mut().unwrap().host.air.next_advertisement(37, 0).unwrap().start;
        let start = first(&mut d);
        d.state.as_mut().unwrap().host.air.next_advertisement(37, 10_000_000);
        d.reset_controller();
        assert_eq!(first(&mut d), start);
        let mut rebooted = BleLc::new(LAYOUT);
        assert!(rebooted.set_nearby(&[]).is_err());
        rebooted.enable();
        rebooted.keep_host(&mut d);
        assert_eq!(first(&mut rebooted), start);
        let mut c3 = BleLc::new(BleLcLayout { chip: BleChip::C3, ..LAYOUT });
        c3.enable();
        assert!(c3.set_nearby(&[]).is_err());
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
