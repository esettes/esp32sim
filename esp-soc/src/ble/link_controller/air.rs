//! Invented advertisers (`peer::Nearby`) on the air around the link controller: when each one
//! transmits, and what a receiver on one advertising channel hears. Times are half microseconds of
//! the controller's clock. The advertisers follow the Bluetooth specification (Vol 6 Part B 4.4.2);
//! no radio is modelled: no distance, noise or collision, and every scan request is answered.
use super::super::peer::Nearby;

/// Advertising interval of every invented device: 100 ms, plus the specification's random 0 to 10 ms.
const INTERVAL: u64 = 200_000;
const DELAY: u64 = 20_000;
/// From the end of a packet on one channel to the next channel, leaving room for a scan request.
const CHANNEL_GAP: u64 = 600;
/// T_IFS, 150 us.
const IFS: u64 = 300;
/// Header and payload of a scan request.
const SCAN_REQUEST: usize = 14;
const ADV_SCAN_IND: u8 = 6;
const SCAN_RSP: u8 = 4;
/// Header bit TxAdd: the advertiser's address is random.
const RANDOM: u8 = 1 << 6;

/// Time on the air of a packet on the 1M PHY: preamble, access address and CRC around `len` bytes.
pub(super) fn airtime(len: usize) -> u64 { 8 * (len as u64 + 8) * 2 }

/// A packet that reaches the antenna.
#[derive(Clone, Copy)]
pub(super) struct Packet {
    device: usize,
    pub(super) is_response: bool,
    pub(super) start: u64,
    pub(super) end: u64,
}

struct Advertiser {
    rssi: i8,
    addr_type: u8,
    /// Whole packets, header first.
    advertisement: Vec<u8>,
    response: Vec<u8>,
    /// Start of the next advertising event, and the state of its delays.
    event: u64,
    random: u64,
}

impl Advertiser {
    fn new(device: &Nearby) -> Advertiser {
        let packet = |kind: u8, data: &[u8]| {
            let mut pdu = vec![kind | if device.addr_type == 0 { 0 } else { RANDOM }, 6 + data.len() as u8];
            pdu.extend_from_slice(&device.addr);
            pdu.extend_from_slice(data);
            pdu
        };
        let mut advertiser = Advertiser {
            rssi: device.rssi, addr_type: device.addr_type,
            advertisement: packet(ADV_SCAN_IND, &device.adv), response: packet(SCAN_RSP, &device.scan_response),
            event: 0, random: 0,
        };
        advertiser.restart();
        advertiser
    }
    fn restart(&mut self) {
        // FNV-1a of the address: each device has its own phase and delays, the same in every run.
        self.random = self.advertisement[2..8].iter().fold(0xcbf2_9ce4_8422_2325, |h, &b| (h ^ u64::from(b)).wrapping_mul(0x100_0000_01b3)) | 1;
        self.event = self.next_random() % INTERVAL;
    }
    /// xorshift64.
    fn next_random(&mut self) -> u64 {
        self.random ^= self.random << 13;
        self.random ^= self.random >> 7;
        self.random ^= self.random << 17;
        self.random
    }
    /// When the first packet on `channel` at or after `from` starts.
    fn next_on(&mut self, channel: u16, from: u64) -> u64 {
        let offset = u64::from(channel - 37) * (airtime(self.advertisement.len()) + CHANNEL_GAP);
        while self.event + offset < from { self.event += INTERVAL + self.next_random() % (DELAY + 1); }
        self.event + offset
    }
}

/// The devices around. Empty, it costs one check per scan window.
#[derive(Default)]
pub(super) struct Air { devices: Vec<Advertiser> }

impl Air {
    pub(super) fn new(devices: &[Nearby]) -> Air { Air { devices: devices.iter().map(Advertiser::new).collect() } }
    pub(super) fn is_empty(&self) -> bool { self.devices.is_empty() }
    /// Start over with the controller's clock, which a reset puts back to 0.
    pub(super) fn restart(&mut self) { for d in &mut self.devices { d.restart(); } }
    /// The first advertisement on `channel` (37 to 39) that starts at `from` or later. Of two at
    /// once the receiver follows the one that started first. `from` must not go back.
    pub(super) fn next_advertisement(&mut self, channel: u16, from: u64) -> Option<Packet> {
        let (start, device) = self.devices.iter_mut().enumerate().map(|(i, d)| (d.next_on(channel, from), i)).min()?;
        Some(Packet { device, is_response: false, start, end: start + airtime(self.devices[device].advertisement.len()) })
    }
    /// The advertiser's answer to a scan request sent 150 us after its packet.
    pub(super) fn response_to(&self, advertisement: Packet) -> Packet {
        let start = advertisement.end + IFS + airtime(SCAN_REQUEST) + IFS;
        Packet { device: advertisement.device, is_response: true, start, end: start + airtime(self.devices[advertisement.device].response.len()) }
    }
    pub(super) fn pdu(&self, packet: Packet) -> &[u8] {
        let device = &self.devices[packet.device];
        if packet.is_response { &device.response } else { &device.advertisement }
    }
    pub(super) fn rssi(&self, packet: Packet) -> i8 { self.devices[packet.device].rssi }
    pub(super) fn addr_type(&self, packet: Packet) -> u8 { self.devices[packet.device].addr_type }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn air(specs: &[&str]) -> Air { Air::new(&specs.iter().map(|s| Nearby::parse(s).unwrap()).collect::<Vec<_>>()) }

    #[test]
    fn a_device_advertises_every_100_to_110_ms_and_the_same_in_every_run() {
        let times = |air: &mut Air| {
            let mut from = 0;
            (0..200).map(|_| { let p = air.next_advertisement(38, from).unwrap(); from = p.end; p.start }).collect::<Vec<_>>()
        };
        let mut one = air(&["name=Thermo"]);
        let first = times(&mut one);
        assert!(first.windows(2).all(|w| (INTERVAL..=INTERVAL + DELAY).contains(&(w[1] - w[0]))));
        assert_ne!(first[1] - first[0], first[2] - first[1]);
        one.restart();
        assert_eq!(times(&mut one), first);
        assert_eq!(times(&mut air(&["name=Thermo"])), first);
        assert_ne!(times(&mut air(&["name=Scale"])), first);
    }

    #[test]
    fn the_three_channels_follow_each_other_and_a_long_silence_skips_events() {
        let mut a = air(&["name=Thermo"]);
        let start = |a: &mut Air, channel, from| a.next_advertisement(channel, from).unwrap().start;
        let first = start(&mut a, 37, 0);
        let step = airtime(2 + 6 + 3 + 8) + CHANNEL_GAP;
        assert_eq!([start(&mut a, 38, 0), start(&mut a, 39, 0)], [first + step, first + 2 * step]);
        let hour = 3600 * 2_000_000;
        assert!((hour..=hour + INTERVAL + DELAY).contains(&start(&mut a, 37, hour)));
    }

    #[test]
    fn packets_carry_the_device_and_a_response_follows_the_request() {
        let mut a = air(&["adv=020106,rsp=0309 41".replace(' ', "").as_str(), "name=B,type=public,addr=00:11:22:33:44:55,rssi=-90"]);
        let first = a.next_advertisement(37, 0).unwrap();
        let second = a.next_advertisement(37, first.start + 1).unwrap();
        let (random, public) = if a.addr_type(first) == 1 { (first, second) } else { (second, first) };
        assert_eq!((a.pdu(random)[0], a.pdu(random)[1], &a.pdu(random)[8..]), (0x46, 9, &[2, 1, 6][..]));
        assert_eq!((&a.pdu(public)[..8], a.rssi(public)), (&[6, 12, 0x55, 0x44, 0x33, 0x22, 0x11, 0][..], -90));
        let response = a.response_to(random);
        // 150 us, a request of 176 us, 150 us.
        assert_eq!(response.start - random.end, 2 * 476);
        assert_eq!((a.pdu(response)[0], &a.pdu(response)[8..]), (0x44, &[3, 9, 0x41][..]));
        assert_eq!(a.pdu(a.response_to(public)), [4, 6, 0x55, 0x44, 0x33, 0x22, 0x11, 0]);
        assert!(air(&[]).next_advertisement(37, 0).is_none());
    }
}
