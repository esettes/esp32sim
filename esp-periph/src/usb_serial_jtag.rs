//! USB Serial/JTAG controller: the console on every module with a USB port.
use crate::device::{Device, WriteEffect};
use crate::regram::RegRam;
use emu_core::ClockDomain;

// ------------------------------------------------------------------ USB Serial/JTAG
/// the USB full-speed bulk packet size the Serial/JTAG device presents to the host
pub const USB_PACKET: usize = 64;
/// CONF0 reset value: USB_PAD_ENABLE (bit 14) and DP_PULLUP (bit 9) set (ESP-IDF v5.5.4
/// soc/esp32s3/register/soc/usb_serial_jtag_reg.h:353-460; the C3 and C6 have the same bits).
const CONF0_RESET: u32 = (1 << 14) | (1 << 9);
const CONF0_USB_PAD_ENABLE: u32 = 1 << 14;
/// The IN endpoint FIFO's size: a host that does not read leaves it full.
const IN_FIFO_BYTES: usize = 64;

pub struct UsbSerialJtag {
    pub connected: bool,          // emulate a host: SOF every 1 ms
    /// The guest disabled the USB pad while a host was connected, and the host dropped the
    /// device. Measured on an ESP32-S3 (T-Watch Ultra) through ESP-IDF's light sleep, which
    /// disables the pad around the sleep: the console did not come back when the pad was enabled
    /// again, nor after a software restart, only after a deep sleep (`restore_lost_link`).
    pub link_lost: bool,
    sof_period: u64,
    pub dbg: bool,
    pub sof_count: u64,
    sof_acc: u64,
    pub tx_fifo: Vec<u8>,         // bytes written since last WR_DONE
    pub tx_out: Vec<u8>,          // flushed bytes for the host
    pub rx: std::collections::VecDeque<u8>,
    pub int_raw: u32, pub int_ena: u32, pub conf0: u32,
    /// host bytes not yet in the FIFO, one USB packet each
    pub rx_packets: std::collections::VecDeque<Vec<u8>>,
    ram: RegRam,
}
impl UsbSerialJtag {
    pub fn new(cpu_hz: u64) -> Self { UsbSerialJtag { sof_period: cpu_hz / 4000, connected: true, link_lost: false, dbg: false, sof_count: 0, sof_acc: 0, tx_fifo: Vec::new(), tx_out: Vec::new(), rx_packets: Default::default(), rx: Default::default(), int_raw: 0, int_ena: 0, conf0: CONF0_RESET, ram: RegRam::new() } }
    /// advance by CPU cycles; raise SOF interrupt every 1 ms of emulated time
    pub fn tick(&mut self, cycles: u64) { if !self.connected { return; } self.sof_acc += cycles; if self.sof_acc >= self.sof_period { self.sof_acc -= self.sof_period; self.int_raw |= 1 << 1; if self.dbg { self.sof_count += 1; } } /* 4x per tick: HWCDC's tick hook clears it each tick */ }
    pub fn read(&mut self, off: u32) -> u32 {
        match off {
            0x0 => { let b = self.rx.pop_front().map(|b| b as u32).unwrap_or(0); self.present_packet(); b }
            // EP1_CONF: SERIAL_IN_EP_DATA_FREE while the IN FIFO has room (a connected host reads
            // every full packet at once), SERIAL_OUT_EP_DATA_AVAIL while host bytes wait.
            0x4 => (if self.tx_fifo.len() < IN_FIFO_BYTES { 1 << 1 } else { 0 }) | (if self.rx.is_empty() { 0 } else { 1 << 2 }),
            0x8 => { if self.dbg { eprintln!("[usb] int_raw read -> {:#x}", self.raw()); } self.raw() }
            0xc => { if self.dbg { eprintln!("[usb] int_st read -> {:#x} (ena {:#x})", self.raw() & self.int_ena, self.int_ena); } self.raw() & self.int_ena }
            0x10 => self.int_ena,
            0x18 => self.conf0,
            _ => self.ram.read(off),
        }
    }
    pub fn write(&mut self, off: u32, v: u32) {
        match off {
            // Silicon drops a byte written to a full FIFO.
            0x0 => {
                if self.tx_fifo.len() < IN_FIFO_BYTES { self.tx_fifo.push(v as u8); }
                if self.tx_fifo.len() >= IN_FIFO_BYTES { self.flush(); }
            }
            0x4 => if v & 1 != 0 { self.flush(); },
            0x10 => { if self.dbg && v != self.int_ena { eprintln!("[usb] int_ena {:#x} -> {:#x} (raw {:#x}, fifo {} bytes)", self.int_ena, v, self.raw(), self.tx_fifo.len()); } self.int_ena = v }
            0x14 => { if self.dbg && v & !2 != 0 { eprintln!("[usb] int_clr {:#x} (raw before {:#x})", v, self.raw()); } self.int_raw &= !v; }
            0x18 => {
                if self.connected && self.conf0 & CONF0_USB_PAD_ENABLE != 0 && v & CONF0_USB_PAD_ENABLE == 0 { self.connected = false; self.link_lost = true; }
                self.conf0 = v;
            }
            _ => self.ram.write(off, v),
        }
    }
    /// The host takes the FIFO's bytes only while it is connected; otherwise they stay there.
    fn flush(&mut self) {
        if !self.connected { return; }
        if self.dbg { eprintln!("[usb] flush {} bytes: {:?}", self.tx_fifo.len(), String::from_utf8_lossy(&self.tx_fifo)); }
        self.tx_out.extend_from_slice(&self.tx_fifo);
        self.tx_fifo.clear();
        self.int_raw |= 1 << 3;
    }
    fn raw(&self) -> u32 { self.int_raw }
    /// Bytes from the host. The interface is USB: a transfer arrives as packets of at most 64
    /// bytes, and `SERIAL_OUT_RECV_PKT` is raised once per packet. Drivers rely on that —
    /// Arduino's HWCDC drains up to 64 bytes per interrupt and never polls the FIFO afterwards,
    /// so a single interrupt for a longer line left its tail stranded and the line's newline
    /// never arrived (found with a 66-byte JSON action; every committed script action is
    /// shorter). The bytes queue as packets and the next packet's interrupt follows the
    /// previous one being read out.
    pub fn host_input(&mut self, data: &[u8]) {
        for chunk in data.chunks(USB_PACKET) { self.rx_packets.push_back(chunk.to_vec()); }
        self.present_packet();
    }
    /// Move the next packet into the FIFO and raise RECV_PKT for it, once the FIFO is empty.
    fn present_packet(&mut self) {
        if self.rx.is_empty() { if let Some(p) = self.rx_packets.pop_front() { self.rx.extend(p); self.int_raw |= 1 << 2; } }
    }
    pub fn irq(&self) -> bool { self.raw() & self.int_ena != 0 }
    /// A chip reset that powers the USB PHY down and up again (a deep sleep's wake): the host
    /// enumerates the device again.
    pub fn restore_lost_link(&mut self) { if self.link_lost { self.link_lost = false; self.connected = true; } }
}

impl Device for UsbSerialJtag {
    fn read(&mut self, off: u32) -> u32 { UsbSerialJtag::read(self, off) }
    fn write(&mut self, off: u32, v: u32) -> WriteEffect { UsbSerialJtag::write(self, off, v); WriteEffect::NONE }
    fn irq_sources(&self) -> u64 { self.irq() as u64 }
    fn clock(&self) -> Option<ClockDomain> { Some(ClockDomain::Cpu) }
    fn tick(&mut self, cycles: u64) { UsbSerialJtag::tick(self, cycles) }
    fn debug(&mut self, on: bool) { self.dbg = on; }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn disabling_the_pad_drops_the_host_until_the_link_is_restored() {
        let mut u = UsbSerialJtag::new(160_000_000);
        assert_eq!(u.read(0x18), CONF0_RESET);
        u.write(0x18, CONF0_RESET);
        assert!(u.connected, "rewriting the reset value keeps the link");
        u.write(0x18, CONF0_RESET & !CONF0_USB_PAD_ENABLE);
        assert!(!u.connected && u.link_lost);
        u.write(0x18, CONF0_RESET);
        assert!(!u.connected, "enabling the pad again does not bring the host back (measured)");
        for b in 0..100u32 { u.write(0x0, b); }
        u.write(0x4, 1);
        assert!(u.tx_out.is_empty(), "nothing reaches a host that is gone");
        assert_eq!(u.tx_fifo.len(), IN_FIFO_BYTES, "the FIFO fills and then drops bytes");
        assert_eq!(u.read(0x4) & (1 << 1), 0, "no room: SERIAL_IN_EP_DATA_FREE clear");
        u.restore_lost_link();
        assert!(u.connected && !u.link_lost);
        u.write(0x4, 1);
        assert_eq!(u.tx_out.len(), IN_FIFO_BYTES);
        assert_ne!(u.read(0x4) & (1 << 1), 0);
    }

    #[test]
    fn an_unplugged_cable_is_not_a_lost_link() {
        let mut u = UsbSerialJtag::new(160_000_000);
        u.connected = false;
        u.write(0x18, 0);
        assert!(!u.link_lost);
        u.restore_lost_link();
        assert!(!u.connected, "a deep sleep does not plug a cable in");
    }
}
