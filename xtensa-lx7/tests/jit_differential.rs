//! Random programs run dispatch by dispatch through generated code and through the interpreter
//! must leave the same machine: every register, all memory, the page versions, the device
//! accesses with their order and pc, the faults, the traps and the retired counts.
#![cfg(any(all(target_arch = "aarch64", any(target_os = "macos", target_os = "linux")), all(target_arch = "x86_64", target_os = "linux")))]
// Generated AArch64 code answers every failed access with an access exception and lets narrow
// accesses into the instruction RAM through; only the x86-64 backend claims all of this.
#![cfg(target_arch = "x86_64")]

use emu_core::bus::{tlb_index, FastMem, TlbEntry, PREV_PAGE_BYTES, TLB_ENTRIES, VPAGE_SHIFT};
use std::collections::{HashMap, HashSet};
use xtensa_lx7::block::run_block;
use xtensa_lx7::state::{ps, sr};
use xtensa_lx7::{decode, Bus, Cpu, Fault, Op, Trap};

const CODE: u32 = 0x4037_0000;
const DATA: u32 = 0x3fc8_0000;
const READ_ONLY: u32 = 0x3c00_0000;
/// Each region is this long, so accesses near its end cross out of the mapping.
const LEN: u32 = 0x800;
const REGIONS: [(u32, bool); 3] = [(CODE, true), (DATA, true), (READ_ONLY, false)];
const PAGES: usize = (LEN >> VPAGE_SHIFT) as usize;
const DEVICE: u32 = 0x6000_0000;
/// Loads here raise `Fault::Held` and `Fault::Stalled`.
const HELD: u32 = DEVICE + 0x100;
const STALLED: u32 = DEVICE + 0x200;
const DEVICE_LINES: u32 = 1 << 4 | 1 << 19;

struct Rng(u64);
impl Rng {
    fn next(&mut self) -> u32 { self.0 ^= self.0 << 13; self.0 ^= self.0 >> 7; self.0 ^= self.0 << 17; (self.0 >> 16) as u32 }
    fn below(&mut self, n: u32) -> u32 { self.next() % n }
    fn pick<T: Copy>(&mut self, of: &[T]) -> T { of[self.below(of.len() as u32) as usize] }
}

struct TestBus {
    mem: [Vec<u8>; 3],
    versions: Vec<u32>,
    tlb: Box<[TlbEntry; TLB_ENTRIES]>,
    pc: u32,
    /// (pc, address, value, write) of every device access, and of every unhandled fault
    log: Vec<(u32, u32, u32, bool)>,
    device: u32,
    irq_moved: bool,
    /// The machine asks to stop in front of device accesses (`Bus::defer_armed`), and did stop.
    defer: bool,
    deferred: bool,
    interpreted: u32,
}

impl TestBus {
    /// Memory filled from `rng`, and page versions no earlier bus of this `generation` count had,
    /// so a core may keep its decoded blocks from one bus to the next.
    fn new(rng: &mut Rng, generation: u32) -> TestBus {
        let mem = std::array::from_fn(|_| (0..LEN).map(|_| rng.next() as u8).collect());
        let mut bus = TestBus { mem, versions: vec![generation << 12; 3 * PAGES + 1], tlb: Box::new([TlbEntry::EMPTY; TLB_ENTRIES]), pc: 0, log: Vec::new(), device: 0, irq_moved: false, defer: false, deferred: false, interpreted: 0 };
        for (k, (lo, writable)) in REGIONS.into_iter().enumerate() {
            bus.tlb[tlb_index(lo)] = TlbEntry { lo, hi: lo + LEN, base: bus.mem[k].as_mut_ptr(), vbase: (k * PAGES) as u32, writable: writable as u16, code: (lo == CODE) as u16, off: 0, src: k as u32 }.with_span();
        }
        bus
    }
    fn region(addr: u32) -> Option<(usize, usize)> { REGIONS.iter().position(|&(lo, _)| addr.wrapping_sub(lo) < LEN).map(|k| (k, (addr - REGIONS[k].0) as usize)) }
    fn read(&mut self, addr: u32, size: u32) -> Result<u32, Fault> {
        if size < 4 && (0x4000_0000..0x4400_0000).contains(&addr) { return Err(Fault::LoadStoreError); }
        if addr & !0xff == HELD { self.irq_moved = true; return Err(Fault::Held); }
        if addr & !0xff == STALLED { return Err(Fault::Stalled); }
        if addr & !0xff == DEVICE {
            if size < 4 { return Err(Fault::Prohibited); }
            if addr & 3 != 0 { return Err(Fault::Misaligned); }
            self.device = self.device.wrapping_mul(0x9e37_79b9).wrapping_add(1);
            self.log.push((self.pc, addr, self.device, false));
            self.irq_moved |= self.device & 4 != 0;
            return Ok(self.device);
        }
        let mut v = 0;
        for i in 0..size { let (k, o) = Self::region(addr.wrapping_add(i)).ok_or(Fault::Unmapped)?; v |= (self.mem[k][o] as u32) << (8 * i); }
        Ok(v)
    }
    fn write(&mut self, addr: u32, v: u32, size: u32) -> Result<(), Fault> {
        if size < 4 && (0x4000_0000..0x4400_0000).contains(&addr) { return Err(Fault::LoadStoreError); }
        if addr & !0xff == DEVICE {
            if size < 4 { return Err(Fault::Prohibited); }
            self.log.push((self.pc, addr, v, true));
            self.irq_moved |= v & 1 != 0;
            return Ok(());
        }
        for i in 0..size { if !Self::region(addr.wrapping_add(i)).is_some_and(|(k, _)| REGIONS[k].1) { return Err(Fault::Prohibited); } }
        let (k, o) = Self::region(addr).unwrap();
        for i in 0..size { self.mem[k][o + i as usize] = (v >> (8 * i)) as u8; }
        // Nothing was decoded from this mapping, so no version has to move.
        if self.tlb[tlb_index(addr)].code == 0 { return Ok(()); }
        // The rule of the S3 bus: the page, the one the write ends in, and the page before when
        // the write touches the first bytes of its page.
        let (first, last) = (k * PAGES + (o >> VPAGE_SHIFT), k * PAGES + ((o + size as usize - 1) >> VPAGE_SHIFT));
        for v in &mut self.versions[first..=last] { *v += 1; }
        if o as u32 & ((1 << VPAGE_SHIFT) - 1) < PREV_PAGE_BYTES && first > 0 { self.versions[first - 1] += 1; }
        Ok(())
    }
}

impl Bus for TestBus {
    /// From now on writes to the mapping of page `vidx` move its versions.
    fn note_code_page(&mut self, vidx: u32) { if let Some(&(lo, _)) = REGIONS.get(vidx as usize / PAGES) { self.tlb[tlb_index(lo)].code = 1; } }
    fn read8(&mut self, a: u32) -> Result<u8, Fault> { self.read(a, 1).map(|v| v as u8) }
    fn read16(&mut self, a: u32) -> Result<u16, Fault> { self.read(a, 2).map(|v| v as u16) }
    fn read32(&mut self, a: u32) -> Result<u32, Fault> { self.read(a, 4) }
    fn write8(&mut self, a: u32, v: u8) -> Result<(), Fault> { self.write(a, v as u32, 1) }
    fn write16(&mut self, a: u32, v: u16) -> Result<(), Fault> { self.write(a, v as u32, 2) }
    fn write32(&mut self, a: u32, v: u32) -> Result<(), Fault> { self.write(a, v, 4) }
    fn fetch(&mut self, pc: u32) -> Result<[u8; 4], Fault> { self.fetch_ahead(pc).ok_or(Fault::Unmapped) }
    fn fetch_ahead(&mut self, pc: u32) -> Option<[u8; 4]> { let (k, o) = Self::region(pc)?; Some(std::array::from_fn(|i| self.mem[k].get(o + i).copied().unwrap_or(0))) }
    fn page_versions(&self) -> &[u32] { &self.versions }
    fn code_page(&mut self, pc: u32) -> u32 { Self::region(pc).map_or(3 * PAGES as u32, |(k, o)| (k * PAGES + (o >> VPAGE_SHIFT)) as u32) }
    fn interrupt_lines(&mut self) -> Option<u32> { Some(DEVICE_LINES) }
    fn stall_lines(&mut self) -> u32 { DEVICE_LINES }
    fn unhandled_fault(&mut self, _: Fault, addr: u32, pc: u32) { self.log.push((pc, addr, u32::MAX, false)); }
    fn note_pc(&mut self, pc: u32) { self.pc = pc; self.interpreted += 1; }
    fn block_break(&self) -> bool { self.irq_moved }
    fn defer_armed(&self) -> bool { self.defer }
    fn defer_access(&mut self, addr: u32) -> bool { let stop = self.defer && addr.wrapping_sub(DEVICE - 128) < 0x400; self.deferred |= stop; stop }
    fn deferred(&self) -> bool { self.deferred }
    fn fast_mem(&mut self) -> Option<FastMem> { Some(FastMem { tlb: self.tlb.as_ptr(), page_ver: self.versions.as_mut_ptr() }) }
}

/// Apply `$do` to every field of `Cpu` a program can change: the numbers, then the arrays.
macro_rules! architectural {
    ($do:ident) => {
        $do!([pc windowbase windowstart ps sar lbeg lend lcount br scompare1 acclo acchi depc vecbase exccause excvaddr debugcause interrupt intenable ccount cpenable threadptr
              icount icountlevel ibreakenable memctl atomctl ddr fcr fsr sar_byte fft_bit_width gpio_out ext_irq_lines insn_count waiting]
             [ar m epc eps excsave ccompare misc ibreaka dbreaka dbreakc fr accx qacc_h qacc_l ua_state qr])
    };
}
fn copy_state(to: &mut Cpu, from: &Cpu) {
    macro_rules! copy { ([$($f:ident)*] [$($a:ident)*]) => { $(to.$f = from.$f;)* $(to.$a = from.$a;)* }; }
    architectural!(copy);
}
/// The fields in which two cores differ, with both values.
fn differences(a: &Cpu, b: &Cpu) -> Vec<String> {
    let mut out = Vec::new();
    macro_rules! compare { ([$($f:ident)*] [$($v:ident)*]) => { $(if a.$f != b.$f { out.push(format!("{}: {:x?} / {:x?}", stringify!($f), a.$f, b.$f)); })* $(if a.$v != b.$v { out.push(format!("{}: {:x?} / {:x?}", stringify!($v), a.$v, b.$v)); })* }; }
    architectural!(compare);
    out
}

/// Encodings of every operation, found by decoding random words.
fn encodings(rng: &mut Rng) -> Vec<Vec<[u8; 4]>> {
    let mut by_op: HashMap<Op, Vec<[u8; 4]>> = HashMap::new();
    for _ in 0..30_000_000 {
        let bytes = rng.next().to_le_bytes();
        let list = by_op.entry(decode(CODE, bytes).op).or_default();
        if list.len() < 512 { list.push(bytes); }
    }
    by_op.insert(Op::Nop, vec![[0xf0, 0x20, 0, 0]]);   // one word in 2^24
    // Random words rarely name a register that exists: give RSR, WSR and XSR the ones that matter.
    for (op, word) in [(Op::Rsr, 0x03_0000u32), (Op::Wsr, 0x13_0000), (Op::Xsr, 0x61_0000)] {
        let registers = [sr::SAR, sr::SCOMPARE1, sr::EPC1, sr::EXCSAVE1, sr::INTERRUPT, sr::INTENABLE, sr::PS, sr::PS, sr::EXCCAUSE, sr::CCOUNT, sr::CCOUNT, sr::PRID, sr::EXCVADDR, sr::CCOMPARE0];
        by_op.insert(op, registers.iter().flat_map(|&n| (0..16).map(move |t| (word | n << 8 | t << 4).to_le_bytes())).collect());
    }
    let mut all: Vec<_> = by_op.into_iter().collect();
    all.sort_by_key(|(op, _)| format!("{op:?}"));
    all.into_iter().filter(|(op, _)| !matches!(op, Op::Ill | Op::IllN)).map(|(_, list)| list).collect()
}

fn register(rng: &mut Rng) -> u32 {
    let offset = match rng.below(3) { 0 => rng.below(LEN), 1 => (rng.below(LEN) & !0xff).wrapping_add(rng.below(16)).wrapping_sub(8), _ => LEN - rng.below(12) };
    match rng.below(16) {
        0..=4 => DATA.wrapping_add(offset),
        5 => CODE.wrapping_add(offset),
        6 => READ_ONLY.wrapping_add(offset),
        7 => DEVICE + (rng.below(64) << 2),
        8 => rng.pick(&[HELD, STALLED]),
        9 => rng.pick(&[0, 1, u32::MAX, i32::MIN as u32, i32::MAX as u32, 0xffff_fffe]),
        10 => rng.below(64),
        11 => 0u32.wrapping_sub(rng.below(8)),
        12 | 13 => (CODE + rng.below(64)) | rng.below(4) << 30,
        _ => rng.next(),
    }
}

/// A program at CODE; `cpu` becomes a core in a random state about to run it.
fn scenario(rng: &mut Rng, encodings: &[Vec<[u8; 4]>], cpu: &mut Cpu) -> Vec<u8> {
    let (mut code, mut starts) = (Vec::new(), Vec::new());
    for _ in 0..1 + rng.below(14) {
        let list = &encodings[rng.below(encodings.len() as u32) as usize];
        let bytes = list[rng.below(list.len() as u32) as usize];
        starts.push(CODE + code.len() as u32);
        code.extend_from_slice(&bytes[..decode(CODE, bytes).len as usize]);
    }
    starts.push(CODE + code.len() as u32);
    code.extend_from_slice(&[0x06, 0xff, 0xff]);   // j self
    for v in &mut cpu.ar { *v = register(rng); }
    cpu.windowbase = rng.below(16);
    cpu.windowstart = (if rng.below(2) == 0 { rng.next() & rng.next() & rng.next() } else { 0 } & 0xffff) | 1 << cpu.windowbase;
    if rng.below(2) == 0 {   // a frame to return to
        let n = 1 + rng.below(3);
        cpu.set_ar(0, n << 30 | (CODE + rng.below(64)) & 0x3fff_ffff);
        cpu.windowstart |= 1 << (cpu.windowbase.wrapping_sub(n) & 15);
    }
    cpu.ps = rng.below(4) << ps::CALLINC_SHIFT | rng.below(16) << ps::OWB_SHIFT | ps::UM | if rng.below(8) != 0 { ps::WOE } else { 0 } | if rng.below(8) == 0 { ps::EXCM } else { 0 } | if rng.below(4) == 0 { rng.below(16) } else { 0 };
    cpu.sar = rng.below(64); cpu.br = rng.below(0x1_0000); cpu.scompare1 = register(rng);
    cpu.lbeg = rng.pick(&starts); cpu.lend = rng.pick(&starts); cpu.lcount = rng.below(3);
    cpu.vecbase = CODE; cpu.cpenable = rng.below(4) | 8;
    for v in &mut cpu.epc { *v = CODE + rng.below(64); }
    cpu.eps.fill(ps::WOE);
    for v in cpu.fr.iter_mut().chain(&mut cpu.m) { *v = register(rng); }
    cpu.ccount = rng.next();
    for v in &mut cpu.ccompare { *v = cpu.ccount.wrapping_add(rng.below(40)); }
    cpu.intenable = if rng.below(2) == 0 { rng.next() } else { 0 };
    cpu.interrupt = if rng.below(4) == 0 { rng.next() & rng.next() } else { 0 };
    cpu.pc = CODE;
    code
}

/// The operations the x86-64 backend translates; each must have run without the interpreter.
fn translated() -> Vec<Op> {
    use Op::*;
    vec![Nop, NopN, Isync, Rsync, Esync, Dsync, Memw, Extw, Movi, MoviN, MovN, Add, AddN, Addi, AddiN, Addmi, Sub, Addx2, Addx4, Addx8, Subx2, Subx4, Subx8,
        And, Or, Xor, Neg, Abs, Extui, Sext, Clamps, Min, Max, Minu, Maxu, Moveqz, Movnez, Movltz, Movgez, Movf, Movt,
        Slli, Srai, Srli, Sll, Srl, Sra, Src, Ssr, Ssl, Ssa8l, Ssa8b, Ssai, Nsa, Nsau, Mull, Muluh, Mulsh, Mul16u, Mul16s, Quou, Quos, Remu, Rems, Salt, Saltu,
        L8ui, L16ui, L16si, L32i, L32iN, L32ai, L32e, S8i, S16i, S32i, S32iN, S32ri, S32nb, S32e, S32c1i, Rsr, Wsr, Rsil,
        J, Jx, Ret, RetN, Call0, Callx0, Call4, Call8, Call12, Callx4, Callx8, Callx12, Entry, Retw, RetwN, Loop, Loopnez, Loopgtz,
        Beqz, BeqzN, Bnez, BnezN, Bltz, Bgez, Beqi, Bnei, Blti, Bgei, Bltui, Bgeui, Beq, Bne, Blt, Bge, Bltu, Bgeu, Bnone, Bany, Ball, Bnall, Bbc, Bbs, Bbci, Bbsi, Bf, Bt]
}

#[test]
fn random_programs_match_the_interpreter() {
    let programs: u32 = std::env::var("JIT_PROGRAMS").ok().and_then(|v| v.parse().ok()).unwrap_or(40_000);
    let mut rng = Rng(std::env::var("JIT_SEED").ok().and_then(|v| v.parse().ok()).unwrap_or(0x5eed_1234_5678_9abc));
    let encodings = encodings(&mut rng);
    let mut native: HashSet<Op> = HashSet::new();
    let (mut traps, mut deferrals) = (0, 0);
    // The same cores run every program: making one costs far more than running a program.
    let fresh = Cpu::new(0);
    let mut start = Cpu::new(0);
    let mut cores = [true, false].map(|jit| { let mut c = Cpu::new(0); c.blocks.jit_enabled = jit; c.blocks.compile_after = 1; c });
    for program in 0..programs {
        copy_state(&mut start, &fresh);
        let code = scenario(&mut rng, &encodings, &mut start);
        let memory_seed = rng.next() as u64 + 1;
        let mut buses: [TestBus; 2] = std::array::from_fn(|_| { let mut bus = TestBus::new(&mut Rng(memory_seed), program); bus.mem[0][..code.len()].copy_from_slice(&code); bus });
        for core in &mut cores { copy_state(core, &start); }
        let mut was_deferred = false;
        for dispatch in 0..10 {
            let budget = match rng.below(4) { 0 => 1, 1 => 1 + rng.below(4), _ => 64 };
            let standing = rng.below(16) == 0;   // the bus already wants the block to end
            let defer = !was_deferred && rng.below(4) == 0;   // the machine runs a deferred access next
            let pc = cores[0].pc;
            // `block.rs` marks its empty slots with pc 1, so neither mode fetches from there.
            if pc == 1 { break; }
            let op = buses[0].fetch_ahead(pc).map(|b| decode(pc, b).op);
            let mut used = 0;
            let results: [(u32, Option<Trap>); 2] = std::array::from_fn(|k| {
                let (cpu, bus) = (&mut cores[k], &mut buses[k]);
                (bus.irq_moved, bus.interpreted, bus.defer, bus.deferred) = (standing, 0, defer, false);
                if k == 0 {
                    let r = run_block(cpu, bus, budget);
                    // One more, for the interpreter to find the access that was refused.
                    used = r.0 + bus.deferred as u32;
                    return r;
                }
                // Generated code goes on from block to block; the interpreter returns after each.
                let mut done = 0;
                loop {
                    let (n, trap) = run_block(cpu, bus, used - done);
                    done += n;
                    if done >= used || trap.is_some() || bus.irq_moved || bus.deferred { return (done, trap); }
                }
            });
            let ([jit, reference], [jit_bus, bus]) = (&cores, &buses);
            let at = || {
                let o = pc.wrapping_sub(CODE) as usize;
                let here = bus.mem[0].get(o..(o + 40).min(LEN as usize)).map(|c| listing(c, pc));
                format!("program {program} dispatch {dispatch} at {pc:#x} budget {budget}: {:?}, at the pc {here:?}", listing(&code, CODE))
            };
            assert_eq!(results[0], results[1], "{}", at());
            let differ = differences(jit, reference);
            assert!(differ.is_empty(), "{differ:?}, {}", at());
            assert_eq!(jit_bus.log, bus.log, "{}", at());
            assert_eq!((jit_bus.irq_moved, jit_bus.deferred), (bus.irq_moved, bus.deferred), "{}", at());
            assert!(jit_bus.mem == bus.mem, "memory differs, {}", at());
            assert_eq!(jit_bus.versions, bus.versions, "{}", at());
            if results[0] == (1, None) && jit_bus.interpreted == 0 { native.extend(op); }
            traps += results[0].1.is_some() as u32;
            was_deferred = bus.deferred;
            deferrals += was_deferred as u32;
        }
    }
    assert_eq!(cores[1].blocks.jit_instructions, 0);
    assert!(cores[0].blocks.jit_instructions > 0 && traps > 0 && deferrals > 0);
    if programs >= 40_000 {
        let missing: Vec<Op> = translated().into_iter().filter(|op| !native.contains(op)).collect();
        assert!(missing.is_empty(), "never ran as generated code: {missing:?}");
    }
}

fn listing(code: &[u8], pc: u32) -> Vec<String> {
    let (mut o, mut out) = (0, Vec::new());
    while o < code.len() {
        let i = decode(pc + o as u32, std::array::from_fn(|k| code.get(o + k).copied().unwrap_or(0)));
        out.push(format!("{:#x} {:?} r{} s{} t{} {:#x} {}", pc + o as u32, i.op, i.r, i.s, i.t, i.imm, i.imm2));
        o += i.len.max(1) as usize;
    }
    out
}
