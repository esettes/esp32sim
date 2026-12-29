//! Code generation for scheduled blocks on x86-64 Linux. It follows the contract described in
//! `jit/mod.rs`: a compiled block and the interpreter leave bit-identical machine state.
//!
//! Register plan (System V; all callee-saved, so helpers may be called freely):
//!   rbx = &Cpu, rbp = windowbase*4, r12 = &bus, r13d = instructions left, r14 = TLB entries,
//!   r15 = write-version counters. The frame keeps &Context at [rsp], the budget at [rsp+8] and
//!   at [rsp+12] whether the next block may follow without the dispatcher.
//! Guest register `n` lives at `ar[(rbp + n) & 63]`; r8-r10 hold the indices of the current
//! instruction, and rax, rcx, rdx, rsi, rdi are free.
//!
//! Whatever has no translation here, and every memory access the software TLB does not vouch
//! for, is executed by the interpreter's `exec_insn` through `h_exec`. That is the only slow
//! path: faults, device registers and refused accesses therefore have one implementation.
//!
//! The cache starts with code every block shares: the entry from Rust, the exits, and the
//! *chain*, which goes on to the block at a new `pc` when the dispatcher in `block.rs` would find
//! it compiled, valid and with nothing else to do first. An instruction run by the interpreter
//! may have changed what the dispatcher looks at (interrupts, devices, a fault to report), so
//! after most of them the chain returns to it instead.
use crate::block::{must_start_block, BlockInsn, Entry, ENTRIES};
use crate::bus::{Bus, FastMem, TlbEntry, TLB_ENTRIES, TLB_INDEX_SHIFT, TLB_XOR_SHIFT, VPAGE_SHIFT};
use crate::decode::{Insn, Op};
use crate::exec::exec_insn;
use crate::state::{ps, sr, Cpu, INTTYPE_NMI, NUM_AREGS, NUM_WINDOWS};
use emu_core::bus::{tlb_index, PREV_PAGE_BYTES};
use emu_core::jit_x64::{Alu, Asm, Cond, Label, Mem, Reg, Shift, Unary, R10, R12, R13, R14, R15, R8, R9, RAX, RBP, RBX, RCX, RDI, RDX, RSI, RSP};
use std::ffi::{c_int, c_void};

pub const AVAILABLE: bool = true;
pub const NONE: u32 = u32::MAX;

// ------------------------------------------------------------------ executable memory
extern "C" {
    fn mmap(addr: *mut c_void, len: usize, prot: c_int, flags: c_int, fd: c_int, off: i64) -> *mut c_void;
    fn munmap(addr: *mut c_void, len: usize) -> c_int;
}
const PROT_READ_WRITE_EXEC: c_int = 1 | 2 | 4;
const MAP_PRIVATE_ANON_NORESERVE: c_int = 0x02 | 0x20 | 0x4000;

/// Generated code of one CPU, plus the buffers `compile` reuses for every block. The mapping is
/// made when the first block is compiled, so a CPU that only interprets has no executable memory.
pub struct CodeCache { base: *mut u8, size: usize, used: usize, shared: Shared, asm: Asm, stubs: Vec<Stub> }
// SAFETY: Moving the cache transfers ownership of its process-local mapping. Access to the
// mapping remains synchronized through the cache.
unsafe impl Send for CodeCache {}
// SAFETY: Shared access cannot mutate the mapping, and generated code is published only while
// the cache is exclusively borrowed.
unsafe impl Sync for CodeCache {}

impl CodeCache {
    pub fn new(size: usize) -> Option<CodeCache> { Some(CodeCache { base: std::ptr::null_mut(), size, used: 0, shared: Shared::default(), asm: Asm::default(), stubs: Vec::new() }) }
    pub fn remaining(&self) -> usize { self.size - self.used }
    pub fn used(&self) -> usize { self.used }
    pub fn reset(&mut self) { self.used = self.shared.len; }
    /// Map the cache and write the shared code, unless that is done.
    fn map(&mut self) -> bool {
        if !self.base.is_null() { return self.shared.len != 0; }
        // SAFETY: A null address lets the operating system select the mapping. The length and
        // integer flags borrow no memory, and failure is checked before the pointer is stored.
        let p = unsafe { mmap(std::ptr::null_mut(), self.size, PROT_READ_WRITE_EXEC, MAP_PRIVATE_ANON_NORESERVE, -1, 0) };
        if p as isize == -1 || p.is_null() { return false; }
        self.base = p as *mut u8;
        self.shared = emit_shared(&mut self.asm);
        self.shared.len = self.publish().unwrap_or(0);
        self.shared.len != 0
    }
    /// Copy the assembled code behind what the cache holds; returns the length of all of it.
    fn publish(&mut self) -> Option<usize> {
        let code = self.asm.finish()?;
        if code.len() > self.size - self.used { return None; }
        // SAFETY: The bounds check keeps the destination inside the owned mapping, which `map`
        // made writable. The source is the assembler's own buffer, and the exclusive cache borrow
        // excludes concurrent writes. x86-64 keeps instruction fetches coherent with stores.
        unsafe { std::ptr::copy_nonoverlapping(code.as_ptr(), self.base.add(self.used), code.len()); }
        self.used += code.len();
        Some(self.used)
    }
    /// Copy the executable address without retaining a reference to this cache.
    /// Calling it requires the published-code and lifetime guarantees of `run`.
    pub fn entry_point(&self, off: u32) -> *const u8 { self.base.wrapping_add(off as usize) }
}

impl Drop for CodeCache {
    fn drop(&mut self) {
        // SAFETY: `base` is this cache's own mapping of `size` bytes, and code in it only runs
        // while the owning CPU, and with it this cache, is alive.
        if !self.base.is_null() { unsafe { munmap(self.base as *mut c_void, self.size); } }
    }
}

// ------------------------------------------------------------------ helpers called from generated code
/// Function pointers the generated code calls.
pub struct Helpers { exec: *const (), overflow: *const () }
/// What one call of `run` tells the generated code.
#[repr(C)]
struct Context { exec: *const (), overflow: *const (), tlb: *const TlbEntry, page_ver: *mut u32, entries: *const Entry, code: *const u8, chain: u32 }
macro_rules! context { ($f:ident) => { std::mem::offset_of!(Context, $f) as i32 }; }

/// Run one instruction through the interpreter. Returns 0 when the block goes on with the next
/// instruction, else the exit code to leave with; `cpu.pc` is the interpreter's either way.
extern "C" fn h_exec<B: Bus>(cpu: *mut Cpu, bus: *mut B, insn: *const Insn, pc: u32) -> u32 {
    // SAFETY: The CPU and bus pointers are the exclusive pointers supplied to `run`, and the
    // instruction points into the stable block arena for the duration of that call. It is
    // copied before Cpu is borrowed, because Cpu owns that arena.
    let i = unsafe { *insn };
    // SAFETY: as above; the helper returns before generated code resumes.
    let (cpu, bus) = unsafe { (&mut *cpu, &mut *bus) };
    cpu.pc = pc;
    bus.note_pc(pc);
    match exec_insn(cpu, bus, &i) {
        Err(t) => { cpu.jit_trap = Some(t); EXIT_TRAP }
        Ok(()) if cpu.pc != pc.wrapping_add(i.len as u32) || bus.block_break() => EXIT_LEFT,
        Ok(()) => 0,
    }
}
/// The exact window-overflow decision at `pc`: 1 when it trapped (`cpu.jit_trap`).
extern "C" fn h_overflow(cpu: *mut Cpu, max_ar: u32, pc: u32) -> u32 {
    // SAFETY: Compiled blocks pass the exclusive CPU pointer supplied to `run`, and the helper
    // returns before generated code resumes.
    let cpu = unsafe { &mut *cpu };
    cpu.pc = pc;
    match cpu.check_overflow(max_ar as u8) { Some(t) => { cpu.jit_trap = Some(t); 1 } None => 0 }
}

impl Helpers {
    pub const fn new<B: Bus>() -> Helpers { Helpers { exec: h_exec::<B> as *const (), overflow: h_overflow as *const () } }
    /// The immutable table for this concrete Bus type.
    pub fn shared<B: Bus>() -> &'static Helpers { &const { Helpers::new::<B>() } }
}

// ------------------------------------------------------------------ the compiler
const EXIT_END: u32 = 0; const EXIT_LEFT: u32 = 1; const EXIT_TRAP: u32 = 2; const EXIT_CUT: u32 = 3; const EXIT_TRAP_PRE: u32 = 4;
pub const CODE_END: u32 = EXIT_END; pub const CODE_LEFT: u32 = EXIT_LEFT; pub const CODE_TRAP: u32 = EXIT_TRAP;
pub const CODE_CUT: u32 = EXIT_CUT; pub const CODE_TRAP_PRE: u32 = EXIT_TRAP_PRE;

/// Dispatches of a decoded block the interpreter runs before it is worth translating.
pub const COMPILE_AFTER: u8 = 16;
/// Most code one block can need, with slack; the cache is flushed when less than this is free.
pub const MAX_BLOCK_CODE: usize = 24 * 1024;

const CPU: Reg = RBX; const WB4: Reg = RBP; const BUS: Reg = R12; const LEFT: Reg = R13; const TLB: Reg = R14; const PVER: Reg = R15;
const INDEX_REGS: [Reg; 3] = [R8, R9, R10];

macro_rules! field { ($f:ident) => { Mem::at(CPU, std::mem::offset_of!(Cpu, $f) as i32) }; }
const PC: Mem = field!(pc); const WINDOWBASE: Mem = field!(windowbase); const WINDOWSTART: Mem = field!(windowstart); const PS: Mem = field!(ps);
const SAR: Mem = field!(sar); const BR: Mem = field!(br); const LBEG: Mem = field!(lbeg); const LEND: Mem = field!(lend); const LCOUNT: Mem = field!(lcount); const SCOMPARE1: Mem = field!(scompare1);
const CCOUNT: Mem = field!(ccount); const CPI: Mem = field!(approximate_cpi); const INTERRUPT: Mem = field!(interrupt); const INTENABLE: Mem = field!(intenable);
const OFF_AR: i32 = std::mem::offset_of!(Cpu, ar) as i32;

/// Bytes of the frame below the six saved registers; keeps calls 16-byte aligned.
const FRAME: i8 = 24;
const CONTEXT: Mem = Mem::at(RSP, 0); const BUDGET: Mem = Mem::at(RSP, 8); const CHAIN: Mem = Mem::at(RSP, 12);
/// Where an exit by CUT names the instruction it stopped at: the block's pc and the index in it.
const CUT_PC: Mem = Mem::at(CPU, std::mem::offset_of!(Cpu, jit_cut) as i32); const CUT_INDEX: Mem = Mem::at(CPU, std::mem::offset_of!(Cpu, jit_cut) as i32 + 4);
const SAVED: [Reg; 6] = [RBX, RBP, R12, R13, R14, R15];

const TLB_ENTRY_SHIFT: u32 = std::mem::size_of::<TlbEntry>().trailing_zeros();
// Generated code indexes the TLB with a shift and masks window registers with 63.
const _: () = assert!(TLB_ENTRIES.is_power_of_two() && std::mem::size_of::<TlbEntry>().is_power_of_two() && NUM_AREGS == 64);
/// The LX7 raises LoadStoreError on 8- and 16-bit accesses to its instruction RAM window,
/// 0x4000_0000 and 64 MiB long (ESP32-S3 core-isa.h, XCHAL_INSTRAM0_VADDR and _SIZE), although
/// the TLB maps it for fetches and words: those accesses are the interpreter's.
const INSTRAM_SHIFT: u8 = 26;
const INSTRAM_TAG: u32 = 0x4000_0000 >> INSTRAM_SHIFT;

/// Out-of-line code, emitted after the block so that the usual path stays straight.
#[derive(Clone, Copy)]
enum Stub {
    /// out of budget in front of the instruction at `pc`
    Cut { at: Label, pc: u32, index: u32 },
    /// go on at `pc`, outside the block
    Left { at: Label, pc: u32 },
    /// `next` is LEND: take the loop back-edge, or return to `back` when execution goes on there
    LoopEnd { at: Label, back: Label, next: u32 },
    /// a register above a4 while a frame ahead may be live
    Overflow { at: Label, back: Label, max_ar: u8, pc: u32 },
    /// the interpreter runs the instruction, then the block goes on at `back`
    Exec { at: Label, back: Label, insn: *const Insn, pc: u32 },
}

/// The shared code a block jumps to; the numbers in `Shared` are its offsets in the cache.
struct Exits { chain: Label, trap_pre: Label, cut: Label, code_in_eax: Label }
#[derive(Clone, Copy, Default)]
struct Shared { len: usize, chain: u32, trap_pre: u32, cut: u32, code_in_eax: u32 }

/// Where generated code finds one TLB entry.
#[derive(Clone, Copy)]
struct TlbSlot { base: Reg, disp: usize }
impl TlbSlot { fn at(self, field: usize) -> Mem { Mem::at(self.base, (self.disp + field) as i32) } }

struct Gen<'a> {
    a: &'a mut Asm,
    /// address of the block's first instruction
    pc0: u32,
    stubs: &'a mut Vec<Stub>,
    exits: Exits,
    /// guest registers of the current instruction whose index is in `INDEX_REGS`
    indexed: [u8; 3],
    indexed_len: usize,
    /// where the current instruction hands itself to the interpreter, once something needs it
    slow: Option<Label>,
}

impl Gen<'_> {
    /// Guest register `n`. A frame's first four registers cannot wrap around the register file.
    fn ar(&mut self, n: u8) -> Mem {
        if n < 4 { return Mem::indexed(CPU, WB4, 2, OFF_AR + 4 * n as i32); }
        let k = match self.indexed[..self.indexed_len].iter().position(|&m| m == n) {
            Some(k) => k,
            None => {
                let k = self.indexed_len;
                self.a.lea(INDEX_REGS[k], Mem::at(WB4, n as i32));
                self.a.alu_i(Alu::And, INDEX_REGS[k], NUM_AREGS as u32 - 1);
                self.indexed[k] = n;
                self.indexed_len += 1;
                k
            }
        };
        Mem::indexed(CPU, INDEX_REGS[k], 2, OFF_AR)
    }
    fn load_ar(&mut self, d: Reg, n: u8) { let m = self.ar(n); self.a.load(d, m); }
    fn store_ar(&mut self, n: u8, s: Reg) { let m = self.ar(n); self.a.store(m, s); }

    /// Where to jump, before changing any state, when the interpreter must run this instruction.
    fn slow(&mut self) -> Label { match self.slow { Some(l) => l, None => { let l = self.a.label(); self.slow = Some(l); l } } }
    fn left_at(&mut self, pc: u32) -> Label { let at = self.a.label(); self.stubs.push(Stub::Left { at, pc }); at }
    /// Go on at the guest address in EAX.
    fn leave_to_eax(&mut self) { let l = self.exits.chain; self.a.jmp(l); }

    /// Call the interpreter for one instruction; anything but "go on" leaves the block.
    /// `silent` if it cannot change anything the dispatcher looks at between two blocks.
    fn call_exec(&mut self, insn: *const Insn, pc: u32, silent: bool) {
        if !silent { self.a.store_i(CHAIN, 0); }
        self.a.mov_q(RDI, CPU); self.a.mov_q(RSI, BUS);
        self.a.mov_iq(RDX, insn as u64); self.a.mov_i(RCX, pc);
        self.a.load_q(RAX, CONTEXT); self.a.call_m(Mem::at(RAX, context!(exec)));
        self.a.test(RAX, RAX);
        self.a.jcc(Cond::Ne, self.exits.code_in_eax);
    }

    /// Find the software-TLB entry covering `size` bytes at the address in ESI (`known` if it is
    /// a constant). EDX = the offset within it. Uncovered accesses are the interpreter's.
    fn tlb_probe(&mut self, known: Option<u32>, size: u32) -> TlbSlot {
        let slow = self.slow();
        if size < 4 { self.a.mov(RCX, RSI); self.a.shift_i(Shift::Shr, RCX, INSTRAM_SHIFT); self.a.alu_i(Alu::Cmp, RCX, INSTRAM_TAG); self.a.jcc(Cond::E, slow); }
        let slot = match known {
            Some(v) => TlbSlot { base: TLB, disp: tlb_index(v) << TLB_ENTRY_SHIFT },
            None => {
                self.a.mov(RAX, RSI); self.a.shift_i(Shift::Shr, RAX, TLB_INDEX_SHIFT as u8);
                self.a.mov(RCX, RSI); self.a.shift_i(Shift::Shr, RCX, TLB_XOR_SHIFT as u8);
                self.a.alu(Alu::Xor, RAX, RCX);
                self.a.alu_i(Alu::And, RAX, TLB_ENTRIES as u32 - 1);
                self.a.shift_i(Shift::Shl, RAX, TLB_ENTRY_SHIFT as u8);
                self.a.alu_q(Alu::Add, RAX, TLB);
                TlbSlot { base: RAX, disp: 0 }
            }
        };
        self.a.mov(RDX, RSI);
        self.a.alu_rm(Alu::Sub, RDX, slot.at(std::mem::offset_of!(TlbEntry, lo)));
        self.a.jcc(Cond::B, slow);
        // In 64 bits, so an access that ends past 4 GiB is above every limit.
        self.a.lea_q(RDI, Mem::at(RSI, size as i32));
        self.a.load(RCX, slot.at(std::mem::offset_of!(TlbEntry, hi)));
        self.a.alu_q(Alu::Cmp, RDI, RCX);
        self.a.jcc(Cond::A, slow);
        slot
    }

    /// ESI = the address a load or store is about to access; returns it if it is a constant.
    fn address(&mut self, i: &Insn) -> Option<u32> {
        if i.op == Op::L32r { self.a.mov_i(RSI, i.imm as u32); return Some(i.imm as u32); }
        self.load_ar(RSI, i.s);
        if i.imm != 0 { self.a.alu_i(Alu::Add, RSI, i.imm as u32); }
        None
    }

    fn fast_load(&mut self, i: &Insn) {
        let size = match i.op { Op::L8ui => 1, Op::L16ui | Op::L16si => 2, _ => 4 };
        let known = self.address(i);
        let slot = self.tlb_probe(known, size);
        self.a.load_q(RDI, slot.at(std::mem::offset_of!(TlbEntry, base)));
        let host = Mem::indexed(RDI, RDX, 0, 0);
        match i.op { Op::L8ui => self.a.load_u8(RAX, host), Op::L16ui => self.a.load_u16(RAX, host), Op::L16si => self.a.load_s16(RAX, host), _ => self.a.load(RAX, host) }
        self.store_ar(i.t, RAX);
    }

    fn fast_store(&mut self, i: &Insn) {
        let size = match i.op { Op::S8i => 1, Op::S16i => 2, _ => 4 };
        let known = self.address(i);
        let slot = self.tlb_probe(known, size);
        let slow = self.slow();
        self.a.cmp_m16_zero(slot.at(std::mem::offset_of!(TlbEntry, writable)));
        self.a.jcc(Cond::E, slow);
        // Stay here only when the write-version bump is one page's: not across its end, nor in
        // its first bytes, which an instruction that starts in the page before may include.
        self.a.lea(RCX, Mem::at(RDX, -(PREV_PAGE_BYTES as i32)));
        self.a.alu_i(Alu::And, RCX, (1 << VPAGE_SHIFT) - 1);
        self.a.alu_i(Alu::Cmp, RCX, (1 << VPAGE_SHIFT) - PREV_PAGE_BYTES - size);
        self.a.jcc(Cond::A, slow);
        self.a.load_q(RDI, slot.at(std::mem::offset_of!(TlbEntry, base)));
        self.load_ar(RCX, i.t);
        let host = Mem::indexed(RDI, RDX, 0, 0);
        // S32C1I stores only over the value in SCOMPARE1, and always returns the old one.
        let kept = (i.op == Op::S32c1i).then(|| self.a.label());
        if let Some(kept) = kept { self.a.load(RSI, host); self.a.alu_rm(Alu::Cmp, RSI, SCOMPARE1); self.a.jcc(Cond::Ne, kept); }
        match i.op { Op::S8i => self.a.store_8(host, RCX), Op::S16i => self.a.store_16(host, RCX), _ => self.a.store(host, RCX) }
        self.a.shift_i(Shift::Shr, RDX, VPAGE_SHIFT as u8);
        self.a.alu_rm(Alu::Add, RDX, slot.at(std::mem::offset_of!(TlbEntry, vbase)));
        self.a.alu_mi(Alu::Add, Mem::indexed(PVER, RDX, 2, 0), 1);
        if let Some(kept) = kept { self.a.bind(kept); self.store_ar(i.t, RSI); }
    }

    /// PS or INTENABLE changed: if an enabled interrupt is pending, the dispatcher decides
    /// whether the core takes it now.
    fn recheck_interrupts(&mut self) {
        let none = self.a.label();
        self.a.load(RCX, INTENABLE); self.a.alu_i(Alu::Or, RCX, INTTYPE_NMI); self.a.alu_rm(Alu::And, RCX, INTERRUPT); self.a.jcc(Cond::E, none);
        self.a.store_i(CHAIN, 0);
        self.a.bind(none);
    }

    /// Windowed calls are illegal, and the interpreter's, unless PS.WOE is set.
    fn require_woe(&mut self) { let slow = self.slow(); self.a.test_mi(PS, ps::WOE); self.a.jcc(Cond::E, slow); }
    /// PS.CALLINC = the constant `n`.
    fn set_callinc(&mut self, n: u32) { self.a.alu_mi(Alu::And, PS, !ps::CALLINC_MASK); self.a.alu_mi(Alu::Or, PS, n << ps::CALLINC_SHIFT); }

    /// `d` = `op`(s, t), with the operands in EAX and ECX.
    fn binary(&mut self, i: &Insn, op: impl FnOnce(&mut Asm)) { self.load_ar(RAX, i.s); self.load_ar(RCX, i.t); op(self.a); self.store_ar(i.r, RAX); }
    fn alu(&mut self, i: &Insn, op: Alu) { self.load_ar(RAX, i.s); let t = self.ar(i.t); self.a.alu_rm(op, RAX, t); self.store_ar(i.r, RAX); }
    fn shift(&mut self, op: Shift, d: u8, s: u8, n: u32) { self.load_ar(RAX, s); self.a.shift_i(op, RAX, n as u8); self.store_ar(d, RAX); }

    /// Translate `i`, the instruction at `pc`, or return `None` without emitting anything.
    /// `next` follows it; `fast` allows memory accesses through the TLB.
    fn translate(&mut self, i: &Insn, pc: u32, next: u32, fast: bool) -> Option<Flow> {
        use Op::*;
        let (r, s, t, immu, imm2) = (i.r, i.s, i.t, i.imm as u32, i.imm2 as u32);
        if i.op == S32c1i && fast { self.fast_store(i); return Some(Flow::Next); }
        match i.op {
            Nop | NopN | Isync | Rsync | Esync | Dsync | Excw | Memw | Extw
            | Dpfr | Dpfw | Dpfro | Dpfwo | Dhwb | Dhwbi | Dhi | Dii | Ipf | Ihi | Iii | Ipfl | Ihu | Iiu | Dpfl | Dhu | Diu => {}

            // ---- moves and arithmetic
            Movi => { let d = self.ar(t); self.a.store_i(d, immu); }
            MoviN => { let d = self.ar(s); self.a.store_i(d, immu); }
            Mov | MovN => { self.load_ar(RAX, s); self.store_ar(t, RAX); }
            Add | AddN => self.alu(i, Alu::Add),
            Sub => self.alu(i, Alu::Sub),
            And => self.alu(i, Alu::And),
            Or => self.alu(i, Alu::Or),
            Xor => self.alu(i, Alu::Xor),
            Addi | Addmi | AddiN => {
                let d = if i.op == AddiN { r } else { t };
                if d == s { let m = self.ar(d); self.a.alu_mi(Alu::Add, m, immu); }
                else { self.load_ar(RAX, s); self.a.alu_i(Alu::Add, RAX, immu); self.store_ar(d, RAX); }
            }
            Addx2 | Addx4 | Addx8 => { let n = match i.op { Addx2 => 1, Addx4 => 2, _ => 3 }; self.binary(i, |a| a.lea(RAX, Mem::indexed(RCX, RAX, n, 0))); }
            Subx2 | Subx4 | Subx8 => { let n = match i.op { Subx2 => 1, Subx4 => 2, _ => 3 }; self.binary(i, |a| { a.shift_i(Shift::Shl, RAX, n); a.alu(Alu::Sub, RAX, RCX); }); }
            Neg => { self.load_ar(RAX, t); self.a.unary(Unary::Neg, RAX); self.store_ar(r, RAX); }
            Abs => { self.load_ar(RCX, t); self.a.mov(RAX, RCX); self.a.unary(Unary::Neg, RAX); self.a.cmov(Cond::S, RAX, RCX); self.store_ar(r, RAX); }
            Extui => {
                let shift = immu & 31;
                self.load_ar(RAX, t);
                if shift != 0 { self.a.shift_i(Shift::Shr, RAX, shift as u8); }
                if shift + imm2 < 32 { self.a.alu_i(Alu::And, RAX, (1 << imm2) - 1); }
                self.store_ar(r, RAX);
            }
            Sext => { let n = (31 - immu) as u8; self.load_ar(RAX, s); self.a.shift_i(Shift::Shl, RAX, n); self.a.shift_i(Shift::Sar, RAX, n); self.store_ar(r, RAX); }
            Clamps => {
                let high = (1u32 << immu) - 1;
                self.load_ar(RAX, s);
                self.a.mov_i(RCX, !high); self.a.alu(Alu::Cmp, RAX, RCX); self.a.cmov(Cond::L, RAX, RCX);
                self.a.mov_i(RCX, high); self.a.alu(Alu::Cmp, RAX, RCX); self.a.cmov(Cond::G, RAX, RCX);
                self.store_ar(r, RAX);
            }
            Min | Max | Minu | Maxu => {
                let c = match i.op { Min => Cond::G, Max => Cond::L, Minu => Cond::A, _ => Cond::B };
                self.binary(i, |a| { a.alu(Alu::Cmp, RAX, RCX); a.cmov(c, RAX, RCX); });
            }
            Moveqz | Movnez | Movltz | Movgez => {
                let c = match i.op { Moveqz => Cond::E, Movnez => Cond::Ne, Movltz => Cond::L, _ => Cond::Ge };
                self.load_ar(RAX, r); self.load_ar(RCX, s);
                let t = self.ar(t);
                self.a.alu_mi(Alu::Cmp, t, 0); self.a.cmov(c, RAX, RCX);
                self.store_ar(r, RAX);
            }
            Movf | Movt => {
                self.load_ar(RAX, r); self.load_ar(RCX, s);
                self.a.test_mi(BR, 1 << t); self.a.cmov(if i.op == Movf { Cond::E } else { Cond::Ne }, RAX, RCX);
                self.store_ar(r, RAX);
            }
            Salt | Saltu => { let c = if i.op == Salt { Cond::L } else { Cond::B }; self.binary(i, |a| { a.alu(Alu::Cmp, RAX, RCX); a.set(c, RAX); a.ext_u8(RAX, RAX); }); }

            // ---- shifts; the ones by SAR (0..=63) work on 64 bits, where 32 and more need no case
            Slli => self.shift(Shift::Shl, r, s, immu & 31),
            Srai => self.shift(Shift::Sar, r, t, immu & 31),
            Srli => self.shift(Shift::Shr, r, t, immu & 31),
            Ssr => { self.load_ar(RAX, s); self.a.alu_i(Alu::And, RAX, 31); self.a.store(SAR, RAX); }
            Ssl => { self.load_ar(RAX, s); self.a.alu_i(Alu::And, RAX, 31); self.a.unary(Unary::Neg, RAX); self.a.alu_i(Alu::Add, RAX, 32); self.a.store(SAR, RAX); }
            Ssa8l => { self.load_ar(RAX, s); self.a.alu_i(Alu::And, RAX, 3); self.a.shift_i(Shift::Shl, RAX, 3); self.a.store(SAR, RAX); }
            Ssa8b => { self.load_ar(RAX, s); self.a.alu_i(Alu::And, RAX, 3); self.a.shift_i(Shift::Shl, RAX, 3); self.a.unary(Unary::Neg, RAX); self.a.alu_i(Alu::Add, RAX, 32); self.a.store(SAR, RAX); }
            Ssai => self.a.store_i(SAR, immu & 31),
            Sll => {
                self.load_ar(RAX, s);
                self.a.mov_i(RCX, 32); self.a.alu_rm(Alu::Sub, RCX, SAR);          // CL counts modulo 64
                self.a.shift_clq(Shift::Shl, RAX);
                self.store_ar(r, RAX);
            }
            Srl => { self.load_ar(RAX, t); self.a.load(RCX, SAR); self.a.shift_clq(Shift::Shr, RAX); self.store_ar(r, RAX); }
            Sra => { let m = self.ar(t); self.a.load_s32q(RAX, m); self.a.load(RCX, SAR); self.a.shift_clq(Shift::Sar, RAX); self.store_ar(r, RAX); }
            Src => {
                self.load_ar(RAX, s); self.a.shift_iq(Shift::Shl, RAX, 32);
                self.load_ar(RDX, t); self.a.alu_q(Alu::Or, RAX, RDX);
                self.a.load(RCX, SAR); self.a.shift_clq(Shift::Shr, RAX);
                self.store_ar(r, RAX);
            }
            Nsau => { self.load_ar(RAX, s); self.a.mov_i(RDX, 63); self.a.bsr(RCX, RAX); self.a.cmov(Cond::E, RCX, RDX); self.a.alu_i(Alu::Xor, RCX, 31); self.store_ar(t, RCX); }
            Nsa => {
                // leading zeros of ((v ^ sign) << 1) | 1, which is never 0
                self.load_ar(RAX, s); self.a.mov(RCX, RAX); self.a.shift_i(Shift::Sar, RCX, 31); self.a.alu(Alu::Xor, RAX, RCX);
                self.a.alu(Alu::Add, RAX, RAX); self.a.alu_i(Alu::Or, RAX, 1);
                self.a.bsr(RCX, RAX); self.a.alu_i(Alu::Xor, RCX, 31);
                self.store_ar(t, RCX);
            }

            // ---- multiply and divide
            Mull => self.binary(i, |a| a.imul(RAX, RCX)),
            Muluh => self.binary(i, |a| { a.unary(Unary::Mul, RCX); a.mov(RAX, RDX); }),
            Mulsh => self.binary(i, |a| { a.unary(Unary::Imul, RCX); a.mov(RAX, RDX); }),
            Mul16u => self.binary(i, |a| { a.ext_u16(RAX, RAX); a.ext_u16(RCX, RCX); a.imul(RAX, RCX); }),
            Mul16s => self.binary(i, |a| { a.ext_s16(RAX, RAX); a.ext_s16(RCX, RCX); a.imul(RAX, RCX); }),
            // The interpreter raises the exception for a divisor of 0. A divisor of -1 is done
            // apart because i32::MIN / -1 faults on the host; its quotient wraps to i32::MIN.
            Quou | Remu => {
                let slow = self.slow();
                self.load_ar(RCX, t); self.a.test(RCX, RCX); self.a.jcc(Cond::E, slow);
                self.load_ar(RAX, s); self.a.alu(Alu::Xor, RDX, RDX); self.a.unary(Unary::Div, RCX);
                self.store_ar(r, if i.op == Quou { RAX } else { RDX });
            }
            Quos | Rems => {
                let slow = self.slow();
                self.load_ar(RCX, t); self.a.test(RCX, RCX); self.a.jcc(Cond::E, slow);
                self.load_ar(RAX, s);
                let d = self.ar(r);
                let (minus_one, done) = (self.a.label(), self.a.label());
                self.a.alu_i(Alu::Cmp, RCX, u32::MAX); self.a.jcc(Cond::E, minus_one);
                self.a.cdq(); self.a.unary(Unary::Idiv, RCX);
                if i.op == Rems { self.a.mov(RAX, RDX); }
                self.a.jmp(done);
                self.a.bind(minus_one);
                if i.op == Quos { self.a.unary(Unary::Neg, RAX); } else { self.a.alu(Alu::Xor, RAX, RAX); }
                self.a.bind(done);
                self.a.store(d, RAX);
            }

            // ---- memory
            L8ui | L16ui | L16si | L32i | L32iN | L32ai | L32r | L32e if fast => self.fast_load(i),
            S8i | S16i | S32i | S32iN | S32ri | S32nb | S32e if fast => self.fast_store(i),

            // ---- special registers; the others are the interpreter's
            Rsr if immu == sr::CCOUNT => {
                // CCOUNT is brought up to date when the run ends: add what it retired so far
                self.a.load(RAX, BUDGET); self.a.alu(Alu::Sub, RAX, LEFT); self.a.alu_i(Alu::Sub, RAX, 1);
                self.a.load(RCX, CPI); self.a.imul(RAX, RCX); self.a.alu_rm(Alu::Add, RAX, CCOUNT);
                self.store_ar(t, RAX);
            }
            Rsr => { let m = plain_register(immu)?; self.a.load(RAX, m); self.store_ar(t, RAX); }
            Wsr if matches!(immu, sr::PS | sr::INTENABLE) => {
                self.load_ar(RAX, t);
                if immu == sr::PS { self.a.alu_i(Alu::And, RAX, PS_WRITABLE); self.a.store(PS, RAX); } else { self.a.store(INTENABLE, RAX); }
                self.recheck_interrupts();
            }
            Wsr if immu == sr::SCOMPARE1 => { self.load_ar(RAX, t); self.a.store(SCOMPARE1, RAX); }
            Rsil => {
                self.a.load(RAX, PS); self.a.mov(RDX, RAX);
                self.a.alu_i(Alu::And, RDX, !ps::INTLEVEL_MASK); self.a.alu_i(Alu::Or, RDX, immu & 0xf); self.a.store(PS, RDX);
                self.store_ar(t, RAX);
                self.recheck_interrupts();
            }

            // ---- control transfers
            J => { let l = self.left_at(immu); self.a.jmp(l); return Some(Flow::Gone); }
            Jx => { self.load_ar(RAX, s); self.leave_to_eax(); return Some(Flow::Gone); }
            Ret | RetN => { self.load_ar(RAX, 0); self.leave_to_eax(); return Some(Flow::Gone); }
            Call0 | Callx0 => {
                if i.op == Callx0 { self.load_ar(RAX, s); } else { self.a.mov_i(RAX, immu); }
                let link = self.ar(0); self.a.store_i(link, next);
                self.leave_to_eax(); return Some(Flow::Gone);
            }
            Call4 | Call8 | Call12 | Callx4 | Callx8 | Callx12 => {
                let n = match i.op { Call4 | Callx4 => 1u32, Call8 | Callx8 => 2, _ => 3 };
                self.require_woe();
                if matches!(i.op, Callx4 | Callx8 | Callx12) { self.load_ar(RAX, s); } else { self.a.mov_i(RAX, immu); }
                self.set_callinc(n);
                let link = self.ar(4 * n as u8); self.a.store_i(link, n << 30 | next & 0x3fff_ffff);
                self.leave_to_eax(); return Some(Flow::Gone);
            }
            Entry if s <= 3 => {
                self.require_woe();
                self.load_ar(RAX, s); self.a.alu_i(Alu::Sub, RAX, immu);
                self.a.load(RCX, PS); self.a.shift_i(Shift::Shr, RCX, ps::CALLINC_SHIFT as u8); self.a.alu_i(Alu::And, RCX, 3);
                self.a.alu_rm(Alu::Add, RCX, WINDOWBASE); self.a.alu_i(Alu::And, RCX, NUM_WINDOWS - 1);
                self.a.store(WINDOWBASE, RCX);
                self.a.load(RDX, WINDOWSTART); self.a.bts(RDX, RCX); self.a.store(WINDOWSTART, RDX);
                self.a.lea(WB4, Mem::indexed(RCX, RCX, 1, 0)); self.a.alu(Alu::Add, WB4, RCX);
                self.store_ar(s, RAX);
                return Some(Flow::Rotated);
            }
            Retw | RetwN => {
                self.require_woe();
                let slow = self.slow();
                self.load_ar(RAX, 0); self.a.mov(RCX, RAX); self.a.shift_i(Shift::Shr, RCX, 30);
                self.a.jcc(Cond::E, slow);                                       // a0 names no caller frame
                self.a.load(RSI, WINDOWBASE); self.a.mov(RDX, RSI); self.a.alu(Alu::Sub, RDX, RCX); self.a.alu_i(Alu::And, RDX, NUM_WINDOWS - 1);
                self.a.load(RDI, WINDOWSTART); self.a.bt(RDI, RDX); self.a.jcc(Cond::Ae, slow);   // window underflow
                self.a.btr(RDI, RSI); self.a.store(WINDOWSTART, RDI); self.a.store(WINDOWBASE, RDX);
                self.a.lea(WB4, Mem::indexed(RDX, RDX, 1, 0)); self.a.alu(Alu::Add, WB4, RDX);
                self.a.shift_i(Shift::Shl, RCX, ps::CALLINC_SHIFT as u8);
                self.a.alu_mi(Alu::And, PS, !ps::CALLINC_MASK); self.a.load(RDX, PS); self.a.alu(Alu::Or, RDX, RCX); self.a.store(PS, RDX);
                self.a.alu_i(Alu::And, RAX, 0x3fff_ffff);
                if pc & 0xc000_0000 != 0 { self.a.alu_i(Alu::Or, RAX, pc & 0xc000_0000); }
                self.leave_to_eax(); return Some(Flow::Gone);
            }
            Loop | Loopnez | Loopgtz => {
                self.load_ar(RAX, s);
                self.a.lea(RCX, Mem::at(RAX, -1)); self.a.store(LCOUNT, RCX);
                self.a.store_i(LBEG, next); self.a.store_i(LEND, immu);
                if i.op != Loop {
                    let skip = self.left_at(immu);
                    self.a.test(RAX, RAX); self.a.jcc(if i.op == Loopnez { Cond::E } else { Cond::Le }, skip);
                }
            }
            Beqz | BeqzN | Bnez | BnezN | Bltz | Bgez | Beqi | Bnei | Blti | Bgei | Bltui | Bgeui => {
                let (c, v) = match i.op {
                    Beqz | BeqzN => (Cond::E, 0), Bnez | BnezN => (Cond::Ne, 0), Bltz => (Cond::L, 0), Bgez => (Cond::Ge, 0),
                    Beqi => (Cond::E, imm2), Bnei => (Cond::Ne, imm2), Blti => (Cond::L, imm2), Bgei => (Cond::Ge, imm2),
                    Bltui => (Cond::B, imm2), _ => (Cond::Ae, imm2),
                };
                let taken = self.left_at(immu);
                let m = self.ar(s); self.a.alu_mi(Alu::Cmp, m, v); self.a.jcc(c, taken);
            }
            Beq | Bne | Blt | Bge | Bltu | Bgeu => {
                let c = match i.op { Beq => Cond::E, Bne => Cond::Ne, Blt => Cond::L, Bge => Cond::Ge, Bltu => Cond::B, _ => Cond::Ae };
                let taken = self.left_at(immu);
                self.load_ar(RAX, s); let m = self.ar(t); self.a.alu_rm(Alu::Cmp, RAX, m); self.a.jcc(c, taken);
            }
            Bnone | Bany | Ball | Bnall => {
                let taken = self.left_at(immu);
                self.load_ar(RAX, s);
                if matches!(i.op, Ball | Bnall) { self.a.unary(Unary::Not, RAX); }
                let m = self.ar(t); self.a.alu_rm(Alu::And, RAX, m);
                self.a.jcc(if matches!(i.op, Bnone | Ball) { Cond::E } else { Cond::Ne }, taken);
            }
            Bbc | Bbs => {
                let taken = self.left_at(immu);
                self.load_ar(RAX, s); self.load_ar(RCX, t); self.a.bt(RAX, RCX);
                self.a.jcc(if i.op == Bbc { Cond::Ae } else { Cond::B }, taken);
            }
            Bbci | Bbsi => { let taken = self.left_at(immu); let m = self.ar(s); self.a.test_mi(m, 1 << imm2); self.a.jcc(if i.op == Bbci { Cond::E } else { Cond::Ne }, taken); }
            Bf | Bt => { let taken = self.left_at(immu); self.a.test_mi(BR, 1 << s); self.a.jcc(if i.op == Bf { Cond::E } else { Cond::Ne }, taken); }
            _ => return None,
        }
        Some(Flow::Next)
    }

    fn emit_stub(&mut self, stub: Stub) {
        match stub {
            Stub::Cut { at, pc, index } => { self.a.bind(at); self.a.store_i(PC, pc); self.a.store_i(CUT_PC, self.pc0); self.a.store_i(CUT_INDEX, index); let l = self.exits.cut; self.a.jmp(l); }
            Stub::Left { at, pc } => { self.a.bind(at); self.a.mov_i(RAX, pc); self.leave_to_eax(); }
            Stub::LoopEnd { at, back, next } => {
                self.a.bind(at); self.a.alu_mi(Alu::Cmp, LCOUNT, 0); self.a.jcc(Cond::E, back);
                self.a.alu_mi(Alu::Sub, LCOUNT, 1); self.a.load(RAX, LBEG);
                self.a.alu_i(Alu::Cmp, RAX, next); self.a.jcc(Cond::E, back);
                self.leave_to_eax();
            }
            Stub::Overflow { at, back, max_ar, pc } => {
                self.a.bind(at);
                self.a.mov_q(RDI, CPU); self.a.mov_i(RSI, max_ar as u32); self.a.mov_i(RDX, pc);
                self.a.load_q(RAX, CONTEXT); self.a.call_m(Mem::at(RAX, context!(overflow)));
                self.a.test(RAX, RAX); self.a.jcc(Cond::E, back);
                let l = self.exits.trap_pre; self.a.jmp(l);
            }
            Stub::Exec { at, back, insn, pc } => { self.a.bind(at); self.call_exec(insn, pc, false); self.a.jmp(back); }
        }
    }
}

/// What follows a translated instruction.
#[derive(PartialEq, Eq)]
enum Flow {
    /// the next instruction, unless a loop ends here
    Next,
    /// the same, in another register window
    Rotated,
    /// nothing: every path left the block
    Gone,
}

/// The bits of PS that `Cpu::write_sr` keeps.
const PS_WRITABLE: u32 = 0x0007_ff3f;
/// The field a special register is, if `Cpu::read_sr` returns it as it is at any time.
fn plain_register(n: u32) -> Option<Mem> {
    Some(match n {
        sr::PS => PS, sr::PRID => field!(prid), sr::SCOMPARE1 => SCOMPARE1, sr::SAR => SAR, sr::INTENABLE => INTENABLE,
        sr::EXCCAUSE => field!(exccause), sr::EXCVADDR => field!(excvaddr),
        _ => return None,
    })
}
/// The block may be chained into although this first instruction needs an exact CCOUNT.
pub fn exact_in_chain(i: &Insn) -> bool { i.op == Op::Rsr && i.imm as u32 == sr::CCOUNT }

/// The interpreter's part of this untranslated instruction changes no interrupt, device, timer or
/// waiting state and cannot fail without a trap, so the next block may follow it directly.
fn silent(i: &Insn) -> bool {
    use Op::*;
    match i.op {
        Rsr => !must_start_block(i),
        Movsp | Andb | Andbc | Orb | Orbc | Xorb | Any4 | All4 | Any8 | All8
        | AddS | SubS | MulS | MaddS | MsubS | MaddnS | DivnS | RoundS | TruncS | FloorS | CeilS | FloatS | UfloatS | UtruncS
        | MovS | AbsS | NegS | Rfr | Wfr | Div0S | Nexp01S | ConstS | Recip0S | Rsqrt0S | Sqrt0S | MksadjS | MkdadjS | AddexpS | AddexpmS
        | UnS | OeqS | UeqS | OltS | UltS | OleS | UleS | MoveqzS | MovnezS | MovltzS | MovgezS | MovfS | MovtS => true,
        _ => false,
    }
}

/// The code all blocks share, from the start of the cache: the entry, the chain and the exits.
fn emit_shared(a: &mut Asm) -> Shared {
    a.clear();
    // enter(cpu, bus, context, budget, first instruction)
    for r in SAVED { a.push(r); }
    a.add_rsp(-FRAME);
    a.store_q(CONTEXT, RDX); a.store(BUDGET, RCX); a.load(RAX, Mem::at(RDX, context!(chain))); a.store(CHAIN, RAX);
    a.mov_q(CPU, RDI); a.mov_q(BUS, RSI); a.mov(LEFT, RCX);
    a.load_q(TLB, Mem::at(RDX, context!(tlb))); a.load_q(PVER, Mem::at(RDX, context!(page_ver)));
    a.load(WB4, WINDOWBASE); a.shift_i(Shift::Shl, WB4, 2);
    a.jmp_r(R8);

    // go on at the guest address in EAX: `BlockCache::chain_target`, in generated code
    let chain = a.here();
    let (end, exit) = (a.label(), a.label());
    macro_rules! entry { ($f:ident) => { Mem::at(RCX, std::mem::offset_of!(Entry, $f) as i32) }; }
    const VERSION: i32 = std::mem::size_of::<u32>() as i32;
    a.store(PC, RAX);
    a.alu_mi(Alu::Cmp, CHAIN, 0); a.jcc(Cond::E, end);
    a.mov(RCX, RAX); a.shift_i(Shift::Shr, RCX, 1); a.mov(RDX, RAX); a.shift_i(Shift::Shr, RDX, 16); a.alu(Alu::Xor, RCX, RDX);
    a.alu_i(Alu::And, RCX, ENTRIES as u32 - 1); a.shift_i(Shift::Shl, RCX, std::mem::size_of::<Entry>().trailing_zeros() as u8);
    a.load_q(RDX, CONTEXT); a.load_q(RSI, Mem::at(RDX, context!(entries))); a.alu_q(Alu::Add, RCX, RSI);
    a.alu_rm(Alu::Cmp, RAX, entry!(pc)); a.jcc(Cond::Ne, end);
    a.load_u8(RAX, entry!(chain)); a.test(RAX, RAX); a.jcc(Cond::E, end);
    for page in 0..2 {
        let at = |m: i32| Mem::at(RCX, m + page * VERSION);
        a.load(RAX, at(std::mem::offset_of!(Entry, vidx) as i32)); a.load(RAX, Mem::indexed(PVER, RAX, 2, 0));
        a.alu_rm(Alu::Cmp, RAX, at(std::mem::offset_of!(Entry, ver) as i32)); a.jcc(Cond::Ne, end);
    }
    a.load(RAX, entry!(code)); a.load_q(RDX, Mem::at(RDX, context!(code))); a.alu_q(Alu::Add, RAX, RDX);
    a.jmp_r(RAX);
    a.bind(end); a.alu(Alu::Xor, RAX, RAX); a.jmp(exit);

    // in front of the instruction `Cpu::jit_cut` names, which was counted but did not run
    let cut = a.here();
    a.alu_i(Alu::Add, LEFT, 1); a.mov_i(RAX, EXIT_CUT << 16); a.jmp(exit);
    // the same after a trap in front of an instruction
    let trap_pre = a.here();
    a.alu_i(Alu::Add, LEFT, 1); a.mov_i(RAX, EXIT_TRAP_PRE);
    let code_in_eax = a.here();
    a.shift_i(Shift::Shl, RAX, 16);
    a.bind(exit);
    a.load(RCX, BUDGET); a.alu(Alu::Sub, RCX, LEFT); a.alu(Alu::Or, RAX, RCX);
    a.add_rsp(FRAME);
    for r in SAVED.iter().rev() { a.pop(*r); }
    a.ret();
    Shared { len: 0, chain, trap_pre, cut, code_in_eax }
}

/// Compile one block. Fills `insns[i].off` with each instruction's byte offset from the start
/// of the code (the entry argument of `run`) and returns the code's offset in the cache.
pub fn compile(cc: &mut CodeCache, insns: &mut [BlockInsn], pc0: u32, fast: bool) -> Option<u32> {
    if cc.remaining() < MAX_BLOCK_CODE || !cc.map() { return None; }
    let (asm, stubs, shared, off) = (&mut cc.asm, &mut cc.stubs, cc.shared, cc.used as u32);
    asm.clear(); stubs.clear();
    let mut shared_at = |at: u32| { let l = asm.label(); asm.bind_before(l, off - at); l };
    let exits = Exits { chain: shared_at(shared.chain), trap_pre: shared_at(shared.trap_pre), cut: shared_at(shared.cut), code_in_eax: shared_at(shared.code_in_eax) };
    let mut g = Gen { a: asm, pc0, stubs, exits, indexed: [0; 3], indexed_len: 0, slow: None };

    // frames ahead already verified free within this block (reset when the window may have moved)
    let mut checked_frames = 0u32;
    let mut pc = pc0;
    for (index, block_insn) in insns.iter_mut().enumerate() {
        let (i, max_ar) = (block_insn.insn, block_insn.max_ar);
        let next = pc.wrapping_add(i.len as u32);
        block_insn.off = g.a.here();
        g.indexed_len = 0;
        let cut = g.a.label();
        g.stubs.push(Stub::Cut { at: cut, pc, index: index as u32 });
        g.a.alu_i(Alu::Sub, LEFT, 1); g.a.jcc(Cond::B, cut);

        // Window overflow: is one of the next max_ar/4 frames live? The helper decides exactly.
        // WINDOWSTART cannot change between two instructions of a block unless a helper ran.
        let frames = (max_ar / 4) as u32;
        if frames > checked_frames {
            checked_frames = frames;
            let (at, back) = (g.a.label(), g.a.label());
            g.a.load(RAX, WINDOWSTART); g.a.mov(RCX, RAX); g.a.shift_i(Shift::Shl, RCX, NUM_WINDOWS as u8); g.a.alu(Alu::Or, RAX, RCX);
            g.a.load(RCX, WINDOWBASE); g.a.alu_i(Alu::Add, RCX, 1); g.a.shift_cl(Shift::Shr, RAX);
            g.a.test_i(RAX, (1 << frames) - 1); g.a.jcc(Cond::Ne, at);
            g.a.bind(back);
            g.stubs.push(Stub::Overflow { at, back, max_ar, pc });
        }

        let insn: *const Insn = &raw const block_insn.insn;
        let done = g.a.label();
        g.slow = None;
        let (before, stubs_before) = (g.a.here(), g.stubs.len());
        match g.translate(&i, pc, next, fast) {
            Some(flow) => {
                if let Some(at) = g.slow { g.stubs.push(Stub::Exec { at, back: done, insn, pc }); }
                if flow != Flow::Gone {
                    // zero-overhead loop back-edge; the interpreter's own path already took it
                    let at = g.a.label();
                    g.a.alu_mi(Alu::Cmp, LEND, next); g.a.jcc(Cond::E, at);
                    g.stubs.push(Stub::LoopEnd { at, back: done, next });
                }
                if flow == Flow::Rotated { checked_frames = 0; }
            }
            None => {
                debug_assert!(g.a.here() == before && g.stubs.len() == stubs_before, "a refused translation emits nothing");
                g.call_exec(insn, pc, silent(&i));
                g.a.load(WB4, WINDOWBASE); g.a.shift_i(Shift::Shl, WB4, 2);
                checked_frames = 0;
            }
        }
        g.a.bind(done);
        pc = next;
    }
    // fell off the end of the block
    g.a.mov_i(RAX, pc); g.leave_to_eax();
    for k in 0..g.stubs.len() { let stub = g.stubs[k]; g.emit_stub(stub); }
    cc.publish()?;
    Some(off)
}

/// Run compiled code. Returns `done | code << 16`; see the CODE_* constants.
///
/// # Safety
/// `code` must be an address returned by `CodeCache::entry_point` for live code produced
/// by `compile`, and `entry` must be an instruction offset recorded by that compilation.
/// The owning cache must remain alive and cannot reset or overwrite the code until return. `h`
/// must have been created by `Helpers::new::<B>()`. The backing `BlockInsn` slice passed to
/// `compile` must remain alive and unmoved until `code` can no longer run because fallback paths
/// embed pointers into it. Code compiled with `fast = true` requires `Some(fm)`; it must describe
/// `bus`, including valid unmoved backing buffers for its TLB entries, and remain valid for this call.
pub unsafe fn run<B: Bus>(code: *const u8, cpu: &mut Cpu, bus: &mut B, h: &Helpers, budget: u32, entry: u32, fm: Option<FastMem>) -> u32 {
    type Enter<B> = extern "C" fn(*mut Cpu, *mut B, *const Context, u32, *const u8) -> u32;
    let (base, entries) = cpu.blocks.native_tables();
    // SAFETY: The cache holds a compiled block, so the shared entry code is at its start; it has
    // this ABI, and `h` ties the helpers to the concrete bus type.
    let enter: Enter<B> = unsafe { std::mem::transmute(base) };
    let (tlb, page_ver) = match fm { Some(m) => (m.tlb, m.page_ver), None => (std::ptr::null(), std::ptr::null_mut()) };
    // Without write versions no other block can be known to be valid, and an observer wants to
    // hear of every one.
    let chain = fm.is_some() && !cpu.blocks.observed;
    let context = Context { exec: h.exec, overflow: h.overflow, tlb, page_ver, entries, code: base, chain: chain as u32 };
    // The interpreter asks the bus after every instruction whether to stop; generated code only
    // after a helper. A request already standing therefore bounds the run to one instruction.
    let budget = if bus.block_break() { budget.min(1) } else { budget };
    enter(cpu, bus, &context, budget, code.wrapping_add(entry as usize))
}
