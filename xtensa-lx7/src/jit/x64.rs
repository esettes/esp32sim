//! Code generation for scheduled blocks on x86-64 Linux. It follows the contract described in
//! `jit/mod.rs`: a compiled block and the interpreter leave bit-identical machine state.
//!
//! Register plan (System V; all callee-saved, so helpers may be called freely):
//!   rbx = &Cpu, rbp = windowbase*4, r12d = the live frames ahead (WINDOWSTART rotated so that bit
//!   0 is the frame after the current one), r13d = instructions left, r14 = TLB entries,
//!   r15 = write-version counters. The frame keeps &Context at [rsp] and the budget at [rsp+8].
//! Guest register `n` lives at `ar[(rbp + n) & 63]`; r8-r10 hold the indices of the current
//! instruction, and rax, rcx, rdx, rsi, rdi are free.
//!
//! Whatever has no translation here, and every memory access the software TLB does not vouch
//! for, is executed by the interpreter's `exec_insn` through `h_exec`. That is the only slow
//! path: faults, device registers and refused accesses therefore have one implementation.
//!
//! A block runs whole or is left where it stops. Its head takes the whole block off the
//! instructions left and checks that the memory it was compiled from has not been written since;
//! an exit in the middle gives back what did not run. Budgets end inside a block all the time, so
//! a block where that happened a few times gets a second translation, its *counted* one, which
//! the head turns to and which looks at the instructions left in front of each instruction.
//! Until then, and where a window overflow is due, the dispatcher in `block.rs` interprets.
//!
//! Blocks go on to each other directly. A branch to a constant address first looks its target up
//! as the dispatcher would (`link`), and is then patched to jump there; returns and computed
//! jumps look it up every time (`chain`). An instruction run by the interpreter may have changed
//! what the dispatcher looks at between two blocks (interrupts, devices, a fault to report).
//! After most of them `HOLD` is therefore taken off both the instructions left and the budget:
//! their difference, which counts what ran, stays, and the next block's head finds too few left.
use crate::block::{ends_block, must_start_block, BlockInsn, Entry, ENTRIES};
use crate::bus::{Bus, FastMem, TlbEntry, TLB_ENTRIES, TLB_INDEX_SHIFT, TLB_XOR_SHIFT, VPAGE_SHIFT};
use crate::decode::{Insn, Op};
use crate::exec::{defer_instruction, exec_insn, word_access};
use crate::state::{ps, sr, Cpu, INTTYPE_NMI, NUM_AREGS, NUM_WINDOWS};
use emu_core::bus::{tlb_index, PREV_PAGE_BYTES};
use emu_core::jit_x64::{Alu, Asm, Cond, Label, Mem, Reg, Shift, Unary, R10, R12, R13, R14, R15, R8, R9, RAX, RBP, RBX, RCX, RDI, RDX, RSI, RSP};
use std::collections::HashMap;
use std::ffi::{c_int, c_void};

pub const AVAILABLE: bool = true;
pub const NONE: u32 = u32::MAX;

// ------------------------------------------------------------------ executable memory
extern "C" {
    fn mmap(addr: *mut c_void, len: usize, prot: c_int, flags: c_int, fd: c_int, off: i64) -> *mut c_void;
    fn munmap(addr: *mut c_void, len: usize) -> c_int;
    fn madvise(addr: *mut c_void, len: usize, advice: c_int) -> c_int;
}
const PROT_READ_WRITE_EXEC: c_int = 1 | 2 | 4;
const MADV_HUGEPAGE: c_int = 14;
const MAP_PRIVATE_ANON_NORESERVE: c_int = 0x02 | 0x20 | 0x4000;

/// Generated code of one CPU, plus the buffers `compile` reuses for every block. The mapping is
/// made when the first block is compiled, so a CPU that only interprets has no executable memory.
/// The first half holds what blocks usually run, the second the code for the rest (`Stub`).
pub struct CodeCache { base: *mut u8, size: usize, used: usize, stubs_used: usize, shared: Shared, asm: Asm, stubs: Vec<Stub> }
// SAFETY: Moving the cache transfers ownership of its process-local mapping. Access to the
// mapping remains synchronized through the cache.
unsafe impl Send for CodeCache {}
// SAFETY: Shared access cannot mutate the mapping, and generated code is published only while
// the cache is exclusively borrowed.
unsafe impl Sync for CodeCache {}

impl CodeCache {
    pub fn new(size: usize) -> Option<CodeCache> { Some(CodeCache { base: std::ptr::null_mut(), size, used: 0, stubs_used: 0, shared: Shared::default(), asm: Asm::default(), stubs: Vec::new() }) }
    pub fn remaining(&self) -> usize { self.size / 2 - self.used.max(self.stubs_used) }
    pub fn used(&self) -> usize { self.used + self.stubs_used }
    pub fn reset(&mut self) { self.used = self.shared.len; self.stubs_used = 0; }
    /// Offset of the next stub.
    fn stubs_at(&self) -> usize { self.size / 2 + self.stubs_used }
    /// Map the cache and write the shared code, unless that is done.
    fn map(&mut self) -> bool {
        if !self.base.is_null() { return self.shared.len != 0; }
        // SAFETY: A null address lets the operating system select the mapping. The length and
        // integer flags borrow no memory, and failure is checked before the pointer is stored.
        let p = unsafe { mmap(std::ptr::null_mut(), self.size, PROT_READ_WRITE_EXEC, MAP_PRIVATE_ANON_NORESERVE, -1, 0) };
        if p as isize == -1 || p.is_null() { return false; }
        self.base = p as *mut u8;
        // Megabytes of code run in turn, more than the instruction TLB covers in 4 KiB pages.
        // SAFETY: The range is the mapping just made, and the advice changes none of its contents.
        // The result does not matter: without huge pages the code only runs a little slower.
        unsafe { madvise(p, self.size, MADV_HUGEPAGE); }
        self.shared = emit_shared(&mut self.asm);
        if self.publish(u32::MAX).is_some() { self.shared.len = self.used; }
        self.shared.len != 0
    }
    /// Copy the assembled code behind what the cache holds, from offset `split` on as stubs.
    fn publish(&mut self, split: u32) -> Option<()> {
        let (at, stubs_at) = (self.used, self.stubs_at());
        let gap = (stubs_at - at) as u32;
        let code = self.asm.finish_split(split, gap.wrapping_sub(split))?;
        let (block, stubs) = code.split_at(code.len().min(split as usize));
        if at + block.len() > self.size / 2 || stubs_at + stubs.len() > self.size { return None; }
        // SAFETY: The bounds check keeps both destinations inside the owned mapping, which `map`
        // made writable. The sources are the assembler's own buffer, and the exclusive cache borrow
        // excludes concurrent writes. x86-64 keeps instruction fetches coherent with stores.
        unsafe {
            std::ptr::copy_nonoverlapping(block.as_ptr(), self.base.add(at), block.len());
            std::ptr::copy_nonoverlapping(stubs.as_ptr(), self.base.add(stubs_at), stubs.len());
        }
        self.used += block.len(); self.stubs_used += stubs.len();
        Some(())
    }
    /// Send blocks whose instructions do not all fit to the counted translation at `counted`
    /// instead of the dispatcher. `code` is where `compile` put the block.
    fn use_counted(&mut self, code: u32, counted: u32) {
        // The four bytes in front of the code hold the offset of the displacement to patch.
        assert!(code as usize >= self.shared.len + 4 && code as usize <= self.used, "the offset of a compiled block");
        // SAFETY: The assertion keeps the read inside the initialized part of the owned mapping.
        let site = unsafe { (self.base.add(code as usize - 4) as *const u32).read_unaligned() };
        self.write_u32(site, counted.wrapping_sub(site + 4));
    }
    fn write_u32(&mut self, at: u32, v: u32) {
        let at = at as usize;
        assert!(!self.base.is_null() && at + 4 <= self.size);
        // SAFETY: The assertion keeps the write inside the owned mapping, which `map` made
        // writable. The exclusive cache borrow means no generated code is running.
        unsafe { (self.base.add(at) as *mut u32).write_unaligned(v); }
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
pub struct Helpers { exec: *const () }
/// What one call of `run` tells the generated code.
#[repr(C)]
struct Context { exec: *const (), bus: *mut c_void, tlb: *const TlbEntry, page_ver: *mut u32, entries: *const Entry, code: *const u8 }
macro_rules! context { ($f:ident) => { std::mem::offset_of!(Context, $f) as i32 }; }

/// Run one instruction through the interpreter. Returns 0 when the block goes on with the next
/// instruction, `GO_ON_HELD` when it does but the dispatcher must look before another block
/// starts, else the exit code to leave with; `cpu.pc` is the interpreter's either way.
extern "C" fn h_exec<B: Bus>(cpu: *mut Cpu, bus: *mut c_void, insn: *const Insn, pc: u32) -> u32 {
    // SAFETY: The CPU and bus pointers are the exclusive pointers supplied to `run`, and the
    // instruction points into the stable block arena for the duration of that call. It is
    // copied before Cpu is borrowed, because Cpu owns that arena.
    let i = unsafe { *insn };
    // SAFETY: as above, and `Helpers::new::<B>` ties this function to the bus type `run` was
    // called with; the helper returns before generated code resumes.
    let (cpu, bus) = unsafe { (&mut *cpu, &mut *(bus as *mut B)) };
    cpu.pc = pc;
    // A device register during a batch of rounds: stop in front of the instruction. It was
    // counted, which `retire` takes back when it sees `Bus::deferred`.
    if defer_instruction(cpu, bus, &i) { return EXIT_TRAP; }
    bus.note_pc(pc);
    let address = word_access(cpu, &i);
    match exec_insn(cpu, bus, &i) {
        Err(t) => { cpu.jit_trap = Some(t); EXIT_TRAP }
        Ok(()) if cpu.pc != pc.wrapping_add(i.len as u32) || bus.block_break() => EXIT_LEFT,
        Ok(()) if silent(&i) || address.is_some_and(|a| is_memory(bus, a)) => 0,
        Ok(()) => GO_ON_HELD,
    }
}
/// The software TLB maps the word at `addr`, so accessing it reached no device.
fn is_memory<B: Bus>(bus: &mut B, addr: u32) -> bool {
    let Some(fm) = bus.fast_mem() else { return false };
    // SAFETY: `FastMem::tlb` names TLB_ENTRIES live entries, and `tlb_index` stays below that.
    let e = unsafe { *fm.tlb.add(tlb_index(addr)) };
    e.lo <= addr && addr as u64 + 4 <= e.hi as u64
}

impl Helpers {
    pub const fn new<B: Bus>() -> Helpers { Helpers { exec: h_exec::<B> as *const () } }
    /// The immutable table for this concrete Bus type.
    pub fn shared<B: Bus>() -> &'static Helpers { &const { Helpers::new::<B>() } }
}

// ------------------------------------------------------------------ the compiler
const EXIT_END: u32 = 0; const EXIT_LEFT: u32 = 1; const EXIT_TRAP: u32 = 2; const EXIT_CUT: u32 = 3; const EXIT_TRAP_PRE: u32 = 4;
pub const CODE_END: u32 = EXIT_END; pub const CODE_LEFT: u32 = EXIT_LEFT; pub const CODE_TRAP: u32 = EXIT_TRAP;
pub const CODE_CUT: u32 = EXIT_CUT; pub const CODE_TRAP_PRE: u32 = EXIT_TRAP_PRE;

/// `h_exec`'s answer for "go on, but hold in front of the next block".
const GO_ON_HELD: u32 = 5;
/// Taken off the instructions left and the budget to hold there; more than any budget.
const HOLD: u32 = 0x1_0000;

/// Dispatches of a decoded block the interpreter runs before it is worth translating.
pub const COMPILE_AFTER: u8 = 16;
/// Times a budget must end inside a compiled block before it gets its counted translation.
pub const COUNTED_AFTER: u8 = 4;
/// Most code one block can need, with slack; the cache is flushed when less than this is free.
pub const MAX_BLOCK_CODE: usize = 24 * 1024;

const CPU: Reg = RBX; const WB4: Reg = RBP; const AHEAD: Reg = R12; const LEFT: Reg = R13; const TLB: Reg = R14; const PVER: Reg = R15;
const INDEX_REGS: [Reg; 3] = [R8, R9, R10];

macro_rules! field { ($f:ident) => { Mem::at(CPU, std::mem::offset_of!(Cpu, $f) as i32) }; }
const PC: Mem = field!(pc); const WINDOWBASE: Mem = field!(windowbase); const WINDOWSTART: Mem = field!(windowstart); const PS: Mem = field!(ps);
const SAR: Mem = field!(sar); const BR: Mem = field!(br); const LBEG: Mem = field!(lbeg); const LEND: Mem = field!(lend); const LCOUNT: Mem = field!(lcount); const SCOMPARE1: Mem = field!(scompare1);
const CCOUNT: Mem = field!(ccount); const CPI: Mem = field!(approximate_cpi); const INTERRUPT: Mem = field!(interrupt); const INTENABLE: Mem = field!(intenable);
const OFF_AR: i32 = std::mem::offset_of!(Cpu, ar) as i32;

/// Bytes of the frame below the six saved registers; keeps calls 16-byte aligned.
const FRAME: i8 = 24;
const CONTEXT: Mem = Mem::at(RSP, 0); const BUDGET: Mem = Mem::at(RSP, 8);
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

/// Out-of-line code, emitted after the block and kept away from it, so that the usual path stays
/// short and straight.
#[derive(Clone, Copy)]
enum Stub {
    /// the block was written over since it was compiled
    Stale { at: Label, count: u32 },
    /// too few instructions left for the block, or `HOLD`
    Short { at: Label, count: u32 },
    /// counted code only: no instruction left, or `HOLD`, in front of instruction `index`
    Cut { at: Label, pc: u32, index: u32 },
    /// go on at `pc`; the branch whose displacement is at `site` is patched to its block
    Link { at: Label, pc: u32, site: u32 },
    /// `next` is LEND: take the loop back-edge, or return to `back` when execution goes on there;
    /// `rest` instructions of the block follow
    LoopEnd { at: Label, back: Label, next: u32, begin: u32, rest: u32 },
    /// a frame ahead that instruction `index` or a later one touches is live
    Overflow { at: Label, back: Label, pc: u32, index: u32, rest: u32 },
    /// a store into a mapping that also holds code: move the page version, then store
    Bump { at: Label, back: Label, slow: Label, size: u32 },
    /// an interrupt is pending: hold in front of the next block
    Hold { at: Label, back: Label },
    /// the interpreter runs the instruction, then the block goes on at `back`
    Exec { at: Label, back: Label, insn: *const Insn, pc: u32, rest: u32 },
    /// leave as `h_exec` said, after an instruction that `rest` others follow
    Leave { at: Label, rest: u32 },
}

/// The shared code a block jumps to; the numbers in `Shared` are its offsets in the cache.
struct Exits { chain: Label, link: Label, stale: Label, cut: Label, exec: Label, bump: Label, code_in_eax: Label }
#[derive(Clone, Copy, Default)]
struct Shared { len: usize, chain: u32, link: u32, stale: u32, cut: u32, exec: u32, bump: u32, code_in_eax: u32 }

/// The hardware loops a core has run. Code compares LEND with the address behind an instruction
/// only where a loop is known to end; `BlockCache` flushes when one turns up anywhere else.
pub struct Loops {
    /// LEND -> LBEG of the last loop seen there
    begins: HashMap<u32, u32>,
    /// a hashed set of the addresses compiled without the comparison; a collision costs a flush
    unchecked: Vec<u64>,
    /// LEND values already in `begins`, for a quick answer
    recent: [u32; 64],
}
impl Loops {
    const BITS: usize = 1 << 22;
    /// Loops to remember; far more than a firmware has. Garbage in LEND must not grow this for ever.
    const MOST: usize = 1 << 16;
    pub fn new() -> Loops { Loops { begins: HashMap::new(), unchecked: Vec::new(), recent: [0; 64] } }
    pub fn clear(&mut self) { self.unchecked.fill(0); }
    #[inline(always)]
    pub fn known(&self, end: u32) -> bool { self.recent[(end >> 1) as usize & 63] == end }
    /// Take note of a loop; true when code exists that would miss its end.
    pub fn note(&mut self, begin: u32, end: u32) -> bool {
        if self.begins.len() >= Self::MOST {   // start over, and the caller with new code
            *self = Loops { unchecked: std::mem::take(&mut self.unchecked), ..Loops::new() };
            self.recent[(end >> 1) as usize & 63] = end;
            self.begins.insert(end, begin);
            return true;
        }
        self.recent[(end >> 1) as usize & 63] = end;
        if self.begins.insert(end, begin).is_some() { return false; }
        let bit = Self::bit(end);
        self.unchecked.get(bit / 64).is_some_and(|w| w >> (bit % 64) & 1 != 0)
    }
    /// Whether `note` has heard of a loop ending at `end`.
    pub fn ends_known(&self, end: u32) -> bool { self.begins.contains_key(&end) }
    fn bit(pc: u32) -> usize { (pc ^ pc >> 22) as usize & (Self::BITS - 1) }
    /// The LBEG to expect when a loop may end at `pc`; else `pc` is on record as unchecked.
    fn ends_at(&mut self, pc: u32) -> Option<u32> {
        if let Some(&begin) = self.begins.get(&pc) { return Some(begin); }
        if self.unchecked.is_empty() { self.unchecked = vec![0; Self::BITS / 64]; }
        let bit = Self::bit(pc);
        self.unchecked[bit / 64] |= 1 << (bit % 64);
        None
    }
}
impl Default for Loops { fn default() -> Self { Self::new() } }

/// `BlockInsn::off` of a compiled block: the entry offset, and in the top byte which of the next
/// three frames the instructions from there on touch, up to one that rotates the window.
const FRAMES_SHIFT: u32 = 24;
const _: () = assert!(MAX_BLOCK_CODE < 1 << FRAMES_SHIFT);
/// Whether compiled code may be entered at an instruction with this `off`: no window overflow is
/// due in the part that would run. The interpreter runs the block up to the overflow otherwise.
#[inline(always)]
pub fn may_enter(cpu: &Cpu, off: u32) -> bool {
    frames_ahead(cpu) & off >> FRAMES_SHIFT == 0 || cpu.ps & (ps::WOE | ps::EXCM) != ps::WOE
}
#[inline(always)]
fn frames_ahead(cpu: &Cpu) -> u32 { let ws = cpu.windowstart & 0xffff; (ws | ws << NUM_WINDOWS) >> ((cpu.windowbase + 1) & 31) }

/// Where generated code finds one TLB entry: at a constant offset from `TLB`, or at one in a register.
#[derive(Clone, Copy)]
struct TlbSlot { base: Reg, disp: usize }
impl TlbSlot { fn at(self, field: usize) -> Mem { let d = (self.disp + field) as i32; if self.base == TLB { Mem::at(TLB, d) } else { Mem::indexed(TLB, self.base, 0, d) } } }

struct Gen<'a> {
    a: &'a mut Asm,
    /// address of the block's first instruction, and the offset of its code in the cache
    pc0: u32,
    off: u32,
    /// the offset `Entry::code` has for this block
    name: u32,
    /// instructions behind the current one that are already taken off those left
    rest: u32,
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
    /// Go on at `pc`, a constant outside the block, if `when` holds, else always.
    fn leave_to(&mut self, when: Option<Cond>, pc: u32) {
        debug_assert!(self.rest == 0);
        let at = self.a.label();
        match when { Some(c) => self.a.jcc(c, at), None => self.a.jmp(at) }
        let site = self.a.here() - 4;
        self.stubs.push(Stub::Link { at, pc, site });
    }
    /// Go on at the guest address in EAX.
    fn leave_to_eax(&mut self) { let l = self.exits.chain; self.a.jmp(l); }
    /// `rest` instructions behind the current one will not run in this block.
    fn give_back(&mut self, rest: u32) { if rest != 0 { self.a.alu_i(Alu::Add, LEFT, rest); } }

    /// Call the interpreter for one instruction; anything but "go on" leaves the block.
    fn call_exec(&mut self, insn: *const Insn, pc: u32) {
        let (leave, rest) = (self.a.label(), self.rest);
        self.a.mov_iq(RDX, insn as u64); self.a.mov_i(RCX, pc);
        let exec = self.exits.exec; self.a.call(exec);
        self.a.jcc(Cond::Ne, leave);
        self.stubs.push(Stub::Leave { at: leave, rest });
    }

    /// Find the software-TLB entry covering `size` bytes at the address in ESI (`known` if it is
    /// a constant). EDX = the offset within it. Uncovered accesses are the interpreter's.
    fn tlb_probe(&mut self, known: Option<u32>, size: u32) -> TlbSlot {
        let slow = self.slow();
        if size < 4 { self.a.mov(RCX, RSI); self.a.shift_i(Shift::Shr, RCX, INSTRAM_SHIFT); self.a.alu_i(Alu::Cmp, RCX, INSTRAM_TAG); self.a.jcc(Cond::E, slow); }
        let slot = match known {
            Some(v) => TlbSlot { base: TLB, disp: tlb_index(v) << TLB_ENTRY_SHIFT },
            None => {
                // `tlb_index`: the shifts by 16 and 24 leave the second operand in AH
                const _: () = assert!(TLB_INDEX_SHIFT == 16 && TLB_XOR_SHIFT == 24);
                self.a.mov(RAX, RSI); self.a.shift_i(Shift::Shr, RAX, TLB_INDEX_SHIFT as u8);
                self.a.ext_ah_to_ecx();
                self.a.alu(Alu::Xor, RAX, RCX);
                self.a.alu_i(Alu::And, RAX, TLB_ENTRIES as u32 - 1);
                self.a.shift_i(Shift::Shl, RAX, TLB_ENTRY_SHIFT as u8);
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
        let writable = slot.at(std::mem::offset_of!(TlbEntry, writable));
        // S32C1I stores only over the value in SCOMPARE1, and always returns the old one.
        if i.op == Op::S32c1i {
            let kept = self.a.label();
            let t = self.ar(i.t);   // both paths below use the index this may compute
            self.a.cmp_m16_zero(writable); self.a.jcc(Cond::E, slow);
            self.a.load_q(RDI, slot.at(std::mem::offset_of!(TlbEntry, base)));
            self.a.load(RSI, Mem::indexed(RDI, RDX, 0, 0));
            self.a.alu_rm(Alu::Cmp, RSI, SCOMPARE1); self.a.jcc(Cond::Ne, kept);
            self.a.mov_i(RDI, size); let bump = self.exits.bump; self.a.call(bump); self.a.jcc(Cond::Ne, slow);
            self.a.load_q(RDI, slot.at(std::mem::offset_of!(TlbEntry, base)));
            self.a.load(RCX, t); self.a.store(Mem::indexed(RDI, RDX, 0, 0), RCX);
            self.a.bind(kept); self.a.store(t, RSI);
            return;
        }
        // One comparison for `writable` = 1 and `code` = 0: nothing was decoded from this mapping,
        // so no page version needs to move.
        const _: () = assert!(std::mem::offset_of!(TlbEntry, code) == std::mem::offset_of!(TlbEntry, writable) + 2);
        let (bump, back) = (self.a.label(), self.a.label());
        self.a.alu_mi(Alu::Cmp, writable, 1); self.a.jcc(Cond::Ne, bump);
        self.a.bind(back);
        self.stubs.push(Stub::Bump { at: bump, back, slow, size });
        self.a.load_q(RDI, slot.at(std::mem::offset_of!(TlbEntry, base)));
        self.load_ar(RCX, i.t);
        let host = Mem::indexed(RDI, RDX, 0, 0);
        match i.op { Op::S8i => self.a.store_8(host, RCX), Op::S16i => self.a.store_16(host, RCX), _ => self.a.store(host, RCX) }
    }

    /// PS or INTENABLE changed: if an enabled interrupt is pending, the dispatcher decides
    /// whether the core takes it now.
    fn recheck_interrupts(&mut self) {
        let (at, back) = (self.a.label(), self.a.label());
        self.a.load(RCX, INTENABLE); self.a.alu_i(Alu::Or, RCX, INTTYPE_NMI); self.a.alu_rm(Alu::And, RCX, INTERRUPT); self.a.jcc(Cond::Ne, at);
        self.a.bind(back);
        self.stubs.push(Stub::Hold { at, back });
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
                // CCOUNT is brought up to date when the run ends: add what it retired so far, which
                // is not yet this instruction or the rest of the block
                let ahead = self.rest + 1;
                self.a.load(RAX, BUDGET); self.a.alu(Alu::Sub, RAX, LEFT); self.a.alu_i(Alu::Sub, RAX, ahead);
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
            J => { self.leave_to(None, immu); return Some(Flow::Gone); }
            Jx => { self.load_ar(RAX, s); self.leave_to_eax(); return Some(Flow::Gone); }
            Ret | RetN => { self.load_ar(RAX, 0); self.leave_to_eax(); return Some(Flow::Gone); }
            Call0 | Callx0 => {
                if i.op == Callx0 { self.load_ar(RAX, s); }
                let link = self.ar(0); self.a.store_i(link, next);
                if i.op == Callx0 { self.leave_to_eax(); } else { self.leave_to(None, immu); }
                return Some(Flow::Gone);
            }
            Call4 | Call8 | Call12 | Callx4 | Callx8 | Callx12 => {
                let n = match i.op { Call4 | Callx4 => 1u32, Call8 | Callx8 => 2, _ => 3 };
                self.require_woe();
                let computed = matches!(i.op, Callx4 | Callx8 | Callx12);
                if computed { self.load_ar(RAX, s); }
                self.set_callinc(n);
                let link = self.ar(4 * n as u8); self.a.store_i(link, n << 30 | next & 0x3fff_ffff);
                if computed { self.leave_to_eax(); } else { self.leave_to(None, immu); }
                return Some(Flow::Gone);
            }
            Entry if s <= 3 => {
                self.require_woe();
                self.load_ar(RAX, s); self.a.alu_i(Alu::Sub, RAX, immu);
                self.a.load(RCX, PS); self.a.shift_i(Shift::Shr, RCX, ps::CALLINC_SHIFT as u8); self.a.alu_i(Alu::And, RCX, 3);
                self.a.alu_rm(Alu::Add, RCX, WINDOWBASE); self.a.alu_i(Alu::And, RCX, NUM_WINDOWS - 1);
                self.a.store(WINDOWBASE, RCX);
                self.a.load(RDX, WINDOWSTART); self.a.bts(RDX, RCX); self.a.store(WINDOWSTART, RDX);
                rotate(self.a, RDX, RCX);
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
                self.a.shift_i(Shift::Shl, RCX, ps::CALLINC_SHIFT as u8);
                self.a.load(RSI, PS); self.a.alu_i(Alu::And, RSI, !ps::CALLINC_MASK); self.a.alu(Alu::Or, RSI, RCX); self.a.store(PS, RSI);
                self.a.mov(RCX, RDX); rotate(self.a, RDI, RCX);
                self.a.alu_i(Alu::And, RAX, 0x3fff_ffff);
                if pc & 0xc000_0000 != 0 { self.a.alu_i(Alu::Or, RAX, pc & 0xc000_0000); }
                self.leave_to_eax(); return Some(Flow::Gone);
            }
            Loop | Loopnez | Loopgtz => {
                self.load_ar(RAX, s);
                self.a.lea(RCX, Mem::at(RAX, -1)); self.a.store(LCOUNT, RCX);
                self.a.store_i(LBEG, next); self.a.store_i(LEND, immu);
                if i.op != Loop {
                    self.a.test(RAX, RAX); self.leave_to(Some(if i.op == Loopnez { Cond::E } else { Cond::Le }), immu);
                }
            }
            Beqz | BeqzN | Bnez | BnezN | Bltz | Bgez | Beqi | Bnei | Blti | Bgei | Bltui | Bgeui => {
                let (c, v) = match i.op {
                    Beqz | BeqzN => (Cond::E, 0), Bnez | BnezN => (Cond::Ne, 0), Bltz => (Cond::L, 0), Bgez => (Cond::Ge, 0),
                    Beqi => (Cond::E, imm2), Bnei => (Cond::Ne, imm2), Blti => (Cond::L, imm2), Bgei => (Cond::Ge, imm2),
                    Bltui => (Cond::B, imm2), _ => (Cond::Ae, imm2),
                };
                let m = self.ar(s); self.a.alu_mi(Alu::Cmp, m, v); self.leave_to(Some(c), immu);
            }
            Beq | Bne | Blt | Bge | Bltu | Bgeu => {
                let c = match i.op { Beq => Cond::E, Bne => Cond::Ne, Blt => Cond::L, Bge => Cond::Ge, Bltu => Cond::B, _ => Cond::Ae };
                self.load_ar(RAX, s); let m = self.ar(t); self.a.alu_rm(Alu::Cmp, RAX, m); self.leave_to(Some(c), immu);
            }
            Bnone | Bany | Ball | Bnall => {
                self.load_ar(RAX, s);
                if matches!(i.op, Ball | Bnall) { self.a.unary(Unary::Not, RAX); }
                let m = self.ar(t); self.a.alu_rm(Alu::And, RAX, m);
                self.leave_to(Some(if matches!(i.op, Bnone | Ball) { Cond::E } else { Cond::Ne }), immu);
            }
            Bbc | Bbs => {
                self.load_ar(RAX, s); self.load_ar(RCX, t); self.a.bt(RAX, RCX);
                self.leave_to(Some(if i.op == Bbc { Cond::Ae } else { Cond::B }), immu);
            }
            Bbci | Bbsi => { let m = self.ar(s); self.a.test_mi(m, 1 << imm2); self.leave_to(Some(if i.op == Bbci { Cond::E } else { Cond::Ne }), immu); }
            Bf | Bt => { self.a.test_mi(BR, 1 << s); self.leave_to(Some(if i.op == Bf { Cond::E } else { Cond::Ne }), immu); }
            _ => return None,
        }
        Some(Flow::Next)
    }

    /// Emit one stub. The stubs start at offset `split` of the buffer and at `stubs_at` of the cache.
    fn emit_stub(&mut self, stub: Stub, split: u32, stubs_at: u32) {
        match stub {
            Stub::Stale { at, count } => { self.a.bind(at); self.give_back(count); self.a.mov_i(RAX, self.pc0); self.a.mov_i(RCX, self.name); let l = self.exits.stale; self.a.jmp(l); }
            Stub::Short { at, count } => {
                let cut = self.a.label();
                self.a.bind(at); self.give_back(count);
                self.a.jcc(Cond::Le, cut);
                self.a.jmp(cut);   // `CodeCache::use_counted` patches this one
                // A real assertion: a wrong site would make `use_counted` patch the wrong bytes.
                assert!(self.a.here() == split + SHORT_SITE + 4, "the layout of the first stub");
                self.a.bind(cut); self.cut_at(self.pc0, 0);
            }
            Stub::Cut { at, pc, index } => { self.a.bind(at); self.give_back(1); self.cut_at(pc, index); }
            Stub::Link { at, pc, site } => {
                self.a.bind(at); self.a.mov_i(RAX, pc);
                self.a.mov_i(RCX, if site < split { self.off + site } else { stubs_at + (site - split) });
                let l = self.exits.link; self.a.jmp(l);
            }
            Stub::LoopEnd { at, back, next, begin, rest } => {
                self.a.bind(at); self.a.alu_mi(Alu::Cmp, LCOUNT, 0); self.a.jcc(Cond::E, back);
                self.a.alu_mi(Alu::Sub, LCOUNT, 1); self.a.load(RAX, LBEG);
                self.a.alu_i(Alu::Cmp, RAX, next); self.a.jcc(Cond::E, back);
                self.give_back(rest);
                self.a.alu_i(Alu::Cmp, RAX, begin); let l = self.exits.chain; self.a.jcc(Cond::Ne, l);
                self.rest = 0; self.leave_to(None, begin);
            }
            Stub::Overflow { at, back, pc, index, rest } => {
                self.a.bind(at);
                self.a.load(RAX, PS); self.a.alu_i(Alu::And, RAX, ps::WOE | ps::EXCM); self.a.alu_i(Alu::Cmp, RAX, ps::WOE); self.a.jcc(Cond::Ne, back);
                self.give_back(rest); self.cut_at(pc, index);
            }
            Stub::Bump { at, back, slow, size } => {
                self.a.bind(at); self.a.mov_i(RDI, size); let l = self.exits.bump; self.a.call(l);
                self.a.jcc(Cond::E, back); self.a.jmp(slow);
            }
            Stub::Hold { at, back } => { self.a.bind(at); hold(self.a, BUDGET); self.a.jmp(back); }
            Stub::Exec { at, back, insn, pc, rest } => { self.a.bind(at); self.rest = rest; self.call_exec(insn, pc); self.a.jmp(back); }
            Stub::Leave { at, rest } => { self.a.bind(at); self.give_back(rest); let l = self.exits.code_in_eax; self.a.jmp(l); }
        }
    }
    /// Leave in front of instruction `index` of this block, which is at `pc`.
    fn cut_at(&mut self, pc: u32, index: u32) {
        self.a.store_i(PC, pc); self.a.store_i(CUT_PC, self.pc0); self.a.store_i(CUT_INDEX, index);
        let l = self.exits.cut; self.a.jmp(l);
    }
}

/// `Stub::Short` is a block's first stub, and this is where the displacement of its last branch is:
/// behind an `add` of at most 32 to r13d, a `jcc` and the opcode of a `jmp`.
const SHORT_SITE: u32 = 4 + 6 + 1;

/// Set `WB4` and `AHEAD` for WINDOWSTART in `ws` and WINDOWBASE in ECX; changes both.
fn rotate(a: &mut Asm, ws: Reg, wb: Reg) {
    debug_assert!(wb == RCX);
    a.lea(WB4, Mem::indexed(wb, wb, 1, 0)); a.alu(Alu::Add, WB4, wb);
    a.mov(AHEAD, ws); a.shift_i(Shift::Shl, AHEAD, NUM_WINDOWS as u8); a.alu(Alu::Or, AHEAD, ws);
    a.alu_i(Alu::Add, wb, 1); a.shift_cl(Shift::Shr, AHEAD);
}
/// See `HOLD`.
fn hold(a: &mut Asm, budget: Mem) { a.alu_i(Alu::Sub, LEFT, HOLD); a.alu_mi(Alu::Sub, budget, HOLD); }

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

/// The code all blocks share, from the start of the cache: the entry, the lookups and the exits.
fn emit_shared(a: &mut Asm) -> Shared {
    a.clear();
    // enter(cpu, budget, context, instructions left, address)
    for r in SAVED { a.push(r); }
    a.add_rsp(-FRAME);
    a.store_q(CONTEXT, RDX); a.store(BUDGET, RSI); a.mov_q(CPU, RDI); a.mov(LEFT, RCX);
    a.load_q(TLB, Mem::at(RDX, context!(tlb))); a.load_q(PVER, Mem::at(RDX, context!(page_ver)));
    a.load(RCX, WINDOWBASE); a.load(RDX, WINDOWSTART); rotate(a, RDX, RCX);
    a.jmp_r(R8);

    // Look up the block at the guest address in EAX. RDX = its entry in the table; does not
    // return here when there is none, or the dispatcher has something to do in front of it.
    let (end, exit) = (a.label(), a.label());
    macro_rules! entry { ($f:ident) => { Mem::at(RDX, std::mem::offset_of!(Entry, $f) as i32) }; }
    let lookup = |a: &mut Asm| {
        a.mov(RDX, RAX); a.shift_i(Shift::Shr, RDX, 1); a.mov(RSI, RAX); a.shift_i(Shift::Shr, RSI, 16); a.alu(Alu::Xor, RDX, RSI);
        a.alu_i(Alu::And, RDX, ENTRIES as u32 - 1); a.shift_i(Shift::Shl, RDX, std::mem::size_of::<Entry>().trailing_zeros() as u8);
        a.load_q(RDI, CONTEXT); a.load_q(RSI, Mem::at(RDI, context!(entries))); a.alu_q(Alu::Add, RDX, RSI);
        a.alu_rm(Alu::Cmp, RAX, entry!(pc)); a.jcc(Cond::Ne, end);
        a.cmp_m8_zero(entry!(chain)); a.jcc(Cond::E, end);
        a.load_q(RDI, Mem::at(RDI, context!(code)));
    };
    // go on at the guest address in EAX
    let chain = a.here();
    lookup(a);
    a.load(RAX, entry!(code)); a.alu_q(Alu::Add, RAX, RDI); a.jmp_r(RAX);
    // the same, and patch the branch whose displacement is at offset ECX to go there itself
    let link = a.here();
    lookup(a);
    a.load(RAX, entry!(code));
    a.mov(RSI, RAX); a.alu(Alu::Sub, RSI, RCX); a.alu_i(Alu::Sub, RSI, 4); a.store(Mem::indexed(RDI, RCX, 0, 0), RSI);
    a.alu_q(Alu::Add, RAX, RDI); a.jmp_r(RAX);
    // the same from a block written over since, whose code is at offset ECX: unless the table
    // still names that one
    let stale = a.here();
    lookup(a);
    a.alu_rm(Alu::Cmp, RCX, entry!(code)); a.jcc(Cond::E, end);
    a.load(RAX, entry!(code)); a.alu_q(Alu::Add, RAX, RDI); a.jmp_r(RAX);
    a.bind(end); a.store(PC, RAX); a.alu(Alu::Xor, RAX, RAX); a.jmp(exit);

    // call: the interpreter runs the instruction at RDX, whose guest address is ECX. ZF = go on.
    let exec = a.here();
    // The return address and 8 bytes for alignment lie between RSP and the frame.
    const PUSHED: i32 = 16;
    let go_on = a.label();
    a.add_rsp(-8);
    a.mov_q(RDI, CPU); a.load_q(RAX, CONTEXT.above(PUSHED)); a.load_q(RSI, Mem::at(RAX, context!(bus)));
    a.call_m(Mem::at(RAX, context!(exec)));
    a.alu_i(Alu::Cmp, RAX, GO_ON_HELD); a.jcc(Cond::Ne, go_on);
    hold(a, BUDGET.above(PUSHED));
    a.alu(Alu::Xor, RAX, RAX);
    a.bind(go_on); a.add_rsp(8); a.test(RAX, RAX); a.ret();

    // call: count a store of EDI bytes at offset EDX of the TLB entry at TLB + RAX in its page
    // version. ZF = done. Not done when the mapping is read-only, nor when more than one page's
    // version moves: across a page end, or in the first bytes, which an instruction that starts
    // in the page before may include. The interpreter stores then.
    let bump = a.here();
    let refuse = a.label();
    macro_rules! tlb { ($f:ident) => { Mem::indexed(TLB, RAX, 0, std::mem::offset_of!(TlbEntry, $f) as i32) }; }
    a.cmp_m16_zero(tlb!(writable)); a.jcc(Cond::E, refuse);
    a.lea(RCX, Mem::at(RDX, -(PREV_PAGE_BYTES as i32))); a.alu_i(Alu::And, RCX, (1 << VPAGE_SHIFT) - 1); a.alu(Alu::Add, RCX, RDI);
    a.alu_i(Alu::Cmp, RCX, (1 << VPAGE_SHIFT) - PREV_PAGE_BYTES); a.jcc(Cond::A, refuse);
    a.mov(RCX, RDX); a.shift_i(Shift::Shr, RCX, VPAGE_SHIFT as u8); a.alu_rm(Alu::Add, RCX, tlb!(vbase));
    a.alu_mi(Alu::Add, Mem::indexed(PVER, RCX, 2, 0), 1);
    a.alu(Alu::Xor, RCX, RCX); a.ret();
    a.bind(refuse); a.mov_i(RCX, 1); a.test(RCX, RCX); a.ret();

    // in front of the instruction `Cpu::jit_cut` names
    let cut = a.here();
    a.mov_i(RAX, EXIT_CUT);
    let code_in_eax = a.here();
    a.shift_i(Shift::Shl, RAX, 16);
    a.bind(exit);
    a.load(RCX, BUDGET); a.alu(Alu::Sub, RCX, LEFT); a.alu(Alu::Or, RAX, RCX);
    a.add_rsp(FRAME);
    for r in SAVED.iter().rev() { a.pop(*r); }
    a.ret();
    Shared { len: 0, chain, link, stale, cut, exec, bump, code_in_eax }
}

/// Where a block's bytes came from: the write-version pages, and their versions at that time.
pub struct Source { pub pages: [u32; 2], pub versions: [u32; 2] }

/// Compile one block. Fills `insns[i].off` with each instruction's entry argument for `run`, and
/// returns the code's offset in the cache, where other blocks enter it.
pub fn compile(cc: &mut CodeCache, insns: &mut [BlockInsn], pc0: u32, fast: bool, source: &Source, loops: &mut Loops) -> Option<u32> { translate_block(cc, insns, pc0, fast, source, loops, None) }
/// Add the counted translation to the block `compile` put at `code`, from the same arguments.
pub fn compile_counted(cc: &mut CodeCache, insns: &mut [BlockInsn], pc0: u32, fast: bool, source: &Source, loops: &mut Loops, code: u32) -> Option<()> {
    let counted = translate_block(cc, insns, pc0, fast, source, loops, Some(code))?;
    cc.use_counted(code, counted);
    Some(())
}

/// Both of the above; `counted` names the block's whole translation when this is the counted one.
fn translate_block(cc: &mut CodeCache, insns: &mut [BlockInsn], pc0: u32, fast: bool, source: &Source, loops: &mut Loops, counted: Option<u32>) -> Option<u32> {
    if cc.remaining() < MAX_BLOCK_CODE || !cc.map() { return None; }
    let whole = counted.is_none();
    // Whole code comes behind four bytes for `use_counted`.
    if whole { cc.used += 4; }
    let (off, stubs_at) = (cc.used as u32, cc.stubs_at() as u32);
    let (asm, stubs, shared) = (&mut cc.asm, &mut cc.stubs, cc.shared);
    asm.clear(); stubs.clear();
    let mut shared_at = |at: u32| { let l = asm.label(); asm.bind_before(l, off - at); l };
    let exits = Exits { chain: shared_at(shared.chain), link: shared_at(shared.link), stale: shared_at(shared.stale), cut: shared_at(shared.cut),
        exec: shared_at(shared.exec), bump: shared_at(shared.bump), code_in_eax: shared_at(shared.code_in_eax) };
    let count = insns.len() as u32;
    // A block written over is stale under the offset the table knows it by.
    let mut g = Gen { a: asm, pc0, off, name: counted.unwrap_or(off), rest: 0, stubs, exits, indexed: [0; 3], indexed_len: 0, slow: None };

    // Each instruction's frames, together with those of the ones it leads to.
    let mut frames = 0u32;
    for b in insns.iter_mut().rev() {
        if b.insn.op == Op::Entry { frames = 0; }
        frames |= (1 << (b.max_ar / 4)) - 1;
        if whole { b.off = frames << FRAMES_SHIFT; }
    }

    // The head, where other blocks enter; the dispatcher has checked the same and enters behind it.
    // The count comes first: under `HOLD` there may be no page versions to look at.
    let (stale, short) = (g.a.label(), g.a.label());
    if whole { g.a.alu_i(Alu::Sub, LEFT, count); g.a.jcc(Cond::S, short); g.stubs.push(Stub::Short { at: short, count }); }
    for k in 0..if source.pages[0] == source.pages[1] { 1 } else { 2 } {
        g.a.alu_mi(Alu::Cmp, Mem::at(PVER, i32::try_from(source.pages[k] * 4).ok()?), source.versions[k]); g.a.jcc(Cond::Ne, stale);
    }
    g.stubs.push(Stub::Stale { at: stale, count: if whole { count } else { 0 } });

    let mut pc = pc0;
    let mut check_frames = true;
    for (index, block_insn) in insns.iter_mut().enumerate() {
        let i = block_insn.insn;
        let next = pc.wrapping_add(i.len as u32);
        g.indexed_len = 0;
        g.rest = if whole { count - 1 - index as u32 } else { 0 };

        // Window overflow: is one of the frames ahead that this instruction or a later one
        // touches live? Nothing but a rotation changes that within a block.
        let frames = block_insn.off >> FRAMES_SHIFT;
        if std::mem::take(&mut check_frames) && frames != 0 {
            let (at, back) = (g.a.label(), g.a.label());
            g.a.test_i8(AHEAD, frames as u8); g.a.jcc(Cond::Ne, at);
            g.a.bind(back);
            g.stubs.push(Stub::Overflow { at, back, pc, index: index as u32, rest: if whole { g.rest + 1 } else { 0 } });
        }
        if whole { block_insn.off |= g.a.here(); } else {
            let cut = g.a.label();
            g.a.alu_i(Alu::Sub, LEFT, 1); g.a.jcc(Cond::S, cut);
            g.stubs.push(Stub::Cut { at: cut, pc, index: index as u32 });
        }

        let insn: *const Insn = &raw const block_insn.insn;
        let done = g.a.label();
        g.slow = None;
        let (before, stubs_before) = (g.a.here(), g.stubs.len());
        match g.translate(&i, pc, next, fast) {
            Some(flow) => {
                if let Some(at) = g.slow { let rest = g.rest; g.stubs.push(Stub::Exec { at, back: done, insn, pc, rest }); }
                if flow != Flow::Gone {
                    // zero-overhead loop back-edge; the interpreter's own path already took it
                    if let Some(begin) = loops.ends_at(next) {
                        let at = g.a.label();
                        g.a.alu_mi(Alu::Cmp, LEND, next); g.a.jcc(Cond::E, at);
                        g.stubs.push(Stub::LoopEnd { at, back: done, next, begin, rest: g.rest });
                    }
                }
                check_frames = flow == Flow::Rotated;
            }
            None => {
                debug_assert!(g.a.here() == before && g.stubs.len() == stubs_before, "a refused translation emits nothing");
                g.call_exec(insn, pc);
                if ends_block(&i) { g.a.load(RCX, WINDOWBASE); g.a.load(RDX, WINDOWSTART); rotate(g.a, RDX, RCX); }
            }
        }
        g.a.bind(done);
        pc = next;
    }
    // fell off the end of the block
    g.leave_to(None, pc);
    let split = g.a.here();
    // Stubs may add stubs.
    let mut k = 0;
    while k < g.stubs.len() { let stub = g.stubs[k]; g.emit_stub(stub, split, stubs_at); k += 1; }
    cc.publish(split)?;
    if whole { cc.write_u32(off - 4, stubs_at + SHORT_SITE); }
    Some(off)
}

/// Run compiled code. Returns `done | code << 16`; see the CODE_* constants.
///
/// `within` is the number of instructions left in the block and the `BlockInsn::off` of the first
/// of them, when `budget` covers them all; `None` enters the block at its head, as others do.
///
/// # Safety
/// `code` must be an address returned by `CodeCache::entry_point` for live code produced
/// by `compile`, and `within` must describe that compilation. `may_enter` must hold for the
/// instruction entered. `None` requires `Some(fm)`.
/// The owning cache must remain alive and cannot reset or overwrite the code until return. `h`
/// must have been created by `Helpers::new::<B>()`. The backing `BlockInsn` slice passed to
/// `compile` must remain alive and unmoved until `code` can no longer run because fallback paths
/// embed pointers into it. Code compiled with `fast = true` requires `Some(fm)`; it must describe
/// `bus`, including valid unmoved backing buffers for its TLB entries, and remain valid for this call.
pub unsafe fn run<B: Bus>(code: *const u8, cpu: &mut Cpu, bus: &mut B, h: &Helpers, budget: u32, within: Option<(u32, u32)>, fm: Option<FastMem>) -> u32 {
    type Enter = extern "C" fn(*mut Cpu, u32, *const Context, u32, *const u8) -> u32;
    let (rest, entry) = within.map_or((0, 0), |(rest, off)| (rest, off & ((1 << FRAMES_SHIFT) - 1)));
    debug_assert!(rest <= budget && (within.is_some() || fm.is_some()));
    let (base, entries) = cpu.blocks.native_tables();
    // SAFETY: The cache holds a compiled block, so the shared entry code is at its start, and it
    // has this ABI.
    let enter: Enter = unsafe { std::mem::transmute(base) };
    let (tlb, page_ver) = match fm { Some(m) => (m.tlb, m.page_ver), None => (std::ptr::null(), std::ptr::null_mut()) };
    let context = Context { exec: h.exec, bus: bus as *mut B as *mut c_void, tlb, page_ver, entries, code: base };
    // Without write versions no other block can be known to be valid, and an observer wants to
    // hear of every one.
    let held = if fm.is_some() && !cpu.blocks.observed { 0 } else { HOLD };
    enter(cpu, budget.wrapping_sub(held), &context, (budget - rest).wrapping_sub(held), code.wrapping_add(entry as usize))
}
