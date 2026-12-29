//! A small x86-64 encoder: only the instructions the block compiler emits. Every encoding is
//! checked against GNU as: `tests::encodings_match_fixture` compares with the fixture that
//! `tests::external_encodings_match_gnu_as` regenerates.
//!
//! Operand order is destination first (Intel). Unless the name says otherwise an operation is
//! 32 bits wide, which also clears the upper half of its destination register.

pub type Reg = u8;
pub const RAX: Reg = 0; pub const RCX: Reg = 1; pub const RDX: Reg = 2; pub const RBX: Reg = 3;
pub const RSP: Reg = 4; pub const RBP: Reg = 5; pub const RSI: Reg = 6; pub const RDI: Reg = 7;
pub const R8: Reg = 8; pub const R9: Reg = 9; pub const R10: Reg = 10; pub const R11: Reg = 11;
pub const R12: Reg = 12; pub const R13: Reg = 13; pub const R14: Reg = 14; pub const R15: Reg = 15;

/// Condition codes (the low nibble of `jcc`, `setcc` and `cmovcc`).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Cond { B = 2, Ae = 3, E = 4, Ne = 5, Be = 6, A = 7, S = 8, Ns = 9, L = 12, Ge = 13, Le = 14, G = 15 }

/// The two-operand arithmetic group; the value is the `/digit` of its immediate form.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Alu { Add = 0, Or = 1, And = 4, Sub = 5, Xor = 6, Cmp = 7 }

/// The shift group; the value is its `/digit`.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Shift { Shl = 4, Shr = 5, Sar = 7 }

/// The one-operand group of opcode F7; the value is its `/digit`.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Unary { Not = 2, Neg = 3, Mul = 4, Imul = 5, Div = 6, Idiv = 7 }

/// A memory operand: `[base + (index << shift) + disp]`. The index cannot be RSP.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Mem { base: Reg, index: Option<(Reg, u8)>, disp: i32 }
impl Mem {
    pub const fn at(base: Reg, disp: i32) -> Mem { Mem { base, index: None, disp } }
    /// The operand `by` bytes behind this one.
    pub const fn above(self, by: i32) -> Mem { Mem { disp: self.disp + by, ..self } }
    pub const fn indexed(base: Reg, index: Reg, shift: u8, disp: i32) -> Mem {
        assert!(index != RSP && shift < 4);
        Mem { base, index: Some((index, shift)), disp }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Label(u32);
const UNBOUND: u32 = u32::MAX;

/// Code being assembled. `clear` keeps the buffers, so one `Asm` serves every block.
#[derive(Default)]
pub struct Asm {
    code: Vec<u8>,
    labels: Vec<u32>,
    /// (offset of a 32-bit displacement, label it reaches)
    fixups: Vec<(u32, u32)>,
}

impl Asm {
    pub fn clear(&mut self) { self.code.clear(); self.labels.clear(); self.fixups.clear(); }
    /// Offset of the next instruction.
    pub fn here(&self) -> u32 { self.code.len() as u32 }

    pub fn label(&mut self) -> Label { self.labels.push(UNBOUND); Label(self.labels.len() as u32 - 1) }
    pub fn bind(&mut self, l: Label) { self.labels[l.0 as usize] = self.code.len() as u32; }
    /// Bind `l` to code outside this buffer, `back` bytes in front of its start.
    pub fn bind_before(&mut self, l: Label, back: u32) { debug_assert!(back > 1); self.labels[l.0 as usize] = back.wrapping_neg(); }

    /// Resolve every branch and return the code, or `None` if a branch names an unbound label.
    pub fn finish(&mut self) -> Option<&[u8]> { self.finish_split(u32::MAX, 0) }
    /// The same for code whose bytes from offset `split` on will be placed `gap` bytes further
    /// away from the rest than they are in this buffer.
    pub fn finish_split(&mut self, split: u32, gap: u32) -> Option<&[u8]> {
        // Offsets in front of the buffer (`bind_before`) are negative and stay with its start.
        let place = |at: u32| if at as i32 >= 0 && at >= split { at.wrapping_add(gap) } else { at };
        for &(at, label) in &self.fixups {
            let target = self.labels[label as usize];
            if target == UNBOUND { return None; }
            let distance = place(target).wrapping_sub(place(at).wrapping_add(4));
            let at = at as usize;
            self.code[at..at + 4].copy_from_slice(&distance.to_le_bytes());
        }
        Some(&self.code)
    }

    // ---------------------------------------------------------------- operand encoding
    fn byte(&mut self, b: u8) { self.code.push(b); }
    fn imm32(&mut self, v: u32) { self.code.extend_from_slice(&v.to_le_bytes()); }
    fn rel32(&mut self, l: Label) { self.fixups.push((self.code.len() as u32, l.0)); self.imm32(0); }
    fn rex(&mut self, w: bool, reg: Reg, index: Reg, base: Reg, force: bool) {
        let rex = 0x40 | (w as u8) << 3 | (reg >> 3) << 2 | (index >> 3) << 1 | base >> 3;
        if rex != 0x40 || force { self.byte(rex); }
    }
    /// `opcode` with register operands in ModRM.reg and ModRM.rm.
    fn op_rr(&mut self, w: bool, opcode: &[u8], reg: Reg, rm: Reg, byte_reg: bool) {
        self.rex(w, reg, 0, rm, byte_reg);
        self.code.extend_from_slice(opcode);
        self.byte(0xc0 | (reg & 7) << 3 | rm & 7);
    }
    /// `opcode` with a memory operand in ModRM.rm.
    fn op_rm(&mut self, w: bool, opcode: &[u8], reg: Reg, m: Mem, byte_reg: bool) {
        self.rex(w, reg, m.index.map_or(0, |(i, _)| i), m.base, byte_reg);
        self.code.extend_from_slice(opcode);
        // A base of RBP or R13 has no form without displacement.
        let mode = if m.disp == 0 && m.base & 7 != RBP { 0u8 } else if i8::try_from(m.disp).is_ok() { 1 } else { 2 };
        let reg = (reg & 7) << 3;
        match m.index {
            Some((index, shift)) => { self.byte(mode << 6 | reg | 4); self.byte(shift << 6 | (index & 7) << 3 | m.base & 7); }
            // A base of RSP or R12 is only expressible through a SIB byte.
            None if m.base & 7 == RSP => { self.byte(mode << 6 | reg | 4); self.byte(0x24); }
            None => self.byte(mode << 6 | reg | m.base & 7),
        }
        match mode { 0 => {} 1 => self.byte(m.disp as u8), _ => self.imm32(m.disp as u32) }
    }

    // ---------------------------------------------------------------- moves
    pub fn mov(&mut self, d: Reg, s: Reg) { self.op_rr(false, &[0x89], s, d, false); }
    pub fn mov_q(&mut self, d: Reg, s: Reg) { self.op_rr(true, &[0x89], s, d, false); }
    pub fn mov_i(&mut self, d: Reg, imm: u32) { self.rex(false, 0, 0, d, false); self.byte(0xb8 | d & 7); self.imm32(imm); }
    pub fn mov_iq(&mut self, d: Reg, imm: u64) { self.rex(true, 0, 0, d, false); self.byte(0xb8 | d & 7); self.code.extend_from_slice(&imm.to_le_bytes()); }
    pub fn load(&mut self, d: Reg, m: Mem) { self.op_rm(false, &[0x8b], d, m, false); }
    pub fn load_q(&mut self, d: Reg, m: Mem) { self.op_rm(true, &[0x8b], d, m, false); }
    pub fn load_u8(&mut self, d: Reg, m: Mem) { self.op_rm(false, &[0x0f, 0xb6], d, m, false); }
    pub fn load_u16(&mut self, d: Reg, m: Mem) { self.op_rm(false, &[0x0f, 0xb7], d, m, false); }
    pub fn load_s16(&mut self, d: Reg, m: Mem) { self.op_rm(false, &[0x0f, 0xbf], d, m, false); }
    /// Load 32 bits sign-extended to 64.
    pub fn load_s32q(&mut self, d: Reg, m: Mem) { self.op_rm(true, &[0x63], d, m, false); }
    pub fn store(&mut self, m: Mem, s: Reg) { self.op_rm(false, &[0x89], s, m, false); }
    pub fn store_q(&mut self, m: Mem, s: Reg) { self.op_rm(true, &[0x89], s, m, false); }
    pub fn store_16(&mut self, m: Mem, s: Reg) { self.byte(0x66); self.op_rm(false, &[0x89], s, m, false); }
    pub fn store_8(&mut self, m: Mem, s: Reg) { self.op_rm(false, &[0x88], s, m, s >= RSP); }
    pub fn store_i(&mut self, m: Mem, imm: u32) { self.op_rm(false, &[0xc7], 0, m, false); self.imm32(imm); }
    pub fn lea(&mut self, d: Reg, m: Mem) { self.op_rm(false, &[0x8d], d, m, false); }
    pub fn lea_q(&mut self, d: Reg, m: Mem) { self.op_rm(true, &[0x8d], d, m, false); }
    pub fn ext_u8(&mut self, d: Reg, s: Reg) { self.op_rr(false, &[0x0f, 0xb6], d, s, s >= RSP); }
    /// ECX = bits 8 to 15 of EAX.
    pub fn ext_ah_to_ecx(&mut self) { self.code.extend_from_slice(&[0x0f, 0xb6, 0xcc]); }
    pub fn ext_u16(&mut self, d: Reg, s: Reg) { self.op_rr(false, &[0x0f, 0xb7], d, s, false); }
    pub fn ext_s16(&mut self, d: Reg, s: Reg) { self.op_rr(false, &[0x0f, 0xbf], d, s, false); }
    pub fn cmov(&mut self, c: Cond, d: Reg, s: Reg) { self.op_rr(false, &[0x0f, 0x40 | c as u8], d, s, false); }
    /// `d` = 1 if the condition holds, else 0 in its low byte; the other bits keep their value.
    pub fn set(&mut self, c: Cond, d: Reg) { self.op_rr(false, &[0x0f, 0x90 | c as u8], 0, d, d >= RSP); }

    // ---------------------------------------------------------------- arithmetic
    fn alu_imm(&mut self, imm: u32) -> (u8, bool) { if i8::try_from(imm as i32).is_ok() { (0x83, true) } else { (0x81, false) } }
    pub fn alu(&mut self, op: Alu, d: Reg, s: Reg) { self.op_rr(false, &[(op as u8) << 3 | 1], s, d, false); }
    pub fn alu_q(&mut self, op: Alu, d: Reg, s: Reg) { self.op_rr(true, &[(op as u8) << 3 | 1], s, d, false); }
    pub fn alu_rm(&mut self, op: Alu, d: Reg, m: Mem) { self.op_rm(false, &[(op as u8) << 3 | 3], d, m, false); }
    pub fn alu_i(&mut self, op: Alu, d: Reg, imm: u32) {
        let (opcode, short) = self.alu_imm(imm);
        self.op_rr(false, &[opcode], op as u8, d, false);
        if short { self.byte(imm as u8); } else { self.imm32(imm); }
    }
    pub fn alu_mi(&mut self, op: Alu, m: Mem, imm: u32) {
        let (opcode, short) = self.alu_imm(imm);
        self.op_rm(false, &[opcode], op as u8, m, false);
        if short { self.byte(imm as u8); } else { self.imm32(imm); }
    }
    pub fn cmp_m8_zero(&mut self, m: Mem) { self.op_rm(false, &[0x80], Alu::Cmp as u8, m, false); self.byte(0); }
    pub fn cmp_m16_zero(&mut self, m: Mem) { self.byte(0x66); self.op_rm(false, &[0x83], Alu::Cmp as u8, m, false); self.byte(0); }
    pub fn test(&mut self, a: Reg, b: Reg) { self.op_rr(false, &[0x85], b, a, false); }
    pub fn test_i(&mut self, a: Reg, imm: u32) { self.op_rr(false, &[0xf7], 0, a, false); self.imm32(imm); }
    /// Test the low byte of `a`.
    pub fn test_i8(&mut self, a: Reg, imm: u8) { self.op_rr(false, &[0xf6], 0, a, a >= RSP); self.byte(imm); }
    pub fn test_mi(&mut self, m: Mem, imm: u32) { self.op_rm(false, &[0xf7], 0, m, false); self.imm32(imm); }
    pub fn imul(&mut self, d: Reg, s: Reg) { self.op_rr(false, &[0x0f, 0xaf], d, s, false); }
    pub fn unary(&mut self, op: Unary, r: Reg) { self.op_rr(false, &[0xf7], op as u8, r, false); }
    /// Sign-extend EAX into EDX:EAX.
    pub fn cdq(&mut self) { self.byte(0x99); }
    /// Index of the highest set bit; ZF is set and `d` undefined when `s` is 0.
    pub fn bsr(&mut self, d: Reg, s: Reg) { self.op_rr(false, &[0x0f, 0xbd], d, s, false); }
    /// CF = bit `n` of `r`.
    pub fn bt_i(&mut self, r: Reg, n: u8) { self.op_rr(false, &[0x0f, 0xba], 4, r, false); self.byte(n); }
    /// CF = bit `n & 31` of `r`.
    pub fn bt(&mut self, r: Reg, n: Reg) { self.op_rr(false, &[0x0f, 0xa3], n, r, false); }
    /// Set or clear bit `n & 31` of `r`.
    pub fn bts(&mut self, r: Reg, n: Reg) { self.op_rr(false, &[0x0f, 0xab], n, r, false); }
    pub fn btr(&mut self, r: Reg, n: Reg) { self.op_rr(false, &[0x0f, 0xb3], n, r, false); }

    // ---------------------------------------------------------------- shifts
    pub fn shift_i(&mut self, op: Shift, r: Reg, n: u8) { self.op_rr(false, &[0xc1], op as u8, r, false); self.byte(n); }
    pub fn shift_iq(&mut self, op: Shift, r: Reg, n: u8) { self.op_rr(true, &[0xc1], op as u8, r, false); self.byte(n); }
    /// Shift by CL modulo 32.
    pub fn shift_cl(&mut self, op: Shift, r: Reg) { self.op_rr(false, &[0xd3], op as u8, r, false); }
    /// Shift the 64-bit register by CL modulo 64.
    pub fn shift_clq(&mut self, op: Shift, r: Reg) { self.op_rr(true, &[0xd3], op as u8, r, false); }

    // ---------------------------------------------------------------- control
    // The displacement of a `jmp` or `jcc` is its last four bytes, right in front of `here`.
    pub fn jmp(&mut self, l: Label) { self.byte(0xe9); self.rel32(l); }
    pub fn jcc(&mut self, c: Cond, l: Label) { self.byte(0x0f); self.byte(0x80 | c as u8); self.rel32(l); }
    pub fn call(&mut self, l: Label) { self.byte(0xe8); self.rel32(l); }
    pub fn jmp_r(&mut self, r: Reg) { self.op_rr(false, &[0xff], 4, r, false); }
    pub fn call_m(&mut self, m: Mem) { self.op_rm(false, &[0xff], 2, m, false); }
    pub fn push(&mut self, r: Reg) { self.rex(false, 0, 0, r, false); self.byte(0x50 | r & 7); }
    pub fn pop(&mut self, r: Reg) { self.rex(false, 0, 0, r, false); self.byte(0x58 | r & 7); }
    /// Add a signed 8-bit constant to RSP.
    pub fn add_rsp(&mut self, imm: i8) { self.code.extend_from_slice(&[0x48, 0x83, 0xc4, imm as u8]); }
    pub fn ret(&mut self) { self.byte(0xc3); }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// One of everything the encoder can emit, as (GNU as text in Intel syntax, our bytes).
    fn program() -> Vec<(String, Vec<u8>)> {
        let mut out = Vec::new();
        let mut a = Asm::default();
        macro_rules! t { ($s:expr, $e:expr) => {{ a.clear(); $e; out.push(($s.to_string(), a.finish().expect("bound").to_vec())); }}; }
        t!("mov eax, ebx", a.mov(RAX, RBX));
        t!("mov r9d, esi", a.mov(R9, RSI));
        t!("mov rbx, rdi", a.mov_q(RBX, RDI));
        t!("mov r12, rsi", a.mov_q(R12, RSI));
        t!("mov ecx, 0x40370000", a.mov_i(RCX, 0x4037_0000));
        t!("mov r10d, 1", a.mov_i(R10, 1));
        t!("movabs rdx, 0x7f1234567890", a.mov_iq(RDX, 0x7f12_3456_7890));
        // Every base register class, with no, short and long displacements.
        t!("mov eax, dword ptr [rbx]", a.load(RAX, Mem::at(RBX, 0)));
        t!("mov eax, dword ptr [rbp+0]", a.load(RAX, Mem::at(RBP, 0)));
        t!("mov eax, dword ptr [r13+0]", a.load(RAX, Mem::at(R13, 0)));
        t!("mov eax, dword ptr [rsp]", a.load(RAX, Mem::at(RSP, 0)));
        t!("mov eax, dword ptr [r12]", a.load(RAX, Mem::at(R12, 0)));
        t!("mov r8d, dword ptr [rsp+8]", a.load(R8, Mem::at(RSP, 8)));
        t!("mov r8d, dword ptr [rbx-128]", a.load(R8, Mem::at(RBX, -128)));
        t!("mov r8d, dword ptr [rbx+128]", a.load(R8, Mem::at(RBX, 128)));
        t!("mov ecx, dword ptr [rbx+rbp*4+260]", a.load(RCX, Mem::indexed(RBX, RBP, 2, 260)));
        t!("mov ecx, dword ptr [rbx+r9*4]", a.load(RCX, Mem::indexed(RBX, R9, 2, 0)));
        t!("mov ecx, dword ptr [r13+rax*1+0]", a.load(RCX, Mem::indexed(R13, RAX, 0, 0)));
        t!("mov r10d, dword ptr [r12+r11*8+4]", a.load(R10, Mem::indexed(R12, R11, 3, 4)));
        t!("mov rax, qword ptr [rsp+16]", a.load_q(RAX, Mem::at(RSP, 16)));
        t!("movzx eax, byte ptr [r8+rdx*1]", a.load_u8(RAX, Mem::indexed(R8, RDX, 0, 0)));
        t!("movzx eax, word ptr [r8+rdx*1]", a.load_u16(RAX, Mem::indexed(R8, RDX, 0, 0)));
        t!("movsx eax, word ptr [r8+rdx*1]", a.load_s16(RAX, Mem::indexed(R8, RDX, 0, 0)));
        t!("movsxd rax, dword ptr [rbx+r8*4+260]", a.load_s32q(RAX, Mem::indexed(RBX, R8, 2, 260)));
        t!("mov dword ptr [rbx+rcx*4+260], eax", a.store(Mem::indexed(RBX, RCX, 2, 260), RAX));
        t!("mov qword ptr [rsp], rdx", a.store_q(Mem::at(RSP, 0), RDX));
        t!("mov word ptr [r8+rdx*1], cx", a.store_16(Mem::indexed(R8, RDX, 0, 0), RCX));
        t!("mov word ptr [rax], r9w", a.store_16(Mem::at(RAX, 0), R9));
        t!("mov byte ptr [r8+rdx*1], cl", a.store_8(Mem::indexed(R8, RDX, 0, 0), RCX));
        t!("mov byte ptr [rax], sil", a.store_8(Mem::at(RAX, 0), RSI));
        t!("mov byte ptr [rax], r9b", a.store_8(Mem::at(RAX, 0), R9));
        t!("mov dword ptr [rbx+4], 0x40370003", a.store_i(Mem::at(RBX, 4), 0x4037_0003));
        t!("lea ecx, [rbp+7]", a.lea(RCX, Mem::at(RBP, 7)));
        t!("lea eax, [rcx+rax*8]", a.lea(RAX, Mem::indexed(RCX, RAX, 3, 0)));
        t!("lea r9, [rdx+4]", a.lea_q(R9, Mem::at(RDX, 4)));
        t!("movzx eax, cl", a.ext_u8(RAX, RCX));
        t!("movzx eax, sil", a.ext_u8(RAX, RSI));
        t!("movzx ecx, ah", a.ext_ah_to_ecx());
        t!("movzx eax, cx", a.ext_u16(RAX, RCX));
        t!("movsx r9d, cx", a.ext_s16(R9, RCX));
        t!("cmovl eax, ecx", a.cmov(Cond::L, RAX, RCX));
        t!("cmova r9d, r10d", a.cmov(Cond::A, R9, R10));
        t!("setb al", a.set(Cond::B, RAX));
        t!("setl sil", a.set(Cond::L, RSI));
        for (op, name) in [(Alu::Add, "add"), (Alu::Or, "or"), (Alu::And, "and"), (Alu::Sub, "sub"), (Alu::Xor, "xor"), (Alu::Cmp, "cmp")] {
            t!(format!("{name} eax, ecx"), a.alu(op, RAX, RCX));
            t!(format!("{name} r9, r8"), a.alu_q(op, R9, R8));
            t!(format!("{name} eax, dword ptr [rbx+rcx*4+260]"), a.alu_rm(op, RAX, Mem::indexed(RBX, RCX, 2, 260)));
            t!(format!("{name} r13d, 1"), a.alu_i(op, R13, 1));
            t!(format!("{name} ecx, -128"), a.alu_i(op, RCX, -128i32 as u32));
            t!(format!("{name} ecx, 128"), a.alu_i(op, RCX, 128));
            t!(format!("{name} dword ptr [rbx+8], 0x40370003"), a.alu_mi(op, Mem::at(RBX, 8), 0x4037_0003));
            t!(format!("{name} dword ptr [r15+rcx*4], 1"), a.alu_mi(op, Mem::indexed(R15, RCX, 2, 0), 1));
        }
        t!("cmp byte ptr [rcx+10], 0", a.cmp_m8_zero(Mem::at(RCX, 10)));
        t!("cmp dword ptr [r15+0x12344], 0x40370003", a.alu_mi(Alu::Cmp, Mem::at(R15, 0x12344), 0x4037_0003));
        t!("cmp word ptr [rax+20], 0", a.cmp_m16_zero(Mem::at(RAX, 20)));
        t!("test eax, ecx", a.test(RAX, RCX));
        t!("test r13d, r13d", a.test(R13, R13));
        t!("test ecx, 7", a.test_i(RCX, 7));
        t!("test r12b, 7", a.test_i8(R12, 7));
        t!("test cl, 1", a.test_i8(RCX, 1));
        t!("test dword ptr [rbx+12], 0x40000", a.test_mi(Mem::at(RBX, 12), 0x4_0000));
        t!("imul eax, ecx", a.imul(RAX, RCX));
        for (op, name) in [(Unary::Not, "not"), (Unary::Neg, "neg"), (Unary::Mul, "mul"), (Unary::Imul, "imul"), (Unary::Div, "div"), (Unary::Idiv, "idiv")] {
            t!(format!("{name} ecx"), a.unary(op, RCX));
        }
        t!("cdq", a.cdq());
        t!("bsr ecx, eax", a.bsr(RCX, RAX));
        t!("bt eax, 31", a.bt_i(RAX, 31));
        t!("bt eax, ecx", a.bt(RAX, RCX));
        t!("bts edi, edx", a.bts(RDI, RDX));
        t!("btr edi, r9d", a.btr(RDI, R9));
        for (op, name) in [(Shift::Shl, "shl"), (Shift::Shr, "shr"), (Shift::Sar, "sar")] {
            t!(format!("{name} eax, 7"), a.shift_i(op, RAX, 7));
            t!(format!("{name} r9, 32"), a.shift_iq(op, R9, 32));
            t!(format!("{name} eax, cl"), a.shift_cl(op, RAX));
            t!(format!("{name} rax, cl"), a.shift_clq(op, RAX));
        }
        t!("{disp32} jmp . + 5", { let l = a.label(); a.jmp(l); a.bind(l); });
        t!("{disp32} jb . + 6", { let l = a.label(); a.jcc(Cond::B, l); a.bind(l); });
        t!("{disp32} jmp .", { let l = a.label(); a.bind(l); a.jmp(l); });
        t!("{disp32} call . + 5", { let l = a.label(); a.call(l); a.bind(l); });
        t!("jmp r8", a.jmp_r(R8));
        t!("call qword ptr [rax+8]", a.call_m(Mem::at(RAX, 8)));
        t!("push rbx", a.push(RBX));
        t!("push r15", a.push(R15));
        t!("pop r12", a.pop(R12));
        t!("add rsp, -24", a.add_rsp(-24));
        t!("ret", a.ret());
        out
    }

    fn hex(bytes: &[u8]) -> String { bytes.iter().map(|b| format!("{b:02x}")).collect() }

    /// Hermetic: every instruction must match `tests/fixtures/x64_expected.txt`, which
    /// `external_encodings_match_gnu_as` produced (run it with `UPDATE_FIXTURE=1` after adding one).
    #[test]
    fn encodings_match_fixture() {
        let want: Vec<&str> = include_str!("../tests/fixtures/x64_expected.txt").lines().filter(|l| !l.starts_with('#')).collect();
        let ours = program();
        assert_eq!(want.len(), ours.len(), "instruction count differs from the fixture; regenerate it");
        for (want, (text, bytes)) in want.iter().zip(&ours) { assert_eq!(*want, format!("{} {text}", hex(bytes))); }
    }

    #[test]
    fn an_unbound_label_is_refused() {
        let mut a = Asm::default();
        let l = a.label();
        a.jmp(l);
        assert!(a.finish().is_none());
    }

    /// Code split in two reaches across the gap, and code in front of the buffer from both parts.
    #[test]
    fn split_code_reaches_across_the_gap() {
        let mut a = Asm::default();
        let (near, far, before) = (a.label(), a.label(), a.label());
        a.bind_before(before, 100);
        a.bind(near); a.jmp(far); a.jmp(before);      // 0, 5
        let split = a.here();
        a.bind(far); a.jmp(near); a.jmp(before); a.jmp(far);   // 10, 15, 20 and 1000 further
        let code = a.finish_split(split, 1000).unwrap();
        let reaches: Vec<i32> = code.chunks(5).map(|c| i32::from_le_bytes(c[1..].try_into().unwrap())).collect();
        assert_eq!(reaches, [1010 - 5, -100 - 10, -1015, -100 - 1020, 1010 - 1025]);
    }

    /// Assemble the reference text with GNU as, one listing line per instruction, and compare.
    #[test]
    #[ignore = "needs GNU as; regenerates the fixture with UPDATE_FIXTURE=1"]
    fn external_encodings_match_gnu_as() {
        use std::io::Write;
        let mut fixture = String::from("# x86-64 encodings of the reference program in jit_x64.rs tests, as GNU as assembled them.\n");
        for (text, ours) in program() {
            let mut child = std::process::Command::new("as").args(["--64", "-msyntax=intel", "-mnaked-reg", "-al", "--listing-lhs-width=8", "-o", "/dev/null"])
                .stdin(std::process::Stdio::piped()).stdout(std::process::Stdio::piped()).spawn().unwrap();
            child.stdin.take().unwrap().write_all(format!("{text}\n").as_bytes()).unwrap();
            let listing = child.wait_with_output().unwrap();
            assert!(listing.status.success(), "as rejects {text}");
            let listing = String::from_utf8_lossy(&listing.stdout).into_owned();
            // "   1 0000 4889FB   \tmov rbx, rdi": line number, offset, then the bytes in groups.
            let line = listing.lines().map(str::trim_start).find(|l| l.starts_with("1 0000 ")).unwrap();
            let theirs = line.split_once('\t').unwrap().0.split_whitespace().skip(2).collect::<String>().to_lowercase();
            assert_eq!(theirs, hex(&ours), "{text}");
            fixture += &format!("{theirs} {text}\n");
        }
        if std::env::var("UPDATE_FIXTURE").is_ok() { std::fs::write(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/fixtures/x64_expected.txt"), fixture).unwrap(); }
    }
}
