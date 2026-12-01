//! Instruction execution (the CPU core). Flag formulas follow the AVR Instruction Set
//! Manual; cycle counts are those of the AVRe+ core (ATmega328P / ATtiny85).

use crate::decode::Op;
use crate::mcu::Mcu;

pub const C: u8 = 0;
pub const Z: u8 = 1;
pub const N: u8 = 2;
pub const V: u8 = 3;
pub const S: u8 = 4;
pub const H: u8 = 5;
pub const T: u8 = 6;
pub const I: u8 = 7;

#[inline]
fn bit(v: u8, n: u8) -> bool {
    (v >> n) & 1 != 0
}

impl Mcu {
    #[inline]
    pub(crate) fn reg(&self, r: u8) -> u8 {
        self.data[r as usize]
    }
    #[inline]
    pub(crate) fn set_reg(&mut self, r: u8, v: u8) {
        self.data[r as usize] = v;
    }
    #[inline]
    fn reg16(&self, r: u8) -> u16 {
        u16::from(self.data[r as usize]) | (u16::from(self.data[r as usize + 1]) << 8)
    }
    #[inline]
    fn set_reg16(&mut self, r: u8, v: u16) {
        self.data[r as usize] = v as u8;
        self.data[r as usize + 1] = (v >> 8) as u8;
    }
    #[inline]
    fn flag(&self, f: u8) -> bool {
        bit(self.sreg, f)
    }
    #[inline]
    fn set_flag(&mut self, f: u8, v: bool) {
        if v {
            self.sreg |= 1 << f;
        } else {
            self.sreg &= !(1 << f);
        }
    }

    #[inline]
    fn set_nzs_logic(&mut self, r: u8) {
        let n = bit(r, 7);
        self.set_flag(N, n);
        self.set_flag(Z, r == 0);
        self.set_flag(V, false);
        self.set_flag(S, n);
    }

    fn flags_add(&mut self, d: u8, r: u8, res: u8) {
        let (d7, r7, res7) = (bit(d, 7), bit(r, 7), bit(res, 7));
        let (d3, r3, res3) = (bit(d, 3), bit(r, 3), bit(res, 3));
        let h = (d3 && r3) || (r3 && !res3) || (!res3 && d3);
        let v = (d7 && r7 && !res7) || (!d7 && !r7 && res7);
        let c = (d7 && r7) || (r7 && !res7) || (!res7 && d7);
        self.set_flag(H, h);
        self.set_flag(V, v);
        self.set_flag(N, res7);
        self.set_flag(S, res7 ^ v);
        self.set_flag(Z, res == 0);
        self.set_flag(C, c);
    }

    /// Flags for d - r = res. `keep_z` implements the SBC/CPC "Z only cleared" rule.
    fn flags_sub(&mut self, d: u8, r: u8, res: u8, keep_z: bool) {
        let (d7, r7, res7) = (bit(d, 7), bit(r, 7), bit(res, 7));
        let (d3, r3, res3) = (bit(d, 3), bit(r, 3), bit(res, 3));
        let h = (!d3 && r3) || (r3 && res3) || (res3 && !d3);
        let v = (d7 && !r7 && !res7) || (!d7 && r7 && res7);
        let c = (!d7 && r7) || (r7 && res7) || (res7 && !d7);
        self.set_flag(H, h);
        self.set_flag(V, v);
        self.set_flag(N, res7);
        self.set_flag(S, res7 ^ v);
        if keep_z {
            let z = self.flag(Z) && res == 0;
            self.set_flag(Z, z);
        } else {
            self.set_flag(Z, res == 0);
        }
        self.set_flag(C, c);
    }

    fn push8(&mut self, v: u8) {
        let sp = self.sp as usize;
        if sp < self.data.len() {
            self.data[sp] = v;
        }
        self.sp = self.sp.wrapping_sub(1);
    }

    fn pop8(&mut self) -> u8 {
        self.sp = self.sp.wrapping_add(1);
        self.data.get(self.sp as usize).copied().unwrap_or(0)
    }

    pub(crate) fn push_pc(&mut self, pc: u32) {
        self.push8(pc as u8);
        self.push8((pc >> 8) as u8);
        if self.spec.pc_bytes == 3 {
            self.push8((pc >> 16) as u8);
        }
    }

    fn pop_pc(&mut self) -> u32 {
        let mut pc = 0u32;
        if self.spec.pc_bytes == 3 {
            pc |= u32::from(self.pop8()) << 16;
        }
        pc |= u32::from(self.pop8()) << 8;
        pc |= u32::from(self.pop8());
        pc
    }

    fn lpm_byte(&self, z: u16) -> u8 {
        let w = self.flash.get((z >> 1) as usize).copied().unwrap_or(0xFFFF);
        if z & 1 == 0 {
            w as u8
        } else {
            (w >> 8) as u8
        }
    }

    /// Skip the next instruction; returns extra cycles.
    fn skip_next(&mut self) -> u32 {
        let words = self.ops.get(self.pc as usize).map_or(1, |o| o.words());
        self.pc += words;
        words
    }

    /// Execute one instruction at `self.pc`, returns cycles consumed.
    pub(crate) fn execute(&mut self) -> u32 {
        let pc = self.pc;
        let op = match self.ops.get(pc as usize) {
            Some(op) => *op,
            None => {
                // Running off the end of flash: real chips wrap around through 0xFFFF (sbrs / nop slide).
                self.pc = 0;
                return 1;
            }
        };
        self.pc = pc + op.words();
        match op {
            Op::Nop => 1,
            Op::Movw { d, r } => {
                let v = self.reg16(r);
                self.set_reg16(d, v);
                1
            }
            Op::Mul { d, r } => {
                let res = u16::from(self.reg(d)) * u16::from(self.reg(r));
                self.mul_result(res, res & 0x8000 != 0);
                2
            }
            Op::Muls { d, r } => {
                let res = (i16::from(self.reg(d) as i8) * i16::from(self.reg(r) as i8)) as u16;
                self.mul_result(res, res & 0x8000 != 0);
                2
            }
            Op::Mulsu { d, r } => {
                let res = (i16::from(self.reg(d) as i8) * i16::from(self.reg(r))) as u16;
                self.mul_result(res, res & 0x8000 != 0);
                2
            }
            Op::Fmul { d, r } => {
                let res = u16::from(self.reg(d)) * u16::from(self.reg(r));
                self.mul_result(res << 1, res & 0x8000 != 0);
                2
            }
            Op::Fmuls { d, r } => {
                let res = (i16::from(self.reg(d) as i8) * i16::from(self.reg(r) as i8)) as u16;
                self.mul_result(res << 1, res & 0x8000 != 0);
                2
            }
            Op::Fmulsu { d, r } => {
                let res = (i16::from(self.reg(d) as i8) * i16::from(self.reg(r))) as u16;
                self.mul_result(res << 1, res & 0x8000 != 0);
                2
            }
            Op::Add { d, r } => {
                let (a, b) = (self.reg(d), self.reg(r));
                let res = a.wrapping_add(b);
                self.flags_add(a, b, res);
                self.set_reg(d, res);
                1
            }
            Op::Adc { d, r } => {
                let (a, b) = (self.reg(d), self.reg(r));
                let res = a.wrapping_add(b).wrapping_add(u8::from(self.flag(C)));
                self.flags_add(a, b, res);
                self.set_reg(d, res);
                1
            }
            Op::Sub { d, r } => {
                let (a, b) = (self.reg(d), self.reg(r));
                let res = a.wrapping_sub(b);
                self.flags_sub(a, b, res, false);
                self.set_reg(d, res);
                1
            }
            Op::Sbc { d, r } => {
                let (a, b) = (self.reg(d), self.reg(r));
                let res = a.wrapping_sub(b).wrapping_sub(u8::from(self.flag(C)));
                self.flags_sub(a, b, res, true);
                self.set_reg(d, res);
                1
            }
            Op::Subi { d, k } => {
                let a = self.reg(d);
                let res = a.wrapping_sub(k);
                self.flags_sub(a, k, res, false);
                self.set_reg(d, res);
                1
            }
            Op::Sbci { d, k } => {
                let a = self.reg(d);
                let res = a.wrapping_sub(k).wrapping_sub(u8::from(self.flag(C)));
                self.flags_sub(a, k, res, true);
                self.set_reg(d, res);
                1
            }
            Op::Cp { d, r } => {
                let (a, b) = (self.reg(d), self.reg(r));
                self.flags_sub(a, b, a.wrapping_sub(b), false);
                1
            }
            Op::Cpc { d, r } => {
                let (a, b) = (self.reg(d), self.reg(r));
                let res = a.wrapping_sub(b).wrapping_sub(u8::from(self.flag(C)));
                self.flags_sub(a, b, res, true);
                1
            }
            Op::Cpi { d, k } => {
                let a = self.reg(d);
                self.flags_sub(a, k, a.wrapping_sub(k), false);
                1
            }
            Op::Cpse { d, r } => {
                if self.reg(d) == self.reg(r) {
                    1 + self.skip_next()
                } else {
                    1
                }
            }
            Op::And { d, r } => {
                let res = self.reg(d) & self.reg(r);
                self.set_nzs_logic(res);
                self.set_reg(d, res);
                1
            }
            Op::Andi { d, k } => {
                let res = self.reg(d) & k;
                self.set_nzs_logic(res);
                self.set_reg(d, res);
                1
            }
            Op::Or { d, r } => {
                let res = self.reg(d) | self.reg(r);
                self.set_nzs_logic(res);
                self.set_reg(d, res);
                1
            }
            Op::Ori { d, k } => {
                let res = self.reg(d) | k;
                self.set_nzs_logic(res);
                self.set_reg(d, res);
                1
            }
            Op::Eor { d, r } => {
                let res = self.reg(d) ^ self.reg(r);
                self.set_nzs_logic(res);
                self.set_reg(d, res);
                1
            }
            Op::Mov { d, r } => {
                let v = self.reg(r);
                self.set_reg(d, v);
                1
            }
            Op::Ldi { d, k } => {
                self.set_reg(d, k);
                1
            }
            Op::Com { d } => {
                let res = !self.reg(d);
                self.set_nzs_logic(res);
                self.set_flag(C, true);
                self.set_reg(d, res);
                1
            }
            Op::Neg { d } => {
                let a = self.reg(d);
                let res = 0u8.wrapping_sub(a);
                self.flags_sub(0, a, res, false);
                self.set_reg(d, res);
                1
            }
            Op::Swap { d } => {
                let v = self.reg(d);
                self.set_reg(d, v.rotate_left(4));
                1
            }
            Op::Inc { d } => {
                let res = self.reg(d).wrapping_add(1);
                let v = res == 0x80;
                let n = bit(res, 7);
                self.set_flag(V, v);
                self.set_flag(N, n);
                self.set_flag(S, n ^ v);
                self.set_flag(Z, res == 0);
                self.set_reg(d, res);
                1
            }
            Op::Dec { d } => {
                let res = self.reg(d).wrapping_sub(1);
                let v = res == 0x7F;
                let n = bit(res, 7);
                self.set_flag(V, v);
                self.set_flag(N, n);
                self.set_flag(S, n ^ v);
                self.set_flag(Z, res == 0);
                self.set_reg(d, res);
                1
            }
            Op::Asr { d } => {
                let a = self.reg(d);
                let res = (a >> 1) | (a & 0x80);
                self.shift_flags(a & 1 != 0, res);
                self.set_reg(d, res);
                1
            }
            Op::Lsr { d } => {
                let a = self.reg(d);
                let res = a >> 1;
                self.shift_flags(a & 1 != 0, res);
                self.set_reg(d, res);
                1
            }
            Op::Ror { d } => {
                let a = self.reg(d);
                let res = (a >> 1) | (u8::from(self.flag(C)) << 7);
                self.shift_flags(a & 1 != 0, res);
                self.set_reg(d, res);
                1
            }
            Op::Adiw { d, k } => {
                let a = self.reg16(d);
                let res = a.wrapping_add(u16::from(k));
                let ah7 = a & 0x8000 != 0;
                let r15 = res & 0x8000 != 0;
                let v = !ah7 && r15;
                self.set_flag(V, v);
                self.set_flag(N, r15);
                self.set_flag(S, r15 ^ v);
                self.set_flag(Z, res == 0);
                self.set_flag(C, !r15 && ah7);
                self.set_reg16(d, res);
                2
            }
            Op::Sbiw { d, k } => {
                let a = self.reg16(d);
                let res = a.wrapping_sub(u16::from(k));
                let ah7 = a & 0x8000 != 0;
                let r15 = res & 0x8000 != 0;
                let v = ah7 && !r15;
                self.set_flag(V, v);
                self.set_flag(N, r15);
                self.set_flag(S, r15 ^ v);
                self.set_flag(Z, res == 0);
                self.set_flag(C, r15 && !ah7);
                self.set_reg16(d, res);
                2
            }
            Op::Bset { s } => {
                self.set_flag(s, true);
                if s == I {
                    self.irq_delay = true;
                }
                1
            }
            Op::Bclr { s } => {
                self.set_flag(s, false);
                1
            }
            Op::Bst { d, b } => {
                let v = bit(self.reg(d), b);
                self.set_flag(T, v);
                1
            }
            Op::Bld { d, b } => {
                let mut v = self.reg(d);
                if self.flag(T) {
                    v |= 1 << b;
                } else {
                    v &= !(1 << b);
                }
                self.set_reg(d, v);
                1
            }
            Op::Sbrc { r, b } => {
                if !bit(self.reg(r), b) {
                    1 + self.skip_next()
                } else {
                    1
                }
            }
            Op::Sbrs { r, b } => {
                if bit(self.reg(r), b) {
                    1 + self.skip_next()
                } else {
                    1
                }
            }
            Op::Brbs { s, k } => {
                if self.flag(s) {
                    self.pc = (self.pc as i32 + i32::from(k)) as u32 & self.pc_mask;
                    2
                } else {
                    1
                }
            }
            Op::Brbc { s, k } => {
                if !self.flag(s) {
                    self.pc = (self.pc as i32 + i32::from(k)) as u32 & self.pc_mask;
                    2
                } else {
                    1
                }
            }
            Op::Rjmp { k } => {
                self.pc = (self.pc as i32 + i32::from(k)) as u32 & self.pc_mask;
                2
            }
            Op::Rcall { k } => {
                let ret = self.pc;
                self.push_pc(ret);
                self.pc = (self.pc as i32 + i32::from(k)) as u32 & self.pc_mask;
                3
            }
            Op::Jmp { k } => {
                self.pc = k & self.pc_mask;
                3
            }
            Op::Call { k } => {
                let ret = self.pc;
                self.push_pc(ret);
                self.pc = k & self.pc_mask;
                4
            }
            Op::Ijmp => {
                self.pc = u32::from(self.reg16(30)) & self.pc_mask;
                2
            }
            Op::Icall => {
                let ret = self.pc;
                self.push_pc(ret);
                self.pc = u32::from(self.reg16(30)) & self.pc_mask;
                3
            }
            Op::Ret => {
                self.pc = self.pop_pc() & self.pc_mask;
                4
            }
            Op::Reti => {
                self.pc = self.pop_pc() & self.pc_mask;
                self.set_flag(I, true);
                self.irq_delay = true;
                4
            }
            Op::Push { r } => {
                let v = self.reg(r);
                self.push8(v);
                2
            }
            Op::Pop { d } => {
                let v = self.pop8();
                self.set_reg(d, v);
                2
            }
            Op::In { d, a } => {
                let v = self.read_data(u16::from(a) + 0x20);
                self.set_reg(d, v);
                1
            }
            Op::Out { a, r } => {
                let v = self.reg(r);
                self.write_data(u16::from(a) + 0x20, v);
                1
            }
            Op::Sbi { a, b } => {
                let addr = u16::from(a) + 0x20;
                if self.is_pin_register(addr) || self.is_flag_register(addr) {
                    // PINx toggles / flag clearing only affect the addressed bit.
                    self.write_data(addr, 1 << b);
                } else {
                    let v = self.read_data_raw(addr) | (1 << b);
                    self.write_data(addr, v);
                }
                2
            }
            Op::Cbi { a, b } => {
                let addr = u16::from(a) + 0x20;
                if !(self.is_pin_register(addr) || self.is_flag_register(addr)) {
                    let v = self.read_data_raw(addr) & !(1 << b);
                    self.write_data(addr, v);
                }
                2
            }
            Op::Sbic { a, b } => {
                if !bit(self.read_data(u16::from(a) + 0x20), b) {
                    1 + self.skip_next()
                } else {
                    1
                }
            }
            Op::Sbis { a, b } => {
                if bit(self.read_data(u16::from(a) + 0x20), b) {
                    1 + self.skip_next()
                } else {
                    1
                }
            }
            Op::Lds { d, k } => {
                let v = self.read_data(k);
                self.set_reg(d, v);
                2
            }
            Op::Sts { r, k } => {
                let v = self.reg(r);
                self.write_data(k, v);
                2
            }
            Op::LddY { d, q } => {
                let addr = self.reg16(28).wrapping_add(u16::from(q));
                let v = self.read_data(addr);
                self.set_reg(d, v);
                2
            }
            Op::LddZ { d, q } => {
                let addr = self.reg16(30).wrapping_add(u16::from(q));
                let v = self.read_data(addr);
                self.set_reg(d, v);
                2
            }
            Op::StdY { r, q } => {
                let addr = self.reg16(28).wrapping_add(u16::from(q));
                let v = self.reg(r);
                self.write_data(addr, v);
                2
            }
            Op::StdZ { r, q } => {
                let addr = self.reg16(30).wrapping_add(u16::from(q));
                let v = self.reg(r);
                self.write_data(addr, v);
                2
            }
            Op::LdX { d } => self.ld_ptr(d, 26, 0),
            Op::LdXInc { d } => self.ld_ptr(d, 26, 1),
            Op::LdXDec { d } => self.ld_ptr(d, 26, -1),
            Op::LdYInc { d } => self.ld_ptr(d, 28, 1),
            Op::LdYDec { d } => self.ld_ptr(d, 28, -1),
            Op::LdZInc { d } => self.ld_ptr(d, 30, 1),
            Op::LdZDec { d } => self.ld_ptr(d, 30, -1),
            Op::StX { r } => self.st_ptr(r, 26, 0),
            Op::StXInc { r } => self.st_ptr(r, 26, 1),
            Op::StXDec { r } => self.st_ptr(r, 26, -1),
            Op::StYInc { r } => self.st_ptr(r, 28, 1),
            Op::StYDec { r } => self.st_ptr(r, 28, -1),
            Op::StZInc { r } => self.st_ptr(r, 30, 1),
            Op::StZDec { r } => self.st_ptr(r, 30, -1),
            Op::LpmR0 => {
                let v = self.lpm_byte(self.reg16(30));
                self.set_reg(0, v);
                3
            }
            Op::LpmZ { d } => {
                let v = self.lpm_byte(self.reg16(30));
                self.set_reg(d, v);
                3
            }
            Op::LpmZInc { d } => {
                let z = self.reg16(30);
                let v = self.lpm_byte(z);
                self.set_reg(d, v);
                self.set_reg16(30, z.wrapping_add(1));
                3
            }
            Op::Spm => 1,
            Op::Sleep => {
                if self.sleep_enabled() {
                    self.sleeping = true;
                }
                1
            }
            Op::Break => 1,
            Op::Wdr => {
                self.wdt_reset();
                1
            }
            Op::Unknown(_) => 1,
        }
    }

    fn mul_result(&mut self, res: u16, carry: bool) {
        self.set_reg16(0, res);
        self.set_flag(C, carry);
        self.set_flag(Z, res == 0);
    }

    fn shift_flags(&mut self, c: bool, res: u8) {
        let n = bit(res, 7);
        let v = n ^ c;
        self.set_flag(C, c);
        self.set_flag(N, n);
        self.set_flag(V, v);
        self.set_flag(S, n ^ v);
        self.set_flag(Z, res == 0);
    }

    fn ld_ptr(&mut self, d: u8, ptr: u8, mode: i8) -> u32 {
        let mut p = self.reg16(ptr);
        if mode < 0 {
            p = p.wrapping_sub(1);
        }
        let v = self.read_data(p);
        if mode > 0 {
            p = p.wrapping_add(1);
        }
        if mode != 0 {
            self.set_reg16(ptr, p);
        }
        self.set_reg(d, v);
        2
    }

    fn st_ptr(&mut self, r: u8, ptr: u8, mode: i8) -> u32 {
        let mut p = self.reg16(ptr);
        if mode < 0 {
            p = p.wrapping_sub(1);
        }
        let v = self.reg(r);
        self.write_data(p, v);
        if mode > 0 {
            p = p.wrapping_add(1);
        }
        if mode != 0 {
            self.set_reg16(ptr, p);
        }
        2
    }
}
