//! Instruction decoder. Flash is pre-decoded once into [`Op`]s so the execution loop
//! never re-parses opcode bit fields.

/// A decoded AVR instruction. Register fields are absolute register numbers.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Op {
    Nop,
    Movw { d: u8, r: u8 },
    Muls { d: u8, r: u8 },
    Mulsu { d: u8, r: u8 },
    Fmul { d: u8, r: u8 },
    Fmuls { d: u8, r: u8 },
    Fmulsu { d: u8, r: u8 },
    Cpc { d: u8, r: u8 },
    Sbc { d: u8, r: u8 },
    Add { d: u8, r: u8 },
    Cpse { d: u8, r: u8 },
    Cp { d: u8, r: u8 },
    Sub { d: u8, r: u8 },
    Adc { d: u8, r: u8 },
    And { d: u8, r: u8 },
    Eor { d: u8, r: u8 },
    Or { d: u8, r: u8 },
    Mov { d: u8, r: u8 },
    Cpi { d: u8, k: u8 },
    Sbci { d: u8, k: u8 },
    Subi { d: u8, k: u8 },
    Ori { d: u8, k: u8 },
    Andi { d: u8, k: u8 },
    Ldi { d: u8, k: u8 },
    LddY { d: u8, q: u8 },
    LddZ { d: u8, q: u8 },
    StdY { r: u8, q: u8 },
    StdZ { r: u8, q: u8 },
    Lds { d: u8, k: u16 },
    Sts { r: u8, k: u16 },
    LdZInc { d: u8 },
    LdZDec { d: u8 },
    LdYInc { d: u8 },
    LdYDec { d: u8 },
    LdX { d: u8 },
    LdXInc { d: u8 },
    LdXDec { d: u8 },
    StZInc { r: u8 },
    StZDec { r: u8 },
    StYInc { r: u8 },
    StYDec { r: u8 },
    StX { r: u8 },
    StXInc { r: u8 },
    StXDec { r: u8 },
    LpmR0,
    LpmZ { d: u8 },
    LpmZInc { d: u8 },
    Spm,
    Pop { d: u8 },
    Push { r: u8 },
    Com { d: u8 },
    Neg { d: u8 },
    Swap { d: u8 },
    Inc { d: u8 },
    Asr { d: u8 },
    Lsr { d: u8 },
    Ror { d: u8 },
    Dec { d: u8 },
    Bset { s: u8 },
    Bclr { s: u8 },
    Ret,
    Reti,
    Sleep,
    Break,
    Wdr,
    Ijmp,
    Icall,
    Jmp { k: u32 },
    Call { k: u32 },
    Adiw { d: u8, k: u8 },
    Sbiw { d: u8, k: u8 },
    Cbi { a: u8, b: u8 },
    Sbic { a: u8, b: u8 },
    Sbi { a: u8, b: u8 },
    Sbis { a: u8, b: u8 },
    Mul { d: u8, r: u8 },
    In { d: u8, a: u8 },
    Out { a: u8, r: u8 },
    Rjmp { k: i16 },
    Rcall { k: i16 },
    Brbs { s: u8, k: i8 },
    Brbc { s: u8, k: i8 },
    Bld { d: u8, b: u8 },
    Bst { d: u8, b: u8 },
    Sbrc { r: u8, b: u8 },
    Sbrs { r: u8, b: u8 },
    Unknown(u16),
}

impl Op {
    /// Size in 16-bit words.
    pub fn words(&self) -> u32 {
        match self {
            Op::Lds { .. } | Op::Sts { .. } | Op::Jmp { .. } | Op::Call { .. } => 2,
            _ => 1,
        }
    }
}

#[inline]
fn d5(op: u16) -> u8 {
    ((op >> 4) & 0x1F) as u8
}
#[inline]
fn r5(op: u16) -> u8 {
    ((op & 0x0F) | ((op >> 5) & 0x10)) as u8
}
#[inline]
fn d4h(op: u16) -> u8 {
    16 + ((op >> 4) & 0x0F) as u8
}
#[inline]
fn k8(op: u16) -> u8 {
    (((op >> 4) & 0xF0) | (op & 0x0F)) as u8
}
#[inline]
fn q6(op: u16) -> u8 {
    ((op & 0x7) | ((op >> 7) & 0x18) | ((op >> 8) & 0x20)) as u8
}

/// Decode the instruction at `op` (with the following word `next` for 32-bit forms).
pub fn decode(op: u16, next: u16) -> Op {
    match op >> 12 {
        0x0 => match (op >> 10) & 0x3 {
            0 => match (op >> 8) & 0x3 {
                0 if op == 0 => Op::Nop,
                1 => Op::Movw { d: (((op >> 4) & 0xF) * 2) as u8, r: ((op & 0xF) * 2) as u8 },
                2 => Op::Muls { d: d4h(op), r: 16 + (op & 0xF) as u8 },
                3 => {
                    let d = 16 + ((op >> 4) & 0x7) as u8;
                    let r = 16 + (op & 0x7) as u8;
                    match ((op >> 7) & 1, (op >> 3) & 1) {
                        (0, 0) => Op::Mulsu { d, r },
                        (0, 1) => Op::Fmul { d, r },
                        (1, 0) => Op::Fmuls { d, r },
                        _ => Op::Fmulsu { d, r },
                    }
                }
                _ => Op::Unknown(op),
            },
            1 => Op::Cpc { d: d5(op), r: r5(op) },
            2 => Op::Sbc { d: d5(op), r: r5(op) },
            _ => Op::Add { d: d5(op), r: r5(op) },
        },
        0x1 => match (op >> 10) & 0x3 {
            0 => Op::Cpse { d: d5(op), r: r5(op) },
            1 => Op::Cp { d: d5(op), r: r5(op) },
            2 => Op::Sub { d: d5(op), r: r5(op) },
            _ => Op::Adc { d: d5(op), r: r5(op) },
        },
        0x2 => match (op >> 10) & 0x3 {
            0 => Op::And { d: d5(op), r: r5(op) },
            1 => Op::Eor { d: d5(op), r: r5(op) },
            2 => Op::Or { d: d5(op), r: r5(op) },
            _ => Op::Mov { d: d5(op), r: r5(op) },
        },
        0x3 => Op::Cpi { d: d4h(op), k: k8(op) },
        0x4 => Op::Sbci { d: d4h(op), k: k8(op) },
        0x5 => Op::Subi { d: d4h(op), k: k8(op) },
        0x6 => Op::Ori { d: d4h(op), k: k8(op) },
        0x7 => Op::Andi { d: d4h(op), k: k8(op) },
        0x8 | 0xA => {
            let q = q6(op);
            let reg = d5(op);
            let store = op & 0x0200 != 0;
            let y = op & 0x0008 != 0;
            match (store, y) {
                (false, true) => Op::LddY { d: reg, q },
                (false, false) => Op::LddZ { d: reg, q },
                (true, true) => Op::StdY { r: reg, q },
                (true, false) => Op::StdZ { r: reg, q },
            }
        }
        0x9 => decode_9(op, next),
        0xB => {
            let a = (((op >> 5) & 0x30) | (op & 0x0F)) as u8;
            if op & 0x0800 == 0 {
                Op::In { d: d5(op), a }
            } else {
                Op::Out { a, r: d5(op) }
            }
        }
        0xC => Op::Rjmp { k: sign_extend12(op) },
        0xD => Op::Rcall { k: sign_extend12(op) },
        0xE => Op::Ldi { d: d4h(op), k: k8(op) },
        _ => {
            // 0xF
            let k7 = (((op >> 3) & 0x7F) as i8) << 1 >> 1;
            let s = (op & 0x7) as u8;
            match (op >> 9) & 0x7 {
                0 | 1 => Op::Brbs { s, k: k7 },
                2 | 3 => Op::Brbc { s, k: k7 },
                4 => Op::Bld { d: d5(op), b: (op & 7) as u8 },
                5 => Op::Bst { d: d5(op), b: (op & 7) as u8 },
                6 => Op::Sbrc { r: d5(op), b: (op & 7) as u8 },
                _ => Op::Sbrs { r: d5(op), b: (op & 7) as u8 },
            }
        }
    }
}

fn sign_extend12(op: u16) -> i16 {
    (((op & 0x0FFF) << 4) as i16) >> 4
}

fn decode_9(op: u16, next: u16) -> Op {
    let d = d5(op);
    match (op >> 9) & 0x7 {
        0 => match op & 0xF {
            0x0 => Op::Lds { d, k: next },
            0x1 => Op::LdZInc { d },
            0x2 => Op::LdZDec { d },
            0x4 | 0x6 => Op::LpmZ { d },
            0x5 | 0x7 => Op::LpmZInc { d },
            0x9 => Op::LdYInc { d },
            0xA => Op::LdYDec { d },
            0xC => Op::LdX { d },
            0xD => Op::LdXInc { d },
            0xE => Op::LdXDec { d },
            0xF => Op::Pop { d },
            _ => Op::Unknown(op),
        },
        1 => match op & 0xF {
            0x0 => Op::Sts { r: d, k: next },
            0x1 => Op::StZInc { r: d },
            0x2 => Op::StZDec { r: d },
            0x9 => Op::StYInc { r: d },
            0xA => Op::StYDec { r: d },
            0xC => Op::StX { r: d },
            0xD => Op::StXInc { r: d },
            0xE => Op::StXDec { r: d },
            0xF => Op::Push { r: d },
            _ => Op::Unknown(op),
        },
        2 => match op & 0xF {
            0x0 => Op::Com { d },
            0x1 => Op::Neg { d },
            0x2 => Op::Swap { d },
            0x3 => Op::Inc { d },
            0x5 => Op::Asr { d },
            0x6 => Op::Lsr { d },
            0x7 => Op::Ror { d },
            0xA => Op::Dec { d },
            0x8 => {
                if op & 0x0100 == 0 {
                    let s = ((op >> 4) & 0x7) as u8;
                    if op & 0x0080 == 0 {
                        Op::Bset { s }
                    } else {
                        Op::Bclr { s }
                    }
                } else {
                    match op {
                        0x9508 => Op::Ret,
                        0x9518 => Op::Reti,
                        0x9588 => Op::Sleep,
                        0x9598 => Op::Break,
                        0x95A8 => Op::Wdr,
                        0x95C8 | 0x95D8 => Op::LpmR0,
                        0x95E8 | 0x95F8 => Op::Spm,
                        _ => Op::Unknown(op),
                    }
                }
            }
            0x9 => match op {
                0x9409 | 0x9419 => Op::Ijmp,
                0x9509 | 0x9519 => Op::Icall,
                _ => Op::Unknown(op),
            },
            0xC | 0xD => Op::Jmp { k: ((((op >> 3) & 0x3E) | (op & 1)) as u32) << 16 | next as u32 },
            0xE | 0xF => Op::Call { k: ((((op >> 3) & 0x3E) | (op & 1)) as u32) << 16 | next as u32 },
            0xB => Op::Unknown(op),
            _ => Op::Unknown(op),
        },
        3 => {
            let dd = 24 + (((op >> 4) & 0x3) * 2) as u8;
            let k = (((op >> 2) & 0x30) | (op & 0xF)) as u8;
            if op & 0x0100 == 0 {
                Op::Adiw { d: dd, k }
            } else {
                Op::Sbiw { d: dd, k }
            }
        }
        4 | 5 => {
            let a = ((op >> 3) & 0x1F) as u8;
            let b = (op & 7) as u8;
            match (op >> 8) & 0x3 {
                0 => Op::Cbi { a, b },
                1 => Op::Sbic { a, b },
                2 => Op::Sbi { a, b },
                _ => Op::Sbis { a, b },
            }
        }
        _ => Op::Mul { d, r: r5(op) },
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn decodes_samples() {
        assert_eq!(decode(0xE0F0, 0), Op::Ldi { d: 31, k: 0 });
        assert_eq!(decode(0x0C94, 0x0034), Op::Add { d: 9, r: 4 });
        assert_eq!(decode(0x940C, 0x0034), Op::Jmp { k: 0x34 });
        assert_eq!(decode(0x940E, 0x0100), Op::Call { k: 0x100 });
        assert_eq!(decode(0xCFFF, 0), Op::Rjmp { k: -1 });
        assert_eq!(decode(0x9508, 0), Op::Ret);
        assert_eq!(decode(0xF7F1, 0), Op::Brbc { s: 1, k: -2 });
        assert_eq!(decode(0x9A25, 0), Op::Sbi { a: 4, b: 5 });
        assert_eq!(decode(0x8180, 0), Op::LddZ { d: 24, q: 0 });
        assert_eq!(decode(0x8189, 0), Op::LddY { d: 24, q: 1 });
        assert_eq!(decode(0x9701, 0), Op::Sbiw { d: 24, k: 1 });
        assert_eq!(decode(0xB78F, 0), Op::In { d: 24, a: 0x3F });
        assert_eq!(decode(0x01CF, 0), Op::Movw { d: 24, r: 30 });
        assert_eq!(decode(0x9F23, 0), Op::Mul { d: 18, r: 19 });
    }
}
