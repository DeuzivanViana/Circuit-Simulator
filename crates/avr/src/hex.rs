//! Intel HEX loader.

#[derive(Debug, Clone, PartialEq)]
pub struct HexError {
    pub line: usize,
    pub message: String,
}

impl std::fmt::Display for HexError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "HEX line {}: {}", self.line, self.message)
    }
}

impl std::error::Error for HexError {}

/// Parse Intel HEX text into a flat byte image (unprogrammed bytes are 0xFF).
pub fn parse_hex(text: &str) -> Result<Vec<u8>, HexError> {
    let mut image: Vec<u8> = Vec::new();
    let mut base: u32 = 0;
    for (i, raw) in text.lines().enumerate() {
        let line = raw.trim();
        if line.is_empty() {
            continue;
        }
        let err = |m: &str| HexError { line: i + 1, message: m.to_string() };
        let body = line.strip_prefix(':').ok_or_else(|| err("missing ':'"))?;
        if body.len() < 10 || body.len() % 2 != 0 {
            return Err(err("bad record length"));
        }
        let bytes: Vec<u8> = (0..body.len() / 2)
            .map(|k| u8::from_str_radix(&body[2 * k..2 * k + 2], 16))
            .collect::<Result<_, _>>()
            .map_err(|_| err("invalid hex digit"))?;
        let count = bytes[0] as usize;
        if bytes.len() != count + 5 {
            return Err(err("byte count mismatch"));
        }
        let sum: u8 = bytes.iter().fold(0u8, |a, b| a.wrapping_add(*b));
        if sum != 0 {
            return Err(err("checksum mismatch"));
        }
        let addr = u32::from(u16::from_be_bytes([bytes[1], bytes[2]]));
        let kind = bytes[3];
        let data = &bytes[4..4 + count];
        match kind {
            0x00 => {
                let start = (base + addr) as usize;
                if image.len() < start + count {
                    image.resize(start + count, 0xFF);
                }
                image[start..start + count].copy_from_slice(data);
            }
            0x01 => break,
            0x02 => base = u32::from(u16::from_be_bytes([data[0], data[1]])) << 4,
            0x04 => base = u32::from(u16::from_be_bytes([data[0], data[1]])) << 16,
            0x03 | 0x05 => {}
            _ => return Err(err("unknown record type")),
        }
    }
    Ok(image)
}

#[cfg(test)]
mod tests {
    #[test]
    fn parses_simple() {
        let img = super::parse_hex(":100000000C9434000C943E000C943E000C943E0082\n:00000001FF\n").unwrap();
        assert_eq!(img.len(), 16);
        assert_eq!(&img[..4], &[0x0C, 0x94, 0x34, 0x00]);
    }
}
