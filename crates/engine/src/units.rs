//! Parsing and formatting of engineering values with SI prefixes ("4k7", "10u", "2.2MEG").

/// Parse a value written in SPICE / electronics notation.
///
/// Supports SI suffixes (`f p n u µ m k MEG/M G T`), the "4k7" infix style, and trailing
/// unit letters which are ignored (`10uF`, `4.7kOhm`). SPICE semantics are used for `m`
/// (milli) and `MEG` (mega); a bare upper-case `M` after a number is treated as mega
/// because that is what humans mean in a GUI ("1M resistor").
pub fn parse_value(text: &str) -> Option<f64> {
    let s = text.trim();
    if s.is_empty() {
        return None;
    }
    // "4k7" style: digit, prefix letter, digits.
    let chars: Vec<char> = s.chars().collect();
    for (i, &c) in chars.iter().enumerate() {
        if i > 0 && i + 1 < chars.len() && chars[i - 1].is_ascii_digit() && chars[i + 1].is_ascii_digit() {
            if let Some(mult) = prefix_multiplier_char(c) {
                if c != 'e' && c != 'E' {
                    let int_part: String = chars[..i].iter().collect();
                    let frac_part: String = chars[i + 1..].iter().take_while(|c| c.is_ascii_digit()).collect();
                    let v: f64 = format!("{int_part}.{frac_part}").parse().ok()?;
                    return Some(v * mult);
                }
            }
        }
    }
    // Leading numeric part.
    let mut end = 0;
    let bytes = s.as_bytes();
    let mut seen_e = false;
    while end < bytes.len() {
        let c = bytes[end] as char;
        let ok = c.is_ascii_digit()
            || c == '.'
            || ((c == '-' || c == '+') && (end == 0 || matches!(bytes[end - 1] as char, 'e' | 'E')))
            || ((c == 'e' || c == 'E')
                && !seen_e
                && end + 1 < bytes.len()
                && ((bytes[end + 1] as char).is_ascii_digit() || matches!(bytes[end + 1] as char, '-' | '+')));
        if !ok {
            break;
        }
        if c == 'e' || c == 'E' {
            seen_e = true;
        }
        end += 1;
    }
    let number: f64 = s[..end].parse().ok()?;
    let rest = &s[end..];
    let lower = rest.to_ascii_lowercase();
    let mult = if lower.starts_with("meg") {
        1e6
    } else if lower.starts_with("mil") {
        25.4e-6
    } else if let Some(c) = rest.chars().next() {
        if c == 'M' && !lower.starts_with("ms") {
            1e6
        } else {
            prefix_multiplier_char(c).unwrap_or(1.0)
        }
    } else {
        1.0
    };
    Some(number * mult)
}

fn prefix_multiplier_char(c: char) -> Option<f64> {
    Some(match c {
        'f' | 'F' => 1e-15,
        'p' | 'P' => 1e-12,
        'n' | 'N' => 1e-9,
        'u' | 'U' | 'µ' => 1e-6,
        'm' => 1e-3,
        'k' | 'K' => 1e3,
        'M' => 1e6,
        'g' | 'G' => 1e9,
        't' | 'T' => 1e12,
        'R' | 'r' => 1.0,
        _ => return None,
    })
}

/// Format a value with an SI prefix and unit, e.g. `format_si(4700.0, "Ω") == "4.7 kΩ"`.
pub fn format_si(value: f64, unit: &str) -> String {
    if value == 0.0 || !value.is_finite() {
        return format!("{value} {unit}").trim_end().to_string();
    }
    const PREFIXES: [(f64, &str); 11] = [
        (1e12, "T"),
        (1e9, "G"),
        (1e6, "M"),
        (1e3, "k"),
        (1.0, ""),
        (1e-3, "m"),
        (1e-6, "µ"),
        (1e-9, "n"),
        (1e-12, "p"),
        (1e-15, "f"),
        (1e-18, "a"),
    ];
    let abs = value.abs();
    let (scale, prefix) = PREFIXES
        .iter()
        .copied()
        .find(|(s, _)| abs >= *s * 0.9995)
        .unwrap_or((1e-18, "a"));
    let scaled = value / scale;
    let digits = if scaled.abs() >= 100.0 {
        0
    } else if scaled.abs() >= 10.0 {
        1
    } else {
        2
    };
    let mut text = format!("{scaled:.digits$}");
    if text.contains('.') {
        while text.ends_with('0') {
            text.pop();
        }
        if text.ends_with('.') {
            text.pop();
        }
    }
    format!("{text} {prefix}{unit}")
}

/// Standard IEC 60063 preferred number series.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, serde::Serialize, serde::Deserialize)]
pub enum ESeries {
    E6,
    E12,
    E24,
    E96,
}

impl ESeries {
    pub fn mantissas(self) -> &'static [f64] {
        match self {
            ESeries::E6 => &[1.0, 1.5, 2.2, 3.3, 4.7, 6.8],
            ESeries::E12 => &[1.0, 1.2, 1.5, 1.8, 2.2, 2.7, 3.3, 3.9, 4.7, 5.6, 6.8, 8.2],
            ESeries::E24 => &[
                1.0, 1.1, 1.2, 1.3, 1.5, 1.6, 1.8, 2.0, 2.2, 2.4, 2.7, 3.0, 3.3, 3.6, 3.9, 4.3, 4.7, 5.1, 5.6, 6.2,
                6.8, 7.5, 8.2, 9.1,
            ],
            ESeries::E96 => &[
                1.00, 1.02, 1.05, 1.07, 1.10, 1.13, 1.15, 1.18, 1.21, 1.24, 1.27, 1.30, 1.33, 1.37, 1.40, 1.43, 1.47,
                1.50, 1.54, 1.58, 1.62, 1.65, 1.69, 1.74, 1.78, 1.82, 1.87, 1.91, 1.96, 2.00, 2.05, 2.10, 2.15, 2.21,
                2.26, 2.32, 2.37, 2.43, 2.49, 2.55, 2.61, 2.67, 2.74, 2.80, 2.87, 2.94, 3.01, 3.09, 3.16, 3.24, 3.32,
                3.40, 3.48, 3.57, 3.65, 3.74, 3.83, 3.92, 4.02, 4.12, 4.22, 4.32, 4.42, 4.53, 4.64, 4.75, 4.87, 4.99,
                5.11, 5.23, 5.36, 5.49, 5.62, 5.76, 5.90, 6.04, 6.19, 6.34, 6.49, 6.65, 6.81, 6.98, 7.15, 7.32, 7.50,
                7.68, 7.87, 8.06, 8.25, 8.45, 8.66, 8.87, 9.09, 9.31, 9.53, 9.76,
            ],
        }
    }

    /// Snap a value to the nearest member of the series (log distance).
    pub fn nearest(self, value: f64) -> f64 {
        if value <= 0.0 {
            return value;
        }
        let decade = value.log10().floor();
        let base = 10f64.powf(decade);
        let mut best = value;
        let mut best_err = f64::INFINITY;
        for d in [-1.0, 0.0, 1.0] {
            for m in self.mantissas() {
                let candidate = m * base * 10f64.powf(d);
                let err = (candidate.ln() - value.ln()).abs();
                if err < best_err {
                    best_err = err;
                    best = candidate;
                }
            }
        }
        // Round away floating noise (e.g. 4.7000000001k).
        let mag = 10f64.powf(best.log10().floor() - 3.0);
        (best / mag).round() * mag
    }

    /// Next value up or down in the series.
    pub fn step(self, value: f64, up: bool) -> f64 {
        let current = self.nearest(value);
        let factor = if up { 1.0001 } else { 0.9999 };
        let probe = current * factor;
        let decade = probe.log10().floor();
        let base = 10f64.powf(decade);
        let mut candidates: Vec<f64> = Vec::new();
        for d in [-1.0, 0.0, 1.0] {
            for m in self.mantissas() {
                candidates.push(m * base * 10f64.powf(d));
            }
        }
        candidates.sort_by(|a, b| a.partial_cmp(b).unwrap());
        let next = if up {
            candidates.into_iter().find(|c| *c > current * 1.0001)
        } else {
            candidates.into_iter().rev().find(|c| *c < current * 0.9999)
        };
        self.nearest(next.unwrap_or(current))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_common_notations() {
        let close = |a: Option<f64>, b: f64| (a.unwrap() - b).abs() <= b.abs() * 1e-9;
        assert!(close(parse_value("4k7"), 4700.0));
        assert!(close(parse_value("10u"), 10e-6));
        assert!(close(parse_value("10uF"), 10e-6));
        assert!(close(parse_value("2.2MEG"), 2.2e6));
        assert!(close(parse_value("1M"), 1e6));
        assert!(close(parse_value("5m"), 5e-3));
        assert!(close(parse_value("1e-3"), 1e-3));
        assert!(close(parse_value("100"), 100.0));
        assert!(close(parse_value("0R22"), 0.22));
        assert!(close(parse_value("-5"), -5.0));
    }

    #[test]
    fn formats_values() {
        assert_eq!(format_si(4700.0, "Ω"), "4.7 kΩ");
        assert_eq!(format_si(0.02, "A"), "20 mA");
        assert_eq!(format_si(1e-7, "F"), "100 nF");
    }

    #[test]
    fn e_series() {
        assert!((ESeries::E12.nearest(4600.0) - 4700.0).abs() < 1e-6);
        assert!((ESeries::E12.step(4700.0, true) - 5600.0).abs() < 1e-6);
        assert!((ESeries::E12.step(1000.0, false) - 820.0).abs() < 1e-6);
    }
}
