//! The two JavaScript conversions miercuri's importer relied on, reproduced exactly so the layout matches megatron's
//! manifest: `Number(string)` and `decodeURIComponent`.

use crate::rsc::js_space;

/// `Number(s)` for a string, as ECMAScript defines it (`StringToNumber`): white space around it is ignored, an empty
/// or all-space string is 0, `Infinity` with an optional sign, a decimal with an optional sign, fraction and exponent
/// (`1.`, `.5`, `1e5`), or an unsigned `0x`, `0o` or `0b` integer. Anything else is NaN. Unlike Rust's `f64` parsing,
/// `inf`, `nan` and `1_000` are NaN, and hex is a number.
pub fn js_number(s: &str) -> f64 {
    let s = s.trim_matches(js_space);
    if s.is_empty() {
        return 0.0;
    }
    let (negative, unsigned) = match s.as_bytes().first() {
        Some(b'-') => (true, s.get(1..).unwrap_or("")),
        Some(b'+') => (false, s.get(1..).unwrap_or("")),
        _ => (false, s),
    };
    if unsigned == "Infinity" {
        return if negative { f64::NEG_INFINITY } else { f64::INFINITY };
    }
    if unsigned.len() == s.len() {
        let radix = match s.get(..2) {
            Some("0x" | "0X") => Some(4),
            Some("0o" | "0O") => Some(3),
            Some("0b" | "0B") => Some(1),
            _ => None,
        };
        if let Some(bits) = radix {
            return power_of_two_radix(s.get(2..).unwrap_or(""), bits);
        }
    }
    decimal(unsigned).map_or(f64::NAN, |v| if negative { -v } else { v })
}

/// An unsigned decimal literal: `digits [. digits?]` or `. digits`, then an optional exponent; correctly rounded.
fn decimal(s: &str) -> Option<f64> {
    let b = s.as_bytes();
    let digits = |from: usize| b.get(from..).map_or(0, |r| r.iter().take_while(|c| c.is_ascii_digit()).count());
    let int_len = digits(0);
    let mut at = int_len;
    let mut frac_len = 0;
    if b.get(at) == Some(&b'.') {
        frac_len = digits(at + 1);
        at += 1 + frac_len;
    }
    if int_len == 0 && frac_len == 0 {
        return None;
    }
    let mut exp = "0";
    if matches!(b.get(at), Some(b'e' | b'E')) {
        let sign = usize::from(matches!(b.get(at + 1), Some(b'+' | b'-')));
        let exp_len = digits(at + 1 + sign);
        if exp_len == 0 {
            return None;
        }
        exp = s.get(at + 1..at + 1 + sign + exp_len)?;
        at += 1 + sign + exp_len;
    }
    if at != b.len() {
        return None;
    }
    let int = s.get(..int_len)?;
    let frac = if frac_len > 0 { s.get(int_len + 1..int_len + 1 + frac_len)? } else { "0" };
    let int = if int.is_empty() { "0" } else { int };
    format!("{int}.{frac}e{exp}").parse::<f64>().ok()
}

/// An integer in base 2^`bits`, rounded to nearest, ties to even, as V8 does for these bases.
fn power_of_two_radix(digits: &str, bits: u32) -> f64 {
    if digits.is_empty() {
        return f64::NAN;
    }
    let mut value: u128 = 0;
    let mut dropped_bits: i32 = 0;
    let mut sticky = false;
    for c in digits.chars() {
        let Some(d) = c.to_digit(1 << bits) else { return f64::NAN };
        if value >> (128 - bits) == 0 {
            value = (value << bits) | u128::from(d);
        } else {
            sticky |= d != 0;
            dropped_bits += bits as i32;
        }
    }
    // The kept bits number at least 125, so the lowest is far below f64's 53: setting it records any dropped digit
    // without changing the rounding otherwise.
    let kept = (value | u128::from(sticky)) as f64;
    kept * 2f64.powi(dropped_bits)
}

/// `decodeURIComponent(s)`: every `%XX` becomes its byte, and the bytes must be UTF-8. `None` where JavaScript throws
/// a `URIError`.
pub fn decode_uri_component(s: &str) -> Option<String> {
    let mut bytes = Vec::with_capacity(s.len());
    let mut chars = s.char_indices();
    while let Some((i, c)) = chars.next() {
        if c == '%' {
            let hex = s.get(i + 1..i + 3)?;
            bytes.push(u8::from_str_radix(hex, 16).ok().filter(|_| hex.bytes().all(|b| b.is_ascii_hexdigit()))?);
            chars.next();
            chars.next();
        } else {
            let mut buf = [0; 4];
            bytes.extend_from_slice(c.encode_utf8(&mut buf).as_bytes());
        }
    }
    String::from_utf8(bytes).ok()
}
