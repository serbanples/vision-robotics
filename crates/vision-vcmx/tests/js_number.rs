//! `js_number` against JavaScript's `Number()`, and `decode_uri_component` against `decodeURIComponent`. The expected
//! values were printed by Node 22.18.0 (`Number(s).toString()`, NaN and infinities named).

use vision_vcmx::{decode_uri_component, js_number};

const CASES: &[(&str, &str)] = &[
    ("0", "0"),
    ("1", "1"),
    ("-1", "-1"),
    ("+1", "1"),
    ("1.5", "1.5"),
    ("-1.5", "-1.5"),
    ("1.", "1"),
    (".5", "0.5"),
    ("-.5", "-0.5"),
    ("+.5", "0.5"),
    ("1e5", "100000"),
    ("1E5", "100000"),
    ("1e+5", "100000"),
    ("1e-5", "0.00001"),
    ("1.5e3", "1500"),
    (".5e1", "5"),
    ("1.e2", "100"),
    ("0x10", "16"),
    ("0X1f", "31"),
    ("0xff", "255"),
    ("0o17", "15"),
    ("0O17", "15"),
    ("0b101", "5"),
    ("0B11", "3"),
    ("-0x10", "NaN"),
    ("+0x10", "NaN"),
    ("0x", "NaN"),
    ("0b2", "NaN"),
    ("0o8", "NaN"),
    ("  42  ", "42"),
    ("\t\n7\r\n", "7"),
    ("\u{a0}42\u{3000}", "42"),
    ("\u{feff}3", "3"),
    ("\u{85} 3", "NaN"),
    (" ", "0"),
    ("", "0"),
    ("inf", "NaN"),
    ("nan", "NaN"),
    ("NaN", "NaN"),
    ("Infinity", "inf"),
    ("-Infinity", "-inf"),
    ("+Infinity", "inf"),
    ("infinity", "NaN"),
    ("1_000", "NaN"),
    ("1,5", "NaN"),
    ("1e", "NaN"),
    ("e5", "NaN"),
    ("--1", "NaN"),
    ("1 2", "NaN"),
    ("00012", "12"),
    ("-0", "-0"),
    ("0.1", "0.1"),
    ("0.30000000000000004", "0.30000000000000004"),
    ("123456789012345678901234567890", "1.2345678901234568e+29"),
    ("1e400", "inf"),
    ("-1e400", "-inf"),
    ("1e-400", "0"),
    ("4.9e-324", "5e-324"),
    ("2.4703282292062328e-324", "5e-324"),
    ("0x1fffffffffffff", "9007199254740991"),
    ("0x20000000000001", "9007199254740992"),
    ("0x20000000000003", "9007199254740996"),
    ("0xfffffffffffffffffffffffffffffffffffffff", "9.134385233318143e+46"),
    ("9007199254740993", "9007199254740992"),
    ("1.7976931348623157e308", "1.7976931348623157e+308"),
    ("1.7976931348623159e308", "inf"),
    ("3.14159265358979323846264338327950288", "3.141592653589793"),
];

#[test]
fn matches_javascripts_number() {
    let mut wrong = Vec::new();
    for &(input, node) in CASES {
        let got = js_number(input);
        let ok = match node {
            "NaN" => got.is_nan(),
            "inf" => got == f64::INFINITY,
            "-inf" => got == f64::NEG_INFINITY,
            "-0" => got == 0.0 && got.is_sign_negative(),
            n => got.to_bits() == n.parse::<f64>().unwrap().to_bits(),
        };
        if !ok {
            wrong.push(format!("Number({input:?}): Node gives {node}, js_number {got:?}"));
        }
    }
    assert!(wrong.is_empty(), "{} of {} cases differ:\n{}", wrong.len(), CASES.len(), wrong.join("\n"));
}

#[test]
fn decodes_like_decode_uri_component() {
    assert_eq!(decode_uri_component("UR5e.vcmx").as_deref(), Some("UR5e.vcmx"));
    assert_eq!(decode_uri_component("Block%20Geo.vcmx").as_deref(), Some("Block Geo.vcmx"));
    // Reserved characters are decoded too, unlike `decodeURI`.
    assert_eq!(decode_uri_component("a%2Fb%23c%3F").as_deref(), Some("a/b#c?"));
    assert_eq!(decode_uri_component("caf%C3%A9").as_deref(), Some("café"));
    assert_eq!(decode_uri_component("café").as_deref(), Some("café"));
    // Each of these throws a URIError in JavaScript.
    for bad in ["%", "%2", "%zz", "%+1", "%C3", "%C3%28", "%ED%A0%80", "%C0%AF"] {
        assert_eq!(decode_uri_component(bad), None, "{bad} should be malformed");
    }
}
