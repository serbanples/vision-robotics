//! The `.rsc` parser: one case per syntax form, each error with its line, and property tests that printing and parsing
//! round-trip and that no input makes it panic.

use proptest::prelude::*;
use vision_vcmx::rsc::{MAX_DEPTH, Record, RscError, parse, print};

fn rec(key: &str, values: &[&str], line: u32, children: Vec<Record>) -> Record {
    Record { key: key.to_owned(), values: values.iter().map(|v| v.to_string()).collect(), children, line }
}

fn top(source: &str) -> Vec<Record> {
    parse(source).unwrap_or_else(|e| panic!("{source:?} should parse: {e}")).children
}

// --- syntax forms ---

#[test]
fn nesting_with_the_brace_on_the_next_line() {
    let parsed = top("Node \"rSimGroup\"\n{\nName \"a\"\nNode x\n{\nId 3\n}\n}\nAfter\n");
    let inner = rec("Node", &["x"], 4, vec![rec("Id", &["3"], 6, vec![])]);
    let expected =
        vec![rec("Node", &["rSimGroup"], 1, vec![rec("Name", &["a"], 3, vec![]), inner]), rec("After", &[], 9, vec![])];
    assert_eq!(parsed, expected);
}

#[test]
fn a_brace_on_the_same_line_ends_the_record_there() {
    assert_eq!(top("A 1 { B 2 }"), vec![rec("A", &["1"], 1, vec![rec("B", &["2"], 1, vec![])])]);
}

#[test]
fn keys_with_none_one_or_several_values() {
    assert_eq!(
        top("Bare\nOne 1\nMany 1 2.5 x\n"),
        vec![rec("Bare", &[], 1, vec![]), rec("One", &["1"], 2, vec![]), rec("Many", &["1", "2.5", "x"], 3, vec![])]
    );
}

#[test]
fn numbers_stay_text() {
    assert_eq!(top("Location 1 0 0 0 0 1 0 0 0 0 1 0 1000 200 700 1\n")[0].values.len(), 16);
    assert_eq!(top("V 0x10 1e3\n")[0].values, ["0x10", "1e3"]);
}

#[test]
fn quoted_strings_take_each_escape() {
    let parsed = top(r#"K "q\"q" "b\\s" "n\nr\rt\t" "u\x" """#);
    assert_eq!(parsed[0].values, ["q\"q", "b\\s", "n\nr\rt\t", "u\\x", ""]);
}

#[test]
fn quoted_braces_and_spaces_are_text() {
    let parsed = top("Name \"a {quoted} name\"\n");
    assert_eq!(parsed[0].values, ["a {quoted} name"]);
    assert!(parsed[0].children.is_empty());
}

#[test]
fn a_backslash_before_a_line_break_joins_the_lines() {
    // miercuri's own parser test: wrapped resource identifiers are joined.
    let parsed = top("Node rSimResource\n{\nName \"a {quoted} name\"\nUri \"vcid:abc\\\ndef#mesh\"\n}\n");
    assert_eq!(parsed[0].value("Name"), Some("a {quoted} name"));
    assert_eq!(parsed[0].value("Uri"), Some("vcid:abcdef#mesh"));
    assert_eq!(top("U \"ab\\\r\ncd\"\n")[0].values, ["abcd"]);
}

#[test]
fn a_backslash_before_a_lone_cr_is_kept() {
    assert_eq!(top("U \"a\\\rb\"\n")[0].values, ["a\\\rb"]);
}

#[test]
fn adjacent_quoted_and_bare_text_is_one_token() {
    assert_eq!(top("K ab\"c d\"e\n")[0].values, ["abc de"]);
}

#[test]
fn crlf_line_ends() {
    assert_eq!(top("A 1\r\nB 2\r\n"), vec![rec("A", &["1"], 1, vec![]), rec("B", &["2"], 2, vec![])]);
}

#[test]
fn a_record_spanning_lines_has_its_last_line() {
    let parsed = top("A \"x\ny\nz\"\nB\nC \"p\\\nq\"\nD\n");
    assert_eq!(
        parsed.iter().map(|r| (r.key.as_str(), r.line)).collect::<Vec<_>>(),
        [("A", 3), ("B", 4), ("C", 6), ("D", 7)]
    );
}

#[test]
fn a_later_brace_reopens_the_last_record() {
    let parsed = top("A\n{\nB\n}\n{\nC\n}\n");
    assert_eq!(parsed, vec![rec("A", &[], 1, vec![rec("B", &[], 3, vec![]), rec("C", &[], 6, vec![])])]);
}

#[test]
fn javascript_white_space_separates_tokens() {
    assert_eq!(top("A\u{a0}b\u{3000}c\u{feff}d\n")[0].values, ["b", "c", "d"]);
    // U+0085 is white space to Rust but not to JavaScript's `\s`.
    assert_eq!(top("A\u{85}b\n")[0].key, "A\u{85}b");
}

#[test]
fn walk_visits_parents_before_children() {
    let root = parse("A\n{\nB\n{\nC\n}\nD\n}\nE\n").unwrap();
    let keys: Vec<&str> = root.walk().map(|r| r.key.as_str()).collect();
    assert_eq!(keys, ["$root", "A", "B", "C", "D", "E"]);
}

// --- errors ---

#[test]
fn a_block_with_no_record_before_it() {
    assert_eq!(parse("\n{\n"), Err(RscError::UnownedBlock { line: 2 }));
    assert_eq!(parse("A\n{\n{\n"), Err(RscError::UnownedBlock { line: 3 }));
}

#[test]
fn an_extra_closing_brace() {
    let err = parse("A\n{\n}\n}\n").unwrap_err();
    assert_eq!(err, RscError::UnexpectedClose { line: 4 });
    assert!(err.to_string().contains("line 4 has a `}` with no open block"), "{err}");
}

#[test]
fn an_unclosed_string_or_block() {
    assert_eq!(parse("A \"open\nB\n"), Err(RscError::Unclosed { line: 3 }));
    assert_eq!(parse("Node x {"), Err(RscError::Unclosed { line: 1 }));
    assert_eq!(parse("A\n{\nB 1\n"), Err(RscError::Unclosed { line: 4 }));
}

#[test]
fn nesting_past_the_limit() {
    let at_limit = "A{".repeat(MAX_DEPTH) + &"}".repeat(MAX_DEPTH);
    assert!(parse(&at_limit).is_ok(), "{MAX_DEPTH} levels are allowed");
    let past = "A\n{\n".repeat(MAX_DEPTH + 1);
    assert_eq!(parse(&past), Err(RscError::TooDeep { line: 2 * MAX_DEPTH as u32 + 2 }));
    // Far deeper input is refused the same way, without exhausting the stack.
    assert!(matches!(parse(&"A{".repeat(1_000_000)), Err(RscError::TooDeep { .. })));
}

// --- properties ---

fn token() -> impl Strategy<Value = String> {
    prop_oneof![
        "[A-Za-z0-9_.:#-]{1,8}",
        proptest::string::string_regex("[ -~\\t\\n\\r{}\"\\\\\u{a0}\u{85}\u{feff}é漢]{0,12}").unwrap(),
    ]
}

fn tree() -> impl Strategy<Value = Record> {
    let leaf = (token(), proptest::collection::vec(token(), 0..4)).prop_map(|(key, values)| Record {
        key,
        values,
        children: Vec::new(),
        line: 0,
    });
    leaf.prop_recursive(6, 64, 5, |inner| {
        (token(), proptest::collection::vec(token(), 0..3), proptest::collection::vec(inner, 0..5))
            .prop_map(|(key, values, children)| Record { key, values, children, line: 0 })
    })
}

fn without_lines(mut r: Record) -> Record {
    r.line = 0;
    r.children = r.children.into_iter().map(without_lines).collect();
    r
}

fn cases() -> u32 {
    std::env::var("PROPTEST_CASES").ok().and_then(|v| v.parse().ok()).unwrap_or(2_000)
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(cases()))]

    #[test]
    fn print_then_parse_gives_the_tree_back(children in proptest::collection::vec(tree(), 0..6)) {
        let root = Record { key: "$root".to_owned(), children, ..Record::default() };
        let text = print(&root);
        let parsed = parse(&text).map_err(|e| TestCaseError::fail(format!("{e} in {text:?}")))?;
        prop_assert_eq!(without_lines(parsed), root);
    }

    #[test]
    fn random_bytes_never_panic(bytes in proptest::collection::vec(any::<u8>(), 0..512)) {
        let _ = parse(&String::from_utf8_lossy(&bytes));
    }

    #[test]
    fn random_syntax_never_panics(text in "[A-Za-z0-9 {}\"\\\\\n\r\t]{0,256}") {
        if let Ok(root) = parse(&text) {
            // Whatever parses prints and parses back to itself.
            let again = parse(&print(&root)).map_err(|e| TestCaseError::fail(e.to_string()))?;
            prop_assert_eq!(without_lines(again), without_lines(root));
        }
    }
}
