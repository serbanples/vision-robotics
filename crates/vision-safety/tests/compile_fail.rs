//! The type-state at compile time: each case in `tests/ui/` must fail to compile, with the error committed next to it.

#[test]
fn type_state() {
    let t = trybuild::TestCases::new();
    t.compile_fail("tests/ui/*.rs");
}
