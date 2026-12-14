//! The repo policy rules: a good workspace passes, and each broken rule gives exactly one problem with its sentence.

mod common;

use std::fs;
use std::path::{Path, PathBuf};

use common::{GOOD_TOOLCHAIN, GOOD_WORKSPACE, assert_one, good_workspace, member, problems, remove, write};

fn workspace_with(root: &Path, from: &str, to: &str) {
    assert!(GOOD_WORKSPACE.contains(from), "`{from}` is not in the good workspace");
    write(root, "Cargo.toml", &GOOD_WORKSPACE.replace(from, to));
}

fn toolchain_with(root: &Path, from: &str, to: &str) {
    assert!(GOOD_TOOLCHAIN.contains(from), "`{from}` is not in the good toolchain");
    write(root, "rust-toolchain.toml", &GOOD_TOOLCHAIN.replace(from, to));
}

// --- good cases ---

#[test]
fn good_workspace_has_no_problems() {
    let dir = good_workspace();
    assert_eq!(problems(dir.path()), Vec::<String>::new());
}

#[test]
fn real_repository_has_no_problems() {
    let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).parent().unwrap().to_path_buf();
    assert_eq!(problems(&root), Vec::<String>::new());
}

#[test]
fn unsafe_code_forbid_as_a_table_is_accepted() {
    let dir = good_workspace();
    workspace_with(dir.path(), r#"unsafe_code = "forbid""#, r#"unsafe_code = { level = "forbid", priority = 0 }"#);
    assert_eq!(problems(dir.path()), Vec::<String>::new());
}

#[test]
fn allowlisted_crate_with_a_decision_record_may_opt_out_of_workspace_lints() {
    let dir = good_workspace();
    let root = dir.path();
    let allowlist = "\n[workspace.metadata.vision.unsafe-allowlist]\nffi-sys = \"docs/decisions/0099-ffi.md\"\n";
    write(root, "Cargo.toml", &format!("{GOOD_WORKSPACE}{allowlist}"));
    let record = "# 0099: FFI\n\n**Status:** accepted 2026-12-03\n\n## Context\n\n## Options\n\n## Decision\n\n## Consequences\n";
    write(root, "docs/decisions/0099-ffi.md", record);
    write(root, "docs/decisions/README.md", "# Decision records\n\n- [0099](0099-ffi.md)\n");
    write(root, "crates/ffi-sys/Cargo.toml", "[package]\nname = \"ffi-sys\"\nedition.workspace = true\n");
    assert_eq!(problems(root), Vec::<String>::new());
}

#[test]
fn claude_md_without_trailing_newline_is_accepted() {
    let dir = good_workspace();
    write(dir.path(), "CLAUDE.md", "@AGENTS.md");
    assert_eq!(problems(dir.path()), Vec::<String>::new());
}

#[test]
fn workspace_with_only_plain_path_members_is_accepted() {
    let dir = good_workspace();
    workspace_with(dir.path(), r#"["crates/*", "xtask"]"#, r#"["xtask"]"#);
    fs::remove_dir_all(dir.path().join("crates")).unwrap();
    assert_eq!(problems(dir.path()), Vec::<String>::new());
}

// --- rule 1: toolchain ---

#[test]
fn toolchain_missing() {
    let dir = good_workspace();
    remove(dir.path(), "rust-toolchain.toml");
    assert_one(
        dir.path(),
        "rust-toolchain.toml is missing, so nothing pins the Rust version. Add it with `channel = \"1.99.0\"` and \
         `components = [\"rustfmt\", \"clippy\"]` under `[toolchain]`.",
    );
}

#[test]
fn toolchain_not_1_99_0() {
    let dir = good_workspace();
    toolchain_with(dir.path(), "1.99.0", "1.90.0");
    assert_one(
        dir.path(),
        "rust-toolchain.toml sets `channel = \"1.90.0\"` under `[toolchain]`, but Vision builds with exactly Rust \
         1.99.0. Set `channel = \"1.99.0\"`.",
    );
}

#[test]
fn toolchain_without_channel() {
    let dir = good_workspace();
    toolchain_with(dir.path(), "channel = \"1.99.0\"\n", "");
    assert_one(
        dir.path(),
        "rust-toolchain.toml does not set `channel` under `[toolchain]`, but Vision builds with exactly Rust \
         1.99.0. Set `channel = \"1.99.0\"`.",
    );
}

#[test]
fn toolchain_missing_clippy() {
    let dir = good_workspace();
    toolchain_with(dir.path(), r#"["rustfmt", "clippy"]"#, r#"["rustfmt"]"#);
    assert_one(
        dir.path(),
        "rust-toolchain.toml does not list the `clippy` component, so `cargo xtask check` fails on a machine \
         without it. Add \"clippy\" to `components` under `[toolchain]`.",
    );
}

#[test]
fn toolchain_missing_rustfmt() {
    let dir = good_workspace();
    toolchain_with(dir.path(), r#"["rustfmt", "clippy"]"#, r#"["clippy"]"#);
    assert_one(
        dir.path(),
        "rust-toolchain.toml does not list the `rustfmt` component, so `cargo xtask check` fails on a machine \
         without it. Add \"rustfmt\" to `components` under `[toolchain]`.",
    );
}

#[test]
fn toolchain_not_valid_toml() {
    let dir = good_workspace();
    write(dir.path(), "rust-toolchain.toml", "[toolchain\n");
    let found = problems(dir.path());
    assert_eq!(found.len(), 1, "{found:?}");
    assert!(found[0].starts_with("rust-toolchain.toml is not valid TOML ("), "{found:?}");
    assert!(found[0].ends_with("), so its rules cannot be checked. Fix the syntax."), "{found:?}");
}

// --- rule 2: workspace settings ---

#[test]
fn unsafe_code_not_forbid() {
    let dir = good_workspace();
    workspace_with(dir.path(), r#"unsafe_code = "forbid""#, r#"unsafe_code = "deny""#);
    assert_one(
        dir.path(),
        "Cargo.toml sets `unsafe_code = \"deny\"` in `[workspace.lints.rust]`, but it must be \"forbid\" so that no \
         crate can allow `unsafe` code locally. Set `unsafe_code = \"forbid\"`.",
    );
}

#[test]
fn unsafe_code_not_set() {
    let dir = good_workspace();
    workspace_with(dir.path(), "unsafe_code = \"forbid\"\n", "");
    assert_one(
        dir.path(),
        "Cargo.toml does not set `unsafe_code` in `[workspace.lints.rust]`, but it must be \"forbid\" so that no \
         crate can allow `unsafe` code locally. Set `unsafe_code = \"forbid\"`.",
    );
}

#[test]
fn wrong_edition() {
    let dir = good_workspace();
    workspace_with(dir.path(), r#"edition = "2024""#, r#"edition = "2021""#);
    assert_one(
        dir.path(),
        "Cargo.toml sets `edition = \"2021\"` in `[workspace.package]`, but Vision uses edition 2024. Set \
         `edition = \"2024\"`.",
    );
}

#[test]
fn wrong_rust_version() {
    let dir = good_workspace();
    workspace_with(dir.path(), r#"rust-version = "1.99""#, r#"rust-version = "1.85""#);
    assert_one(
        dir.path(),
        "Cargo.toml sets `rust-version = \"1.85\"` in `[workspace.package]`, but it must match the pinned \
         toolchain. Set `rust-version = \"1.99\"`.",
    );
}

#[test]
fn workspace_manifest_missing() {
    let dir = good_workspace();
    remove(dir.path(), "Cargo.toml");
    assert_one(dir.path(), "Cargo.toml is missing, so there is no workspace to check. Restore it.");
}

#[test]
fn workspace_manifest_without_workspace_table() {
    let dir = good_workspace();
    write(dir.path(), "Cargo.toml", "[package]\nname = \"vision\"\n");
    assert_one(
        dir.path(),
        "Cargo.toml has no `[workspace]` table, so the crates share no settings. Restore the workspace definition.",
    );
}

#[test]
fn workspace_manifest_not_valid_toml() {
    let dir = good_workspace();
    write(dir.path(), "Cargo.toml", "[workspace\n");
    let found = problems(dir.path());
    assert_eq!(found.len(), 1, "{found:?}");
    assert!(found[0].starts_with("Cargo.toml is not valid TOML ("), "{found:?}");
}

#[test]
fn workspace_without_members() {
    let dir = good_workspace();
    workspace_with(dir.path(), "members = [\"crates/*\", \"xtask\"]\n", "");
    assert_one(
        dir.path(),
        "Cargo.toml has no `members` list in `[workspace]`, so the policy check cannot find the crates. Add \
         `members = [\"crates/*\", \"xtask\"]`.",
    );
}

#[test]
fn glob_member_pattern_whose_directory_does_not_exist() {
    let dir = good_workspace();
    fs::remove_dir_all(dir.path().join("crates")).unwrap();
    assert_one(
        dir.path(),
        "Cargo.toml lists the member pattern `crates/*`, but no crate directory matches it, and Cargo can read such \
         a pattern as a literal path and fail. Remove it until the first crate exists.",
    );
}

#[test]
fn glob_member_pattern_whose_directory_holds_no_crate() {
    let dir = good_workspace();
    fs::remove_dir_all(dir.path().join("crates/foo")).unwrap();
    write(dir.path(), "crates/.gitkeep", "");
    assert_one(
        dir.path(),
        "Cargo.toml lists the member pattern `crates/*`, but no crate directory matches it, and Cargo can read such \
         a pattern as a literal path and fail. Remove it until the first crate exists.",
    );
}

#[test]
fn member_that_is_not_a_string() {
    let dir = good_workspace();
    workspace_with(dir.path(), r#""xtask"]"#, "42]");
    fs::remove_dir_all(dir.path().join("xtask")).unwrap();
    assert_one(dir.path(), "Cargo.toml lists the member `42`, which is not a string. Use a path.");
}

#[test]
fn unsupported_member_pattern() {
    let dir = good_workspace();
    workspace_with(dir.path(), r#""crates/*""#, r#""crates/vision-*""#);
    assert_one(
        dir.path(),
        "Cargo.toml lists the member pattern `crates/vision-*`, which the policy check cannot expand: it supports \
         plain paths and `dir/*`. Use one of those.",
    );
}

// --- rule 3: member crates ---

#[test]
fn member_without_workspace_lints() {
    let dir = good_workspace();
    write(dir.path(), "crates/foo/Cargo.toml", "[package]\nname = \"foo\"\nedition.workspace = true\n");
    assert_one(
        dir.path(),
        "crates/foo/Cargo.toml has no `[lints] workspace = true`, so the workspace's `unsafe_code = \"forbid\"` \
         does not apply to it. Add that table.",
    );
}

#[test]
fn member_with_workspace_lints_false() {
    let dir = good_workspace();
    write(
        dir.path(),
        "xtask/Cargo.toml",
        &member("xtask").replace("[lints]\nworkspace = true", "[lints]\nworkspace = false"),
    );
    assert_one(
        dir.path(),
        "xtask/Cargo.toml has no `[lints] workspace = true`, so the workspace's `unsafe_code = \"forbid\"` does \
         not apply to it. Add that table.",
    );
}

#[test]
fn member_without_edition_workspace() {
    let dir = good_workspace();
    write(
        dir.path(),
        "crates/foo/Cargo.toml",
        &member("foo").replace("edition.workspace = true", "edition = \"2024\""),
    );
    assert_one(
        dir.path(),
        "crates/foo/Cargo.toml does not set `edition.workspace = true` under `[package]`, so its edition can drift \
         from the workspace's 2024. Set it.",
    );
}

#[test]
fn member_directory_without_manifest() {
    let dir = good_workspace();
    fs::create_dir_all(dir.path().join("crates/empty")).unwrap();
    assert_one(
        dir.path(),
        "Cargo.toml makes `crates/empty` a workspace member, but crates/empty/Cargo.toml does not exist. Add the \
         crate's manifest or remove the directory.",
    );
}

#[test]
fn member_manifest_not_valid_toml() {
    let dir = good_workspace();
    write(dir.path(), "crates/foo/Cargo.toml", "[package\n");
    let found = problems(dir.path());
    assert_eq!(found.len(), 1, "{found:?}");
    assert!(found[0].starts_with("crates/foo/Cargo.toml is not valid TOML ("), "{found:?}");
}

// --- rule 4: the unsafe allowlist ---

fn allowlisting(root: &Path, entry: &str) {
    let allowlist = format!("\n[workspace.metadata.vision.unsafe-allowlist]\n{entry}\n");
    write(root, "Cargo.toml", &format!("{GOOD_WORKSPACE}{allowlist}"));
    write(root, "crates/ffi-sys/Cargo.toml", "[package]\nname = \"ffi-sys\"\nedition.workspace = true\n");
}

#[test]
fn allowlisted_crate_whose_decision_record_is_missing() {
    let dir = good_workspace();
    allowlisting(dir.path(), r#"ffi-sys = "docs/decisions/0099-ffi.md""#);
    assert_one(
        dir.path(),
        "Cargo.toml allowlists `ffi-sys` for `unsafe`, but its decision record docs/decisions/0099-ffi.md does \
         not exist under docs/decisions/. Write the record or remove the entry.",
    );
}

#[test]
fn allowlisted_crate_whose_record_is_outside_the_decisions_folder() {
    let dir = good_workspace();
    allowlisting(dir.path(), r#"ffi-sys = "AGENTS.md""#);
    assert_one(
        dir.path(),
        "Cargo.toml allowlists `ffi-sys` for `unsafe`, but its decision record AGENTS.md does not exist under \
         docs/decisions/. Write the record or remove the entry.",
    );
}

#[test]
fn allowlist_entry_that_is_not_a_path() {
    let dir = good_workspace();
    allowlisting(dir.path(), "ffi-sys = true");
    assert_one(
        dir.path(),
        "Cargo.toml allowlists `ffi-sys` for `unsafe` with `true` instead of the path of a decision record. Write \
         `ffi-sys = \"docs/decisions/NNNN-title.md\"`.",
    );
}

#[test]
fn allowlist_that_is_not_a_table() {
    let dir = good_workspace();
    write(dir.path(), "Cargo.toml", &format!("{GOOD_WORKSPACE}\n[workspace.metadata.vision]\nunsafe-allowlist = []\n"));
    assert_one(
        dir.path(),
        "Cargo.toml's `workspace.metadata.vision.unsafe-allowlist` is not a table. Make it a table of \
         `crate-name = \"docs/decisions/NNNN-title.md\"` entries.",
    );
}

// --- rule 5: CLAUDE.md and AGENTS.md ---

#[test]
fn claude_md_with_other_content() {
    let dir = good_workspace();
    write(dir.path(), "CLAUDE.md", "@AGENTS.md\n\nAlso: be careful.\n");
    assert_one(
        dir.path(),
        "CLAUDE.md must contain exactly `@AGENTS.md`, so the rules live in one file. Move anything else into \
         AGENTS.md.",
    );
}

#[test]
fn claude_md_missing() {
    let dir = good_workspace();
    remove(dir.path(), "CLAUDE.md");
    assert_one(
        dir.path(),
        "CLAUDE.md is missing. Create it containing exactly `@AGENTS.md`, so Claude Code reads the same rules as \
         every other agent.",
    );
}

#[test]
fn agents_md_missing() {
    let dir = good_workspace();
    remove(dir.path(), "AGENTS.md");
    assert_one(dir.path(), "AGENTS.md is missing, so CLAUDE.md imports nothing. Restore it.");
}

// --- rule 6: no tests under src/ ---

const NO_TESTS_SENTENCE: &str = "but tests live in the crate's `tests/` directory, never in `src/`. Move it there.";

#[test]
fn cfg_test_module_in_a_nested_source_file() {
    let dir = good_workspace();
    write(dir.path(), "crates/foo/src/a/b.rs", "pub fn b() {}\n\n#[cfg(test)]\nmod tests {}\n");
    assert_one(dir.path(), &format!("crates/foo/src/a/b.rs:3 has test code (`#[cfg(test)]`), {NO_TESTS_SENTENCE}"));
}

#[test]
fn test_function_in_a_binary_source_file() {
    let dir = good_workspace();
    write(dir.path(), "xtask/src/main.rs", "fn main() {}\n\n    #[test]\nfn works() {}\n");
    assert_one(dir.path(), &format!("xtask/src/main.rs:3 has test code (`#[test]`), {NO_TESTS_SENTENCE}"));
}

#[test]
fn async_test_attribute_in_src() {
    let dir = good_workspace();
    write(dir.path(), "crates/foo/src/bar.rs", "#[tokio::test]\nasync fn works() {}\n");
    assert_one(dir.path(), &format!("crates/foo/src/bar.rs:1 has test code (`#[tokio::test]`), {NO_TESTS_SENTENCE}"));
}

#[test]
fn compound_cfg_with_test_in_src() {
    let dir = good_workspace();
    write(dir.path(), "crates/foo/src/bar.rs", "#[cfg(all(test, unix))]\nmod unix_tests {}\n");
    assert_one(
        dir.path(),
        &format!("crates/foo/src/bar.rs:1 has test code (`#[cfg(all(test, unix))]`), {NO_TESTS_SENTENCE}"),
    );
}

#[test]
fn inner_cfg_test_attribute_in_src() {
    let dir = good_workspace();
    write(dir.path(), "crates/foo/src/bar.rs", "#![cfg(test)]\n");
    assert_one(dir.path(), &format!("crates/foo/src/bar.rs:1 has test code (`#![cfg(test)]`), {NO_TESTS_SENTENCE}"));
}

#[test]
fn each_file_is_reported_once_at_its_first_test_attribute() {
    let dir = good_workspace();
    write(dir.path(), "crates/foo/src/bar.rs", "#[cfg(test)]\nmod tests {\n    #[test]\n    fn a() {}\n}\n");
    write(dir.path(), "crates/foo/src/lib.rs", "//! Foo.\n\npub mod bar;\n\n#[test]\nfn b() {}\n");
    assert_eq!(
        problems(dir.path()),
        [
            format!("crates/foo/src/bar.rs:1 has test code (`#[cfg(test)]`), {NO_TESTS_SENTENCE}"),
            format!("crates/foo/src/lib.rs:5 has test code (`#[test]`), {NO_TESTS_SENTENCE}"),
        ]
    );
}

#[test]
fn lookalikes_of_test_code_are_not_test_code() {
    let dir = good_workspace();
    let source = r##"//! Docs may show an example: #[test]
// #[cfg(test)] inside a comment is not an attribute.
#[cfg(feature = "test-utils")]
pub fn helper() -> &'static str {
    "#[test]"
}

#[derive(Debug)] // test
pub struct Testing;

#[cfg(feature = "a \" test")]
pub fn tested() {}
"##;
    write(dir.path(), "crates/foo/src/bar.rs", source);
    assert_eq!(problems(dir.path()), Vec::<String>::new());
}

// --- several at once ---

#[test]
fn every_problem_is_reported_not_just_the_first() {
    let dir = good_workspace();
    toolchain_with(dir.path(), "1.99.0", "1.90.0");
    workspace_with(dir.path(), r#"edition = "2024""#, r#"edition = "2021""#);
    remove(dir.path(), "CLAUDE.md");
    assert_eq!(problems(dir.path()).len(), 3);
}
