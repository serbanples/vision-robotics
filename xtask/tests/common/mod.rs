//! Helpers shared by the policy tests: a temp workspace that follows every rule, and ways to read its problems.

use std::fs;
use std::path::Path;

use tempfile::TempDir;
use xtask::policy::check;

pub const GOOD_WORKSPACE: &str = r#"
[workspace]
resolver = "3"
members = ["crates/*", "xtask"]

[workspace.package]
edition = "2024"
rust-version = "1.99"

[workspace.lints.rust]
unsafe_code = "forbid"
"#;

pub const GOOD_TOOLCHAIN: &str = r#"
[toolchain]
channel = "1.99.0"
components = ["rustfmt", "clippy"]
"#;

pub fn member(name: &str) -> String {
    format!("[package]\nname = \"{name}\"\nedition.workspace = true\n\n[lints]\nworkspace = true\n")
}

pub fn write(root: &Path, rel: &str, content: &str) {
    let path = root.join(rel);
    fs::create_dir_all(path.parent().unwrap()).unwrap();
    fs::write(path, content).unwrap();
}

pub fn remove(root: &Path, rel: &str) {
    fs::remove_file(root.join(rel)).unwrap();
}

/// The smallest workspace that follows every rule: a glob member and a plain-path member, with sources in `src/` and
/// a test in `tests/`.
pub fn good_workspace() -> TempDir {
    let dir = tempfile::tempdir().unwrap();
    let root = dir.path();
    write(root, "Cargo.toml", GOOD_WORKSPACE);
    write(root, "rust-toolchain.toml", GOOD_TOOLCHAIN);
    write(root, "CLAUDE.md", "@AGENTS.md\n");
    write(root, "AGENTS.md", "# Agents\n");
    write(root, "crates/foo/Cargo.toml", &member("foo"));
    write(root, "xtask/Cargo.toml", &member("xtask"));
    write(root, "crates/foo/src/lib.rs", "//! Foo.\n\npub mod bar;\n");
    write(root, "crates/foo/src/bar.rs", "//! Bar.\n\npub fn bar() -> u8 {\n    1\n}\n");
    write(root, "crates/foo/tests/bar.rs", "#[test]\nfn bar_is_one() {\n    assert_eq!(foo::bar::bar(), 1);\n}\n");
    write(root, "xtask/src/main.rs", "//! Xtask.\n\nfn main() {}\n");
    dir
}

pub fn problems(root: &Path) -> Vec<String> {
    check(root).into_iter().map(|p| p.0).collect()
}

/// Asserts the workspace breaks exactly one rule, with exactly this sentence.
#[track_caller]
pub fn assert_one(root: &Path, expected: &str) {
    assert_eq!(problems(root), vec![expected.to_owned()]);
}
