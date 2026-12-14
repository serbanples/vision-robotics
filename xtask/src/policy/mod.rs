//! The repo rules, checked in code instead of by memory.
//!
//! [`check`] reads files under a repository root and returns every rule the repository breaks, each as a sentence that
//! names the file, the rule and the fix. It never modifies anything.

use std::collections::BTreeSet;
use std::fmt;
use std::fs;
use std::io;
use std::path::{Path, PathBuf};

use toml::{Table, Value};

mod addresses;
mod decisions;
mod oracle;
mod provenance;

/// The exact toolchain every build uses.
const TOOLCHAIN: &str = "1.99.0";
/// The workspace's `rust-version`: the pinned toolchain's minor version.
const RUST_VERSION: &str = "1.99";
/// The workspace's edition.
const EDITION: &str = "2024";
/// Components `rust-toolchain.toml` must list, because `cargo xtask check` runs them.
const COMPONENTS: [&str; 2] = ["rustfmt", "clippy"];
/// The whole of `CLAUDE.md`: an import of `AGENTS.md`, so the rules live in one file.
const CLAUDE_MD: &str = "@AGENTS.md";
/// Where decision records live; an `unsafe` allowlist entry must name one.
const DECISIONS_DIR: &str = "docs/decisions/";

/// One broken rule, as a sentence a person can act on.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Problem(pub String);

impl fmt::Display for Problem {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.0)
    }
}

/// Checks the repository at `root` against every rule and returns the problems found, in a stable order. An empty list
/// means the repository follows the rules.
pub fn check(root: &Path) -> Vec<Problem> {
    let mut problems = Problems::default();
    check_toolchain(root, &mut problems);
    match load_toml(root, "Cargo.toml") {
        Ok(Some(manifest)) => check_workspace(root, &manifest, &mut problems),
        Ok(None) => problems.push("Cargo.toml is missing, so there is no workspace to check. Restore it."),
        Err(problem) => problems.0.push(problem),
    }
    check_agent_files(root, &mut problems);
    decisions::check(root, &mut problems);
    oracle::check(root, &mut problems);
    addresses::check(root, &mut problems);
    problems.0
}

#[derive(Default)]
struct Problems(Vec<Problem>);

impl Problems {
    fn push(&mut self, sentence: impl Into<String>) {
        self.0.push(Problem(sentence.into()));
    }
}

/// Reads and parses the TOML file at `root/rel`. `Ok(None)` means the file does not exist.
fn load_toml(root: &Path, rel: &str) -> Result<Option<Table>, Problem> {
    let text = match fs::read_to_string(root.join(rel)) {
        Ok(text) => text,
        Err(err) if err.kind() == io::ErrorKind::NotFound => return Ok(None),
        Err(err) => return Err(Problem(format!("{rel} could not be read ({err}), so its rules cannot be checked."))),
    };
    text.parse::<Table>().map(Some).map_err(|err| {
        let message = err.message();
        Problem(format!("{rel} is not valid TOML ({message}), so its rules cannot be checked. Fix the syntax."))
    })
}

/// Follows `keys` down nested tables.
fn get<'a>(table: &'a Table, keys: &[&str]) -> Option<&'a Value> {
    let (first, rest) = keys.split_first()?;
    rest.iter().try_fold(table.get(*first)?, |value, key| value.get(key))
}

/// Describes what a file sets for `key`, for use in a sentence: "sets `key = value`" or "does not set `key`".
fn found(key: &str, value: Option<&Value>) -> String {
    match value {
        Some(value) => format!("sets `{key} = {value}`"),
        None => format!("does not set `{key}`"),
    }
}

/// Rule 1: `rust-toolchain.toml` pins exactly the toolchain and lists the components `check` runs.
fn check_toolchain(root: &Path, problems: &mut Problems) {
    let table = match load_toml(root, "rust-toolchain.toml") {
        Ok(Some(table)) => table,
        Ok(None) => {
            problems.push(format!(
                "rust-toolchain.toml is missing, so nothing pins the Rust version. Add it with `channel = \"{TOOLCHAIN}\"` \
                 and `components = [\"rustfmt\", \"clippy\"]` under `[toolchain]`."
            ));
            return;
        }
        Err(problem) => {
            problems.0.push(problem);
            return;
        }
    };

    let channel = get(&table, &["toolchain", "channel"]);
    if channel.and_then(Value::as_str) != Some(TOOLCHAIN) {
        problems.push(format!(
            "rust-toolchain.toml {} under `[toolchain]`, but Vision builds with exactly Rust {TOOLCHAIN}. Set \
             `channel = \"{TOOLCHAIN}\"`.",
            found("channel", channel)
        ));
    }

    let listed: Vec<&str> = get(&table, &["toolchain", "components"])
        .and_then(Value::as_array)
        .map(|components| components.iter().filter_map(Value::as_str).collect())
        .unwrap_or_default();
    for component in COMPONENTS {
        if !listed.contains(&component) {
            problems.push(format!(
                "rust-toolchain.toml does not list the `{component}` component, so `cargo xtask check` fails on a \
                 machine without it. Add \"{component}\" to `components` under `[toolchain]`."
            ));
        }
    }
}

/// Rules 2–4: the workspace's own settings, then every member crate and the `unsafe` allowlist.
fn check_workspace(root: &Path, manifest: &Table, problems: &mut Problems) {
    if !manifest.get("workspace").is_some_and(Value::is_table) {
        problems.push(
            "Cargo.toml has no `[workspace]` table, so the crates share no settings. Restore the workspace definition.",
        );
        return;
    }

    let edition = get(manifest, &["workspace", "package", "edition"]);
    if edition.and_then(Value::as_str) != Some(EDITION) {
        problems.push(format!(
            "Cargo.toml {} in `[workspace.package]`, but Vision uses edition {EDITION}. Set `edition = \"{EDITION}\"`.",
            found("edition", edition)
        ));
    }

    let rust_version = get(manifest, &["workspace", "package", "rust-version"]);
    if rust_version.and_then(Value::as_str) != Some(RUST_VERSION) {
        problems.push(format!(
            "Cargo.toml {} in `[workspace.package]`, but it must match the pinned toolchain. Set \
             `rust-version = \"{RUST_VERSION}\"`.",
            found("rust-version", rust_version)
        ));
    }

    // `unsafe_code = "forbid"` or `unsafe_code = { level = "forbid", priority = N }`.
    let unsafe_code = get(manifest, &["workspace", "lints", "rust", "unsafe_code"]);
    let level = unsafe_code.and_then(|value| value.as_str().or_else(|| value.get("level")?.as_str()));
    if level != Some("forbid") {
        problems.push(format!(
            "Cargo.toml {} in `[workspace.lints.rust]`, but it must be \"forbid\" so that no crate can allow `unsafe` \
             code locally. Set `unsafe_code = \"forbid\"`.",
            found("unsafe_code", unsafe_code)
        ));
    }

    let allowlist = unsafe_allowlist(root, manifest, problems);
    for member in members(root, manifest, problems) {
        check_member(root, &member, &allowlist, problems);
    }
}

/// Rule 4: reads `[workspace.metadata.vision.unsafe-allowlist]` (`crate-name = "docs/decisions/NNNN-title.md"`), checks
/// that every entry names a decision record that exists, and returns the allowlisted crate names.
fn unsafe_allowlist(root: &Path, manifest: &Table, problems: &mut Problems) -> BTreeSet<String> {
    let Some(value) = get(manifest, &["workspace", "metadata", "vision", "unsafe-allowlist"]) else {
        return BTreeSet::new();
    };
    let Some(entries) = value.as_table() else {
        problems.push(
            "Cargo.toml's `workspace.metadata.vision.unsafe-allowlist` is not a table. Make it a table of \
             `crate-name = \"docs/decisions/NNNN-title.md\"` entries.",
        );
        return BTreeSet::new();
    };
    for (name, record) in entries {
        match record.as_str() {
            None => problems.push(format!(
                "Cargo.toml allowlists `{name}` for `unsafe` with `{record}` instead of the path of a decision record. \
                 Write `{name} = \"docs/decisions/NNNN-title.md\"`."
            )),
            Some(path) if !is_decision_record(root, path) => problems.push(format!(
                "Cargo.toml allowlists `{name}` for `unsafe`, but its decision record {path} does not exist under \
                 {DECISIONS_DIR}. Write the record or remove the entry."
            )),
            Some(_) => {}
        }
    }
    entries.keys().cloned().collect()
}

fn is_decision_record(root: &Path, path: &str) -> bool {
    path.starts_with(DECISIONS_DIR) && !path.contains("..") && root.join(path).is_file()
}

/// Expands `[workspace] members` into member directories, relative to `root`, in a stable order. Supports plain paths
/// and `dir/*`, which is all this repository uses; anything else is reported rather than guessed at.
fn members(root: &Path, manifest: &Table, problems: &mut Problems) -> Vec<String> {
    let Some(patterns) = get(manifest, &["workspace", "members"]).and_then(Value::as_array) else {
        problems.push(
            "Cargo.toml has no `members` list in `[workspace]`, so the policy check cannot find the crates. Add \
             `members = [\"crates/*\", \"xtask\"]`.",
        );
        return Vec::new();
    };

    let is_glob = |s: &str| s.contains(['*', '?', '[', ']', '{', '}']);
    let mut members = Vec::new();
    for pattern in patterns {
        let Some(pattern) = pattern.as_str() else {
            problems.push(format!("Cargo.toml lists the member `{pattern}`, which is not a string. Use a path."));
            continue;
        };
        match pattern.strip_suffix("/*") {
            Some(dir) if !is_glob(dir) => {
                let mut found: Vec<String> = fs::read_dir(root.join(dir))
                    .into_iter()
                    .flatten()
                    .filter_map(Result::ok)
                    .filter(|entry| entry.path().is_dir())
                    .map(|entry| format!("{dir}/{}", entry.file_name().to_string_lossy()))
                    .collect();
                if found.is_empty() {
                    // Cargo reads a glob that matches nothing as a literal path, and then fails to load it.
                    problems.push(format!(
                        "Cargo.toml lists the member pattern `{pattern}`, but no crate directory matches it, and Cargo \
                         can read such a pattern as a literal path and fail. Remove it until the first crate exists."
                    ));
                }
                found.sort();
                members.extend(found);
            }
            _ if !is_glob(pattern) => members.push(pattern.to_owned()),
            _ => problems.push(format!(
                "Cargo.toml lists the member pattern `{pattern}`, which the policy check cannot expand: it supports plain \
                 paths and `dir/*`. Use one of those."
            )),
        }
    }
    members
}

/// Rules 3, 4, 6 and 8 for one member crate: it inherits the workspace lints (unless allowlisted) and the edition, its
/// `src/` holds no tests, and its `PROVENANCE.md` files are complete and true.
fn check_member(root: &Path, member: &str, allowlist: &BTreeSet<String>, problems: &mut Problems) {
    let rel = format!("{member}/Cargo.toml");
    let manifest = match load_toml(root, &rel) {
        Ok(Some(manifest)) => manifest,
        Ok(None) => {
            problems.push(format!(
                "Cargo.toml makes `{member}` a workspace member, but {rel} does not exist. Add the crate's manifest or \
                 remove the directory."
            ));
            return;
        }
        Err(problem) => {
            problems.0.push(problem);
            return;
        }
    };

    let name = get(&manifest, &["package", "name"]).and_then(Value::as_str).unwrap_or(member);
    let inherits_lints = get(&manifest, &["lints", "workspace"]).and_then(Value::as_bool) == Some(true);
    if !inherits_lints && !allowlist.contains(name) {
        problems.push(format!(
            "{rel} has no `[lints] workspace = true`, so the workspace's `unsafe_code = \"forbid\"` does not apply to \
             it. Add that table."
        ));
    }

    let inherits_edition = get(&manifest, &["package", "edition", "workspace"]).and_then(Value::as_bool) == Some(true);
    if !inherits_edition {
        problems.push(format!(
            "{rel} does not set `edition.workspace = true` under `[package]`, so its edition can drift from the \
             workspace's {EDITION}. Set it."
        ));
    }

    check_no_tests_in_src(root, member, problems);
    provenance::check(root, member, problems);
}

/// Rule 6: no test code under a member's `src/`; tests live in the crate's `tests/` directory. Reports each file once,
/// at its first test attribute.
fn check_no_tests_in_src(root: &Path, member: &str, problems: &mut Problems) {
    let mut files = Vec::new();
    rust_files(&root.join(member).join("src"), &mut files);
    for path in files {
        let rel = path.strip_prefix(root).unwrap_or(&path).to_string_lossy().replace('\\', "/");
        match fs::read_to_string(&path) {
            Ok(text) => {
                if let Some((line, attribute)) = first_test_attribute(&text) {
                    problems.push(format!(
                        "{rel}:{line} has test code (`{attribute}`), but tests live in the crate's `tests/` directory, \
                         never in `src/`. Move it there."
                    ));
                }
            }
            Err(err) => problems.push(format!("{rel} could not be read ({err}), so it cannot be checked for tests.")),
        }
    }
}

/// Collects the `.rs` files under `dir`, recursively, in a stable order. Symbolic links are not followed.
fn rust_files(dir: &Path, out: &mut Vec<PathBuf>) {
    let Ok(entries) = fs::read_dir(dir) else { return };
    let mut entries: Vec<_> = entries.filter_map(Result::ok).collect();
    entries.sort_by_key(|entry| entry.file_name());
    for entry in entries {
        let Ok(kind) = entry.file_type() else { continue };
        let path = entry.path();
        if kind.is_dir() {
            rust_files(&path, out);
        } else if kind.is_file() && path.extension().is_some_and(|ext| ext == "rs") {
            out.push(path);
        }
    }
}

/// Finds the first attribute that marks test code and returns its line number and text: any outer or inner attribute
/// in which `test` appears as a word outside string literals and comments, such as `#[test]`, `#[cfg(test)]`,
/// `#[tokio::test]` or `#[cfg(all(test, unix))]`. `#[cfg(feature = "test-utils")]` is not test code.
fn first_test_attribute(text: &str) -> Option<(usize, &str)> {
    text.lines().enumerate().find_map(|(index, line)| {
        let attribute = line.trim();
        let is_attribute = attribute.starts_with("#[") || attribute.starts_with("#![");
        (is_attribute && mentions_test(attribute)).then_some((index + 1, attribute))
    })
}

fn mentions_test(attribute: &str) -> bool {
    let mut code = String::new();
    let (mut in_string, mut escaped) = (false, false);
    for c in attribute.chars() {
        if in_string {
            match c {
                _ if escaped => escaped = false,
                '\\' => escaped = true,
                '"' => in_string = false,
                _ => {}
            }
        } else if c == '"' {
            in_string = true;
        } else {
            code.push(c);
        }
    }
    let code = code.split("//").next().unwrap_or_default();
    code.split(|c: char| !(c.is_alphanumeric() || c == '_')).any(|word| word == "test")
}

/// Rule 5: `CLAUDE.md` is exactly an import of `AGENTS.md`, and `AGENTS.md` exists.
fn check_agent_files(root: &Path, problems: &mut Problems) {
    match fs::read_to_string(root.join("CLAUDE.md")) {
        Ok(text) if text.trim_end() == CLAUDE_MD => {}
        Ok(_) => problems.push(format!(
            "CLAUDE.md must contain exactly `{CLAUDE_MD}`, so the rules live in one file. Move anything else into \
             AGENTS.md."
        )),
        Err(err) if err.kind() == io::ErrorKind::NotFound => problems.push(format!(
            "CLAUDE.md is missing. Create it containing exactly `{CLAUDE_MD}`, so Claude Code reads the same rules as \
             every other agent."
        )),
        Err(err) => problems.push(format!("CLAUDE.md could not be read ({err}), so its rule cannot be checked.")),
    }
    if !root.join("AGENTS.md").is_file() {
        problems.push("AGENTS.md is missing, so CLAUDE.md imports nothing. Restore it.");
    }
}
