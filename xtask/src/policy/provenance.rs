//! Rule 8: a `PROVENANCE.md` in a member crate says where its copied files came from, and stays true.
//!
//! The v1 repositories aren't part of a clone, so this checks what can be checked without them: a `**Source:**` line,
//! and a `## Files` table with one row per copied file:
//!
//! ```text
//! | Vision path | Source path | Source SHA-256 | Status |
//! |---|---|---|---|
//! | src/fk.rs | runtime/crates/kinematics/src/fk.rs | <64 hex digits> | identical |
//! | src/dh.rs | runtime/crates/kinematics/src/dh.rs | <64 hex digits> | changed: adds UR10E |
//! ```
//!
//! Each Vision path (relative to the `PROVENANCE.md`) is a file that exists, each hash is 64 lowercase hex digits, each
//! status is `identical` or `changed: <what changed>`, and an `identical` file still has its source's SHA-256.

use std::fs;
use std::path::{Component, Path, PathBuf};

use sha2::{Digest, Sha256};

use super::Problems;

/// The file this rule reads.
const FILE: &str = "PROVENANCE.md";
/// The heading of the files table.
const FILES_HEADING: &str = "## Files";
/// The files table's columns, in order.
const COLUMNS: [&str; 4] = ["Vision path", "Source path", "Source SHA-256", "Status"];

/// Checks every `PROVENANCE.md` under the member crate at `root/member`.
pub(super) fn check(root: &Path, member: &str, problems: &mut Problems) {
    let mut files = Vec::new();
    provenance_files(&root.join(member), &mut files);
    for path in files {
        let rel = relative(root, &path);
        match fs::read_to_string(&path) {
            Ok(text) => check_file(root, &rel, path.parent().unwrap_or(root), &text, problems),
            Err(err) => problems.push(format!("{rel} could not be read ({err}), so it cannot be checked.")),
        }
    }
}

/// Collects the `PROVENANCE.md` files under `dir`, recursively, in a stable order. Hidden directories and symbolic
/// links are skipped.
fn provenance_files(dir: &Path, out: &mut Vec<PathBuf>) {
    let Ok(entries) = fs::read_dir(dir) else { return };
    let mut entries: Vec<_> = entries.filter_map(Result::ok).collect();
    entries.sort_by_key(|entry| entry.file_name());
    for entry in entries {
        let Ok(kind) = entry.file_type() else { continue };
        let name = entry.file_name();
        if kind.is_dir() && !name.to_string_lossy().starts_with('.') {
            provenance_files(&entry.path(), out);
        } else if kind.is_file() && name == FILE {
            out.push(entry.path());
        }
    }
}

fn relative(root: &Path, path: &Path) -> String {
    path.strip_prefix(root).unwrap_or(path).to_string_lossy().replace('\\', "/")
}

/// Checks one `PROVENANCE.md`: `rel` is its path for messages, `dir` the folder its paths are relative to.
fn check_file(root: &Path, rel: &str, dir: &Path, text: &str, problems: &mut Problems) {
    let has_source = text.lines().any(|line| line.strip_prefix("**Source:**").is_some_and(|s| !s.trim().is_empty()));
    if !has_source {
        problems.push(format!(
            "{rel} has no `**Source:**` line, so nothing says where its files were copied from. Add one naming the \
             repository and the commit."
        ));
    }

    let lines: Vec<&str> = text.lines().collect();
    let Some(heading) = lines.iter().position(|line| line.trim_end() == FILES_HEADING) else {
        problems.push(format!(
            "{rel} has no `{FILES_HEADING}` table. Add one with the columns {} and a row per copied file.",
            columns()
        ));
        return;
    };

    // The table: the first run of `|` lines after the heading.
    let mut table = lines.iter().enumerate().skip(heading + 1).skip_while(|(_, line)| line.trim().is_empty());
    let header = table.next().filter(|(_, line)| line.trim_start().starts_with('|')).map(|(_, line)| cells(line));
    if header.as_deref() != Some(COLUMNS.map(str::to_owned).as_slice()) {
        let found = header
            .map_or("none".to_owned(), |cells| cells.iter().map(|c| format!("`{c}`")).collect::<Vec<_>>().join(", "));
        problems.push(format!(
            "{rel}'s `{FILES_HEADING}` table has the columns {found}, but they must be {}, in that order. Fix the \
             header.",
            columns()
        ));
        return;
    }
    let rows: Vec<(usize, &&str)> = table.skip(1).take_while(|(_, line)| line.trim_start().starts_with('|')).collect();
    if rows.is_empty() {
        problems.push(format!("{rel}'s `{FILES_HEADING}` table lists no files. Add a row per copied file."));
    }
    for (index, line) in rows {
        check_row(root, rel, index + 1, dir, &cells(line), problems);
    }
}

/// `| a | `b` | c |` → `["a", "b", "c"]`: trimmed, with code backticks removed.
fn cells(line: &str) -> Vec<String> {
    let inner = line.trim().trim_start_matches('|').trim_end_matches('|');
    inner.split('|').map(|cell| cell.trim().trim_matches('`').to_owned()).collect()
}

fn columns() -> String {
    let names: Vec<String> = COLUMNS.iter().map(|c| format!("`{c}`")).collect();
    names.join(", ")
}

fn check_row(root: &Path, rel: &str, line: usize, dir: &Path, cells: &[String], problems: &mut Problems) {
    let [path, _source, hash, status] = cells else {
        problems.push(format!(
            "{rel}:{line} has {} cells, but a `{FILES_HEADING}` row has 4: {}. Fix the row.",
            cells.len(),
            columns()
        ));
        return;
    };

    let folder = format!("{}/", relative(root, dir));
    let inside = !path.is_empty() && Path::new(path).components().all(|c| matches!(c, Component::Normal(_)));
    let file = dir.join(path);
    let exists = inside && file.is_file();
    if !exists {
        problems.push(format!(
            "{rel}:{line} lists `{path}`, which is not a file under {folder}. Fix the path, or remove the row if the \
             file is gone."
        ));
    }

    let hash_ok = hash.len() == 64 && hash.bytes().all(|b| b.is_ascii_digit() || (b'a'..=b'f').contains(&b));
    if !hash_ok {
        problems.push(format!(
            "{rel}:{line} gives `{hash}` as the source SHA-256 of `{path}`, but a SHA-256 is 64 lowercase hex digits. \
             Copy it from `shasum -a 256 <source file>`."
        ));
    }

    let identical = status == "identical";
    let changed = status.strip_prefix("changed:").is_some_and(|what| !what.trim().is_empty());
    if !identical && !changed {
        problems.push(format!(
            "{rel}:{line} gives `{path}` the status `{status}`, which is not `identical` or `changed: <what changed>`. \
             Fix the status."
        ));
    }

    if identical && exists && hash_ok {
        match fs::read(&file) {
            Ok(bytes) => {
                let actual = sha256_hex(&bytes);
                if actual != *hash {
                    problems.push(format!(
                        "{rel}:{line} says `{path}` is identical to its source, but its SHA-256 is now {actual}. If the \
                         change is intended, set its status to `changed: <what changed>`; otherwise restore the file."
                    ));
                }
            }
            Err(err) => {
                problems.push(format!("{folder}{path} could not be read ({err}), so its hash cannot be checked."))
            }
        }
    }
}

/// The SHA-256 of `bytes`, as 64 lowercase hex digits.
fn sha256_hex(bytes: &[u8]) -> String {
    Sha256::digest(bytes).iter().map(|b| format!("{b:02x}")).collect()
}
