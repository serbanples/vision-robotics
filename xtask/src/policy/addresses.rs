//! Rule 10: no file in the repository holds an IPv4 address, apart from the loopback examples `127.0.0.1` and
//! `0.0.0.0`.
//!
//! The station archive holds the lab's network addresses, and they never reach any output, log, fixture or doc
//! (AGENTS.md). Host names can't be recognised by their form; the oracle export checks its outputs against the
//! archive's own host settings instead. This rule catches the common case on every commit, without the archive.
//!
//! An address is four dot-separated numbers of 1–3 digits, each at most 255, standing alone: a longer run of digits and
//! dots (`1.2.3.4.5`) is not one. Visual Components labels component revisions with the same form
//! (`<Property name="DetailedRevision">…`), so a number right after a `DetailedRevision` label is a revision, as in the
//! oracle export's scan. The problem names the file and line, never the address, so the gate's output doesn't
//! repeat it. Hidden entries, `target/` and `runs/` are skipped, and so is any file that isn't UTF-8 text.

use std::fs;
use std::path::Path;

use super::Problems;

/// Addresses allowed in examples.
const ALLOWED: [&str; 2] = ["127.0.0.1", "0.0.0.0"];
/// Top-level folders that are build or run output, never committed.
const SKIPPED: [&str; 2] = ["target", "runs"];

/// Checks every text file under `root`.
pub(super) fn check(root: &Path, problems: &mut Problems) {
    let mut files = Vec::new();
    walk(root, root, &mut files);
    files.sort();
    for rel in files {
        let Ok(bytes) = fs::read(root.join(&rel)) else { continue };
        let Ok(text) = String::from_utf8(bytes) else { continue };
        if text.contains('\0') {
            continue;
        }
        for (index, line) in text.lines().enumerate() {
            if has_address(line) {
                problems.push(format!(
                    "{rel}:{} holds an IPv4 address. Network addresses never go in the repository (AGENTS.md: the \
                     station archive's addresses never reach any output, log, fixture or doc); remove it, or use \
                     127.0.0.1 in an example.",
                    index + 1
                ));
            }
        }
    }
}

/// Whether `line` holds an IPv4 address other than the allowed ones.
fn has_address(line: &str) -> bool {
    let bytes = line.as_bytes();
    let mut i = 0;
    while i < bytes.len() {
        if !bytes[i].is_ascii_digit() {
            i += 1;
            continue;
        }
        let start = i;
        while i < bytes.len() && (bytes[i].is_ascii_digit() || bytes[i] == b'.') {
            i += 1;
        }
        // A sentence may end right after an address.
        let run = line[start..i].trim_end_matches('.');
        let parts: Vec<&str> = run.split('.').collect();
        let octets = parts.len() == 4
            && parts.iter().all(|p| (1..=3).contains(&p.len()) && p.parse::<u16>().is_ok_and(|v| v <= 255));
        if octets && !ALLOWED.contains(&run) && !is_revision(&line[..start]) {
            return true;
        }
    }
    false
}

/// Whether the text before a number ends with a `DetailedRevision` label (allowing the quotes, `>`, backslashes and
/// spaces of XML inside a string).
fn is_revision(before: &str) -> bool {
    before.trim_end_matches(['"', '\'', '>', '\\', ' ']).ends_with("DetailedRevision")
}

/// Collects the files under `dir` as `/`-separated paths relative to `root`.
fn walk(root: &Path, dir: &Path, out: &mut Vec<String>) {
    let Ok(entries) = fs::read_dir(dir) else { return };
    for entry in entries.filter_map(Result::ok) {
        let name = entry.file_name().to_string_lossy().into_owned();
        let Ok(kind) = entry.file_type() else { continue };
        if name.starts_with('.') || (dir == root && SKIPPED.contains(&name.as_str())) {
            continue;
        }
        let path = entry.path();
        if kind.is_dir() {
            walk(root, &path, out);
        } else if kind.is_file() {
            let rel = path.strip_prefix(root).unwrap_or(&path);
            let parts: Vec<String> = rel.components().map(|c| c.as_os_str().to_string_lossy().into_owned()).collect();
            out.push(parts.join("/"));
        }
    }
}
