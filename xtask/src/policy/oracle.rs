//! Rule 9: the oracle outputs in `assets/oracle/` and the tools that made them are exactly what `PROVENANCE.md` says.
//!
//! The outputs are generated (by `assets/tools/export-megatron-oracle.mjs`), not copied, so rule 8's table doesn't fit.
//! `assets/oracle/PROVENANCE.md` has a `## Files` table of every file under `assets/oracle/` (but itself) and
//! `assets/tools/`, with its SHA-256:
//!
//! ```text
//! | File | SHA-256 |
//! |---|---|
//! | assets/tools/export-megatron-oracle.mjs | <64 hex digits> |
//! | assets/oracle/station.v1.json | <64 hex digits> |
//! ```
//!
//! A file that changed, a file not listed, and a listed file that is missing all fail, so a hand edit, or a changed
//! tool without a re-export, is caught.

use std::collections::BTreeSet;
use std::fs;
use std::path::Path;

use sha2::{Digest, Sha256};

use super::Problems;

/// The folder of oracle outputs.
const ORACLE: &str = "assets/oracle";
/// The folder of the tools that make them.
const TOOLS: &str = "assets/tools";
/// The provenance file, relative to the root.
const FILE: &str = "assets/oracle/PROVENANCE.md";
/// The heading of the files table.
const FILES_HEADING: &str = "## Files";
/// The table's header row.
const HEADER: &str = "| File | SHA-256 |";
/// How to bring the table back in step with the files.
const FIX: &str = "Re-run the export (see assets/oracle/PROVENANCE.md), which rewrites the table";

/// Checks `assets/oracle/` against its `PROVENANCE.md`, if the folder exists.
pub(super) fn check(root: &Path, problems: &mut Problems) {
    if !root.join(ORACLE).is_dir() {
        return;
    }
    let text = match fs::read_to_string(root.join(FILE)) {
        Ok(text) => text,
        Err(err) => {
            problems.push(format!(
                "{FILE} could not be read ({err}), so the oracle files can't be checked. {FIX}, or restore it."
            ));
            return;
        }
    };

    let mut actual = BTreeSet::new();
    for dir in [ORACLE, TOOLS] {
        files(root, &root.join(dir), &mut actual);
    }
    actual.remove(FILE);

    let lines: Vec<&str> = text.lines().collect();
    let Some(heading) = lines.iter().position(|l| l.trim() == FILES_HEADING) else {
        problems.push(format!("{FILE} has no `{FILES_HEADING}` section listing the oracle files. {FIX}."));
        return;
    };
    let table: Vec<(usize, &str)> = lines
        .iter()
        .enumerate()
        .skip(heading + 1)
        .skip_while(|(_, l)| l.trim().is_empty())
        .take_while(|(_, l)| l.trim_start().starts_with('|'))
        .map(|(i, l)| (i, *l))
        .collect();
    if table.first().map(|(_, l)| l.trim()) != Some(HEADER) {
        problems.push(format!("{FILE}'s `{FILES_HEADING}` table must start with `{HEADER}`. {FIX}."));
        return;
    }

    let mut listed = BTreeSet::new();
    for &(index, line) in table.iter().skip(2) {
        let n = index + 1;
        let cells: Vec<&str> = line.trim().trim_matches('|').split('|').map(|c| c.trim().trim_matches('`')).collect();
        let [path, hash] = cells[..] else {
            problems.push(format!("{FILE}:{n} has {} cells, but a row has 2: `File`, `SHA-256`. {FIX}.", cells.len()));
            continue;
        };
        if !listed.insert(path.to_owned()) {
            problems.push(format!("{FILE}:{n} lists `{path}` a second time. {FIX}."));
            continue;
        }
        if !(path.starts_with("assets/oracle/") || path.starts_with("assets/tools/")) || path.contains("..") {
            problems.push(format!("{FILE}:{n} lists `{path}`, which is not under {ORACLE}/ or {TOOLS}/. {FIX}."));
            continue;
        }
        let hash_ok = hash.len() == 64 && hash.bytes().all(|b| b.is_ascii_digit() || (b'a'..=b'f').contains(&b));
        if !hash_ok {
            problems.push(format!(
                "{FILE}:{n} gives `{hash}` for `{path}`, but a SHA-256 is 64 lowercase hex digits. {FIX}."
            ));
            continue;
        }
        match fs::read(root.join(path)) {
            Ok(bytes) => {
                let now = sha256_hex(&bytes);
                if now != hash {
                    problems.push(format!(
                        "{path} has changed since the oracle was exported: its SHA-256 is now {now}, not the {hash} in \
                         {FILE}:{n}. Oracle files are never edited by hand. {FIX}, or restore the file."
                    ));
                }
            }
            Err(_) if !actual.contains(path) => {
                problems.push(format!("{FILE}:{n} lists `{path}`, which does not exist. {FIX}."))
            }
            Err(err) => problems.push(format!("{path} could not be read ({err}), so its hash can't be checked.")),
        }
    }
    for path in actual.difference(&listed) {
        problems
            .push(format!("{path} is not listed in {FILE}, so nothing says where it came from. {FIX}, or remove it."));
    }
}

/// Every file under `dir`, as a `/`-separated path relative to `root`. Hidden entries and symbolic links are skipped.
fn files(root: &Path, dir: &Path, out: &mut BTreeSet<String>) {
    let Ok(entries) = fs::read_dir(dir) else { return };
    for entry in entries.filter_map(Result::ok) {
        let Ok(kind) = entry.file_type() else { continue };
        if entry.file_name().to_string_lossy().starts_with('.') {
            continue;
        }
        let path = entry.path();
        if kind.is_dir() {
            files(root, &path, out);
        } else if kind.is_file() {
            let rel = path.strip_prefix(root).unwrap_or(&path);
            let parts: Vec<String> = rel.components().map(|c| c.as_os_str().to_string_lossy().into_owned()).collect();
            out.insert(parts.join("/"));
        }
    }
}

/// The SHA-256 of `bytes`, as 64 lowercase hex digits.
fn sha256_hex(bytes: &[u8]) -> String {
    Sha256::digest(bytes).iter().map(|b| format!("{b:02x}")).collect()
}
