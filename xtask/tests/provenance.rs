//! Policy rule 8: a `PROVENANCE.md` in a member crate names its source, lists every copied file with its source's
//! SHA-256 and status, and an `identical` file still matches. A valid file passes, and each broken sub-rule gives exactly
//! one problem with its sentence.

mod common;

use std::fs;
use std::path::Path;

use common::{assert_one, good_workspace, problems, remove, write};
use sha2::{Digest, Sha256};
use tempfile::TempDir;

const REL: &str = "crates/foo/PROVENANCE.md";
const COLUMNS: &str = "`Vision path`, `Source path`, `Source SHA-256`, `Status`";
/// Any well-formed hash, for rows whose file is `changed`.
const SOME_HASH: &str = "0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef";

fn sha256(root: &Path, rel: &str) -> String {
    Sha256::digest(fs::read(root.join(rel)).unwrap()).iter().map(|b| format!("{b:02x}")).collect()
}

/// A valid `PROVENANCE.md` for the good workspace's `crates/foo`: `src/bar.rs` (line 9) is identical to its source,
/// `src/lib.rs` (line 10) changed. A second table under another heading follows, which the rule doesn't read.
fn provenance(root: &Path) -> String {
    let bar = sha256(root, "crates/foo/src/bar.rs");
    format!(
        "# Provenance: foo\n\n**Source:** `v1` (`~/Work/v1`), commit `abc1234`.\n\n## Files\n\n\
         | Vision path | Source path | Source SHA-256 | Status |\n|---|---|---|---|\n\
         | src/bar.rs | src/bar.rs | {bar} | identical |\n\
         | `src/lib.rs` | `src/lib.rs` | `{SOME_HASH}` | changed: adds `bar` |\n\n\
         ## Not copied\n\n| Source | Why |\n|---|---|\n| README.md | not needed |\n"
    )
}

/// The good workspace with a valid `PROVENANCE.md` in `crates/foo`.
fn with_provenance() -> TempDir {
    let dir = good_workspace();
    write(dir.path(), REL, &provenance(dir.path()));
    dir
}

/// Rewrites the `PROVENANCE.md` with `from` replaced by `to`.
fn provenance_with(root: &Path, from: &str, to: &str) {
    let text = provenance(root);
    assert!(text.contains(from), "`{from}` is not in the file");
    write(root, REL, &text.replacen(from, to, 1));
}

// --- good cases ---

#[test]
fn crate_without_provenance_has_no_problems() {
    let dir = good_workspace();
    assert_eq!(problems(dir.path()), Vec::<String>::new());
}

#[test]
fn valid_provenance_has_no_problems() {
    let dir = with_provenance();
    assert_eq!(problems(dir.path()), Vec::<String>::new());
}

#[test]
fn provenance_in_a_subfolder_is_relative_to_that_folder() {
    let dir = good_workspace();
    let root = dir.path();
    write(root, "crates/foo/src/vendored/baz.rs", "//! Baz.\n");
    let hash = sha256(root, "crates/foo/src/vendored/baz.rs");
    let text = format!(
        "**Source:** `v1`.\n\n## Files\n\n| Vision path | Source path | Source SHA-256 | Status |\n|---|---|---|---|\n\
         | baz.rs | baz.rs | {hash} | identical |\n"
    );
    write(root, "crates/foo/src/vendored/PROVENANCE.md", &text);
    assert_eq!(problems(root), Vec::<String>::new());

    // The same file checked from that folder: an edit is found there too.
    write(root, "crates/foo/src/vendored/baz.rs", "//! Baz, edited.\n");
    let actual = sha256(root, "crates/foo/src/vendored/baz.rs");
    assert_one(
        root,
        &format!(
            "crates/foo/src/vendored/PROVENANCE.md:7 says `baz.rs` is identical to its source, but its SHA-256 is now \
             {actual}. If the change is intended, set its status to `changed: <what changed>`; otherwise restore the \
             file."
        ),
    );
}

// --- one failing case per rule ---

#[test]
fn no_source_line() {
    let dir = with_provenance();
    provenance_with(dir.path(), "**Source:** `v1` (`~/Work/v1`), commit `abc1234`.", "Copied from somewhere.");
    assert_one(
        dir.path(),
        "crates/foo/PROVENANCE.md has no `**Source:**` line, so nothing says where its files were copied from. Add one \
         naming the repository and the commit.",
    );
}

#[test]
fn empty_source_line() {
    let dir = with_provenance();
    provenance_with(dir.path(), "**Source:** `v1` (`~/Work/v1`), commit `abc1234`.", "**Source:**  ");
    assert_one(
        dir.path(),
        "crates/foo/PROVENANCE.md has no `**Source:**` line, so nothing says where its files were copied from. Add one \
         naming the repository and the commit.",
    );
}

#[test]
fn no_files_table() {
    let dir = with_provenance();
    provenance_with(dir.path(), "## Files", "## Copied");
    assert_one(
        dir.path(),
        &format!(
            "crates/foo/PROVENANCE.md has no `## Files` table. Add one with the columns {COLUMNS} and a row per copied \
             file."
        ),
    );
}

#[test]
fn wrong_column() {
    let dir = with_provenance();
    provenance_with(dir.path(), "| Source SHA-256 |", "| SHA-256 |");
    assert_one(
        dir.path(),
        &format!(
            "crates/foo/PROVENANCE.md's `## Files` table has the columns `Vision path`, `Source path`, `SHA-256`, \
             `Status`, but they must be {COLUMNS}, in that order. Fix the header."
        ),
    );
}

#[test]
fn files_heading_without_a_table() {
    let dir = with_provenance();
    provenance_with(dir.path(), "## Files\n\n", "## Files\n\nSee below.\n\n");
    assert_one(
        dir.path(),
        &format!(
            "crates/foo/PROVENANCE.md's `## Files` table has the columns none, but they must be {COLUMNS}, in that \
             order. Fix the header."
        ),
    );
}

#[test]
fn table_without_rows() {
    let dir = good_workspace();
    let text =
        "**Source:** `v1`.\n\n## Files\n\n| Vision path | Source path | Source SHA-256 | Status |\n|---|---|---|---|\n";
    write(dir.path(), REL, text);
    assert_one(dir.path(), "crates/foo/PROVENANCE.md's `## Files` table lists no files. Add a row per copied file.");
}

#[test]
fn row_with_three_cells() {
    let dir = with_provenance();
    provenance_with(dir.path(), " | changed: adds `bar` |", " changed: adds `bar` |");
    assert_one(
        dir.path(),
        &format!("crates/foo/PROVENANCE.md:10 has 3 cells, but a `## Files` row has 4: {COLUMNS}. Fix the row."),
    );
}

#[test]
fn missing_file() {
    let dir = with_provenance();
    remove(dir.path(), "crates/foo/src/lib.rs");
    assert_one(
        dir.path(),
        "crates/foo/PROVENANCE.md:10 lists `src/lib.rs`, which is not a file under crates/foo/. Fix the path, or \
         remove the row if the file is gone.",
    );
}

#[test]
fn path_outside_the_folder() {
    let dir = with_provenance();
    provenance_with(dir.path(), "| `src/lib.rs` | `src/lib.rs`", "| `../../Cargo.toml` | `src/lib.rs`");
    assert_one(
        dir.path(),
        "crates/foo/PROVENANCE.md:10 lists `../../Cargo.toml`, which is not a file under crates/foo/. Fix the path, or \
         remove the row if the file is gone.",
    );
}

#[test]
fn short_hash() {
    let dir = with_provenance();
    let short = &SOME_HASH[1..];
    provenance_with(dir.path(), SOME_HASH, short);
    assert_one(
        dir.path(),
        &format!(
            "crates/foo/PROVENANCE.md:10 gives `{short}` as the source SHA-256 of `src/lib.rs`, but a SHA-256 is 64 \
             lowercase hex digits. Copy it from `shasum -a 256 <source file>`."
        ),
    );
}

#[test]
fn uppercase_hash() {
    let dir = with_provenance();
    let upper = SOME_HASH.to_uppercase();
    provenance_with(dir.path(), SOME_HASH, &upper);
    assert_one(
        dir.path(),
        &format!(
            "crates/foo/PROVENANCE.md:10 gives `{upper}` as the source SHA-256 of `src/lib.rs`, but a SHA-256 is 64 \
             lowercase hex digits. Copy it from `shasum -a 256 <source file>`."
        ),
    );
}

#[test]
fn unknown_status() {
    let dir = with_provenance();
    provenance_with(dir.path(), "changed: adds `bar`", "copied");
    assert_one(
        dir.path(),
        "crates/foo/PROVENANCE.md:10 gives `src/lib.rs` the status `copied`, which is not `identical` or \
         `changed: <what changed>`. Fix the status.",
    );
}

#[test]
fn changed_without_saying_what() {
    let dir = with_provenance();
    provenance_with(dir.path(), "changed: adds `bar`", "changed:");
    assert_one(
        dir.path(),
        "crates/foo/PROVENANCE.md:10 gives `src/lib.rs` the status `changed:`, which is not `identical` or \
         `changed: <what changed>`. Fix the status.",
    );
}

#[test]
fn identical_file_that_changed() {
    let dir = with_provenance();
    let root = dir.path();
    let text = provenance(root);
    write(root, "crates/foo/src/bar.rs", "//! Bar, edited.\n\npub fn bar() -> u8 {\n    2\n}\n");
    write(root, REL, &text); // still records the old hash
    let actual = sha256(root, "crates/foo/src/bar.rs");
    assert_one(
        root,
        &format!(
            "crates/foo/PROVENANCE.md:9 says `src/bar.rs` is identical to its source, but its SHA-256 is now {actual}. \
             If the change is intended, set its status to `changed: <what changed>`; otherwise restore the file."
        ),
    );
}
