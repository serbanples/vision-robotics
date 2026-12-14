//! Policy rule 9: `assets/oracle/PROVENANCE.md` lists every oracle output and tool with its SHA-256. A valid tree
//! passes, and each broken sub-rule gives exactly one problem with its sentence.

mod common;

use std::fs;
use std::path::Path;

use common::{assert_one, good_workspace, problems, remove, write};
use sha2::{Digest, Sha256};
use tempfile::TempDir;

const REL: &str = "assets/oracle/PROVENANCE.md";
const FIX: &str = "Re-run the export (see assets/oracle/PROVENANCE.md), which rewrites the table";

fn sha256(root: &Path, rel: &str) -> String {
    Sha256::digest(fs::read(root.join(rel)).unwrap()).iter().map(|b| format!("{b:02x}")).collect()
}

/// A provenance file listing `paths` with their real hashes, plus `extra` rows. Rows start at line 7.
fn provenance(root: &Path, paths: &[&str], extra: &str) -> String {
    let rows: String = paths.iter().map(|p| format!("| {p} | {} |\n", sha256(root, p))).collect();
    format!(
        "# Provenance: megatron oracle\n\n## Files\n\n| File | SHA-256 |\n|---|---|\n{rows}{extra}\n## Other\n\ntext\n"
    )
}

const FILES: [&str; 3] = ["assets/tools/export.mjs", "assets/oracle/station.v1.json", "assets/oracle/jog/a.json"];

/// The good workspace with a valid oracle: a tool, two outputs (one in a subfolder) and a hidden file, which is ignored.
fn with_oracle() -> TempDir {
    let dir = good_workspace();
    let root = dir.path();
    write(root, "assets/tools/export.mjs", "// export\n");
    write(root, "assets/oracle/station.v1.json", "{\"station\": 1}\n");
    write(root, "assets/oracle/jog/a.json", "{\"ticks\": []}\n");
    write(root, "assets/oracle/.DS_Store", "ignored");
    write(root, REL, &provenance(root, &FILES, ""));
    dir
}

#[test]
fn a_valid_oracle_passes() {
    let dir = with_oracle();
    assert_eq!(problems(dir.path()), Vec::<String>::new());
}

#[test]
fn no_oracle_folder_is_fine() {
    let dir = good_workspace();
    assert_eq!(problems(dir.path()), Vec::<String>::new());
}

#[test]
fn a_changed_output_fails() {
    let dir = with_oracle();
    let before = sha256(dir.path(), "assets/oracle/station.v1.json");
    write(dir.path(), "assets/oracle/station.v1.json", "{\"station\": 2}\n");
    let now = sha256(dir.path(), "assets/oracle/station.v1.json");
    assert_one(
        dir.path(),
        &format!(
            "assets/oracle/station.v1.json has changed since the oracle was exported: its SHA-256 is now {now}, not the \
             {before} in {REL}:8. Oracle files are never edited by hand. {FIX}, or restore the file."
        ),
    );
}

#[test]
fn a_changed_tool_fails() {
    let dir = with_oracle();
    write(dir.path(), "assets/tools/export.mjs", "// export, changed\n");
    let p = problems(dir.path());
    assert_eq!(p.len(), 1, "{p:?}");
    assert!(p[0].starts_with("assets/tools/export.mjs has changed since the oracle was exported"), "{}", p[0]);
}

#[test]
fn an_unlisted_file_fails() {
    let dir = with_oracle();
    write(dir.path(), "assets/oracle/extra.json", "{}\n");
    assert_one(
        dir.path(),
        &format!(
            "assets/oracle/extra.json is not listed in {REL}, so nothing says where it came from. {FIX}, or remove it."
        ),
    );
}

#[test]
fn a_missing_file_fails() {
    let dir = with_oracle();
    remove(dir.path(), "assets/oracle/jog/a.json");
    assert_one(dir.path(), &format!("{REL}:9 lists `assets/oracle/jog/a.json`, which does not exist. {FIX}."));
}

#[test]
fn malformed_rows_fail() {
    let cases = [
        ("| assets/oracle/x.json |\n", format!("{REL}:10 has 1 cells, but a row has 2: `File`, `SHA-256`. {FIX}.")),
        (
            "| assets/oracle/x.json | abc |\n",
            format!(
                "{REL}:10 gives `abc` for `assets/oracle/x.json`, but a SHA-256 is 64 lowercase hex digits. {FIX}."
            ),
        ),
        (
            "| src/lib.rs | 0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef |\n",
            format!("{REL}:10 lists `src/lib.rs`, which is not under assets/oracle/ or assets/tools/. {FIX}."),
        ),
    ];
    for (row, expected) in cases {
        let dir = with_oracle();
        let root = dir.path();
        write(root, REL, &provenance(root, &FILES, row));
        assert_one(root, &expected);
    }
    // A file listed twice.
    let dir = with_oracle();
    let root = dir.path();
    let twice = format!("| assets/oracle/jog/a.json | {} |\n", sha256(root, "assets/oracle/jog/a.json"));
    write(root, REL, &provenance(root, &FILES, &twice));
    assert_one(root, &format!("{REL}:10 lists `assets/oracle/jog/a.json` a second time. {FIX}."));
}

#[test]
fn a_missing_or_malformed_provenance_fails() {
    let dir = with_oracle();
    remove(dir.path(), REL);
    let p = problems(dir.path());
    assert_eq!(p.len(), 1, "{p:?}");
    assert!(p[0].starts_with(&format!("{REL} could not be read (")), "{}", p[0]);
    assert!(p[0].ends_with(&format!("so the oracle files can't be checked. {FIX}, or restore it.")), "{}", p[0]);

    let dir = with_oracle();
    write(dir.path(), REL, "# Provenance\n\nno table\n");
    assert_one(dir.path(), &format!("{REL} has no `## Files` section listing the oracle files. {FIX}."));

    let dir = with_oracle();
    write(dir.path(), REL, "# Provenance\n\n## Files\n\n| Path | Hash |\n|---|---|\n");
    assert_one(dir.path(), &format!("{REL}'s `## Files` table must start with `| File | SHA-256 |`. {FIX}."));
}
