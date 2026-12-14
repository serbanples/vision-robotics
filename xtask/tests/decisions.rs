//! Policy rule 7: decision records follow the format in `docs/decisions/README.md`. A valid set of records passes,
//! and each broken sub-rule gives exactly one problem with its sentence.

mod common;

use std::fs;
use std::path::Path;

use common::{assert_one, good_workspace, problems, remove, write};
use tempfile::TempDir;

const DIR: &str = "docs/decisions";
const ALL_SECTIONS: &str = "`## Context`, `## Options`, `## Decision` and `## Consequences`, in that order";
const STATUSES: &str = "`proposed`, `accepted YYYY-MM-DD` or `superseded by NNNN`";

/// A valid record with this number, title and status.
fn record(number: &str, title: &str, status: &str) -> String {
    format!(
        "# {number}: {title}\n\n**Status:** {status}\n**Related:** [VISION.md](../VISION.md)\n\n## Context\n\nWhy.\n\n\
         ## Options\n\n- (a) one\n- (b) another\n\n## Decision\n\n(a).\n\n## Consequences\n\nWhat follows.\n"
    )
}

/// An index that links each of `files`, the way the real one does (a table, plus a link elsewhere in the text).
fn index(files: &[&str]) -> String {
    let rows: String = files.iter().map(|file| format!("| [{file}]({file}) | accepted |\n")).collect();
    format!("# Decision records\n\nSee [the plan](../VISION.md#decisions).\n\n| Record | Status |\n|---|---|\n{rows}")
}

fn write_record(root: &Path, file: &str, text: &str) {
    write(root, &format!("{DIR}/{file}"), text);
}

/// The good workspace plus two valid records, one accepted and one proposed, and an index linking both.
fn with_records() -> TempDir {
    let dir = good_workspace();
    let root = dir.path();
    write_record(root, "0001-first-choice.md", &record("0001", "First choice", "accepted 2026-12-03"));
    write_record(root, "0002-second-choice.md", &record("0002", "Second choice", "proposed"));
    write(root, &format!("{DIR}/README.md"), &index(&["0001-first-choice.md", "0002-second-choice.md"]));
    dir
}

/// Rewrites record 0001 with `from` replaced by `to`.
fn first_record_with(root: &Path, from: &str, to: &str) {
    let text = record("0001", "First choice", "accepted 2026-12-03");
    assert!(text.contains(from), "`{from}` is not in the record");
    write_record(root, "0001-first-choice.md", &text.replacen(from, to, 1));
}

// --- good cases ---

#[test]
fn workspace_without_a_decisions_folder_has_no_problems() {
    let dir = good_workspace();
    assert_eq!(problems(dir.path()), Vec::<String>::new());
}

#[test]
fn valid_records_with_an_index_have_no_problems() {
    let dir = with_records();
    assert_eq!(problems(dir.path()), Vec::<String>::new());
}

#[test]
fn record_superseded_by_a_record_that_exists_is_fine() {
    let dir = with_records();
    first_record_with(dir.path(), "accepted 2026-12-03", "superseded by 0002");
    assert_eq!(problems(dir.path()), Vec::<String>::new());
}

#[test]
fn index_links_with_dot_slash_and_anchors_count() {
    let dir = with_records();
    let text = "# Decision records\n\n- [0001](./0001-first-choice.md)\n- [0002](0002-second-choice.md#decision)\n";
    write(dir.path(), &format!("{DIR}/README.md"), text);
    assert_eq!(problems(dir.path()), Vec::<String>::new());
}

#[test]
fn hidden_files_and_subfolders_are_ignored() {
    let dir = with_records();
    write(dir.path(), &format!("{DIR}/.DS_Store"), "binary");
    write(dir.path(), &format!("{DIR}/images/diagram.svg"), "<svg/>");
    assert_eq!(problems(dir.path()), Vec::<String>::new());
}

#[test]
fn empty_folder_needs_no_index() {
    let dir = good_workspace();
    fs::create_dir_all(dir.path().join(DIR)).unwrap();
    assert_eq!(problems(dir.path()), Vec::<String>::new());
}

// --- 1: file names ---

#[test]
fn badly_named_files() {
    for name in ["1-x.md", "0001_X.md", "0003-Upper-case.md", "0003-trailing-.md", "0003-.md", "0003-notes.txt"] {
        let dir = with_records();
        write_record(dir.path(), name, &record("0003", "Whatever", "proposed"));
        assert_one(
            dir.path(),
            &format!(
                "docs/decisions/{name} is not named `NNNN-title.md` (four digits, a hyphen, then a lowercase, \
                 hyphenated title). Rename it."
            ),
        );
    }
}

// --- 2: unique numbers ---

#[test]
fn two_records_with_the_same_number() {
    let dir = with_records();
    let root = dir.path();
    write_record(root, "0002-other-choice.md", &record("0002", "Other choice", "proposed"));
    let files = ["0001-first-choice.md", "0002-other-choice.md", "0002-second-choice.md"];
    write(root, &format!("{DIR}/README.md"), &index(&files));
    assert_one(
        root,
        "docs/decisions/0002-other-choice.md and docs/decisions/0002-second-choice.md share the number 0002. Give \
         each record its own number.",
    );
}

// --- 3: heading ---

#[test]
fn heading_with_the_wrong_number() {
    let dir = with_records();
    first_record_with(dir.path(), "# 0001: First choice", "# 0007: First choice");
    assert_one(
        dir.path(),
        "docs/decisions/0001-first-choice.md starts with `# 0007: First choice`, but a record's first line is \
         `# 0001: Title`, with its own number. Fix the heading.",
    );
}

#[test]
fn heading_without_a_title() {
    let dir = with_records();
    first_record_with(dir.path(), "# 0001: First choice", "# 0001: ");
    assert_one(
        dir.path(),
        "docs/decisions/0001-first-choice.md starts with `# 0001: `, but a record's first line is `# 0001: Title`, \
         with its own number. Fix the heading.",
    );
}

#[test]
fn no_heading() {
    let dir = with_records();
    first_record_with(dir.path(), "# 0001: First choice\n\n", "");
    assert_one(
        dir.path(),
        "docs/decisions/0001-first-choice.md starts with `**Status:** accepted 2026-12-03`, but a record's first line \
         is `# 0001: Title`, with its own number. Fix the heading.",
    );
}

#[test]
fn empty_record() {
    let dir = with_records();
    write_record(dir.path(), "0001-first-choice.md", "\n");
    assert_one(
        dir.path(),
        "docs/decisions/0001-first-choice.md is empty. Write the record from the template in \
         docs/decisions/README.md.",
    );
}

// --- 4: status ---

#[test]
fn no_status() {
    let dir = with_records();
    first_record_with(dir.path(), "**Status:** accepted 2026-12-03\n", "");
    assert_one(
        dir.path(),
        &format!("docs/decisions/0001-first-choice.md has no `**Status:**` line. Add one: {STATUSES}."),
    );
}

#[test]
fn invalid_statuses() {
    for status in ["maybe", "accepted", "accepted 3 December 2026", "accepted 2026-13-01", "superseded by 2"] {
        let dir = with_records();
        first_record_with(dir.path(), "accepted 2026-12-03", status);
        assert_one(
            dir.path(),
            &format!(
                "docs/decisions/0001-first-choice.md has the status `{status}`, which is not {STATUSES}. Fix the \
                 status line."
            ),
        );
    }
}

#[test]
fn superseded_by_a_record_that_does_not_exist() {
    let dir = with_records();
    first_record_with(dir.path(), "accepted 2026-12-03", "superseded by 0099");
    assert_one(
        dir.path(),
        "docs/decisions/0001-first-choice.md is superseded by 0099, but no record 0099 exists. Point it at the record \
         that replaced it.",
    );
}

// --- 5: sections ---

#[test]
fn each_missing_section() {
    for section in ["## Context", "## Options", "## Decision", "## Consequences"] {
        let dir = with_records();
        first_record_with(dir.path(), &format!("{section}\n"), "");
        assert_one(
            dir.path(),
            &format!("docs/decisions/0001-first-choice.md has no `{section}` section. A record has {ALL_SECTIONS}."),
        );
    }
}

#[test]
fn section_with_a_different_heading_level_is_missing() {
    let dir = with_records();
    first_record_with(dir.path(), "## Options\n", "### Options\n");
    assert_one(
        dir.path(),
        &format!("docs/decisions/0001-first-choice.md has no `## Options` section. A record has {ALL_SECTIONS}."),
    );
}

#[test]
fn sections_out_of_order() {
    let dir = with_records();
    first_record_with(
        dir.path(),
        "## Options\n\n- (a) one\n- (b) another\n\n## Decision\n\n(a).",
        "## Decision\n\n(a).\n\n## Options\n\n- (a) one\n- (b) another",
    );
    assert_one(
        dir.path(),
        &format!("docs/decisions/0001-first-choice.md has its sections out of order. A record has {ALL_SECTIONS}."),
    );
}

// --- 6: index ---

#[test]
fn record_missing_from_the_index() {
    let dir = with_records();
    write(dir.path(), &format!("{DIR}/README.md"), &index(&["0001-first-choice.md"]));
    assert_one(dir.path(), "docs/decisions/README.md does not link 0002-second-choice.md. Add it to the index.");
}

#[test]
fn index_link_to_a_record_that_does_not_exist() {
    let dir = with_records();
    let files = ["0001-first-choice.md", "0002-second-choice.md", "0003-gone.md"];
    write(dir.path(), &format!("{DIR}/README.md"), &index(&files));
    assert_one(
        dir.path(),
        "docs/decisions/README.md links 0003-gone.md, which does not exist. Fix or remove the link.",
    );
}

#[test]
fn no_index() {
    let dir = with_records();
    remove(dir.path(), &format!("{DIR}/README.md"));
    assert_one(
        dir.path(),
        "docs/decisions/README.md is missing. Add it, with the record template and an index that links every record.",
    );
}
