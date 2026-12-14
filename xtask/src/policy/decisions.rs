//! Rule 7: decision records in `docs/decisions/` follow the format described in `docs/decisions/README.md`.
//!
//! A record is `NNNN-title.md`. It starts with `# NNNN: Title`, has a `**Status:**` line and the sections Context,
//! Options, Decision and Consequences in that order, and is linked from the folder's README. Hidden files and
//! subfolders are ignored.

use std::collections::{BTreeMap, BTreeSet};
use std::fs;
use std::path::Path;

use super::{DECISIONS_DIR, Problems};

/// The sections every record has, in this order.
const SECTIONS: [&str; 4] = ["## Context", "## Options", "## Decision", "## Consequences"];
/// The status forms a record may have.
const STATUSES: &str = "`proposed`, `accepted YYYY-MM-DD` or `superseded by NNNN`";

/// What the per-record checks learned about one well-named record.
struct Record {
    file: String,
    number: String,
    superseded_by: Option<String>,
}

/// Checks every record and the index. Does nothing if `docs/decisions/` doesn't exist.
pub(super) fn check(root: &Path, problems: &mut Problems) {
    let dir = root.join(DECISIONS_DIR);
    let Ok(entries) = fs::read_dir(&dir) else { return };
    let mut files: Vec<String> = entries
        .filter_map(Result::ok)
        .filter(|entry| entry.file_type().is_ok_and(|kind| kind.is_file()))
        .map(|entry| entry.file_name().to_string_lossy().into_owned())
        .filter(|name| !name.starts_with('.') && name != "README.md")
        .collect();
    files.sort();

    let mut records = Vec::new();
    for file in files {
        let rel = format!("{DECISIONS_DIR}{file}");
        let Some(number) = record_number(&file) else {
            problems.push(format!(
                "{rel} is not named `NNNN-title.md` (four digits, a hyphen, then a lowercase, hyphenated title). \
                 Rename it."
            ));
            continue;
        };
        let number = number.to_owned();
        match fs::read_to_string(dir.join(&file)) {
            Ok(text) => {
                let superseded_by = check_record(&rel, &number, &text, problems);
                records.push(Record { file, number, superseded_by });
            }
            Err(err) => {
                problems.push(format!("{rel} could not be read ({err}), so it cannot be checked."));
                records.push(Record { file, number, superseded_by: None });
            }
        }
    }

    check_numbers(&records, problems);
    check_index(&dir, &records, problems);
}

/// The number of a well-named record (`0001` for `0001-title.md`), or `None` if the name breaks the pattern.
fn record_number(file: &str) -> Option<&str> {
    let stem = file.strip_suffix(".md")?;
    let (number, title) = stem.split_once('-')?;
    let number_ok = number.len() == 4 && number.bytes().all(|b| b.is_ascii_digit());
    let title_ok = title
        .split('-')
        .all(|word| !word.is_empty() && word.bytes().all(|b| b.is_ascii_lowercase() || b.is_ascii_digit()));
    (number_ok && title_ok).then_some(number)
}

/// Checks one record's heading, status and sections. Returns the record it is superseded by, if any.
fn check_record(rel: &str, number: &str, text: &str, problems: &mut Problems) -> Option<String> {
    let Some(first) = text.lines().next().filter(|_| !text.trim().is_empty()) else {
        problems.push(format!("{rel} is empty. Write the record from the template in {DECISIONS_DIR}README.md."));
        return None;
    };

    let heading_ok = first.strip_prefix(&format!("# {number}: ")).is_some_and(|title| !title.trim().is_empty());
    if !heading_ok {
        problems.push(format!(
            "{rel} starts with `{first}`, but a record's first line is `# {number}: Title`, with its own number. Fix \
             the heading."
        ));
    }

    let superseded_by = match text.lines().find_map(|line| line.strip_prefix("**Status:**")) {
        None => {
            problems.push(format!("{rel} has no `**Status:**` line. Add one: {STATUSES}."));
            None
        }
        Some(status) => match parse_status(status.trim()) {
            Some(superseded_by) => superseded_by,
            None => {
                problems.push(format!(
                    "{rel} has the status `{}`, which is not {STATUSES}. Fix the status line.",
                    status.trim()
                ));
                None
            }
        },
    };

    let positions: Vec<Option<usize>> =
        SECTIONS.iter().map(|section| text.lines().position(|line| line.trim_end() == *section)).collect();
    let all = "`## Context`, `## Options`, `## Decision` and `## Consequences`, in that order";
    for (section, position) in SECTIONS.iter().zip(&positions) {
        if position.is_none() {
            problems.push(format!("{rel} has no `{section}` section. A record has {all}."));
        }
    }
    let found: Vec<usize> = positions.iter().flatten().copied().collect();
    if found.len() == SECTIONS.len() && !found.is_sorted() {
        problems.push(format!("{rel} has its sections out of order. A record has {all}."));
    }

    superseded_by
}

/// Parses a status. `Some(None)`: valid and not superseded. `Some(Some(n))`: superseded by record `n`. `None`: invalid.
fn parse_status(status: &str) -> Option<Option<String>> {
    if status == "proposed" {
        return Some(None);
    }
    if let Some(date) = status.strip_prefix("accepted ") {
        return is_date(date).then_some(None);
    }
    let number = status.strip_prefix("superseded by ")?;
    (number.len() == 4 && number.bytes().all(|b| b.is_ascii_digit())).then(|| Some(number.to_owned()))
}

/// `YYYY-MM-DD` with a month 01–12 and a day 01–31.
fn is_date(text: &str) -> bool {
    let parts: Vec<&str> = text.split('-').collect();
    let [year, month, day] = parts.as_slice() else { return false };
    let digits = |s: &str, n: usize| s.len() == n && s.bytes().all(|b| b.is_ascii_digit());
    if !(digits(year, 4) && digits(month, 2) && digits(day, 2)) {
        return false;
    }
    let (month, day): (u32, u32) = (month.parse().unwrap_or(0), day.parse().unwrap_or(0));
    (1..=12).contains(&month) && (1..=31).contains(&day)
}

/// Numbers are unique, and a record is only superseded by a record that exists.
fn check_numbers(records: &[Record], problems: &mut Problems) {
    let mut by_number: BTreeMap<&str, Vec<&str>> = BTreeMap::new();
    for record in records {
        by_number.entry(&record.number).or_default().push(&record.file);
    }
    for (number, files) in &by_number {
        if files.len() > 1 {
            let files: Vec<String> = files.iter().map(|file| format!("{DECISIONS_DIR}{file}")).collect();
            problems
                .push(format!("{} share the number {number}. Give each record its own number.", files.join(" and ")));
        }
    }
    for record in records {
        if let Some(target) = &record.superseded_by
            && !by_number.contains_key(target.as_str())
        {
            problems.push(format!(
                "{DECISIONS_DIR}{} is superseded by {target}, but no record {target} exists. Point it at the record \
                 that replaced it.",
                record.file
            ));
        }
    }
}

/// The README exists once there is a record, links every record, and links no record that doesn't exist.
fn check_index(dir: &Path, records: &[Record], problems: &mut Problems) {
    if records.is_empty() {
        return;
    }
    let readme = format!("{DECISIONS_DIR}README.md");
    let Ok(text) = fs::read_to_string(dir.join("README.md")) else {
        problems.push(format!(
            "{readme} is missing. Add it, with the record template and an index that links every record."
        ));
        return;
    };

    let linked: BTreeSet<&str> = links(&text).filter(|target| record_number(target).is_some()).collect();
    for record in records {
        if !linked.contains(record.file.as_str()) {
            problems.push(format!("{readme} does not link {}. Add it to the index.", record.file));
        }
    }
    for target in linked {
        if !dir.join(target).is_file() {
            problems.push(format!("{readme} links {target}, which does not exist. Fix or remove the link."));
        }
    }
}

/// The targets of the Markdown links in `text`, without a leading `./` or a trailing `#anchor`.
fn links(text: &str) -> impl Iterator<Item = &str> {
    text.split("](").skip(1).filter_map(|rest| {
        let target = &rest[..rest.find(')')?];
        let target = target.split('#').next().unwrap_or(target);
        Some(target.strip_prefix("./").unwrap_or(target))
    })
}
