//! `cargo xtask assets fetch`: the archive copy checks the hash before keeping anything, and the Menagerie checkout is
//! sparse, at the commit, and not repeated. Menagerie is fetched from a local repository the test makes: no network.

use std::fs;
use std::path::Path;
use std::process::Command;

use clap::Parser;
use sha2::{Digest, Sha256};
use xtask::assets::{ARCHIVES, Outcome, copy_archive, fetch_menagerie};
use xtask::cli::{AssetsCommand, Cli, Command as Task};

fn sha(bytes: &[u8]) -> String {
    Sha256::digest(bytes).iter().map(|b| format!("{b:02x}")).collect()
}

// --- archives ---

#[test]
fn a_good_hash_copies_once() {
    let dir = tempfile::tempdir().unwrap();
    let from = dir.path().join("source.vcmx");
    fs::write(&from, b"archive bytes").unwrap();
    let to = dir.path().join(".local/vcmx/A.vcmx");
    assert_eq!(copy_archive(&from, &sha(b"archive bytes"), &to, "--vcmx"), Ok(Outcome::Done));
    assert_eq!(fs::read(&to).unwrap(), b"archive bytes");
    assert_eq!(copy_archive(&from, &sha(b"archive bytes"), &to, "--vcmx"), Ok(Outcome::AlreadyThere));
    assert_eq!(fs::read(&from).unwrap(), b"archive bytes", "the source is only read");
}

#[test]
fn a_wrong_hash_copies_nothing_and_names_both_hashes() {
    let dir = tempfile::tempdir().unwrap();
    let from = dir.path().join("source.vcmx");
    fs::write(&from, b"other bytes").unwrap();
    let to = dir.path().join(".local/vcmx/A.vcmx");
    let pinned = sha(b"archive bytes");
    let err = copy_archive(&from, &pinned, &to, "--vcmx").unwrap_err();
    assert!(err.contains(&sha(b"other bytes")) && err.contains(&pinned), "{err}");
    assert!(err.ends_with("so nothing was copied."), "{err}");
    assert!(!to.exists() && !to.with_extension("partial").exists(), "nothing is written");
}

#[test]
fn a_wrong_copy_in_place_is_replaced() {
    let dir = tempfile::tempdir().unwrap();
    let from = dir.path().join("source.vcmx");
    fs::write(&from, b"archive bytes").unwrap();
    let to = dir.path().join("A.vcmx");
    fs::write(&to, b"stale").unwrap();
    assert_eq!(copy_archive(&from, &sha(b"archive bytes"), &to, "--vcmx"), Ok(Outcome::Done));
    assert_eq!(fs::read(&to).unwrap(), b"archive bytes");
}

#[test]
fn a_missing_source_names_the_path_and_the_option() {
    let dir = tempfile::tempdir().unwrap();
    let from = dir.path().join("nowhere.vcmx");
    let err = copy_archive(&from, &sha(b"x"), &dir.path().join("A.vcmx"), "--second-vcmx").unwrap_err();
    assert!(err.contains(&from.display().to_string()) && err.contains("--second-vcmx <path>"), "{err}");
}

#[test]
fn the_pinned_archives_are_the_ones_m0_names() {
    let hashes: Vec<&str> = ARCHIVES.iter().map(|a| a.sha256).collect();
    let m0 =
        fs::read_to_string(Path::new(env!("CARGO_MANIFEST_DIR")).join("../docs/milestones/M0-foundations.md")).unwrap();
    for hash in hashes {
        assert!(m0.contains(&hash[..8]), "M0 doesn't name {hash}");
    }
}

// --- Menagerie ---

fn git(dir: &Path, args: &[&str]) -> String {
    let out = Command::new("git").arg("-C").arg(dir).args(args).output().unwrap();
    assert!(out.status.success(), "git {args:?}: {}", String::from_utf8_lossy(&out.stderr));
    String::from_utf8_lossy(&out.stdout).trim().to_owned()
}

/// A repository with three folders and two commits, serving filters and fetches by commit as GitHub does. Gives its
/// `file://` URL and both commits.
fn upstream(dir: &Path) -> (String, String, String) {
    fs::create_dir_all(dir).unwrap();
    git(dir, &["init", "--quiet"]);
    for (k, v) in [
        ("user.name", "Test"),
        ("user.email", "test@example.invalid"),
        ("uploadpack.allowFilter", "true"),
        ("uploadpack.allowAnySHA1InWant", "true"),
    ] {
        git(dir, &["config", k, v]);
    }
    for folder in ["keep_a", "keep_b", "other"] {
        fs::create_dir_all(dir.join(folder)).unwrap();
        fs::write(dir.join(folder).join("model.xml"), folder).unwrap();
    }
    git(dir, &["add", "."]);
    git(dir, &["commit", "--quiet", "-m", "first"]);
    let first = git(dir, &["rev-parse", "HEAD"]);
    fs::write(dir.join("keep_a/model.xml"), "changed").unwrap();
    git(dir, &["commit", "--quiet", "-am", "second"]);
    let second = git(dir, &["rev-parse", "HEAD"]);
    (format!("file://{}", dir.display()), first, second)
}

#[test]
fn menagerie_is_sparse_at_the_commit_and_fetched_once() {
    let tmp = tempfile::tempdir().unwrap();
    let (url, first, _second) = upstream(&tmp.path().join("upstream"));
    let dir = tmp.path().join(".local/menagerie");
    // An older commit than the tip, as the pin is.
    assert_eq!(fetch_menagerie(&url, &first, &["keep_a", "keep_b"], &dir), Ok(Outcome::Done));
    assert_eq!(git(&dir, &["rev-parse", "HEAD"]), first);
    assert_eq!(fs::read_to_string(dir.join("keep_a/model.xml")).unwrap(), "keep_a");
    assert!(dir.join("keep_b/model.xml").is_file());
    assert!(!dir.join("other").exists(), "only the sparse folders are checked out");
    assert_eq!(fetch_menagerie(&url, &first, &["keep_b", "keep_a"], &dir), Ok(Outcome::AlreadyThere));
}

#[test]
fn a_new_folder_or_commit_fetches_again() {
    let tmp = tempfile::tempdir().unwrap();
    let (url, first, second) = upstream(&tmp.path().join("upstream"));
    let dir = tmp.path().join("menagerie");
    fetch_menagerie(&url, &first, &["keep_a"], &dir).unwrap();
    assert_eq!(fetch_menagerie(&url, &first, &["keep_a", "other"], &dir), Ok(Outcome::Done));
    assert!(dir.join("other/model.xml").is_file());
    assert_eq!(fetch_menagerie(&url, &second, &["keep_a", "other"], &dir), Ok(Outcome::Done));
    assert_eq!(fs::read_to_string(dir.join("keep_a/model.xml")).unwrap(), "changed");
}

#[test]
fn a_commit_the_repository_doesnt_have_fails() {
    let tmp = tempfile::tempdir().unwrap();
    let (url, _, _) = upstream(&tmp.path().join("upstream"));
    let missing = "0123456789abcdef0123456789abcdef01234567";
    let err = fetch_menagerie(&url, missing, &["keep_a"], &tmp.path().join("menagerie")).unwrap_err();
    assert!(err.starts_with(&format!("could not fetch commit {missing} of {url}")), "{err}");
}

// --- command line ---

#[test]
fn assets_fetch_parses() {
    let cli = Cli::try_parse_from(["xtask", "assets", "fetch"]).unwrap();
    assert_eq!(cli.command, Task::Assets { action: AssetsCommand::Fetch { vcmx: None, second_vcmx: None } });
    let cli = Cli::try_parse_from(["xtask", "assets", "fetch", "--vcmx", "a.vcmx", "--second-vcmx", "b.vcmx"]).unwrap();
    assert_eq!(
        cli.command,
        Task::Assets {
            action: AssetsCommand::Fetch { vcmx: Some("a.vcmx".into()), second_vcmx: Some("b.vcmx".into()) }
        }
    );
    assert!(Cli::try_parse_from(["xtask", "assets"]).is_err(), "`assets` needs a task");
}
