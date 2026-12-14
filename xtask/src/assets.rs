//! `cargo xtask assets fetch`: sets up the gitignored `.local/` that some tests need.
//!
//! - **Menagerie:** a sparse, shallow checkout of MuJoCo Menagerie at the pinned commit, with the UR5e, UR10e and
//!   Robotiq 2F-85 folders, in `.local/menagerie/` (the commands M0 step 4 ran by hand).
//! - **The station archives:** both copied into `.local/vcmx/`, each checked against its pinned SHA-256 before the copy
//!   is kept. The sources are only read.
//!
//! What is already in place is left alone, so a second run fetches and copies nothing.

use std::fs;
use std::io::Write;
use std::path::{Path, PathBuf};
use std::process::Command;

use sha2::{Digest, Sha256};

/// MuJoCo Menagerie's repository.
pub const MENAGERIE_URL: &str = "https://github.com/google-deepmind/mujoco_menagerie.git";
/// The pinned commit (M0 step 4; M0 §5.6).
pub const MENAGERIE_COMMIT: &str = "370c43965323c0944b433b202aac5058b5f907a9";
/// The folders checked out (M0 §5.6).
pub const MENAGERIE_FOLDERS: [&str; 3] = ["robotiq_2f85", "universal_robots_ur10e", "universal_robots_ur5e"];

/// A station archive to copy into `.local/vcmx/`.
#[derive(Debug, Clone, Copy)]
pub struct ArchiveSource {
    /// Where it is by default, relative to the home folder.
    pub default: &'static str,
    /// Its SHA-256 (M0 §2).
    pub sha256: &'static str,
    /// Its name in `.local/vcmx/`.
    pub name: &'static str,
    /// The option that gives another path.
    pub flag: &'static str,
}

/// The two station archives (M0 §2): miercuri's, and the course copy that differs from it in 4 `PortIndex` values.
pub const ARCHIVES: [ArchiveSource; 2] = [
    ArchiveSource {
        default: "Work/miercuri/twin/DIGITAL_TWIN.vcmx",
        sha256: "65f9431801705d05abc3084d74a7d43adce81ada84d53a2f7fa8910146912126",
        name: "DIGITAL_TWIN.vcmx",
        flag: "--vcmx",
    },
    ArchiveSource {
        default: "Work/proiect_miercuri/course/twin/DIGITAL_TWIN.vcmx",
        sha256: "cfa71da490a664a5c27fcc22c7095848fbb536b635656b79cc234fad27a228e3",
        name: "DIGITAL_TWIN.second.vcmx",
        flag: "--second-vcmx",
    },
];

/// What a step did.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Outcome {
    /// It was already in place; nothing was done.
    AlreadyThere,
    /// It was fetched or copied.
    Done,
}

/// Runs the whole fetch: Menagerie, then each archive (from `paths[i]`, or its default under `home`).
pub fn fetch(root: &Path, home: &Path, paths: [Option<PathBuf>; 2], out: &mut dyn Write) -> Result<(), String> {
    let say = |out: &mut dyn Write, line: String| writeln!(out, "{line}").map_err(|e| format!("could not write ({e})"));
    let menagerie = root.join(".local/menagerie");
    let outcome = fetch_menagerie(MENAGERIE_URL, MENAGERIE_COMMIT, &MENAGERIE_FOLDERS, &menagerie)?;
    say(out, format!("menagerie: {} at {MENAGERIE_COMMIT}", describe(outcome, "fetched")))?;
    for (source, path) in ARCHIVES.iter().zip(paths) {
        let from = path.unwrap_or_else(|| home.join(source.default));
        let to = root.join(".local/vcmx").join(source.name);
        let outcome = copy_archive(&from, source.sha256, &to, source.flag)?;
        say(out, format!(".local/vcmx/{}: {}, SHA-256 {}", source.name, describe(outcome, "copied"), source.sha256))?;
    }
    Ok(())
}

fn describe(outcome: Outcome, done: &str) -> String {
    match outcome {
        Outcome::AlreadyThere => "already in place".to_owned(),
        Outcome::Done => done.to_owned(),
    }
}

/// Copies an archive to `to` if its SHA-256 is `sha256`. Nothing is written when it isn't. A copy already at `to` with
/// that hash is left alone.
pub fn copy_archive(from: &Path, sha256: &str, to: &Path, flag: &str) -> Result<Outcome, String> {
    if fs::read(to).is_ok_and(|bytes| sha256_hex(&bytes) == sha256) {
        return Ok(Outcome::AlreadyThere);
    }
    let bytes = fs::read(from).map_err(|e| {
        format!("the station archive {} could not be read ({e}); give its path with {flag} <path>.", from.display())
    })?;
    let actual = sha256_hex(&bytes);
    if actual != sha256 {
        return Err(format!(
            "{} has SHA-256 {actual}, not the pinned {sha256}; it is not the station archive Vision was built against, \
             so nothing was copied.",
            from.display()
        ));
    }
    let dir = to.parent().ok_or_else(|| format!("{} has no parent folder", to.display()))?;
    fs::create_dir_all(dir).map_err(|e| format!("{} could not be created ({e})", dir.display()))?;
    let partial = to.with_extension("partial");
    fs::write(&partial, &bytes).map_err(|e| format!("{} could not be written ({e})", partial.display()))?;
    fs::rename(&partial, to).map_err(|e| format!("{} could not be written ({e})", to.display()))?;
    Ok(Outcome::Done)
}

/// A sparse, shallow checkout of `commit` of `url` into `dir`, with only `folders`. A checkout already at that commit
/// with those folders is left alone. Fetching by commit needs the server to allow it, as GitHub does.
pub fn fetch_menagerie(url: &str, commit: &str, folders: &[&str], dir: &Path) -> Result<Outcome, String> {
    let git = |args: &[&str]| git(dir, args);
    if dir.join(".git").is_dir() {
        let head = git(&["rev-parse", "HEAD"]).unwrap_or_default();
        let mut listed: Vec<String> =
            git(&["sparse-checkout", "list"]).unwrap_or_default().lines().map(str::to_owned).collect();
        listed.sort();
        let mut wanted: Vec<String> = folders.iter().map(|f| f.to_string()).collect();
        wanted.sort();
        if head.trim() == commit && listed == wanted {
            return Ok(Outcome::AlreadyThere);
        }
    } else {
        fs::create_dir_all(dir).map_err(|e| format!("{} could not be created ({e})", dir.display()))?;
        git(&["init", "--quiet"])?;
    }
    if git(&["remote", "get-url", "origin"]).is_ok() {
        git(&["remote", "set-url", "origin", url])?;
    } else {
        git(&["remote", "add", "origin", url])?;
    }
    let mut sparse = vec!["sparse-checkout", "set"];
    sparse.extend(folders);
    git(&sparse)?;
    git(&["fetch", "--quiet", "--depth", "1", "--filter=blob:none", "origin", commit])
        .map_err(|e| format!("could not fetch commit {commit} of {url}: {e}"))?;
    git(&["-c", "advice.detachedHead=false", "checkout", "--quiet", "FETCH_HEAD"])?;
    let head = git(&["rev-parse", "HEAD"])?;
    if head.trim() != commit {
        return Err(format!("{} is at {} after the checkout, not {commit}.", dir.display(), head.trim()));
    }
    Ok(Outcome::Done)
}

/// Runs git in `dir`, giving its output, or its error output as the error.
fn git(dir: &Path, args: &[&str]) -> Result<String, String> {
    let output = Command::new("git")
        .arg("-C")
        .arg(dir)
        .args(args)
        .output()
        .map_err(|e| format!("git could not be run ({e}); is it installed?"))?;
    if output.status.success() {
        Ok(String::from_utf8_lossy(&output.stdout).into_owned())
    } else {
        Err(format!("`git {}` failed: {}", args.join(" "), String::from_utf8_lossy(&output.stderr).trim()))
    }
}

fn sha256_hex(bytes: &[u8]) -> String {
    Sha256::digest(bytes).iter().map(|b| format!("{b:02x}")).collect()
}
