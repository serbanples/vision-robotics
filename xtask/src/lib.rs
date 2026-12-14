//! Vision's task runner, as a library: the command line, the `check` runner, the repo policy rules and `assets fetch`. The `xtask`
//! binary (`cargo xtask`) is a thin wrapper around it, and the tests in `tests/` use it directly.

pub mod assets;
pub mod check;
pub mod cli;
pub mod compare;
pub mod demo;
pub mod jog;
pub mod policy;
pub mod station;

/// Writes `bytes` to `path` so a reader sees the old file or the new one, never a partial one: the bytes go to a
/// temporary file in the same directory, which is then renamed over `path`. Tests read the committed reports while
/// other tests run the commands that rewrite them (M1 step 2 found that race in a clean gate).
pub fn write_atomic(path: &std::path::Path, bytes: &[u8]) -> std::io::Result<()> {
    let name = path.file_name().ok_or_else(|| std::io::Error::other(format!("{} has no file name", path.display())))?;
    let mut tmp_name = std::ffi::OsString::from(".");
    tmp_name.push(name);
    tmp_name.push(format!(".{}.tmp", std::process::id()));
    let tmp = path.with_file_name(tmp_name);
    std::fs::write(&tmp, bytes)?;
    std::fs::rename(&tmp, path).inspect_err(|_| {
        let _ = std::fs::remove_file(&tmp);
    })
}
