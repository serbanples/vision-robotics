//! `cargo xtask`: Vision's task runner, a plain Rust binary so every task runs anywhere Rust does.
//!
//! Exit codes: 0 when the task succeeds, 1 when it fails, 2 for a usage error.

use std::io;
use std::path::{Path, PathBuf};
use std::process::ExitCode;

use clap::Parser;

use xtask::cli::{AssetsCommand, Cli, Command, StationCommand};
use xtask::{assets, check, compare, demo, jog, policy, station};

fn main() -> ExitCode {
    // On a usage error this prints the usage text and exits with code 2; `--help` exits with 0.
    let cli = Cli::parse();
    match cli.command {
        Command::Check => {
            let mut out = io::stdout().lock();
            match check::run(&check::steps(), &repo_root(), &policy::check, &mut check::RealExec, &mut out) {
                Ok(outcome) => ExitCode::from(outcome.exit_code()),
                Err(err) => {
                    eprintln!("cargo xtask check: could not write to stdout ({err}).");
                    ExitCode::FAILURE
                }
            }
        }
        Command::Assets { action: AssetsCommand::Fetch { vcmx, second_vcmx } } => {
            let Some(home) = std::env::var_os("HOME").map(PathBuf::from) else {
                eprintln!("cargo xtask assets fetch: HOME is not set, so the archives' default paths are unknown.");
                return ExitCode::FAILURE;
            };
            match assets::fetch(&repo_root(), &home, [vcmx, second_vcmx], &mut io::stdout().lock()) {
                Ok(()) => ExitCode::SUCCESS,
                Err(err) => {
                    eprintln!("cargo xtask assets fetch: {err}");
                    ExitCode::FAILURE
                }
            }
        }
        Command::Station { action } => {
            let root = repo_root();
            let mut out = String::new();
            let (task, result) = match action {
                StationCommand::Import { vcmx } => (
                    "import",
                    station::import(&root, &station::vcmx_path(&root, vcmx), &station::menagerie_path(&root), &mut out)
                        .map(drop),
                ),
                StationCommand::Compare { vcmx } => {
                    ("compare", compare::run(&root, &station::vcmx_path(&root, vcmx), &mut out).map(drop))
                }
                StationCommand::Check => ("check", station::run_check(&root, &mut out).map(drop)),
            };
            print!("{out}");
            match result {
                Ok(()) => ExitCode::SUCCESS,
                Err(err) => {
                    eprintln!("cargo xtask station {task}: {err}");
                    ExitCode::FAILURE
                }
            }
        }
        Command::JogReplay { vcmx } => {
            let root = repo_root();
            let mut out = String::new();
            let result = jog::run(&root, &station::vcmx_path(&root, vcmx), &mut out);
            finish("jog-replay", &out, result.map(drop))
        }
        Command::DemoRrd { out: path, vcmx } => {
            let root = repo_root();
            let mut out = String::new();
            let path = path.unwrap_or_else(|| root.join(demo::OUT));
            let result = demo::run(&root, &station::vcmx_path(&root, vcmx), &path, &mut out);
            finish("demo-rrd", &out, result.map(drop))
        }
    }
}

fn finish(task: &str, out: &str, result: Result<(), String>) -> ExitCode {
    print!("{out}");
    match result {
        Ok(()) => ExitCode::SUCCESS,
        Err(err) => {
            eprintln!("cargo xtask {task}: {err}");
            ExitCode::FAILURE
        }
    }
}

/// The repository root: the directory above this crate.
fn repo_root() -> PathBuf {
    let xtask_dir = Path::new(env!("CARGO_MANIFEST_DIR"));
    xtask_dir.parent().expect("xtask/ is one level below the repository root").to_path_buf()
}
