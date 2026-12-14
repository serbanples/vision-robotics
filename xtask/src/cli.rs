//! Command-line definitions for `cargo xtask`.

use std::path::PathBuf;

use clap::{Parser, Subcommand};

/// Vision's task runner. Run it as `cargo xtask <command>` from anywhere in the repository.
#[derive(Debug, Parser)]
#[command(name = "cargo xtask", bin_name = "cargo xtask")]
pub struct Cli {
    /// The task to run.
    #[command(subcommand)]
    pub command: Command,
}

/// The tasks `cargo xtask` can run.
#[derive(Debug, PartialEq, Eq, Subcommand)]
pub enum Command {
    /// Run the repo policy checks, then `cargo fmt --check`, `cargo clippy -D warnings` and `cargo test`. Stops at the
    /// first failure.
    Check,
    /// Set up the gitignored `.local/` that some tests need.
    Assets {
        /// What to do.
        #[command(subcommand)]
        action: AssetsCommand,
    },
    /// Import the station archive into `config/station.toml`, and check it against megatron's reference.
    Station {
        /// What to do.
        #[command(subcommand)]
        action: StationCommand,
    },
    /// Replay megatron's recorded jog sessions through Vision's IK, compare them tick by tick, and write
    /// `docs/reports/jog-replay.md`. Fails on anything the comparison can't explain.
    JogReplay {
        /// The station archive (for megatron's robot ids), if not at `.local/vcmx/DIGITAL_TWIN.vcmx`.
        #[arg(long, value_name = "PATH")]
        vcmx: Option<PathBuf>,
    },
    /// Write the demo recording: the station, every arm at its saved pose, and the jog sessions replayed through
    /// Vision's IK, as simulated data.
    DemoRrd {
        /// Where to write it (default `runs/demo/station.rrd`).
        #[arg(long, value_name = "PATH")]
        out: Option<PathBuf>,
        /// The station archive (for megatron's robot ids), if not at `.local/vcmx/DIGITAL_TWIN.vcmx`.
        #[arg(long, value_name = "PATH")]
        vcmx: Option<PathBuf>,
    },
}

/// The `cargo xtask station` tasks.
#[derive(Debug, PartialEq, Eq, Subcommand)]
pub enum StationCommand {
    /// Convert the station archive into `config/station.toml` (never overwriting one that differs: the import then goes
    /// to `config/station.imported.toml`, with a diff report), and write `assets/station/station.glb`, the import
    /// report and the assets' provenance.
    Import {
        /// The station archive, if not at `.local/vcmx/DIGITAL_TWIN.vcmx`.
        #[arg(long, value_name = "PATH")]
        vcmx: Option<PathBuf>,
    },
    /// Compare `config/station.toml` with megatron's reference poses within 0.5 mm and 0.5°, and write
    /// `docs/reports/station-check.md`. Fails on any mismatch.
    Check,
    /// Compare the pairs megatron's link capsules find with the pairs `config/station.toml`'s link proxies find, and
    /// write `docs/reports/link-proxies.md`. Fails on a pair at the saved poses that no category explains.
    Compare {
        /// The station archive, if not at `.local/vcmx/DIGITAL_TWIN.vcmx`.
        #[arg(long, value_name = "PATH")]
        vcmx: Option<PathBuf>,
    },
}

/// The `cargo xtask assets` tasks.
#[derive(Debug, PartialEq, Eq, Subcommand)]
pub enum AssetsCommand {
    /// Check out MuJoCo Menagerie at the pinned commit into `.local/menagerie/`, and copy both station archives into
    /// `.local/vcmx/`, each checked against its pinned SHA-256.
    Fetch {
        /// The station archive, if not at ~/Work/miercuri/twin/DIGITAL_TWIN.vcmx.
        #[arg(long, value_name = "PATH")]
        vcmx: Option<PathBuf>,
        /// The second station archive, if not at ~/Work/proiect_miercuri/course/twin/DIGITAL_TWIN.vcmx.
        #[arg(long, value_name = "PATH")]
        second_vcmx: Option<PathBuf>,
    },
}
