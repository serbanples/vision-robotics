//! `cargo xtask check`: the steps, as data, and the runner that executes them in order.

use std::io::{self, Write};
use std::path::Path;
use std::process::Command;
use std::time::Instant;

use crate::policy::Problem;

/// What a step does.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Action {
    /// Check the repo rules in [`crate::policy`], in-process.
    Policy,
    /// Run an external command in the repository root.
    Run {
        /// The program, found on PATH.
        program: &'static str,
        /// Its arguments.
        args: &'static [&'static str],
    },
}

/// One step of `cargo xtask check`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Step {
    /// Short name, printed in the output and in the failure message.
    pub name: &'static str,
    /// What the step does.
    pub action: Action,
}

/// The steps of `cargo xtask check`, in the order they run.
pub fn steps() -> Vec<Step> {
    vec![
        Step { name: "policy", action: Action::Policy },
        Step { name: "fmt", action: Action::Run { program: "cargo", args: &["fmt", "--all", "--check"] } },
        Step {
            name: "clippy",
            action: Action::Run {
                program: "cargo",
                args: &["clippy", "--workspace", "--all-targets", "--locked", "--", "-D", "warnings"],
            },
        },
        Step { name: "test", action: Action::Run { program: "cargo", args: &["test", "--workspace", "--locked"] } },
    ]
}

/// How a command ended.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Exit {
    /// Exit code 0.
    Success,
    /// Any other exit code, or `None` if a signal ended the process.
    Failure(Option<i32>),
}

/// Runs external commands. The real one starts processes; tests use a fake that records calls.
pub trait Exec {
    /// Runs `program` with `args` in `cwd`, with the caller's stdout and stderr, and waits for it. `Err` means the
    /// command could not be started at all.
    fn run(&mut self, program: &str, args: &[&str], cwd: &Path) -> io::Result<Exit>;
}

/// Starts real processes.
pub struct RealExec;

impl Exec for RealExec {
    fn run(&mut self, program: &str, args: &[&str], cwd: &Path) -> io::Result<Exit> {
        let status = Command::new(program).args(args).current_dir(cwd).status()?;
        Ok(if status.success() { Exit::Success } else { Exit::Failure(status.code()) })
    }
}

/// The result of a whole `check` run.
#[derive(Debug, PartialEq, Eq)]
pub enum Outcome {
    /// Every step passed.
    Green,
    /// The named step failed; the steps after it did not run.
    Failed {
        /// The failed step's name.
        step: &'static str,
    },
}

impl Outcome {
    /// The process exit code: 0 when green, 1 when a step failed. (Usage errors exit with 2, from the parser.)
    pub fn exit_code(&self) -> u8 {
        match self {
            Outcome::Green => 0,
            Outcome::Failed { .. } => 1,
        }
    }
}

/// Runs `steps` in order in `root`, printing each step's name, result and time to `out`, and stops at the first failure.
/// `policy` checks the repo rules; `exec` runs the commands. `Err` only means `out` could not be written.
pub fn run(
    steps: &[Step],
    root: &Path,
    policy: &dyn Fn(&Path) -> Vec<Problem>,
    exec: &mut dyn Exec,
    out: &mut dyn Write,
) -> io::Result<Outcome> {
    let started = Instant::now();
    for step in steps {
        let step_started = Instant::now();
        let failure = match &step.action {
            Action::Policy => {
                writeln!(out, "==> {}", step.name)?;
                let problems = policy(root);
                for problem in &problems {
                    writeln!(out, "  - {problem}")?;
                }
                match problems.len() {
                    0 => None,
                    1 => Some("1 problem".to_owned()),
                    n => Some(format!("{n} problems")),
                }
            }
            Action::Run { program, args } => {
                writeln!(out, "==> {}: {program} {}", step.name, args.join(" "))?;
                // The command writes straight to the terminal; flush first so the output stays in order.
                out.flush()?;
                match exec.run(program, args, root) {
                    Ok(Exit::Success) => None,
                    Ok(Exit::Failure(Some(code))) => Some(format!("exit code {code}")),
                    Ok(Exit::Failure(None)) => Some("terminated by a signal".to_owned()),
                    Err(err) => Some(format!("could not start `{program}` ({err}); is it installed and on PATH?")),
                }
            }
        };
        let seconds = step_started.elapsed().as_secs_f64();
        match failure {
            None => writeln!(out, "<== {}: ok ({seconds:.2}s)", step.name)?,
            Some(why) => {
                writeln!(out, "<== {}: FAILED, {why} ({seconds:.2}s)", step.name)?;
                writeln!(out, "\ncargo xtask check: failed at step `{}`.", step.name)?;
                return Ok(Outcome::Failed { step: step.name });
            }
        }
    }
    let seconds = started.elapsed().as_secs_f64();
    writeln!(out, "\ncargo xtask check: green ({} steps, {seconds:.2}s).", steps.len())?;
    Ok(Outcome::Green)
}
