//! The `check` runner: the step list, and how it runs steps, with a fake executor in place of real commands.

use std::collections::HashMap;
use std::io;
use std::path::{Path, PathBuf};

use xtask::check::{Action, Exec, Exit, Outcome, RealExec, Step, run, steps};
use xtask::policy::Problem;

/// Records every call and answers with the result chosen for the command's first argument (`fmt`, `clippy`,
/// `test`). Commands without a chosen result succeed.
#[derive(Default)]
struct FakeExec {
    calls: Vec<(String, Vec<String>, PathBuf)>,
    results: HashMap<&'static str, Result<Exit, io::ErrorKind>>,
}

impl FakeExec {
    fn with(mut self, subcommand: &'static str, result: Result<Exit, io::ErrorKind>) -> Self {
        self.results.insert(subcommand, result);
        self
    }

    fn subcommands(&self) -> Vec<&str> {
        self.calls.iter().map(|(_, args, _)| args[0].as_str()).collect()
    }
}

impl Exec for FakeExec {
    fn run(&mut self, program: &str, args: &[&str], cwd: &Path) -> io::Result<Exit> {
        self.calls.push((program.to_owned(), args.iter().map(|a| a.to_string()).collect(), cwd.to_owned()));
        match self.results.get(args[0]) {
            None => Ok(Exit::Success),
            Some(Ok(exit)) => Ok(*exit),
            Some(Err(kind)) => Err(io::Error::from(*kind)),
        }
    }
}

fn no_problems(_: &Path) -> Vec<Problem> {
    Vec::new()
}

fn two_problems(_: &Path) -> Vec<Problem> {
    vec![Problem("first sentence.".to_owned()), Problem("second sentence.".to_owned())]
}

fn run_with(policy: &dyn Fn(&Path) -> Vec<Problem>, exec: &mut FakeExec) -> (Outcome, String) {
    let mut out = Vec::new();
    let outcome = run(&steps(), Path::new("/repo"), policy, exec, &mut out).expect("writing to a Vec never fails");
    (outcome, String::from_utf8(out).unwrap())
}

#[test]
fn step_list_is_policy_fmt_clippy_test_with_exact_commands() {
    let expected = vec![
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
    ];
    assert_eq!(steps(), expected);
}

#[test]
fn all_steps_pass_gives_green() {
    let mut exec = FakeExec::default();
    let (outcome, out) = run_with(&no_problems, &mut exec);
    assert_eq!(outcome, Outcome::Green);
    assert_eq!(outcome.exit_code(), 0);
    assert_eq!(exec.subcommands(), ["fmt", "clippy", "test"]);
    for name in ["policy", "fmt", "clippy", "test"] {
        assert!(out.contains(&format!("<== {name}: ok (")), "no ok line for {name} in:\n{out}");
    }
    assert!(out.contains("cargo xtask check: green (4 steps, "), "{out}");
}

#[test]
fn commands_run_in_the_repository_root_with_exact_arguments() {
    let mut exec = FakeExec::default();
    run_with(&no_problems, &mut exec);
    let root = PathBuf::from("/repo");
    let calls: Vec<_> = exec.calls.iter().map(|(p, a, c)| (p.as_str(), a.join(" "), c.clone())).collect();
    assert_eq!(
        calls,
        [
            ("cargo", "fmt --all --check".to_owned(), root.clone()),
            ("cargo", "clippy --workspace --all-targets --locked -- -D warnings".to_owned(), root.clone()),
            ("cargo", "test --workspace --locked".to_owned(), root),
        ]
    );
}

#[test]
fn failing_step_stops_the_run_and_is_named() {
    let mut exec = FakeExec::default().with("clippy", Ok(Exit::Failure(Some(101))));
    let (outcome, out) = run_with(&no_problems, &mut exec);
    assert_eq!(outcome, Outcome::Failed { step: "clippy" });
    assert_eq!(outcome.exit_code(), 1);
    assert_eq!(exec.subcommands(), ["fmt", "clippy"], "test must not run after clippy fails");
    assert!(out.contains("<== clippy: FAILED, exit code 101 ("), "{out}");
    assert!(out.ends_with("\ncargo xtask check: failed at step `clippy`.\n"), "{out}");
    assert!(!out.contains("==> test"), "{out}");
}

#[test]
fn first_command_failing_stops_before_the_rest() {
    let mut exec = FakeExec::default().with("fmt", Ok(Exit::Failure(Some(1))));
    let (outcome, _) = run_with(&no_problems, &mut exec);
    assert_eq!(outcome, Outcome::Failed { step: "fmt" });
    assert_eq!(exec.subcommands(), ["fmt"]);
}

#[test]
fn last_step_failing_fails_the_run() {
    let mut exec = FakeExec::default().with("test", Ok(Exit::Failure(Some(101))));
    let (outcome, _) = run_with(&no_problems, &mut exec);
    assert_eq!(outcome, Outcome::Failed { step: "test" });
    assert_eq!(exec.subcommands(), ["fmt", "clippy", "test"]);
}

#[test]
fn policy_problems_are_printed_and_stop_the_run_before_any_command() {
    let mut exec = FakeExec::default();
    let (outcome, out) = run_with(&two_problems, &mut exec);
    assert_eq!(outcome, Outcome::Failed { step: "policy" });
    assert!(exec.calls.is_empty(), "no command may run after the policy step fails");
    assert!(out.contains("  - first sentence.\n  - second sentence.\n"), "{out}");
    assert!(out.contains("<== policy: FAILED, 2 problems ("), "{out}");
}

#[test]
fn command_that_cannot_start_is_a_clear_failure() {
    let mut exec = FakeExec::default().with("fmt", Err(io::ErrorKind::NotFound));
    let (outcome, out) = run_with(&no_problems, &mut exec);
    assert_eq!(outcome, Outcome::Failed { step: "fmt" });
    assert_eq!(exec.subcommands(), ["fmt"]);
    assert!(
        out.contains("<== fmt: FAILED, could not start `cargo` (entity not found); is it installed and on PATH? ("),
        "{out}"
    );
}

#[test]
fn command_ended_by_a_signal_is_a_failure() {
    let mut exec = FakeExec::default().with("test", Ok(Exit::Failure(None)));
    let (outcome, out) = run_with(&no_problems, &mut exec);
    assert_eq!(outcome, Outcome::Failed { step: "test" });
    assert!(out.contains("<== test: FAILED, terminated by a signal ("), "{out}");
}

#[test]
fn real_exec_reports_exit_codes_and_missing_programs() {
    let dir = std::env::temp_dir();
    let mut exec = RealExec;
    assert_eq!(exec.run("sh", &["-c", "exit 0"], &dir).unwrap(), Exit::Success);
    assert_eq!(exec.run("sh", &["-c", "exit 3"], &dir).unwrap(), Exit::Failure(Some(3)));
    let err = exec.run("vision-no-such-program", &[], &dir).unwrap_err();
    assert_eq!(err.kind(), io::ErrorKind::NotFound);
}
