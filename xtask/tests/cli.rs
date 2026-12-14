//! The `xtask` command line: how arguments parse, and the real binary's help, usage errors and exit codes.

use std::process::{Command, Output};

use clap::error::ErrorKind;
use clap::{CommandFactory, Parser};
use xtask::cli::{Cli, Command as Task};

// --- parsing ---

#[test]
fn check_parses() {
    let cli = Cli::try_parse_from(["xtask", "check"]).expect("`check` should parse");
    assert_eq!(cli.command, Task::Check);
}

#[test]
fn unknown_command_fails_with_usage_text() {
    let err = Cli::try_parse_from(["xtask", "bogus"]).expect_err("`bogus` is not a command");
    assert_eq!(err.kind(), ErrorKind::InvalidSubcommand);
    let text = err.render().to_string();
    assert!(text.contains("Usage: cargo xtask <COMMAND>"), "no usage text in:\n{text}");
}

#[test]
fn missing_command_fails() {
    let err = Cli::try_parse_from(["xtask"]).expect_err("a command is required");
    assert_eq!(err.kind(), ErrorKind::DisplayHelpOnMissingArgumentOrSubcommand);
}

#[test]
fn extra_argument_to_check_fails() {
    let err = Cli::try_parse_from(["xtask", "check", "now"]).expect_err("`check` takes no arguments");
    assert_eq!(err.kind(), ErrorKind::UnknownArgument);
}

#[test]
fn help_lists_check() {
    let err = Cli::try_parse_from(["xtask", "--help"]).expect_err("--help exits through an error value");
    assert_eq!(err.kind(), ErrorKind::DisplayHelp);
    assert!(err.render().to_string().contains("check"));
}

#[test]
fn clap_definition_is_valid() {
    Cli::command().debug_assert();
}

// --- the real binary ---

fn xtask(args: &[&str]) -> Output {
    Command::new(env!("CARGO_BIN_EXE_xtask")).args(args).output().expect("the xtask binary should start")
}

#[test]
fn help_exits_0_and_lists_check() {
    let out = xtask(&["--help"]);
    assert_eq!(out.status.code(), Some(0));
    let stdout = String::from_utf8_lossy(&out.stdout);
    assert!(stdout.contains("check"), "{stdout}");
    assert!(stdout.contains("Usage: cargo xtask <COMMAND>"), "{stdout}");
}

#[test]
fn unknown_command_exits_2_with_usage_text() {
    let out = xtask(&["bogus"]);
    assert_eq!(out.status.code(), Some(2));
    let stderr = String::from_utf8_lossy(&out.stderr);
    assert!(stderr.contains("unrecognized subcommand 'bogus'"), "{stderr}");
    assert!(stderr.contains("Usage: cargo xtask <COMMAND>"), "{stderr}");
}

#[test]
fn missing_command_exits_2_with_usage_text() {
    let out = xtask(&[]);
    assert_eq!(out.status.code(), Some(2));
    let stderr = String::from_utf8_lossy(&out.stderr);
    assert!(stderr.contains("Usage: cargo xtask <COMMAND>"), "{stderr}");
}

#[test]
fn check_help_exits_0() {
    let out = xtask(&["check", "--help"]);
    assert_eq!(out.status.code(), Some(0));
    let stdout = String::from_utf8_lossy(&out.stdout);
    assert!(stdout.contains("Usage: cargo xtask check"), "{stdout}");
}
