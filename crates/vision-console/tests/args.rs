//! The console's command line (M1 step 1).

use vision_console::{ArgsError, DEFAULT_URL, parse_args};

fn args(a: &[&str]) -> Vec<String> {
    a.iter().map(|s| (*s).to_owned()).collect()
}

#[test]
fn no_arguments_follow_telemetrys_local_server() {
    assert_eq!(parse_args(&[]), Ok(DEFAULT_URL.to_owned()));
    assert_eq!(DEFAULT_URL, "rerun+http://127.0.0.1:9876/proxy");
}

#[test]
fn rerun_takes_only_rerun_urls() {
    assert_eq!(
        parse_args(&args(&["--rerun", "rerun+https://lab:9876/proxy"])),
        Ok("rerun+https://lab:9876/proxy".to_owned())
    );
    for bad in ["http://127.0.0.1:9876/proxy", "127.0.0.1:9876", ""] {
        assert!(matches!(parse_args(&args(&["--rerun", bad])), Err(ArgsError::Url(_))), "{bad}");
    }
    assert_eq!(parse_args(&args(&["--rerun"])), Err(ArgsError::NoUrl));
}

#[test]
fn anything_else_is_refused() {
    assert_eq!(parse_args(&args(&["--core"])), Err(ArgsError::Extra("--core".to_owned())));
    assert_eq!(parse_args(&args(&["--rerun", DEFAULT_URL, "x"])), Err(ArgsError::Extra("x".to_owned())));
}
