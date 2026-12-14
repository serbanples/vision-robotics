#![allow(clippy::unwrap_used, missing_docs)]

use std::path::PathBuf;

use vision_viewer::{ArgsError, DEFAULT_URL, Target, parse_args};

fn args(a: &[&str]) -> Vec<String> {
    a.iter().map(|s| (*s).to_owned()).collect()
}

#[test]
fn no_arguments_connect_to_telemetrys_local_server() {
    assert_eq!(parse_args(&[]), Ok(Target::Connect(DEFAULT_URL.to_owned())));
    assert_eq!(DEFAULT_URL, "rerun+http://127.0.0.1:9876/proxy");
}

#[test]
fn an_existing_rrd_opens_and_anything_else_is_refused() {
    let dir = tempfile::tempdir().unwrap();
    let rrd = dir.path().join("session.rrd");
    std::fs::write(&rrd, b"").unwrap();
    let path = rrd.display().to_string();
    assert_eq!(parse_args(&args(&[&path])), Ok(Target::File(rrd.clone())));
    let missing = dir.path().join("missing.rrd");
    let e = parse_args(&args(&[&missing.display().to_string()])).unwrap_err();
    assert_eq!(e, ArgsError::Missing(missing.clone()));
    assert!(e.to_string().contains("missing.rrd doesn't exist"), "{e}");
    let toml = dir.path().join("station.toml");
    std::fs::write(&toml, b"").unwrap();
    let e = parse_args(&args(&[&toml.display().to_string()])).unwrap_err();
    assert_eq!(e, ArgsError::NotRrd(toml));
    assert!(e.to_string().contains("is not an .rrd recording"), "{e}");
    assert_eq!(Target::File(PathBuf::from("a/b.rrd")).as_url(), "a/b.rrd");
}

#[test]
fn connect_takes_only_rerun_urls() {
    for url in ["rerun+http://127.0.0.1:9876/proxy", "rerun+https://example.org:443/proxy"] {
        assert_eq!(parse_args(&args(&["--connect", url])), Ok(Target::Connect(url.to_owned())));
    }
    for url in ["http://127.0.0.1:9876/proxy", "127.0.0.1:9876", "rerun://x"] {
        let e = parse_args(&args(&["--connect", url])).unwrap_err();
        assert_eq!(e, ArgsError::BadUrl(url.to_owned()));
        assert!(e.to_string().contains("is not a Rerun server URL"), "{e}");
    }
    assert_eq!(parse_args(&args(&["--connect"])), Err(ArgsError::NoUrl));
}

#[test]
fn extra_arguments_are_refused() {
    let e = parse_args(&args(&["--connect", DEFAULT_URL, "more"])).unwrap_err();
    assert_eq!(e, ArgsError::Extra("more".to_owned()));
    assert!(e.to_string().contains("usage is vision-viewer"), "{e}");
}
