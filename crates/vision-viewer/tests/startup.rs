#![allow(clippy::unwrap_used, missing_docs)]

#[test]
fn bad_arguments_exit_2_before_any_window_opens() {
    let out = std::process::Command::new(env!("CARGO_BIN_EXE_vision-viewer"))
        .arg("/nonexistent/missing.rrd")
        .output()
        .unwrap();
    assert_eq!(out.status.code(), Some(2));
    let stderr = String::from_utf8_lossy(&out.stderr);
    assert!(stderr.contains("vision-viewer: /nonexistent/missing.rrd doesn't exist"), "{stderr}");
}
