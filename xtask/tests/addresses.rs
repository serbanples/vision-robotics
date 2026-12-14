//! Policy rule 10: no IPv4 address in the repository, apart from 127.0.0.1 and 0.0.0.0.
//!
//! The addresses here are made at run time from their octets, so this file never holds one (rule 10 scans it too).

mod common;

use common::{assert_one, good_workspace, problems, remove, write};

fn ip(a: u8, b: u8, c: u8, d: u8) -> String {
    format!("{a}.{b}.{c}.{d}")
}

fn sentence(file: &str, line: usize) -> String {
    format!(
        "{file}:{line} holds an IPv4 address. Network addresses never go in the repository (AGENTS.md: the station \
         archive's addresses never reach any output, log, fixture or doc); remove it, or use 127.0.0.1 in an example."
    )
}

#[test]
fn loopback_and_things_that_are_not_addresses_pass() {
    let dir = good_workspace();
    let text = "connect to 127.0.0.1:30004 or bind 0.0.0.0\nversions 1.2.3, 4.9.2 and 0.187.0\n\
                numbers 1.5e-3, -0.25 and 3.14159\n\
                five parts 1.2.3.4.5 and an out-of-range 999.1.1.1\n\
                <Property name=\"DetailedRevision\">4.9.2.10</Property> and \\\"DetailedRevision\\\">4.9.2.10\n";
    write(dir.path(), "docs/notes.md", text);
    assert_eq!(problems(dir.path()), Vec::<String>::new());
}

#[test]
fn an_address_fails_wherever_it_is() {
    let private = ip(10, 0, 0, 7);
    let public = ip(8, 8, 4, 4);
    let cases = [
        private.clone(),                        // the whole line
        format!("the arm is at {public}."),     // the end of a sentence
        format!("{{\"host\": \"{private}\"}}"), // inside JSON quotes
        format!("rtde://{private}:30004/"),     // with a port
        format!("line one\nline two {public}"), // on a later line
    ];
    for (i, text) in cases.iter().enumerate() {
        let dir = good_workspace();
        write(dir.path(), "config/station.toml", text);
        let line = if i == 4 { 2 } else { 1 };
        assert_one(dir.path(), &sentence("config/station.toml", line));
    }
}

#[test]
fn the_problem_never_repeats_the_address() {
    let dir = good_workspace();
    let address = ip(192, 168, 1, 23);
    write(dir.path(), "assets/oracle/x.json", &address);
    // assets/oracle has no PROVENANCE.md here, so rule 9 also reports; only rule 10's sentence matters.
    let p = problems(dir.path());
    assert!(p.contains(&sentence("assets/oracle/x.json", 1)), "{p:?}");
    assert!(p.iter().all(|s| !s.contains(&address)), "{p:?}");
}

#[test]
fn build_output_hidden_files_and_binaries_are_skipped() {
    let dir = good_workspace();
    let address = ip(10, 1, 2, 3);
    write(dir.path(), "target/debug/log.txt", &address);
    write(dir.path(), "runs/demo/log.txt", &address);
    write(dir.path(), ".local/vcmx/notes.txt", &address);
    write(dir.path(), "crates/foo/.hidden", &address);
    let binary = [address.as_bytes(), &[0, 0xff, 0xfe]].concat();
    std::fs::create_dir_all(dir.path().join("assets")).unwrap();
    std::fs::write(dir.path().join("assets/blob.bin"), binary).unwrap();
    assert_eq!(problems(dir.path()), Vec::<String>::new());
    // A nested folder named like a skipped one is still scanned.
    write(dir.path(), "docs/target/x.md", &address);
    assert_one(dir.path(), &sentence("docs/target/x.md", 1));
    remove(dir.path(), "docs/target/x.md");
    assert_eq!(problems(dir.path()), Vec::<String>::new());
}
