//! M0 step 17: megatron's jog sessions replayed through Vision's IK.

#![allow(clippy::unwrap_used, clippy::indexing_slicing, missing_docs)]

use std::path::{Path, PathBuf};
use std::sync::OnceLock;

use xtask::jog::{
    AGREE_MM, Compared, MEGATRON_GAVE_UP, REPORT, START_MM, Session, Step, Stop, THREE_DEGREES, Tick, VISION_AT_LIMIT,
    compare, input_stops, report, run_all, sessions,
};

fn root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).parent().unwrap().to_path_buf()
}

fn archive() -> PathBuf {
    let p = root().join(".local/vcmx/DIGITAL_TWIN.vcmx");
    assert!(p.is_file(), "{} is missing: run `cargo xtask assets fetch`", p.display());
    p
}

type Replayed = Vec<(Compared, Vec<Step>)>;

fn replayed() -> &'static Replayed {
    static R: OnceLock<Replayed> = OnceLock::new();
    R.get_or_init(|| {
        let (_, ids) = xtask::compare::megatron_station(&archive()).unwrap();
        let station = xtask::compare::vision_station(&root()).unwrap();
        run_all(&station, &sessions(&root()).unwrap(), &ids).unwrap()
    })
}

#[test]
#[ignore = "needs the lab station data, which is not public"]
fn every_session_starts_on_megatrons_tcp() {
    let rows = replayed();
    assert_eq!(rows.len(), 93);
    for (c, _) in rows {
        assert!(c.start_mm <= START_MM, "{}: {} mm", c.name, c.start_mm);
    }
}

#[test]
#[ignore = "needs the lab station data, which is not public"]
fn while_both_continue_the_tcps_agree_and_every_stop_is_explained() {
    let rows = replayed();
    for (c, _) in rows {
        assert!(c.ok, "{}: {:?}", c.name, c.problem);
        assert!(c.max_mm <= AGREE_MM, "{}: {} mm", c.name, c.max_mm);
    }
    let max = rows.iter().map(|r| r.0.max_mm).fold(0.0f64, f64::max);
    let both: usize = rows.iter().map(|r| r.0.both).sum();
    println!("both continue on {both} ticks; largest TCP distance {max:.6} mm");
    // The scripted input stops happen on the same tick on both sides.
    for name in ["stop_elapsed", "stop_heartbeat_gap"] {
        let (c, _) = rows.iter().find(|r| r.0.name == name).unwrap();
        assert_eq!(c.megatron_stop, c.vision_stop.map(|v| v.0), "{name}");
        assert_eq!(c.vision_stop.map(|v| v.1), Some(Stop::Input), "{name}");
    }
}

#[test]
#[ignore = "needs the lab station data, which is not public"]
fn the_committed_report_is_current() {
    let rows: Vec<Compared> = replayed().iter().map(|r| r.0.clone()).collect();
    assert_eq!(report(&rows), std::fs::read_to_string(root().join(REPORT)).unwrap(), "run `cargo xtask jog-replay`");
}

#[test]
fn the_input_rule_is_megatrons() {
    assert!(!input_stops(400.0, 160.0, 20.0), "240 ms since the last heartbeat");
    assert!(!input_stops(410.0, 160.0, 20.0), "250 ms");
    assert!(input_stops(420.0, 160.0, 20.0), "260 ms");
    assert!(!input_stops(100.0, 80.0, 100.0), "elapsed 100 ms");
    assert!(input_stops(100.0, 80.0, 101.0), "elapsed 101 ms");
    assert!(input_stops(100.0, 80.0, 0.0), "elapsed 0");
    assert!(input_stops(100.0, 80.0, -20.0), "time going back");
}

fn synthetic(jogging: &[bool]) -> Session {
    Session {
        name: "synthetic".to_owned(),
        robot: "x".to_owned(),
        axis: 0,
        direction: 1.0,
        speed: 10.0,
        heartbeats: (1..=100).map(|i| 80.0 * f64::from(i)).collect(),
        ticks: jogging
            .iter()
            .enumerate()
            .map(|(k, j)| Tick { now: 20.0 * k as f64, joints: [0.0; 6], position: [k as f64, 0.0, 0.0], jogging: *j })
            .collect(),
    }
}

fn steps(jogging: &[bool], step_deg: f64, stop: Option<Stop>, at_limit: bool) -> Vec<Step> {
    jogging
        .iter()
        .enumerate()
        .map(|(k, j)| Step {
            q: [0.0; 6],
            position: [k as f64, 0.0, 0.0],
            jogging: *j,
            step_deg,
            stop: if !*j && (k == 0 || jogging[k - 1]) { stop } else { None },
            at_limit,
        })
        .collect()
}

#[test]
fn stop_differences_get_a_category_or_fail() {
    let s = synthetic(&[true, true, false, false]);
    let c = compare(&s, &steps(&[true, true, true, true], 4.0, None, false));
    assert_eq!((c.explained, c.ok), (Some(THREE_DEGREES), true));
    let c = compare(&s, &steps(&[true, true, true, true], 0.5, None, false));
    assert_eq!((c.explained, c.ok), (Some(MEGATRON_GAVE_UP), true));
    let s = synthetic(&[true, true, true, true]);
    let c = compare(&s, &steps(&[true, false, false, false], 0.5, Some(Stop::Ik), true));
    assert_eq!((c.explained, c.ok), (Some(VISION_AT_LIMIT), true));
    let c = compare(&s, &steps(&[true, false, false, false], 0.5, Some(Stop::Ik), false));
    assert_eq!((c.explained, c.ok), (None, false), "a Vision stop with no joint at a limit is unexplained");
    assert!(report(&[c]).contains("**fails:** Vision stopped (Ik) at tick 1"));
    // A TCP over the bound fails.
    let mut far = steps(&[true, true, true, true], 0.5, None, false);
    far[2].position[0] += 0.2;
    let c = compare(&s, &far);
    assert!(!c.ok && c.problem.unwrap().contains("0.2000 mm apart"));
}

#[test]
#[ignore = "needs the lab station data, which is not public"]
fn jog_replay_exits_0() {
    let out = std::process::Command::new(env!("CARGO_BIN_EXE_xtask")).arg("jog-replay").output().unwrap();
    assert_eq!(out.status.code(), Some(0), "{}", String::from_utf8_lossy(&out.stderr));
    assert!(String::from_utf8_lossy(&out.stdout).contains("Replayed 93 sessions; 0 failing."));
}
