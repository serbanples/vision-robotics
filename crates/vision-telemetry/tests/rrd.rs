//! M0 §6 row 15: a session is written to an `.rrd`, read back with the SDK's decoder, and checked.

#![allow(clippy::unwrap_used, clippy::panic, clippy::indexing_slicing, missing_docs)]

mod common;

use std::collections::BTreeMap;
use std::path::PathBuf;
use std::sync::OnceLock;

use common::{Logged, by_path, decode};
use rerun::components::{AlbedoFactor, Blob, Radius};
use vision_station::CollisionPair;
use vision_telemetry::paths::{self, BODIES};
use vision_telemetry::{EventLevel, EventScope, Telemetry, TelemetryConfig, TelemetryError};
use vision_types::{
    ArmId, Commanded, Measured, SessionId, SessionTime, Simulated, Source, SourceKind, Stamped, UnixTime,
};

const T0_WALL: i64 = 1_765_000_000_000_000_000;
const MS: u64 = 1_000_000;

fn sample<S: SourceKind>(arm: &str, q: [f64; 6], t_ms: u64, seq: u64) -> Stamped<[f64; 6], S> {
    Stamped {
        value: q,
        source: S::default(),
        arm: ArmId::from(arm),
        seq,
        t_mono: SessionTime(t_ms * MS),
        t_wall: UnixTime(T0_WALL + (t_ms * MS) as i64),
        session: SessionId::from("test-session"),
    }
}

struct Session {
    _dir: tempfile::TempDir,
    rrd: PathBuf,
    chunks: Vec<Logged>,
    paths: BTreeMap<String, Vec<Logged>>,
    measured_logged: usize,
    dropped: u64,
}

fn session() -> &'static Session {
    static S: OnceLock<Session> = OnceLock::new();
    S.get_or_init(|| {
        let dir = tempfile::tempdir().unwrap();
        let rrd = dir.path().join("runs/test-session/session.rrd");
        let cfg = TelemetryConfig { session: "test-session".to_owned(), rrd: Some(rrd.clone()), grpc: None };
        let station = common::station();
        let mut t = Telemetry::start(&cfg, &station, &common::assets()).unwrap();
        let home = station.home();
        // 1 kHz of measured joints on ur5e-4 for 1 s.
        let mut measured_logged = 0;
        for i in 0..1000u64 {
            let mut q = home[0];
            q[0] += (i as f64 * 0.001).sin() * 0.5;
            measured_logged += usize::from(t.log_joints(&sample::<Measured>("ur5e-4", q, i, i)).unwrap());
        }
        // Older than the last one logged: dropped.
        assert!(!t.log_joints(&sample::<Measured>("ur5e-4", home[0], 500, 1000)).unwrap());
        for i in 0..10u64 {
            t.log_joints(&sample::<Commanded>("ur5e-4", home[0], i * 20, i)).unwrap();
        }
        for i in 0..5u64 {
            t.log_joints(&sample::<Simulated>("ur10e", home[4], i * 20, i)).unwrap();
        }
        let unknown = t.log_joints(&sample::<Measured>("ur7", home[0], 0, 0)).unwrap_err();
        assert!(matches!(unknown, TelemetryError::UnknownArm(ref a) if a == "ur7"), "{unknown}");
        // One collision state with a pair, then one without.
        let set = station.shape_set();
        let pair = CollisionPair {
            a: station.shape_index("ur5e-4-forearm-0").unwrap(),
            b: station.shape_index(station.def().equipment[0].boxes[0].id.as_str()).unwrap(),
        };
        let wall = |ms: u64| UnixTime(T0_WALL + (ms * MS) as i64);
        t.log_collisions(&home, &set, &[pair], SessionTime(100 * MS), wall(100)).unwrap();
        t.log_collisions(&home, &set, &[], SessionTime(200 * MS), wall(200)).unwrap();
        let arm = ArmId::from("ur5e-4");
        t.log_workspace(&arm, [-0.8, -0.8, -0.1], [0.8, 0.8, 1.0]).unwrap();
        t.log_loop_period(&arm, 2000.0, SessionTime(10 * MS), wall(10)).unwrap();
        t.log_event(EventScope::Arm(&arm), EventLevel::Info, "connected (simulated)", SessionTime(0), wall(0)).unwrap();
        t.log_event(EventScope::Shield(&arm), EventLevel::Warn, "target refused", SessionTime(MS), wall(1)).unwrap();
        t.log_event(EventScope::Session, EventLevel::Error, "session ended", SessionTime(2 * MS), wall(2)).unwrap();
        t.flush().unwrap();
        let dropped = t.dropped();
        drop(t);
        let chunks = decode(&rrd);
        let paths = by_path(&chunks);
        println!("the .rrd is {} bytes", std::fs::metadata(&rrd).unwrap().len());
        Session { _dir: dir, rrd, chunks, paths, measured_logged, dropped }
    })
}

fn rows(path: &str) -> usize {
    session().paths.get(path).map_or(0, |c| c.iter().filter(|c| !c.is_static).map(|c| c.rows).sum())
}

fn has_static(path: &str, component: &str) -> bool {
    session()
        .paths
        .get(path)
        .is_some_and(|c| c.iter().any(|c| c.is_static && c.components.iter().any(|x| x == component)))
}

#[test]
#[ignore = "needs the lab station data, which is not public"]
fn the_rrd_is_written_where_the_config_says() {
    let s = session();
    assert!(s.rrd.ends_with("runs/test-session/session.rrd"));
    assert!(std::fs::metadata(&s.rrd).unwrap().len() > 0);
    let cfg = TelemetryConfig::new("abc", std::path::Path::new("runs"));
    assert_eq!(cfg.rrd.as_deref(), Some(std::path::Path::new("runs/abc/session.rrd")));
    assert_eq!(cfg.grpc, Some(vision_telemetry::GrpcConfig { bind: "127.0.0.1".to_owned(), port: 9876 }));
}

#[test]
#[ignore = "needs the lab station data, which is not public"]
fn the_station_is_static_and_complete() {
    let s = session();
    let glb = std::fs::read(common::root().join("assets/station/station.glb")).unwrap();
    let blob_id = rerun::Asset3D::descriptor_blob().component;
    let station = &s.paths[paths::STATION];
    let blobs: Vec<Vec<u8>> = station
        .iter()
        .filter(|c| c.is_static)
        .flat_map(|c| c.chunk.iter_component::<Blob>(blob_id).map(|b| b.as_slice()[0].to_vec()).collect::<Vec<_>>())
        .collect();
    assert_eq!(blobs, vec![glb], "world/station holds station.glb's bytes");
    let station_def = common::station();
    let def = station_def.def();
    for e in &def.equipment {
        for b in &e.boxes {
            assert!(has_static(&paths::station_proxy(b.id.as_str()), "Boxes3D:half_sizes"), "{}", b.id);
        }
    }
    for o in &def.objects {
        for b in &o.boxes {
            assert!(has_static(&paths::object(o.id.as_str(), b.id.as_str()), "Boxes3D:half_sizes"), "{}", b.id);
        }
    }
    for a in &def.arms {
        assert!(has_static(&paths::arm(a.id.as_str()), "Transform3D:translation"), "{}", a.id);
        for c in &a.link_capsules {
            assert!(
                has_static(&paths::proxy(a.id.as_str(), c.frame.into(), c.id.as_str()), "Capsules3D:radii"),
                "{}",
                c.id
            );
        }
        for b in &a.attachments {
            assert!(has_static(&paths::proxy(a.id.as_str(), 6, b.id.as_str()), "Boxes3D:half_sizes"), "{}", b.id);
        }
    }
}

/// The arm-and-source pairs with anything under `world/arms/{arm}/{source}`.
fn drawn() -> Vec<(String, String)> {
    let mut out: Vec<(String, String)> = session()
        .paths
        .keys()
        .filter_map(|p| {
            let rest = p.strip_prefix("world/arms/")?;
            let mut parts = rest.split('/');
            let (arm, source) = (parts.next()?, parts.next()?);
            Source::ALL.iter().any(|s| s.as_str() == source).then(|| (arm.to_owned(), source.to_owned()))
        })
        .collect();
    out.dedup();
    out.sort();
    out.dedup();
    out
}

#[test]
#[ignore = "needs the lab station data, which is not public"]
fn each_source_is_drawn_on_its_own_paths_only() {
    assert_eq!(
        drawn(),
        [("ur10e", "simulated"), ("ur5e-4", "commanded"), ("ur5e-4", "measured")]
            .map(|(a, s)| (a.to_owned(), s.to_owned()))
    );
    for (arm, source) in [("ur5e-4", Source::Measured), ("ur5e-4", Source::Commanded), ("ur10e", Source::Simulated)] {
        let meshes = session()
            .paths
            .keys()
            .filter(|p| {
                p.starts_with(&format!("{}/", paths::arm_source(arm, source)))
                    && has_static(p, "Mesh3D:vertex_positions")
            })
            .count();
        assert_eq!(meshes, 20, "{arm} {source}");
    }
    // Measured and commanded samples land on their own paths: 50 logged measured, 10 commanded.
    for k in 0..BODIES.len() {
        assert_eq!(rows(&paths::body("ur5e-4", Source::Measured, k)), 50);
        assert_eq!(rows(&paths::body("ur5e-4", Source::Commanded, k)), 10);
    }
    assert_eq!(rows(&paths::joint("ur5e-4", 0, Source::Measured)), 50);
    assert_eq!(rows(&paths::joint("ur5e-4", 0, Source::Commanded)), 10);
    assert_eq!(rows(&paths::joint("ur10e", 5, Source::Simulated)), 5);
    assert_eq!(rows(&paths::tcp("ur5e-4", Source::Measured)), 50);
    assert_eq!(rows(&paths::tcp_trail("ur5e-4", Source::Measured)), 50);
    assert_eq!(rows(&paths::tcp_speed("ur5e-4", Source::Measured)), 49);
}

#[test]
#[ignore = "needs the lab station data, which is not public"]
fn ghosts_are_translucent() {
    let alpha = |path: String| {
        let id = rerun::Mesh3D::descriptor_albedo_factor().component;
        session().paths[&path]
            .iter()
            .flat_map(|c| {
                c.chunk
                    .iter_component::<AlbedoFactor>(id)
                    .map(|a| (a.as_slice()[0].0.0 & 0xff) as u8)
                    .collect::<Vec<_>>()
            })
            .collect::<Vec<u8>>()
    };
    assert_eq!(alpha(paths::geom("ur5e-4", Source::Measured, 3, "forearm_0")), vec![255]);
    assert_eq!(alpha(paths::geom("ur5e-4", Source::Commanded, 3, "forearm_0")), vec![89]);
    assert_eq!(alpha(paths::geom("ur10e", Source::Simulated, 3, "forearm_0")), vec![255]);
}

#[test]
#[ignore = "needs the lab station data, which is not public"]
fn transforms_are_decimated_to_50_hz_and_late_samples_dropped() {
    let s = session();
    assert_eq!(s.measured_logged, 50, "1,000 samples in 1 s at 1 kHz");
    assert_eq!(s.dropped, 1);
}

#[test]
#[ignore = "needs the lab station data, which is not public"]
fn every_sample_carries_both_clocks() {
    for (path, chunks) in &session().paths {
        for c in chunks.iter().filter(|c| !c.is_static) {
            assert_eq!(c.timelines, ["log_time", "session_time"], "{path}");
        }
    }
}

#[test]
#[ignore = "needs the lab station data, which is not public"]
fn collisions_are_drawn_then_cleared() {
    let id = rerun::Capsules3D::descriptor_radii().component;
    let per_row: Vec<usize> = session().paths[paths::COLLISIONS]
        .iter()
        .flat_map(|c| c.chunk.iter_component::<Radius>(id).map(|r| r.as_slice().len()).collect::<Vec<_>>())
        .collect();
    assert_eq!(per_row, vec![1, 0], "one capsule, then none");
    let boxes = rerun::Boxes3D::descriptor_half_sizes().component;
    let per_row: Vec<usize> = session().paths[paths::COLLISIONS]
        .iter()
        .flat_map(|c| {
            c.chunk
                .iter_component::<rerun::components::HalfSize3D>(boxes)
                .map(|r| r.as_slice().len())
                .collect::<Vec<_>>()
        })
        .collect();
    assert_eq!(per_row, vec![1, 0], "one box, then none");
    for k in 0..7 {
        assert_eq!(rows(&paths::proxy_frame("ur5e-4", k)), 2);
    }
}

#[test]
#[ignore = "needs the lab station data, which is not public"]
fn events_plots_and_the_workspace_are_logged() {
    assert_eq!(rows(&paths::arm_events("ur5e-4")), 1);
    assert_eq!(rows(&paths::shield_events("ur5e-4")), 1);
    assert_eq!(rows(paths::SESSION_EVENTS), 1);
    assert_eq!(rows(&paths::loop_period("ur5e-4")), 1);
    assert!(has_static(&paths::workspace("ur5e-4"), "Boxes3D:half_sizes"));
}

/// Each blueprint view's display name, with its content queries.
fn blueprint_views() -> BTreeMap<String, Vec<String>> {
    let blueprint: Vec<&Logged> = session().chunks.iter().filter(|c| c.blueprint).collect();
    let mut names: BTreeMap<String, String> = BTreeMap::new();
    let mut queries: BTreeMap<String, Vec<String>> = BTreeMap::new();
    for c in &blueprint {
        for n in c.chunk.iter_component::<rerun::components::Name>("ViewBlueprint:display_name".into()) {
            names.insert(c.path.clone(), n.as_slice()[0].to_string());
        }
        for q in c.chunk.iter_component::<rerun::blueprint::components::QueryExpression>("ViewContents:query".into()) {
            queries.entry(c.path.clone()).or_default().extend(q.as_slice().iter().map(|x| x.0.to_string()));
        }
    }
    names
        .into_iter()
        .map(|(path, name)| {
            let q = queries.iter().filter(|(p, _)| p.starts_with(&path)).flat_map(|(_, q)| q.clone()).collect();
            (name, q)
        })
        .collect()
}

#[test]
#[ignore = "needs the lab station data, which is not public"]
fn the_blueprint_is_in_the_rrd() {
    let views = blueprint_views();
    let names: Vec<&str> = views.keys().map(String::as_str).collect();
    assert_eq!(
        names,
        [
            "Collision proxies",
            "Events",
            "Station",
            "ur10e joints",
            "ur5e joints",
            "ur5e-2 joints",
            "ur5e-3 joints",
            "ur5e-4 joints"
        ]
    );
    assert_eq!(views["Station"], vision_telemetry::blueprint::STATION_VIEW);
    assert_eq!(views["Collision proxies"], vision_telemetry::blueprint::PROXIES_VIEW);
    assert!(
        views["Station"].iter().any(|q| q.starts_with('-') && q.contains("proxies")),
        "the Station view leaves the proxies out"
    );
}
