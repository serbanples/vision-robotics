#![allow(clippy::unwrap_used, missing_docs)]

use vision_telemetry::paths::{self, BODIES};
use vision_types::Source;

#[test]
fn every_path_is_spelled_as_planned() {
    let s = Source::Measured;
    assert_eq!(paths::STATION, "world/station");
    assert_eq!(paths::station_proxy("table-a-box-0"), "world/station/proxies/table-a-box-0");
    assert_eq!(paths::object("cube-1", "cube-1-box-0"), "world/objects/cube-1/cube-1-box-0");
    assert_eq!(paths::arm("ur5e-4"), "world/arms/ur5e-4");
    assert_eq!(paths::arm_source("ur5e-4", s), "world/arms/ur5e-4/measured");
    assert_eq!(paths::body("ur5e-4", s, 0), "world/arms/ur5e-4/measured/base");
    assert_eq!(paths::body("ur5e-4", s, 6), "world/arms/ur5e-4/measured/wrist-3");
    assert_eq!(paths::geom("ur5e-4", s, 3, "forearm_2"), "world/arms/ur5e-4/measured/forearm/forearm_2");
    assert_eq!(paths::tcp("ur5e-4", s), "world/arms/ur5e-4/measured/tcp");
    assert_eq!(paths::tcp_trail("ur5e-4", s), "world/arms/ur5e-4/measured/tcp_trail");
    assert_eq!(paths::proxy_frame("ur5e-4", 2), "world/arms/ur5e-4/proxies/link_2");
    assert_eq!(paths::proxy("ur5e-4", 2, "ur5e-4-upper-arm-0"), "world/arms/ur5e-4/proxies/link_2/ur5e-4-upper-arm-0");
    assert_eq!(paths::workspace("ur5e-4"), "world/arms/ur5e-4/shield/workspace");
    assert_eq!(paths::COLLISIONS, "world/collisions");
    assert_eq!(paths::joint("ur5e-4", 0, s), "plots/ur5e-4/q/0/measured");
    assert_eq!(paths::tcp_speed("ur5e-4", s), "plots/ur5e-4/tcp_speed/measured");
    assert_eq!(paths::loop_period("ur5e-4"), "plots/ur5e-4/loop_period_us");
    assert_eq!(paths::arm_events("ur5e-4"), "events/ur5e-4");
    assert_eq!(paths::shield_events("ur5e-4"), "events/shield/ur5e-4");
    assert_eq!(paths::SESSION_EVENTS, "events/session");
    assert_eq!(BODIES.len(), 7);
}

/// Every path that carries a source, for one source.
fn sourced(s: Source) -> Vec<String> {
    let mut v = vec![paths::arm_source("a", s), paths::tcp("a", s), paths::tcp_trail("a", s), paths::tcp_speed("a", s)];
    v.extend((0..7).map(|k| paths::body("a", s, k)));
    v.extend((0..7).map(|k| paths::geom("a", s, k, "g")));
    v.extend((0..6).map(|j| paths::joint("a", j, s)));
    v
}

#[test]
fn no_two_sources_share_a_path() {
    for (i, a) in Source::ALL.iter().enumerate() {
        for b in Source::ALL.iter().skip(i + 1) {
            for (x, y) in sourced(*a).iter().zip(sourced(*b)) {
                assert_ne!(*x, y, "{a} and {b}");
                assert!(!y.starts_with(&format!("{x}/")) && !x.starts_with(&format!("{y}/")), "{x} nests {y}");
            }
        }
    }
}

#[test]
#[ignore = "needs the lab station data, which is not public"]
fn station_ids_need_no_escaping() {
    let def = vision_station::Station::load(
        &std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../config/station.toml"),
    )
    .unwrap();
    let mut ids: Vec<String> = def.shapes().iter().map(|s| s.id.0.clone()).collect();
    ids.extend(def.arms().iter().map(|a| a.id.as_str().to_owned()));
    for id in ids {
        let path = paths::proxy("arm", 1, &id);
        let parsed = re_log_types::EntityPath::parse_strict(&path).unwrap_or_else(|e| panic!("{path}: {e}"));
        assert_eq!(parsed.to_string().trim_start_matches('/'), path);
    }
}
