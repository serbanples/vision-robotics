//! The station: each pair rule with a case it decides, the arguments it refuses, and the broadphase against megatron's
//! exhaustive loop.

mod common;

use std::fs;

use common::{megatron, root};
use proptest::prelude::*;
use vision_station::kernels::intersects;
use vision_station::{CollisionPair, Owner, Station, StationError};
use vision_types::{BoxProxy, EquipmentDef, EquipmentId, Pose, ShapeId, StationDef};

fn def() -> StationDef {
    megatron().def().clone()
}

fn at_home(station: &Station) -> (vision_station::ShapeSet, Vec<CollisionPair>) {
    let mut set = station.shape_set();
    let pairs = station.detect(&mut set);
    (set, pairs)
}

fn idx(station: &Station, id: &str) -> usize {
    station.shape_index(id).unwrap_or_else(|| panic!("no shape {id}"))
}

fn found(pairs: &[CollisionPair], a: usize, b: usize) -> bool {
    pairs.contains(&CollisionPair { a: a.min(b), b: a.max(b) })
}

#[test]
#[ignore = "needs the lab station data, which is not public"]
fn shapes_are_ordered_statics_then_each_arm() {
    let s = megatron();
    assert_eq!(s.shapes().len(), 224 + 5 * 7);
    assert!(s.shapes()[..224].iter().all(|i| i.owner == Owner::Static));
    let first = &s.shapes()[224];
    assert_eq!((first.id.as_str(), first.owner), ("ur5e-4-link-0", Owner::Arm { arm: 0, link: Some(0) }));
    assert_eq!(s.shapes()[230].owner, Owner::Arm { arm: 0, link: None });
}

#[test]
#[ignore = "needs the lab station data, which is not public"]
fn adjacent_links_are_skipped() {
    let s = megatron();
    let (set, pairs) = at_home(&s);
    let (l0, l1, l2) = (idx(&s, "ur5e-4-link-0"), idx(&s, "ur5e-4-link-1"), idx(&s, "ur5e-4-link-2"));
    assert!(intersects(&set.shapes()[l0], &set.shapes()[l1]), "adjacent links touch by construction");
    assert!(!s.allowed(l0, l1) && !found(&pairs, l0, l1));
    // Two apart: compared, and at home megatron finds this one too.
    assert!(s.allowed(l0, l2) && found(&pairs, l0, l2));
}

#[test]
#[ignore = "needs the lab station data, which is not public"]
fn two_attachments_of_one_arm_are_skipped() {
    let mut d = def();
    let mut copy = d.arms[0].attachments[0].clone();
    copy.id = ShapeId::from("ur5e-4-rg2-copy");
    d.arms[0].attachments.push(copy);
    let s = Station::new(&d).unwrap();
    let (set, pairs) = at_home(&s);
    let (a, b) = (idx(&s, "ur5e-4-rg2-5"), idx(&s, "ur5e-4-rg2-copy"));
    assert!(intersects(&set.shapes()[a], &set.shapes()[b]), "the copy overlaps the original");
    assert!(!s.allowed(a, b) && !found(&pairs, a, b));
}

#[test]
#[ignore = "needs the lab station data, which is not public"]
fn attachments_skip_links_4_and_5_only() {
    let s = megatron();
    let (set, pairs) = at_home(&s);
    let tool = idx(&s, "ur5e-4-rg2-5");
    let (l3, l4, l5) = (idx(&s, "ur5e-4-link-3"), idx(&s, "ur5e-4-link-4"), idx(&s, "ur5e-4-link-5"));
    assert!(intersects(&set.shapes()[tool], &set.shapes()[l5]), "the tool overlaps the last link by construction");
    assert!(!s.allowed(tool, l4) && !s.allowed(tool, l5) && !found(&pairs, tool, l5));
    assert!(s.allowed(tool, l3), "link 3 is still compared");
    // Another arm's links are compared with the tool, whatever their number.
    assert!(s.allowed(tool, idx(&s, "ur5e-3-link-5")));
}

#[test]
#[ignore = "needs the lab station data, which is not public"]
fn excluded_pairs_are_skipped_and_only_they() {
    let s = megatron();
    let (set, pairs) = at_home(&s);
    let (link, table) = (idx(&s, "ur5e-4-link-0"), idx(&s, "table-a-2-box-0"));
    assert!(intersects(&set.shapes()[link], &set.shapes()[table]), "the base stands in the table");
    assert!(!found(&pairs, link, table));
    let mut d = def();
    d.excluded_pairs.retain(|(a, _)| a.as_str() != "ur5e-4-link-0");
    let s = Station::new(&d).unwrap();
    let (_, pairs) = at_home(&s);
    assert!(found(&pairs, link, table), "without the exclusion it is found");
}

#[test]
#[ignore = "needs the lab station data, which is not public"]
fn static_shapes_are_never_compared() {
    let s = megatron();
    let (set, pairs) = at_home(&s);
    let touching = (0..224)
        .flat_map(|i| (i + 1..224).map(move |j| (i, j)))
        .filter(|&(i, j)| intersects(&set.shapes()[i], &set.shapes()[j]))
        .count();
    assert!(touching > 0, "cubes stand on tables");
    assert!(pairs.iter().all(|p| p.b >= 224), "every pair has an arm's shape");
}

#[test]
#[ignore = "needs the lab station data, which is not public"]
fn the_pairs_at_home_are_megatrons_15() {
    let s = megatron();
    let (_, pairs) = at_home(&s);
    let names: Vec<String> = pairs.iter().map(|p| format!("{} {}", s.shapes()[p.a].id, s.shapes()[p.b].id)).collect();
    assert_eq!(pairs.len(), 15, "{names:#?}");
}

/// One arm at the origin, its link 0 capsule (radius 0.125) touching a box (x from 0.125) exactly: every number is
/// exact in binary, so the bounding boxes touch exactly and the kernel's distance equals the radius.
#[test]
#[ignore = "needs the lab station data, which is not public"]
fn shapes_that_touch_exactly_collide() {
    let mut d = def();
    d.arms.truncate(1);
    let arm = &mut d.arms[0];
    arm.t_world_base = Pose { translation: [0.0; 3], rotation: [0.0, 0.0, 0.0, 1.0] };
    arm.link_capsules[0].radius = 0.125;
    d.excluded_pairs.clear();
    d.objects.clear();
    d.equipment = vec![EquipmentDef {
        id: EquipmentId::from("plate"),
        name: "Plate".to_owned(),
        kind: "Plate".to_owned(),
        pose: Pose { translation: [0.375, 0.0, 0.0625], rotation: [0.0, 0.0, 0.0, 1.0] },
        boxes: vec![BoxProxy {
            id: ShapeId::from("plate-box-0"),
            name: "Plate".to_owned(),
            pose: Pose { translation: [0.0; 3], rotation: [0.0, 0.0, 0.0, 1.0] },
            size: [0.5, 0.5, 0.0625],
        }],
    }];
    let s = Station::new(&d).unwrap();
    let mut set = s.shape_set();
    let (plate, link) = (idx(&s, "plate-box-0"), idx(&s, "ur5e-4-link-0"));
    assert_eq!(set.aabbs()[link].max.x, set.aabbs()[plate].min.x, "the bounds touch exactly");
    assert_eq!(s.clearance(&set, link, plate), Some(0.0));
    let pairs = s.detect(&mut set);
    assert!(found(&pairs, link, plate), "{pairs:?}");
    assert_eq!(pairs, s.detect_exhaustive(&set));
}

#[test]
#[ignore = "needs the lab station data, which is not public"]
fn bad_joints_are_refused() {
    let s = megatron();
    let mut set = s.shape_set();
    let before = set.clone();
    let err = s.update(&mut set, &s.home()[..4]).unwrap_err();
    assert!(err.to_string().contains("4 joint vectors were given for 5 arms"), "{err}");
    let mut q = s.home();
    q[2][3] = f64::NAN;
    assert!(s.update(&mut set, &q).unwrap_err().to_string().contains("arm 2's joints are not all finite"));
    assert_eq!(set, before, "nothing moved");
    let other = Station::new(&{
        let mut d = def();
        d.arms.truncate(1);
        d.excluded_pairs.retain(|(a, _)| a.as_str().starts_with("ur5e-4"));
        d
    })
    .unwrap();
    assert!(other.update(&mut set, &other.home()).unwrap_err().to_string().contains("another station"));
}

#[test]
#[ignore = "needs the lab station data, which is not public"]
fn load_reports_what_is_wrong() {
    let dir = tempfile::tempdir().unwrap();
    let missing = dir.path().join("none.toml");
    assert!(matches!(Station::load(&missing), Err(StationError::Io { .. })));
    let bad = dir.path().join("bad.toml");
    fs::write(&bad, "id = 3\n").unwrap();
    let err = Station::load(&bad).unwrap_err();
    assert!(
        matches!(err, StationError::Toml { .. }) && err.to_string().contains("is not a station definition"),
        "{err}"
    );
    let invalid = dir.path().join("invalid.toml");
    let text = fs::read_to_string(root().join("config/station.toml")).unwrap().replacen(
        "name = \"UR5e #4\"",
        "name = \"\"",
        1,
    );
    fs::write(&invalid, text).unwrap();
    let err = Station::load(&invalid).unwrap_err();
    assert!(err.to_string().contains("arms[ur5e-4].name is empty"), "{err}");
}

#[test]
#[ignore = "needs the lab station data, which is not public"]
fn clearance_by_index() {
    let s = megatron();
    let set = s.shape_set();
    let (link, table) = (idx(&s, "ur5e-4-link-0"), idx(&s, "table-a-2-box-0"));
    assert_eq!(s.clearance(&set, link, table), Some(0.0));
    let far = s.clearance(&set, idx(&s, "ur5e-4-link-5"), idx(&s, "ur10e-link-5")).unwrap();
    assert!(far > 0.5, "{far}");
    assert_eq!(s.clearance(&set, 0, 10_000), None);
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(256))]

    /// Random joints for all 5 arms, within ±2π: folded arms collide with themselves, the tables and each other.
    #[test]
    #[ignore = "needs the lab station data, which is not public"]
    fn the_broadphase_finds_what_the_exhaustive_loop_finds(q in prop::array::uniform5(prop::array::uniform6(-6.3..6.3f64))) {
        let s = megatron();
        let mut set = s.shape_set();
        s.update(&mut set, &q).unwrap();
        let fast = s.detect(&mut set);
        prop_assert_eq!(&fast, &s.detect_exhaustive(&set));
        // And again from that order, after a small motion.
        let nudged: Vec<[f64; 6]> = q.iter().map(|a| a.map(|v| v + 0.05)).collect();
        s.update(&mut set, &nudged).unwrap();
        prop_assert_eq!(s.detect(&mut set), s.detect_exhaustive(&set));
    }
}
