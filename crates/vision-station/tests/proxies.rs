//! Menagerie's link proxies (decision 0004): built from the collision geoms, placed exactly where MuJoCo puts them, and
//! refused when a model doesn't fit the DH frames; megatron's base-mount rule. Needs `.local/menagerie/` and
//! `.local/vcmx/`.

mod common;

use std::collections::BTreeMap;

use common::{converted, menagerie_dir};
use ur_kinematics::{DAffine3, DVec3, DhParams, Kinematics};
use vision_mjcf::{GeomType, Model};
use vision_station::kernels::intersects;
use vision_station::proxies::{BODIES, base_mount_pairs, menagerie, menagerie_capsules, use_menagerie};
use vision_station::{Station, StationError};
use vision_types::{ArmModel, BoxProxy, EquipmentDef, EquipmentId, Pose, ShapeId, StationDef};

fn model(arm: ArmModel) -> (Model, DhParams) {
    let (dh, file) = menagerie(arm).unwrap();
    (Model::read(&menagerie_dir().join(file)).unwrap(), dh)
}

fn splitmix(seed: &mut u64) -> f64 {
    *seed = seed.wrapping_add(0x9e37_79b9_7f4a_7c15);
    let mut z = *seed;
    z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
    ((z ^ (z >> 31)) >> 11) as f64 / (1u64 << 53) as f64
}

fn poses(n: usize, seed: u64) -> Vec<[f64; 6]> {
    let mut s = seed;
    (0..n).map(|_| std::array::from_fn(|_| (splitmix(&mut s) * 2.0 - 1.0) * std::f64::consts::TAU)).collect()
}

/// The Menagerie station: megatron's conversion with Menagerie's proxies, as `xtask station import` writes it.
fn menagerie_def() -> StationDef {
    let mut d = converted().def.clone();
    use_menagerie(&mut d, &menagerie_dir()).unwrap();
    d
}

#[test]
fn nine_proxies_per_model() {
    for (arm, radii) in [
        (ArmModel::Ur5e, [0.06, 0.06, 0.05, 0.055, 0.038, 0.04, 0.04, 0.04, 0.04]),
        (ArmModel::Ur10e, [0.078, 0.078, 0.06, 0.058, 0.043, 0.05, 0.046, 0.046, 0.046]),
    ] {
        let (m, dh) = model(arm);
        let p = menagerie_capsules(&m, dh, "a").unwrap();
        let ids: Vec<&str> = p.iter().map(|c| c.id.as_str()).collect();
        assert_eq!(
            ids,
            [
                "a-shoulder",
                "a-upper-arm-0",
                "a-upper-arm-1",
                "a-forearm-0",
                "a-forearm-1",
                "a-wrist-1",
                "a-wrist-2-0",
                "a-wrist-2-1",
                "a-wrist-3"
            ]
        );
        assert_eq!(p.iter().map(|c| c.frame).collect::<Vec<_>>(), [1, 2, 2, 3, 3, 4, 5, 5, 6]);
        assert_eq!(p.iter().map(|c| c.radius).collect::<Vec<_>>(), radii);
        // The wrist 3 cylinder (half-length 0.02) is the capsule on its axis: 0.04 long, from the flange inwards.
        let w3 = p.last().unwrap();
        let length = (DVec3::from(w3.a) - DVec3::from(w3.b)).length();
        assert!((length - 0.04).abs() < 1e-12, "{length}");
    }
}

/// Every proxy's ends, placed through `dh`'s frames, against the geom placed through MuJoCo's body poses.
fn placement(arm: ArmModel, dh: DhParams) -> f64 {
    let (m, mdh) = model(arm);
    let p = menagerie_capsules(&m, mdh, "a").unwrap();
    let kin = Kinematics::new(dh);
    let mut worst = 0.0f64;
    for q in poses(200, 14) {
        let frames = kin.frames(&q);
        let bodies = m.body_poses(&q).unwrap();
        let mut next = 0;
        for (k, (name, _)) in BODIES.iter().enumerate() {
            let body = m.body(name).unwrap();
            for g in m.bodies[body].geoms.iter().filter(|g| g.collides()) {
                let world = bodies[body] * DAffine3::from_rotation_translation(g.quat, g.pos);
                let ends = [-g.size[1], g.size[1]].map(|z| world.transform_point3(DVec3::new(0.0, 0.0, z)));
                let c = &p[next];
                assert_eq!(usize::from(c.frame), k + 1);
                let placed = [c.a, c.b].map(|v| frames[k + 1].transform_point3(DVec3::from(v)));
                worst = worst.max((placed[0] - ends[0]).length()).max((placed[1] - ends[1]).length());
                next += 1;
            }
        }
        assert_eq!(next, p.len());
    }
    worst
}

#[test]
fn proxies_sit_where_mujoco_puts_the_geoms() {
    let ur5e = placement(ArmModel::Ur5e, DhParams::UR5E_MENAGERIE);
    let ur10e = placement(ArmModel::Ur10e, DhParams::UR10E_MENAGERIE);
    let ur5e_nominal = placement(ArmModel::Ur5e, DhParams::UR5E);
    let ur10e_nominal = placement(ArmModel::Ur10e, DhParams::UR10E);
    println!(
        "on Menagerie's DH: UR5e {ur5e:e} m, UR10e {ur10e:e} m; on nominal DH: UR5e {:.3} mm, UR10e {:.3} mm (200 poses)",
        ur5e_nominal * 1000.0,
        ur10e_nominal * 1000.0
    );
    assert!(ur5e <= 1e-12 && ur10e <= 1e-12);
    assert!(ur5e_nominal <= 0.002 && ur10e_nominal <= 0.002);
}

#[test]
fn a_model_that_doesnt_fit_the_dh_frames_is_refused() {
    let (m, dh) = model(ArmModel::Ur5e);
    let mut moved = m.clone();
    let forearm = moved.body("forearm_link").unwrap();
    moved.bodies[forearm].pos.x += 0.01;
    let why = menagerie_capsules(&moved, dh, "a").unwrap_err().to_string();
    assert!(why.contains("the body `forearm_link`") && why.contains("is not rigid in DH frame 3"), "{why}");
    let mut renamed = m.clone();
    let wrist = renamed.body("wrist_1_link").unwrap();
    renamed.bodies[wrist].name = Some("wrist_one".to_owned());
    let why = menagerie_capsules(&renamed, dh, "a").unwrap_err().to_string();
    assert!(why.contains("has no body `wrist_1_link`"), "{why}");
    let mut boxed = m.clone();
    let shoulder = boxed.body("shoulder_link").unwrap();
    let g = boxed.bodies[shoulder].geoms.iter_mut().find(|g| g.collides()).unwrap();
    g.kind = GeomType::Box;
    let line = g.line;
    let why = menagerie_capsules(&boxed, dh, "a").unwrap_err().to_string();
    assert!(why.contains(&format!("line {line}")) && why.contains("is a Box"), "{why}");
    // The wrong DH for the model: the UR10e's frames don't carry the UR5e's bodies.
    assert!(matches!(menagerie_capsules(&m, DhParams::UR10E_MENAGERIE, "a"), Err(StationError::Proxies(_))));
}

#[test]
#[ignore = "needs the lab station data, which is not public"]
fn the_base_mount_exclusions_are_megatrons() {
    let d = menagerie_def();
    let ids = &converted().ids;
    // megatron's pairs, its link 0 replaced by the arm's shoulder.
    let expected: Vec<(String, String)> = converted()
        .def
        .excluded_pairs
        .iter()
        .map(|(a, b)| (a.as_str().replace("-link-0", "-shoulder"), b.0.clone()))
        .collect();
    let got: Vec<(String, String)> = d.excluded_pairs.iter().map(|(a, b)| (a.0.clone(), b.0.clone())).collect();
    assert_eq!(got, expected);
    assert_eq!(got.len(), 6);
    assert!(ids.contains_key("84"));
    assert!(d.omissions.iter().any(|o| o.starts_with("Link proxies are Menagerie's")));
    assert!(!d.omissions.iter().any(|o| o.starts_with("Link capsules are megatron's")));
}

#[test]
#[ignore = "needs the lab station data, which is not public"]
fn the_base_mount_tolerance_is_5_mm() {
    let mut d = menagerie_def();
    d.arms.truncate(1);
    d.objects.clear();
    let base = d.arms[0].t_world_base.translation;
    let plate = |gap: f64| EquipmentDef {
        id: EquipmentId::from("plate"),
        name: "Plate".to_owned(),
        kind: "Plate".to_owned(),
        // A 0.2 m cube whose top face is `gap` below the base point.
        pose: Pose { translation: [base[0], base[1], base[2] - 0.1 - gap], rotation: [0.0, 0.0, 0.0, 1.0] },
        boxes: vec![BoxProxy {
            id: ShapeId::from("plate-box-0"),
            name: "Plate".to_owned(),
            pose: Pose { translation: [0.0; 3], rotation: [0.0, 0.0, 0.0, 1.0] },
            size: [0.2; 3],
        }],
    };
    d.equipment = vec![plate(0.004)];
    assert_eq!(base_mount_pairs(&d).len(), 1, "4 mm away: held");
    d.equipment = vec![plate(0.006)];
    assert_eq!(base_mount_pairs(&d), [], "6 mm away: not held");
}

#[test]
#[ignore = "needs the lab station data, which is not public"]
fn no_allowed_self_pair_overlaps_by_construction() {
    let d = menagerie_def();
    let s = Station::new(&d).unwrap();
    let mut set = s.shape_set();
    for arm in [0, 4] {
        let own: Vec<usize> = (0..s.shapes().len())
            .filter(|&i| matches!(s.shapes()[i].owner, vision_station::Owner::Arm { arm: a, .. } if a == arm))
            .collect();
        let mut hits: BTreeMap<(usize, usize), usize> = BTreeMap::new();
        let qs = poses(2000, 140 + arm as u64);
        for q in &qs {
            let mut all = s.home();
            all[arm] = *q;
            s.update(&mut set, &all).unwrap();
            for (n, &i) in own.iter().enumerate() {
                for &j in &own[n + 1..] {
                    if s.allowed(i, j) && intersects(&set.shapes()[i], &set.shapes()[j]) {
                        *hits.entry((i, j)).or_default() += 1;
                    }
                }
            }
        }
        let most = hits
            .iter()
            .max_by_key(|(_, n)| **n)
            .map(|((i, j), n)| (s.shapes()[*i].id.clone(), s.shapes()[*j].id.clone(), *n));
        println!("arm {arm}: {} self pairs ever intersect; the most frequent {most:?} of {}", hits.len(), qs.len());
        assert!(hits.values().all(|&n| n < qs.len()), "a pair intersects at every pose: {hits:?}");
    }
}

#[test]
#[ignore = "needs the lab station data, which is not public"]
fn how_far_above_the_mount_the_shoulder_reaches() {
    let d = menagerie_def();
    let s = Station::new(&d).unwrap();
    let set = s.shape_set();
    for (arm, a) in s.arms().iter().enumerate() {
        let i = s.shape_index(&format!("{}-shoulder", a.id)).unwrap();
        let vision_station::Shape::Capsule(c) = set.shapes()[i] else { panic!("the shoulder is a capsule") };
        let up = a.t_world_base.matrix3.z_axis;
        let lowest =
            (c.a - a.t_world_base.translation).dot(up).min((c.b - a.t_world_base.translation).dot(up)) - c.radius;
        println!(
            "{}: the shoulder reaches {:.2} mm above the mount (radius {} mm)",
            a.id,
            lowest * 1000.0,
            c.radius * 1000.0
        );
        let expected = if a.id.as_str() == "ur10e" { 0.0327 } else { 0.0025 };
        assert!((lowest - expected).abs() < 1e-6, "arm {arm}: {lowest}");
    }
}
