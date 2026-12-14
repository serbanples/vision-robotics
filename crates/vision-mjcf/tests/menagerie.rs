//! Menagerie's UR5e and UR10e (`.local/menagerie/`, at the pinned commit): their structure, and their body chains
//! against `ur-kinematics` and against the poses MuJoCo recorded.

// Menagerie writes rounded π and 2π (3.1415, 6.28319), and the ranges must be exactly those.
#![allow(clippy::approx_constant)]

mod common;

use std::fs;

use common::{dist, joint_vectors, menagerie, pose, root};
use glam::{DAffine3, DVec3};
use serde_json::Value;
use ur_kinematics::{DhParams, Kinematics};
use vision_mjcf::{GeomType, Model};

const LINKS: [&str; 7] =
    ["base", "shoulder_link", "upper_arm_link", "forearm_link", "wrist_1_link", "wrist_2_link", "wrist_3_link"];
const JOINTS: [&str; 6] =
    ["shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint", "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"];

/// Menagerie's UR10e `attachment_site` is 17 mm short of the flange (M0 step 4).
fn ur10e_flange() -> DAffine3 {
    DAffine3::from_translation(DVec3::new(0.0, 0.0, 0.017))
}

fn fixture(name: &str) -> Value {
    serde_json::from_str(&fs::read_to_string(root().join("crates/ur-kinematics/tests/fixtures").join(name)).unwrap())
        .unwrap()
}

fn structure(model: &Model, name: &str, visual: usize, collision: usize) {
    assert_eq!(model.name, name);
    let bodies: Vec<_> = model.bodies.iter().map(|b| b.name.as_deref().unwrap()).collect();
    assert_eq!(bodies, LINKS);
    let joints: Vec<_> = model.joints.iter().map(|j| j.name.as_deref().unwrap()).collect();
    assert_eq!(joints, JOINTS);
    let axes: Vec<DVec3> = model.joints.iter().map(|j| j.axis).collect();
    assert_eq!(axes, [DVec3::Z, DVec3::Y, DVec3::Y, DVec3::Y, DVec3::Z, DVec3::Y]);
    let ranges: Vec<[f64; 2]> = model.joints.iter().map(|j| j.range.unwrap()).collect();
    assert_eq!(ranges[2], [-3.1415, 3.1415], "the elbow's class is size3_limited");
    assert!(ranges.iter().enumerate().all(|(i, r)| i == 2 || *r == [-6.28319, 6.28319]));
    let materials: Vec<_> = model.materials.iter().map(|m| (m.name.as_str(), m.rgba)).collect();
    assert_eq!(
        materials,
        [
            ("black", [0.033, 0.033, 0.033, 1.0]),
            ("jointgray", [0.278, 0.278, 0.278, 1.0]),
            ("linkgray", [0.82, 0.82, 0.82, 1.0]),
            ("urblue", [0.49, 0.678, 0.8, 1.0]),
        ]
    );
    let geoms: Vec<_> = model.bodies.iter().flat_map(|b| &b.geoms).collect();
    let visuals: Vec<_> = geoms.iter().filter(|g| g.class == "visual").collect();
    assert_eq!(visuals.len(), visual);
    assert!(visuals.iter().all(|g| g.kind == GeomType::Mesh && g.group == 2 && !g.collides() && g.material.is_some()));
    let collisions: Vec<_> = geoms.iter().filter(|g| g.class == "collision" || g.class == "eef_collision").collect();
    assert_eq!(collisions.len(), collision);
    assert!(collisions.iter().all(|g| g.group == 3 && g.collides() && g.size.len() == 2));
    assert!(collisions.iter().all(|g| match g.class.as_str() {
        "collision" => g.kind == GeomType::Capsule,
        _ => g.kind == GeomType::Cylinder,
    }));
    assert_eq!(geoms.len(), visual + collision, "no other geoms");
    for mesh in &model.meshes {
        assert!(mesh.path.is_file(), "{} is missing", mesh.path.display());
    }
    assert_eq!(model.meshes.len(), visual, "one mesh per visual geom");
}

#[test]
fn ur5e_and_ur10e_structure() {
    structure(&menagerie("universal_robots_ur5e/ur5e.xml"), "ur5e", 20, 9);
    structure(&menagerie("universal_robots_ur10e/ur10e.xml"), "ur10e", 20, 9);
    for folder in ["universal_robots_ur5e", "universal_robots_ur10e", "robotiq_2f85"] {
        assert!(root().join(".local/menagerie").join(folder).join("LICENSE").is_file(), "{folder} has no LICENSE");
    }
}

/// The worst (position, rotation) difference between the body chain's flange and `ur-kinematics`' at each `q`.
fn against_dh(model: &Model, dh: DhParams, flange: DAffine3, qs: &[[f64; 6]]) -> (f64, f64) {
    let kin = Kinematics::new(dh);
    qs.iter()
        .map(|q| dist(&(model.site_pose("attachment_site", q).unwrap() * flange), &kin.fk_flange(q)))
        .fold((0.0, 0.0), |w, d| (w.0.max(d.0), w.1.max(d.1)))
}

fn fixture_qs(f: &Value) -> Vec<[f64; 6]> {
    f["samples"].as_array().unwrap().iter().map(|s| std::array::from_fn(|i| s["q"][i].as_f64().unwrap())).collect()
}

#[test]
fn the_body_chain_is_ur_kinematics_menagerie_dh() {
    for (file, fixture_file, dh, flange) in [
        ("universal_robots_ur5e/ur5e.xml", "mujoco_ur5e_fk.json", DhParams::UR5E_MENAGERIE, DAffine3::IDENTITY),
        ("universal_robots_ur10e/ur10e.xml", "mujoco_ur10e_fk.json", DhParams::UR10E_MENAGERIE, ur10e_flange()),
    ] {
        let model = menagerie(file);
        let mut qs = fixture_qs(&fixture(fixture_file));
        assert_eq!(qs.len(), 130);
        qs.extend(joint_vectors(2000));
        let (p, r) = against_dh(&model, dh, flange, &qs);
        println!("{file}: {} joint vectors, largest difference {p:e} m, {r:e} rad", qs.len());
        assert!(p <= 1e-9 && r <= 1e-9, "{file}: {p:e} m, {r:e} rad");
    }
}

#[test]
fn the_body_chain_matches_the_poses_mujoco_recorded() {
    // UR5e: the fixture's `flange` is Menagerie's attachment_site. UR10e: the fixture records attachment_site itself,
    // and its `flange` is the exporter's own site 17 mm further out. Both in MuJoCo's world frame.
    for (file, fixture_file, site_key, flange) in [
        ("universal_robots_ur5e/ur5e.xml", "mujoco_ur5e_fk.json", "flange", DAffine3::IDENTITY),
        ("universal_robots_ur10e/ur10e.xml", "mujoco_ur10e_fk.json", "attachment_site", DAffine3::IDENTITY),
        ("universal_robots_ur10e/ur10e.xml", "mujoco_ur10e_fk.json", "flange", ur10e_flange()),
    ] {
        let model = menagerie(file);
        let f = fixture(fixture_file);
        let (mut p, mut r) = (0.0f64, 0.0f64);
        for s in f["samples"].as_array().unwrap() {
            let q: [f64; 6] = std::array::from_fn(|i| s["q"][i].as_f64().unwrap());
            let (dp, dr) = dist(&(model.site_pose("attachment_site", &q).unwrap() * flange), &pose(&s[site_key]));
            p = p.max(dp);
            r = r.max(dr);
        }
        println!("{file} vs MuJoCo's {site_key}: largest difference {p:e} m, {r:e} rad");
        assert!(p <= 1e-9 && r <= 1e-9, "{file} {site_key}: {p:e} m, {r:e} rad");
    }
}
