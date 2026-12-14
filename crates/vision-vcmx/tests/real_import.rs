//! The real station converted to Vision's `StationDef` (`.local/vcmx/`): every shape equal to megatron's through the id
//! mapping, valid, and stable through TOML.

mod common;

use std::fs;

use common::{local_archive, root};
use serde_json::Value;
use ur_kinematics::{DAffine3, DVec3, Kinematics, rotation_log};
use vision_types::{ArmModel, StationDef, is_valid_id};
use vision_vcmx::convert::Converted;
use vision_vcmx::kinematics::{VcDhMapping, affine_m, vc_frames};
use vision_vcmx::{Archive, Layout, Station, StationOptions};

fn convert() -> (Station, Converted) {
    let archive = Archive::read(&local_archive("DIGITAL_TWIN.vcmx")).unwrap();
    let layout = Layout::read(&archive).unwrap();
    let station = Station::build(&layout, &archive, &StationOptions::default()).unwrap().station;
    let converted = station.to_station_def().unwrap();
    (station, converted)
}

fn oracle(name: &str) -> Value {
    serde_json::from_str(&fs::read_to_string(root().join("assets/oracle").join(name)).unwrap()).unwrap()
}

fn m16(v: &Value) -> [f64; 16] {
    let a: Vec<f64> = v.as_array().unwrap().iter().map(|x| x.as_f64().unwrap()).collect();
    a.try_into().unwrap()
}

fn dist(a: &DAffine3, b: &DAffine3) -> (f64, f64) {
    ((a.translation - b.translation).length(), rotation_log(&(a.matrix3.transpose() * b.matrix3)).length())
}

/// Every box with its world pose: equipment and object boxes, by id.
fn world_boxes(def: &StationDef) -> Vec<(String, DAffine3, [f64; 3])> {
    let mut out = Vec::new();
    for (pose, boxes) in
        def.equipment.iter().map(|e| (&e.pose, &e.boxes)).chain(def.objects.iter().map(|o| (&o.pose, &o.boxes)))
    {
        for b in boxes {
            out.push((b.id.0.clone(), pose.to_affine() * b.pose.to_affine(), b.size));
        }
    }
    out
}

#[test]
#[ignore = "needs the lab station data, which is not public"]
fn the_station_converts_and_validates() {
    let (_, c) = convert();
    let d = &c.def;
    assert!(d.validate().is_ok());
    let arms: Vec<(&str, ArmModel)> = d.arms.iter().map(|a| (a.id.as_str(), a.model)).collect();
    assert_eq!(
        arms,
        [
            ("ur5e-4", ArmModel::Ur5e),
            ("ur5e-3", ArmModel::Ur5e),
            ("ur5e-2", ArmModel::Ur5e),
            ("ur5e", ArmModel::Ur5e),
            ("ur10e", ArmModel::Ur10e)
        ]
    );
    assert_eq!((d.equipment.len(), d.objects.len()), (50, 40));
    assert_eq!(d.equipment.iter().map(|e| e.boxes.len()).sum::<usize>(), 154);
    assert_eq!(d.objects.iter().map(|o| o.boxes.len()).sum::<usize>(), 70);
    assert_eq!(d.excluded_pairs.len(), 6);
    assert!(c.ids.values().all(|id| is_valid_id(id)));
    assert_eq!(c.ids["84"], "ur5e-4");
    assert_eq!(c.ids["84:link:0"], "ur5e-4-link-0");
    assert_eq!(d.arms[0].attachments[0].id.as_str(), "ur5e-4-rg2-5");
    assert_eq!(d.arms[4].attachments[0].id.as_str(), "ur10e-rg6");
    assert!(d.equipment.iter().any(|e| e.id.as_str() == "table-a-2" && e.kind == "Table A"));
    assert!(
        d.objects.iter().any(|o| o.id.as_str() == "stackable-box-3" && o.kind == "Stackable Box" && o.boxes.len() == 7)
    );
}

#[test]
#[ignore = "needs the lab station data, which is not public"]
fn every_box_equals_megatrons() {
    let (_, c) = convert();
    let station = &oracle("station.v1.json")["station"];
    let boxes = world_boxes(&c.def);
    let (mut p, mut r, mut s) = (0.0f64, 0.0f64, 0.0f64);
    for b in station["equipment"].as_array().unwrap() {
        let id = &c.ids[b["id"].as_str().unwrap()];
        let (_, pose, size) = boxes.iter().find(|(i, _, _)| i == id).unwrap();
        let (dp, dr) = dist(pose, &affine_m(&m16(&b["transform"])));
        p = p.max(dp);
        r = r.max(dr);
        for (k, v) in b["size"].as_array().unwrap().iter().enumerate() {
            s = s.max((size[k] - v.as_f64().unwrap() / 1000.0).abs());
        }
    }
    println!("224 boxes: largest difference {p:e} m, {r:e} rad, size {s:e} m");
    assert!(p <= 1e-9 && r <= 1e-9 && s <= 1e-12);
    assert_eq!(boxes.len(), 224);
}

#[test]
#[ignore = "needs the lab station data, which is not public"]
fn arms_attachments_and_capsules_equal_megatrons_at_every_sample() {
    let (station, c) = convert();
    let samples = oracle("fk-samples.json");
    let (mut att, mut cap, mut base) = ((0.0f64, 0.0f64), 0.0f64, 0.0f64);
    for robot in &station.robots {
        let arm = c.def.arms.iter().find(|a| a.id.as_str() == c.ids[&robot.id]).unwrap();
        let kin = Kinematics::new(arm.model.dh());
        let t_world_base = arm.t_world_base.to_affine();
        base = base.max(dist(&t_world_base, &affine_m(&robot.base)).0);
        for s in samples["records"].as_array().unwrap().iter().filter(|s| s["robot"] == robot.id.as_str()) {
            let q: [f64; 6] = std::array::from_fn(|i| s["mdeg"][i].as_f64().unwrap() / 1000.0);
            let q_dh = VcDhMapping::UR.joints_to_dh(&q);
            let vc = vc_frames(robot, &q);
            let flange_vc = affine_m(&vc[6].0);
            for (b, a) in robot.attachments.iter().zip(&arm.attachments) {
                let megatron = flange_vc * affine_m(&b.transform);
                let vision = t_world_base * kin.fk_flange(&q_dh) * a.pose.to_affine();
                let (dp, dr) = dist(&megatron, &vision);
                att = (att.0.max(dp), att.1.max(dr));
            }
            let frames = kin.frames(&q_dh);
            for (i, capsule) in arm.link_capsules.iter().enumerate() {
                let world = t_world_base * frames[capsule.frame as usize];
                let origin = |m: &vision_vcmx::three::Matrix4| DVec3::new(m.0[12], m.0[13], m.0[14]) / 1000.0;
                cap = cap.max((world.transform_point3(DVec3::from(capsule.a)) - origin(&vc[i])).length());
                cap = cap.max((world.transform_point3(DVec3::from(capsule.b)) - origin(&vc[i + 1])).length());
            }
        }
    }
    println!(
        "bases {base:e} m; attachments {:e} m, {:e} rad; capsule endpoints {cap:e} m (10,000 samples)",
        att.0, att.1
    );
    assert!(base <= 1e-15);
    assert!(att.0 <= 1e-12 && att.1 <= 1e-12, "{att:?}");
    assert!(cap <= 1e-12, "{cap:e}");
}

#[test]
#[ignore = "needs the lab station data, which is not public"]
fn excluded_pairs_and_radii_map_one_to_one() {
    let (_, c) = convert();
    let station = &oracle("station.v1.json")["station"];
    let mapped: Vec<(String, String)> = station["excludedPairs"]
        .as_array()
        .unwrap()
        .iter()
        .map(|p| (c.ids[p[0].as_str().unwrap()].clone(), c.ids[p[1].as_str().unwrap()].clone()))
        .collect();
    let def: Vec<(String, String)> = c.def.excluded_pairs.iter().map(|(a, b)| (a.0.clone(), b.0.clone())).collect();
    assert_eq!(def, mapped);
    for arm in &c.def.arms {
        let radii: Vec<f64> = arm.link_capsules.iter().map(|c| c.radius).collect();
        assert_eq!(radii, [0.082, 0.062, 0.062, 0.048, 0.048, 0.042]);
    }
}

#[test]
#[ignore = "needs the lab station data, which is not public"]
fn toml_round_trips_byte_for_byte() {
    let (_, c) = convert();
    let text = toml::to_string(&c.def).unwrap();
    let back: StationDef = toml::from_str(&text).unwrap();
    assert_eq!(back, c.def);
    assert_eq!(toml::to_string(&back).unwrap(), text);
    let (_, again) = convert();
    assert_eq!(toml::to_string(&again.def).unwrap(), text, "converting twice gives the same text");
    println!("station.toml: {} bytes, {} lines", text.len(), text.lines().count());
}

#[test]
#[ignore = "needs the lab station data, which is not public"]
fn no_address_reaches_a_committed_output() {
    let archive = Archive::read(&local_archive("DIGITAL_TWIN.vcmx")).unwrap();
    let found = common::candidates(&archive);
    for rel in [
        "config/station.toml",
        "assets/station/station.glb",
        "assets/station/PROVENANCE.md",
        "docs/reports/vcmx-import.md",
        "docs/reports/station-check.md",
        "docs/reports/link-proxies.md",
        "docs/reports/jog-replay.md",
        "docs/reports/M0.md",
        "assets/oracle/station-reference.json",
    ] {
        let path = root().join(rel);
        assert!(path.is_file(), "{rel} is missing: run `cargo xtask station import` and `cargo xtask station check`");
        assert_eq!(common::leaks(&found, &fs::read(&path).unwrap()), 0, "{rel} holds an address from the archive");
    }
}
