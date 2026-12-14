//! The conversion to `vision_types::StationDef`, on small layouts the tests build: one test per rule.

mod common;

use std::f64::consts::FRAC_1_SQRT_2;

use common::{UR5E_OFFSETS, UR5E_SIGNS, box_feature, component, layout_archive_with, layout_rsc, robot_with, ur5e};
use vision_types::{ArmModel, MAX_ID_LEN, is_valid_id};
use vision_vcmx::convert::{Converted, slug};
use vision_vcmx::kinematics::{VcDhMapping, affine_m};
use vision_vcmx::{Archive, Layout, Limits, Station, StationOptions, VcmxError};

fn station(scene: &str) -> Station {
    let archive = Archive::from_bytes(&layout_archive_with(&layout_rsc(scene), &[]), &Limits::DEFAULT).unwrap();
    Station::build(&Layout::read(&archive).unwrap(), &archive, &StationOptions::default()).unwrap().station
}

fn convert(scene: &str) -> Converted {
    station(scene).to_station_def().unwrap_or_else(|e| panic!("{e}"))
}

fn refusal(scene: &str) -> String {
    match station(scene).to_station_def() {
        Err(VcmxError::Station(why)) => why,
        other => panic!("expected a refusal, got {other:?}"),
    }
}

fn close(a: &[f64], b: &[f64]) -> bool {
    a.len() == b.len() && a.iter().zip(b).all(|(x, y)| (x - y).abs() < 1e-9)
}

fn gripper() -> String {
    component(70, "Gripper", "Gripper.vcmx", [0.0; 3], &box_feature("40", 30.0, 60.0, ""), "")
}

fn workcell() -> String {
    ur5e(5, "UR5e #1", [0.0; 3], &gripper())
        + &component(80, "Bench #1", "Bench.vcmx", [-50.0, -50.0, -100.0], &box_feature("100", 100.0, 100.0, ""), "")
        + &component(90, "Cube", "Cube.vcmx", [300.0, 0.0, 0.0], &box_feature("100", 80.0, 30.0, ""), "")
}

#[test]
fn slugs() {
    assert_eq!(slug("UR5e #4"), "ur5e-4");
    assert_eq!(slug("  Table A #2 "), "table-a-2");
    assert_eq!(slug("Stackable Box"), "stackable-box");
    assert_eq!(slug("###"), "");
    assert_eq!(slug("Bôx"), "b-x", "only ASCII letters and digits are kept");
}

#[test]
fn a_small_workcell_converts() {
    let c = convert(&workcell());
    let d = &c.def;
    assert!(d.validate().is_ok());
    let arm = &d.arms[0];
    assert_eq!((arm.id.as_str(), arm.name.as_str(), arm.model), ("ur5e-1", "UR5e #1", ArmModel::Ur5e));
    assert_eq!(c.ids["5"], "ur5e-1");
    let deg = |v: [f64; 6]| v.map(f64::to_radians);
    assert_eq!(arm.home, deg([-90.0, -90.0, -90.0, -90.0, 90.0, 0.0]), "the saved joints, in radians");
    assert_eq!(arm.limits, ArmModel::Ur5e.hardware_limits().into(), "the model's limits, not VC's ±360°");
    assert!(close(&arm.tool.t_flange_tcp.rotation, &[0.0, 0.0, FRAC_1_SQRT_2, FRAC_1_SQRT_2]), "Rz(+90°)");
    assert_eq!((arm.tool.mass_kg, arm.tool.cog_m), (0.0, [0.0; 3]));
    // Capsules: link i in DH frame i, megatron's radii.
    let capsules: Vec<(String, u8, f64)> =
        arm.link_capsules.iter().map(|c| (c.id.0.clone(), c.frame, c.radius)).collect();
    assert_eq!(capsules[0], ("ur5e-1-link-0".to_owned(), 0, 0.082));
    assert_eq!(capsules.len(), 6);
    assert!(close(&arm.link_capsules[0].a, &[0.0; 3]) && close(&arm.link_capsules[0].b, &[0.0, 0.0, 0.1625]));
    // The tool box: megatron's (VC flange frame, mm) turned into the DH flange frame, in metres.
    let s = station(&workcell());
    let vc = &s.robots[0].attachments[0];
    let a = &arm.attachments[0];
    assert_eq!((a.id.as_str(), a.name.as_str()), ("ur5e-1-gripper", "UR5e #1 / Gripper"));
    let expected = VcDhMapping::UR.flange * affine_m(&vc.transform);
    assert!(close(&a.pose.to_affine().to_cols_array(), &expected.to_cols_array()));
    assert!(close(&a.size, &vc.size.map(|v| v / 1000.0)));
    // Equipment and objects: the component's frame, its boxes in that frame.
    // (`Table A.vcmx` is a stand-in sized by component properties, so a plain catalog file is used here.)
    let table = &d.equipment[0];
    assert_eq!(
        (table.id.as_str(), table.kind.as_str(), table.boxes[0].id.as_str()),
        ("bench-1", "Bench", "bench-1-box-0")
    );
    assert!(close(&table.pose.translation, &[-0.05, -0.05, -0.1]));
    assert!(close(&table.boxes[0].pose.translation, &[0.05, 0.05, 0.05]) && close(&table.boxes[0].size, &[0.1; 3]));
    let cube = &d.objects[0];
    assert_eq!((cube.id.as_str(), cube.kind.as_str(), cube.boxes.len()), ("cube", "Cube", 1));
    assert!(close(&cube.pose.translation, &[0.3, 0.0, 0.0]) && close(&cube.boxes[0].size, &[0.1, 0.08, 0.03]));
    // The base stands in the bench's box, so that pair is excluded.
    let pairs: Vec<(&str, &str)> = d.excluded_pairs.iter().map(|(a, b)| (a.as_str(), b.as_str())).collect();
    assert_eq!(pairs, [("ur5e-1-link-0", "bench-1-box-0")]);
    assert!(d.omissions.iter().any(|o| o.contains("Tool masses")));
}

#[test]
fn an_unknown_robot_model_is_refused() {
    let scene = robot_with(5, "Mystery", "ACME|Arm 7", [0.0; 3], &UR5E_OFFSETS, UR5E_SIGNS, [0.0; 6], "");
    let why = refusal(&scene);
    assert!(
        why.contains("`Mystery`") && why.contains("`ACME|Arm 7`") && why.contains("Universal Robots|UR5e"),
        "{why}"
    );
}

#[test]
fn a_chain_that_isnt_the_models_is_refused() {
    let mut offsets = UR5E_OFFSETS;
    offsets[2] = "Tz(426)";
    let scene = robot_with(5, "Bent", "Universal Robots|UR5e", [0.0; 3], &offsets, UR5E_SIGNS, [0.0; 6], "");
    let why = refusal(&scene);
    assert!(why.contains("`Bent`'s joint chain is not the ur5e kinematics"), "{why}");
    let mut signs = UR5E_SIGNS;
    signs[4] = 1.0;
    let flipped = robot_with(5, "Flipped", "Universal Robots|UR5e", [0.0; 3], &UR5E_OFFSETS, signs, [0.0; 6], "");
    assert!(refusal(&flipped).contains("`Flipped`'s joint chain"));
}

#[test]
fn ids_stay_unique_valid_and_short() {
    let long = "Very ".repeat(20) + "Long Conveyor";
    let scene = ur5e(5, "UR5e #1", [0.0; 3], "")
        + &component(80, "Cube #2", "Cube.vcmx", [500.0, 0.0, 0.0], &box_feature("10", 10.0, 10.0, ""), "")
        + &component(81, "Cube-2", "Cube.vcmx", [600.0, 0.0, 0.0], &box_feature("10", 10.0, 10.0, ""), "")
        + &component(82, "###", "Panel.vcmx", [700.0, 0.0, 0.0], &box_feature("10", 10.0, 10.0, ""), "")
        + &component(83, &long, "Rail.vcmx", [800.0, 0.0, 0.0], &box_feature("10", 10.0, 10.0, ""), "");
    let c = convert(&scene);
    assert_eq!(c.ids["component:80"], "cube-2");
    assert_eq!(c.ids["component:81"], "cube-2-n81", "a clash takes the node id");
    assert_eq!(c.ids["component:82"], "unnamed");
    let long_id = &c.ids["component:83"];
    assert!(long_id.len() <= MAX_ID_LEN && long_id.starts_with("very-very-"), "{long_id}");
    assert!(c.ids.values().all(|id| is_valid_id(id)), "{:?}", c.ids);
    assert!(c.def.validate().is_ok());
}

#[test]
fn a_scaled_component_is_refused() {
    let scaled =
        "Node \"rSimResource\"\n{\nName \"Big\"\nId 80\nOriginalUri \"https://example.invalid/catalog/Big.vcmx\"\n\
        Location 2 0 0 0 0 2 0 0 0 0 2 0 0 0 0 1\nNodeClass\n{\nId 1080\n"
            .to_owned()
            + &box_feature("10", 10.0, 10.0, "")
            + "}\n}\n";
    let why = refusal(&(ur5e(5, "UR5e #1", [0.0; 3], "") + &scaled));
    assert!(why.contains("not a rigid transform"), "{why}");
}
