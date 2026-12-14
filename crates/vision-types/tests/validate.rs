//! `StationDef::validate`: valid stations have no problems, and each rule has failing cases. Every failing case starts
//! from `good_station()`, breaks one thing, and gets exactly one problem, compared as its full sentence.

mod common;

use common::{config, good_station, valid_station};
use proptest::prelude::*;
use vision_types::{ArmId, EquipmentId, ObjectId, Problem, ShapeId, StationDef, StationId};

/// The good station with `change` applied: its problems' sentences.
fn problems(change: impl FnOnce(&mut StationDef)) -> Vec<String> {
    let mut s = good_station();
    change(&mut s);
    s.validate().err().unwrap_or_default().into_iter().map(|p| p.message).collect()
}

/// The full sentence for a malformed id.
fn bad_id(path: &str, id: &str) -> String {
    format!(
        "{path} {id:?} is not a valid id. Use 1 to 64 lowercase letters, digits, `-` and `_`, starting with a letter \
         or a digit."
    )
}

#[test]
fn the_good_station_has_no_problems() {
    assert_eq!(good_station().validate(), Ok(()));
}

proptest! {
    #![proptest_config(config())]

    #[test]
    fn valid_stations_have_no_problems(s in valid_station()) {
        let result = s.validate();
        prop_assert!(result.is_ok(), "{:#?}", result.unwrap_err());
    }
}

#[test]
fn rule_1_a_station_needs_an_arm() {
    // The excluded pair names a link of the first arm, so it goes too.
    let got = problems(|s| {
        s.arms.clear();
        s.excluded_pairs.clear();
    });
    assert_eq!(got, ["arms is empty. A station needs at least one arm."]);
}

#[test]
fn rule_2_ids_are_well_formed() {
    let long = "a".repeat(65);
    assert_eq!(problems(|s| s.arms[1].id = ArmId::from("UR10e")), [bad_id("arms[1].id", "UR10e")]);
    assert_eq!(
        problems(|s| s.objects[0].boxes[0].id = ShapeId::from("a/b")),
        [bad_id("objects[cube-1].boxes[0].id", "a/b")]
    );
    // The table's box is in the excluded pair, so it is renamed there too.
    assert_eq!(
        problems(|s| {
            s.equipment[0].boxes[0].id = ShapeId::from("");
            s.excluded_pairs[0].1 = ShapeId::from("");
        }),
        [bad_id("equipment[table].boxes[0].id", "")]
    );
    assert_eq!(problems(|s| s.equipment[0].id = EquipmentId::from("Table")), [bad_id("equipment[0].id", "Table")]);
    assert_eq!(problems(|s| s.objects[0].id = ObjectId(long.clone())), [bad_id("objects[0].id", &long)]);
    assert_eq!(problems(|s| s.id = StationId::from("Lab 1")), [bad_id("id", "Lab 1")]);
    assert_eq!(
        problems(|s| s.arms[0].link_capsules[1].id = ShapeId::from("link:1")),
        [bad_id("arms[ur5e-1].link_capsules[1].id", "link:1")]
    );
    assert_eq!(problems(|s| s.objects[0].id = ObjectId("a".repeat(64))), Vec::<String>::new(), "64 is allowed");
}

#[test]
fn rule_2_names_are_not_empty() {
    assert_eq!(problems(|s| s.arms[0].name.clear()), ["arms[ur5e-1].name is empty. Give it a name people can read."]);
    assert_eq!(
        problems(|s| s.equipment[0].name = "  ".to_owned()),
        ["equipment[table].name is empty. Give it a name people can read."]
    );
    assert_eq!(
        problems(|s| s.equipment[0].boxes[0].name.clear()),
        ["equipment[table].boxes[table-1].name is empty. Give it a name people can read."]
    );
    assert_eq!(problems(|s| s.name.clear()), ["name is empty. Give it a name people can read."]);
    assert_eq!(
        problems(|s| s.objects[0].boxes[0].name.clear()),
        ["objects[cube-1].boxes[cube-1-box].name is empty. Give it a name people can read."]
    );
}

#[test]
fn rule_3_ids_are_unique() {
    let tail = "Give every arm, equipment component, object and shape its own id.";
    assert_eq!(
        problems(|s| s.arms[1].id = ArmId::from("ur5e-1")),
        [format!("\"ur5e-1\" is the id of arms[0] and arms[1]. {tail}")]
    );
    assert_eq!(
        problems(|s| s.objects[0].id = ObjectId::from("ur10e-1")),
        [format!("\"ur10e-1\" is the id of arms[1] and objects[0]. {tail}")]
    );
    assert_eq!(
        problems(|s| s.objects[0].boxes[0].id = ShapeId::from("ur10e-1-link-1")),
        [format!("\"ur10e-1-link-1\" is the id of arms[1].link_capsules[1] and objects[0].boxes[0]. {tail}")]
    );
    assert_eq!(
        problems(|s| s.equipment[0].id = EquipmentId::from("cube-1")),
        [format!("\"cube-1\" is the id of equipment[0] and objects[0]. {tail}")]
    );
    assert_eq!(
        problems(|s| s.objects[0].boxes[0].id = ShapeId::from("table-1")),
        [format!("\"table-1\" is the id of equipment[0].boxes[0] and objects[0].boxes[0]. {tail}")]
    );
}

#[test]
fn rule_4_numbers_are_finite() {
    assert_eq!(
        problems(|s| s.arms[0].home[1] = f64::NAN),
        ["arms[ur5e-1].home[1] is NaN. Every number must be finite."]
    );
    assert_eq!(
        problems(|s| s.equipment[0].pose.translation[2] = f64::INFINITY),
        ["equipment[table].pose.translation[2] is inf. Every number must be finite."]
    );
    assert_eq!(
        problems(|s| s.equipment[0].boxes[0].pose.translation[0] = f64::NAN),
        ["equipment[table].boxes[table-1].pose.translation[0] is NaN. Every number must be finite."]
    );
    assert_eq!(
        problems(|s| s.arms[1].link_capsules[0].radius = f64::NEG_INFINITY),
        ["arms[ur10e-1].link_capsules[ur10e-1-link-0].radius is -inf. Every number must be finite."]
    );
    assert_eq!(
        problems(|s| s.arms[0].limits.max[3] = f64::NAN),
        ["arms[ur5e-1].limits.max[3] is NaN. Every number must be finite."]
    );
    assert_eq!(
        problems(|s| s.arms[0].t_world_base.rotation[0] = f64::NAN),
        ["arms[ur5e-1].t_world_base.rotation[0] is NaN. Every number must be finite."]
    );
    assert_eq!(
        problems(|s| s.arms[1].tool.cog_m[2] = f64::INFINITY),
        ["arms[ur10e-1].tool.cog_m[2] is inf. Every number must be finite."]
    );
    assert_eq!(
        problems(|s| s.objects[0].boxes[0].size[0] = f64::NAN),
        ["objects[cube-1].boxes[cube-1-box].size[0] is NaN. Every number must be finite."]
    );
}

#[test]
fn rule_5_rotations_are_unit_quaternions() {
    let tail = "Use a unit quaternion [qx, qy, qz, qw] (a rotation of 0 is [0, 0, 0, 1]).";
    assert_eq!(
        problems(|s| s.arms[0].t_world_base.rotation = [0.0; 4]),
        [format!("arms[ur5e-1].t_world_base.rotation has norm 0.000000, not 1. {tail}")]
    );
    assert_eq!(
        problems(|s| s.objects[0].pose.rotation = [0.0, 0.0, 0.0, 1.1]),
        [format!("objects[cube-1].pose.rotation has norm 1.100000, not 1. {tail}")]
    );
    // Euler angles typed in by mistake: [roll, pitch, yaw, 0].
    assert_eq!(
        problems(|s| s.arms[1].tool.t_flange_tcp.rotation = [0.0, 0.0, 1.5, 0.0]),
        [format!("arms[ur10e-1].tool.t_flange_tcp.rotation has norm 1.500000, not 1. {tail}")]
    );
    // Within the tolerance: accepted, and normalized by `to_affine`.
    assert_eq!(problems(|s| s.objects[0].pose.rotation = [0.0, 0.0, 0.0, 1.0 + 9e-7]), Vec::<String>::new());
}

#[test]
fn rule_6_sizes_and_radii_are_positive_and_frames_exist() {
    assert_eq!(
        problems(|s| s.equipment[0].boxes[0].size[1] = 0.0),
        ["equipment[table].boxes[table-1].size[1] is 0 m. A box's edge lengths must be positive."]
    );
    assert_eq!(
        problems(|s| s.arms[0].attachments[0].size[2] = -0.14),
        ["arms[ur5e-1].attachments[ur5e-1-gripper].size[2] is -0.14 m. A box's edge lengths must be positive."]
    );
    assert_eq!(
        problems(|s| s.arms[0].link_capsules[1].radius = -0.01),
        ["arms[ur5e-1].link_capsules[ur5e-1-link-1].radius is -0.01 m. A capsule's radius must be positive."]
    );
    assert_eq!(
        problems(|s| s.arms[0].link_capsules[1].frame = 7),
        ["arms[ur5e-1].link_capsules[ur5e-1-link-1].frame is 7. Use a DH frame from 0 (the base) to 6 (the flange)."]
    );
    assert_eq!(problems(|s| s.arms[0].link_capsules[1].frame = 0), Vec::<String>::new(), "frame 0 is the base");
}

#[test]
fn rule_7_limits_are_ordered_and_within_the_model() {
    // `home[0]` is 0, which is not checked against limits that are not ordered.
    assert_eq!(
        problems(|s| {
            s.arms[0].limits.min[0] = 1.0;
            s.arms[0].limits.max[0] = 1.0;
        }),
        [
            "arms[ur5e-1].limits.min[0] is 1 rad, not below arms[ur5e-1].limits.max[0] (1 rad). Make min smaller than max."
        ]
    );
    assert_eq!(
        problems(|s| s.arms[1].limits.max[0] = 7.0),
        ["arms[ur10e-1].limits.max[0] is 7 rad, above the ur10e's hardware limit 6.283185307179586 rad. A station \
          can narrow an arm's limits, never widen them."]
    );
    assert_eq!(
        problems(|s| s.arms[0].limits.min[2] = -3.2),
        ["arms[ur5e-1].limits.min[2] is -3.2 rad, below the ur5e's hardware limit -3.141592653589793 rad. A station \
          can narrow an arm's limits, never widen them."]
    );
    assert_eq!(
        problems(|s| {
            s.arms[0].limits.min[0] = -1.0;
            s.arms[0].limits.max[0] = 1.0;
        }),
        Vec::<String>::new(),
        "narrower limits are fine"
    );
}

#[test]
fn rule_8_home_is_within_the_limits() {
    assert_eq!(
        problems(|s| s.arms[1].home[2] = 3.3),
        ["arms[ur10e-1].home[2] is 3.3 rad, outside the arm's limits -3.141592653589793..3.141592653589793 rad. Move \
          the home pose inside the limits."]
    );
    assert_eq!(
        problems(|s| s.arms[0].limits.max[1] = -2.0),
        ["arms[ur5e-1].home[1] is -1.5707963267948966 rad, outside the arm's limits -6.283185307179586..-2 rad. Move \
          the home pose inside the limits."]
    );
}

#[test]
fn rule_9_tool_mass_is_not_negative() {
    assert_eq!(
        problems(|s| s.arms[0].tool.mass_kg = -1.0),
        ["arms[ur5e-1].tool.mass_kg is -1 kg. A tool's mass can't be negative."]
    );
    assert_eq!(problems(|s| s.arms[0].tool.mass_kg = 0.0), Vec::<String>::new(), "no tool weighs nothing");
}

#[test]
fn rule_10_excluded_pairs_name_two_existing_shapes_once() {
    let missing = |id: &str| {
        format!(
            "excluded_pairs[0] names {id:?}, which is not a shape in this station. Use the id of a link capsule, an \
             attachment, an equipment box or an object's box."
        )
    };
    assert_eq!(problems(|s| s.excluded_pairs[0].1 = ShapeId::from("table-9")), [missing("table-9")]);
    // An arm is not a shape: its link capsules are.
    assert_eq!(problems(|s| s.excluded_pairs[0].0 = ShapeId::from("ur5e-1")), [missing("ur5e-1")]);
    assert_eq!(
        problems(|s| s.excluded_pairs[0].1 = ShapeId::from("ur5e-1-link-0")),
        ["excluded_pairs[0] names \"ur5e-1-link-0\" twice. A pair needs two different shapes."]
    );
    let again = |s: &mut StationDef, reversed: bool| {
        let (a, b) = s.excluded_pairs[0].clone();
        s.excluded_pairs.push(if reversed { (b, a) } else { (a, b) });
    };
    assert_eq!(
        problems(|s| again(s, false)),
        ["excluded_pairs[1] repeats excluded_pairs[0] (\"ur5e-1-link-0\", \"table-1\"). List each pair once."]
    );
    assert_eq!(
        problems(|s| again(s, true)),
        ["excluded_pairs[1] repeats excluded_pairs[0] (\"table-1\", \"ur5e-1-link-0\"). List each pair once."]
    );
}

#[test]
fn every_problem_is_listed_in_one_pass_in_document_order() {
    let mut s = good_station();
    s.name.clear();
    s.arms[1].home[2] = 3.3;
    s.objects[0].pose.rotation = [0.0; 4];
    s.excluded_pairs.push((ShapeId::from("cube-1-box"), ShapeId::from("nowhere")));
    let got = s.validate().unwrap_err();
    let paths: Vec<_> = got.iter().map(|p| p.path.as_str()).collect();
    assert_eq!(paths, ["name", "arms[ur10e-1].home[2]", "objects[cube-1].pose.rotation", "excluded_pairs[1]"]);
    assert!(got.iter().all(|p: &Problem| p.message.starts_with(&p.path) && p.to_string() == p.message), "{got:#?}");
}

#[test]
fn elements_are_named_by_id_when_it_is_well_formed_and_by_index_otherwise() {
    let mut s = good_station();
    s.arms[0].id = ArmId::from("Bad Id");
    s.arms[0].name.clear();
    s.arms[1].name.clear();
    let paths: Vec<_> = s.validate().unwrap_err().into_iter().map(|p| p.path).collect();
    assert_eq!(paths, ["arms[0].id", "arms[0].name", "arms[ur10e-1].name"]);
}
