//! Forward and inverse kinematics against poses recorded from the MuJoCo scene the policies train in
//! (`scripts/export_kinematics_fixtures.py`).

use serde_json::Value;
use ur_kinematics::{DAffine3, DMat3, DVec3, DhParams, JointLimits, Joints, Kinematics, rotation_log, wrap_angle};

struct Sample {
    q: Joints,
    flange: DAffine3,
    tcp: DAffine3,
}

fn vec3(v: &Value) -> DVec3 {
    let f = |i: usize| v[i].as_f64().unwrap();
    DVec3::new(f(0), f(1), f(2))
}

/// `{"p": [x, y, z], "R": row-major 3x3}` to a transform.
fn pose(v: &Value) -> DAffine3 {
    let rows = [vec3(&v["R"][0]), vec3(&v["R"][1]), vec3(&v["R"][2])];
    DAffine3 { matrix3: DMat3::from_cols_array_2d(&rows.map(|r| r.to_array())).transpose(), translation: vec3(&v["p"]) }
}

fn load() -> (DAffine3, Vec<Sample>) {
    let doc: Value = serde_json::from_str(include_str!("fixtures/mujoco_ur5e_fk.json")).unwrap();
    let samples = doc["samples"]
        .as_array()
        .unwrap()
        .iter()
        .map(|s| Sample {
            q: std::array::from_fn(|i| s["q"][i].as_f64().unwrap()),
            flange: pose(&s["flange"]),
            tcp: pose(&s["tcp"]),
        })
        .collect();
    (pose(&doc["tool"]), samples)
}

/// (position error in m, orientation error in rad).
fn dist(a: &DAffine3, b: &DAffine3) -> (f64, f64) {
    ((a.translation - b.translation).length(), rotation_log(&(a.matrix3 * b.matrix3.transpose())).length())
}

#[test]
fn fixture_tool_is_the_2f85_tcp() {
    let (tool, _) = load();
    assert!((tool.translation - DVec3::new(0.0, 0.0, 0.1558)).length() < 1e-12);
    // The gripper is mounted turned -90 degrees about the flange's z axis.
    let rotvec = rotation_log(&tool.matrix3);
    assert!((rotvec - DVec3::new(0.0, 0.0, -std::f64::consts::FRAC_PI_2)).length() < 1e-12, "{rotvec}");
}

#[test]
fn fk_matches_mujoco_exactly_with_menagerie_geometry() {
    let (tool, samples) = load();
    let kin = Kinematics::new(DhParams::UR5E_MENAGERIE).with_tool(tool);
    for s in &samples {
        for (ours, theirs) in [(kin.fk_flange(&s.q), s.flange), (kin.fk(&s.q), s.tcp)] {
            let (dp, dr) = dist(&ours, &theirs);
            assert!(dp < 1e-9 && dr < 1e-9, "q={:?}: {dp:.2e} m, {dr:.2e} rad", s.q);
        }
    }
}

#[test]
fn nominal_ur5e_is_within_1_5_mm_of_mujoco() {
    // Menagerie rounds UR's DH values to whole millimetres; this bounds what that costs at the flange.
    let (_, samples) = load();
    let kin = Kinematics::new(DhParams::UR5E);
    let worst = samples
        .iter()
        .map(|s| dist(&kin.fk_flange(&s.q), &s.flange))
        .fold((0.0_f64, 0.0_f64), |m, d| (m.0.max(d.0), m.1.max(d.1)));
    assert!(worst.0 < 1.5e-3, "worst flange position error {:.3} mm", worst.0 * 1e3);
    assert!(worst.1 < 1e-12, "same joint axes, so no orientation error: {:.2e} rad", worst.1);
}

#[test]
fn analytic_ik_recovers_recorded_joints() {
    let (tool, samples) = load();
    let kin = Kinematics::new(DhParams::UR5E_MENAGERIE).with_tool(tool);
    for s in &samples {
        let sols = kin.ik(&s.tcp);
        let found = sols.iter().any(|sol| (0..6).all(|i| wrap_angle(sol[i] - s.q[i]).abs() < 1e-7));
        assert!(found, "q={:?} not among {} solutions {:?}", s.q, sols.len(), sols.as_slice());

        let near = kin.ik_nearest(&s.tcp, &s.q, &JointLimits::UR5E).unwrap();
        assert!((0..6).all(|i| (near[i] - s.q[i]).abs() < 1e-7), "{near:?} vs {:?}", s.q);
    }
}
