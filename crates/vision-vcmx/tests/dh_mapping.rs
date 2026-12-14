//! Decision 0003: the VC joint chain against UR's DH kinematics. megatron's chain (`station.v1.json`) and its FK
//! samples (`fk-samples.json`) are committed, so these tests need no `.local/`.

mod common;

use std::fs;

use common::root;
use serde_json::Value;
use ur_kinematics::{DAffine3, DVec3, DhParams, JointLimits, Kinematics};
use vision_vcmx::kinematics::{VcDhMapping, affine_m, check_chain, pose_difference, vc_fk};
use vision_vcmx::{StationJoint, StationRobot};

/// The tolerance decision 0003 records: the largest difference measured over all 10,000 samples (9.2e-13 mm and
/// 3.9e-16 rad), rounded up to the next power of ten.
const POSITION_MM: f64 = 1e-12;
const ROTATION_RAD: f64 = 1e-15;

fn oracle(name: &str) -> Value {
    serde_json::from_str(&fs::read_to_string(root().join("assets/oracle").join(name)).unwrap()).unwrap()
}

fn floats<const N: usize>(v: &Value) -> [f64; N] {
    let a: Vec<f64> = v.as_array().unwrap().iter().map(|x| x.as_f64().unwrap()).collect();
    a.try_into().unwrap()
}

fn robots() -> Vec<StationRobot> {
    oracle("station.v1.json")["station"]["robots"]
        .as_array()
        .unwrap()
        .iter()
        .map(|r| StationRobot {
            id: r["id"].as_str().unwrap().to_owned(),
            name: r["name"].as_str().unwrap().to_owned(),
            model: String::new(),
            base: floats(&r["base"]),
            initial: r["initial"].as_array().unwrap().iter().map(|x| x.as_f64().unwrap()).collect(),
            attachments: vec![],
            joints: r["joints"]
                .as_array()
                .unwrap()
                .iter()
                .map(|j| StationJoint {
                    offset: floats(&j["offset"]),
                    axis: j["axis"].as_str().unwrap().chars().next().unwrap(),
                    sign: j["sign"].as_f64().unwrap(),
                    min: j["min"].as_f64().unwrap(),
                    max: j["max"].as_f64().unwrap(),
                })
                .collect(),
        })
        .collect()
}

/// The DH model for a station robot: the UR10e by name, else the UR5e (step 12 picks it from `RobotModelID`).
fn dh(robot: &StationRobot) -> DhParams {
    if robot.name.contains("UR10e") { DhParams::UR10E } else { DhParams::UR5E }
}

/// `(robot, joints in degrees, megatron's flange as a 3×4)` for every sample.
fn samples() -> Vec<(String, [f64; 6], [f64; 12])> {
    oracle("fk-samples.json")["records"]
        .as_array()
        .unwrap()
        .iter()
        .map(|r| {
            let mdeg: [f64; 6] = floats(&r["mdeg"]);
            (r["robot"].as_str().unwrap().to_owned(), mdeg.map(|m| m / 1000.0), floats(&r["flange"]))
        })
        .collect()
}

fn flange_affine(f: &[f64; 12]) -> DAffine3 {
    DAffine3::from_cols_array(&[
        f[0],
        f[1],
        f[2],
        f[3],
        f[4],
        f[5],
        f[6],
        f[7],
        f[8],
        f[9] / 1000.0,
        f[10] / 1000.0,
        f[11] / 1000.0,
    ])
}

#[test]
#[ignore = "needs the lab station data, which is not public"]
fn vc_fk_reproduces_megatrons_samples() {
    let robots = robots();
    let samples = samples();
    assert_eq!(samples.len(), 10_000);
    let (mut identical, mut worst) = (0, 0.0f64);
    for (id, q, flange) in &samples {
        let robot = robots.iter().find(|r| &r.id == id).unwrap();
        let e = vc_fk(robot, q).0;
        let got = [e[0], e[1], e[2], e[4], e[5], e[6], e[8], e[9], e[10], e[12], e[13], e[14]];
        identical += usize::from(got == *flange);
        worst = got.iter().zip(flange).map(|(a, b)| (a - b).abs()).fold(worst, f64::max);
    }
    // Where V8's `Math.sin`/`cos` and the platform's libm agree to the bit, the port reproduces megatron to the bit;
    // they differ on some angles (decision 0003 records how many), and those samples differ in the last digits.
    println!("vc_fk: {identical} of {} samples bit-identical; largest difference {worst:e}", samples.len());
    assert!(worst <= 1e-11, "vc_fk is {worst:e} from megatron");
    assert!(identical > samples.len() / 2, "only {identical} samples are bit-identical");
}

#[test]
#[ignore = "needs the lab station data, which is not public"]
fn the_mapped_dh_matches_megatron_on_every_sample() {
    let robots = robots();
    let samples = samples();
    for robot in &robots {
        let kin = Kinematics::new(dh(robot));
        let base = affine_m(&robot.base);
        let (mut n, mut position, mut rotation) = (0, 0.0f64, 0.0f64);
        for (_, q, flange) in samples.iter().filter(|(id, _, _)| *id == robot.id) {
            let (p, r) = pose_difference(&flange_affine(flange), &VcDhMapping::UR.vc_flange(&kin, &base, q));
            position = position.max(p);
            rotation = rotation.max(r);
            n += 1;
        }
        println!("{} ({}): {n} samples, largest difference {position:e} mm, {rotation:e} rad", robot.id, robot.name);
        assert_eq!(n, 2000);
        assert!(
            position <= POSITION_MM && rotation <= ROTATION_RAD,
            "{}: {position:e} mm, {rotation:e} rad",
            robot.name
        );
    }
}

#[test]
#[ignore = "needs the lab station data, which is not public"]
fn check_chain_passes_for_every_station_robot() {
    for robot in robots() {
        let a = check_chain(&robot, &dh(&robot), &VcDhMapping::UR);
        println!("{}: check_chain {:e} mm, {:e} rad", robot.id, a.position_mm, a.rotation_rad);
        assert!(a.within(POSITION_MM, ROTATION_RAD), "{}: {a:?}", robot.name);
    }
}

/// Asserts a mapping or chain is reported as at least `mm` or `rad` off, for every robot.
fn assert_off(what: &str, robot: &StationRobot, dh: &DhParams, mapping: &VcDhMapping, mm: f64, rad: f64) {
    let a = check_chain(robot, dh, mapping);
    assert!(a.position_mm >= mm || a.rotation_rad >= rad, "{what} on {}: only {a:?}", robot.name);
}

#[test]
#[ignore = "needs the lab station data, which is not public"]
fn every_part_of_the_mapping_is_needed() {
    for robot in &robots() {
        let dh = dh(robot);
        for i in 0..6 {
            let mut flipped = VcDhMapping::UR;
            flipped.joint_sign[i] = -1.0;
            assert_off(&format!("joint {} flipped", i + 1), robot, &dh, &flipped, 1.0, 0.01);
            let mut turned = VcDhMapping::UR;
            turned.joint_zero[i] = std::f64::consts::FRAC_PI_2;
            assert_off(&format!("joint {} zero 90°", i + 1), robot, &dh, &turned, 1.0, 0.01);
        }
        let unturned = VcDhMapping { flange: DAffine3::IDENTITY, ..VcDhMapping::UR };
        let a = check_chain(robot, &dh, &unturned);
        assert!((a.rotation_rad - std::f64::consts::FRAC_PI_2).abs() < 1e-9, "no flange turn: {a:?}");
        let shifted = VcDhMapping { base: DAffine3::from_translation(DVec3::new(0.001, 0.0, 0.0)), ..VcDhMapping::UR };
        let a = check_chain(robot, &dh, &shifted);
        assert!((a.position_mm - 1.0).abs() < 1e-9, "a base 1 mm off: {a:?}");
    }
}

#[test]
#[ignore = "needs the lab station data, which is not public"]
fn the_wrong_model_or_an_edited_chain_is_reported() {
    for robot in &robots() {
        let wrong = if dh(robot) == DhParams::UR10E { DhParams::UR5E } else { DhParams::UR10E };
        assert_off("the other model", robot, &wrong, &VcDhMapping::UR, 10.0, f64::INFINITY);
        let mut edited = robot.clone();
        edited.joints[2].offset[14] += 1.0;
        let a = check_chain(&edited, &dh(robot), &VcDhMapping::UR);
        assert!(a.position_mm >= 0.5, "joint 3's offset moved 1 mm: {a:?}");
        assert!(!a.within(POSITION_MM, ROTATION_RAD));
        let mut broken = robot.clone();
        broken.joints[0].offset[12] = f64::NAN;
        assert!(
            !check_chain(&broken, &dh(robot), &VcDhMapping::UR).within(POSITION_MM, ROTATION_RAD),
            "a NaN never passes"
        );
    }
}

#[test]
#[ignore = "needs the lab station data, which is not public"]
fn menagerie_and_cb3_parameters_against_megatron() {
    // Recorded in decision 0003, not asserted: Menagerie's rounded DH, and the CB3 UR5 as a check of the measure.
    let robots = robots();
    let samples = samples();
    for (name, model, of) in [
        ("UR5E_MENAGERIE", DhParams::UR5E_MENAGERIE, "UR5e"),
        ("UR10E_MENAGERIE", DhParams::UR10E_MENAGERIE, "UR10e"),
        ("UR5_CB3", DhParams::UR5_CB3, "UR5e"),
    ] {
        let kin = Kinematics::new(model);
        let (mut position, mut rotation) = (0.0f64, 0.0f64);
        for robot in robots.iter().filter(|r| (dh(r) == DhParams::UR10E) == (of == "UR10e")) {
            let base = affine_m(&robot.base);
            for (_, q, flange) in samples.iter().filter(|(id, _, _)| *id == robot.id) {
                let (p, r) = pose_difference(&flange_affine(flange), &VcDhMapping::UR.vc_flange(&kin, &base, q));
                position = position.max(p);
                rotation = rotation.max(r);
            }
        }
        println!("{name} on the {of} chains: largest difference {position:.3} mm, {rotation:e} rad");
        if name == "UR5_CB3" {
            assert!(position > 50.0, "the CB3's DH is far from the e-Series chain: {position} mm");
        }
    }
}

#[test]
#[ignore = "needs the lab station data, which is not public"]
fn the_saved_joints_map_inside_visions_limits() {
    for robot in robots() {
        let q = VcDhMapping::UR.joints_to_dh(&robot.initial.clone().try_into().unwrap());
        let limits = if dh(&robot) == DhParams::UR10E { JointLimits::UR10E } else { JointLimits::UR5E };
        assert!(limits.contains(&q), "{}: {q:?}", robot.name);
        assert_eq!(q[0], robot.initial[0].to_radians());
    }
}
