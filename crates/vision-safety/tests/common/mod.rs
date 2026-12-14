//! Helpers shared by the shield's tests.
#![allow(dead_code)]

use proptest::prelude::*;
use ur_kinematics::{DAffine3, DQuat, DVec3, Joints, Kinematics};
use vision_safety::{Limits, Shield};
use vision_types::ArmModel;

/// A pose inside every model's default workspace: TCP about 0.55 m (UR5e, CB3 UR5) or 0.79 m (UR10e) from the base
/// column.
pub const START: Joints = [0.0, -1.2, 1.5, -1.9, -1.57, 0.0];

pub fn kin(model: ArmModel) -> Kinematics {
    Kinematics::new(model.dh())
}

pub fn limits(model: ArmModel) -> Limits {
    Limits::defaults(model, model.hardware_limits()).unwrap()
}

pub fn shield(model: ArmModel) -> Shield {
    Shield::new(limits(model), model, kin(model), START).unwrap()
}

/// Proptest's case count: `default`, or `PROPTEST_CASES` when it is set, for a soak run
/// (`PROPTEST_CASES=100000 cargo test --release -p vision-safety`), as in `ur-kinematics`.
pub fn cases(default: u32) -> ProptestConfig {
    let cases = std::env::var("PROPTEST_CASES").ok().and_then(|v| v.parse().ok()).unwrap_or(default);
    ProptestConfig::with_cases(cases)
}

pub fn model() -> impl Strategy<Value = ArmModel> {
    prop::sample::select(ArmModel::ALL.to_vec())
}

/// A tool: up to 0.25 m from the flange, any orientation.
pub fn tool() -> impl Strategy<Value = DAffine3> {
    (prop::array::uniform3(-0.05..0.05f64), 0.0..0.25f64, prop::array::uniform3(-1.8..1.8f64)).prop_map(|(xy, z, r)| {
        DAffine3::from_rotation_translation(DQuat::from_scaled_axis(DVec3::from_array(r)), DVec3::new(xy[0], xy[1], z))
    })
}

/// Velocity of a step, rad/s.
pub fn vel(from: &Joints, to: &Joints, dt: f64) -> Joints {
    std::array::from_fn(|i| (to[i] - from[i]) / dt)
}
