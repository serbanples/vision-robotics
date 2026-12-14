//! Helpers shared by the test files Vision added (`dls.rs`, `models.rs`, `allocation.rs`, `mujoco_ur10e.rs`). The files
//! copied from ai-ur5 keep their own copies of these, unchanged.

// Every test file compiles its own copy of this module and uses only some of it.
#![allow(dead_code)]

use std::f64::consts::{FRAC_PI_2, PI};

use proptest::prelude::*;
use serde_json::Value;
use ur_kinematics::{DAffine3, DMat3, DQuat, DVec3, DhParams, JointLimits, Joints, rotation_log, wrap_angle};

/// Every parameter set the crate defines, by name.
pub const MODELS: [(&str, DhParams); 5] = [
    ("UR5E", DhParams::UR5E),
    ("UR5E_MENAGERIE", DhParams::UR5E_MENAGERIE),
    ("UR10E", DhParams::UR10E),
    ("UR10E_MENAGERIE", DhParams::UR10E_MENAGERIE),
    ("UR5_CB3", DhParams::UR5_CB3),
];

/// A TCP that is offset *and* tilted, so tool handling is exercised everywhere (the same tool as `properties.rs`).
pub fn tool() -> DAffine3 {
    DAffine3::from_rotation_translation(
        DQuat::from_scaled_axis(DVec3::new(0.1, -0.2, -FRAC_PI_2)),
        DVec3::new(0.01, -0.02, 0.1558),
    )
}

/// The joint-target limits the policies are trained with (`ur5lab/robots/ur5e/sim/constant.py`), as in
/// `properties.rs`.
pub const POLICY_LIMITS: JointLimits =
    JointLimits { min: [-FRAC_PI_2, -PI, 0.0, -PI, -PI, -PI], max: [FRAC_PI_2, 0.0, PI, 0.0, 0.0, PI] };

/// Every joint in `[-pi, pi]`.
pub const ANY: JointLimits = JointLimits { min: [-PI; 6], max: [PI; 6] };

/// Uniform configurations within `l`.
pub fn joints_in(l: JointLimits) -> impl Strategy<Value = Joints> {
    (
        l.min[0]..l.max[0],
        l.min[1]..l.max[1],
        l.min[2]..l.max[2],
        l.min[3]..l.max[3],
        l.min[4]..l.max[4],
        l.min[5]..l.max[5],
    )
        .prop_map(|(a, b, c, d, e, f)| [a, b, c, d, e, f])
}

/// 2000 cases by default, or `PROPTEST_CASES`, like `properties.rs`. The singularity filters reject some draws, so
/// the reject budget grows with the case count.
pub fn config() -> ProptestConfig {
    let cases = std::env::var("PROPTEST_CASES").ok().and_then(|v| v.parse().ok()).unwrap_or(2000);
    ProptestConfig { cases, max_local_rejects: 10 * cases, max_global_rejects: 10 * cases, ..ProptestConfig::default() }
}

/// (position error in m, orientation error in rad).
pub fn dist(a: &DAffine3, b: &DAffine3) -> (f64, f64) {
    ((a.translation - b.translation).length(), rotation_log(&(a.matrix3 * b.matrix3.transpose())).length())
}

/// Whether `a` and `b` are the same configuration up to multiples of 2 pi per joint, within `tol` rad.
pub fn same_mod_2pi(a: &Joints, b: &Joints, tol: f64) -> bool {
    (0..6).all(|i| wrap_angle(a[i] - b[i]).abs() < tol)
}

/// Sum of squared joint differences.
pub fn sq_dist(a: &Joints, b: &Joints) -> f64 {
    (0..6).map(|i| (a[i] - b[i]).powi(2)).sum()
}

/// Determinant by Gaussian elimination with partial pivoting.
pub fn det6(mut m: [[f64; 6]; 6]) -> f64 {
    let mut det = 1.0;
    for c in 0..6 {
        let p = (c..6).max_by(|&a, &b| m[a][c].abs().total_cmp(&m[b][c].abs())).unwrap();
        if p != c {
            m.swap(p, c);
            det = -det;
        }
        det *= m[c][c];
        if m[c][c] == 0.0 {
            return 0.0;
        }
        let pivot = m[c];
        for row in &mut m[c + 1..] {
            let f = row[c] / pivot[c];
            for (x, p) in row[c..].iter_mut().zip(&pivot[c..]) {
                *x -= f * p;
            }
        }
    }
    det
}

/// `n` deterministic joint configurations, uniform in `[-pi, pi)`, from the benchmark's xorshift (no `rand`).
pub fn configs(n: usize) -> Vec<Joints> {
    let mut s: u64 = 0x9E37_79B9_7F4A_7C15;
    let mut next = move || {
        s ^= s << 13;
        s ^= s >> 7;
        s ^= s << 17;
        (s >> 11) as f64 / (1u64 << 53) as f64 * 2.0 * PI - PI
    };
    (0..n).map(|_| std::array::from_fn(|_| next())).collect()
}

/// `{"p": [x, y, z], "R": row-major 3x3}` to a transform.
pub fn pose(v: &Value) -> DAffine3 {
    let vec3 = |v: &Value| DVec3::new(v[0].as_f64().unwrap(), v[1].as_f64().unwrap(), v[2].as_f64().unwrap());
    let rows = [vec3(&v["R"][0]), vec3(&v["R"][1]), vec3(&v["R"][2])];
    DAffine3 { matrix3: DMat3::from_cols_array_2d(&rows.map(|r| r.to_array())).transpose(), translation: vec3(&v["p"]) }
}

/// One recorded configuration of a MuJoCo fixture, with its site poses in the base frame.
pub struct Sample {
    pub q: Joints,
    pub flange: DAffine3,
    pub tcp: DAffine3,
    /// Menagerie's own `attachment_site` (only in fixtures written by Vision's exporter).
    pub attachment_site: Option<DAffine3>,
}

/// A fixture written by `tools/export_mujoco_fixture.py`: its metadata, the tool (TCP in the flange frame) and the
/// samples.
pub struct Fixture {
    pub doc: Value,
    pub tool: DAffine3,
    pub samples: Vec<Sample>,
}

/// Parses a fixture's JSON text.
pub fn fixture(json: &str) -> Fixture {
    let doc: Value = serde_json::from_str(json).unwrap();
    let samples = doc["samples"]
        .as_array()
        .unwrap()
        .iter()
        .map(|s| Sample {
            q: std::array::from_fn(|i| s["q"][i].as_f64().unwrap()),
            flange: pose(&s["flange"]),
            tcp: pose(&s["tcp"]),
            attachment_site: s.get("attachment_site").map(pose),
        })
        .collect();
    Fixture { tool: pose(&doc["tool"]), samples, doc }
}
