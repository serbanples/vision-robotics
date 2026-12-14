//! Helpers shared by the test files.

#![allow(dead_code)]

use std::path::PathBuf;

use glam::{DAffine3, DMat3, DVec3};
use vision_mjcf::Model;

/// The workspace root.
pub fn root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..")
}

/// A Menagerie model from `.local/menagerie/`, or a failure naming the command that fetches it.
pub fn menagerie(file: &str) -> Model {
    let path = root().join(".local/menagerie").join(file);
    assert!(path.is_file(), "{} is missing: run `cargo xtask assets fetch`", path.display());
    Model::read(&path).unwrap()
}

/// (position difference in m, rotation difference in rad).
pub fn dist(a: &DAffine3, b: &DAffine3) -> (f64, f64) {
    (
        (a.translation - b.translation).length(),
        ur_kinematics::rotation_log(&(a.matrix3 * b.matrix3.transpose())).length(),
    )
}

/// A pose from a MuJoCo fixture: `{p, R}` with `R` row-major.
pub fn pose(v: &serde_json::Value) -> DAffine3 {
    let n = |x: &serde_json::Value| x.as_f64().unwrap();
    let r = &v["R"];
    let row = |i: usize| DVec3::new(n(&r[i][0]), n(&r[i][1]), n(&r[i][2]));
    DAffine3 {
        matrix3: DMat3::from_cols(row(0), row(1), row(2)).transpose(),
        translation: DVec3::new(n(&v["p"][0]), n(&v["p"][1]), n(&v["p"][2])),
    }
}

/// 2,000 deterministic joint vectors uniform over ±2π (splitmix64).
pub fn joint_vectors(count: usize) -> Vec<[f64; 6]> {
    let mut state: u64 = 0x5eed_0011;
    let mut next = || {
        state = state.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = state;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        z ^ (z >> 31)
    };
    (0..count)
        .map(|_| {
            std::array::from_fn(|_| ((next() >> 11) as f64 / (1u64 << 53) as f64 * 2.0 - 1.0) * std::f64::consts::TAU)
        })
        .collect()
}
