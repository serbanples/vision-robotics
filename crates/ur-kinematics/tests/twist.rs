//! `rotation_log` on input that isn't a rotation (M0 step 15).

#![allow(missing_docs)]

use ur_kinematics::{DMat3, DVec3, rotation_log};

#[test]
fn a_non_finite_matrix_gives_nan_not_a_panic() {
    for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        let mut m = DMat3::IDENTITY.to_cols_array();
        m[4] = bad;
        assert!(rotation_log(&DMat3::from_cols_array(&m)).is_nan(), "{bad}");
    }
}

#[test]
fn a_rotation_still_gives_its_vector() {
    let v = DVec3::new(0.3, -0.2, 0.5);
    let r = DMat3::from_axis_angle(v.normalize(), v.length());
    assert!((rotation_log(&r) - v).length() < 1e-12);
}
