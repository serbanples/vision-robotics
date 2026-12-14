//! The parameter sets Vision added (`DhParams::UR10E`, `DhParams::UR10E_MENAGERIE`, `DhParams::UR5_CB3`,
//! `JointLimits::UR10E`, `JointLimits::UR5_CB3`), and the copied property tests run on every parameter set besides the
//! UR5e that `properties.rs` covers.

mod common;

use std::f64::consts::{PI, TAU};

use common::{ANY, POLICY_LIMITS, config, det6, dist, joints_in, same_mod_2pi, sq_dist, tool};
use proptest::array::uniform6;
use proptest::prelude::*;
use ur_kinematics::{
    DMat3, DVec3, DhParams, DlsOptions, JointLimits, Joints, Kinematics, Twist, rotation_log, wrap_angle,
};

/// Universal Robots, "DH Parameters for calculations of kinematics and dynamics" (universal-robots.com, last modified
/// 2018-10-04), read 2026-12-03: the `d` and `a` columns of its "UR5e/UR7e", "UR10e/UR12e" and "UR5" tables.
#[test]
fn constants_match_urs_published_tables() {
    let table = |d1, a2, a3, d4, d5, d6| DhParams { d1, a2, a3, d4, d5, d6 };
    assert_eq!(DhParams::UR5E, table(0.1625, -0.425, -0.3922, 0.1333, 0.0997, 0.0996));
    assert_eq!(DhParams::UR10E, table(0.1807, -0.6127, -0.57155, 0.17415, 0.11985, 0.11655));
    assert_eq!(DhParams::UR5_CB3, table(0.089159, -0.425, -0.39225, 0.10915, 0.09465, 0.0823));
}

/// ros-industrial `universal_robot`, kinetic-devel, `ur_e_description/urdf/ur10e.urdf.xacro`, read 2026-12-03: the URDF
/// that Menagerie's UR10e was converted from. DH d4 is the sum of its three lateral offsets.
#[test]
fn ur10e_menagerie_matches_its_urdf() {
    let (shoulder_offset, elbow_offset, wrist_1_length) = (0.176, -0.137, 0.135);
    let urdf = DhParams {
        d1: 0.181,
        a2: -0.613,
        a3: -0.571,
        d4: shoulder_offset + elbow_offset + wrist_1_length,
        d5: 0.120,
        d6: 0.117,
    };
    let m = DhParams::UR10E_MENAGERIE;
    let ours = [m.d1, m.a2, m.a3, m.d4, m.d5, m.d6];
    let theirs = [urdf.d1, urdf.a2, urdf.a3, urdf.d4, urdf.d5, urdf.d6];
    assert!(ours.iter().zip(theirs).all(|(a, b)| (a - b).abs() < 1e-15), "{m:?} vs {urdf:?}");
}

/// Universal Robots' `ur_description`, `config/ur10e/joint_limits.yaml`, read 2026-12-03: +-360 degrees on every
/// joint, the elbow +-180.
#[test]
fn ur10e_and_ur5_cb3_limits_match_ur_description() {
    // `config/ur10e/joint_limits.yaml` and `config/ur5/joint_limits.yaml` give the same degrees.
    let max_deg = [360.0, 360.0, 180.0, 360.0, 360.0, 360.0_f64];
    for (name, l) in [("UR10E", JointLimits::UR10E), ("UR5_CB3", JointLimits::UR5_CB3)] {
        for (i, deg) in max_deg.into_iter().enumerate() {
            let max = deg.to_radians();
            assert!((l.max[i] - max).abs() < 1e-15 && (l.min[i] + max).abs() < 1e-15, "{name} joint {i}: {l:?}");
        }
        assert_eq!(l.max, [TAU, TAU, PI, TAU, TAU, TAU], "{name}");
        assert_eq!(l.min, l.max.map(|m| -m), "{name}");
    }
}

/// At `q = 0` the arm lies stretched along the base's -x axis: the flange is at `(a2 + a3, -(d4 + d6), d1 - d5)`, with
/// its axes along the base's x, z and -y.
#[test]
fn zero_pose_is_the_closed_form() {
    let cases = [
        (DhParams::UR5E, [-0.8172, -0.2329, 0.0628]),
        (DhParams::UR5E_MENAGERIE, [-0.817, -0.234, 0.063]),
        (DhParams::UR10E, [-1.18425, -0.2907, 0.06085]),
        (DhParams::UR10E_MENAGERIE, [-1.184, -0.291, 0.061]),
        (DhParams::UR5_CB3, [-0.81725, -0.19145, -0.005491]),
    ];
    let axes = DMat3::from_cols(DVec3::X, DVec3::Z, -DVec3::Y);
    for (dh, expected) in cases {
        let flange = Kinematics::new(dh).fk_flange(&[0.0; 6]);
        let closed_form = DVec3::new(dh.a2 + dh.a3, -(dh.d4 + dh.d6), dh.d1 - dh.d5);
        assert!((flange.translation - closed_form).length() < 1e-15, "{dh:?}: {}", flange.translation);
        assert!((flange.translation - DVec3::from_array(expected)).length() < 1e-15, "{dh:?}: {}", flange.translation);
        assert!((flange.matrix3 - axes).abs_diff_eq(DMat3::ZERO, 1e-15), "{dh:?}: {}", flange.matrix3);
    }
}

#[test]
fn every_model_has_its_own_geometry() {
    // Guards against a table pasted under the wrong name.
    let all = [DhParams::UR5E, DhParams::UR5E_MENAGERIE, DhParams::UR10E, DhParams::UR10E_MENAGERIE, DhParams::UR5_CB3];
    for (i, a) in all.iter().enumerate() {
        for b in &all[i + 1..] {
            assert_ne!(a, b);
        }
    }
}

// The properties of `properties.rs`, for any parameter set. Same strategies and tolerances; the model is a parameter.

fn kin(dh: DhParams) -> Kinematics {
    Kinematics::new(dh).with_tool(tool())
}

/// Configurations within `limits` at least `margin` from all three singularities of `dh`.
fn regular_in(dh: DhParams, limits: JointLimits, margin: f64) -> impl Strategy<Value = Joints> {
    joints_in(limits).prop_filter("near a singularity", move |q| kin(dh).singularities(q).min(1.0) > margin)
}

fn fk_ik_roundtrip(dh: DhParams, q: Joints) -> Result<(), TestCaseError> {
    let k = kin(dh);
    let target = k.fk(&q);
    let sols = k.ik(&target);
    prop_assert!(sols.iter().any(|s| same_mod_2pi(s, &q, 1e-8)), "q={q:?} not in {:?}", sols.as_slice());
    for s in &sols {
        let (dp, dr) = dist(&k.fk(s), &target);
        prop_assert!(dp < 1e-9 && dr < 1e-9, "solution {s:?}: {dp:.2e} m, {dr:.2e} rad");
        prop_assert!(JointLimits::UR5E.contains(s));
    }
    Ok(())
}

fn ik_at_wrist_singularity_keeps_the_q6_hint(dh: DhParams, mut q: Joints, flip: bool) -> Result<(), TestCaseError> {
    q[4] = if flip { PI } else { 0.0 };
    let k = kin(dh);
    let target = k.fk(&q);
    let sols = k.ik_with_q6(&target, q[5]);
    prop_assert!(!sols.is_empty());
    for s in &sols {
        let (dp, dr) = dist(&k.fk(s), &target);
        prop_assert!(dp < 1e-7 && dr < 1e-7, "solution {s:?}: {dp:.2e} m, {dr:.2e} rad");
        if s[4].sin().abs() < 1e-9 {
            prop_assert!(wrap_angle(s[5] - q[5]).abs() < 1e-12, "q6 {} is not the hint {}", s[5], q[5]);
        }
    }
    prop_assert!(sols.iter().any(|s| same_mod_2pi(s, &q, 1e-7)), "q={q:?} not in {:?}", sols.as_slice());
    Ok(())
}

fn ik_nearest_respects_limits_and_is_at_least_as_close_as_q(
    dh: DhParams,
    q: Joints,
    noise: [f64; 6],
) -> Result<(), TestCaseError> {
    let k = kin(dh);
    let target = k.fk(&q);
    let seed: Joints = std::array::from_fn(|i| q[i] + noise[i]);
    let near = k.ik_nearest(&target, &seed, &POLICY_LIMITS).expect("q itself is a solution within the limits");
    prop_assert!(POLICY_LIMITS.contains(&near));
    let (dp, dr) = dist(&k.fk(&near), &target);
    prop_assert!(dp < 1e-9 && dr < 1e-9);
    prop_assert!(sq_dist(&near, &seed) <= sq_dist(&q, &seed) + 1e-9);
    Ok(())
}

fn jacobian_matches_finite_differences(dh: DhParams, q: Joints) -> Result<(), TestCaseError> {
    let k = kin(dh);
    let jac = k.jacobian(&q);
    let h = 1e-6;
    for j in 0..6 {
        let (mut qp, mut qm) = (q, q);
        qp[j] += h;
        qm[j] -= h;
        let (tp, tm) = (k.fk(&qp), k.fk(&qm));
        let v = (tp.translation - tm.translation) / (2.0 * h);
        let w = rotation_log(&(tp.matrix3 * tm.matrix3.transpose())) / (2.0 * h);
        prop_assert!((v - jac.linear[j]).length() < 1e-7, "joint {j}: {v} vs {}", jac.linear[j]);
        prop_assert!((w - jac.angular[j]).length() < 1e-7, "joint {j}: {w} vs {}", jac.angular[j]);
    }
    Ok(())
}

fn jacobian_determinant_has_closed_form(dh: DhParams, q: Joints) -> Result<(), TestCaseError> {
    let k = kin(dh);
    let s = k.singularities(&q);
    let expected = k.dh.a2 * k.dh.a3 * s.shoulder * s.elbow * s.wrist;
    let det = det6(k.jacobian(&q).rows());
    prop_assert!((det - expected).abs() < 1e-12, "det {det:e} vs {expected:e}");
    Ok(())
}

fn dls_step_follows_the_twist(dh: DhParams, q: Joints, v: [f64; 6]) -> Result<(), TestCaseError> {
    let k = kin(dh);
    let twist = Twist::from_array(v);
    let dq = k.dls_step(&q, &twist, 1e-7);
    let got = k.jacobian(&q).mul(&dq);
    prop_assert!((got.linear - twist.linear).length() < 1e-8 && (got.angular - twist.angular).length() < 1e-8);
    Ok(())
}

fn dls_converges_to_an_analytic_solution(dh: DhParams, q: Joints, noise: [f64; 6]) -> Result<(), TestCaseError> {
    let k = kin(dh);
    let target = k.fk(&q);
    let seed: Joints = std::array::from_fn(|i| q[i] + noise[i]);
    let opts = DlsOptions { pos_tol: 1e-10, rot_tol: 1e-10, ..DlsOptions::default() };
    let sol = k.ik_dls(&target, &seed, &opts).map_err(|e| TestCaseError::fail(e.to_string()))?;
    let (dp, dr) = dist(&k.fk(&sol.q), &target);
    prop_assert!(dp < opts.pos_tol && dr < opts.rot_tol);
    let analytic = k.ik(&target);
    prop_assert!(
        analytic.iter().any(|a| same_mod_2pi(a, &sol.q, 1e-6)),
        "{:?} not in {:?}",
        sol.q,
        analytic.as_slice()
    );
    Ok(())
}

/// The seven properties as tests of one parameter set, in a module named after it.
macro_rules! properties_for {
    ($model:ident, $dh:expr) => {
        mod $model {
            use super::*;

            proptest! {
                #![proptest_config(config())]

                #[test]
                fn fk_ik_roundtrip(q in regular_in($dh, ANY, 0.01)) {
                    super::fk_ik_roundtrip($dh, q)?;
                }

                #[test]
                fn ik_at_wrist_singularity_keeps_the_q6_hint(q in joints_in(ANY), flip in any::<bool>()) {
                    super::ik_at_wrist_singularity_keeps_the_q6_hint($dh, q, flip)?;
                }

                #[test]
                fn ik_nearest_respects_limits_and_is_at_least_as_close_as_q(
                    q in regular_in($dh, POLICY_LIMITS, 0.01),
                    noise in uniform6(-0.5..0.5),
                ) {
                    super::ik_nearest_respects_limits_and_is_at_least_as_close_as_q($dh, q, noise)?;
                }

                #[test]
                fn jacobian_matches_finite_differences(q in joints_in(ANY)) {
                    super::jacobian_matches_finite_differences($dh, q)?;
                }

                #[test]
                fn jacobian_determinant_has_closed_form(q in joints_in(ANY)) {
                    super::jacobian_determinant_has_closed_form($dh, q)?;
                }

                #[test]
                fn dls_step_follows_the_twist(q in regular_in($dh, ANY, 0.05), v in uniform6(-0.01..0.01)) {
                    super::dls_step_follows_the_twist($dh, q, v)?;
                }

                #[test]
                fn dls_converges_to_an_analytic_solution(
                    q in regular_in($dh, ANY, 0.1),
                    noise in uniform6(-0.05..0.05),
                ) {
                    super::dls_converges_to_an_analytic_solution($dh, q, noise)?;
                }
            }
        }
    };
}

properties_for!(ur10e, DhParams::UR10E);
properties_for!(ur10e_menagerie, DhParams::UR10E_MENAGERIE);
properties_for!(ur5_cb3, DhParams::UR5_CB3);
properties_for!(ur5e_menagerie, DhParams::UR5E_MENAGERIE);
