//! Property tests: random configurations, checked against identities that must hold for every one.

use std::f64::consts::{FRAC_PI_2, PI};

use proptest::array::uniform6;
use proptest::prelude::*;
use ur_kinematics::{
    DAffine3, DQuat, DVec3, DhParams, DlsOptions, IkError, JointLimits, Joints, Kinematics, Twist, rotation_log,
    wrap_angle,
};

/// The UR5e with a TCP that is offset *and* tilted, so tool handling is exercised everywhere.
fn kin() -> Kinematics {
    let tool = DAffine3::from_rotation_translation(
        DQuat::from_scaled_axis(DVec3::new(0.1, -0.2, -FRAC_PI_2)),
        DVec3::new(0.01, -0.02, 0.1558),
    );
    Kinematics::new(DhParams::UR5E).with_tool(tool)
}

/// The joint-target limits the policies are trained with (`ur5lab/robots/ur5e/sim/constant.py`).
const POLICY_LIMITS: JointLimits =
    JointLimits { min: [-FRAC_PI_2, -PI, 0.0, -PI, -PI, -PI], max: [FRAC_PI_2, 0.0, PI, 0.0, 0.0, PI] };

const ANY: JointLimits = JointLimits { min: [-PI; 6], max: [PI; 6] };

/// Uniform configurations within `limits`.
fn joints_in(l: JointLimits) -> impl Strategy<Value = Joints> {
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

fn joints() -> impl Strategy<Value = Joints> {
    joints_in(ANY)
}

/// Configurations within `limits` away from all three singularities: `|sin q3|`, `|sin q5|` and the shoulder
/// distance in metres all above `margin`.
fn regular_in(limits: JointLimits, margin: f64) -> impl Strategy<Value = Joints> {
    joints_in(limits).prop_filter("near a singularity", move |q| kin().singularities(q).min(1.0) > margin)
}

fn regular(margin: f64) -> impl Strategy<Value = Joints> {
    regular_in(ANY, margin)
}

/// 2000 cases by default; `PROPTEST_CASES=200000 cargo test --release` for a soak run. The singularity filters
/// reject ~30% of draws, so the reject budget grows with the case count.
fn config() -> ProptestConfig {
    let cases = std::env::var("PROPTEST_CASES").ok().and_then(|v| v.parse().ok()).unwrap_or(2000);
    ProptestConfig { cases, max_local_rejects: 10 * cases, max_global_rejects: 10 * cases, ..ProptestConfig::default() }
}

/// (position error in m, orientation error in rad).
fn dist(a: &DAffine3, b: &DAffine3) -> (f64, f64) {
    ((a.translation - b.translation).length(), rotation_log(&(a.matrix3 * b.matrix3.transpose())).length())
}

fn same_mod_2pi(a: &Joints, b: &Joints, tol: f64) -> bool {
    (0..6).all(|i| wrap_angle(a[i] - b[i]).abs() < tol)
}

fn sq_dist(a: &Joints, b: &Joints) -> f64 {
    (0..6).map(|i| (a[i] - b[i]).powi(2)).sum()
}

/// Determinant by Gaussian elimination with partial pivoting.
#[allow(clippy::needless_range_loop, reason = "the inner loop reads row c while it writes row r")]
fn det6(mut m: [[f64; 6]; 6]) -> f64 {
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
        for r in c + 1..6 {
            let f = m[r][c] / m[c][c];
            for k in c..6 {
                m[r][k] -= f * m[c][k];
            }
        }
    }
    det
}

proptest! {
    #![proptest_config(config())]

    #[test]
    fn fk_ik_roundtrip(q in regular(0.01)) {
        let k = kin();
        let target = k.fk(&q);
        let sols = k.ik(&target);
        prop_assert!(sols.iter().any(|s| same_mod_2pi(s, &q, 1e-8)), "q={q:?} not in {:?}", sols.as_slice());
        for s in &sols {
            let (dp, dr) = dist(&k.fk(s), &target);
            prop_assert!(dp < 1e-9 && dr < 1e-9, "solution {s:?}: {dp:.2e} m, {dr:.2e} rad");
            prop_assert!(JointLimits::UR5E.contains(s));
        }
    }

    #[test]
    fn ik_at_wrist_singularity_keeps_the_q6_hint(q in joints(), flip in any::<bool>()) {
        // q5 = 0 or pi: joints 4 and 6 are aligned, so any q6 works if q4 makes up the difference.
        let mut q = q;
        q[4] = if flip { PI } else { 0.0 };
        let k = kin();
        let target = k.fk(&q);
        let sols = k.ik_with_q6(&target, q[5]);
        prop_assert!(!sols.is_empty());
        for s in &sols {
            // Looser than away from singularities: if the shoulder is singular too, q1 comes from acos(~1) and
            // carries ~1e-8 of rounding noise.
            let (dp, dr) = dist(&k.fk(s), &target);
            prop_assert!(dp < 1e-7 && dr < 1e-7, "solution {s:?}: {dp:.2e} m, {dr:.2e} rad");
            // The other shoulder branch has a different, regular q5; only singular solutions take the hint.
            if s[4].sin().abs() < 1e-9 {
                prop_assert!(wrap_angle(s[5] - q[5]).abs() < 1e-12, "q6 {} is not the hint {}", s[5], q[5]);
            }
        }
        // So the configuration we started from comes back exactly, not a q4/q6 trade of it.
        prop_assert!(sols.iter().any(|s| same_mod_2pi(s, &q, 1e-7)), "q={q:?} not in {:?}", sols.as_slice());
    }

    #[test]
    fn ik_nearest_respects_limits_and_is_at_least_as_close_as_q(
        q in regular_in(POLICY_LIMITS, 0.01),
        noise in uniform6(-0.5..0.5),
    ) {
        let k = kin();
        let target = k.fk(&q);
        let seed: Joints = std::array::from_fn(|i| q[i] + noise[i]);
        let near = k.ik_nearest(&target, &seed, &POLICY_LIMITS).expect("q itself is a solution within the limits");
        prop_assert!(POLICY_LIMITS.contains(&near));
        let (dp, dr) = dist(&k.fk(&near), &target);
        prop_assert!(dp < 1e-9 && dr < 1e-9);
        // Up to rounding: the analytic copy of q agrees with q to ~1e-10 rad.
        prop_assert!(sq_dist(&near, &seed) <= sq_dist(&q, &seed) + 1e-9);
    }

    #[test]
    fn jacobian_matches_finite_differences(q in joints()) {
        let k = kin();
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
    }

    #[test]
    fn jacobian_determinant_has_closed_form(q in joints()) {
        let k = kin();
        let s = k.singularities(&q);
        let expected = k.dh.a2 * k.dh.a3 * s.shoulder * s.elbow * s.wrist;
        let det = det6(k.jacobian(&q).rows());
        prop_assert!((det - expected).abs() < 1e-12, "det {det:e} vs {expected:e}");
    }

    #[test]
    fn dls_step_follows_the_twist(q in regular(0.05), v in uniform6(-0.01..0.01)) {
        // With almost no damping and a well-conditioned Jacobian, J dq reproduces the requested twist.
        let k = kin();
        let twist = Twist::from_array(v);
        let dq = k.dls_step(&q, &twist, 1e-7);
        let got = k.jacobian(&q).mul(&dq);
        prop_assert!((got.linear - twist.linear).length() < 1e-8 && (got.angular - twist.angular).length() < 1e-8);
    }

    #[test]
    fn dls_converges_to_an_analytic_solution(q in regular(0.1), noise in uniform6(-0.05..0.05)) {
        // DLS is local: a seed across a singularity from the target can stall on it (at full stretch J^T e has no
        // radial part), so the seed stays on q's side. Where it stops must be one of the analytic solutions,
        // so the two solvers check each other.
        let k = kin();
        let target = k.fk(&q);
        let seed: Joints = std::array::from_fn(|i| q[i] + noise[i]);
        // Solve tightly: a 1 um pose tolerance still leaves ~1e-4 rad of slack in joint space near a singularity.
        let opts = DlsOptions { pos_tol: 1e-10, rot_tol: 1e-10, ..DlsOptions::default() };
        let sol = k.ik_dls(&target, &seed, &opts).map_err(|e| TestCaseError::fail(e.to_string()))?;
        let (dp, dr) = dist(&k.fk(&sol.q), &target);
        prop_assert!(dp < opts.pos_tol && dr < opts.rot_tol);
        let analytic = k.ik(&target);
        prop_assert!(analytic.iter().any(|a| same_mod_2pi(a, &sol.q, 1e-6)), "{:?} not in {:?}", sol.q, analytic.as_slice());
    }
}

#[test]
fn unreachable_targets_fail_cleanly() {
    let k = kin();
    let far = DAffine3::from_translation(DVec3::new(2.0, 0.0, 0.5));
    assert!(k.ik(&far).is_empty());
    assert!(k.ik_nearest(&far, &[0.0; 6], &JointLimits::UR5E).is_none());
    let err = k.ik_dls(&far, &[0.0, -1.0, 1.0, -1.0, -1.0, 0.0], &DlsOptions::default()).unwrap_err();
    let IkError::NotConverged(last) = err;
    assert!(last.pos_err > 0.5);
}

#[test]
fn frames_end_at_the_flange() {
    let k = kin();
    let q = [0.3, -1.2, 1.4, -1.8, -1.57, 0.2];
    let f = k.frames(&q);
    assert_eq!(f[0], DAffine3::IDENTITY);
    assert_eq!(f[6], k.fk_flange(&q));
    assert_eq!(k.fk(&q), k.fk_flange(&q) * k.tool);
}
