//! The damped-least-squares solve inside `dls_step`. Replaces ai-ur5's inline `cholesky_solves_spd_system`, which
//! called the private `solve_spd6`; this tests the same solver through the public API instead.
//!
//! For damping `lambda > 0`, `dq = J^T (J J^T + lambda^2 I)^-1 e` is the unique solution of the damped normal equations
//! `(J^T J + lambda^2 I) dq = J^T e` (multiply the first by `J^T J + lambda^2 I` and regroup). So `dls_step`'s answer
//! must satisfy them, whatever `J` is, and a wrong solve can't.

mod common;

use common::{ANY, MODELS, config, joints_in, tool};
use proptest::array::uniform6;
use proptest::prelude::*;
use ur_kinematics::{DhParams, Joints, Kinematics, Twist};

/// `(J^T J + lambda^2 I) dq - J^T e`.
fn normal_equation_residual(k: &Kinematics, q: &Joints, e: &Twist, lambda: f64, dq: &Joints) -> [f64; 6] {
    let jac = k.jacobian(q);
    let rows = jac.rows();
    let jte = jac.transpose_mul(e);
    std::array::from_fn(|i| {
        let jtj_dq: f64 = (0..6).map(|c| (0..6).map(|r| rows[r][i] * rows[r][c]).sum::<f64>() * dq[c]).sum();
        jtj_dq + lambda * lambda * dq[i] - jte[i]
    })
}

fn norm(v: &[f64; 6]) -> f64 {
    v.iter().map(|x| x * x).sum::<f64>().sqrt()
}

/// The residual a correct solve can leave. A Cholesky solve is backward stable, so the residual grows with
/// `||(J J^T + lambda^2 I)^-1|| <= 1 / lambda^2`. Measured worst case over 20,000 random configurations, twists and
/// dampings in [1e-3, 1] on all four models: 9.5e-16 (1 + 1 / lambda^2) ||e||; the bound leaves 100x margin.
fn tolerance(e: &Twist, lambda: f64) -> f64 {
    1e-13 * (1.0 + 1.0 / (lambda * lambda)) * norm(&e.to_array())
}

fn check(dh: DhParams, q: &Joints, e: &Twist, lambda: f64) -> Result<(), String> {
    let k = Kinematics::new(dh).with_tool(tool());
    let dq = k.dls_step(q, e, lambda);
    let r = norm(&normal_equation_residual(&k, q, e, lambda, &dq));
    let tol = tolerance(e, lambda);
    if r <= tol { Ok(()) } else { Err(format!("q={q:?}, lambda={lambda:e}: residual {r:e} > {tol:e}")) }
}

proptest! {
    #![proptest_config(config())]

    #[test]
    fn dls_step_solves_the_damped_normal_equations(
        model in 0..MODELS.len(),
        q in joints_in(ANY),
        e in uniform6(-1.0..1.0),
        log_lambda in -3.0..0.0,
    ) {
        let (name, dh) = MODELS[model];
        let lambda = 10f64.powf(log_lambda);
        check(dh, &q, &Twist::from_array(e), lambda).map_err(|m| TestCaseError::fail(format!("{name}: {m}")))?;
    }
}

#[test]
fn dls_step_solves_the_damped_normal_equations_at_an_exact_singularity() {
    // At q = 0 the elbow (sin q3 = 0) and the wrist (sin q5 = 0) are both singular, so J J^T is rank-deficient and only
    // the damping keeps the system solvable.
    let e = Twist::from_array([0.3, -0.2, 0.1, 0.05, -0.4, 0.2]);
    for (name, dh) in MODELS {
        let k = Kinematics::new(dh);
        let s = k.singularities(&[0.0; 6]);
        assert!(s.elbow == 0.0 && s.wrist == 0.0, "{name}: q = 0 is not singular: {s:?}");
        check(dh, &[0.0; 6], &e, 0.01).unwrap_or_else(|m| panic!("{name}: {m}"));
    }
}

#[test]
fn a_wrong_solve_fails_the_check() {
    // The check's failing case: dq = J^T e (as if J J^T + lambda^2 I were the identity) is not the damped solution.
    let (q, e, lambda) =
        ([0.3, -1.2, 1.4, -1.8, -1.57, 0.2], Twist::from_array([0.3, -0.2, 0.1, 0.05, -0.4, 0.2]), 0.01);
    let k = Kinematics::new(DhParams::UR5E).with_tool(tool());
    let wrong = k.jacobian(&q).transpose_mul(&e);
    let r = norm(&normal_equation_residual(&k, &q, &e, lambda, &wrong));
    assert!(r > 1e6 * tolerance(&e, lambda), "residual {r:e} is within {:e}", tolerance(&e, lambda));
}
