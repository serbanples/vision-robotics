//! Damped-least-squares (Levenberg-Marquardt) IK: `dq = J^T (J J^T + lambda^2 I)^-1 e`.

use std::fmt;

use glam::DAffine3;

use crate::{JointLimits, Joints, Kinematics, Twist, pose_error};

/// Floor for the error-scaled damping, so `J J^T + lambda^2 I` stays positive definite at an exact singularity.
const MIN_DAMPING: f64 = 1e-9;

/// Settings for [`Kinematics::ik_dls`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DlsOptions {
    /// Largest damping `lambda`. Larger is more stable near singularities but slower. [`Kinematics::ik_dls`]
    /// uses `min(damping, |error|)`, so the damping fades as the error does.
    pub damping: f64,
    /// Maximum iterations.
    pub max_iters: u32,
    /// Converged when the position error is below this (m)...
    pub pos_tol: f64,
    /// ...and the orientation error is below this (rad).
    pub rot_tol: f64,
    /// Largest change of any joint in one iteration (rad). Larger steps are scaled down, keeping their direction.
    pub max_step: f64,
    /// Every iterate is clamped to these limits.
    pub limits: JointLimits,
}

impl Default for DlsOptions {
    fn default() -> Self {
        Self { damping: 1e-2, max_iters: 100, pos_tol: 1e-6, rot_tol: 1e-6, max_step: 0.25, limits: JointLimits::UR5E }
    }
}

/// Where DLS IK stopped.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DlsSolution {
    /// The joint configuration.
    pub q: Joints,
    /// Iterations used.
    pub iters: u32,
    /// Remaining position error (m).
    pub pos_err: f64,
    /// Remaining orientation error (rad).
    pub rot_err: f64,
}

/// Why DLS IK failed.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum IkError {
    /// The error was still above tolerance after `max_iters`. Holds the last iterate: the target may be out of reach,
    /// blocked by joint limits, or too far from the seed.
    NotConverged(DlsSolution),
}

impl fmt::Display for IkError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NotConverged(s) => write!(
                f,
                "DLS IK did not converge in {} iterations (position error {:.3e} m, orientation error {:.3e} rad)",
                s.iters, s.pos_err, s.rot_err
            ),
        }
    }
}

impl std::error::Error for IkError {}

impl Kinematics {
    /// One damped-least-squares step: the joint change that best moves the TCP by `twist` (base frame)
    /// from configuration `q`. This is the EE-delta action processor's core: call it once per control tick.
    pub fn dls_step(&self, q: &Joints, twist: &Twist, damping: f64) -> Joints {
        let jac = self.jacobian(q);
        let mut a = jac.jjt();
        let lambda2 = damping * damping;
        for (i, row) in a.iter_mut().enumerate() {
            row[i] += lambda2;
        }
        let y = solve_spd6(&a, twist.to_array());
        jac.transpose_mul(&Twist::from_array(y))
    }

    /// Iterates [`Self::dls_step`] from `seed` until the TCP reaches `target` within tolerance.
    ///
    /// Local: it finds the solution in the seed's basin, which is what continuous motion wants, and may stall
    /// at a singularity or joint limit. For a global answer use [`Self::ik`] / [`Self::ik_nearest`].
    pub fn ik_dls(&self, target: &DAffine3, seed: &Joints, opts: &DlsOptions) -> Result<DlsSolution, IkError> {
        let mut q = opts.limits.clamp(seed);
        let mut iters = 0;
        loop {
            let err = pose_error(&self.fk(&q), target);
            let sol = DlsSolution { q, iters, pos_err: err.linear.length(), rot_err: err.angular.length() };
            if sol.pos_err < opts.pos_tol && sol.rot_err < opts.rot_tol {
                return Ok(sol);
            }
            if iters >= opts.max_iters {
                return Err(IkError::NotConverged(sol));
            }
            // Damping that shrinks with the error (after Sugihara 2011): full damping far from the target, nearly
            // Gauss-Newton close to it, so the last digits converge quickly even near a singularity.
            let lambda = opts.damping.min(sol.pos_err.hypot(sol.rot_err)).max(MIN_DAMPING);
            let mut dq = self.dls_step(&q, &err, lambda);
            let largest = dq.iter().fold(0.0_f64, |m, d| m.max(d.abs()));
            if largest > opts.max_step {
                let k = opts.max_step / largest;
                dq.iter_mut().for_each(|d| *d *= k);
            }
            for (qi, di) in q.iter_mut().zip(dq) {
                *qi += di;
            }
            q = opts.limits.clamp(&q);
            iters += 1;
        }
    }
}

/// Solves `a x = b` for a symmetric positive-definite 6x6 `a` by Cholesky decomposition.
fn solve_spd6(a: &[[f64; 6]; 6], b: [f64; 6]) -> [f64; 6] {
    let mut l = [[0.0; 6]; 6];
    for i in 0..6 {
        for j in 0..=i {
            let s = a[i][j] - (0..j).map(|k| l[i][k] * l[j][k]).sum::<f64>();
            if i == j {
                l[i][i] = s.max(f64::MIN_POSITIVE).sqrt();
            } else {
                l[i][j] = s / l[j][j];
            }
        }
    }
    // L y = b, then L^T x = y.
    let mut y = [0.0; 6];
    for i in 0..6 {
        y[i] = (b[i] - (0..i).map(|k| l[i][k] * y[k]).sum::<f64>()) / l[i][i];
    }
    let mut x = [0.0; 6];
    for i in (0..6).rev() {
        x[i] = (y[i] - (i + 1..6).map(|k| l[k][i] * x[k]).sum::<f64>()) / l[i][i];
    }
    x
}
