//! Analytic inverse kinematics for UR arms.
//!
//! Follows K. P. Hawkins, "Analytic Inverse Kinematics for the Universal Robots UR-5/UR-10 Arms" (2013),
//! re-derived for UR's standard DH convention. Joints 2, 3 and 4 have parallel axes and joints 5 and 6
//! intersect, so the problem splits:
//!
//! 1. `q1` (2 choices, shoulder left/right): in frame 1, the wrist centre (frame 5's origin) sits `d4` off the
//!    plane the parallel joints move in.
//! 2. `q5` (2 choices, wrist up/down) and `q6`: frame 1's z axis, seen from the flange, is `(s5 c6, -s5 s6, c5)`.
//! 3. `q2`, `q3` (2 choices, elbow up/down), `q4`: a planar two-link arm.

use std::f64::consts::{FRAC_PI_2, PI};

use glam::DAffine3;

use crate::dh::rigid_inverse;
use crate::{JointLimits, Joints, Kinematics, wrap_angle};

/// Below this `|sin q5|`, the wrist counts as singular: joints 4 and 6 are aligned and only `q4 + q6` is
/// determined. [`Kinematics::ik`] then snaps `q5` to 0 or pi, sets `q6` to the hint it is given, and solves `q4`
/// for it, which costs at most about this much (rad) in accuracy.
///
/// Not smaller: at the shoulder singularity `q1` comes from `acos(~1)` and carries ~1e-8 of rounding noise, which
/// shows up in `|sin q5|`.
pub const WRIST_SINGULAR_EPS: f64 = 1e-7;

/// How far `acos` arguments may stray past +-1 from rounding before a pose counts as unreachable.
const DOMAIN_EPS: f64 = 1e-10;

/// Up to 8 IK solutions, stored inline (no allocation). Angles are wrapped to `(-pi, pi]`.
///
/// At a wrist singularity there are at most 4. At a shoulder or elbow singularity pairs of solutions coincide.
///
/// Accuracy (property-tested): FK of every solution is within 1e-9 m and 1e-9 rad of the target when the arm is
/// at least 0.01 from each singularity (see [`crate::Singularities`]), and within 1e-7 at a wrist singularity,
/// including one that coincides with a shoulder singularity.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Solutions {
    q: [Joints; 8],
    len: usize,
}

impl Solutions {
    const EMPTY: Self = Self { q: [[0.0; 6]; 8], len: 0 };

    fn push(&mut self, q: Joints) {
        self.q[self.len] = q;
        self.len += 1;
    }

    /// The solutions found.
    pub fn as_slice(&self) -> &[Joints] {
        &self.q[..self.len]
    }

    /// Iterates over the solutions.
    pub fn iter(&self) -> std::slice::Iter<'_, Joints> {
        self.as_slice().iter()
    }

    /// Number of solutions (0 to 8).
    pub fn len(&self) -> usize {
        self.len
    }

    /// Whether the pose is unreachable.
    pub fn is_empty(&self) -> bool {
        self.len == 0
    }
}

impl<'a> IntoIterator for &'a Solutions {
    type Item = &'a Joints;
    type IntoIter = std::slice::Iter<'a, Joints>;

    fn into_iter(self) -> Self::IntoIter {
        self.iter()
    }
}

/// `acos`/`asin` argument clamped to `[-1, 1]` if within rounding of it; `None` if really outside.
#[inline]
fn unit(x: f64) -> Option<f64> {
    (x.abs() <= 1.0 + DOMAIN_EPS).then(|| x.clamp(-1.0, 1.0))
}

impl Kinematics {
    /// All joint configurations, up to 8, that put the TCP at `target` (base frame). Empty if unreachable.
    ///
    /// Each joint is wrapped to `(-pi, pi]`; use [`JointLimits::closest_equivalent`] or [`Self::ik_nearest`]
    /// to pick among the `+-2 pi` equivalents a UR joint can reach. At a wrist singularity `q6` is set to 0.
    pub fn ik(&self, target: &DAffine3) -> Solutions {
        self.ik_with_q6(target, 0.0)
    }

    /// Like [`Self::ik`], with `q6_hint` used for `q6` at a wrist singularity (`|sin q5| < WRIST_SINGULAR_EPS`).
    pub fn ik_with_q6(&self, target: &DAffine3, q6_hint: f64) -> Solutions {
        let dh = &self.dh;
        let t = *target * rigid_inverse(&self.tool); // flange pose
        let r = t.matrix3;
        let p = t.translation;
        let mut out = Solutions::EMPTY;

        // q1: wrist centre p05 = p06 - d6 z6 satisfies p05 . z1 = d4, with z1 = (sin q1, -cos q1, 0).
        let p05 = p - dh.d6 * r.z_axis;
        let rxy = p05.x.hypot(p05.y);
        let Some(c) = unit(dh.d4 / rxy) else { return out };
        let (psi, phi) = (p05.y.atan2(p05.x), c.acos());

        for q1 in [psi + phi + FRAC_PI_2, psi - phi + FRAC_PI_2] {
            let (s1, c1) = q1.sin_cos();
            // Frame 1's z axis, (s1, -c1, 0) in the base frame, seen from the flange is (s5 c6, -s5 s6, c5).
            let zx = r.x_axis.x * s1 - r.x_axis.y * c1;
            let zy = r.y_axis.x * s1 - r.y_axis.y * c1;
            let zz = r.z_axis.x * s1 - r.z_axis.y * c1;
            // q5 = +-atan2(|s5|, c5), not Hawkins' +-acos(c5): near the wrist singularity acos(1 - 1e-16) is
            // already 1.5e-8, so rounding noise would hide the singularity and q6 would come out arbitrary.
            let s5_abs = zx.hypot(zy);
            let (wrists, n_wrists) = if s5_abs < WRIST_SINGULAR_EPS {
                // Joints 4 and 6 aligned: snap q5 to 0 or pi and let q4 make up whatever q6 the caller wants.
                ([(if zz > 0.0 { 0.0 } else { PI }, q6_hint), (0.0, 0.0)], 1)
            } else {
                let e5 = s5_abs.atan2(zz);
                ([(e5, (-zy).atan2(zx)), (-e5, zy.atan2(-zx))], 2)
            };
            for &(q5, q6) in &wrists[..n_wrists] {
                // Planar part: T14 = A1^-1 T06 A6^-1 A5^-1 = Rz(q2+q3+q4) at (a2 c2 + a3 c23, a2 s2 + a3 s23, d4).
                let t14 = rigid_inverse(&dh.link(0, q1))
                    * t
                    * rigid_inverse(&dh.link(5, q6))
                    * rigid_inverse(&dh.link(4, q5));
                let (x, y) = (t14.translation.x, t14.translation.y);
                let Some(c3) = unit((x * x + y * y - dh.a2 * dh.a2 - dh.a3 * dh.a3) / (2.0 * dh.a2 * dh.a3)) else {
                    continue;
                };
                let e3 = c3.acos();
                let q234 = t14.matrix3.x_axis.y.atan2(t14.matrix3.x_axis.x);
                for q3 in [e3, -e3] {
                    let q2 = y.atan2(x) - (dh.a3 * q3.sin()).atan2(dh.a2 + dh.a3 * c3);
                    let q4 = q234 - q2 - q3;
                    out.push([q1, q2, q3, q4, q5, q6].map(wrap_angle));
                }
            }
        }
        out
    }

    /// The analytic solution for `target` closest to `seed` (sum of squared joint differences), choosing for
    /// each joint the `+-2 pi` equivalent nearest the seed within `limits`. `None` if no solution fits the limits.
    ///
    /// At a wrist singularity, `seed[5]` is kept for `q6`.
    pub fn ik_nearest(&self, target: &DAffine3, seed: &Joints, limits: &JointLimits) -> Option<Joints> {
        let mut best: Option<(f64, Joints)> = None;
        for sol in &self.ik_with_q6(target, seed[5]) {
            let mut q = [0.0; 6];
            let mut cost = 0.0;
            let fits = (0..6).all(|i| match limits.closest_equivalent(i, sol[i], seed[i]) {
                Some(a) => {
                    q[i] = a;
                    cost += (a - seed[i]) * (a - seed[i]);
                    true
                }
                None => false,
            });
            if fits && best.is_none_or(|(c, _)| cost < c) {
                best = Some((cost, q));
            }
        }
        best.map(|(_, q)| q)
    }
}
