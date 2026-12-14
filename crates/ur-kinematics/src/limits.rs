use std::f64::consts::{PI, TAU};

use crate::Joints;

/// Inclusive joint position limits, in radians.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct JointLimits {
    /// Lower limit per joint.
    pub min: Joints,
    /// Upper limit per joint.
    pub max: Joints,
}

impl JointLimits {
    /// The UR5e's usable range: +-2 pi on every joint except the elbow, which the shoulder blocks
    /// past about +-pi. Same as MuJoCo Menagerie and `ur_description`.
    pub const UR5E: Self = Self { min: [-TAU, -TAU, -PI, -TAU, -TAU, -TAU], max: [TAU, TAU, PI, TAU, TAU, TAU] };

    /// The UR10e's usable range, the same as the UR5e's: +-2 pi on every joint except the elbow, +-pi. From Universal
    /// Robots' `ur_description` (`config/ur10e/joint_limits.yaml`: +-360 degrees, elbow +-180) and MuJoCo Menagerie's
    /// `universal_robots_ur10e` (6.28319 and 3.1415, rounded); checked 2026-12-03.
    pub const UR10E: Self = Self { min: [-TAU, -TAU, -PI, -TAU, -TAU, -TAU], max: [TAU, TAU, PI, TAU, TAU, TAU] };

    /// The CB3-series UR5's usable range, the same again: +-2 pi on every joint except the elbow, +-pi. From Universal
    /// Robots' `ur_description` (`config/ur5/joint_limits.yaml`, which cites the "UR5 User Manual, UR5/CB3, Version
    /// 3.13": +-360 degrees, elbow +-180, because the shoulder blocks the elbow past about +-pi); checked 2026-12-03.
    pub const UR5_CB3: Self = Self { min: [-TAU, -TAU, -PI, -TAU, -TAU, -TAU], max: [TAU, TAU, PI, TAU, TAU, TAU] };

    /// Whether every joint is within its limits.
    pub fn contains(&self, q: &Joints) -> bool {
        (0..6).all(|i| q[i] >= self.min[i] && q[i] <= self.max[i])
    }

    /// `q` with each joint clamped to its limits.
    pub fn clamp(&self, q: &Joints) -> Joints {
        std::array::from_fn(|i| q[i].clamp(self.min[i], self.max[i]))
    }

    /// The angle equivalent to `angle` (mod 2 pi) that is within joint `i`'s limits and closest to `near`,
    /// or `None` if no equivalent angle is within the limits.
    pub fn closest_equivalent(&self, i: usize, angle: f64, near: f64) -> Option<f64> {
        let base = near + wrap_angle(angle - near);
        [base, base - TAU, base + TAU]
            .into_iter()
            .filter(|a| *a >= self.min[i] && *a <= self.max[i])
            .min_by(|a, b| (a - near).abs().total_cmp(&(b - near).abs()))
    }
}

impl Default for JointLimits {
    fn default() -> Self {
        Self::UR5E
    }
}

/// `angle` wrapped to `(-pi, pi]`.
#[inline]
pub fn wrap_angle(angle: f64) -> f64 {
    let a = angle.rem_euclid(TAU);
    if a > PI { a - TAU } else { a }
}
