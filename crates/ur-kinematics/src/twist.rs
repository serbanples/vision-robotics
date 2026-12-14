use glam::{DAffine3, DMat3, DQuat, DVec3};

/// A spatial velocity or small pose difference, both parts in the base frame.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Twist {
    /// Linear part (m or m/s).
    pub linear: DVec3,
    /// Angular part as a rotation vector, axis times angle (rad or rad/s).
    pub angular: DVec3,
}

impl Twist {
    /// The zero twist.
    pub const ZERO: Self = Self { linear: DVec3::ZERO, angular: DVec3::ZERO };

    /// A twist from its linear and angular parts.
    pub const fn new(linear: DVec3, angular: DVec3) -> Self {
        Self { linear, angular }
    }

    /// `[vx, vy, vz, wx, wy, wz]`.
    pub fn to_array(&self) -> [f64; 6] {
        let (l, a) = (self.linear, self.angular);
        [l.x, l.y, l.z, a.x, a.y, a.z]
    }

    /// From `[vx, vy, vz, wx, wy, wz]`.
    pub fn from_array(v: [f64; 6]) -> Self {
        Self { linear: DVec3::new(v[0], v[1], v[2]), angular: DVec3::new(v[3], v[4], v[5]) }
    }
}

/// The rotation vector (axis times angle, angle in `[0, pi]`) of a rotation matrix: the matrix log.
///
/// Goes through a quaternion so it stays accurate near 0 and near pi, where `acos((tr - 1) / 2)` does not.
/// A matrix with a non-finite element gives a NaN vector (glam's `debug-glam-assert`, which Rerun's SDK types switch on
/// across the workspace, would otherwise panic in debug builds).
pub fn rotation_log(r: &DMat3) -> DVec3 {
    if !r.is_finite() {
        return DVec3::NAN;
    }
    let mut q = DQuat::from_mat3(r).normalize();
    if q.w < 0.0 {
        q = -q;
    }
    let v = DVec3::new(q.x, q.y, q.z);
    let s = v.length();
    if s < 1e-12 {
        // angle = 2 asin(s) ~ 2 s: first order is exact to double precision here.
        return 2.0 * v;
    }
    v * (2.0 * s.atan2(q.w) / s)
}

/// The twist that moves `current` onto `target`: the position difference, and the rotation vector of
/// `target.R * current.R^T`, both in the base frame. This is the error that DLS IK drives to zero.
pub fn pose_error(current: &DAffine3, target: &DAffine3) -> Twist {
    Twist {
        linear: target.translation - current.translation,
        angular: rotation_log(&(target.matrix3 * current.matrix3.transpose())),
    }
}
