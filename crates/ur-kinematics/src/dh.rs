use glam::{DAffine3, DMat3, DVec3};

/// The six non-zero standard (distal) DH parameters of a UR arm, in metres.
///
/// The full table, as Universal Robots publishes it. It has this form for every model; only the six values differ:
///
/// | joint | a    | d    | alpha  |
/// |-------|------|------|--------|
/// | 1     | 0    | `d1` | pi/2   |
/// | 2     | `a2` | 0    | 0      |
/// | 3     | `a3` | 0    | 0      |
/// | 4     | 0    | `d4` | pi/2   |
/// | 5     | 0    | `d5` | -pi/2  |
/// | 6     | 0    | `d6` | 0      |
///
/// Link `i` maps frame `i` to frame `i - 1` as `Rz(theta_i) Tz(d_i) Tx(a_i) Rx(alpha_i)`.
/// Frame 6 is the tool flange (ROS `tool0`): z points out of the flange.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DhParams {
    /// Base to shoulder height.
    pub d1: f64,
    /// Upper arm length (negative in UR's convention).
    pub a2: f64,
    /// Forearm length (negative in UR's convention).
    pub a3: f64,
    /// Sum of the shoulder, elbow and wrist 1 lateral offsets.
    pub d4: f64,
    /// Wrist 1 to wrist 2.
    pub d5: f64,
    /// Wrist 2 to wrist 3 / tool flange.
    pub d6: f64,
}

// cos/sin of alpha, exact, so link transforms carry no 6e-17 noise from cos(pi/2).
const COS_ALPHA: [f64; 6] = [0.0, 1.0, 1.0, 0.0, 0.0, 1.0];
const SIN_ALPHA: [f64; 6] = [1.0, 0.0, 0.0, 1.0, -1.0, 0.0];

impl DhParams {
    /// Universal Robots' published nominal parameters for the UR5e. Real arms ship with a per-robot
    /// calibration on top of these.
    pub const UR5E: Self = Self { d1: 0.1625, a2: -0.425, a3: -0.3922, d4: 0.1333, d5: 0.0997, d6: 0.0996 };

    /// The geometry of MuJoCo Menagerie's `universal_robots_ur5e` model, which rounds the
    /// nominal values to whole millimetres (`d4 = 0.138 - 0.131 + 0.127`). FK with these matches
    /// the Menagerie model to 1e-12 m; [`Self::UR5E`] is up to 1.5 mm away at the flange.
    pub const UR5E_MENAGERIE: Self = Self { d1: 0.163, a2: -0.425, a3: -0.392, d4: 0.134, d5: 0.1, d6: 0.1 };

    /// Universal Robots' published nominal parameters for the UR10e (the "UR10e/UR12e" table of "DH Parameters for
    /// calculations of kinematics and dynamics", universal-robots.com, last modified 2018-10-04; checked 2026-12-03).
    pub const UR10E: Self = Self { d1: 0.1807, a2: -0.6127, a3: -0.57155, d4: 0.17415, d5: 0.11985, d6: 0.11655 };

    /// The geometry of MuJoCo Menagerie's `universal_robots_ur10e` model: the values of the URDF it was converted from
    /// (ros-industrial `ur_e_description`, kinetic-devel), rounded to whole millimetres
    /// (`d4 = 0.176 - 0.137 + 0.135`). FK with these matches the Menagerie model's flange to 1e-9 m
    /// (`tests/mujoco_ur10e.rs`).
    ///
    /// `d6` is the URDF's 0.117, where the model's wrist-3 mesh also ends. Menagerie's own `attachment_site` is at
    /// 0.100 (the UR5e's value), 17 mm inside the wrist, so Vision's fixture and twin use a flange site at 0.117.
    pub const UR10E_MENAGERIE: Self = Self { d1: 0.181, a2: -0.613, a3: -0.571, d4: 0.174, d5: 0.12, d6: 0.117 };

    /// Universal Robots' published nominal parameters for the CB3-series UR5, the generation before the e-Series (the
    /// "UR5" table of the same page as [`Self::UR10E`]). In case the real arm turns out to be a CB3.
    pub const UR5_CB3: Self = Self { d1: 0.089159, a2: -0.425, a3: -0.39225, d4: 0.10915, d5: 0.09465, d6: 0.0823 };

    /// The DH `a` column.
    #[inline]
    pub const fn a(&self) -> [f64; 6] {
        [0.0, self.a2, self.a3, 0.0, 0.0, 0.0]
    }

    /// The DH `d` column.
    #[inline]
    pub const fn d(&self) -> [f64; 6] {
        [self.d1, 0.0, 0.0, self.d4, self.d5, self.d6]
    }

    /// The transform of frame `i + 1` in frame `i` (0-based joint index `i`) at joint angle `theta`.
    ///
    /// # Panics
    /// If `i >= 6`.
    #[inline]
    pub fn link(&self, i: usize, theta: f64) -> DAffine3 {
        let (st, ct) = theta.sin_cos();
        let (ca, sa) = (COS_ALPHA[i], SIN_ALPHA[i]);
        let (a, d) = (self.a()[i], self.d()[i]);
        DAffine3 {
            matrix3: DMat3::from_cols(
                DVec3::new(ct, st, 0.0),
                DVec3::new(-st * ca, ct * ca, sa),
                DVec3::new(st * sa, -ct * sa, ca),
            ),
            translation: DVec3::new(a * ct, a * st, d),
        }
    }
}

/// Inverse of a rigid transform (rotation + translation): cheaper and exact compared with a general inverse.
#[inline]
pub(crate) fn rigid_inverse(t: &DAffine3) -> DAffine3 {
    let rt = t.matrix3.transpose();
    DAffine3 { matrix3: rt, translation: -(rt * t.translation) }
}
