use glam::{DAffine3, DVec3};

use crate::{DhParams, Joints, Twist};

/// A UR arm's kinematic model: its DH parameters and a tool centre point (TCP).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Kinematics {
    /// DH parameters of the arm.
    pub dh: DhParams,
    /// The TCP in the flange frame (DH frame 6). Identity puts the TCP on the flange,
    /// like a UR controller with a zero TCP offset.
    pub tool: DAffine3,
}

impl Kinematics {
    /// An arm with its TCP on the flange.
    pub const fn new(dh: DhParams) -> Self {
        Self { dh, tool: DAffine3::IDENTITY }
    }

    /// The same arm with a different TCP, given in the flange frame.
    pub const fn with_tool(self, tool: DAffine3) -> Self {
        Self { tool, ..self }
    }

    /// Pose of the flange (DH frame 6) in the base frame.
    #[inline]
    pub fn fk_flange(&self, q: &Joints) -> DAffine3 {
        let dh = &self.dh;
        let mut t = dh.link(0, q[0]);
        for (i, &qi) in q.iter().enumerate().skip(1) {
            t *= dh.link(i, qi);
        }
        t
    }

    /// Pose of the TCP in the base frame.
    #[inline]
    pub fn fk(&self, q: &Joints) -> DAffine3 {
        self.fk_flange(q) * self.tool
    }

    /// Poses of DH frames 0 (the base, identity) to 6 (the flange) in the base frame.
    /// Joint `i + 1` rotates about the z axis of frame `i`.
    pub fn frames(&self, q: &Joints) -> [DAffine3; 7] {
        let mut frames = [DAffine3::IDENTITY; 7];
        for i in 0..6 {
            frames[i + 1] = frames[i] * self.dh.link(i, q[i]);
        }
        frames
    }

    /// The geometric Jacobian of the TCP: column `j` is the TCP twist, in the base frame,
    /// per unit velocity of joint `j`.
    pub fn jacobian(&self, q: &Joints) -> Jacobian {
        let frames = self.frames(q);
        let tcp = self.tool.transform_point3(DVec3::ZERO);
        let p = frames[6].transform_point3(tcp);
        let mut jac = Jacobian { linear: [DVec3::ZERO; 6], angular: [DVec3::ZERO; 6] };
        for (j, frame) in frames.iter().take(6).enumerate() {
            let z = frame.matrix3.z_axis;
            jac.linear[j] = z.cross(p - frame.translation);
            jac.angular[j] = z;
        }
        jac
    }

    /// How far `q` is from each of the arm's three singularities. The Jacobian's determinant is
    /// `a2 * a3 * shoulder * elbow * wrist` (independent of the tool), so it loses rank when any of them is 0.
    pub fn singularities(&self, q: &Joints) -> Singularities {
        let dh = &self.dh;
        Singularities {
            shoulder: dh.a2 * q[1].cos() + dh.a3 * (q[1] + q[2]).cos() + dh.d5 * (q[1] + q[2] + q[3]).sin(),
            elbow: q[2].sin(),
            wrist: q[4].sin(),
        }
    }
}

/// Distances from the three UR singularities; see [`Kinematics::singularities`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Singularities {
    /// The wrist centre's horizontal distance from joint 1's axis, in the arm's plane (m). At 0 the wrist is
    /// over the base, and joint 1 can no longer move it sideways.
    pub shoulder: f64,
    /// `sin q3`. At 0 the arm is fully stretched or folded.
    pub elbow: f64,
    /// `sin q5`. At 0 joints 4 and 6 are aligned, so only `q4 + q6` matters.
    pub wrist: f64,
}

impl Singularities {
    /// The smallest of the three, with the shoulder term divided by `scale` (m) to make it comparable.
    pub fn min(&self, scale: f64) -> f64 {
        (self.shoulder / scale).abs().min(self.elbow.abs()).min(self.wrist.abs())
    }
}

/// A 6x6 geometric Jacobian, stored by column: `linear[j]` and `angular[j]` are the TCP's linear and
/// angular velocity, in the base frame, per unit velocity of joint `j`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Jacobian {
    /// Linear-velocity rows, one column per joint.
    pub linear: [DVec3; 6],
    /// Angular-velocity rows, one column per joint.
    pub angular: [DVec3; 6],
}

impl Jacobian {
    /// Column `j` as a twist.
    pub fn column(&self, j: usize) -> Twist {
        Twist::new(self.linear[j], self.angular[j])
    }

    /// `J * qdot`: the TCP twist for joint velocities `qdot`.
    pub fn mul(&self, qdot: &Joints) -> Twist {
        let mut t = Twist::ZERO;
        for (j, &qd) in qdot.iter().enumerate() {
            t.linear += self.linear[j] * qd;
            t.angular += self.angular[j] * qd;
        }
        t
    }

    /// `J^T * t`.
    pub fn transpose_mul(&self, t: &Twist) -> Joints {
        std::array::from_fn(|j| self.linear[j].dot(t.linear) + self.angular[j].dot(t.angular))
    }

    /// Row-major copy: `rows()[r][j]` is component `r` of `[vx, vy, vz, wx, wy, wz]` for joint `j`.
    pub fn rows(&self) -> [[f64; 6]; 6] {
        std::array::from_fn(|r| std::array::from_fn(|j| self.column(j).to_array()[r]))
    }

    /// `J * J^T` (6x6, symmetric).
    pub(crate) fn jjt(&self) -> [[f64; 6]; 6] {
        let rows = self.rows();
        let mut m = [[0.0; 6]; 6];
        for r in 0..6 {
            for c in 0..=r {
                let v: f64 = (0..6).map(|j| rows[r][j] * rows[c][j]).sum();
                m[r][c] = v;
                m[c][r] = v;
            }
        }
        m
    }
}
