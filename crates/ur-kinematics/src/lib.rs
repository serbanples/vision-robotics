//! Kinematics for Universal Robots arms: the UR5e, the UR10e and the CB3 UR5 (see [`DhParams`]).
//!
//! - [`Kinematics::fk`]: forward kinematics from the standard DH table, to the flange or a tool centre point.
//! - [`Kinematics::jacobian`]: the geometric Jacobian of the TCP in the base frame, and
//!   [`Kinematics::singularities`]: its determinant's closed-form factors.
//! - [`Kinematics::ik`]: analytic inverse kinematics, all (up to 8) solutions, after Hawkins (2013).
//! - [`Kinematics::ik_nearest`]: the analytic solution closest to a seed, within joint limits.
//! - [`Kinematics::ik_dls`] / [`Kinematics::dls_step`]: damped-least-squares IK, for local moves and EE-delta control.
//!
//! The crate runs inside Vision's 500 Hz control loop, so it stays small: no I/O, no threads, no heap allocation
//! (`tests/allocation.rs` checks each public function), and `glam` as its only dependency.
//!
//! Conventions:
//! - Units are metres and radians.
//! - Joint order is RTDE `actual_q`: base, shoulder, elbow, wrist 1, wrist 2, wrist 3.
//! - Poses are [`DAffine3`] transforms in the robot base frame (the frame RTDE reports `actual_TCP_pose` in).
//!   The MuJoCo Menagerie UR5e's world frame is this same frame.
//! - A [`Twist`] is `(linear, angular)` in the base frame.
//!
//! ```
//! use ur_kinematics::{DhParams, Kinematics, JointLimits};
//!
//! let ur5e = Kinematics::new(DhParams::UR5E);
//! let q = [0.3, -1.2, 1.4, -1.8, -1.57, 0.2];
//! let pose = ur5e.fk(&q);
//!
//! // Up to 8 joint configurations reach the same pose.
//! for sol in ur5e.ik(&pose).iter() {
//!     let p = ur5e.fk(sol);
//!     assert!((p.translation - pose.translation).length() < 1e-9);
//! }
//!
//! // The one closest to where the arm already is:
//! let near = ur5e.ik_nearest(&pose, &q, &JointLimits::UR5E).unwrap();
//! assert!(near.iter().zip(&q).all(|(a, b)| (a - b).abs() < 1e-9));
//! ```

mod dh;
mod dls;
mod fk;
mod ik;
mod limits;
mod twist;

pub use dh::DhParams;
pub use dls::{DlsOptions, DlsSolution, IkError};
pub use fk::{Jacobian, Kinematics, Singularities};
pub use glam::{DAffine3, DMat3, DQuat, DVec3};
pub use ik::{Solutions, WRIST_SINGULAR_EPS};
pub use limits::{JointLimits, wrap_angle};
pub use twist::{Twist, pose_error, rotation_log};

/// Joint positions in radians, in RTDE order: base, shoulder, elbow, wrist 1, wrist 2, wrist 3.
pub type Joints = [f64; 6];
