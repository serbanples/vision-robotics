//! Vision's shield, the safety logic every backend goes through: limits with sourced defaults, the per-tick
//! [`Shield::check`], [`Shield::preflight`] for a whole trajectory, the [`Watchdog`], the [`StopProfile`], and the
//! [`Arm`] type-state that makes motion on an unarmed arm a compile error.
//!
//! Pure logic: no threads, no clocks, no I/O. Time is passed in. Units are SI (rad, rad/s, rad/s², m, m/s, s), joints
//! in RTDE order, and the workspace is the TCP's, in the arm's base frame.
//!
//! ```
//! use ur_kinematics::Kinematics;
//! use vision_safety::{Limits, Shield, Verdict};
//! use vision_types::ArmModel;
//!
//! let model = ArmModel::Ur5e;
//! let limits = Limits::defaults(model, model.hardware_limits())?;
//! let start = [0.0, -1.2, 1.5, -1.9, -1.57, 0.0];
//! let mut shield = Shield::new(limits, model, Kinematics::new(model.dh()), start)?;
//!
//! // From rest, a small step passes unchanged; a jump is cut down to what the caps allow.
//! let mut near = start;
//! near[0] += 2e-6; // 0.001 rad/s, under the 0.004 rad/s that 2 ms at 2.0 rad/s² allows
//! assert_eq!(shield.check(&near, 0.002), Verdict::Pass(near));
//! let mut far = near;
//! far[0] += 0.3;
//! assert!(matches!(shield.check(&far, 0.002), Verdict::Limited { .. }));
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```

#![deny(clippy::unwrap_used, clippy::expect_used)]

mod arm;
mod limits;
mod shield;
mod stop;
mod watchdog;

pub use arm::{Arm, ArmRefused, ArmToken, Armed, Disconnected, Monitoring};
pub use limits::{
    DEFAULT_JOINT_ACC, DEFAULT_JOINT_MARGIN, DEFAULT_JOINT_VEL, DEFAULT_TCP_SPEED, Limits, LimitsError, ModelCeilings,
    Workspace, WorkspaceViolation,
};
pub use shield::{Constraint, Intervention, PreflightKind, PreflightProblem, Refusal, Shield, ShieldError, Verdict};
pub use stop::{StopProfile, StopRamp};
pub use watchdog::{JOG_HEARTBEAT, TARGET_TIMEOUT, Watchdog};
