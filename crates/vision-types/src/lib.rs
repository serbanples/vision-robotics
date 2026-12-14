//! Vision's shared vocabulary: ids, arm models, poses and frames, data provenance, and the station definition with its
//! validation. Plain data with `serde` and `schemars::JsonSchema`; no I/O.
//!
//! Conventions (`docs/milestones/README.md`): SI units inside (m, rad, s, kg), joints in RTDE `actual_q` order, and
//! transforms named parent then child (`t_world_base` maps base coordinates to world coordinates).
//!
//! ```
//! use vision_types::{Frame, Pose};
//!
//! let frame: Frame = "tcp/ur10e-1".parse().unwrap();
//! assert_eq!(frame.to_string(), "tcp/ur10e-1");
//! assert!("tcp/UR10e".parse::<Frame>().is_err());
//!
//! let pose = Pose { translation: [0.5, 0.0, 0.8], rotation: [0.0, 0.0, 0.0, 1.0] };
//! assert_eq!(pose.to_affine().translation.z, 0.8);
//! ```

mod ids;
mod model;
mod pose;
mod provenance;
mod station;
mod validate;

pub use ids::{ArmId, EquipmentId, MAX_ID_LEN, ObjectId, SessionId, ShapeId, StationId, is_valid_id};
pub use model::{ArmModel, JointLimitsDef};
pub use pose::{Frame, FrameError, Pose};
pub use provenance::{
    Commanded, Estimated, Freshness, Measured, Planned, SessionTime, Simulated, Source, SourceKind, Stamped, UnixTime,
};
pub use station::{ArmDef, BoxProxy, CapsuleDef, EquipmentDef, ObjectDef, StationDef, ToolDef};
pub use ur_kinematics::Joints;
pub use validate::{Problem, ROTATION_NORM_TOLERANCE};
