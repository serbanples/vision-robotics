//! The arm models Vision knows, and their joint limits on the wire.

use std::fmt;

use schemars::JsonSchema;
use serde::{Deserialize, Serialize};
use ur_kinematics::{DhParams, JointLimits, Joints};

/// A Universal Robots arm model.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize, JsonSchema)]
pub enum ArmModel {
    /// The e-Series UR5e.
    #[serde(rename = "ur5e")]
    Ur5e,
    /// The e-Series UR10e.
    #[serde(rename = "ur10e")]
    Ur10e,
    /// The CB3-series UR5, in case the real arm turns out to be one.
    #[serde(rename = "ur5_cb3")]
    Ur5Cb3,
}

impl ArmModel {
    /// Every model.
    pub const ALL: [Self; 3] = [Self::Ur5e, Self::Ur10e, Self::Ur5Cb3];

    /// The model's name on the wire: `ur5e`, `ur10e` or `ur5_cb3`.
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Ur5e => "ur5e",
            Self::Ur10e => "ur10e",
            Self::Ur5Cb3 => "ur5_cb3",
        }
    }

    /// Universal Robots' published nominal DH parameters for the model. A real arm's calibration differs slightly.
    pub const fn dh(self) -> DhParams {
        match self {
            Self::Ur5e => DhParams::UR5E,
            Self::Ur10e => DhParams::UR10E,
            Self::Ur5Cb3 => DhParams::UR5_CB3,
        }
    }

    /// The model's joint limits. A station's limits for an arm may narrow these, never widen them.
    pub const fn hardware_limits(self) -> JointLimits {
        match self {
            Self::Ur5e => JointLimits::UR5E,
            Self::Ur10e => JointLimits::UR10E,
            Self::Ur5Cb3 => JointLimits::UR5_CB3,
        }
    }
}

impl fmt::Display for ArmModel {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.as_str())
    }
}

/// Joint position limits on the wire: the serde form of [`JointLimits`], in radians, in RTDE joint order.
/// (`ur-kinematics` stays free of serde.)
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct JointLimitsDef {
    /// Lower limit per joint, in radians.
    pub min: Joints,
    /// Upper limit per joint, in radians.
    pub max: Joints,
}

impl From<JointLimits> for JointLimitsDef {
    fn from(l: JointLimits) -> Self {
        Self { min: l.min, max: l.max }
    }
}

impl From<JointLimitsDef> for JointLimits {
    fn from(l: JointLimitsDef) -> Self {
        Self { min: l.min, max: l.max }
    }
}
