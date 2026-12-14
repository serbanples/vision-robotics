//! Poses on the wire, and the named frames they are expressed in.

use std::borrow::Cow;
use std::fmt;
use std::str::FromStr;

use schemars::{JsonSchema, Schema, SchemaGenerator, json_schema};
use serde::{Deserialize, Deserializer, Serialize, Serializer};
use ur_kinematics::{DAffine3, DQuat, DVec3};

use crate::ids::{ArmId, is_valid_id};

/// A rigid transform as it goes on the wire: `{ "translation": [x, y, z], "rotation": [qx, qy, qz, qw] }`, metres and a
/// unit quaternion.
///
/// Code computes with [`DAffine3`] ([`Pose::to_affine`]). `Pose` holds exactly the wire form, so serializing and
/// deserializing gives back the same bits, which a `DAffine3` inside could not (matrix to quaternion and back changes the
/// last bits). Its name says where it is used: `t_world_base` maps base coordinates to world coordinates.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Pose {
    /// The child frame's origin in the parent frame, in metres.
    pub translation: [f64; 3],
    /// The child frame's orientation in the parent frame, a unit quaternion `[qx, qy, qz, qw]`.
    pub rotation: [f64; 4],
}

impl Pose {
    /// No translation, no rotation.
    pub const IDENTITY: Self = Self { translation: [0.0; 3], rotation: [0.0, 0.0, 0.0, 1.0] };

    /// The transform, with the quaternion normalized first, so the result is rigid for any non-zero finite quaternion.
    /// (A zero or non-finite one gives NaNs; [`StationDef::validate`](crate::StationDef::validate) refuses those.)
    pub fn to_affine(&self) -> DAffine3 {
        let [x, y, z, w] = self.rotation;
        DAffine3::from_rotation_translation(
            DQuat::from_xyzw(x, y, z, w).normalize(),
            DVec3::from_array(self.translation),
        )
    }

    /// The wire form of a rigid transform. `t`'s rotation part must be a rotation (orthonormal, determinant 1).
    pub fn from_affine(t: &DAffine3) -> Self {
        let q = DQuat::from_mat3(&t.matrix3);
        Self { translation: t.translation.to_array(), rotation: [q.x, q.y, q.z, q.w] }
    }

    /// The quaternion's Euclidean norm: 1 for a valid pose.
    pub fn rotation_norm(&self) -> f64 {
        self.rotation.iter().map(|c| c * c).sum::<f64>().sqrt()
    }
}

impl Default for Pose {
    fn default() -> Self {
        Self::IDENTITY
    }
}

/// A named frame. On the wire it is a string: `world`, `base/<arm>`, `flange/<arm>`, `tcp/<arm>` or `cam/<id>`.
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
pub enum Frame {
    /// The station frame, z up.
    World,
    /// An arm's base: UR DH frame 0, the same as RTDE's base frame and the Menagerie world frame.
    Base(ArmId),
    /// An arm's tool flange: DH frame 6 (ROS `tool0`).
    Flange(ArmId),
    /// An arm's tool centre point: the flange frame times the tool transform.
    Tcp(ArmId),
    /// A camera's optical frame.
    Camera(String),
}

/// Why a string is not a [`Frame`]: a sentence that says what to write instead.
#[derive(Clone, Debug, PartialEq, Eq, thiserror::Error)]
#[error("`{frame}` is not a frame. {fix}")]
pub struct FrameError {
    frame: String,
    fix: String,
}

const FRAME_FORMS: &str = "Use `world`, `base/<arm>`, `flange/<arm>`, `tcp/<arm>` or `cam/<id>`.";

impl FromStr for Frame {
    type Err = FrameError;

    /// Parses the wire form. The part after the `/` must be a well-formed id ([`is_valid_id`]).
    fn from_str(s: &str) -> Result<Self, Self::Err> {
        let err = |fix: String| FrameError { frame: s.to_owned(), fix };
        if s == "world" {
            return Ok(Self::World);
        }
        let Some((kind, id)) = s.split_once('/') else { return Err(err(FRAME_FORMS.to_owned())) };
        let make: fn(&str) -> Self = match kind {
            "base" => |id| Self::Base(ArmId::from(id)),
            "flange" => |id| Self::Flange(ArmId::from(id)),
            "tcp" => |id| Self::Tcp(ArmId::from(id)),
            "cam" => |id| Self::Camera(id.to_owned()),
            _ => return Err(err(FRAME_FORMS.to_owned())),
        };
        if !is_valid_id(id) {
            return Err(err(format!(
                "The part after `{kind}/` must be an id: 1 to 64 lowercase letters, digits, `-` and `_`, starting \
                 with a letter or a digit."
            )));
        }
        Ok(make(id))
    }
}

impl fmt::Display for Frame {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::World => f.write_str("world"),
            Self::Base(arm) => write!(f, "base/{arm}"),
            Self::Flange(arm) => write!(f, "flange/{arm}"),
            Self::Tcp(arm) => write!(f, "tcp/{arm}"),
            Self::Camera(id) => write!(f, "cam/{id}"),
        }
    }
}

impl Serialize for Frame {
    fn serialize<S: Serializer>(&self, s: S) -> Result<S::Ok, S::Error> {
        s.collect_str(self)
    }
}

impl<'de> Deserialize<'de> for Frame {
    fn deserialize<D: Deserializer<'de>>(d: D) -> Result<Self, D::Error> {
        let s = Cow::<str>::deserialize(d)?;
        s.parse().map_err(serde::de::Error::custom)
    }
}

impl JsonSchema for Frame {
    fn schema_name() -> Cow<'static, str> {
        "Frame".into()
    }

    fn json_schema(_: &mut SchemaGenerator) -> Schema {
        json_schema!({
            "description": "A named frame: `world`, `base/<arm>`, `flange/<arm>`, `tcp/<arm>` or `cam/<id>`.",
            "type": "string",
            "pattern": "^(world|(base|flange|tcp|cam)/[a-z0-9][a-z0-9_-]{0,63})$"
        })
    }
}
