//! The station definition: arms, fixed equipment and movable objects, as `config/station.toml` holds it. SI throughout.
//!
//! Deserializing checks only the shape of the data. [`StationDef::validate`] checks the rest and lists every problem.

use schemars::JsonSchema;
use serde::{Deserialize, Serialize};
use ur_kinematics::Joints;

use crate::ids::{ArmId, EquipmentId, ObjectId, ShapeId, StationId};
use crate::model::{ArmModel, JointLimitsDef};
use crate::pose::Pose;

/// A station: its arms, its fixed equipment, its movable objects and the collision pairs to ignore.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct StationDef {
    /// The station's id.
    pub id: StationId,
    /// A name for people.
    pub name: String,
    /// The arms. A station has at least one.
    pub arms: Vec<ArmDef>,
    /// Fixed equipment (tables, conveyors, panels), each a component made of boxes.
    pub equipment: Vec<EquipmentDef>,
    /// Movable items (cubes, stackable boxes). M0 treats them as fixed obstacles; from M5 on, skills move them.
    pub objects: Vec<ObjectDef>,
    /// Pairs of shapes never checked against each other, such as an arm's base link and the table it stands on.
    pub excluded_pairs: Vec<(ShapeId, ShapeId)>,
    /// What the definition leaves out or approximates, in sentences.
    pub omissions: Vec<String>,
}

/// An arm in the station.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ArmDef {
    /// The arm's id.
    pub id: ArmId,
    /// A name for people.
    pub name: String,
    /// The arm's model, which gives its kinematics and hardware limits.
    pub model: ArmModel,
    /// The arm's base (DH frame 0) in the world frame.
    pub t_world_base: Pose,
    /// The home joint positions, in radians, in RTDE joint order.
    pub home: Joints,
    /// The tool on the flange.
    pub tool: ToolDef,
    /// The links' collision capsules.
    pub link_capsules: Vec<CapsuleDef>,
    /// Boxes fixed to the flange (the tool's collision volume), in the flange frame.
    pub attachments: Vec<BoxProxy>,
    /// The arm's joint limits: the model's hardware limits or narrower.
    pub limits: JointLimitsDef,
}

/// The tool on an arm's flange.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ToolDef {
    /// The tool centre point in the flange frame.
    pub t_flange_tcp: Pose,
    /// The tool's mass, in kilograms.
    pub mass_kg: f64,
    /// The tool's centre of gravity in the flange frame, in metres.
    pub cog_m: [f64; 3],
}

/// A link's collision capsule: the segment from `a` to `b` in DH frame `frame`, with a radius.
///
/// A segment between two consecutive joint origins is fixed in the distal DH frame, so megatron's link capsules have
/// this form; Menagerie's collision geometry gives others (M0 step 14).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct CapsuleDef {
    /// The shape's id.
    pub id: ShapeId,
    /// The DH frame the endpoints are in: 0 is the base, 6 the flange.
    pub frame: u8,
    /// One end of the segment, in metres.
    pub a: [f64; 3],
    /// The other end of the segment, in metres.
    pub b: [f64; 3],
    /// The capsule's radius, in metres.
    pub radius: f64,
}

/// A box: its centre and orientation in its parent frame (the flange for attachments, the component for equipment and
/// object boxes), and its full edge lengths.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct BoxProxy {
    /// The shape's id.
    pub id: ShapeId,
    /// A name for people.
    pub name: String,
    /// The box centre in the parent frame.
    pub pose: Pose,
    /// The full edge lengths along the box's x, y and z axes, in metres.
    pub size: [f64; 3],
}

/// A piece of fixed equipment, made of boxes: one component of the station, such as a table or a conveyor.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct EquipmentDef {
    /// The component's id.
    pub id: EquipmentId,
    /// A name for people.
    pub name: String,
    /// The catalog component it came from, such as `Table A` or `Conveyor`.
    pub kind: String,
    /// The component's frame in the world frame.
    pub pose: Pose,
    /// The component's collision boxes, in the component's frame.
    pub boxes: Vec<BoxProxy>,
}

/// A movable object, made of boxes.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ObjectDef {
    /// The object's id.
    pub id: ObjectId,
    /// A name for people.
    pub name: String,
    /// The component it came from, such as `Cube` or `Stackable Box`.
    pub kind: String,
    /// The object's frame in the world frame.
    pub pose: Pose,
    /// The object's collision boxes, in the object's frame.
    pub boxes: Vec<BoxProxy>,
}
