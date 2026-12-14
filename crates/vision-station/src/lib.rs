//! The station at run time (M0 §5.5, step 13).
//!
//! - [`Station`] is built from a validated `vision_types::StationDef` (usually `config/station.toml`): each arm's
//!   kinematics, and its collision model.
//! - [`ShapeSet`] holds the world shapes for one set of joint values. [`Station::update`] rewrites the arms' shapes
//!   without allocating.
//! - [`Station::detect`] finds the colliding pairs with megatron's pair rules and kernels, through a sweep-and-prune
//!   broadphase; [`Station::clearance`] measures the distance between two shapes.
//!
//! Everything is in metres and radians, in the world frame.

#![deny(clippy::unwrap_used, clippy::expect_used, clippy::indexing_slicing, clippy::panic)]

mod error;
pub mod kernels;
pub mod proxies;
mod station;

pub use error::StationError;
pub use kernels::{Aabb, Capsule, Obb, Shape};
pub use station::{ArmKinematics, CollisionPair, Owner, ShapeInfo, ShapeSet, Station};
