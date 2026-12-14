//! Reads MuJoCo MJCF robot models, such as Menagerie's UR5e and UR10e, into a body tree: bodies with their pose and
//! hinge joint, visual and collision geoms, sites, materials and mesh files.
//!
//! The parser keeps MuJoCo's semantics for what it supports (default classes and `childclass`, quaternions in
//! w-x-y-z order normalized on load, `angle` defaulting to degrees) and refuses, with the line, anything that would
//! change the geometry in a way it doesn't support. It never guesses. Mesh files are named, not read.
//!
//! ```no_run
//! use vision_mjcf::Model;
//!
//! let model = Model::read(std::path::Path::new(".local/menagerie/universal_robots_ur5e/ur5e.xml"))?;
//! let flange = model.site_pose("attachment_site", &[0.0; 6])?;
//! println!("{} bodies; flange at {:?}", model.bodies.len(), flange.translation);
//! # Ok::<(), vision_mjcf::MjcfError>(())
//! ```

#![deny(clippy::unwrap_used, clippy::expect_used, clippy::indexing_slicing, clippy::panic)]

mod error;
mod kinematics;
mod model;
mod parse;

pub use error::MjcfError;
pub use model::{Body, Geom, GeomType, Joint, Material, Mesh, Model, Site};
