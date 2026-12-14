//! Reads a Visual Components station archive (`.vcmx`): the zip [`Archive`], VC's `.rsc` record tree ([`rsc`]), and
//! the [`Layout`] model, in the shape of megatron's `layout-manifest.json`.
//!
//! Data only. Nothing in an archive is executed, expressions are kept as text, and behaviours are kept by type and name
//! alone, so the network settings an archive holds never reach the layout. Every input is untrusted: sizes, names and
//! nesting are limited, and malformed input is an error, never a panic.
//!
//! ```no_run
//! use vision_vcmx::{Archive, Layout};
//!
//! let archive = Archive::read(std::path::Path::new(".local/vcmx/DIGITAL_TWIN.vcmx"))?;
//! let layout = Layout::read(&archive)?;
//! println!("{} robots, {} scene nodes", layout.robots.len(), layout.nodes.len());
//! # Ok::<(), vision_vcmx::VcmxError>(())
//! ```

#![deny(clippy::unwrap_used, clippy::expect_used, clippy::indexing_slicing, clippy::panic)]

mod archive;
pub mod convert;
mod error;
pub mod expr;
pub mod geometry;
mod glb;
mod js;
pub mod kinematics;
mod layout;
pub mod report;
pub mod rsc;
mod scene;
mod station;
pub mod three;
mod value;
mod zip;

pub use archive::{Archive, Entry, Limits};
pub use error::VcmxError;
pub use js::{decode_uri_component, js_number};
pub use layout::{Behaviour, InventoryEntry, Joint, Layout, MissingComponent, MissingMesh, Node, Robot, Stats};
pub use scene::{Diagnostics, Skipped};
pub use station::{BoxKind, Import, Station, StationBox, StationComponent, StationJoint, StationOptions, StationRobot};
pub use value::{Object, Value};
