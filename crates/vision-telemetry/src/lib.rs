//! Robot data to Rerun (M0 §5.7): the sinks, the entity paths, the robot visual model and the blueprint.
//!
//! [`Telemetry`] owns one Rerun recording that writes an `.rrd`, serves gRPC, or both. Every sample carries its source
//! as a type, and each source has its own entity paths ([`paths`]), so measured, simulated, commanded and planned data
//! never share a path (invariant 3). Telemetry only receives data: it never opens a robot connection (invariant 1).

#![deny(clippy::unwrap_used, clippy::expect_used, clippy::indexing_slicing, clippy::panic)]

pub mod blueprint;
mod error;
pub mod paths;
mod telemetry;
pub mod visual;

pub use error::TelemetryError;
pub use telemetry::{
    COLLISION_RED, DECIMATION, EventLevel, EventScope, GHOST_ALPHA, GrpcConfig, MEMORY_FRACTION, StationAssets, TRAIL,
    Telemetry, TelemetryConfig,
};
