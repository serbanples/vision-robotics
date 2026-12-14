//! Vision's gRPC API, `vision.v1` (M1 §5.5): the `.proto` files in `proto/vision/v1/` and the tonic/prost code built
//! from them.
//!
//! - [`v1`] holds the messages, and each service's client (`v1::control_client::ControlClient`, …) and server trait
//!   (`v1::control_server::Control`, …). The client is built on a channel the caller brings: this crate doesn't depend
//!   on tonic's transport.
//! - [`convert`] turns the wire forms into `vision-types` values, refusing malformed ones.
//! - Calls carry the session in [`SESSION_HEADER`] and, in LAN mode, the token in [`AUTH_HEADER`].
//!
//! Every value on the wire is SI (m, rad, s). Clients convert for display.

#![deny(clippy::unwrap_used, clippy::expect_used, clippy::indexing_slicing, clippy::panic)]

pub mod convert;

/// The generated messages, clients and servers of package `vision.v1`. Their docs are the `.proto` files' comments.
#[allow(missing_docs, clippy::all, clippy::unwrap_used, clippy::expect_used, clippy::indexing_slicing, clippy::panic)]
pub mod v1 {
    tonic::include_proto!("vision.v1");
}

/// The encoded `FileDescriptorSet` of every `.proto` file, with their comments: for checking the contract, and for
/// gRPC reflection.
pub const FILE_DESCRIPTOR_SET: &[u8] = include_bytes!(concat!(env!("OUT_DIR"), "/vision_v1.bin"));

/// The metadata key carrying the session id from `Session.Open` on every later call.
pub const SESSION_HEADER: &str = "vision-session-id";

/// The metadata key carrying the bearer token in LAN mode (`Bearer <token>`).
pub const AUTH_HEADER: &str = "authorization";
