//! Every entity path telemetry logs to. Paths are spelled here and nowhere else.
//!
//! Each source has its own paths under an arm (`world/arms/{arm}/{source}/…`, `plots/{arm}/q/{j}/{source}`), so data
//! from different sources never share one (invariant 3). Ids are path-safe by construction (`vision-types`).

use vision_types::Source;

/// The bodies of a Menagerie UR arm, in DH frame order 0 (`base`) to 6 (`wrist-3`).
pub const BODIES: [&str; 7] = ["base", "shoulder", "upper-arm", "forearm", "wrist-1", "wrist-2", "wrist-3"];

/// The station's visual model (`station.glb`).
pub const STATION: &str = "world/station";
/// Colliding shapes, redrawn in world coordinates.
pub const COLLISIONS: &str = "world/collisions";
/// Session events.
pub const SESSION_EVENTS: &str = "events/session";

fn body_name(k: usize) -> String {
    BODIES.get(k).map_or_else(|| format!("link_{k}"), |b| (*b).to_owned())
}

/// An equipment box.
pub fn station_proxy(shape: &str) -> String {
    format!("world/station/proxies/{shape}")
}

/// A movable object's box.
pub fn object(object: &str, shape: &str) -> String {
    format!("world/objects/{object}/{shape}")
}

/// An arm: carries `T_world_base`.
pub fn arm(arm: &str) -> String {
    format!("world/arms/{arm}")
}

/// One source's view of an arm.
pub fn arm_source(arm: &str, source: Source) -> String {
    format!("world/arms/{arm}/{source}")
}

/// Body `k`'s pose in the base frame, from `source`.
pub fn body(arm: &str, source: Source, k: usize) -> String {
    format!("world/arms/{arm}/{source}/{}", body_name(k))
}

/// A visual geom of body `k`: its mesh and its pose in the body.
pub fn geom(arm: &str, source: Source, k: usize, geom: &str) -> String {
    format!("world/arms/{arm}/{source}/{}/{geom}", body_name(k))
}

/// The TCP, from `source`.
pub fn tcp(arm: &str, source: Source) -> String {
    format!("world/arms/{arm}/{source}/tcp")
}

/// The TCP's recent positions, from `source`.
pub fn tcp_trail(arm: &str, source: Source) -> String {
    format!("world/arms/{arm}/{source}/tcp_trail")
}

/// DH frame `k` at the pose the collision check used.
pub fn proxy_frame(arm: &str, k: usize) -> String {
    format!("world/arms/{arm}/proxies/link_{k}")
}

/// A link capsule or attachment box, in DH frame `k`.
pub fn proxy(arm: &str, k: usize, shape: &str) -> String {
    format!("world/arms/{arm}/proxies/link_{k}/{shape}")
}

/// The shield's workspace box, in the base frame.
pub fn workspace(arm: &str) -> String {
    format!("world/arms/{arm}/shield/workspace")
}

/// Joint `j`'s angle (0 = base … 5 = wrist 3, RTDE order), in degrees, from `source`.
pub fn joint(arm: &str, j: usize, source: Source) -> String {
    format!("plots/{arm}/q/{j}/{source}")
}

/// The TCP's speed, from `source`.
pub fn tcp_speed(arm: &str, source: Source) -> String {
    format!("plots/{arm}/tcp_speed/{source}")
}

/// The control loop's period, in microseconds.
pub fn loop_period(arm: &str) -> String {
    format!("plots/{arm}/loop_period_us")
}

/// An arm's events.
pub fn arm_events(arm: &str) -> String {
    format!("events/{arm}")
}

/// The shield's events for an arm.
pub fn shield_events(arm: &str) -> String {
    format!("events/shield/{arm}")
}
