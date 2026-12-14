//! Identifiers: newtypes over `String`, so an arm's id can't be passed where a shape's is expected.

use std::fmt;

use schemars::JsonSchema;
use serde::{Deserialize, Serialize};

/// The longest id [`is_valid_id`] accepts, in bytes (all of which are ASCII).
pub const MAX_ID_LEN: usize = 64;

/// Whether `id` is a well-formed id: 1 to [`MAX_ID_LEN`] characters from `a-z`, `0-9`, `-` and `_`, starting with a
/// letter or a digit.
///
/// Ids become Rerun entity path parts (`world/arms/{arm}`), TOML values and file names, so they have no `/`, `:`,
/// spaces or capitals. Deserializing accepts any string; [`StationDef::validate`](crate::StationDef::validate)
/// reports a malformed id along with every other problem.
pub fn is_valid_id(id: &str) -> bool {
    let b = id.as_bytes();
    let allowed = |c: &u8| c.is_ascii_lowercase() || c.is_ascii_digit() || *c == b'-' || *c == b'_';
    !b.is_empty()
        && b.len() <= MAX_ID_LEN
        && (b[0].is_ascii_lowercase() || b[0].is_ascii_digit())
        && b.iter().all(allowed)
}

macro_rules! id {
    ($(#[$doc:meta])* $name:ident) => {
        $(#[$doc])*
        #[derive(Clone, Debug, Default, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize, JsonSchema)]
        #[serde(transparent)]
        pub struct $name(pub String);

        impl $name {
            /// The id `id`, unchecked.
            pub fn new(id: impl Into<String>) -> Self {
                Self(id.into())
            }

            /// The id as a string.
            pub fn as_str(&self) -> &str {
                &self.0
            }

            /// Whether the id is well formed ([`is_valid_id`]).
            pub fn is_valid(&self) -> bool {
                is_valid_id(&self.0)
            }
        }

        impl fmt::Display for $name {
            fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
                f.write_str(&self.0)
            }
        }

        impl From<&str> for $name {
            fn from(id: &str) -> Self {
                Self(id.to_owned())
            }
        }
    };
}

id!(
    /// An arm, such as `ur10e-1`.
    ArmId
);
id!(
    /// A movable object in the station, such as a cube.
    ObjectId
);
id!(
    /// A piece of fixed equipment in the station, such as a table.
    EquipmentId
);
id!(
    /// A collision shape: a link capsule, a tool attachment, or one of an equipment component's or an object's boxes.
    ShapeId
);
id!(
    /// A run of `vision-core`: samples from different sessions have unrelated monotonic times.
    SessionId
);
id!(
    /// A station definition.
    StationId
);
