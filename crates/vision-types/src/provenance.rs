//! Where a value came from, when, and how fresh it is (invariant 3).
//!
//! Measured, simulated, commanded, planned and estimated data are distinct *types*: a sample is a [`Stamped<T, S>`]
//! whose `S` is one of the markers [`Measured`], [`Simulated`], [`Commanded`], [`Planned`] and [`Estimated`]. So a
//! `Stamped<Joints, Simulated>` can't be passed where a `Stamped<Joints, Measured>` is expected, and deserializing a
//! sample whose `"source"` is `"simulated"` as a measured one fails.

use std::borrow::Cow;
use std::fmt;
use std::hash::Hash;
use std::time::Duration;

use schemars::{JsonSchema, Schema, SchemaGenerator, json_schema};
use serde::{Deserialize, Deserializer, Serialize, Serializer};

use crate::ids::{ArmId, SessionId};

/// Where a value came from, at run time. In code the source is a type ([`SourceKind`]); this enum is its value.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "lowercase")]
pub enum Source {
    /// From hardware, and only from hardware.
    Measured,
    /// From the simulator or the twin.
    Simulated,
    /// What was sent to a backend.
    Commanded,
    /// A proposed or approved plan.
    Planned,
    /// Perception or model output.
    Estimated,
}

impl Source {
    /// Every source.
    pub const ALL: [Self; 5] = [Self::Measured, Self::Simulated, Self::Commanded, Self::Planned, Self::Estimated];

    /// The source's name on the wire: `measured`, `simulated`, `commanded`, `planned` or `estimated`.
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Measured => "measured",
            Self::Simulated => "simulated",
            Self::Commanded => "commanded",
            Self::Planned => "planned",
            Self::Estimated => "estimated",
        }
    }
}

impl fmt::Display for Source {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.as_str())
    }
}

mod sealed {
    pub trait Sealed {}
}

/// A source as a type: one of [`Measured`], [`Simulated`], [`Commanded`], [`Planned`] and [`Estimated`], and no others.
///
/// Each serializes as its [`Source`] name and deserializes only from that name.
pub trait SourceKind: sealed::Sealed + Copy + Default + fmt::Debug + Eq + Hash + Send + Sync + Unpin + 'static {
    /// The source this type stands for.
    const SOURCE: Source;
}

macro_rules! source_kind {
    ($(#[$doc:meta])* $name:ident) => {
        $(#[$doc])*
        #[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
        pub struct $name;

        impl sealed::Sealed for $name {}

        impl SourceKind for $name {
            const SOURCE: Source = Source::$name;
        }

        impl Serialize for $name {
            fn serialize<S: Serializer>(&self, s: S) -> Result<S::Ok, S::Error> {
                Self::SOURCE.serialize(s)
            }
        }

        impl<'de> Deserialize<'de> for $name {
            fn deserialize<D: Deserializer<'de>>(d: D) -> Result<Self, D::Error> {
                let found = Source::deserialize(d)?;
                if found == Self::SOURCE {
                    Ok(Self)
                } else {
                    Err(serde::de::Error::custom(mismatch(found, Self::SOURCE)))
                }
            }
        }

        impl JsonSchema for $name {
            fn schema_name() -> Cow<'static, str> {
                stringify!($name).into()
            }

            fn inline_schema() -> bool {
                true
            }

            fn json_schema(_: &mut SchemaGenerator) -> Schema {
                json_schema!({ "type": "string", "const": Self::SOURCE.as_str() })
            }
        }
    };
}

fn mismatch(found: Source, expected: Source) -> String {
    format!(
        "this sample's source is \"{found}\", so it can't be read as {expected} data. Measured, simulated, commanded, \
         planned and estimated data are never mixed."
    )
}

source_kind!(
    /// Data from hardware.
    Measured
);
source_kind!(
    /// Data from the simulator or the twin.
    Simulated
);
source_kind!(
    /// What was sent to a backend.
    Commanded
);
source_kind!(
    /// A proposed or approved plan.
    Planned
);
source_kind!(
    /// Perception or model output.
    Estimated
);

/// Monotonic time since the session started, in nanoseconds: Rerun's `session_time` timeline. Control code takes it
/// from `Instant`; values from different sessions are unrelated.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize, JsonSchema)]
#[serde(transparent)]
pub struct SessionTime(pub u64);

impl SessionTime {
    /// The time as a duration since the session started.
    pub const fn as_duration(self) -> Duration {
        Duration::from_nanos(self.0)
    }
}

/// Wall-clock time, in nanoseconds since the Unix epoch, UTC: Rerun's `log_time` timeline. For logs and people, never
/// for control.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize, JsonSchema)]
#[serde(transparent)]
pub struct UnixTime(pub i64);

/// A value with where it came from and when: every sample Vision records or sends has this form.
///
/// On the wire: `{ "value": …, "source": "measured", "arm": …, "seq": …, "t_mono": …, "t_wall": …, "session": … }`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Stamped<T, S: SourceKind> {
    /// The value.
    pub value: T,
    /// Where the value came from, as a type: see [`Stamped::source`] for its value.
    pub source: S,
    /// The arm the value is about.
    pub arm: ArmId,
    /// The sample's number in its stream, counting up from 0 within a session.
    pub seq: u64,
    /// When the value was taken, on the session's monotonic clock.
    pub t_mono: SessionTime,
    /// When the value was taken, on the wall clock.
    pub t_wall: UnixTime,
    /// The session the monotonic time belongs to.
    pub session: SessionId,
}

impl<T, S: SourceKind> Stamped<T, S> {
    /// Where the value came from: `S::SOURCE`.
    pub fn source(&self) -> Source {
        S::SOURCE
    }

    /// How old the sample is at `now`, or `None` if it claims to be from after `now` (a clock or session mix-up, which
    /// [`Freshness::of`] treats as unknown rather than fresh).
    pub fn age(&self, now: SessionTime) -> Option<Duration> {
        now.0.checked_sub(self.t_mono.0).map(Duration::from_nanos)
    }
}

/// How current a value is. Shown wherever the value is shown.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "lowercase")]
pub enum Freshness {
    /// No older than the caller's threshold.
    Fresh,
    /// Older than the threshold.
    Stale,
    /// No sample yet, or one with an impossible time.
    Unknown,
}

impl Freshness {
    /// Classifies an age (`None`: no usable sample) against a threshold. The thresholds are the caller's: in M3, over
    /// 20 ms disables motion commands and over 100 ms stops the arm.
    pub fn of(age: Option<Duration>, stale_after: Duration) -> Self {
        match age {
            None => Self::Unknown,
            Some(age) if age <= stale_after => Self::Fresh,
            Some(_) => Self::Stale,
        }
    }
}
