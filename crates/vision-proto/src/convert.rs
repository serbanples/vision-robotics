//! Between the wire forms of `vision.v1` and `vision-types`. A malformed value is refused with a sentence that says
//! which field and what was expected; nothing is padded, truncated or defaulted.

use crate::v1;

/// Why a wire value isn't a valid `vision-types` value.
#[derive(Debug, Clone, PartialEq, Eq, thiserror::Error)]
pub enum ConvertError {
    /// A repeated field with the wrong number of values.
    #[error("`{field}` has {got} values; it needs exactly {want}")]
    Length {
        /// The field.
        field: String,
        /// The number of values it needs.
        want: usize,
        /// The number it has.
        got: usize,
    },
    /// A required message field that is missing.
    #[error("`{field}` is missing")]
    Missing {
        /// The field.
        field: String,
    },
    /// An enum left at its unspecified value, or a value this build doesn't know.
    #[error("`{field}` is {value}, which is not a valid {kind}; set one of its named values")]
    Enum {
        /// The field.
        field: String,
        /// The enum's name.
        kind: &'static str,
        /// The value received.
        value: i32,
    },
}

fn array<const N: usize>(field: &str, values: &[f64]) -> Result<[f64; N], ConvertError> {
    values.try_into().map_err(|_| ConvertError::Length { field: field.to_owned(), want: N, got: values.len() })
}

/// The wire form of a pose.
pub fn pose_to_wire(p: &vision_types::Pose) -> v1::Pose {
    v1::Pose { translation: p.translation.to_vec(), rotation: p.rotation.to_vec() }
}

/// A pose from the wire: exactly 3 translation and 4 rotation values. `field` names it in a refusal.
pub fn pose_from_wire(field: &str, p: Option<&v1::Pose>) -> Result<vision_types::Pose, ConvertError> {
    let p = p.ok_or_else(|| ConvertError::Missing { field: field.to_owned() })?;
    Ok(vision_types::Pose {
        translation: array(&format!("{field}.translation"), &p.translation)?,
        rotation: array(&format!("{field}.rotation"), &p.rotation)?,
    })
}

/// The wire form of 6 joint values.
pub fn joints_to_wire(q: &[f64; 6]) -> v1::Joints {
    v1::Joints { values: q.to_vec() }
}

/// 6 joint values from the wire. `field` names them in a refusal.
pub fn joints_from_wire(field: &str, q: Option<&v1::Joints>) -> Result<[f64; 6], ConvertError> {
    let q = q.ok_or_else(|| ConvertError::Missing { field: field.to_owned() })?;
    array(field, &q.values)
}

/// The wire form of a source.
pub fn source_to_wire(s: vision_types::Source) -> v1::Source {
    match s {
        vision_types::Source::Measured => v1::Source::Measured,
        vision_types::Source::Simulated => v1::Source::Simulated,
        vision_types::Source::Commanded => v1::Source::Commanded,
        vision_types::Source::Planned => v1::Source::Planned,
        vision_types::Source::Estimated => v1::Source::Estimated,
    }
}

/// A source from the wire (the raw enum value). Unspecified and unknown values are refused: a sample's source is
/// never guessed.
pub fn source_from_wire(field: &str, value: i32) -> Result<vision_types::Source, ConvertError> {
    let refuse = ConvertError::Enum { field: field.to_owned(), kind: "Source", value };
    match v1::Source::try_from(value).map_err(|_| refuse.clone())? {
        v1::Source::Unspecified => Err(refuse),
        v1::Source::Measured => Ok(vision_types::Source::Measured),
        v1::Source::Simulated => Ok(vision_types::Source::Simulated),
        v1::Source::Commanded => Ok(vision_types::Source::Commanded),
        v1::Source::Planned => Ok(vision_types::Source::Planned),
        v1::Source::Estimated => Ok(vision_types::Source::Estimated),
    }
}

/// An enum from the wire, refusing the unspecified value and values this build doesn't know: `E::try_from` as prost
/// generates it, with `unspecified` being `E`'s zero value.
pub fn enum_from_wire<E>(field: &str, kind: &'static str, value: i32) -> Result<E, ConvertError>
where
    E: TryFrom<i32> + PartialEq + Default,
{
    match E::try_from(value) {
        Ok(e) if e != E::default() => Ok(e),
        _ => Err(ConvertError::Enum { field: field.to_owned(), kind, value }),
    }
}
