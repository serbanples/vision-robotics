//! Between the wire and `vision-types` (step 2): round trips, and a refusal with a sentence for each malformed value.

use std::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_2};

use vision_proto::convert::{
    ConvertError, enum_from_wire, joints_from_wire, joints_to_wire, pose_from_wire, pose_to_wire, source_from_wire,
    source_to_wire,
};
use vision_proto::v1;
use vision_types::{Pose, Source};

#[test]
fn a_pose_round_trips_bit_for_bit() {
    let pose = Pose { translation: [0.1, -2.5, 1e-9], rotation: [0.0, 0.0, FRAC_1_SQRT_2, FRAC_1_SQRT_2] };
    assert_eq!(pose_from_wire("pose", Some(&pose_to_wire(&pose))), Ok(pose));
}

#[test]
fn a_pose_with_the_wrong_lengths_is_refused() {
    let short = v1::Pose { translation: vec![0.0, 1.0], rotation: vec![0.0, 0.0, 0.0, 1.0] };
    let err = pose_from_wire("target", Some(&short)).unwrap_err();
    assert_eq!(err, ConvertError::Length { field: "target.translation".to_owned(), want: 3, got: 2 });
    assert_eq!(err.to_string(), "`target.translation` has 2 values; it needs exactly 3");

    let euler = v1::Pose { translation: vec![0.0; 3], rotation: vec![0.0; 3] };
    assert_eq!(
        pose_from_wire("target", Some(&euler)).unwrap_err().to_string(),
        "`target.rotation` has 3 values; it needs exactly 4"
    );
    assert_eq!(pose_from_wire("target", None).unwrap_err().to_string(), "`target` is missing");
}

#[test]
fn joints_round_trip_and_need_exactly_six() {
    let q = [0.0, -FRAC_PI_2, 1.0, -0.5, FRAC_PI_2, 3.0];
    assert_eq!(joints_from_wire("q", Some(&joints_to_wire(&q))), Ok(q));
    for n in [0, 5, 7] {
        let wire = v1::Joints { values: vec![0.0; n] };
        assert_eq!(
            joints_from_wire("q", Some(&wire)).unwrap_err().to_string(),
            format!("`q` has {n} values; it needs exactly 6")
        );
    }
    assert_eq!(joints_from_wire("home", None).unwrap_err().to_string(), "`home` is missing");
}

#[test]
fn every_source_round_trips() {
    for s in Source::ALL {
        assert_eq!(source_from_wire("source", source_to_wire(s) as i32), Ok(s), "{s:?}");
    }
}

#[test]
fn an_unspecified_or_unknown_source_is_refused_never_defaulted() {
    let err = source_from_wire("source", v1::Source::Unspecified as i32).unwrap_err();
    assert_eq!(err.to_string(), "`source` is 0, which is not a valid Source; set one of its named values");
    assert!(source_from_wire("source", 42).is_err());
}

#[test]
fn other_enums_refuse_unspecified_and_unknown_values() {
    assert_eq!(enum_from_wire::<v1::JogAxis>("axis", "JogAxis", v1::JogAxis::Rz as i32), Ok(v1::JogAxis::Rz));
    assert!(enum_from_wire::<v1::JogAxis>("axis", "JogAxis", 0).is_err());
    assert_eq!(
        enum_from_wire::<v1::JogAxis>("axis", "JogAxis", 99).unwrap_err().to_string(),
        "`axis` is 99, which is not a valid JogAxis; set one of its named values"
    );
}
