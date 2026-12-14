//! `Pose` converts to and from `DAffine3`; `Frame` parses and prints its wire form, and refuses anything else with a
//! sentence.

mod common;

use common::{config, unit_quaternion};
use proptest::prelude::*;
use ur_kinematics::{DAffine3, DMat3, DQuat, DVec3};
use vision_types::{ArmId, Frame, Pose};

fn max_diff(a: &DAffine3, b: &DAffine3) -> f64 {
    let m = (a.matrix3 - b.matrix3).to_cols_array().into_iter().map(f64::abs).fold(0.0, f64::max);
    m.max((a.translation - b.translation).abs().max_element())
}

proptest! {
    #![proptest_config(config())]

    #[test]
    fn affine_to_pose_and_back(q in unit_quaternion(), t in prop::array::uniform3(-10.0..10.0_f64)) {
        let affine = DAffine3::from_rotation_translation(
            DQuat::from_xyzw(q[0], q[1], q[2], q[3]).normalize(),
            DVec3::from_array(t),
        );
        let back = Pose::from_affine(&affine).to_affine();
        prop_assert!(max_diff(&back, &affine) < 1e-12, "{affine:?} -> {back:?}");
    }

    #[test]
    fn a_non_unit_quaternion_still_gives_a_rotation(q in unit_quaternion(), k in 0.1..10.0_f64) {
        let unit = Pose { translation: [1.0, 2.0, 3.0], rotation: q };
        let scaled = Pose { rotation: q.map(|c| c * k), ..unit };
        let r = scaled.to_affine().matrix3;
        prop_assert!((r.transpose() * r - DMat3::IDENTITY).abs().to_cols_array().iter().all(|e| *e < 1e-12));
        prop_assert!((r.determinant() - 1.0).abs() < 1e-12);
        prop_assert!(max_diff(&scaled.to_affine(), &unit.to_affine()) < 1e-12);
    }
}

#[test]
fn identity() {
    assert_eq!(Pose::IDENTITY.to_affine(), DAffine3::IDENTITY);
    assert_eq!(Pose::default(), Pose::IDENTITY);
    assert_eq!(Pose::from_affine(&DAffine3::IDENTITY), Pose::IDENTITY);
    assert_eq!(
        serde_json::to_string(&Pose::IDENTITY).unwrap(),
        r#"{"translation":[0.0,0.0,0.0],"rotation":[0.0,0.0,0.0,1.0]}"#
    );
}

#[test]
fn every_frame_form_parses_and_prints_back() {
    let arm = || ArmId::from("ur10e-1");
    let forms = [
        ("world", Frame::World),
        ("base/ur10e-1", Frame::Base(arm())),
        ("flange/ur10e-1", Frame::Flange(arm())),
        ("tcp/ur10e-1", Frame::Tcp(arm())),
        ("cam/wrist_1", Frame::Camera("wrist_1".to_owned())),
    ];
    for (text, frame) in forms {
        assert_eq!(text.parse::<Frame>().unwrap(), frame);
        assert_eq!(frame.to_string(), text);
        assert_eq!(serde_json::to_string(&frame).unwrap(), format!("\"{text}\""));
    }
}

#[test]
fn malformed_frames_are_refused_with_a_sentence() {
    let forms = "Use `world`, `base/<arm>`, `flange/<arm>`, `tcp/<arm>` or `cam/<id>`.";
    let id = |kind: &str| {
        format!(
            "The part after `{kind}/` must be an id: 1 to 64 lowercase letters, digits, `-` and `_`, starting with a \
             letter or a digit."
        )
    };
    let cases = [
        ("base/", id("base")),
        ("foo/x", forms.to_owned()),
        ("Base/x", forms.to_owned()),
        ("World", forms.to_owned()),
        ("", forms.to_owned()),
        ("base/a/b", id("base")),
        ("tcp/UR10e", id("tcp")),
        ("cam/-x", id("cam")),
    ];
    for (text, fix) in cases {
        let err = text.parse::<Frame>().unwrap_err().to_string();
        assert_eq!(err, format!("`{text}` is not a frame. {fix}"));
        let serde_err = serde_json::from_str::<Frame>(&format!("\"{text}\"")).unwrap_err().to_string();
        assert!(serde_err.starts_with(&err), "{serde_err}");
    }
}
