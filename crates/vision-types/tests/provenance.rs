//! Sources are types, and a sample is never read as another source's; freshness and age.

use std::time::Duration;

use serde::de::DeserializeOwned;
use serde_json::json;
use vision_types::{
    ArmId, Commanded, Estimated, Freshness, Joints, Measured, Planned, SessionId, SessionTime, Simulated, Source,
    SourceKind, Stamped, UnixTime,
};

fn sample<S: SourceKind>(t_mono: u64) -> Stamped<Joints, S> {
    Stamped {
        value: [0.1, -1.5, 1.5, -1.5, -1.5, 0.0],
        source: S::default(),
        arm: ArmId::from("ur5e-1"),
        seq: 7,
        t_mono: SessionTime(t_mono),
        t_wall: UnixTime(1_796_000_000_000_000_000),
        session: SessionId::from("s1"),
    }
}

#[test]
fn the_wire_form_has_the_source_by_name() {
    let s = sample::<Measured>(5_000);
    assert_eq!(s.source(), Source::Measured);
    assert_eq!(
        serde_json::to_string(&s).unwrap(),
        r#"{"value":[0.1,-1.5,1.5,-1.5,-1.5,0.0],"source":"measured","arm":"ur5e-1","seq":7,"t_mono":5000,"t_wall":1796000000000000000,"session":"s1"}"#
    );
}

#[test]
fn sources_have_their_names() {
    let names: Vec<_> =
        Source::ALL.iter().map(|s| (s.as_str(), s.to_string(), serde_json::to_string(s).unwrap())).collect();
    for (name, display, json) in names {
        assert_eq!(display, name);
        assert_eq!(json, format!("\"{name}\""));
    }
    assert_eq!(Source::ALL.map(Source::as_str), ["measured", "simulated", "commanded", "planned", "estimated"]);
    assert_eq!(
        [Measured::SOURCE, Simulated::SOURCE, Commanded::SOURCE, Planned::SOURCE, Estimated::SOURCE],
        Source::ALL
    );
}

/// A sample whose `"source"` is each of the five, read as `S`: only its own source is accepted.
fn read_every_source_as<S: SourceKind + DeserializeOwned>() {
    for found in Source::ALL {
        let doc = json!({
            "value": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0], "source": found, "arm": "ur5e-1", "seq": 0, "t_mono": 0, "t_wall": 0, "session": "s1",
        });
        let result = serde_json::from_value::<Stamped<Joints, S>>(doc);
        if found == S::SOURCE {
            assert_eq!(result.unwrap().source(), found);
        } else {
            let err = result.expect_err("a sample read as another source").to_string();
            assert_eq!(
                err,
                format!(
                    "this sample's source is \"{found}\", so it can't be read as {} data. Measured, simulated, \
                     commanded, planned and estimated data are never mixed.",
                    S::SOURCE
                ),
            );
        }
    }
}

#[test]
fn a_sample_is_only_read_as_its_own_source() {
    read_every_source_as::<Measured>();
    read_every_source_as::<Simulated>();
    read_every_source_as::<Commanded>();
    read_every_source_as::<Planned>();
    read_every_source_as::<Estimated>();
}

#[test]
fn an_unknown_source_is_refused() {
    let doc = json!({ "value": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0], "source": "guessed", "arm": "a", "seq": 0, "t_mono": 0, "t_wall": 0, "session": "s" });
    let err = serde_json::from_value::<Stamped<Joints, Measured>>(doc).unwrap_err().to_string();
    assert!(err.starts_with("unknown variant `guessed`"), "{err}");
}

#[test]
fn freshness_is_unknown_fresh_up_to_the_threshold_then_stale() {
    let limit = Duration::from_millis(20);
    assert_eq!(Freshness::of(None, limit), Freshness::Unknown);
    assert_eq!(Freshness::of(Some(Duration::ZERO), limit), Freshness::Fresh);
    assert_eq!(Freshness::of(Some(limit), limit), Freshness::Fresh);
    assert_eq!(Freshness::of(Some(limit + Duration::from_nanos(1)), limit), Freshness::Stale);
    assert_eq!(serde_json::to_string(&Freshness::Stale).unwrap(), "\"stale\"");
}

#[test]
fn age_is_measured_on_the_session_clock() {
    let s = sample::<Simulated>(1_000_000);
    assert_eq!(s.age(SessionTime(1_000_000)), Some(Duration::ZERO));
    assert_eq!(s.age(SessionTime(21_000_000)), Some(Duration::from_millis(20)));
    // A sample from after `now` is a clock or session mix-up: unknown, never fresh.
    assert_eq!(s.age(SessionTime(999_999)), None);
    assert_eq!(Freshness::of(s.age(SessionTime(999_999)), Duration::from_millis(20)), Freshness::Unknown);
    assert_eq!(SessionTime(1_500_000_000).as_duration(), Duration::from_millis(1500));
}
