//! The JSON Schemas `schemars` derives (which MCP reuses in M2) accept every serialized value, and refuse what serde
//! refuses. Checked with `boon`, a JSON Schema 2020-12 validator.

mod common;

use boon::{Compiler, SchemaIndex, Schemas};
use common::{any_frame, any_stamped, any_station, config, good_station};
use proptest::test_runner::TestRunner;
use schemars::{JsonSchema, SchemaGenerator};
use serde::Serialize;
use serde::de::DeserializeOwned;
use serde_json::{Value, json};
use vision_types::{Frame, Joints, Measured, Simulated, Stamped, StationDef};

/// `T`'s schema, compiled.
struct Validator {
    schemas: Schemas,
    index: SchemaIndex,
}

impl Validator {
    fn of<T: JsonSchema>() -> Self {
        let schema = serde_json::to_value(SchemaGenerator::default().into_root_schema_for::<T>()).unwrap();
        assert_eq!(schema["$schema"], "https://json-schema.org/draft/2020-12/schema");
        let (mut compiler, mut schemas) = (Compiler::new(), Schemas::new());
        let url = "http://vision.invalid/schema.json";
        compiler.add_resource(url, schema).unwrap();
        let index = compiler.compile(url, &mut schemas).unwrap();
        Self { schemas, index }
    }

    fn accepts(&self, v: &Value) -> Result<(), String> {
        self.schemas.validate(v, self.index).map_err(|e| format!("{e:#}"))
    }
}

/// The runner proptest's macro would use, with `config()`.
fn runner() -> TestRunner {
    TestRunner::new(config())
}

#[test]
fn every_station_matches_its_schema() {
    let v = Validator::of::<StationDef>();
    v.accepts(&serde_json::to_value(good_station()).unwrap()).unwrap();
    runner()
        .run(&any_station(), |s| {
            let json = serde_json::to_value(&s).unwrap();
            v.accepts(&json).map_err(|e| proptest::test_runner::TestCaseError::fail(format!("{e}\n{json}")))
        })
        .unwrap();
}

#[test]
fn every_sample_matches_its_schema() {
    fn check<S: vision_types::SourceKind + JsonSchema + Serialize>() {
        let v = Validator::of::<Stamped<Joints, S>>();
        runner()
            .run(&any_stamped::<S>(), |s| {
                let json = serde_json::to_value(&s).unwrap();
                v.accepts(&json).map_err(|e| proptest::test_runner::TestCaseError::fail(format!("{e}\n{json}")))
            })
            .unwrap();
    }
    check::<vision_types::Measured>();
    check::<vision_types::Simulated>();
    check::<vision_types::Commanded>();
    check::<vision_types::Planned>();
    check::<vision_types::Estimated>();
}

#[test]
fn every_frame_matches_its_schema() {
    let v = Validator::of::<Frame>();
    runner()
        .run(&any_frame(), |f| {
            let json = serde_json::to_value(&f).unwrap();
            v.accepts(&json).map_err(proptest::test_runner::TestCaseError::fail)
        })
        .unwrap();
}

/// `bad` is refused by `T`'s schema *and* by deserializing.
fn refused<T: JsonSchema + DeserializeOwned + std::fmt::Debug>(v: &Validator, what: &str, bad: Value) {
    assert!(v.accepts(&bad).is_err(), "the schema accepts {what}");
    let err = serde_json::from_value::<T>(bad).expect_err(what);
    println!("{what}: {err}");
}

/// The good station as JSON, with `change` applied.
fn station_with(change: impl FnOnce(&mut Value)) -> Value {
    let mut v = serde_json::to_value(good_station()).unwrap();
    change(&mut v);
    v
}

#[test]
fn malformed_stations_are_refused() {
    let v = Validator::of::<StationDef>();
    refused::<StationDef>(
        &v,
        "a size given as a string",
        station_with(|s| s["equipment"][0]["boxes"][0]["size"][0] = json!("2.0")),
    );
    refused::<StationDef>(
        &v,
        "a rotation with 3 numbers",
        station_with(|s| s["arms"][0]["t_world_base"]["rotation"] = json!([0.0, 0.0, 1.0])),
    );
    refused::<StationDef>(
        &v,
        "a missing home",
        station_with(|s| {
            s["arms"][0].as_object_mut().unwrap().remove("home");
        }),
    );
    refused::<StationDef>(&v, "an unknown field", station_with(|s| s["arms"][0]["colour"] = json!("red")));
    refused::<StationDef>(&v, "an unknown arm model", station_with(|s| s["arms"][0]["model"] = json!("ur3e")));
    refused::<StationDef>(
        &v,
        "an excluded pair of 3 shapes",
        station_with(|s| s["excluded_pairs"][0] = json!(["ur5e-1-link-0", "table-1", "cube-1-box"])),
    );
}

#[test]
fn a_simulated_sample_is_refused_as_measured() {
    let sample = json!({
        "value": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        "source": "simulated",
        "arm": "ur5e-1",
        "seq": 0,
        "t_mono": 0,
        "t_wall": 0,
        "session": "s1",
    });
    Validator::of::<Stamped<Joints, Simulated>>().accepts(&sample).unwrap();
    serde_json::from_value::<Stamped<Joints, Simulated>>(sample.clone()).unwrap();
    refused::<Stamped<Joints, Measured>>(&Validator::of::<Stamped<Joints, Measured>>(), "a simulated sample", sample);
}

#[test]
fn malformed_frames_are_refused() {
    let v = Validator::of::<Frame>();
    for bad in ["base/", "foo/x", "Base/x", "World", "base/a/b", "tcp/UR10e", ""] {
        refused::<Frame>(&v, bad, json!(bad));
    }
}
