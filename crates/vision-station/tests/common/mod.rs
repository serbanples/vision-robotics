//! Shared test helpers: the committed station, the oracle, megatron's ids.

#![allow(dead_code)]

use std::collections::BTreeMap;
use std::fs;
use std::path::PathBuf;
use std::sync::OnceLock;

use serde_json::Value;
use vision_station::Station;

/// The repository root.
pub fn root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..")
}

/// The committed `config/station.toml`, built.
pub fn committed() -> Station {
    Station::load(&root().join("config/station.toml")).unwrap()
}

/// An oracle file under `assets/oracle/`.
pub fn oracle(rel: &str) -> Value {
    serde_json::from_str(&fs::read_to_string(root().join("assets/oracle").join(rel)).unwrap()).unwrap()
}

/// The archive converted to a `StationDef` with megatron's link capsules, and megatron's ids → Vision's. Converted
/// once per test binary. Fails with the fetch command if the archive is missing.
pub fn converted() -> &'static vision_vcmx::convert::Converted {
    static CONVERTED: OnceLock<vision_vcmx::convert::Converted> = OnceLock::new();
    CONVERTED.get_or_init(|| {
        let path = root().join(".local/vcmx/DIGITAL_TWIN.vcmx");
        assert!(path.is_file(), "{} is missing: run `cargo xtask assets fetch`", path.display());
        let archive = vision_vcmx::Archive::read(&path).unwrap();
        let layout = vision_vcmx::Layout::read(&archive).unwrap();
        let station = vision_vcmx::Station::build(&layout, &archive, &Default::default()).unwrap().station;
        station.to_station_def().unwrap()
    })
}

/// megatron's ids → Vision's.
pub fn megatron_ids() -> BTreeMap<String, String> {
    converted().ids.clone()
}

/// The station with megatron's link capsules: step 13's identical shapes.
pub fn megatron() -> Station {
    Station::new(&converted().def).unwrap()
}

/// The Menagerie checkout, or a failure naming the command that fetches it.
pub fn menagerie_dir() -> PathBuf {
    let dir = root().join(".local/menagerie");
    assert!(
        dir.join("universal_robots_ur5e/ur5e.xml").is_file(),
        "{} is missing: run `cargo xtask assets fetch`",
        dir.display()
    );
    dir
}

/// A JSON array of numbers.
pub fn nums(v: &Value) -> Vec<f64> {
    v.as_array().unwrap().iter().map(|x| x.as_f64().unwrap()).collect()
}
