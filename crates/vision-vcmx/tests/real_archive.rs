//! The real station archives (`.local/vcmx/`, from `cargo xtask assets fetch`): the layout equals megatron's manifest
//! field by field, the second archive's equals it apart from hashes, and no network address or host reaches it.

mod common;

use std::collections::BTreeSet;
use std::fs;

use common::{FIRST_SHA256, SECOND_SHA256, candidates, local_archive, root};
use serde_json::Value;
use vision_vcmx::{Archive, Layout, rsc};

/// The first path at which two JSON values differ, comparing numbers by value.
fn first_difference(path: &str, a: &Value, b: &Value) -> Option<String> {
    match (a, b) {
        (Value::Number(x), Value::Number(y)) => (x.as_f64() != y.as_f64()).then(|| format!("{path}: {x} vs {y}")),
        (Value::Array(x), Value::Array(y)) => {
            if x.len() != y.len() {
                return Some(format!("{path}: {} items vs {}", x.len(), y.len()));
            }
            x.iter().zip(y).enumerate().find_map(|(i, (x, y))| first_difference(&format!("{path}[{i}]"), x, y))
        }
        (Value::Object(x), Value::Object(y)) => {
            let keys: BTreeSet<&String> = x.keys().chain(y.keys()).collect();
            keys.into_iter().find_map(|k| match (x.get(k), y.get(k)) {
                (Some(x), Some(y)) => first_difference(&format!("{path}.{k}"), x, y),
                (x, _) => Some(format!("{path}.{k}: only in the {}", if x.is_some() { "layout" } else { "manifest" })),
            })
        }
        _ => (a != b).then(|| format!("{path}: {} vs {}", short(a), short(b))),
    }
}

fn short(v: &Value) -> String {
    v.to_string().chars().take(120).collect()
}

/// The oracle manifest without the two fields miercuri took from outside the archive.
fn oracle() -> Value {
    let text = fs::read_to_string(root().join("assets/oracle/layout-manifest.json")).unwrap();
    let mut manifest: Value = serde_json::from_str(&text).unwrap();
    let object = manifest.as_object_mut().unwrap();
    object.remove("source");
    for entry in object["inventory"].as_array_mut().unwrap() {
        entry.as_object_mut().unwrap().remove("extractedCopyMatches");
    }
    manifest
}

fn layout(name: &str) -> (Archive, Layout) {
    let archive = Archive::read(&local_archive(name)).unwrap();
    let layout = Layout::read(&archive).unwrap();
    (archive, layout)
}

#[test]
#[ignore = "needs the lab station data, which is not public"]
fn layout_equals_megatrons_manifest() {
    let (archive, layout) = layout("DIGITAL_TWIN.vcmx");
    assert_eq!(archive.sha256(), FIRST_SHA256);
    assert_eq!(archive.model().name, "layout.rsc");
    let records = rsc::parse(&String::from_utf8_lossy(&archive.model().bytes)).unwrap().walk().count();
    assert_eq!(records, 182_554);
    if let Some(difference) = first_difference("manifest", &layout.to_json(), &oracle()) {
        panic!("the layout differs from assets/oracle/layout-manifest.json at {difference}");
    }
    assert_eq!(
        (layout.nodes.len(), layout.stats.components, layout.robots.len()),
        (271, 100, 5),
        "nodes, components, robots"
    );
    assert_eq!((layout.missing_geometry.len(), layout.missing_components.len()), (79, 7));
    assert!(!layout.pack_and_go);
    assert!(layout.robots.iter().all(|r| r.joints.len() == 6));
}

/// The archives differ only in 4 `PortIndex` values in a behaviour's connectivity settings, which a layout never
/// holds: so only the archive's and `layout.rsc`'s hashes and `layout.rsc`'s size differ.
#[test]
#[ignore = "needs the lab station data, which is not public"]
fn second_archive_differs_only_in_hashes_and_size() {
    let (archive, second) = layout("DIGITAL_TWIN.second.vcmx");
    assert_eq!(archive.sha256(), SECOND_SHA256);
    let (_, first) = layout("DIGITAL_TWIN.vcmx");
    let strip = |l: &Layout| {
        let mut l = l.clone();
        l.sha256.clear();
        for e in l.inventory.iter_mut() {
            e.sha256.clear();
            if e.name == "layout.rsc" {
                e.bytes = 0;
            }
        }
        l
    };
    let (a, b) = (strip(&first).to_json(), strip(&second).to_json());
    if let Some(difference) = first_difference("layout", &a, &b) {
        panic!("the second archive's layout differs from the first's at {difference}");
    }
}

#[test]
#[ignore = "needs the lab station data, which is not public"]
fn no_network_address_reaches_the_layout() {
    for name in ["DIGITAL_TWIN.vcmx", "DIGITAL_TWIN.second.vcmx"] {
        let (archive, layout) = layout(name);
        let found = candidates(&archive);
        let text = layout.to_json().to_string();
        let leaked = found.iter().filter(|c| text.contains(std::str::from_utf8(c).unwrap())).count();
        assert_eq!(leaked, 0, "{leaked} of the {} address or host strings in {name} appear in its layout", found.len());
    }
}
