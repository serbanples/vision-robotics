//! The station from the real archives (`.local/vcmx/`): equal to megatron's `station.v1.json` within 1e-6 mm, the
//! same from both archives, and free of addresses.

mod common;

use std::fs;

use common::{candidates, leaks, local_archive, root};
use serde_json::Value;
use vision_vcmx::report::differences;
use vision_vcmx::{Archive, Import, Layout, Station, StationOptions};

/// The largest difference between two JSON values' numbers, or the first structural difference.
fn compare(path: &str, a: &Value, b: &Value, worst: &mut (f64, String)) -> Result<(), String> {
    match (a, b) {
        (Value::Number(x), Value::Number(y)) => {
            let d = (x.as_f64().unwrap() - y.as_f64().unwrap()).abs();
            if d > worst.0 {
                *worst = (d, path.to_owned());
            }
            Ok(())
        }
        (Value::Array(x), Value::Array(y)) if x.len() == y.len() => {
            x.iter().zip(y).enumerate().try_for_each(|(i, (x, y))| compare(&format!("{path}[{i}]"), x, y, worst))
        }
        (Value::Object(x), Value::Object(y)) if x.len() == y.len() => x.iter().try_for_each(|(k, v)| {
            let w = y.get(k).ok_or_else(|| format!("{path}.{k}: only in Vision's station"))?;
            compare(&format!("{path}.{k}"), v, w, worst)
        }),
        _ if a == b => Ok(()),
        _ => Err(format!("{path}: {} vs {}", short(a), short(b))),
    }
}

fn short(v: &Value) -> String {
    v.to_string().chars().take(160).collect()
}

fn import(name: &str) -> Import {
    let archive = Archive::read(&local_archive(name)).unwrap();
    let layout = Layout::read(&archive).unwrap();
    Station::build(&layout, &archive, &StationOptions::default()).unwrap()
}

#[test]
#[ignore = "needs the lab station data, which is not public"]
fn station_equals_megatrons_within_a_micrometre() {
    let oracle: Value =
        serde_json::from_str(&fs::read_to_string(root().join("assets/oracle/station.v1.json")).unwrap()).unwrap();
    let import = import("DIGITAL_TWIN.vcmx");
    let mut worst = (0.0, String::new());
    if let Err(difference) = compare("station", &import.station.to_json(), &oracle["station"], &mut worst) {
        panic!("the station differs from station.v1.json at {difference}");
    }
    println!("largest difference: {:e} mm at {}", worst.0, worst.1);
    assert!(worst.0 <= 1e-6, "{:e} mm at {}", worst.0, worst.1);
    assert_eq!(import.station.diagnostics.skipped.len(), 85);
}

#[test]
#[ignore = "needs the lab station data, which is not public"]
fn the_second_archive_gives_an_identical_station() {
    let first = import("DIGITAL_TWIN.vcmx");
    let second = import("DIGITAL_TWIN.second.vcmx");
    assert_eq!(first.station, second.station);
    assert_eq!(first.glb(), second.glb());
    let a = Archive::read(&local_archive("DIGITAL_TWIN.vcmx")).unwrap();
    let b = Archive::read(&local_archive("DIGITAL_TWIN.second.vcmx")).unwrap();
    assert_eq!(differences(&a, &b), ["layout.rsc"], "only the layout file differs, outside the layout model");
}

#[test]
#[ignore = "needs the lab station data, which is not public"]
fn no_network_address_reaches_any_output() {
    for name in ["DIGITAL_TWIN.vcmx", "DIGITAL_TWIN.second.vcmx"] {
        let archive = Archive::read(&local_archive(name)).unwrap();
        let layout = Layout::read(&archive).unwrap();
        let import = Station::build(&layout, &archive, &StationOptions::default()).unwrap();
        let found = candidates(&archive);
        for (what, bytes) in [
            ("station", import.station.to_json().to_string().into_bytes()),
            ("station.glb", import.glb()),
            ("report", import.report(&layout).into_bytes()),
        ] {
            assert_eq!(leaks(&found, &bytes), 0, "an address or host string from {name} appears in its {what}");
        }
    }
}

#[test]
#[ignore = "needs the lab station data, which is not public"]
fn equipment_objects_and_report() {
    let archive = Archive::read(&local_archive("DIGITAL_TWIN.vcmx")).unwrap();
    let layout = Layout::read(&archive).unwrap();
    let import = Station::build(&layout, &archive, &StationOptions::default()).unwrap();
    let s = &import.station;
    let (equipment, objects) = (s.equipment().count(), s.objects().count());
    println!(
        "{equipment} equipment boxes, {objects} object boxes; diagnostics {:?}",
        (s.diagnostics.primitives, s.diagnostics.embedded_meshes, s.diagnostics.proxies)
    );
    assert_eq!(equipment + objects, 224);
    assert!(s.objects().all(|b| matches!(b.component_file.as_deref(), Some("Cube.vcmx" | "Stackable Box.vcmx"))));
    // 35 cubes, one box each; 5 stackable boxes, 7 boxes each (the body and 6 `Link_*` parts).
    let cubes = s.objects().filter(|b| b.component_file.as_deref() == Some("Cube.vcmx")).count();
    assert_eq!((cubes, objects - cubes), (35, 35));
    assert_eq!(equipment, 154);
    let report = import.report(&layout);
    assert!(report.contains(&layout.sha256));
    // Every robot row has 7 cells, though the model names hold a `|` ("Universal Robots|UR5e").
    let robots = report.split("## Robots").nth(1).unwrap().split("##").next().unwrap();
    assert_eq!(robots.lines().filter(|l| l.starts_with("| ") && !l.starts_with("| Id")).count(), 5);
    assert!(
        robots.lines().filter(|l| l.starts_with("| ")).all(|l| l.replace("\\|", "").matches('|').count() == 8),
        "{robots}"
    );
    let skipped = report.split("## Skipped features").nth(1).unwrap();
    assert_eq!(skipped.lines().filter(|l| l.starts_with("| ") && !l.starts_with("| Line")).count(), 85);
    let glb = import.glb();
    assert_eq!(&glb[..4], b"glTF");
    assert_eq!(glb, import.glb(), "the same bytes every time");
}
