//! `cargo xtask station import` and `check`: the import never overwrites a definition that differs, and the check
//! follows megatron's rule (0.5 mm, 0.5°, its yaw wrap) over every reference component.

use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;

use serde_json::{Value, json};
use vision_types::StationDef;
use xtask::station::{
    CHECK_REPORT, Change, DIFF, Definition, IMPORTED_TOML, REFERENCE, TOML, check, check_report, diff, import,
    run_check, write_definition, yaw_difference,
};

fn root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("..")
}

fn committed() -> (StationDef, String) {
    let text = fs::read_to_string(root().join(TOML)).unwrap();
    (toml::from_str(&text).unwrap(), text)
}

fn reference() -> Value {
    serde_json::from_str(&fs::read_to_string(root().join(REFERENCE)).unwrap()).unwrap()
}

fn archive() -> PathBuf {
    let path = root().join(".local/vcmx/DIGITAL_TWIN.vcmx");
    assert!(path.is_file(), "{} is missing: run `cargo xtask assets fetch`", path.display());
    path
}

fn put(dir: &Path, rel: &str, text: &str) {
    fs::create_dir_all(dir.join(rel).parent().unwrap()).unwrap();
    fs::write(dir.join(rel), text).unwrap();
}

// --- import ---

#[test]
#[ignore = "needs the lab station data, which is not public"]
fn import_writes_the_committed_outputs_and_again_changes_nothing() {
    let dir = tempfile::tempdir().unwrap();
    let mut out = String::new();
    assert_eq!(import(dir.path(), &archive(), &root().join(".local/menagerie"), &mut out), Ok(Definition::Written));
    for rel in [TOML, "assets/station/station.glb", "docs/reports/vcmx-import.md", "assets/station/PROVENANCE.md"] {
        let (fresh, committed) = (fs::read(dir.path().join(rel)).unwrap(), fs::read(root().join(rel)).unwrap());
        assert!(fresh == committed, "{rel} differs from the committed file: run `cargo xtask station import`");
    }
    let mut again = String::new();
    assert_eq!(import(dir.path(), &archive(), &root().join(".local/menagerie"), &mut again), Ok(Definition::Unchanged));
    assert!(again.contains("equals the import"), "{again}");
    assert!(!dir.path().join(IMPORTED_TOML).exists() && !dir.path().join(DIFF).exists());
}

#[test]
#[ignore = "needs the lab station data, which is not public"]
fn a_hand_edited_definition_is_never_overwritten() {
    let (def, text) = committed();
    let mut edited = def.clone();
    edited.arms[0].t_world_base.translation[0] += 0.010;
    let removed = edited.equipment[3].boxes.pop().unwrap().id;
    let edited_text = toml::to_string(&edited).unwrap();
    let dir = tempfile::tempdir().unwrap();
    put(dir.path(), TOML, &edited_text);

    let Ok(Definition::Differs(changes)) = write_definition(dir.path(), &def, &text) else { panic!("should differ") };
    assert_eq!(fs::read_to_string(dir.path().join(TOML)).unwrap(), edited_text, "the edits are kept");
    assert_eq!(fs::read_to_string(dir.path().join(IMPORTED_TOML)).unwrap(), text);
    let report = fs::read_to_string(dir.path().join(DIFF)).unwrap();
    let arm = def.arms[0].id.as_str();
    assert!(report.contains(&format!("- `{arm}` moved 10.0 mm and turned 0.00°")), "{report}");
    assert!(report.contains(&format!("- added `{removed}`")), "the import has the box the edit removed:\n{report}");
    assert_eq!(changes.len(), 2, "{changes:?}");
}

#[test]
#[ignore = "needs the lab station data, which is not public"]
fn diff_names_what_changed_by_id() {
    let (def, _) = committed();
    assert_eq!(diff(&def, &def), []);
    let mut new = def.clone();
    let gone = new.objects.remove(0);
    new.arms[1].home[2] += 0.1;
    new.arms[2].t_world_base.rotation = [0.0, 0.0, 1.0, 0.0];
    new.name = "Renamed".to_owned();
    let changes = diff(&def, &new);
    assert!(changes.contains(&Change::Changed("name".to_owned())));
    assert!(changes.contains(&Change::Removed(gone.id.0.clone())));
    for b in &gone.boxes {
        assert!(changes.contains(&Change::Removed(b.id.0.clone())));
    }
    assert!(changes.contains(&Change::Changed(def.arms[1].id.0.clone())), "home is not a pose");
    let turned = changes.iter().find_map(|c| match c {
        Change::Moved(id, mm, deg) if id == def.arms[2].id.as_str() => Some((*mm, *deg)),
        _ => None,
    });
    // From the old rotation q to (0, 0, 1, 0): the angle is 2·acos(|q·(0, 0, 1, 0)|) = 2·acos(|q_z|).
    let expected = 2.0 * def.arms[2].t_world_base.rotation[2].abs().acos().to_degrees();
    let (mm, deg) = turned.unwrap();
    assert!(mm == 0.0 && (deg - expected).abs() < 1e-9 && deg > 1.0, "{mm} {deg} {expected}");
}

#[test]
#[ignore = "needs the lab station data, which is not public"]
fn a_file_that_differs_only_in_formatting_is_kept_too() {
    let (def, text) = committed();
    let dir = tempfile::tempdir().unwrap();
    put(dir.path(), TOML, &format!("# my notes\n{text}"));
    assert_eq!(
        write_definition(dir.path(), &def, &text),
        Ok(Definition::Differs(vec![Change::Changed("(formatting only)".to_owned())]))
    );
    assert!(fs::read_to_string(dir.path().join(TOML)).unwrap().starts_with("# my notes"));
}

// --- check ---

#[test]
#[ignore = "needs the lab station data, which is not public"]
fn the_committed_definition_passes_all_78_and_the_gate() {
    let (def, _) = committed();
    let outcome = check(&def, &reference()).unwrap();
    assert_eq!(outcome.rows.len(), 78);
    assert_eq!(outcome.failures(), Vec::<&str>::new());
    assert_eq!(outcome.gate(), (13, 13));
    let worst = outcome
        .rows
        .iter()
        .map(|r| {
            let a = r.actual.unwrap();
            let e = r.expected;
            let mm = (0..3).map(|i| (a[i] - e[i]).abs()).fold(0.0, f64::max);
            (mm, yaw_difference(a[3], e[3]))
        })
        .fold((0.0f64, 0.0f64), |w, d| (w.0.max(d.0), w.1.max(d.1)));
    println!("largest difference: {:.3} mm, {:.3}°", worst.0, worst.1);
    let dir = tempfile::tempdir().unwrap();
    put(dir.path(), TOML, &fs::read_to_string(root().join(TOML)).unwrap());
    put(dir.path(), REFERENCE, &fs::read_to_string(root().join(REFERENCE)).unwrap());
    run_check(dir.path(), &mut String::new()).unwrap();
    assert_eq!(fs::read(dir.path().join(CHECK_REPORT)).unwrap(), fs::read(root().join(CHECK_REPORT)).unwrap());
}

#[test]
#[ignore = "needs the lab station data, which is not public"]
fn an_arm_moved_0_6_mm_fails_by_name() {
    let (mut def, _) = committed();
    def.arms[4].t_world_base.translation[1] += 0.0006;
    let outcome = check(&def, &reference()).unwrap();
    assert_eq!(outcome.failures(), [def.arms[4].name.as_str()]);
    assert_eq!(outcome.gate(), (12, 13));
    def.arms[4].t_world_base.translation[1] -= 0.0002;
    assert_eq!(check(&def, &reference()).unwrap().failures(), Vec::<&str>::new(), "0.4 mm passes");
}

#[test]
#[ignore = "needs the lab station data, which is not public"]
fn yaw_wraps_as_megatrons_did() {
    assert!(yaw_difference(179.8, -180.0) <= 0.5);
    assert!(yaw_difference(-179.8, 180.0) <= 0.5);
    assert!((yaw_difference(90.0, 89.4) - 0.6).abs() < 1e-9);
    assert!((yaw_difference(0.0, 0.0)).abs() < 1e-12);
    // Through the check: a cube at 179.8° against a reference of −180°.
    let (mut def, _) = committed();
    let cube = def.objects.iter_mut().find(|o| o.name == "Cube").unwrap();
    let half = 179.8f64.to_radians() / 2.0;
    cube.pose.rotation = [0.0, 0.0, half.sin(), half.cos()];
    let mut r = reference();
    let entry = r["cubes"].as_array_mut().unwrap().iter_mut().find(|c| c["name"] == "Cube").unwrap();
    entry["pose"]["yaw_deg"] = json!(-180);
    let outcome = check(&def, &r).unwrap();
    assert!(outcome.rows.iter().find(|row| row.name == "Cube").unwrap().pass);
}

#[test]
#[ignore = "needs the lab station data, which is not public"]
fn a_component_missing_from_the_toml_fails_by_name() {
    let (mut def, _) = committed();
    let i = def.equipment.iter().position(|e| e.name == "Conveyor #3").unwrap();
    def.equipment.remove(i);
    def.excluded_pairs.retain(|(_, b)| !b.as_str().starts_with("conveyor-3-"));
    let outcome = check(&def, &reference()).unwrap();
    assert_eq!(outcome.failures(), ["Conveyor #3"]);
    let report = check_report(&outcome);
    let line = report.lines().find(|l| l.contains("Conveyor #3")).unwrap();
    assert!(
        line.starts_with("| conveyors | Conveyor #3 | — | — | — | — | ") && line.ends_with("| FAIL: not in the TOML |"),
        "{line}"
    );
    let dir = tempfile::tempdir().unwrap();
    put(dir.path(), TOML, &toml::to_string(&def).unwrap());
    put(dir.path(), REFERENCE, &fs::read_to_string(root().join(REFERENCE)).unwrap());
    let err = run_check(dir.path(), &mut String::new()).unwrap_err();
    assert!(err.contains("Conveyor #3"), "{err}");
}

#[test]
fn a_missing_definition_names_the_import() {
    let dir = tempfile::tempdir().unwrap();
    let err = run_check(dir.path(), &mut String::new()).unwrap_err();
    assert!(err.contains("run `cargo xtask station import` first"), "{err}");
}

// --- the reference ---

#[test]
#[ignore = "needs the lab station data, which is not public"]
fn the_reference_holds_no_addresses() {
    let text = fs::read_to_string(root().join(REFERENCE)).unwrap();
    let r: Value = serde_json::from_str(&text).unwrap();
    assert!(r.get("twin_rtde_servers").is_none());
    assert_eq!(r["dropped"], json!(["twin_rtde_servers"]));
    assert!(!text.contains("host"), "no host names");
    let ipv4 = text.split(|c: char| !(c.is_ascii_digit() || c == '.')).any(|run| {
        let parts: Vec<&str> = run.trim_matches('.').split('.').collect();
        parts.len() == 4 && parts.iter().all(|p| !p.is_empty() && p.len() <= 3)
    });
    assert!(!ipv4, "no IPv4-shaped string");
}

// --- the binary ---

#[test]
#[ignore = "needs the lab station data, which is not public"]
fn exit_codes() {
    let run = |args: &[&str]| Command::new(env!("CARGO_BIN_EXE_xtask")).args(args).output().unwrap();
    let ok = run(&["station", "check"]);
    assert_eq!(ok.status.code(), Some(0), "{}", String::from_utf8_lossy(&ok.stderr));
    assert!(String::from_utf8_lossy(&ok.stdout).contains("M0 gate 13/13"));
    let missing = run(&["station", "import", "--vcmx", "/nonexistent/DIGITAL_TWIN.vcmx"]);
    assert_eq!(missing.status.code(), Some(1));
    assert!(String::from_utf8_lossy(&missing.stderr).starts_with("cargo xtask station import: can't read"));
}

// --- compare (step 14) ---

mod compare {
    use std::collections::BTreeMap;
    use std::path::Path;
    use std::sync::OnceLock;

    use vision_station::Station;
    use vision_types::{CapsuleDef, ShapeId};
    use xtask::compare::{BASE_REACH, REPORT, SELF_OVERLAP, Side, counts, report, saved_poses};

    use super::{archive, committed, root};

    fn megatron() -> &'static (Station, BTreeMap<String, String>) {
        static M: OnceLock<(Station, BTreeMap<String, String>)> = OnceLock::new();
        M.get_or_init(|| {
            let a = vision_vcmx::Archive::read(&archive()).unwrap();
            let l = vision_vcmx::Layout::read(&a).unwrap();
            let c = vision_vcmx::Station::build(&l, &a, &Default::default()).unwrap().station.to_station_def().unwrap();
            (Station::new(&c.def).unwrap(), c.ids)
        })
    }

    #[test]
    #[ignore = "needs the lab station data, which is not public"]
    fn the_committed_station_explains_every_pair_and_the_report_is_current() {
        let (m, ids) = megatron();
        let v = Station::new(&committed().0).unwrap();
        let rows = saved_poses(m, &v).unwrap();
        assert!(rows.iter().all(|r| r.side == Side::Megatron && r.category.is_some()), "{rows:#?}");
        let by = |c: &str| rows.iter().filter(|r| r.category == Some(c)).count();
        assert_eq!((by(SELF_OVERLAP), by(BASE_REACH)), (5, 6));
        let (jog, random, ticks) = counts(m, &v, &root(), ids).unwrap();
        assert_eq!(ticks, 9417);
        let text = report(&rows, &jog, &random, ticks);
        assert_eq!(text, std::fs::read_to_string(root().join(REPORT)).unwrap(), "the committed report is current");
        assert!(Path::new(&root().join(REPORT)).is_file());
    }

    #[test]
    #[ignore = "needs the lab station data, which is not public"]
    fn a_pair_no_category_explains_is_unexplained() {
        let (m, _) = megatron();
        let mut d = committed().0;
        // A capsule on ur5e-4's flange reaching to ur5e-3's base: the arms collide at home in Vision only.
        // In DH frame 0 (the base frame): from 0.3 m above ur5e-4's base to 0.3 m above ur5e-3's.
        let to_base = d.arms[0].t_world_base.to_affine().inverse();
        let other = to_base.transform_point3(d.arms[1].t_world_base.translation.into());
        d.arms[0].link_capsules.push(CapsuleDef {
            id: ShapeId::from("ur5e-4-pole"),
            frame: 0,
            a: [0.0, 0.0, 0.3],
            b: [other.x, other.y, other.z + 0.3],
            radius: 0.1,
        });
        let v = Station::new(&d).unwrap();
        let rows = saved_poses(m, &v).unwrap();
        let unexplained: Vec<_> = rows.iter().filter(|r| r.category.is_none()).collect();
        assert_eq!(unexplained.len(), 1, "{rows:#?}");
        assert_eq!((unexplained[0].side, unexplained[0].what.as_str()), (Side::Vision, "`ur5e-4` with `ur5e-3`"));
        assert!(report(&rows, &Default::default(), &Default::default(), 0).contains("**unexplained**"));
    }

    #[test]
    #[ignore = "needs the lab station data, which is not public"]
    fn compare_exit_codes() {
        let run = |args: &[&str]| std::process::Command::new(env!("CARGO_BIN_EXE_xtask")).args(args).output().unwrap();
        let ok = run(&["station", "compare"]);
        assert_eq!(ok.status.code(), Some(0), "{}", String::from_utf8_lossy(&ok.stderr));
        assert!(String::from_utf8_lossy(&ok.stdout).contains("0 unexplained"));
        let missing = run(&["station", "compare", "--vcmx", "/nonexistent/DIGITAL_TWIN.vcmx"]);
        assert_eq!(missing.status.code(), Some(1));
    }
}
