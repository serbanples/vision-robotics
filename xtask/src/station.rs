//! `cargo xtask station import` and `cargo xtask station check` (M0 step 12).
//!
//! - **Import** converts the station archive into `config/station.toml` (through `vision_vcmx`), and writes the visual
//!   model, the import report and the assets' provenance. A `station.toml` that exists and differs is never
//!   overwritten: the new definition goes to `config/station.imported.toml`, with a diff report beside it.
//! - **Check** compares `config/station.toml` with megatron's independent reference poses
//!   (`assets/oracle/station-reference.json`), as megatron's `check-station.ts` did: each coordinate within 0.5 mm and
//!   the yaw within 0.5°, with its yaw wrap.

use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::fs;
use std::path::{Path, PathBuf};

use serde_json::Value;
use vision_types::{BoxProxy, Pose, StationDef};
use vision_vcmx::{Archive, Layout, Station, StationOptions};

/// The station archive's default place, from the repository root.
pub const DEFAULT_VCMX: &str = ".local/vcmx/DIGITAL_TWIN.vcmx";
/// The station definition.
pub const TOML: &str = "config/station.toml";
/// Where a differing re-import goes.
pub const IMPORTED_TOML: &str = "config/station.imported.toml";
/// The diff between them.
pub const DIFF: &str = "docs/reports/station-import-diff.md";
/// The visual model.
pub const GLB: &str = "assets/station/station.glb";
/// The import report.
pub const REPORT: &str = "docs/reports/vcmx-import.md";
/// The station assets' provenance.
pub const PROVENANCE: &str = "assets/station/PROVENANCE.md";
/// megatron's reference poses, without addresses.
pub const REFERENCE: &str = "assets/oracle/station-reference.json";
/// The check's report.
pub const CHECK_REPORT: &str = "docs/reports/station-check.md";
/// megatron's tolerance: the reference rounds to whole millimetres and degrees.
pub const TOLERANCE: f64 = 0.500001;
/// The reference categories, in order, and whether M0's gate counts them (megatron checked only these three).
pub const CATEGORIES: [(&str, bool); 8] = [
    ("robots", true),
    ("tables", true),
    ("conveyors", true),
    ("boxes", false),
    ("cubes", false),
    ("button_panels", false),
    ("leds", false),
    ("floor_labels", false),
];

/// What happened to `config/station.toml`.
#[derive(Debug, Clone, PartialEq)]
pub enum Definition {
    /// There was none; it was written.
    Written,
    /// It equals the import; nothing was written.
    Unchanged,
    /// It differs: the import and the diff were written beside it, and it was left alone.
    Differs(Vec<Change>),
}

/// One difference between the definition on disk and a fresh import, by id.
#[derive(Debug, Clone, PartialEq)]
pub enum Change {
    /// In the import, not on disk.
    Added(String),
    /// On disk, not in the import.
    Removed(String),
    /// Its pose differs: by this distance (mm) and angle (°).
    Moved(String, f64, f64),
    /// Something other than its pose differs (a size, a name, a joint value).
    Changed(String),
}

impl Change {
    fn line(&self) -> String {
        match self {
            Change::Added(id) => format!("- added `{id}`"),
            Change::Removed(id) => format!("- removed `{id}`"),
            Change::Moved(id, mm, deg) => format!("- `{id}` moved {mm:.1} mm and turned {deg:.2}°"),
            Change::Changed(id) => format!("- `{id}` changed (not its pose)"),
        }
    }
}

/// Converts the archive at `vcmx`, gives the arms Menagerie's link proxies (decision 0004) from the checkout
/// `menagerie`, and writes the import's outputs under `root`. Says what it did on `out`.
pub fn import(root: &Path, vcmx: &Path, menagerie: &Path, out: &mut String) -> Result<Definition, String> {
    let archive = Archive::read(vcmx).map_err(|e| format!("can't read {}: {e}", vcmx.display()))?;
    let layout = Layout::read(&archive).map_err(|e| format!("can't read the layout: {e}"))?;
    let import = Station::build(&layout, &archive, &StationOptions::default()).map_err(|e| e.to_string())?;
    let mut def = import.station.to_station_def().map_err(|e| e.to_string())?.def;
    vision_station::proxies::use_menagerie(&mut def, menagerie).map_err(|e| e.to_string())?;
    let text = toml::to_string(&def).map_err(|e| format!("can't write the definition as TOML: {e}"))?;
    let definition = write_definition(root, &def, &text)?;
    match &definition {
        Definition::Written => _ = writeln!(out, "Wrote {TOML}."),
        Definition::Unchanged => _ = writeln!(out, "{TOML} equals the import; nothing to write."),
        Definition::Differs(changes) => {
            _ = writeln!(
                out,
                "{TOML} differs from the import in {} place(s), so it was left alone: the import is in {IMPORTED_TOML} \
                 and the differences in {DIFF}.",
                changes.len()
            );
            return Ok(definition);
        }
    }
    let glb = import.glb();
    write(root, GLB, &glb)?;
    write(root, REPORT, import.report(&layout).as_bytes())?;
    write(root, PROVENANCE, provenance(&archive, menagerie, &glb, &text)?.as_bytes())?;
    _ = writeln!(out, "Wrote {GLB} ({} bytes), {REPORT} and {PROVENANCE}.", glb.len());
    Ok(definition)
}

/// Writes `config/station.toml`, unless one exists that differs: then the import and the diff go beside it.
pub fn write_definition(root: &Path, def: &StationDef, text: &str) -> Result<Definition, String> {
    let path = root.join(TOML);
    if !path.exists() {
        write(root, TOML, text.as_bytes())?;
        return Ok(Definition::Written);
    }
    let current = fs::read_to_string(&path).map_err(|e| format!("can't read {TOML}: {e}"))?;
    if current == text {
        return Ok(Definition::Unchanged);
    }
    let changes = match toml::from_str::<StationDef>(&current) {
        Ok(old) => diff(&old, def),
        Err(e) => vec![Change::Changed(format!("(the whole file: it doesn't parse: {})", e.message()))],
    };
    // A file that differs only in formatting still differs: it is never overwritten.
    let changes = if changes.is_empty() { vec![Change::Changed("(formatting only)".to_owned())] } else { changes };
    write(root, IMPORTED_TOML, text.as_bytes())?;
    let mut report = format!(
        "# Station import: differences\n\n`{TOML}` differs from a fresh import, so `cargo xtask station import` left it \
         alone and wrote the import to `{IMPORTED_TOML}`. Ids are the import's. To take the import, replace the file \
         with it; to keep the edits, delete it.\n\n"
    );
    for c in &changes {
        report += &c.line();
        report.push('\n');
    }
    write(root, DIFF, report.as_bytes())?;
    Ok(Definition::Differs(changes))
}

/// Every id in a definition, with its pose in its parent's frame and everything else about it.
fn entries(def: &StationDef) -> BTreeMap<String, (Option<Pose>, String)> {
    let mut map = BTreeMap::new();
    let boxes = |map: &mut BTreeMap<String, (Option<Pose>, String)>, parent: &str, list: &[BoxProxy]| {
        for b in list {
            map.insert(b.id.0.clone(), (Some(b.pose), format!("{parent} {} {:?}", b.name, b.size)));
        }
    };
    for a in &def.arms {
        let other = format!("{} {} {:?} {:?} {:?}", a.name, a.model, a.home, a.tool, a.limits);
        map.insert(a.id.0.clone(), (Some(a.t_world_base), other));
        for c in &a.link_capsules {
            map.insert(c.id.0.clone(), (None, format!("{} {} {:?} {:?} {}", a.id, c.frame, c.a, c.b, c.radius)));
        }
        boxes(&mut map, a.id.as_str(), &a.attachments);
    }
    for e in &def.equipment {
        map.insert(e.id.0.clone(), (Some(e.pose), format!("{} {}", e.name, e.kind)));
        boxes(&mut map, e.id.as_str(), &e.boxes);
    }
    for o in &def.objects {
        map.insert(o.id.0.clone(), (Some(o.pose), format!("{} {}", o.name, o.kind)));
        boxes(&mut map, o.id.as_str(), &o.boxes);
    }
    map
}

/// The angle between two rotations (°).
fn angle_deg(a: &Pose, b: &Pose) -> f64 {
    let dot: f64 = a.rotation.iter().zip(&b.rotation).map(|(x, y)| x * y).sum();
    2.0 * dot.abs().min(1.0).acos().to_degrees()
}

/// What changed from `old` to `new`, by id; station-level fields under their own names.
pub fn diff(old: &StationDef, new: &StationDef) -> Vec<Change> {
    let mut changes = Vec::new();
    for (field, same) in [
        ("id", old.id == new.id),
        ("name", old.name == new.name),
        ("excluded_pairs", old.excluded_pairs == new.excluded_pairs),
        ("omissions", old.omissions == new.omissions),
    ] {
        if !same {
            changes.push(Change::Changed(field.to_owned()));
        }
    }
    let (a, b) = (entries(old), entries(new));
    for (id, (pose, rest)) in &a {
        match b.get(id) {
            None => changes.push(Change::Removed(id.clone())),
            Some((new_pose, new_rest)) => {
                if pose != new_pose
                    && let (Some(p), Some(q)) = (pose, new_pose)
                {
                    let d: f64 = p.translation.iter().zip(&q.translation).map(|(x, y)| (x - y).powi(2)).sum();
                    changes.push(Change::Moved(id.clone(), d.sqrt() * 1000.0, angle_deg(p, q)));
                }
                if rest != new_rest {
                    changes.push(Change::Changed(id.clone()));
                }
            }
        }
    }
    changes.extend(b.keys().filter(|id| !a.contains_key(*id)).map(|id| Change::Added(id.clone())));
    changes
}

fn write(root: &Path, rel: &str, bytes: &[u8]) -> Result<(), String> {
    let path = root.join(rel);
    if let Some(dir) = path.parent() {
        fs::create_dir_all(dir).map_err(|e| format!("can't create {}: {e}", dir.display()))?;
    }
    crate::write_atomic(&path, bytes).map_err(|e| format!("can't write {rel}: {e}"))
}

fn sha256(bytes: &[u8]) -> String {
    use sha2::{Digest, Sha256};
    Sha256::digest(bytes).iter().map(|b| format!("{b:02x}")).collect()
}

/// `assets/station/PROVENANCE.md`. It holds no date or commit, so importing the same archive with the same code
/// writes the same bytes; the importer's version is this file's git history.
fn provenance(archive: &Archive, menagerie: &Path, glb: &[u8], toml: &str) -> Result<String, String> {
    let model = |file: &str| {
        fs::read(menagerie.join(file)).map(|b| sha256(&b)).map_err(|e| format!("can't read Menagerie's {file}: {e}"))
    };
    let (ur5e, ur10e) = (model("universal_robots_ur5e/ur5e.xml")?, model("universal_robots_ur10e/ur10e.xml")?);
    Ok(format!(
        "# Provenance: station assets\n\n\
         Written by `cargo xtask station import` ([M0 step 12](../../docs/milestones/M0-steps/12-station-import.md)) \
         from the station archive. The archive itself is never committed: it holds the lab's network addresses, and \
         none of them reaches these files.\n\n\
         **Not for public release until open question Q5 (asset rights, [M0 §10](../../docs/milestones/M0-foundations.md#10-open-questions)) \
         is settled.** The visual model is built from the archive's catalog geometry.\n\n\
         | File | From | SHA-256 |\n|---|---|---|\n\
         | (archive) `DIGITAL_TWIN.vcmx` | the lab | `{}` |\n\
         | (link proxies) `universal_robots_ur5e/ur5e.xml` | Menagerie `{}` | `{ur5e}` |\n\
         | (link proxies) `universal_robots_ur10e/ur10e.xml` | Menagerie `{}` | `{ur10e}` |\n\
         | `station.glb` | `Import::glb()` | `{}` |\n\
         | `../../config/station.toml` | `Station::to_station_def()`, then `proxies::use_menagerie()` | `{}` |\n\n\
         The importer's version is this file's commit: the same archive and code write the same bytes.\n",
        archive.sha256(),
        crate::assets::MENAGERIE_COMMIT,
        crate::assets::MENAGERIE_COMMIT,
        sha256(glb),
        sha256(toml.as_bytes())
    ))
}

/// One reference component, compared.
#[derive(Debug, Clone, PartialEq)]
pub struct Row {
    /// Its reference category.
    pub category: String,
    /// Its name, which matches the TOML's.
    pub name: String,
    /// Vision's x, y, z (mm) and yaw (°), if the TOML has it.
    pub actual: Option<[f64; 4]>,
    /// The reference's.
    pub expected: [f64; 4],
    /// Whether it is within the tolerance.
    pub pass: bool,
}

/// The check's outcome.
#[derive(Debug, Clone, PartialEq)]
pub struct CheckOutcome {
    /// Every reference component, in the reference's order.
    pub rows: Vec<Row>,
}

impl CheckOutcome {
    /// Passed and checked, over M0's gate categories.
    pub fn gate(&self) -> (usize, usize) {
        let gated: Vec<&Row> =
            self.rows.iter().filter(|r| CATEGORIES.iter().any(|(c, g)| *g && *c == r.category)).collect();
        (gated.iter().filter(|r| r.pass).count(), gated.len())
    }

    /// The names that failed.
    pub fn failures(&self) -> Vec<&str> {
        self.rows.iter().filter(|r| !r.pass).map(|r| r.name.as_str()).collect()
    }
}

/// megatron's yaw difference: `|((v − e + 540) mod 360) − 180|`, with JavaScript's `%`.
pub fn yaw_difference(actual: f64, expected: f64) -> f64 {
    (((actual - expected + 540.0) % 360.0) - 180.0).abs()
}

/// A pose's position (mm) and yaw (°): `atan2` of its x axis, as megatron took it from the node's matrix.
fn xyz_yaw(p: &Pose) -> [f64; 4] {
    let x_axis = p.to_affine().matrix3.x_axis;
    let [x, y, z] = p.translation.map(|v| v * 1000.0);
    [x, y, z, x_axis.y.atan2(x_axis.x).to_degrees()]
}

/// Compares `def` with the reference: every category's components, matched by name.
pub fn check(def: &StationDef, reference: &Value) -> Result<CheckOutcome, String> {
    let mut poses: BTreeMap<&str, &Pose> = BTreeMap::new();
    for a in &def.arms {
        poses.insert(&a.name, &a.t_world_base);
    }
    for e in &def.equipment {
        poses.insert(&e.name, &e.pose);
    }
    for o in &def.objects {
        poses.insert(&o.name, &o.pose);
    }
    let mut rows = Vec::new();
    for (category, _) in CATEGORIES {
        let items = reference[category].as_array().ok_or_else(|| format!("the reference has no `{category}` list"))?;
        for item in items {
            let name = item["name"].as_str().ok_or_else(|| format!("a `{category}` entry has no name"))?;
            let pose = if item["base"].is_object() { &item["base"] } else { &item["pose"] };
            let mut expected = [0.0; 4];
            for (slot, key) in expected.iter_mut().zip(["x", "y", "z", "yaw_deg"]) {
                *slot = pose[key].as_f64().ok_or_else(|| format!("`{name}` has no number `{key}`"))?;
            }
            let actual = poses.get(name).map(|p| xyz_yaw(p));
            let pass = actual.is_some_and(|a| {
                a.iter().zip(&expected).enumerate().all(|(i, (v, e))| {
                    let d = if i == 3 { yaw_difference(*v, *e) } else { (v - e).abs() };
                    d <= TOLERANCE
                })
            });
            rows.push(Row { category: category.to_owned(), name: name.to_owned(), actual, expected, pass });
        }
    }
    Ok(CheckOutcome { rows })
}

/// The check's report, in Markdown.
pub fn check_report(outcome: &CheckOutcome) -> String {
    let (passed, gated) = outcome.gate();
    let all = outcome.rows.iter().filter(|r| r.pass).count();
    let mut r = format!(
        "# Station check\n\n`{TOML}` compared with megatron's reference poses (`{REFERENCE}`, from `utils/station.json`) \
         by `cargo xtask station check`. Millimetres and degrees, Z up. This checks that two sources agree; it is no \
         hardware calibration.\n\n\
         The reference rounds positions and yaw to whole units, so each coordinate passes within 0.5 mm and the yaw \
         within 0.5° (megatron's rule, with its yaw wrap).\n\n\
         - **M0 gate** (robots, tables, conveyors, as megatron checked): {passed}/{gated}\n\
         - **Every reference component:** {all}/{}\n\n\
         | Category | Component | X | Y | Z | Yaw (°) | Reference | Result |\n|---|---|---:|---:|---:|---:|---|---|\n",
        outcome.rows.len()
    );
    for row in &outcome.rows {
        let e = row.expected;
        let reference = format!("{} {} {} {}", e[0], e[1], e[2], e[3]);
        let cells = row.actual.map_or_else(
            || "— | — | — | —".to_owned(),
            |a| a.iter().map(|v| format!("{v:.2}")).collect::<Vec<_>>().join(" | "),
        );
        let result = match (row.pass, row.actual) {
            (true, _) => "PASS",
            (false, None) => "FAIL: not in the TOML",
            (false, Some(_)) => "FAIL",
        };
        _ = writeln!(r, "| {} | {} | {cells} | {reference} | {result} |", row.category, row.name.replace('|', "\\|"));
    }
    r
}

/// Reads `config/station.toml` and the reference under `root`, checks, and writes the report. Fails on any mismatch.
pub fn run_check(root: &Path, out: &mut String) -> Result<CheckOutcome, String> {
    let text = fs::read_to_string(root.join(TOML))
        .map_err(|e| format!("can't read {TOML} ({e}); run `cargo xtask station import` first"))?;
    let def: StationDef = toml::from_str(&text).map_err(|e| format!("{TOML} doesn't parse: {e}"))?;
    if let Err(problems) = def.validate() {
        let list: Vec<String> = problems.iter().map(ToString::to_string).collect();
        return Err(format!("{TOML} is not valid: {}", list.join("; ")));
    }
    let reference: Value = serde_json::from_str(
        &fs::read_to_string(root.join(REFERENCE)).map_err(|e| format!("can't read {REFERENCE}: {e}"))?,
    )
    .map_err(|e| format!("{REFERENCE} doesn't parse: {e}"))?;
    let outcome = check(&def, &reference)?;
    write(root, CHECK_REPORT, check_report(&outcome).as_bytes())?;
    let (passed, gated) = outcome.gate();
    let all = outcome.rows.iter().filter(|r| r.pass).count();
    _ = writeln!(
        out,
        "Checked {} components: {all} pass; M0 gate {passed}/{gated}. Report: {CHECK_REPORT}.",
        outcome.rows.len()
    );
    let failures = outcome.failures();
    if failures.is_empty() {
        Ok(outcome)
    } else {
        Err(format!("these don't match the reference: {}", failures.join(", ")))
    }
}

/// The Menagerie checkout under `root`.
pub fn menagerie_path(root: &Path) -> PathBuf {
    root.join(".local/menagerie")
}

/// The archive path: the one given, else the default under `root`.
pub fn vcmx_path(root: &Path, given: Option<PathBuf>) -> PathBuf {
    given.unwrap_or_else(|| root.join(DEFAULT_VCMX))
}
