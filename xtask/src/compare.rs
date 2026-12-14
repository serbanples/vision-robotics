//! `cargo xtask station compare` (M0 step 14, decision 0004): the pairs megatron's link capsules find against the pairs
//! Vision's link proxies find, on the same station.
//!
//! - **At the saved poses** (every arm at home), every pair that only one side finds is listed with a category and the
//!   measurement behind it. A pair no category explains fails the comparison.
//! - **At every tick of the 93 jog sessions, and at seeded random poses,** the pairs are counted by kind and side.
//!
//! Pairs are compared by what collides, not by shape: an arm with itself, an arm with a static box, or two arms. The
//! two sides' link shapes differ, so a shape-by-shape comparison would mean nothing.

use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write as _;
use std::fs;
use std::path::Path;

use serde_json::Value;
use vision_station::{CollisionPair, Owner, Shape, ShapeSet, Station};
use vision_types::{Joints, StationDef};
use vision_vcmx::{Archive, Layout, StationOptions};

use crate::station::TOML;

/// The report.
pub const REPORT: &str = "docs/reports/link-proxies.md";
/// Random poses compared.
pub const RANDOM_POSES: usize = 1000;
/// Their seed.
pub const SEED: u64 = 0x5eed_0014;

/// What collides with what.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum Key {
    /// An arm with itself.
    SelfArm(usize),
    /// An arm with a static box (by its index, the same on both sides).
    ArmStatic(usize, usize),
    /// Two arms.
    ArmArm(usize, usize),
}

impl Key {
    fn kind(self) -> &'static str {
        match self {
            Key::SelfArm(_) => "arm with itself",
            Key::ArmStatic(..) => "arm with a static box",
            Key::ArmArm(..) => "arm with another arm",
        }
    }
}

/// Which side found a pair.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Side {
    /// megatron's link capsules only.
    Megatron,
    /// Vision's link proxies only.
    Vision,
}

/// A pair only one side finds at the saved poses.
#[derive(Debug, Clone, PartialEq)]
pub struct Row {
    /// What collides, in words.
    pub what: String,
    /// Who finds it.
    pub side: Side,
    /// Why, if a category explains it.
    pub category: Option<&'static str>,
    /// The measurements.
    pub detail: String,
}

/// The categories that explain a pair only one side finds.
pub const SELF_OVERLAP: &str = "megatron's capsules overlap by construction";
/// The base capsule reaching past the mount.
pub const BASE_REACH: &str = "megatron's base capsule reaches below the mount";

fn arm_of(s: &Station, i: usize) -> Option<usize> {
    match s.shapes().get(i)?.owner {
        Owner::Arm { arm, .. } => Some(arm),
        Owner::Static => None,
    }
}

fn key(s: &Station, p: &CollisionPair) -> Option<Key> {
    match (arm_of(s, p.a), arm_of(s, p.b)) {
        (Some(x), Some(y)) if x == y => Some(Key::SelfArm(x)),
        (Some(x), Some(y)) => Some(Key::ArmArm(x.min(y), x.max(y))),
        (Some(x), None) => Some(Key::ArmStatic(x, p.b)),
        (None, Some(y)) => Some(Key::ArmStatic(y, p.a)),
        (None, None) => None,
    }
}

fn keys(s: &Station, pairs: &[CollisionPair]) -> BTreeMap<Key, Vec<CollisionPair>> {
    let mut out: BTreeMap<Key, Vec<CollisionPair>> = BTreeMap::new();
    for p in pairs {
        if let Some(k) = key(s, p) {
            out.entry(k).or_default().push(*p);
        }
    }
    out
}

fn arm_shapes(s: &Station, arm: usize) -> Vec<usize> {
    (0..s.shapes().len()).filter(|&i| arm_of(s, i) == Some(arm)).collect()
}

fn mm(v: f64) -> String {
    format!("{:.1} mm", v * 1000.0)
}

/// The closest pair of `arm`'s own shapes that the rules compare, and its clearance.
fn closest_self(s: &Station, set: &ShapeSet, arm: usize) -> Option<(usize, usize, f64)> {
    let own = arm_shapes(s, arm);
    let mut best: Option<(usize, usize, f64)> = None;
    for (n, &i) in own.iter().enumerate() {
        for &j in own.get(n + 1..).unwrap_or_default() {
            if s.allowed(i, j)
                && let Some(c) = s.clearance(set, i, j)
                && best.is_none_or(|b| c < b.2)
            {
                best = Some((i, j, c));
            }
        }
    }
    best
}

/// The closest of `arm`'s shapes to static shape `b`, and its clearance.
fn closest_to(s: &Station, set: &ShapeSet, arm: usize, b: usize) -> Option<(usize, f64)> {
    arm_shapes(s, arm)
        .into_iter()
        .filter_map(|i| s.clearance(set, i, b).map(|c| (i, c)))
        .min_by(|x, y| x.1.total_cmp(&y.1))
}

fn name(s: &Station, i: usize) -> String {
    s.shapes().get(i).map_or_else(|| format!("#{i}"), |x| format!("`{}`", x.id))
}

/// Explains a pair only megatron finds, if a category does.
fn explain_megatron_only(
    m: &Station,
    mset: &ShapeSet,
    v: &Station,
    vset: &ShapeSet,
    key: Key,
    pairs: &[CollisionPair],
) -> (Option<&'static str>, String) {
    let list = pairs.iter().map(|p| format!("{} – {}", name(m, p.a), name(m, p.b))).collect::<Vec<_>>().join(", ");
    match key {
        Key::SelfArm(arm) => {
            let capsules = pairs.iter().all(|p| {
                [p.a, p.b]
                    .iter()
                    .all(|&i| matches!(m.shapes().get(i).map(|x| x.owner), Some(Owner::Arm { link: Some(_), .. })))
            });
            match closest_self(v, vset, arm) {
                Some((i, j, c)) if capsules && c > 0.0 => (
                    Some(SELF_OVERLAP),
                    format!(
                        "megatron: {list}. Vision: the closest pair the rules compare, {} – {}, is {} apart.",
                        name(v, i),
                        name(v, j),
                        mm(c)
                    ),
                ),
                _ => (None, format!("megatron: {list}.")),
            }
        }
        Key::ArmStatic(arm, b) => {
            let base_link = pairs.iter().all(|p| {
                [p.a, p.b]
                    .iter()
                    .any(|&i| matches!(m.shapes().get(i).map(|x| x.owner), Some(Owner::Arm { link: Some(0), .. })))
            });
            let base_z = m.arms().get(arm).map_or(f64::NAN, |a| a.t_world_base.translation.z);
            let top = match mset.shapes().get(b) {
                Some(Shape::Box(o)) => o.corners().iter().fold(f64::NEG_INFINITY, |t, c| t.max(c.z)),
                _ => f64::NAN,
            };
            let radius = match pairs.first().and_then(|p| [p.a, p.b].into_iter().find(|&i| arm_of(m, i).is_some())) {
                Some(i) => match mset.shapes().get(i) {
                    Some(Shape::Capsule(c)) => c.radius,
                    _ => f64::NAN,
                },
                None => f64::NAN,
            };
            match closest_to(v, vset, arm, b) {
                Some((i, c)) if base_link && c > 0.0 => (
                    Some(BASE_REACH),
                    format!(
                        "megatron: {list}; its link 0 ({} radius, from the mounting point) reaches {} below the mount, and \
                         the box's top is {} {} the mount. Vision: the closest shape, {}, is {} away.",
                        mm(radius),
                        mm(radius),
                        mm((top - base_z).abs()),
                        if top <= base_z { "below" } else { "above" },
                        name(v, i),
                        mm(c)
                    ),
                ),
                _ => (None, format!("megatron: {list}.")),
            }
        }
        Key::ArmArm(..) => (None, format!("megatron: {list}.")),
    }
}

fn describe(s: &Station, key: Key) -> String {
    let arm = |a: usize| s.arms().get(a).map_or_else(|| format!("arm {a}"), |x| format!("`{}`", x.id));
    match key {
        Key::SelfArm(a) => format!("{} with itself", arm(a)),
        Key::ArmStatic(a, b) => format!("{} with {}", arm(a), name(s, b)),
        Key::ArmArm(a, b) => format!("{} with {}", arm(a), arm(b)),
    }
}

/// The two stations must describe the same arms and statics, in the same order.
fn same_frame(m: &Station, v: &Station) -> Result<(), String> {
    let arms = |s: &Station| s.arms().iter().map(|a| a.id.0.clone()).collect::<Vec<_>>();
    let statics = |s: &Station| {
        s.shapes().iter().filter(|x| x.owner == Owner::Static).map(|x| x.id.0.clone()).collect::<Vec<_>>()
    };
    if arms(m) != arms(v) || statics(m) != statics(v) {
        return Err(format!(
            "{TOML} doesn't have the archive's arms and static boxes in the archive's order; re-import it"
        ));
    }
    Ok(())
}

/// The pairs only one side finds with every arm at home, each explained if a category does.
pub fn saved_poses(m: &Station, v: &Station) -> Result<Vec<Row>, String> {
    same_frame(m, v)?;
    let (mut mset, mut vset) = (m.shape_set(), v.shape_set());
    let (mk, vk) = (keys(m, &m.detect(&mut mset)), keys(v, &v.detect(&mut vset)));
    let mut rows = Vec::new();
    for (k, pairs) in &mk {
        if !vk.contains_key(k) {
            let (category, detail) = explain_megatron_only(m, &mset, v, &vset, *k, pairs);
            rows.push(Row { what: describe(m, *k), side: Side::Megatron, category, detail });
        }
    }
    for (k, pairs) in &vk {
        if !mk.contains_key(k) {
            let list =
                pairs.iter().map(|p| format!("{} – {}", name(v, p.a), name(v, p.b))).collect::<Vec<_>>().join(", ");
            rows.push(Row {
                what: describe(v, *k),
                side: Side::Vision,
                category: None,
                detail: format!("Vision: {list}."),
            });
        }
    }
    Ok(rows)
}

/// Pair counts by kind: [found by both, megatron only, Vision only].
pub type Counts = BTreeMap<&'static str, [usize; 3]>;

fn count(
    m: &Station,
    mset: &mut ShapeSet,
    v: &Station,
    vset: &mut ShapeSet,
    q: &[Joints],
    counts: &mut Counts,
) -> Result<(), String> {
    m.update(mset, q).map_err(|e| e.to_string())?;
    v.update(vset, q).map_err(|e| e.to_string())?;
    let mk: BTreeSet<Key> = keys(m, &m.detect(mset)).into_keys().collect();
    let vk: BTreeSet<Key> = keys(v, &v.detect(vset)).into_keys().collect();
    for k in mk.union(&vk) {
        let slot = match (mk.contains(k), vk.contains(k)) {
            (true, true) => 0,
            (true, false) => 1,
            _ => 2,
        };
        if let Some(c) = counts.entry(k.kind()).or_default().get_mut(slot) {
            *c += 1;
        }
    }
    Ok(())
}

fn splitmix(seed: &mut u64) -> f64 {
    *seed = seed.wrapping_add(0x9e37_79b9_7f4a_7c15);
    let mut z = *seed;
    z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
    ((z ^ (z >> 31)) >> 11) as f64 / (1u64 << 53) as f64
}

/// Counts over the jog sessions (`root/assets/oracle/jog/`, megatron's ids mapped by `ids`) and the random poses.
pub fn counts(
    m: &Station,
    v: &Station,
    root: &Path,
    ids: &BTreeMap<String, String>,
) -> Result<(Counts, Counts, usize), String> {
    let (mut mset, mut vset) = (m.shape_set(), v.shape_set());
    let (mut jog, mut random, mut ticks) = (Counts::new(), Counts::new(), 0);
    let dir = root.join("assets/oracle/jog");
    let mut names: Vec<_> = fs::read_dir(&dir)
        .map_err(|e| format!("can't read {}: {e}", dir.display()))?
        .filter_map(|e| e.ok().map(|e| e.path()))
        .collect();
    names.sort();
    for path in names {
        let text = fs::read_to_string(&path).map_err(|e| format!("can't read {}: {e}", path.display()))?;
        let session: Value = serde_json::from_str(&text).map_err(|e| format!("{}: {e}", path.display()))?;
        let robot = session["header"]["command"]["robotId"].as_str().unwrap_or_default();
        let arm = ids
            .get(robot)
            .and_then(|id| m.arms().iter().position(|a| a.id.as_str() == id))
            .ok_or_else(|| format!("{}: the robot {robot} is not in the station", path.display()))?;
        for r in session["records"].as_array().into_iter().flatten() {
            let mut q = m.home();
            if let Some(slot) = q.get_mut(arm) {
                for (v, d) in slot.iter_mut().zip(r["joints"].as_array().into_iter().flatten()) {
                    *v = d.as_f64().unwrap_or(f64::NAN).to_radians();
                }
            }
            count(m, &mut mset, v, &mut vset, &q, &mut jog)?;
            ticks += 1;
        }
    }
    let mut seed = SEED;
    for _ in 0..RANDOM_POSES {
        let q: Vec<Joints> = m
            .arms()
            .iter()
            .map(|_| std::array::from_fn(|_| (splitmix(&mut seed) * 2.0 - 1.0) * std::f64::consts::PI))
            .collect();
        count(m, &mut mset, v, &mut vset, &q, &mut random)?;
    }
    Ok((jog, random, ticks))
}

/// The report, in Markdown.
pub fn report(rows: &[Row], jog: &Counts, random: &Counts, ticks: usize) -> String {
    let unexplained = rows.iter().filter(|r| r.category.is_none()).count();
    let mut r = format!(
        "# Link proxies: megatron's capsules against Menagerie's\n\n\
         Written by `cargo xtask station compare` ([M0 step 14](../milestones/M0-steps/14-link-proxies.md), \
         [decision 0004](../decisions/0004-menagerie-link-proxies.md)). The same station twice: once with megatron's link \
         capsules (from the archive), once with `{TOML}`'s link proxies (Menagerie's collision geoms). Pairs are \
         compared by what collides: an arm with itself, an arm with a static box, or two arms.\n\n\
         ## At the saved poses\n\nEvery arm at home. {} pair(s) only one side finds; {unexplained} unexplained.\n\n\
         | What | Found by | Why | Measured |\n|---|---|---|---|\n",
        rows.len()
    );
    for row in rows {
        let side = match row.side {
            Side::Megatron => "megatron only",
            Side::Vision => "Vision only",
        };
        _ = writeln!(
            r,
            "| {} | {side} | {} | {} |",
            row.what,
            row.category.unwrap_or("**unexplained**"),
            row.detail.replace('|', "\\|")
        );
    }
    let table = |title: &str, counts: &Counts| {
        let mut t = format!("{title}\n\n| Kind | Both | megatron only | Vision only |\n|---|---:|---:|---:|\n");
        for (kind, [both, m, v]) in counts {
            _ = writeln!(t, "| {kind} | {both} | {m} | {v} |");
        }
        t
    };
    r += &format!(
        "\n## Over many poses\n\nCounts of what collides, summed over poses: not explained one by one.\n\n{}\n{}",
        table(
            &format!(
                "**Every tick of the jog sessions** ({ticks} ticks; the moving arm as recorded, the others at home):"
            ),
            jog
        ),
        table(
            &format!(
                "**{RANDOM_POSES} random poses** (every joint of every arm uniform in [−π, π], seed `{SEED:#x}`):"
            ),
            random
        )
    );
    r
}

/// megatron's station from the archive (its own link capsules), and the map from megatron's robot ids to Vision's.
pub fn megatron_station(vcmx: &Path) -> Result<(Station, BTreeMap<String, String>), String> {
    let archive = Archive::read(vcmx).map_err(|e| format!("can't read {}: {e}", vcmx.display()))?;
    let layout = Layout::read(&archive).map_err(|e| format!("can't read the layout: {e}"))?;
    let import =
        vision_vcmx::Station::build(&layout, &archive, &StationOptions::default()).map_err(|e| e.to_string())?;
    let converted = import.station.to_station_def().map_err(|e| e.to_string())?;
    let megatron = Station::new(&converted.def).map_err(|e| e.to_string())?;
    Ok((megatron, converted.ids))
}

/// Vision's station: `config/station.toml` under `root`.
pub fn vision_station(root: &Path) -> Result<Station, String> {
    let text = fs::read_to_string(root.join(TOML)).map_err(|e| format!("can't read {TOML}: {e}"))?;
    let def: StationDef = toml::from_str(&text).map_err(|e| format!("{TOML} doesn't parse: {e}"))?;
    Station::new(&def).map_err(|e| e.to_string())
}

/// Builds both stations, compares, writes the report under `root`, and fails if a pair at the saved poses is
/// unexplained.
pub fn run(root: &Path, vcmx: &Path, out: &mut String) -> Result<Vec<Row>, String> {
    let (megatron, ids) = megatron_station(vcmx)?;
    let converted_ids = ids;
    let vision = vision_station(root)?;
    let rows = saved_poses(&megatron, &vision)?;
    let (jog, random, ticks) = counts(&megatron, &vision, root, &converted_ids)?;
    let path = root.join(REPORT);
    if let Some(dir) = path.parent() {
        fs::create_dir_all(dir).map_err(|e| format!("can't create {}: {e}", dir.display()))?;
    }
    crate::write_atomic(&path, report(&rows, &jog, &random, ticks).as_bytes())
        .map_err(|e| format!("can't write {REPORT}: {e}"))?;
    let unexplained: Vec<&str> = rows.iter().filter(|r| r.category.is_none()).map(|r| r.what.as_str()).collect();
    _ = writeln!(
        out,
        "At the saved poses, {} pair(s) only one side finds, {} unexplained. Report: {REPORT}.",
        rows.len(),
        unexplained.len()
    );
    if unexplained.is_empty() {
        Ok(rows)
    } else {
        Err(format!("unexplained at the saved poses: {}", unexplained.join(", ")))
    }
}
