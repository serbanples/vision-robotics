//! `cargo xtask jog-replay` (M0 step 17, §7): megatron's recorded jog sessions replayed through Vision's IK, tick by
//! tick, and compared.
//!
//! megatron's jog (`simulation/engine.ts`): a jog fixes its target to the tool pose; each tick moves the target along a
//! station axis and solves IK from the current joints; a solve that fails, or moves a joint over 3°, stops the jog. The
//! jog also stops when the last heartbeat is over 250 ms old or a tick's `elapsed` is over 100 ms or not positive.
//! Vision replays the same ticks and heartbeats with `Kinematics::ik_dls` and no 3° rule.

use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::fs;
use std::path::{Path, PathBuf};

use serde_json::Value;
use ur_kinematics::{DAffine3, DlsOptions, Joints};
use vision_station::Station;

/// The report.
pub const REPORT: &str = "docs/reports/jog-replay.md";
/// While both continue, the TCPs must agree within this (mm).
pub const AGREE_MM: f64 = 0.1;
/// Tick 0 must reproduce megatron's TCP within this (mm): the mapping and the tool, checked.
pub const START_MM: f64 = 1e-6;
/// megatron's input rule: the last heartbeat at most this old (ms)...
pub const HEARTBEAT_MS: f64 = 250.0;
/// ...and each tick's `elapsed` positive and at most this (ms).
pub const ELAPSED_MS: f64 = 100.0;
/// megatron refuses an IK answer that moves any joint more than this in one tick (degrees).
pub const MEGATRON_STEP_DEG: f64 = 3.0;
/// A joint this close to a limit (rad) counts as at it.
pub const AT_LIMIT: f64 = 1e-9;

/// A recorded session.
#[derive(Debug, Clone, PartialEq)]
pub struct Session {
    /// The file's stem.
    pub name: String,
    /// megatron's robot id.
    pub robot: String,
    /// Station axis: 0 = X, 1 = Y, 2 = Z.
    pub axis: usize,
    /// +1 or −1.
    pub direction: f64,
    /// mm/s.
    pub speed: f64,
    /// Heartbeat times (ms).
    pub heartbeats: Vec<f64>,
    /// The recorded ticks: record 0 is the state right after the command, at `now` = 0.
    pub ticks: Vec<Tick>,
}

/// One recorded tick.
#[derive(Debug, Clone, PartialEq)]
pub struct Tick {
    /// ms.
    pub now: f64,
    /// megatron's joints (degrees, VC convention).
    pub joints: [f64; 6],
    /// megatron's TCP in the station (mm).
    pub position: [f64; 3],
    /// Whether megatron was still jogging after this tick.
    pub jogging: bool,
}

fn num(v: &Value, what: &str) -> Result<f64, String> {
    v.as_f64().ok_or_else(|| format!("{what} is not a number"))
}

impl Session {
    /// Reads `assets/oracle/jog/<name>.json`. Heartbeats come every period given by the header's first entry, as many
    /// as `heartbeatCount`.
    pub fn read(path: &Path) -> Result<Session, String> {
        let text = fs::read_to_string(path).map_err(|e| format!("can't read {}: {e}", path.display()))?;
        let v: Value = serde_json::from_str(&text).map_err(|e| format!("{}: {e}", path.display()))?;
        let h = &v["header"];
        let c = &h["command"];
        let period = num(&h["heartbeats"][0], "the heartbeat period")?;
        let count = h["heartbeatCount"].as_u64().ok_or("no heartbeatCount")?;
        let mut ticks = Vec::new();
        for r in v["records"].as_array().into_iter().flatten() {
            let arr = |key: &str, n: usize| -> Result<Vec<f64>, String> {
                let a = r[key].as_array().ok_or_else(|| format!("a record has no {key}"))?;
                if a.len() != n {
                    return Err(format!("a record's {key} has {} values, not {n}", a.len()));
                }
                a.iter().map(|x| num(x, key)).collect()
            };
            let j = arr("joints", 6)?;
            let p = arr("position", 3)?;
            ticks.push(Tick {
                now: num(&r["now"], "now")?,
                joints: std::array::from_fn(|i| j.get(i).copied().unwrap_or(f64::NAN)),
                position: std::array::from_fn(|i| p.get(i).copied().unwrap_or(f64::NAN)),
                jogging: r["jogging"].as_bool().ok_or("a record has no jogging")?,
            });
        }
        Ok(Session {
            name: path.file_stem().map(|s| s.to_string_lossy().into_owned()).unwrap_or_default(),
            robot: c["robotId"].as_str().ok_or("no robotId")?.to_owned(),
            axis: c["axis"].as_u64().ok_or("no axis")? as usize,
            direction: num(&c["direction"], "direction")?,
            speed: num(&c["speed"], "speed")?,
            heartbeats: (1..=count).map(|i| period * i as f64).collect(),
            ticks,
        })
    }
}

/// Every session under `root/assets/oracle/jog/`, by name.
pub fn sessions(root: &Path) -> Result<Vec<Session>, String> {
    let dir = root.join("assets/oracle/jog");
    let mut paths: Vec<PathBuf> = fs::read_dir(&dir)
        .map_err(|e| format!("can't read {}: {e}", dir.display()))?
        .filter_map(|e| e.ok().map(|e| e.path()))
        .collect();
    paths.sort();
    paths.iter().map(|p| Session::read(p)).collect()
}

/// Why a jog stopped.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Stop {
    /// The input rule: a heartbeat gap or a bad `elapsed`.
    Input,
    /// The IK refused the tick.
    Ik,
}

/// Vision's state after each tick.
#[derive(Debug, Clone, PartialEq)]
pub struct Step {
    /// Joints (rad, DH).
    pub q: Joints,
    /// TCP in the station (mm).
    pub position: [f64; 3],
    /// Still jogging.
    pub jogging: bool,
    /// Largest joint change this tick (degrees).
    pub step_deg: f64,
    /// Why it stopped, on the tick it stopped.
    pub stop: Option<Stop>,
    /// On an IK stop: a joint of the last iterate at its limit.
    pub at_limit: bool,
}

/// The input rule at `now`, with the last heartbeat at `last` and the tick's `elapsed`: true to stop.
pub fn input_stops(now: f64, last: f64, elapsed: f64) -> bool {
    now - last > HEARTBEAT_MS || elapsed > ELAPSED_MS || elapsed <= 0.0
}

fn mm(t: &DAffine3) -> [f64; 3] {
    (t.translation * 1000.0).to_array()
}

/// Replays a session on arm `arm` of `station`: same ticks, same heartbeats, `ik_dls` for each tick's target.
pub fn replay(station: &Station, arm: usize, s: &Session) -> Result<Vec<Step>, String> {
    let a = station.arms().get(arm).ok_or_else(|| format!("no arm {arm}"))?;
    let first = s.ticks.first().ok_or_else(|| format!("{}: no records", s.name))?;
    let mut q: Joints = first.joints.map(f64::to_radians);
    let mut target = a.t_world_base * a.kin.fk(&q);
    let opts = DlsOptions {
        pos_tol: 2e-5,
        rot_tol: 1e-4,
        max_iters: 100,
        max_step: 0.25,
        limits: a.limits,
        ..DlsOptions::default()
    };
    let mut steps = vec![Step { q, position: mm(&target), jogging: true, step_deg: 0.0, stop: None, at_limit: false }];
    let mut jogging = true;
    let mut last_beat = 0.0;
    let mut prev = first.now;
    for t in s.ticks.iter().skip(1) {
        let elapsed = t.now - prev;
        prev = t.now;
        for b in s.heartbeats.iter().filter(|b| **b <= t.now) {
            last_beat = f64::max(last_beat, *b);
        }
        let mut step = Step {
            q,
            position: mm(&(a.t_world_base * a.kin.fk(&q))),
            jogging,
            step_deg: 0.0,
            stop: None,
            at_limit: false,
        };
        if jogging && input_stops(t.now, last_beat, elapsed) {
            jogging = false;
            step.jogging = false;
            step.stop = Some(Stop::Input);
        }
        if jogging {
            let mut next = target;
            let d = s.direction * s.speed * elapsed / 1000.0 / 1000.0;
            match s.axis {
                0 => next.translation.x += d,
                1 => next.translation.y += d,
                _ => next.translation.z += d,
            }
            let local = a.t_world_base.inverse() * next;
            match a.kin.ik_dls(&local, &q, &opts) {
                Ok(sol) => {
                    step.step_deg = sol.q.iter().zip(&q).fold(0.0f64, |m, (x, y)| m.max((x - y).abs().to_degrees()));
                    q = sol.q;
                    target = next;
                    step.q = q;
                    step.position = mm(&(a.t_world_base * a.kin.fk(&q)));
                }
                Err(ur_kinematics::IkError::NotConverged(sol)) => {
                    jogging = false;
                    step.jogging = false;
                    step.stop = Some(Stop::Ik);
                    step.at_limit = sol
                        .q
                        .iter()
                        .zip(a.limits.min.iter().zip(&a.limits.max))
                        .any(|(v, (lo, hi))| (v - lo).abs() <= AT_LIMIT || (hi - v).abs() <= AT_LIMIT);
                }
            }
        }
        steps.push(step);
    }
    Ok(steps)
}

/// How a stop that only one side makes is explained.
pub const THREE_DEGREES: &str = "megatron's 3° rule";
/// megatron's solver failing where Vision's converges with small steps.
pub const MEGATRON_GAVE_UP: &str = "megatron's solver gave up";
/// Vision's solver stopping with a joint at its limit.
pub const VISION_AT_LIMIT: &str = "Vision's solve ended at a joint limit";

/// One session compared.
#[derive(Debug, Clone, PartialEq)]
pub struct Compared {
    /// The session.
    pub name: String,
    /// Ticks recorded (after the command).
    pub ticks: usize,
    /// Ticks where both continue.
    pub both: usize,
    /// The largest TCP distance where both continue (mm).
    pub max_mm: f64,
    /// The tick-0 distance (mm).
    pub start_mm: f64,
    /// The tick megatron stopped on, if it did.
    pub megatron_stop: Option<usize>,
    /// The tick Vision stopped on, and why.
    pub vision_stop: Option<(usize, Stop)>,
    /// Why the two stop on different ticks, if a category explains it; `None` when they agree.
    pub explained: Option<&'static str>,
    /// Whether the comparison passes.
    pub ok: bool,
    /// What fails, if anything.
    pub problem: Option<String>,
}

fn dist(a: &[f64; 3], b: &[f64; 3]) -> f64 {
    a.iter().zip(b).map(|(x, y)| (x - y) * (x - y)).sum::<f64>().sqrt()
}

/// Compares Vision's replay with megatron's record.
pub fn compare(s: &Session, steps: &[Step]) -> Compared {
    let start_mm = match (s.ticks.first(), steps.first()) {
        (Some(t), Some(v)) => dist(&t.position, &v.position),
        _ => f64::NAN,
    };
    let megatron_stop = s.ticks.iter().position(|t| !t.jogging);
    let vision_stop =
        steps.iter().position(|v| !v.jogging).map(|k| (k, steps.get(k).and_then(|v| v.stop).unwrap_or(Stop::Ik)));
    let end = [megatron_stop, vision_stop.map(|v| v.0), Some(s.ticks.len().min(steps.len()))]
        .into_iter()
        .flatten()
        .min()
        .unwrap_or(0);
    let (mut both, mut max_mm) = (0, 0.0f64);
    for (t, v) in s.ticks.iter().zip(steps).take(end).skip(1) {
        both += 1;
        max_mm = max_mm.max(dist(&t.position, &v.position));
    }
    let mut problem = None;
    if start_mm.is_nan() || start_mm > START_MM {
        problem = Some(format!("tick 0 is {start_mm:e} mm from megatron's TCP"));
    } else if max_mm.is_nan() || max_mm > AGREE_MM {
        problem = Some(format!("the TCPs are {max_mm:.4} mm apart while both continue"));
    }
    let vision_tick = vision_stop.map(|v| v.0);
    let explained = if megatron_stop == vision_tick {
        None
    } else if let Some(m) = megatron_stop.filter(|m| vision_tick.is_none_or(|v| v > *m)) {
        // megatron stopped first, on tick m, where Vision went on.
        match steps.get(m) {
            Some(v) if v.step_deg > MEGATRON_STEP_DEG => Some(THREE_DEGREES),
            Some(_) if megatron_input(s, m) => {
                problem.get_or_insert_with(|| format!("megatron stopped on input at tick {m} and Vision didn't"));
                None
            }
            Some(_) => Some(MEGATRON_GAVE_UP),
            None => None,
        }
    } else if let Some((k, why)) = vision_stop {
        // Vision stopped first, on tick k.
        match (why, steps.get(k)) {
            (Stop::Ik, Some(v)) if v.at_limit => Some(VISION_AT_LIMIT),
            _ => {
                problem.get_or_insert_with(|| format!("Vision stopped ({why:?}) at tick {k} and megatron didn't"));
                None
            }
        }
    } else {
        None
    };
    Compared {
        name: s.name.clone(),
        ticks: s.ticks.len().saturating_sub(1),
        both,
        max_mm,
        start_mm,
        megatron_stop,
        vision_stop,
        explained,
        ok: problem.is_none(),
        problem,
    }
}

fn megatron_input(s: &Session, k: usize) -> bool {
    let (Some(t), Some(p)) = (s.ticks.get(k), k.checked_sub(1).and_then(|j| s.ticks.get(j))) else { return false };
    let last = s.heartbeats.iter().copied().filter(|b| *b <= t.now).fold(0.0, f64::max);
    input_stops(t.now, last, t.now - p.now)
}

/// Replays and compares every session; megatron's robot ids map to Vision's arms through `ids`.
pub fn run_all(
    station: &Station,
    sessions: &[Session],
    ids: &BTreeMap<String, String>,
) -> Result<Vec<(Compared, Vec<Step>)>, String> {
    sessions
        .iter()
        .map(|s| {
            let arm = ids
                .get(&s.robot)
                .and_then(|id| station.arms().iter().position(|a| a.id.as_str() == id))
                .ok_or_else(|| format!("{}: the robot {} is not in the station", s.name, s.robot))?;
            let steps = replay(station, arm, s)?;
            Ok((compare(s, &steps), steps))
        })
        .collect()
}

fn opt(v: Option<usize>) -> String {
    v.map_or_else(|| "—".to_owned(), |k| k.to_string())
}

/// The report, in Markdown.
pub fn report(rows: &[Compared]) -> String {
    let both: usize = rows.iter().map(|r| r.both).sum();
    let ticks: usize = rows.iter().map(|r| r.ticks).sum();
    let max = rows.iter().map(|r| r.max_mm).fold(0.0f64, f64::max);
    let start = rows.iter().map(|r| r.start_mm).fold(0.0f64, f64::max);
    let differ = rows.iter().filter(|r| r.megatron_stop != r.vision_stop.map(|v| v.0)).count();
    let failing = rows.iter().filter(|r| !r.ok).count();
    let mut out = format!(
        "# Jog replay: megatron's sessions through Vision's IK\n\n\
         Written by `cargo xtask jog-replay` ([M0 step 17](../milestones/M0-steps/17-demo-rrd.md), §7). Each of \
         megatron's {} recorded jog sessions is replayed with the same ticks and heartbeats; each tick's target is \
         solved with `Kinematics::ik_dls` (tolerances 0.02 mm and 1e-4 rad, megatron's) from the current joints, on \
         `config/station.toml`'s arm. Vision has no 3° rule.\n\n\
         - **Ticks:** {ticks}; both continue on {both}.\n\
         - **Largest TCP distance while both continue:** {max:.6} mm (bound {AGREE_MM} mm).\n\
         - **Largest tick-0 distance:** {start:.3e} mm (bound {START_MM:e} mm).\n\
         - **Sessions where the stop tick differs:** {differ}, each explained below.\n\
         - **Failing:** {failing}.\n\n\
         | Session | Ticks | Both continue | Max TCP distance (mm) | megatron stops | Vision stops | Why they differ |\n\
         |---|---:|---:|---:|---:|---:|---|\n",
        rows.len()
    );
    for r in rows {
        let vision = r.vision_stop.map_or_else(
            || "—".to_owned(),
            |(k, why)| format!("{k} ({})", if why == Stop::Input { "input" } else { "IK" }),
        );
        let why = match (&r.problem, r.explained) {
            (Some(p), _) => format!("**fails:** {p}"),
            (None, Some(e)) => e.to_owned(),
            (None, None) => String::new(),
        };
        _ = writeln!(
            out,
            "| `{}` | {} | {} | {:.6} | {} | {vision} | {why} |",
            r.name,
            r.ticks,
            r.both,
            r.max_mm,
            opt(r.megatron_stop)
        );
    }
    out
}

/// Replays every session, writes the report under `root`, and fails on anything unexplained.
pub fn run(root: &Path, vcmx: &Path, out: &mut String) -> Result<Vec<Compared>, String> {
    let (_, ids) = crate::compare::megatron_station(vcmx)?;
    let station = crate::compare::vision_station(root)?;
    let rows: Vec<Compared> = run_all(&station, &sessions(root)?, &ids)?.into_iter().map(|r| r.0).collect();
    let path = root.join(REPORT);
    crate::write_atomic(&path, report(&rows).as_bytes()).map_err(|e| format!("can't write {REPORT}: {e}"))?;
    let failing: Vec<&str> = rows.iter().filter(|r| !r.ok).map(|r| r.name.as_str()).collect();
    _ = writeln!(out, "Replayed {} sessions; {} failing. Report: {REPORT}.", rows.len(), failing.len());
    if failing.is_empty() { Ok(rows) } else { Err(format!("failing sessions: {}", failing.join(", "))) }
}
