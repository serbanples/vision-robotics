//! `cargo xtask demo-rrd` (M0 step 17): a recording of the station made by Vision's own code. Every arm at its saved
//! pose, then megatron's jog sessions replayed through Vision's IK, one after another, as simulated data.

use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::path::Path;

use ur_kinematics::Joints;
use vision_telemetry::{EventLevel, EventScope, StationAssets, Telemetry, TelemetryConfig};
use vision_types::{ArmId, SessionId, SessionTime, Simulated, Stamped, UnixTime};

use crate::jog;

/// Where the demo goes by default (gitignored).
pub const OUT: &str = "runs/demo/station.rrd";
/// The demo's wall clock starts here, so the same inputs write the same recording: 2026-12-01T00:00:00Z.
pub const WALL_START_NS: i64 = 1_796_083_200_000_000_000;
/// The pause between sessions (ms).
pub const GAP_MS: f64 = 1000.0;

/// What the demo wrote.
#[derive(Debug, Clone, PartialEq)]
pub struct Demo {
    /// Sessions replayed.
    pub sessions: usize,
    /// Joint samples logged (before decimation).
    pub samples: usize,
    /// Collision states logged.
    pub collision_states: usize,
    /// The file's size (bytes).
    pub bytes: u64,
}

struct Clock {
    seq: BTreeMap<usize, u64>,
}

impl Clock {
    fn sample(&mut self, arm: &ArmId, index: usize, q: Joints, ms: f64) -> Stamped<Joints, Simulated> {
        let seq = self.seq.entry(index).or_default();
        *seq += 1;
        let ns = (ms * 1e6).round() as u64;
        Stamped {
            value: q,
            source: Simulated,
            arm: arm.clone(),
            seq: *seq - 1,
            t_mono: SessionTime(ns),
            t_wall: UnixTime(WALL_START_NS + ns as i64),
            session: SessionId::from("demo"),
        }
    }
}

fn times(ms: f64) -> (SessionTime, UnixTime) {
    let ns = (ms * 1e6).round() as u64;
    (SessionTime(ns), UnixTime(WALL_START_NS + ns as i64))
}

/// Writes the demo to `out_path`, from the station under `root` and the archive (for megatron's robot ids).
pub fn run(root: &Path, vcmx: &Path, out_path: &Path, out: &mut String) -> Result<Demo, String> {
    let (_, ids) = crate::compare::megatron_station(vcmx)?;
    let station = crate::compare::vision_station(root)?;
    let sessions = jog::sessions(root)?;
    let replays = jog::run_all(&station, &sessions, &ids)?;
    let cfg = TelemetryConfig { session: "demo".to_owned(), rrd: Some(out_path.to_owned()), grpc: None };
    let assets = StationAssets {
        glb: Some(root.join("assets/station/station.glb")),
        menagerie: crate::station::menagerie_path(root),
    };
    let e = |e: vision_telemetry::TelemetryError| e.to_string();
    let mut t = Telemetry::start(&cfg, &station, &assets).map_err(e)?;
    let home = station.home();
    let arms: Vec<ArmId> = station.arms().iter().map(|a| a.id.clone()).collect();
    let mut clock = Clock { seq: BTreeMap::new() };
    let mut set = station.shape_set();
    let mut demo = Demo { sessions: 0, samples: 0, collision_states: 0, bytes: 0 };
    let (m, w) = times(0.0);
    t.log_event(
        EventScope::Session,
        EventLevel::Info,
        "demo: the station, then megatron's jog sessions replayed through Vision's IK (simulated)",
        m,
        w,
    )
    .map_err(e)?;
    for (i, (arm, q)) in arms.iter().zip(&home).enumerate() {
        t.log_joints(&clock.sample(arm, i, *q, 0.0)).map_err(e)?;
        demo.samples += 1;
    }
    let mut start = GAP_MS;
    for (s, (_, steps)) in sessions.iter().zip(&replays) {
        let index = ids
            .get(&s.robot)
            .and_then(|id| arms.iter().position(|a| a.as_str() == id))
            .ok_or_else(|| format!("{}: the robot {} is not in the station", s.name, s.robot))?;
        let Some(arm) = arms.get(index) else { continue };
        let (m, w) = times(start);
        t.log_event(EventScope::Arm(arm), EventLevel::Info, &format!("jog `{}` starts", s.name), m, w).map_err(e)?;
        let mut last = 0.0;
        for (tick, step) in s.ticks.iter().zip(steps) {
            let ms = start + tick.now;
            last = tick.now;
            t.log_joints(&clock.sample(arm, index, step.q, ms)).map_err(e)?;
            demo.samples += 1;
            let mut q = home.clone();
            if let Some(slot) = q.get_mut(index) {
                *slot = step.q;
            }
            station.update(&mut set, &q).map_err(|x| x.to_string())?;
            let pairs = station.detect(&mut set);
            let (m, w) = times(ms);
            t.log_collisions(&q, &set, &pairs, m, w).map_err(e)?;
            demo.collision_states += 1;
            if let Some(why) = step.stop {
                let text = match why {
                    jog::Stop::Input => "jog stopped: input interrupted",
                    jog::Stop::Ik => "jog stopped: IK did not converge",
                };
                t.log_event(EventScope::Arm(arm), EventLevel::Warn, text, m, w).map_err(e)?;
            }
        }
        // Back to the saved pose before the next session.
        let back = start + last + GAP_MS / 2.0;
        if let Some(q) = home.get(index) {
            t.log_joints(&clock.sample(arm, index, *q, back)).map_err(e)?;
            demo.samples += 1;
        }
        let (m, w) = times(back);
        t.log_event(
            EventScope::Arm(arm),
            EventLevel::Info,
            &format!("jog `{}` done; back at the saved pose", s.name),
            m,
            w,
        )
        .map_err(e)?;
        start += last + GAP_MS;
        demo.sessions += 1;
    }
    t.flush().map_err(e)?;
    drop(t);
    demo.bytes = std::fs::metadata(out_path).map_err(|x| format!("can't read {}: {x}", out_path.display()))?.len();
    _ = writeln!(
        out,
        "Wrote {} ({:.1} MB): {} sessions, {} joint samples, {} collision states.",
        out_path.display(),
        demo.bytes as f64 / 1e6,
        demo.sessions,
        demo.samples,
        demo.collision_states
    );
    Ok(demo)
}
