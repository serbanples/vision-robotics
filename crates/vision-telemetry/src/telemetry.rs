//! The recording: sinks, time, decimation, and what each kind of data looks like in Rerun.

use std::collections::{HashMap, VecDeque};
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::time::Duration;

use rerun::blueprint::BlueprintActivation;
use rerun::sink::{FileSink, LogSink};
use rerun::{
    Asset3D, Boxes3D, Capsules3D, Color, LineStrips3D, Mesh3D, RecordingStream, RecordingStreamBuilder, Scalars,
    TextLog, Transform3D, TransformAxes3D,
};
use ur_kinematics::{DAffine3, DMat3, DQuat, DVec3, Joints, Kinematics};
use vision_station::{CollisionPair, Shape, ShapeSet, Station};
use vision_types::{ArmId, SessionTime, Source, SourceKind, Stamped, UnixTime};

use crate::visual::VisualModel;
use crate::{TelemetryError, blueprint, paths};

/// Robot transforms and plots are logged at most this often per arm and source: 50 Hz.
pub const DECIMATION: Duration = Duration::from_millis(20);
/// The TCP trail's length, in logged samples.
pub const TRAIL: usize = 200;
/// The gRPC server keeps at most this fraction of the machine's memory.
pub const MEMORY_FRACTION: f32 = 0.25;
/// Ghost meshes (commanded, planned, estimated) are drawn with this alpha.
pub const GHOST_ALPHA: f64 = 0.35;
/// Colliding shapes are redrawn in this colour.
pub const COLLISION_RED: [u8; 4] = [230, 40, 40, 160];

/// Where the gRPC server listens.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct GrpcConfig {
    /// The address to bind.
    pub bind: String,
    /// The port.
    pub port: u16,
}

impl Default for GrpcConfig {
    /// Local only, on Rerun's port: 127.0.0.1:9876.
    fn default() -> Self {
        Self { bind: "127.0.0.1".to_owned(), port: 9876 }
    }
}

/// Where telemetry goes.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TelemetryConfig {
    /// The session: the recording's id.
    pub session: String,
    /// The `.rrd` to write, if any.
    pub rrd: Option<PathBuf>,
    /// The gRPC server to serve, if any.
    pub grpc: Option<GrpcConfig>,
}

impl TelemetryConfig {
    /// The defaults: `runs/<session>/session.rrd` under `runs_dir`'s parent layout, and gRPC on 127.0.0.1:9876.
    pub fn new(session: &str, runs_dir: &Path) -> Self {
        Self {
            session: session.to_owned(),
            rrd: Some(runs_dir.join(session).join("session.rrd")),
            grpc: Some(GrpcConfig::default()),
        }
    }
}

/// The files the station is drawn from.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct StationAssets {
    /// The station's visual model (`assets/station/station.glb`), if any.
    pub glb: Option<PathBuf>,
    /// A Menagerie checkout (`.local/menagerie`).
    pub menagerie: PathBuf,
}

/// An event's level.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EventLevel {
    /// Something happened.
    Info,
    /// Something needs attention.
    Warn,
    /// Something failed.
    Error,
}

/// Whose event it is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EventScope<'a> {
    /// An arm's.
    Arm(&'a ArmId),
    /// The shield's, about an arm.
    Shield(&'a ArmId),
    /// The session's.
    Session,
}

struct Arm {
    id: String,
    kin: Kinematics,
    t_world_base: DAffine3,
    visual: Option<Arc<VisualModel>>,
}

#[derive(Default)]
struct Track {
    last: Option<(SessionTime, DVec3)>,
    drawn: bool,
    trail: VecDeque<[f32; 3]>,
}

/// The recording. Telemetry only receives data: it never opens a robot connection.
pub struct Telemetry {
    rec: RecordingStream,
    arms: Vec<Arm>,
    tracks: HashMap<(usize, Source), Track>,
    dropped: u64,
}

fn rerun_err(e: impl std::fmt::Display) -> TelemetryError {
    TelemetryError::rerun(e)
}

fn rotation(m: DMat3) -> rerun::Quaternion {
    let q = DQuat::from_mat3(&m).normalize().as_quat();
    rerun::Quaternion::from_xyzw(q.to_array())
}

fn transform(t: &DAffine3) -> Transform3D {
    Transform3D::from_translation_rotation(t.translation.as_vec3().to_array(), rotation(t.matrix3))
}

fn albedo(rgba: [f64; 4]) -> rerun::Rgba32 {
    let [r, g, b, a] = rgba.map(|v| (v.clamp(0.0, 1.0) * 255.0).round() as u8);
    rerun::Rgba32::from_unmultiplied_rgba(r, g, b, a)
}

fn obb_boxes(centre: DVec3, axes: DMat3, half: DVec3) -> Boxes3D {
    Boxes3D::from_centers_and_half_sizes([centre.as_vec3().to_array()], [half.as_vec3().to_array()])
        .with_quaternions([rotation(axes)])
}

fn set_time(rec: &RecordingStream, t_mono: SessionTime, t_wall: UnixTime) {
    rec.set_duration_secs("session_time", t_mono.as_duration().as_secs_f64());
    rec.set_timestamp_nanos_since_epoch("log_time", t_wall.0);
}

impl Telemetry {
    /// Starts the recording with its sinks, logs the station (static), and sends the blueprint. Nothing connects to a
    /// robot.
    pub fn start(
        cfg: &TelemetryConfig,
        station: &Station,
        assets: &StationAssets,
    ) -> Result<Telemetry, TelemetryError> {
        let mut sinks: Vec<Box<dyn LogSink>> = Vec::new();
        if let Some(path) = &cfg.rrd {
            if let Some(dir) = path.parent() {
                std::fs::create_dir_all(dir)
                    .map_err(|e| TelemetryError::Io { path: dir.to_owned(), why: e.to_string() })?;
            }
            sinks.push(Box::new(FileSink::new(path).map_err(rerun_err)?));
        }
        if let Some(g) = &cfg.grpc {
            let options = rerun::ServerOptions {
                memory_limit: rerun::MemoryLimit::from_fraction_of_total(MEMORY_FRACTION),
                ..Default::default()
            };
            sinks.push(Box::new(rerun::grpc_server::GrpcServerSink::new(&g.bind, g.port, options).map_err(rerun_err)?));
        }
        if sinks.is_empty() {
            return Err(TelemetryError::NoSink);
        }
        let rec = RecordingStreamBuilder::new("vision")
            .recording_id(cfg.session.clone())
            .set_sinks(sinks)
            .map_err(rerun_err)?;
        let mut models: HashMap<vision_types::ArmModel, Option<Arc<VisualModel>>> = HashMap::new();
        let mut arms = Vec::new();
        for (a, def) in station.arms().iter().zip(&station.def().arms) {
            let visual = match models.get(&def.model) {
                Some(v) => v.clone(),
                None => {
                    let v = VisualModel::load(def.model, &assets.menagerie)?.map(Arc::new);
                    models.insert(def.model, v.clone());
                    v
                }
            };
            arms.push(Arm { id: a.id.as_str().to_owned(), kin: a.kin, t_world_base: a.t_world_base, visual });
        }
        let t = Telemetry { rec, arms, tracks: HashMap::new(), dropped: 0 };
        t.log_station(station, assets)?;
        blueprint::blueprint(station.def())
            .send(&t.rec, BlueprintActivation { make_active: true, make_default: true })
            .map_err(rerun_err)?;
        Ok(t)
    }

    /// The underlying Rerun stream.
    pub fn recording(&self) -> &RecordingStream {
        &self.rec
    }

    /// Samples dropped because they were older than the last one logged for their arm and source.
    pub fn dropped(&self) -> u64 {
        self.dropped
    }

    /// Flushes every sink: the `.rrd` holds everything logged so far.
    pub fn flush(&self) -> Result<(), TelemetryError> {
        self.rec.flush_blocking().map_err(rerun_err)
    }

    fn log_station(&self, station: &Station, assets: &StationAssets) -> Result<(), TelemetryError> {
        let rec = &self.rec;
        if let Some(glb) = &assets.glb {
            let asset = Asset3D::from_file_path(glb)
                .map_err(|e| TelemetryError::Io { path: glb.clone(), why: e.to_string() })?;
            rec.log_static(paths::STATION, &asset).map_err(rerun_err)?;
        }
        let set = station.shape_set();
        let world_box = |id: &str| match station.shape_index(id).and_then(|i| set.shapes().get(i)) {
            Some(Shape::Box(o)) => Some(obb_boxes(o.centre, o.axes, o.half)),
            _ => None,
        };
        let def = station.def();
        for e in &def.equipment {
            for b in &e.boxes {
                if let Some(boxes) = world_box(b.id.as_str()) {
                    rec.log_static(paths::station_proxy(b.id.as_str()), &boxes.with_labels([b.name.as_str()]))
                        .map_err(rerun_err)?;
                }
            }
        }
        for o in &def.objects {
            for b in &o.boxes {
                if let Some(boxes) = world_box(b.id.as_str()) {
                    rec.log_static(paths::object(o.id.as_str(), b.id.as_str()), &boxes.with_labels([b.name.as_str()]))
                        .map_err(rerun_err)?;
                }
            }
        }
        for (arm, a) in self.arms.iter().zip(&def.arms) {
            rec.log_static(paths::arm(&arm.id), &transform(&arm.t_world_base)).map_err(rerun_err)?;
            for c in &a.link_capsules {
                let caps = Capsules3D::from_endpoints_and_radii(
                    [c.a.map(|v| v as f32)],
                    [c.b.map(|v| v as f32)],
                    [c.radius as f32],
                );
                rec.log_static(paths::proxy(&arm.id, c.frame.into(), c.id.as_str()), &caps).map_err(rerun_err)?;
            }
            for b in &a.attachments {
                let t = b.pose.to_affine();
                let half = DVec3::from_array(b.size) / 2.0;
                rec.log_static(paths::proxy(&arm.id, 6, b.id.as_str()), &obb_boxes(t.translation, t.matrix3, half))
                    .map_err(rerun_err)?;
            }
        }
        Ok(())
    }

    fn arm_index(&self, arm: &ArmId) -> Result<usize, TelemetryError> {
        self.arms
            .iter()
            .position(|a| a.id == arm.as_str())
            .ok_or_else(|| TelemetryError::UnknownArm(arm.as_str().to_owned()))
    }

    fn set_time(&self, t_mono: SessionTime, t_wall: UnixTime) {
        set_time(&self.rec, t_mono, t_wall);
    }

    /// Logs a joint sample on its source's paths: the body transforms, the TCP and its trail, and the joint plots.
    /// At most one sample per [`DECIMATION`] per arm and source is logged; a sample older than the last one logged is
    /// dropped. Returns whether it was logged.
    pub fn log_joints<S: SourceKind>(&mut self, sample: &Stamped<Joints, S>) -> Result<bool, TelemetryError> {
        let source = S::SOURCE;
        let index = self.arm_index(&sample.arm)?;
        let track = self.tracks.entry((index, source)).or_default();
        let mut speed = None;
        if let Some((last, _)) = track.last {
            if sample.t_mono < last {
                self.dropped += 1;
                return Ok(false);
            }
            if sample.t_mono.as_duration() - last.as_duration() < DECIMATION {
                return Ok(false);
            }
        }
        let arm = self.arms.get(index).ok_or_else(|| TelemetryError::UnknownArm(sample.arm.as_str().to_owned()))?;
        let id = arm.id.as_str();
        let rec = &self.rec;
        set_time(rec, sample.t_mono, sample.t_wall);
        let ghost = matches!(source, Source::Commanded | Source::Planned | Source::Estimated);
        if let Some(visual) = &arm.visual {
            if !track.drawn {
                for g in &visual.geoms {
                    let mut c = g.color;
                    if ghost {
                        c[3] = GHOST_ALPHA;
                    }
                    let m = &g.mesh;
                    let mesh = Mesh3D::new(m.positions.iter().copied())
                        .with_vertex_normals(m.normals.iter().copied())
                        .with_triangle_indices(m.triangles.iter().copied())
                        .with_albedo_factor(albedo(c));
                    let path = paths::geom(id, source, g.body, &g.name);
                    rec.log_static(path.as_str(), &transform(&g.t_body_geom)).map_err(rerun_err)?;
                    rec.log_static(path.as_str(), &mesh).map_err(rerun_err)?;
                }
                rec.log_static(paths::tcp(id, source), &TransformAxes3D::new(0.1)).map_err(rerun_err)?;
                track.drawn = true;
            }
            for (k, pose) in visual.body_poses(&arm.kin, &sample.value).iter().enumerate() {
                rec.log(paths::body(id, source, k), &transform(pose)).map_err(rerun_err)?;
            }
        } else if !track.drawn {
            rec.log_static(paths::tcp(id, source), &TransformAxes3D::new(0.1)).map_err(rerun_err)?;
            track.drawn = true;
        }
        let tcp = arm.kin.fk(&sample.value);
        rec.log(paths::tcp(id, source), &transform(&tcp)).map_err(rerun_err)?;
        track.trail.push_back(tcp.translation.as_vec3().to_array());
        while track.trail.len() > TRAIL {
            track.trail.pop_front();
        }
        rec.log(paths::tcp_trail(id, source), &LineStrips3D::new([track.trail.iter().copied().collect::<Vec<_>>()]))
            .map_err(rerun_err)?;
        if let Some((last, p)) = track.last {
            let dt = (sample.t_mono.as_duration() - last.as_duration()).as_secs_f64();
            if dt > 0.0 {
                speed = Some((tcp.translation - p).length() / dt);
            }
        }
        if let Some(v) = speed {
            rec.log(paths::tcp_speed(id, source), &Scalars::single(v)).map_err(rerun_err)?;
        }
        for (j, q) in sample.value.iter().enumerate() {
            rec.log(paths::joint(id, j, source), &Scalars::single(q.to_degrees())).map_err(rerun_err)?;
        }
        track.last = Some((sample.t_mono, tcp.translation));
        Ok(true)
    }

    /// Logs the collision state the check produced: each arm's DH frames at `joints` (which move its proxies), and the
    /// colliding pairs' shapes, redrawn red at [`paths::COLLISIONS`] in world coordinates (cleared when there are none).
    pub fn log_collisions(
        &self,
        joints: &[Joints],
        set: &ShapeSet,
        pairs: &[CollisionPair],
        t_mono: SessionTime,
        t_wall: UnixTime,
    ) -> Result<(), TelemetryError> {
        self.set_time(t_mono, t_wall);
        for (arm, q) in self.arms.iter().zip(joints) {
            for (k, f) in arm.kin.frames(q).iter().enumerate() {
                self.rec.log(paths::proxy_frame(&arm.id, k), &transform(f)).map_err(rerun_err)?;
            }
        }
        let mut seen: Vec<usize> = pairs.iter().flat_map(|p| [p.a, p.b]).collect();
        seen.sort_unstable();
        seen.dedup();
        let (mut a, mut b, mut r) = (Vec::new(), Vec::new(), Vec::new());
        let (mut centres, mut halves, mut rots) = (Vec::new(), Vec::new(), Vec::new());
        for i in seen {
            match set.shapes().get(i) {
                Some(Shape::Capsule(c)) => {
                    a.push(c.a.as_vec3().to_array());
                    b.push(c.b.as_vec3().to_array());
                    r.push(c.radius as f32);
                }
                Some(Shape::Box(o)) => {
                    centres.push(o.centre.as_vec3().to_array());
                    halves.push(o.half.as_vec3().to_array());
                    rots.push(rotation(o.axes));
                }
                None => {}
            }
        }
        let [cr, cg, cb, ca] = COLLISION_RED;
        let red = Color::from_unmultiplied_rgba(cr, cg, cb, ca);
        let n = (r.len(), centres.len());
        self.rec
            .log(paths::COLLISIONS, &Capsules3D::from_endpoints_and_radii(a, b, r).with_colors(vec![red; n.0]))
            .map_err(rerun_err)?;
        self.rec
            .log(
                paths::COLLISIONS,
                &Boxes3D::from_centers_and_half_sizes(centres, halves)
                    .with_quaternions(rots)
                    .with_colors(vec![red; n.1]),
            )
            .map_err(rerun_err)?;
        Ok(())
    }

    /// Logs the shield's workspace box for an arm, in its base frame (static).
    pub fn log_workspace(&self, arm: &ArmId, lo: [f64; 3], hi: [f64; 3]) -> Result<(), TelemetryError> {
        let index = self.arm_index(arm)?;
        let id = self.arms.get(index).map(|a| a.id.as_str()).unwrap_or_default();
        let (lo, hi) = (DVec3::from_array(lo), DVec3::from_array(hi));
        let boxes = Boxes3D::from_centers_and_half_sizes(
            [((lo + hi) / 2.0).as_vec3().to_array()],
            [((hi - lo) / 2.0).as_vec3().to_array()],
        );
        self.rec.log_static(paths::workspace(id), &boxes).map_err(rerun_err)
    }

    /// Logs a control loop's period, in microseconds.
    pub fn log_loop_period(
        &self,
        arm: &ArmId,
        us: f64,
        t_mono: SessionTime,
        t_wall: UnixTime,
    ) -> Result<(), TelemetryError> {
        let index = self.arm_index(arm)?;
        let id = self.arms.get(index).map(|a| a.id.as_str()).unwrap_or_default();
        self.set_time(t_mono, t_wall);
        self.rec.log(paths::loop_period(id), &Scalars::single(us)).map_err(rerun_err)
    }

    /// Logs an event, immediately (events are never decimated).
    pub fn log_event(
        &self,
        scope: EventScope<'_>,
        level: EventLevel,
        text: &str,
        t_mono: SessionTime,
        t_wall: UnixTime,
    ) -> Result<(), TelemetryError> {
        let path = match scope {
            EventScope::Arm(a) => {
                paths::arm_events(self.arms.get(self.arm_index(a)?).map(|x| x.id.as_str()).unwrap_or_default())
            }
            EventScope::Shield(a) => {
                paths::shield_events(self.arms.get(self.arm_index(a)?).map(|x| x.id.as_str()).unwrap_or_default())
            }
            EventScope::Session => paths::SESSION_EVENTS.to_owned(),
        };
        let level = match level {
            EventLevel::Info => rerun::TextLogLevel::INFO,
            EventLevel::Warn => rerun::TextLogLevel::WARN,
            EventLevel::Error => rerun::TextLogLevel::ERROR,
        };
        self.set_time(t_mono, t_wall);
        self.rec.log(path, &TextLog::new(text).with_level(level)).map_err(rerun_err)
    }
}
