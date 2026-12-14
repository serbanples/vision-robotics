//! Link proxies from Menagerie's collision geometry (decision 0004), and megatron's base-mount rule.
//!
//! Each Menagerie body `k` (`shoulder_link` = 1 … `wrist_3_link` = 6) is rigid in DH frame `k` of Menagerie's own DH
//! (`DhParams::UR5E_MENAGERIE`, `UR10E_MENAGERIE`). Its collision geoms are moved into that frame through the constant
//! offset, measured at fixed poses, and become `CapsuleDef`s in frame `k`. The station places them on its own (nominal)
//! DH frames, so they move with the arm as Vision models it.

use ur_kinematics::{DAffine3, DVec3, DhParams, Kinematics};
use vision_mjcf::{GeomType, Model};
use vision_types::{ArmModel, CapsuleDef, ShapeId, StationDef};

use crate::StationError;

/// Menagerie's bodies, in DH frame order 1 to 6, and the names their proxies' ids use.
pub const BODIES: [(&str, &str); 6] = [
    ("shoulder_link", "shoulder"),
    ("upper_arm_link", "upper-arm"),
    ("forearm_link", "forearm"),
    ("wrist_1_link", "wrist-1"),
    ("wrist_2_link", "wrist-2"),
    ("wrist_3_link", "wrist-3"),
];

/// A body must stay this rigid in its DH frame (m, and per element of the rotation) across the check's poses.
pub const RIGID: f64 = 1e-12;

/// megatron's base-mount tolerance: a box within this of the base point (m) holds the base (its 5 mm).
pub const BASE_MOUNT: f64 = 0.005;

/// The poses at which a body's offset from its DH frame is measured (rad).
pub const CHECK_POSES: [[f64; 6]; 8] = [
    [0.0; 6],
    [1.0, -1.2, 1.4, -0.6, 0.8, -2.0],
    [-2.5, 0.3, -1.9, 2.2, -0.4, 1.1],
    [0.7, 2.6, 0.2, -2.8, 3.0, -0.9],
    [-1.6, -2.1, 2.9, 0.5, -1.3, 2.7],
    [3.1, 0.9, -0.7, 1.8, 2.4, -3.0],
    [-0.2, -0.8, -2.6, -1.4, -2.9, 0.4],
    [2.2, 1.7, 1.1, 2.9, 0.1, 1.6],
];

/// The Menagerie DH for an arm model, and the model's file under a Menagerie checkout.
pub fn menagerie(model: ArmModel) -> Option<(DhParams, &'static str)> {
    match model {
        ArmModel::Ur5e => Some((DhParams::UR5E_MENAGERIE, "universal_robots_ur5e/ur5e.xml")),
        ArmModel::Ur10e => Some((DhParams::UR10E_MENAGERIE, "universal_robots_ur10e/ur10e.xml")),
        ArmModel::Ur5Cb3 => None,
    }
}

fn err(why: String) -> StationError {
    StationError::Proxies(why)
}

/// Body `name`'s pose in DH frame `k` of `dh`, checked to be the same at every [`CHECK_POSES`] pose.
fn offset(model: &Model, dh: DhParams, name: &str, k: usize) -> Result<DAffine3, StationError> {
    let body = model.body(name).ok_or_else(|| err(format!("the model `{}` has no body `{name}`", model.name)))?;
    let kin = Kinematics::new(dh);
    let mut first: Option<DAffine3> = None;
    for q in &CHECK_POSES {
        let poses = model.body_poses(q).map_err(|e| err(e.to_string()))?;
        let frame = kin.frames(q).get(k).copied().unwrap_or(DAffine3::IDENTITY);
        let pose = poses.get(body).copied().unwrap_or(DAffine3::IDENTITY);
        let t = frame.inverse() * pose;
        match first {
            None => first = Some(t),
            Some(f) => {
                let moved = (t.translation - f.translation).length();
                let turned = (t.matrix3 - f.matrix3).to_cols_array().iter().fold(0.0f64, |w, v| w.max(v.abs()));
                if !(moved <= RIGID && turned <= RIGID) {
                    return Err(err(format!(
                        "the body `{name}` of `{}` is not rigid in DH frame {k}: it moves {moved:e} m and turns \
                         {turned:e} between poses (at most {RIGID:e} is allowed)",
                        model.name
                    )));
                }
            }
        }
    }
    first.ok_or_else(|| err("no check poses".to_owned()))
}

/// Every Menagerie body's pose in its DH frame of `dh`: `base` in frame 0, then [`BODIES`] in frames 1 to 6. Each is
/// checked to be the same at every [`CHECK_POSES`] pose (within [`RIGID`]), so a body drawn or checked on DH frame `k`
/// times its offset sits where the model puts it. The link proxies and the visual meshes both use these.
pub fn body_offsets(model: &Model, dh: DhParams) -> Result<[DAffine3; 7], StationError> {
    let mut out = [DAffine3::IDENTITY; 7];
    for (k, name) in std::iter::once("base").chain(BODIES.iter().map(|b| b.0)).enumerate() {
        if let Some(slot) = out.get_mut(k) {
            *slot = offset(model, dh, name, k)?;
        }
    }
    Ok(out)
}

/// The arm `arm`'s link proxies from Menagerie's collision geoms: one capsule per geom, in DH frame `k` of its body.
/// A cylinder becomes the capsule on its axis with its radius, which contains it. Any other geom type is refused.
pub fn menagerie_capsules(model: &Model, dh: DhParams, arm: &str) -> Result<Vec<CapsuleDef>, StationError> {
    let offsets = body_offsets(model, dh)?;
    let mut out = Vec::new();
    for (k, (name, short)) in BODIES.iter().enumerate() {
        let frame = k + 1;
        let t = offsets.get(frame).copied().unwrap_or(DAffine3::IDENTITY);
        let body =
            model.body(name).and_then(|b| model.bodies.get(b)).ok_or_else(|| err(format!("no body `{name}`")))?;
        let geoms: Vec<_> = body.geoms.iter().filter(|g| g.collides()).collect();
        for (n, g) in geoms.iter().enumerate() {
            if !matches!(g.kind, GeomType::Capsule | GeomType::Cylinder) {
                return Err(err(format!(
                    "the collision geom at line {} of `{}` is a {:?}; only capsules and cylinders become link proxies",
                    g.line, model.name, g.kind
                )));
            }
            let (Some(&radius), Some(&half)) = (g.size.first(), g.size.get(1)) else {
                return Err(err(format!("the collision geom at line {} needs a radius and a half-length", g.line)));
            };
            let local = t * DAffine3::from_rotation_translation(g.quat, g.pos);
            let id = if geoms.len() == 1 { format!("{arm}-{short}") } else { format!("{arm}-{short}-{n}") };
            out.push(CapsuleDef {
                id: ShapeId(id),
                frame: frame as u8,
                a: local.transform_point3(DVec3::new(0.0, 0.0, -half)).to_array(),
                b: local.transform_point3(DVec3::new(0.0, 0.0, half)).to_array(),
                radius,
            });
        }
    }
    Ok(out)
}

/// megatron's base-mount rule: each arm's first capsule is excluded against every box (equipment or object) that
/// holds the arm's base point within [`BASE_MOUNT`], so an arm never collides with what it stands on.
pub fn base_mount_pairs(def: &StationDef) -> Vec<(ShapeId, ShapeId)> {
    let mut pairs = Vec::new();
    let boxes: Vec<_> = def
        .equipment
        .iter()
        .flat_map(|e| e.boxes.iter().map(move |b| (e.pose.to_affine() * b.pose.to_affine(), b)))
        .chain(
            def.objects.iter().flat_map(|o| o.boxes.iter().map(move |b| (o.pose.to_affine() * b.pose.to_affine(), b))),
        )
        .collect();
    for arm in &def.arms {
        let Some(first) = arm.link_capsules.first() else { continue };
        let base = DVec3::from(arm.t_world_base.translation);
        for (world, b) in &boxes {
            let local = world.inverse().transform_point3(base);
            if local.to_array().iter().zip(b.size).all(|(v, s)| v.abs() <= s / 2.0 + BASE_MOUNT) {
                pairs.push((first.id.clone(), b.id.clone()));
            }
        }
    }
    pairs
}

/// The omission a station with megatron's capsules carries, which [`use_menagerie`] replaces.
pub const MEGATRON_OMISSION: &str = "Link capsules are megatron's";

/// The omission [`use_menagerie`] adds.
pub const MENAGERIE_OMISSION: &str = "Link proxies are Menagerie's collision geoms (decision 0004) on the station's nominal \
     DH frames, so they sit slightly off Menagerie's own rounded model; its wrist 3 cylinder is the capsule that contains \
     it, and it gives the base no collision geom.";

/// Gives every arm of `def` Menagerie's link proxies (models read from the Menagerie checkout `menagerie_dir`),
/// recomputes the base-mount exclusions for them, replaces megatron's capsule omission, and validates the result.
pub fn use_menagerie(def: &mut StationDef, menagerie_dir: &std::path::Path) -> Result<(), StationError> {
    let mut models: Vec<(ArmModel, Model)> = Vec::new();
    for arm in &mut def.arms {
        let (dh, file) = menagerie(arm.model)
            .ok_or_else(|| err(format!("Menagerie has no model for the arm `{}` ({})", arm.id, arm.model)))?;
        if !models.iter().any(|(m, _)| *m == arm.model) {
            let path = menagerie_dir.join(file);
            if !path.is_file() {
                return Err(err(format!("{} is missing: run `cargo xtask assets fetch`", path.display())));
            }
            models.push((arm.model, Model::read(&path).map_err(|e| err(format!("{}: {e}", path.display())))?));
        }
        let model = models.iter().find(|(m, _)| *m == arm.model).map(|(_, m)| m);
        let model = model.ok_or_else(|| err("model not loaded".to_owned()))?;
        arm.link_capsules = menagerie_capsules(model, dh, arm.id.as_str())?;
    }
    def.excluded_pairs = base_mount_pairs(def);
    def.omissions.retain(|o| !o.starts_with(MEGATRON_OMISSION));
    def.omissions.push(MENAGERIE_OMISSION.to_owned());
    def.validate().map_err(StationError::Invalid)
}
