//! The station in Vision's form: a `vision_types::StationDef`, in SI units with Vision's ids (M0 step 12).
//!
//! - **Arms** follow decision 0003: each robot's chain is checked against its model's DH ([`check_chain`]) and
//!   refused outside the tolerance; the base is the VC base; joints map one to one; the VC flange is the DH flange
//!   turned a quarter turn, so megatron's tool boxes and TCP are re-expressed through that turn.
//! - **Link capsules** are megatron's: link `i` runs between chain frames `i` and `i + 1`'s origins, both fixed in DH
//!   frame `i`, so each is a constant segment there (until decision 0004).
//! - **Components** become `EquipmentDef`s and `ObjectDef`s, with their boxes in the component's frame.
//! - **Ids** come from names (`UR5e #4` → `ur5e-4`), which survive a re-import; [`Converted::ids`] maps megatron's ids
//!   to them.

use std::collections::{BTreeMap, HashMap, HashSet};

use ur_kinematics::{DAffine3, Kinematics};
use vision_types::{
    ArmDef, ArmId, ArmModel, BoxProxy, CapsuleDef, EquipmentDef, EquipmentId, MAX_ID_LEN, ObjectDef, ObjectId, Pose,
    ShapeId, StationDef, StationId, ToolDef,
};

use crate::VcmxError;
use crate::kinematics::{CHAIN_POSITION_MM, CHAIN_ROTATION_RAD, VcDhMapping, affine_m, check_chain, vc_frames};
use crate::station::{BoxKind, LINK_RADII_MM, Station, StationBox, StationComponent, StationRobot};
use crate::three::Matrix4;

/// The station's id in Vision.
pub const STATION_ID: &str = "recovered-five-arm";

/// The `RobotModelID`s Vision knows, and their models.
pub const ROBOT_MODELS: [(&str, ArmModel); 2] =
    [("Universal Robots|UR5e", ArmModel::Ur5e), ("Universal Robots|UR10e", ArmModel::Ur10e)];

/// The converted station, and how megatron's ids map to Vision's.
#[derive(Debug, Clone, PartialEq)]
pub struct Converted {
    /// The station definition. It passes `validate()`.
    pub def: StationDef,
    /// megatron's id → Vision's: robots (`84`), link capsules (`84:link:0`), tools (`tool:<node>`), boxes
    /// (`equipment:<node>:<n>`) and components (`component:<node>`).
    pub ids: BTreeMap<String, String>,
}

/// `UR5e #4` → `ur5e-4`: lowercase ASCII letters and digits, every other run of characters as one `-`.
pub fn slug(name: &str) -> String {
    let mut out = String::new();
    for c in name.chars() {
        if c.is_ascii_alphanumeric() {
            out.push(c.to_ascii_lowercase());
        } else if !out.ends_with('-') {
            out.push('-');
        }
    }
    out.trim_matches('-').to_owned()
}

/// Hands out unique ids: a slug if it is free, else the slug with the VC node id appended.
#[derive(Default)]
struct Ids {
    taken: HashSet<String>,
}

impl Ids {
    fn cut(id: &str) -> String {
        id.chars().take(MAX_ID_LEN).collect::<String>().trim_end_matches('-').to_owned()
    }

    /// A free id from `base` (a slug), falling back to `base-n<node>` and then a counter.
    fn take(&mut self, base: &str, node: &str) -> String {
        let base = if base.is_empty() { "unnamed".to_owned() } else { base.to_owned() };
        let mut candidates = vec![Self::cut(&base)];
        let suffix = format!("-n{}", slug(node));
        candidates.push(format!(
            "{}{suffix}",
            Self::cut(&base).chars().take(MAX_ID_LEN.saturating_sub(suffix.len())).collect::<String>()
        ));
        for candidate in candidates {
            if !candidate.is_empty() && self.taken.insert(candidate.clone()) {
                return candidate;
            }
        }
        let mut n = 2;
        loop {
            let tail = format!("-{n}");
            let candidate =
                format!("{}{tail}", Self::cut(&base).chars().take(MAX_ID_LEN - tail.len()).collect::<String>());
            if self.taken.insert(candidate.clone()) {
                return candidate;
            }
            n += 1;
        }
    }

    /// `id` itself, which must be free (ids built from an already unique id).
    fn exact(&mut self, id: String) -> String {
        let id = Self::cut(&id);
        if self.taken.insert(id.clone()) { id } else { self.take(&id, "") }
    }
}

fn err(why: String) -> VcmxError {
    VcmxError::Station(why)
}

/// A rigid transform as a `Pose`, refusing one that scales or shears.
fn pose(t: &DAffine3, what: &str) -> Result<Pose, VcmxError> {
    let m = t.matrix3;
    let gram = m.transpose() * m;
    let off = (gram - ur_kinematics::DMat3::IDENTITY).to_cols_array().iter().fold(0.0f64, |w, v| w.max(v.abs()));
    if !t.is_finite() || off > 1e-9 || m.determinant() < 0.0 {
        return Err(err(format!(
            "{what} is not a rigid transform (it scales, shears or mirrors), so it can't be a pose"
        )));
    }
    Ok(Pose::from_affine(t))
}

fn box_proxy(b: &StationBox, id: String, parent: &DAffine3) -> Result<BoxProxy, VcmxError> {
    let local = parent.inverse() * affine_m(&b.transform);
    Ok(BoxProxy {
        id: ShapeId(id),
        name: b.name.clone(),
        pose: pose(&local, &format!("the box {}", b.id))?,
        size: b.size.map(|s| s / 1000.0),
    })
}

fn model(robot: &StationRobot) -> Result<ArmModel, VcmxError> {
    ROBOT_MODELS.iter().find(|(id, _)| *id == robot.model).map(|(_, m)| *m).ok_or_else(|| {
        let known: Vec<&str> = ROBOT_MODELS.iter().map(|(id, _)| *id).collect();
        err(format!(
            "the robot `{}` has the RobotModelID `{}`, which Vision doesn't know (it knows {})",
            robot.name,
            robot.model,
            known.join(", ")
        ))
    })
}

impl Station {
    /// The station as a `vision_types::StationDef`, checked with `validate()`.
    pub fn to_station_def(&self) -> Result<Converted, VcmxError> {
        let mapping = VcDhMapping::UR;
        let mut ids = Ids::default();
        let mut map = BTreeMap::new();
        let mut arms = Vec::new();
        for robot in &self.robots {
            let model = model(robot)?;
            let agreement = check_chain(robot, &model.dh(), &mapping);
            if !agreement.within(CHAIN_POSITION_MM, CHAIN_ROTATION_RAD) {
                return Err(err(format!(
                    "the robot `{}`'s joint chain is not the {} kinematics: its flange is {:e} mm and {:e} rad away at \
                     joints {:?} (decision 0003 allows {CHAIN_POSITION_MM:e} mm and {CHAIN_ROTATION_RAD:e} rad)",
                    robot.name, model, agreement.position_mm, agreement.rotation_rad, agreement.position_at
                )));
            }
            let arm = ids.take(&slug(&robot.name), &robot.id);
            map.insert(robot.id.clone(), arm.clone());
            let t_world_base = affine_m(&robot.base) * mapping.base;
            let initial: [f64; 6] = std::array::from_fn(|i| robot.initial.get(i).copied().unwrap_or(f64::NAN));
            // Capsules: constant in DH frame i, so measured at any joint values; the saved ones are used.
            let dh_frames = Kinematics::new(model.dh()).frames(&mapping.joints_to_dh(&initial));
            let vc = vc_frames(robot, &initial);
            let origin = |m: &Matrix4| ur_kinematics::DVec3::new(m.0[12], m.0[13], m.0[14]) / 1000.0;
            let mut link_capsules = Vec::new();
            for (i, radius) in LINK_RADII_MM.iter().enumerate() {
                let (Some(frame), Some(a), Some(b)) = (dh_frames.get(i), vc.get(i), vc.get(i + 1)) else { continue };
                let to_frame = (t_world_base * *frame).inverse();
                let id = ids.exact(format!("{arm}-link-{i}"));
                map.insert(format!("{}:link:{i}", robot.id), id.clone());
                link_capsules.push(CapsuleDef {
                    id: ShapeId(id),
                    frame: i as u8,
                    a: to_frame.transform_point3(origin(a)).to_array(),
                    b: to_frame.transform_point3(origin(b)).to_array(),
                    radius: radius / 1000.0,
                });
            }
            let mut attachments = Vec::new();
            for b in &robot.attachments {
                let tool = b.name.rsplit(" / ").next().unwrap_or(&b.name);
                let id = ids.take(&format!("{arm}-{}", slug(tool)), &b.node_id);
                map.insert(b.id.clone(), id.clone());
                let in_dh = mapping.flange * affine_m(&b.transform);
                attachments.push(BoxProxy {
                    id: ShapeId(id),
                    name: b.name.clone(),
                    pose: pose(&in_dh, &format!("the tool box {}", b.id))?,
                    size: b.size.map(|s| s / 1000.0),
                });
            }
            arms.push(ArmDef {
                id: ArmId(arm),
                name: robot.name.clone(),
                model,
                t_world_base: pose(&t_world_base, &format!("the robot `{}`'s base", robot.name))?,
                home: mapping.joints_to_dh(&initial),
                tool: ToolDef { t_flange_tcp: Pose::from_affine(&mapping.flange), mass_kg: 0.0, cog_m: [0.0; 3] },
                link_capsules,
                attachments,
                limits: model.hardware_limits().into(),
            });
        }

        let mut by_component: HashMap<&str, Vec<&StationBox>> = HashMap::new();
        for b in &self.boxes {
            by_component.entry(b.component_id.as_str()).or_default().push(b);
        }
        let (mut equipment, mut objects) = (Vec::new(), Vec::new());
        for c in &self.components {
            let id = ids.take(&slug(&c.name), &c.id);
            map.insert(format!("component:{}", c.id), id.clone());
            let frame = affine_m(&c.transform);
            let mut boxes = Vec::new();
            for (n, b) in by_component.get(c.id.as_str()).into_iter().flatten().enumerate() {
                let box_id = ids.exact(format!("{id}-box-{n}"));
                map.insert(b.id.clone(), box_id.clone());
                boxes.push(box_proxy(b, box_id, &frame)?);
            }
            let kind = kind_name(c);
            let p = pose(&frame, &format!("the component `{}`", c.name))?;
            match c.kind {
                BoxKind::Equipment => {
                    equipment.push(EquipmentDef { id: EquipmentId(id), name: c.name.clone(), kind, pose: p, boxes })
                }
                BoxKind::Object => {
                    objects.push(ObjectDef { id: ObjectId(id), name: c.name.clone(), kind, pose: p, boxes })
                }
            }
        }

        let mut excluded_pairs = Vec::new();
        for (a, b) in &self.excluded_pairs {
            let (Some(a), Some(b)) = (map.get(a), map.get(b)) else {
                return Err(err(format!("the excluded pair ({a}, {b}) names a shape that wasn't converted")));
            };
            excluded_pairs.push((ShapeId(a.clone()), ShapeId(b.clone())));
        }
        let mut omissions = self.omissions.clone();
        omissions.push(
            "Tool masses and centres of gravity are not in the archive, so they are 0 until measured.".to_owned(),
        );
        omissions.push(
            "Link capsules are megatron's (segments between the VC joint origins) until decision 0004 chooses Menagerie's."
                .to_owned(),
        );
        let def = StationDef {
            id: StationId::from(STATION_ID),
            name: "Five-arm workcell".to_owned(),
            arms,
            equipment,
            objects,
            excluded_pairs,
            omissions,
        };
        if let Err(problems) = def.validate() {
            let list: Vec<String> = problems.iter().map(ToString::to_string).collect();
            return Err(err(format!("the converted station is not valid: {}", list.join("; "))));
        }
        Ok(Converted { def, ids: map })
    }
}

/// A component's kind: its catalog file without `.vcmx` (`Table A`), else its name.
fn kind_name(c: &StationComponent) -> String {
    c.file.as_deref().map_or_else(|| c.name.clone(), |f| f.strip_suffix(".vcmx").unwrap_or(f).to_owned())
}
