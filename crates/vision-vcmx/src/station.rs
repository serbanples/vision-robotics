//! The station: a port of megatron's `parseManifest` checks and `createStation` (`station.ts`, see `PROVENANCE.md`),
//! in megatron's shape (millimetres, degrees, megatron's ids), plus Vision's split of the boxes into fixed equipment
//! and movable objects. Converting to `vision_types::StationDef` is `xtask station import`'s (M0 step 12).

use std::collections::{HashMap, HashSet};

use crate::expr::{JsValue, evaluate};
use crate::layout::Layout;
use crate::scene::{AXES, Diagnostics, Scene};
use crate::three::{Matrix4, Vector3};
use crate::value::{Object, Value};
use crate::{Archive, VcmxError};

/// What the import can be told.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct StationOptions {
    /// The catalog files whose boxes are movable objects rather than fixed equipment.
    pub object_components: Vec<String>,
}

impl Default for StationOptions {
    /// Cubes and stackable boxes are objects (M0 §5.6).
    fn default() -> StationOptions {
        StationOptions { object_components: vec!["Cube.vcmx".to_owned(), "Stackable Box.vcmx".to_owned()] }
    }
}

/// Whether a box is fixed equipment or a movable object.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BoxKind {
    /// Fixed: drawn in `station.glb`.
    Equipment,
    /// Movable: drawn from its box.
    Object,
}

/// A box: centre pose (column-major, mm) and full edge lengths (mm).
#[derive(Debug, Clone, PartialEq)]
pub struct StationBox {
    /// megatron's id: `equipment:<node>:<n>` or `tool:<node>`.
    pub id: String,
    /// The node's name (for a tool, `<robot> / <tool>`).
    pub name: String,
    /// The pose of the box's centre.
    pub transform: [f64; 16],
    /// Edge lengths along the pose's axes.
    pub size: [f64; 3],
    /// Equipment or object (tools are equipment).
    pub kind: BoxKind,
    /// The node it was taken from.
    pub node_id: String,
    /// The component that node belongs to.
    pub component_id: String,
    /// That node's component's catalog file.
    pub component_file: Option<String>,
}

/// A component of the station outside the robots: a table, a conveyor, a cube, a panel. Its boxes are the
/// [`Station::boxes`] with its `component_id`; it may have none (a floor label).
#[derive(Debug, Clone, PartialEq)]
pub struct StationComponent {
    /// The component node's id.
    pub id: String,
    /// Its name.
    pub name: String,
    /// Its catalog file, such as `Table A.vcmx`.
    pub file: Option<String>,
    /// Its frame in the world (mm, column-major).
    pub transform: [f64; 16],
    /// Equipment or object, by its catalog file.
    pub kind: BoxKind,
}

/// A joint of a robot's VC chain.
#[derive(Debug, Clone, PartialEq)]
pub struct StationJoint {
    /// The joint's fixed offset from the previous link (mm).
    pub offset: [f64; 16],
    /// The rotation axis: `X`, `Y` or `Z`.
    pub axis: char,
    /// The joint's sign.
    pub sign: f64,
    /// The lower limit (degrees).
    pub min: f64,
    /// The upper limit (degrees).
    pub max: f64,
}

/// A robot.
#[derive(Debug, Clone, PartialEq)]
pub struct StationRobot {
    /// The robot node's id.
    pub id: String,
    /// Its name.
    pub name: String,
    /// Its `RobotModelID`, as text.
    pub model: String,
    /// The base pose (mm).
    pub base: [f64; 16],
    /// The saved joint values (degrees).
    pub initial: Vec<f64>,
    /// Tools attached to the flange, as boxes in flange coordinates.
    pub attachments: Vec<StationBox>,
    /// The six joints.
    pub joints: Vec<StationJoint>,
}

/// The station, as megatron's `createStation` makes it, with boxes split into equipment and objects.
#[derive(Debug, Clone, PartialEq)]
pub struct Station {
    /// The robots.
    pub robots: Vec<StationRobot>,
    /// Every box outside the robots, in megatron's order.
    pub boxes: Vec<StationBox>,
    /// Every component outside the robots (and their tools), in layout order.
    pub components: Vec<StationComponent>,
    /// `(robot link 0, box)` pairs that touch by construction (a base mounted on a table).
    pub excluded_pairs: Vec<(String, String)>,
    /// What the station leaves out.
    pub omissions: Vec<String>,
    /// What the scene held, and what was skipped.
    pub diagnostics: Diagnostics,
}

/// The import's results: the station and what was drawn for it.
#[derive(Debug, Clone)]
pub struct Import {
    /// The station.
    pub station: Station,
    pub(crate) scene: Scene,
    /// For each box in `station.boxes`, the scene object it came from.
    pub(crate) box_objects: Vec<usize>,
}

/// megatron's link capsule radii (mm), link 1 to 6.
pub const LINK_RADII_MM: [f64; 6] = [82.0, 62.0, 62.0, 48.0, 48.0, 42.0];

const TO_MM: Matrix4 = Matrix4::scaling(1000.0, 1000.0, 1000.0);

fn station_err(why: impl Into<String>) -> VcmxError {
    VcmxError::Station(why.into())
}

/// `parseManifest`'s checks, on the layout.
fn check(layout: &Layout) -> Result<(), VcmxError> {
    let mut ids = HashSet::new();
    for n in &layout.nodes {
        let ok = n.id.as_ref().is_some_and(|id| ids.insert(id.clone()))
            && n.name.is_some()
            && n.component_id.is_some()
            && match &n.location {
                Value::Null | Value::Undefined => true,
                Value::List(items) => items.len() == 16 && items.iter().all(|v| v.as_f64().is_some_and(f64::is_finite)),
                _ => false,
            };
        if !ok {
            return Err(station_err(format!(
                "the scene node at line {} has no id, a repeated id, no name, no component or an invalid Location",
                n.line
            )));
        }
    }
    for r in &layout.robots {
        let finite16 = matches!(&r.location, Value::List(v) if v.len() == 16 && v.iter().all(|x| x.as_f64().is_some_and(f64::is_finite)));
        let ok = r.id.as_ref().is_some_and(|id| ids.contains(id))
            && r.name.is_some()
            && finite16
            && r.joints.len() == 6
            && r.joints.iter().all(|j| j.id.as_ref().is_some_and(|id| ids.contains(id)))
            && r.joints.iter().all(|j| j.value_deg.as_f64().is_some_and(f64::is_finite));
        if !ok {
            return Err(station_err(format!(
                "the robot `{}` lacks an id, a name, a finite Location, or 6 joints with finite saved values",
                r.name.as_deref().unwrap_or("?")
            )));
        }
    }
    Ok(())
}

fn numeric(value: &Value, props: &Object) -> Result<f64, VcmxError> {
    match evaluate(value, props) {
        Ok(JsValue::Number(n)) if n.is_finite() => Ok(n),
        _ => Err(station_err("Invalid joint property")),
    }
}

impl Station {
    /// Builds the station from a layout and its archive (for embedded meshes).
    pub fn build(layout: &Layout, archive: &Archive, options: &StationOptions) -> Result<Import, VcmxError> {
        check(layout)?;
        let scene = Scene::build(layout, archive).map_err(station_err)?;
        let index: HashMap<&str, usize> =
            layout.nodes.iter().enumerate().filter_map(|(i, n)| n.id.as_deref().map(|id| (id, i))).collect();
        let group = |id: &str| index.get(id).and_then(|&i| scene.groups.get(i).copied());
        let robot_ids: HashSet<&str> = layout.robots.iter().filter_map(|r| r.id.as_deref()).collect();

        // Each node's robot, if a robot is among its ancestors (itself included).
        let mut robot_by_node: HashMap<&str, &str> = HashMap::new();
        for n in &layout.nodes {
            let mut ancestor = n;
            let mut visited = HashSet::new();
            loop {
                let id = ancestor.id.as_deref().unwrap_or("");
                if !visited.insert(id) {
                    return Err(station_err("Cyclic station hierarchy"));
                }
                if robot_ids.contains(id) {
                    robot_by_node.insert(n.id.as_deref().unwrap_or(""), id);
                    break;
                }
                let Some(parent) = ancestor.parent_id.as_deref().filter(|p| !p.is_empty()) else { break };
                let Some(&p) = index.get(parent) else { return Err(station_err("Missing station parent")) };
                let Some(next) = layout.nodes.get(p) else { break };
                ancestor = next;
            }
        }
        let world = |id: &str| group(id).and_then(|g| scene.object(g)).map_or(Matrix4::IDENTITY, |o| o.world);

        let mut robots = Vec::new();
        for robot in &layout.robots {
            let rid = robot.id.as_deref().unwrap_or("");
            let rname = robot.name.clone().unwrap_or_default();
            let props =
                index.get(rid).and_then(|&i| layout.nodes.get(i)).map(|n| &n.properties).cloned().unwrap_or_default();
            let base = TO_MM.multiply(&world(rid));
            let flange_id = robot.joints.get(5).and_then(|j| j.id.as_deref()).unwrap_or("");
            let flange = TO_MM.multiply(&world(flange_id));
            let mut attachments = Vec::new();
            for tool in layout.nodes.iter().filter(|n| {
                n.id.is_some()
                    && n.id == n.component_id
                    && n.id.as_deref() != Some(rid)
                    && robot_by_node.get(n.id.as_deref().unwrap_or("")) == Some(&rid)
            }) {
                let tid = tool.id.as_deref().unwrap_or("");
                let bounds = group(tid).map(|g| scene.world_bounds(g)).unwrap_or_default();
                if bounds.is_empty() {
                    continue;
                }
                let s = bounds.size();
                let c = bounds.center();
                let size = [s.x * 1000.0, s.y * 1000.0, s.z * 1000.0];
                let center = Matrix4::translation(c.x * 1000.0, c.y * 1000.0, c.z * 1000.0);
                attachments.push(StationBox {
                    id: format!("tool:{tid}"),
                    name: format!("{rname} / {}", tool.name.as_deref().unwrap_or("")),
                    transform: flange.invert().multiply(&center).0,
                    size,
                    kind: BoxKind::Equipment,
                    node_id: tid.to_owned(),
                    component_id: tid.to_owned(),
                    component_file: tool.source_component.clone(),
                });
            }
            let mut joints = Vec::new();
            for (i, joint) in robot.joints.iter().enumerate() {
                let offset = match evaluate(&joint.offset, &props) {
                    Ok(JsValue::Matrix(m)) => m.0,
                    _ => return Err(station_err("Invalid joint offset")),
                };
                joints.push(StationJoint {
                    offset,
                    axis: AXES.get(i).copied().unwrap_or('Z'),
                    sign: numeric(&props.get_or_undefined(&format!("JointSign{}", i + 1)), &props)?,
                    min: numeric(&joint.min, &props)?,
                    max: numeric(&joint.max, &props)?,
                });
            }
            robots.push(StationRobot {
                id: rid.to_owned(),
                name: rname,
                model: JsValue::from_value(&robot.model).to_number_or_text(),
                base: base.0,
                initial: robot.joints.iter().map(|j| j.value_deg.as_f64().unwrap_or(f64::NAN)).collect(),
                attachments,
                joints,
            });
        }

        // One box per visible mesh that a non-robot node owns.
        let node_groups: HashSet<usize> = scene.groups.iter().copied().collect();
        let mut boxes = Vec::new();
        let mut box_objects = Vec::new();
        for (i, n) in layout.nodes.iter().enumerate() {
            let nid = n.id.as_deref().unwrap_or("");
            if robot_by_node.contains_key(nid) {
                continue;
            }
            let Some(g) = scene.groups.get(i).copied() else { continue };
            let component_file = n
                .component_id
                .as_deref()
                .and_then(|c| index.get(c))
                .and_then(|&c| layout.nodes.get(c))
                .and_then(|c| c.source_component.clone());
            let kind = if component_file.as_ref().is_some_and(|f| options.object_components.contains(f)) {
                BoxKind::Object
            } else {
                BoxKind::Equipment
            };
            for object in scene.traverse(g) {
                let Some(o) = scene.object(object) else { continue };
                let Some(mesh) = &o.mesh else { continue };
                if !o.visible || !owned_and_shown(&scene, object, g, &node_groups) {
                    continue;
                }
                let bounds = mesh.bounds;
                if bounds.is_empty() {
                    continue;
                }
                let size = bounds.size();
                if size.to_array().iter().any(|&v| v <= 0.0) {
                    continue;
                }
                let c = bounds.center();
                let transform = TO_MM.multiply(&o.world).multiply(&Matrix4::translation(c.x, c.y, c.z));
                let scale = Vector3::from_matrix_scale(&transform);
                let size = [size.x * scale.x, size.y * scale.y, size.z * scale.z];
                let transform = transform.scale(Vector3::new(1.0 / scale.x, 1.0 / scale.y, 1.0 / scale.z));
                boxes.push(StationBox {
                    id: format!("equipment:{nid}:{}", boxes.len()),
                    name: n.name.clone().unwrap_or_default(),
                    transform: transform.0,
                    size,
                    kind,
                    node_id: nid.to_owned(),
                    component_id: n.component_id.clone().unwrap_or_default(),
                    component_file: component_file.clone(),
                });
                box_objects.push(object);
            }
        }

        let kind_of = |file: &Option<String>| {
            if file.as_ref().is_some_and(|f| options.object_components.contains(f)) {
                BoxKind::Object
            } else {
                BoxKind::Equipment
            }
        };
        let components = layout
            .nodes
            .iter()
            .filter(|n| {
                n.id.is_some() && n.id == n.component_id && !robot_by_node.contains_key(n.id.as_deref().unwrap_or(""))
            })
            .map(|n| {
                let id = n.id.clone().unwrap_or_default();
                StationComponent {
                    transform: TO_MM.multiply(&world(&id)).0,
                    name: n.name.clone().unwrap_or_default(),
                    file: n.source_component.clone(),
                    kind: kind_of(&n.source_component),
                    id,
                }
            })
            .collect();

        let mut excluded_pairs = Vec::new();
        for robot in &robots {
            let base = Vector3::from_matrix_position(&Matrix4(robot.base));
            for b in &boxes {
                let local = base.apply_matrix4(&Matrix4(b.transform).invert()).to_array();
                if local.iter().zip(b.size).all(|(n, s)| n.abs() <= s / 2.0 + 5.0) {
                    excluded_pairs.push((format!("{}:link:0", robot.id), b.id.clone()));
                }
            }
        }
        let omissions = vec![
            format!("{} missing mesh resources use recovered surfaces or proxies.", layout.missing_geometry.len()),
            format!("{} unresolved component dependencies.", layout.missing_components.len()),
            format!("{} unsupported or unavailable visual features.", scene.diagnostics.skipped.len()),
            "Collision checks use conservative link capsules and equipment/tool boxes; gaps and false positives are possible."
                .to_owned(),
        ];
        let station =
            Station { robots, boxes, components, excluded_pairs, omissions, diagnostics: scene.diagnostics.clone() };
        Ok(Import { station, scene, box_objects })
    }

    /// The equipment boxes.
    pub fn equipment(&self) -> impl Iterator<Item = &StationBox> {
        self.boxes.iter().filter(|b| b.kind == BoxKind::Equipment)
    }

    /// The object boxes.
    pub fn objects(&self) -> impl Iterator<Item = &StationBox> {
        self.boxes.iter().filter(|b| b.kind == BoxKind::Object)
    }

    /// The station in the shape of megatron's `station.v1.json`'s `station`, equipment and objects merged in order.
    pub fn to_json(&self) -> serde_json::Value {
        use serde_json::json;
        let b = |b: &StationBox| json!({"id": b.id, "name": b.name, "transform": b.transform, "size": b.size});
        json!({
            "id": "recovered-five-arm",
            "name": "Five-arm workcell",
            "robots": self.robots.iter().map(|r| json!({
                "id": r.id, "name": r.name, "base": r.base, "initial": r.initial,
                "tool": Matrix4::IDENTITY.0, "controlPoint": "Flange", "linkRadii": LINK_RADII_MM.map(|r| r as u32),
                "attachments": r.attachments.iter().map(b).collect::<Vec<_>>(),
                "joints": r.joints.iter().map(|j| json!({
                    "offset": j.offset, "axis": j.axis.to_string(), "sign": j.sign, "min": j.min, "max": j.max,
                })).collect::<Vec<_>>(),
            })).collect::<Vec<_>>(),
            "equipment": self.boxes.iter().map(b).collect::<Vec<_>>(),
            "excludedPairs": self.excluded_pairs.iter().map(|(a, c)| json!([a, c])).collect::<Vec<_>>(),
            "omissions": self.omissions,
        })
    }
}

/// Whether a mesh belongs to `group` itself (no other node's group between them), with every object between them
/// shown, and every group above `group` shown, as megatron checks. `group`'s own visibility is not checked.
fn owned_and_shown(scene: &Scene, object: usize, group: usize, node_groups: &HashSet<usize>) -> bool {
    let mut parent = scene.object(object).and_then(|o| o.parent);
    while let Some(p) = parent.filter(|&p| p != group) {
        let Some(o) = scene.object(p) else { return false };
        if node_groups.contains(&p) || !o.visible {
            return false;
        }
        parent = o.parent;
    }
    let mut ancestor = scene.object(group).and_then(|o| o.parent);
    while let Some(a) = ancestor {
        let Some(o) = scene.object(a) else { return false };
        if !o.visible {
            return false;
        }
        ancestor = o.parent;
    }
    true
}
