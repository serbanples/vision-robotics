//! The layout model: a port of miercuri's `import-vcmx.mjs` (see `PROVENANCE.md`), which wrote megatron's
//! `layout-manifest.json`. [`Layout::to_json`] gives that manifest's shape, and the tests check it equals the manifest
//! apart from two fields miercuri took from outside the archive (`source`, `inventory[].extractedCopyMatches`).
//!
//! The walk: the first `rSimWorld` node with child nodes is the scene root, and its `rSimResource` (component),
//! `rSimLink` and `rBaseNode` nodes are converted depth first, parents before children. A node's class is its own
//! `NodeClass`, or the shared one its `SharedNodeClass` names (where an id is defined twice, the last definition wins).
//! Values stay as data ([`Value`]); expressions are kept as text and never evaluated here.
//!
//! **Behaviours are kept as type, name and line only.** Their contents (scripts, signals, connection settings and the
//! network host names among them) never enter the layout, so they can't reach anything made from it.

use std::collections::HashMap;

use crate::js::{decode_uri_component, js_number};
use crate::rsc::{self, Record};
use crate::value::{Object, Value};
use crate::{Archive, VcmxError};

/// The node types converted into scene nodes.
const SCENE_TYPES: [&str; 3] = ["rSimResource", "rSimLink", "rBaseNode"];
/// The records that hold a node's variables, read by [`properties`] rather than [`fields`].
const VARIABLE_SCOPES: [&str; 2] = ["VariableSpace", "Properties"];

/// A station layout, read from an archive.
#[derive(Debug, Clone, PartialEq)]
pub struct Layout {
    /// The archive's SHA-256.
    pub sha256: String,
    /// Whether the archive was saved with its components' geometry packed in (`PackAndGo`).
    pub pack_and_go: bool,
    /// Every file in the archive.
    pub inventory: Vec<InventoryEntry>,
    /// `model.xml`, as text.
    pub metadata: String,
    /// Counts over the record tree.
    pub stats: Stats,
    /// The robots: components with a `RobotModelID`.
    pub robots: Vec<Robot>,
    /// The scene nodes, depth first.
    pub nodes: Vec<Node>,
    /// The custom materials in `materials.dat`.
    pub materials: Vec<Object>,
    /// The components whose meshes the archive references but doesn't hold.
    pub missing_components: Vec<MissingComponent>,
    /// The meshes the archive references but doesn't hold, once each.
    pub missing_geometry: Vec<MissingMesh>,
}

/// One file in the archive.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct InventoryEntry {
    /// Its name.
    pub name: String,
    /// Its size, decompressed.
    pub bytes: u64,
    /// Its SHA-256.
    pub sha256: String,
}

/// Counts over the layout's record tree.
#[derive(Debug, Clone, PartialEq)]
pub struct Stats {
    /// Every record, the root included.
    pub records: usize,
    /// Scene nodes that are components.
    pub components: usize,
    /// Scene nodes.
    pub nodes: usize,
    /// Distinct node class ids.
    pub node_classes: usize,
    /// `Feature` records anywhere in the tree.
    pub feature_definitions: usize,
    /// Those features by type.
    pub feature_types: Object,
    /// The scene nodes' behaviours by type.
    pub behaviours: Object,
    /// Geometry references the archive holds.
    pub embedded_meshes: usize,
    /// Geometry references to other components' files, which it doesn't.
    pub missing_unique_meshes: usize,
}

/// A scene node.
#[derive(Debug, Clone, PartialEq)]
pub struct Node {
    /// Its `Id`.
    pub id: Option<String>,
    /// Its parent node's id (none at the top).
    pub parent_id: Option<String>,
    /// The id of the component it belongs to (its own, for a component).
    pub component_id: Option<String>,
    /// Its type: `rSimResource`, `rSimLink` or `rBaseNode`.
    pub kind: Option<String>,
    /// Its `Name`.
    pub name: Option<String>,
    /// The line where its record header ends.
    pub line: u32,
    /// The catalog file the component came from, from its `OriginalUri`.
    pub source_component: Option<String>,
    /// The component's catalog id (`VCID`).
    pub vcid: Option<String>,
    /// Its `Location` matrix (16 numbers, column-major, mm), or an expression.
    pub location: Value,
    /// Its `Offset`.
    pub offset: Value,
    /// Its variables.
    pub properties: Object,
    /// Its node class's id: `null` with no class, `undefined` for a class without an id.
    pub node_class_id: Value,
    /// Its material.
    pub material: Option<String>,
    /// Its degree of freedom: `type`, its fields and `properties`.
    pub dof: Option<Object>,
    /// Its class's features, as trees: `type`, `line`, fields, `properties`, `children`.
    pub features: Vec<Object>,
    /// Its behaviours, by type, name and line only.
    pub behaviours: Vec<Behaviour>,
}

/// A behaviour, by type and name only: its contents are never read.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Behaviour {
    /// Its type, such as `rPythonScript`.
    pub kind: Option<String>,
    /// Its name.
    pub name: Option<String>,
    /// The line where its record header ends.
    pub line: u32,
}

/// A robot: a component with a `RobotModelID`, and its 6 rotational joints.
#[derive(Debug, Clone, PartialEq)]
pub struct Robot {
    /// The component's id.
    pub id: Option<String>,
    /// Its name.
    pub name: Option<String>,
    /// Its `RobotModelID`.
    pub model: Value,
    /// Its `Location`.
    pub location: Value,
    /// Its joints, base first.
    pub joints: Vec<Joint>,
}

/// A rotational joint.
#[derive(Debug, Clone, PartialEq)]
pub struct Joint {
    /// The joint node's id.
    pub id: Option<String>,
    /// The DOF's `Name`.
    pub name: Value,
    /// The saved joint value, degrees.
    pub value_deg: Value,
    /// The DOF's `AxisType`.
    pub axis_type: Value,
    /// The joint node's `Offset`.
    pub offset: Value,
    /// The lower limit, degrees.
    pub min: Value,
    /// The upper limit, degrees.
    pub max: Value,
}

/// A component whose meshes are referenced but missing.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct MissingComponent {
    /// Its catalog id.
    pub vcid: String,
    /// Its catalog file, if a component in the layout names it.
    pub file: Option<String>,
    /// The missing resources.
    pub resources: Vec<Option<String>>,
    /// The names of its instances.
    pub instances: Vec<Option<String>>,
}

/// A referenced mesh that the archive doesn't hold.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct MissingMesh {
    /// The reference, `vcid:<component>#<resource>`.
    pub uri: String,
    /// The component's catalog id.
    pub vcid: String,
    /// The resource.
    pub resource: Option<String>,
    /// The component's catalog file, if known.
    pub component_file: Option<String>,
}

impl Layout {
    /// Reads the layout from an archive: its `.rsc` model and `materials.dat`.
    pub fn read(archive: &Archive) -> Result<Layout, VcmxError> {
        let model = archive.model();
        let entry = model.name.as_str();
        let text = String::from_utf8_lossy(&model.bytes);
        let root = rsc::parse(&text).map_err(|error| VcmxError::Rsc { entry: entry.to_owned(), error })?;
        let not_layout = |why| VcmxError::NotALayout { entry: entry.to_owned(), why };

        let header = root.children.first().map(|r| r.key.as_str()).unwrap_or("");
        if !(header.starts_with("VCMD") && header.ends_with("COMPONENT")) {
            return Err(not_layout("doesn't start with a VCMD…COMPONENT header"));
        }

        let all: Vec<&Record> = root.walk().collect();
        let mut classes: HashMap<Option<&str>, &Record> = HashMap::new();
        for class in all.iter().filter(|r| r.key == "NodeClass") {
            classes.insert(class.value("Id"), class);
        }
        let world = all
            .iter()
            .find(|r| r.key == "Node" && r.first_value() == Some("rSimWorld") && r.children("Node").next().is_some())
            .ok_or_else(|| not_layout("has no scene root (an rSimWorld node with child nodes)"))?;

        let mut walk = Walk { entry, classes: &classes, nodes: Vec::new() };
        for node in scene_children(world) {
            walk.convert(node, None, None)?;
        }
        let nodes = walk.nodes;

        let mut first_line: HashMap<&str, u32> = HashMap::new();
        for node in &nodes {
            if let Some(id) = node.id.as_deref()
                && let Some(&first) = first_line.get(id)
            {
                return Err(VcmxError::DuplicateNodeId {
                    entry: entry.to_owned(),
                    id: id.to_owned(),
                    first,
                    line: node.line,
                });
            } else if let Some(id) = node.id.as_deref() {
                first_line.insert(id, node.line);
            }
        }

        let resources: Vec<&Node> = nodes.iter().filter(|n| n.kind.as_deref() == Some("rSimResource")).collect();
        let features: Vec<&Record> = all.iter().copied().filter(|r| r.key == "Feature").collect();
        let mut geom_refs: Vec<Option<&str>> = Vec::new();
        for uri in features.iter().filter(|f| f.first_value() == Some("rGeoFeature")).map(|f| f.value("Uri")) {
            if !geom_refs.contains(&uri) {
                geom_refs.push(uri);
            }
        }
        let missing_geometry: Vec<MissingMesh> = geom_refs
            .iter()
            .flatten()
            .filter_map(|uri| {
                let rest = uri.strip_prefix("vcid:")?;
                let mut parts = rest.split('#');
                let vcid = parts.next().unwrap_or("").to_owned();
                let resource = parts.next().map(str::to_owned);
                let component_file = resources
                    .iter()
                    .find(|n| n.vcid.as_deref() == Some(vcid.as_str()))
                    .and_then(|n| n.source_component.clone());
                Some(MissingMesh { uri: (*uri).to_owned(), vcid, resource, component_file })
            })
            .collect();
        let mut vcids: Vec<&str> = Vec::new();
        for mesh in &missing_geometry {
            if !vcids.contains(&mesh.vcid.as_str()) {
                vcids.push(&mesh.vcid);
            }
        }
        let missing_components = vcids
            .iter()
            .map(|&vcid| {
                let of_vcid = |n: &&&Node| n.vcid.as_deref() == Some(vcid);
                MissingComponent {
                    vcid: vcid.to_owned(),
                    file: resources.iter().find(of_vcid).and_then(|n| n.source_component.clone()),
                    resources: missing_geometry.iter().filter(|m| m.vcid == vcid).map(|m| m.resource.clone()).collect(),
                    instances: resources.iter().filter(of_vcid).map(|n| n.name.clone()).collect(),
                }
            })
            .collect();

        let materials_entry = archive.entry("materials.dat").ok_or(VcmxError::MissingEntry("materials.dat"))?;
        let materials_root = rsc::parse(&String::from_utf8_lossy(&materials_entry.bytes))
            .map_err(|error| VcmxError::Rsc { entry: "materials.dat".to_owned(), error })?;
        let materials = materials_root
            .child("Materials")
            .ok_or(VcmxError::NotALayout { entry: "materials.dat".to_owned(), why: "has no Materials record" })?
            .children("Material")
            .map(|m| fields(m, &[]))
            .collect();

        let mut robots = Vec::new();
        for robot in resources.iter().filter(|n| n.properties.get("RobotModelID").is_some_and(Value::truthy)) {
            let joints: Vec<Joint> = nodes
                .iter()
                // JavaScript's `n.componentId === robot.id`: with no id, only the robot itself has `undefined`.
                .filter(|n| n.component_id == robot.id && (robot.id.is_some() || std::ptr::eq(*n, *robot)))
                .filter_map(|n| {
                    let dof = n.dof.as_ref()?;
                    (dof.get("type").and_then(Value::as_str) == Some("Rotational")).then(|| Joint {
                        id: n.id.clone(),
                        name: dof.get_or_undefined("Name"),
                        value_deg: dof.get_or_undefined("JointValue"),
                        axis_type: dof.get_or_undefined("AxisType"),
                        offset: n.offset.clone(),
                        min: dof.get_or_undefined("MinLimit"),
                        max: dof.get_or_undefined("MaxLimit"),
                    })
                })
                .collect();
            if joints.len() != 6 {
                return Err(VcmxError::RobotJoints {
                    entry: entry.to_owned(),
                    name: robot.name.clone().unwrap_or_default(),
                    line: robot.line,
                    count: joints.len(),
                });
            }
            robots.push(Robot {
                id: robot.id.clone(),
                name: robot.name.clone(),
                model: robot.properties.get_or_undefined("RobotModelID"),
                location: robot.location.clone(),
                joints,
            });
        }

        let pack_and_go = all
            .iter()
            .find(|r| r.key == "Field" && r.value("Name") == Some("PackAndGo"))
            .ok_or_else(|| not_layout("has no PackAndGo field"))?
            .value("Value")
            == Some("true");
        let metadata =
            archive.entry("model.xml").map(|e| String::from_utf8_lossy(&e.bytes).into_owned()).unwrap_or_default();

        let stats = Stats {
            records: all.len(),
            components: resources.len(),
            nodes: nodes.len(),
            node_classes: classes.len(),
            feature_definitions: features.len(),
            feature_types: count_by(features.iter().map(|f| f.first_value())),
            behaviours: count_by(nodes.iter().flat_map(|n| &n.behaviours).map(|b| b.kind.as_deref())),
            embedded_meshes: geom_refs.iter().flatten().filter(|uri| archive.entry(uri).is_some()).count(),
            missing_unique_meshes: missing_geometry.len(),
        };
        let inventory = archive
            .entries()
            .iter()
            .map(|e| InventoryEntry { name: e.name.clone(), bytes: e.bytes.len() as u64, sha256: e.sha256.clone() })
            .collect();

        Ok(Layout {
            sha256: archive.sha256().to_owned(),
            pack_and_go,
            inventory,
            metadata,
            stats,
            robots,
            nodes,
            materials,
            missing_components,
            missing_geometry,
        })
    }

    /// The layout in the shape of megatron's `layout-manifest.json`, without `source` and
    /// `inventory[].extractedCopyMatches`, which miercuri took from outside the archive.
    pub fn to_json(&self) -> serde_json::Value {
        let mut o = Object::new();
        o.set("version", Value::Number(1.0));
        o.set("sha256", Value::String(self.sha256.clone()));
        o.set("packAndGo", Value::Bool(self.pack_and_go));
        o.set("units", Value::String("millimetres".to_owned()));
        o.set("matrixOrder", Value::String("column-major; translation at indices 12..14".to_owned()));
        o.set(
            "inventory",
            Value::List(
                self.inventory
                    .iter()
                    .map(|e| {
                        let mut i = Object::new();
                        i.set("name", Value::String(e.name.clone()));
                        i.set("bytes", Value::Number(e.bytes as f64));
                        i.set("sha256", Value::String(e.sha256.clone()));
                        Value::Object(i)
                    })
                    .collect(),
            ),
        );
        o.set("metadata", Value::String(self.metadata.clone()));
        let s = &self.stats;
        let mut stats = Object::new();
        for (key, n) in [
            ("records", s.records),
            ("components", s.components),
            ("nodes", s.nodes),
            ("nodeClasses", s.node_classes),
            ("featureDefinitions", s.feature_definitions),
        ] {
            stats.set(key, Value::Number(n as f64));
        }
        stats.set("featureTypes", Value::Object(s.feature_types.clone()));
        stats.set("behaviors", Value::Object(s.behaviours.clone()));
        stats.set("embeddedMeshes", Value::Number(s.embedded_meshes as f64));
        stats.set("missingUniqueMeshes", Value::Number(s.missing_unique_meshes as f64));
        o.set("stats", Value::Object(stats));
        o.set("robots", Value::List(self.robots.iter().map(Robot::to_value).collect()));
        o.set("nodes", Value::List(self.nodes.iter().map(Node::to_value).collect()));
        o.set("materials", Value::List(self.materials.iter().cloned().map(Value::Object).collect()));
        o.set(
            "missingComponents",
            Value::List(
                self.missing_components
                    .iter()
                    .map(|c| {
                        let mut m = Object::new();
                        m.set("vcid", Value::String(c.vcid.clone()));
                        m.set("file", Value::string_or_null(c.file.as_deref()));
                        m.set(
                            "resources",
                            Value::List(c.resources.iter().map(|r| Value::opt_string(r.as_deref())).collect()),
                        );
                        m.set(
                            "instances",
                            Value::List(c.instances.iter().map(|r| Value::opt_string(r.as_deref())).collect()),
                        );
                        Value::Object(m)
                    })
                    .collect(),
            ),
        );
        o.set(
            "missingGeometry",
            Value::List(
                self.missing_geometry
                    .iter()
                    .map(|g| {
                        let mut m = Object::new();
                        m.set("uri", Value::String(g.uri.clone()));
                        m.set("vcid", Value::String(g.vcid.clone()));
                        m.set("resource", Value::opt_string(g.resource.as_deref()));
                        m.set("componentFile", Value::string_or_null(g.component_file.as_deref()));
                        Value::Object(m)
                    })
                    .collect(),
            ),
        );
        o.to_json()
    }
}

impl Node {
    fn to_value(&self) -> Value {
        let s = |v: &Option<String>| Value::opt_string(v.as_deref());
        let mut o = Object::new();
        o.set("id", s(&self.id));
        // miercuri's `convert(n, parentId = null, componentId = null)`: a missing id passed down becomes `null`. Only
        // a component without an `Id` keeps `undefined`, set on itself.
        o.set("parentId", Value::string_or_null(self.parent_id.as_deref()));
        let own = self.kind.as_deref() == Some("rSimResource") && self.id.is_none();
        o.set("componentId", if own { Value::Undefined } else { Value::string_or_null(self.component_id.as_deref()) });
        o.set("type", s(&self.kind));
        o.set("name", s(&self.name));
        o.set("line", Value::Number(f64::from(self.line)));
        o.set("sourceComponent", Value::string_or_null(self.source_component.as_deref()));
        o.set("vcid", Value::string_or_null(self.vcid.as_deref()));
        o.set("location", self.location.clone());
        o.set("offset", self.offset.clone());
        o.set("properties", Value::Object(self.properties.clone()));
        o.set("nodeClassId", self.node_class_id.clone());
        o.set("material", Value::string_or_null(self.material.as_deref()));
        o.set("dof", self.dof.clone().map_or(Value::Null, Value::Object));
        o.set("features", Value::List(self.features.iter().cloned().map(Value::Object).collect()));
        o.set(
            "behaviors",
            Value::List(
                self.behaviours
                    .iter()
                    .map(|b| {
                        let mut m = Object::new();
                        m.set("type", Value::opt_string(b.kind.as_deref()));
                        m.set("name", Value::opt_string(b.name.as_deref()));
                        m.set("line", Value::Number(f64::from(b.line)));
                        Value::Object(m)
                    })
                    .collect(),
            ),
        );
        Value::Object(o)
    }
}

impl Robot {
    fn to_value(&self) -> Value {
        let mut o = Object::new();
        o.set("id", Value::opt_string(self.id.as_deref()));
        o.set("name", Value::opt_string(self.name.as_deref()));
        o.set("model", self.model.clone());
        o.set("location", self.location.clone());
        o.set("jointNodes", Value::List(self.joints.iter().map(|j| Value::opt_string(j.id.as_deref())).collect()));
        let joints = self
            .joints
            .iter()
            .map(|j| {
                let mut m = Object::new();
                m.set("id", Value::opt_string(j.id.as_deref()));
                m.set("name", j.name.clone());
                m.set("valueDeg", j.value_deg.clone());
                m.set("axisType", j.axis_type.clone());
                m.set("offset", j.offset.clone());
                m.set("min", j.min.clone());
                m.set("max", j.max.clone());
                Value::Object(m)
            })
            .collect();
        o.set("joints", Value::List(joints));
        Value::Object(o)
    }
}

/// Converts scene nodes, depth first.
struct Walk<'a> {
    entry: &'a str,
    classes: &'a HashMap<Option<&'a str>, &'a Record>,
    nodes: Vec<Node>,
}

impl Walk<'_> {
    fn convert(
        &mut self,
        n: &Record,
        parent_id: Option<String>,
        component_id: Option<String>,
    ) -> Result<(), VcmxError> {
        let id = n.value("Id").map(str::to_owned);
        let component_id = if n.first_value() == Some("rSimResource") { id.clone() } else { component_id };
        let class = n.child("NodeClass").or_else(|| self.classes.get(&n.value("SharedNodeClass")).copied());
        let source_component = match n.value("OriginalUri").filter(|u| !u.is_empty()) {
            None => None,
            Some(uri) => {
                let file = uri.rsplit('/').next().unwrap_or("").replace('+', " ");
                let decoded = decode_uri_component(&file)
                    .ok_or_else(|| VcmxError::BadUri { entry: self.entry.to_owned(), line: n.line })?;
                Some(decoded)
            }
        };
        let dof = n.child("Dof").map(|d| {
            let mut o = Object::new();
            o.set("type", Value::opt_string(d.first_value()));
            for (k, v) in fields(d, &[]).entries() {
                o.set(k, v.clone());
            }
            o.set("properties", Value::Object(properties(d)));
            o
        });
        let node = Node {
            id: id.clone(),
            parent_id,
            component_id: component_id.clone(),
            kind: n.first_value().map(str::to_owned),
            name: n.value("Name").map(str::to_owned),
            line: n.line,
            source_component,
            vcid: n.value("VCID").map(str::to_owned),
            location: data(n.child("Location")),
            offset: data(n.child("Offset")),
            properties: properties(n),
            node_class_id: class.map_or(Value::Null, |c| Value::opt_string(c.value("Id"))),
            material: class.unwrap_or(n).value("Material").or_else(|| n.value("Material")).map(str::to_owned),
            dof,
            features: class.map(|c| c.children("Feature").map(feature).collect()).unwrap_or_default(),
            behaviours: n
                .children("Functionality")
                .map(|f| Behaviour {
                    kind: f.first_value().map(str::to_owned),
                    name: f.value("Name").map(str::to_owned),
                    line: f.line,
                })
                .collect(),
        };
        self.nodes.push(node);
        for sub in scene_children(n) {
            self.convert(sub, id.clone(), component_id.clone())?;
        }
        Ok(())
    }
}

/// A node's child nodes that are scene nodes.
fn scene_children(n: &Record) -> impl Iterator<Item = &Record> {
    n.children("Node").filter(|c| c.first_value().is_some_and(|t| SCENE_TYPES.contains(&t)))
}

/// A token as data: a finite number where `Number()` gives one, otherwise the text (an empty string stays one).
fn scalar(token: &str) -> Value {
    if token.is_empty() {
        return Value::String(String::new());
    }
    let n = js_number(token);
    if n.is_finite() { Value::Number(n) } else { Value::String(token.to_owned()) }
}

fn expression(text: Value) -> Value {
    let mut o = Object::new();
    o.set("expression", text);
    Value::Object(o)
}

/// A record as data (`data()`): an `Expression` child as `{ expression }`, its values as a scalar or a list, else its
/// children as `[{ key, value }]`, else `null`.
fn data(record: Option<&Record>) -> Value {
    let Some(r) = record else { return Value::Null };
    if let Some(e) = r.child("Expression") {
        return expression(Value::String(e.first_value().unwrap_or("").to_owned()));
    }
    match r.values.as_slice() {
        [one] => scalar(one),
        [] if r.children.is_empty() => Value::Null,
        [] => Value::List(
            r.children
                .iter()
                .map(|c| {
                    let mut o = Object::new();
                    o.set("key", Value::String(c.key.clone()));
                    o.set("value", data(Some(c)));
                    Value::Object(o)
                })
                .collect(),
        ),
        many => Value::List(many.iter().map(|v| scalar(v)).collect()),
    }
}

/// A record's children as `{ key: data }`, leaving out the variable scopes and the keys in `omit`; a repeated key's
/// last value wins.
fn fields(node: &Record, omit: &[&str]) -> Object {
    let mut o = Object::new();
    for c in
        node.children.iter().filter(|c| !VARIABLE_SCOPES.contains(&c.key.as_str()) && !omit.contains(&c.key.as_str()))
    {
        o.set(c.key.clone(), data(Some(c)));
    }
    o
}

/// A record's variables (`properties()`): every named `Variable` in its `VariableSpace` and `Properties` blocks, as
/// `{ expression }` when its value has a block, else as a scalar or a list.
fn properties(node: &Record) -> Object {
    let mut o = Object::new();
    for scope in node.children.iter().filter(|c| VARIABLE_SCOPES.contains(&c.key.as_str())) {
        for item in scope.children("Variable") {
            let Some(name) = item.value("Name").filter(|n| !n.is_empty()) else { continue };
            let Some(val) = item.child("Value") else { continue };
            // In JavaScript, `result["__proto__"] = …` sets the object's prototype, so it never becomes a key.
            if name == "__proto__" {
                continue;
            }
            let value = if !val.children.is_empty() {
                expression(Value::string_or_null(val.value("Expression")))
            } else if let [one] = val.values.as_slice() {
                scalar(one)
            } else {
                Value::List(val.values.iter().map(|v| scalar(v)).collect())
            };
            o.set(name, value);
        }
    }
    o
}

/// A feature as a tree (`feature()`): `type` and `line`, its fields, then `properties` and `children`, each set over
/// any field of the same name, as the object literal's spread did.
fn feature(n: &Record) -> Object {
    let mut o = Object::new();
    o.set("type", Value::opt_string(n.first_value()));
    o.set("line", Value::Number(f64::from(n.line)));
    for (k, v) in fields(n, &["Feature"]).entries() {
        o.set(k, v.clone());
    }
    o.set("properties", Value::Object(properties(n)));
    o.set("children", Value::List(n.children("Feature").map(|f| Value::Object(feature(f))).collect()));
    o
}

/// Counts by key, as `countBy`: a missing key counts as `"undefined"`.
fn count_by<'a>(keys: impl Iterator<Item = Option<&'a str>>) -> Object {
    let mut o = Object::new();
    for key in keys {
        let key = key.unwrap_or("undefined");
        let n = o.get(key).and_then(Value::as_f64).unwrap_or(0.0);
        o.set(key, Value::Number(n + 1.0));
    }
    o
}
