//! The scene: a port of megatron's `buildRecoveredScene` (`recovered-scene.js`, see `PROVENANCE.md`) as a small
//! three.js-like object tree. Node groups keep the matrix they are given. Feature groups, meshes and stand-in boxes
//! carry a position, quaternion and scale, as three.js objects do, and their matrix is composed from them. Only what
//! the station needs is built: robot link spheres and the rods between links never reach the station.

use crate::Archive;
use crate::expr::{JsValue, evaluate};
use crate::geometry::{Geometry, read_tds};
use crate::layout::{Layout, Node};
use crate::three::{Box3, Matrix4, Quaternion, Vector3, deg_to_rad};
use crate::value::{Object, Value};

/// The catalog components whose meshes are missing, which megatron draws as stand-in boxes.
const PROXY_FILES: [&str; 7] =
    ["UR5e.vcmx", "UR10e.vcmx", "Table A.vcmx", "Conveyor.vcmx", "Block Geo.vcmx", "RG2.vcmx", "RG6.vcmx"];
/// The joint axes of a UR arm in VC's chain, from the UR component's `CalcMatrixFromJointValues`.
pub(crate) const AXES: [char; 6] = ['Z', 'Y', 'Y', 'Y', 'X', 'Z'];

/// How an object's local matrix is held.
#[derive(Debug, Clone, Copy)]
pub(crate) enum Local {
    /// `matrixAutoUpdate = false`: the matrix as given.
    Fixed(Matrix4),
    /// `matrixAutoUpdate = true`: composed from position, quaternion and scale.
    Trs(Vector3, Quaternion, Vector3),
}

impl Local {
    const IDENTITY: Local = Local::Trs(Vector3::new(0.0, 0.0, 0.0), Quaternion::IDENTITY, Vector3::new(1.0, 1.0, 1.0));

    fn matrix(&self) -> Matrix4 {
        match *self {
            Local::Fixed(m) => m,
            Local::Trs(p, q, s) => Matrix4::compose(p, q, s),
        }
    }
}

/// A mesh: its geometry, its bounding box and its colour.
#[derive(Debug, Clone)]
pub(crate) struct Mesh {
    pub geometry: Geometry,
    pub bounds: Box3,
    pub color: String,
}

/// An object in the tree.
#[derive(Debug, Clone)]
pub(crate) struct Obj {
    pub parent: Option<usize>,
    pub children: Vec<usize>,
    pub local: Local,
    pub visible: bool,
    pub world: Matrix4,
    pub mesh: Option<Mesh>,
}

/// A feature or node transform that couldn't be built, with its line.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Skipped {
    /// The line in the layout file.
    pub line: u32,
    /// Why, as a phrase.
    pub reason: String,
}

/// What the scene contains, as megatron counts it.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct Diagnostics {
    /// Primitive meshes (box, cylinder, cone, sphere).
    pub primitives: usize,
    /// 3DS meshes loaded from the archive.
    pub embedded_meshes: usize,
    /// Catalog components drawn as stand-in boxes.
    pub proxies: usize,
    /// Everything skipped, in the order met.
    pub skipped: Vec<Skipped>,
}

/// The built scene.
#[derive(Debug, Clone)]
pub(crate) struct Scene {
    pub objects: Vec<Obj>,
    /// Each layout node's group.
    pub groups: Vec<usize>,
    pub diagnostics: Diagnostics,
}

pub(crate) const ROOT: usize = 0;

fn line_of(f: &Object) -> u32 {
    f.get("line").and_then(Value::as_f64).map_or(0, |l| l as u32)
}

/// `new Matrix4().fromArray(list)`: missing or non-numeric entries become NaN.
pub(crate) fn from_array(v: &Value) -> Matrix4 {
    let mut m = [f64::NAN; 16];
    if let Value::List(items) = v {
        for (slot, item) in m.iter_mut().zip(items) {
            *slot = JsValue::from_value(item).to_number();
        }
    }
    Matrix4(m)
}

/// megatron's palette, then a `#rrggbb` name, then its default grey.
pub(crate) fn color(name: &str) -> String {
    const PALETTE: [(&str, &str); 10] = [
        ("white", "#e8e9e6"),
        ("red", "#db3c35"),
        ("green", "#52ad68"),
        ("blue", "#3c88b5"),
        ("black", "#283139"),
        ("rubber", "#34434a"),
        ("aluminium", "#a8b6bc"),
        ("chrome", "#c6d0d4"),
        ("OnRobotBlue", "#589ec2"),
        ("Chocolate", "#735343"),
    ];
    if let Some((_, hex)) = PALETTE.iter().find(|(n, _)| *n == name) {
        return (*hex).to_owned();
    }
    let hex = name.len() == 7 && name.starts_with('#') && name.bytes().skip(1).all(|b| b.is_ascii_hexdigit());
    if hex { name.to_owned() } else { "#a9bdc6".to_owned() }
}

impl Scene {
    fn add(&mut self, parent: usize, local: Local, mesh: Option<Mesh>) -> usize {
        let id = self.objects.len();
        self.objects.push(Obj {
            parent: Some(parent),
            children: Vec::new(),
            local,
            visible: true,
            world: Matrix4::IDENTITY,
            mesh,
        });
        if let Some(p) = self.objects.get_mut(parent) {
            p.children.push(id);
        }
        id
    }

    fn issue(&mut self, line: u32, reason: impl Into<String>) {
        self.diagnostics.skipped.push(Skipped { line, reason: reason.into() });
    }

    fn mesh(&mut self, parent: usize, geometry: Geometry, color_name: &str, local: Local) -> usize {
        let bounds = geometry.bounding_box();
        self.add(parent, local, Some(Mesh { geometry, bounds, color: color(color_name) }))
    }

    /// megatron's `box(parent, x, y, z, px, py, pz, color)`: a centred box mesh at a position.
    #[allow(clippy::too_many_arguments)]
    fn stand_in(&mut self, parent: usize, size: [f64; 3], at: [f64; 3], color_name: &str) {
        let [x, y, z] = size;
        let [px, py, pz] = at;
        let local = Local::Trs(Vector3::new(px, py, pz), Quaternion::IDENTITY, Vector3::new(1.0, 1.0, 1.0));
        self.mesh(parent, Geometry::cuboid(x, y, z), color_name, local);
    }

    /// `object.applyMatrix4(m)` for an auto-updating object: compose, premultiply, decompose.
    fn apply_matrix4(&mut self, id: usize, m: &Matrix4) {
        if let Some(o) = self.objects.get_mut(id) {
            let (p, q, s) = o.local.matrix().premultiply(m).decompose();
            o.local = Local::Trs(p, q, s);
        }
    }

    /// `updateMatrixWorld(true)` from the root.
    pub fn update_world(&mut self) {
        let mut stack = vec![(ROOT, None::<Matrix4>)];
        while let Some((id, parent_world)) = stack.pop() {
            let Some(o) = self.objects.get_mut(id) else { continue };
            let local = o.local.matrix();
            o.world = match parent_world {
                None => local,
                Some(pw) => pw.multiply(&local),
            };
            let world = o.world;
            for &child in o.children.iter().rev() {
                stack.push((child, Some(world)));
            }
        }
    }

    /// Every object under `id`, `id` first, depth first (`traverse`).
    pub fn traverse(&self, id: usize) -> Vec<usize> {
        let mut out = Vec::new();
        let mut stack = vec![id];
        while let Some(i) = stack.pop() {
            out.push(i);
            if let Some(o) = self.objects.get(i) {
                stack.extend(o.children.iter().rev());
            }
        }
        out
    }

    /// `new Box3().setFromObject(object)`: every mesh's box in world coordinates, visible or not.
    pub fn world_bounds(&self, id: usize) -> Box3 {
        let mut b = Box3::EMPTY;
        for i in self.traverse(id) {
            if let Some(o) = self.objects.get(i)
                && let Some(mesh) = &o.mesh
            {
                b.union(&mesh.bounds.apply_matrix4(&o.world));
            }
        }
        b
    }

    pub fn object(&self, id: usize) -> Option<&Obj> {
        self.objects.get(id)
    }

    /// Builds the scene from the layout, as `buildRecoveredScene` does.
    pub fn build(layout: &Layout, archive: &Archive) -> Result<Scene, String> {
        let root_local = Local::Trs(Vector3::default(), Quaternion::IDENTITY, Vector3::new(0.001, 0.001, 0.001));
        let mut scene = Scene {
            objects: vec![Obj {
                parent: None,
                children: Vec::new(),
                local: root_local,
                visible: true,
                world: Matrix4::IDENTITY,
                mesh: None,
            }],
            groups: Vec::new(),
            diagnostics: Diagnostics::default(),
        };
        let by_id = |id: Option<&str>| id.and_then(|id| layout.nodes.iter().position(|n| n.id.as_deref() == Some(id)));
        let empty = Object::new();

        // Node groups, with their transforms.
        for n in &layout.nodes {
            let component = by_id(n.component_id.as_deref()).and_then(|c| layout.nodes.get(c));
            let vars = component.map_or(&empty, |c| &c.properties).spread(&n.properties);
            let mut matrix = Matrix4::IDENTITY;
            let transform = if n.location.truthy() {
                Ok(JsValue::Matrix(from_array(&n.location)))
            } else {
                evaluate(&n.offset, &vars)
            };
            match transform {
                Ok(JsValue::Matrix(m)) => matrix = m,
                Ok(_) => {}
                Err(e) => scene.issue(n.line, format!("Node transform: {e}")),
            }
            let id = scene.objects.len();
            scene.objects.push(Obj {
                parent: None,
                children: Vec::new(),
                local: Local::Fixed(matrix),
                visible: n.properties.get("Visible") != Some(&Value::Number(0.0)),
                world: Matrix4::IDENTITY,
                mesh: None,
            });
            scene.groups.push(id);
        }
        // Each under its parent's group, or the root.
        for (i, n) in layout.nodes.iter().enumerate() {
            let parent = by_id(n.parent_id.as_deref()).and_then(|p| scene.groups.get(p).copied()).unwrap_or(ROOT);
            let id = scene.groups.get(i).copied().unwrap_or(ROOT);
            if let Some(o) = scene.objects.get_mut(id) {
                o.parent = Some(parent);
            }
            if let Some(p) = scene.objects.get_mut(parent) {
                p.children.push(id);
            }
        }

        // Features, or stand-ins for the catalog components without meshes.
        for (i, n) in layout.nodes.iter().enumerate() {
            let group = scene.groups.get(i).copied().unwrap_or(ROOT);
            let Some(component) = by_id(n.component_id.as_deref()).and_then(|c| layout.nodes.get(c)) else {
                return Err(format!("the node at line {} belongs to no component", n.line));
            };
            let p = &component.properties;
            if component.source_component.as_deref().is_some_and(|f| PROXY_FILES.contains(&f)) {
                if n.id != component.id {
                    continue;
                }
                scene.diagnostics.proxies += 1;
                scene.stand_ins(n, group, p);
            } else {
                let vars = p.spread(&n.properties);
                let inherited = match n.material.as_deref() {
                    Some(m) if !m.is_empty() => m.to_owned(),
                    _ if n.source_component.as_deref().is_some_and(|f| f.contains("Button")) => "red".to_owned(),
                    _ => String::new(),
                };
                for f in &n.features {
                    scene.feature(f, group, &vars, &inherited, archive);
                }
            }
        }

        // Robot links at their saved joint values (`setJoints`).
        for robot in &layout.robots {
            let Some(r) = by_id(robot.id.as_deref()).and_then(|r| layout.nodes.get(r)) else { continue };
            for (i, joint) in robot.joints.iter().enumerate() {
                let angle = joint.value_deg.as_f64().unwrap_or(f64::NAN);
                let matrix = joint_matrix(&joint.offset, i, angle, &r.properties)?;
                if let Some(link) = by_id(joint.id.as_deref()).and_then(|l| scene.groups.get(l).copied())
                    && let Some(o) = scene.objects.get_mut(link)
                {
                    o.local = Local::Fixed(matrix);
                }
            }
        }
        scene.update_world();
        Ok(scene)
    }

    fn stand_ins(&mut self, n: &Node, group: usize, p: &Object) {
        let num = |k: &str| JsValue::from_value(&p.get_or_undefined(k)).to_number();
        // BoxGeometry's parameters default to 1 when undefined.
        let dim = |k: &str| match p.get(k) {
            None | Some(Value::Undefined) => 1.0,
            Some(v) => JsValue::from_value(v).to_number(),
        };
        match n.source_component.as_deref() {
            Some("Table A.vcmx") => {
                let q = Quaternion::from_euler_xyz(0.0, 0.0, deg_to_rad(num("Rotation")));
                let g = self.add(group, Local::Trs(Vector3::default(), q, Vector3::new(1.0, 1.0, 1.0)), None);
                let (length, depth, height) = (num("Length"), num("Depth"), num("Height"));
                self.stand_in(g, [dim("Length"), dim("Depth"), 40.0], [0.0, 0.0, height - 20.0], "#a8b8b9");
                for x in [-1.0, 1.0] {
                    for y in [-1.0, 1.0] {
                        let at = [x * (length / 2.0 - 45.0), y * (depth / 2.0 - 45.0), (height - 40.0) / 2.0];
                        self.stand_in(g, [45.0, 45.0, height - 40.0], at, "aluminium");
                    }
                }
            }
            Some("Block Geo.vcmx") => {
                let h = num("Height_Z");
                self.stand_in(
                    group,
                    [dim("Length_X"), dim("Width_Y"), dim("Height_Z")],
                    [0.0, 0.0, h / 2.0],
                    "#68a6a2",
                );
            }
            Some("Conveyor.vcmx") => {
                let (l, w, h) = (num("ConveyorLength"), num("ConveyorWidth"), num("ConveyorHeight"));
                let ld = dim("ConveyorLength");
                self.stand_in(group, [ld, dim("ConveyorWidth"), 45.0], [l / 2.0, 0.0, h - 22.5], "rubber");
                for side in [-1.0, 1.0] {
                    self.stand_in(group, [ld, 18.0, 65.0], [l / 2.0, side * (w / 2.0 + 9.0), h - 32.5], "aluminium");
                }
                if p.get("ShowSupport").is_some_and(Value::truthy) {
                    let offset = p.get_or_undefined("Advanced::SupportOffset");
                    let first = JsValue::from_value(&offset);
                    let second = l - first.to_number();
                    for x in [first.to_number(), second] {
                        for side in [-1.0, 1.0] {
                            let size = [28.0, 28.0, crate::three::js_max(1.0, h - 65.0)];
                            self.stand_in(group, size, [x, side * (w / 2.0), (h - 65.0) / 2.0], "aluminium");
                        }
                    }
                }
            }
            Some("RG2.vcmx" | "RG6.vcmx") => {
                self.stand_in(group, [70.0, 55.0, 90.0], [0.0, 0.0, 45.0], "OnRobotBlue");
                for side in [-1.0, 1.0] {
                    self.stand_in(group, [12.0, 25.0, 80.0], [side * 45.0, 0.0, 125.0], "black");
                }
            }
            _ => {}
        }
    }

    fn feature(&mut self, f: &Object, parent: usize, vars: &Object, inherited: &str, archive: &Archive) {
        if f.get("Visible") == Some(&Value::Number(0.0)) {
            return;
        }
        let g = self.add(parent, Local::IDENTITY, None);
        if let Err(reason) = self.feature_body(f, g, vars, inherited, archive) {
            self.issue(line_of(f), reason);
        }
    }

    fn feature_body(
        &mut self,
        f: &Object,
        g: usize,
        vars: &Object,
        inherited: &str,
        archive: &Archive,
    ) -> Result<(), String> {
        let line = line_of(f);
        if f.get("Matrix").is_some_and(Value::truthy) {
            self.apply_matrix4(g, &from_array(&f.get_or_undefined("Matrix")));
        }
        if f.get("Transform").is_some_and(Value::truthy) {
            match evaluate(&f.get_or_undefined("Transform"), vars).map_err(|e| e.0)? {
                JsValue::Matrix(m) => self.apply_matrix4(g, &m),
                _ => return Err("its Transform is not a matrix".to_owned()),
            }
        }
        let own = |v: Option<&Value>| v.filter(|v| v.truthy()).map(|v| JsValue::from_value(v).to_number_or_text());
        let props = f.get("properties").and_then(Value::as_object);
        let color_name = own(f.get("Material"))
            .or_else(|| own(props.and_then(|p| p.get("Material"))))
            .unwrap_or_else(|| inherited.to_owned());
        let number = |key: &str| -> Result<f64, String> {
            match evaluate(&f.get_or_undefined(key), vars).map_err(|e| e.0)? {
                JsValue::Number(n) if n.is_finite() => Ok(n),
                _ => Err(format!("Invalid {key}")),
            }
        };
        let kind = f.get("type").and_then(Value::as_str).unwrap_or("undefined");
        let geometry = match kind {
            "rTransformFeature" => None,
            "rFrameFeature" => return Ok(()),
            "rSwitchFeature" => {
                let choice = evaluate(&f.get_or_undefined("ValExpression"), vars).map_err(|e| e.0)?;
                if !choice.truthy() {
                    return Ok(());
                }
                if choice != JsValue::Number(1.0) {
                    self.issue(line, format!("Unsupported switch choice {}", choice.to_number_or_text()));
                    return Ok(());
                }
                None
            }
            "rPrimitiveBoxFeature" => {
                let (l, w, h) = (number("Length")?, number("Width")?, number("Height")?);
                Some(Geometry::cuboid(l, w, h).translate(l / 2.0, w / 2.0, h / 2.0))
            }
            "rPrimitiveCylinderFeature" | "rPrimitiveConeFeature" => {
                let cone = kind == "rPrimitiveConeFeature";
                let h = number("Height")?;
                let bottom = if cone { number("BottomRadius")? } else { number("Radius")? };
                let top = if cone { number("TopRadius")? } else { bottom };
                let cylinder = Geometry::cylinder(top, bottom, h, 24);
                Some(cylinder.rotate_x(std::f64::consts::PI / 2.0).translate(0.0, 0.0, h / 2.0))
            }
            "rPrimitiveSphereFeature" => Some(Geometry::sphere(number("Radius")?, 20, 12)),
            "rGeoFeature" => {
                let uri = f.get("Uri").and_then(Value::as_str);
                if uri.is_some_and(|u| u.starts_with("vcid:")) {
                    self.issue(line, format!("External geometry: {}", uri.unwrap_or("")));
                    return Ok(());
                }
                let entry = uri
                    .and_then(|u| archive.entry(u))
                    .ok_or_else(|| format!("the geometry {} is not in the archive", uri.unwrap_or("(no Uri)")))?;
                let tds = read_tds(&entry.bytes).map_err(|e| format!("{}: {e}", entry.name))?;
                let scale = Vector3::new(tds.scale, tds.scale, tds.scale);
                let group = self.add(g, Local::Trs(Vector3::default(), Quaternion::IDENTITY, scale), None);
                let mesh_color = if color_name.is_empty() { "black" } else { color_name.as_str() };
                for m in tds.meshes {
                    self.mesh(group, m.geometry, mesh_color, Local::Trs(m.position, m.quaternion, m.scale));
                }
                self.diagnostics.embedded_meshes += 1;
                return Ok(());
            }
            other => {
                self.issue(line, format!("Unsupported feature: {other}"));
                return Ok(());
            }
        };
        if let Some(geometry) = geometry {
            self.mesh(g, geometry, &color_name, Local::IDENTITY);
            self.diagnostics.primitives += 1;
        }
        if let Some(Value::List(children)) = f.get("children") {
            for c in children.iter().filter_map(Value::as_object) {
                self.feature(c, g, vars, &color_name, archive);
            }
        }
        Ok(())
    }
}

/// `jointMatrix(joint, index, angle, props)`: the joint's offset, then its rotation about VC's axis.
pub(crate) fn joint_matrix(offset: &Value, index: usize, angle: f64, props: &Object) -> Result<Matrix4, String> {
    let offset = match evaluate(offset, props).map_err(|e| format!("a joint offset: {e}"))? {
        JsValue::Matrix(m) => m,
        JsValue::Undefined | JsValue::Null => Matrix4::IDENTITY,
        _ => return Err("a joint offset is not a matrix".to_owned()),
    };
    let sign = JsValue::from_value(&props.get_or_undefined(&format!("JointSign{}", index + 1))).to_number();
    let theta = deg_to_rad(angle * sign);
    let rotation = match AXES.get(index) {
        Some('X') => Matrix4::rotation_x(theta),
        Some('Y') => Matrix4::rotation_y(theta),
        _ => Matrix4::rotation_z(theta),
    };
    Ok(offset.multiply(&rotation))
}
