//! MJCF → [`Model`], with MuJoCo's default classes.

use std::collections::{HashMap, HashSet};
use std::path::{Path, PathBuf};

use glam::{DQuat, DVec3};
use roxmltree::{Document, Node};

use crate::model::DEFAULT_RGBA;
use crate::{Body, Geom, GeomType, Joint, Material, Mesh, MjcfError, Model, Site};

/// How deep bodies and default classes may nest. Menagerie's arms nest 7 deep.
const MAX_DEPTH: usize = 64;

/// Elements under `<mujoco>` that hold nothing this parser needs.
const IGNORED_SECTIONS: [&str; 11] = [
    "option",
    "size",
    "visual",
    "statistic",
    "actuator",
    "keyframe",
    "contact",
    "sensor",
    "tendon",
    "equality",
    "custom",
];

/// Ways of giving a pose that this parser refuses, rather than read wrongly.
const OTHER_ORIENTATIONS: [&str; 4] = ["euler", "axisangle", "xyaxes", "zaxis"];

/// A default class: its parent, and per element kind its attributes.
struct Class {
    parent: Option<String>,
    attrs: HashMap<String, Vec<(String, String)>>,
}

struct Parser<'a, 'input> {
    doc: &'a Document<'input>,
    classes: HashMap<String, Class>,
    radians: bool,
    meshdir: String,
    folder: PathBuf,
    model: Model,
    names: [HashSet<String>; 3],
}

fn invalid(line: u32, message: impl Into<String>) -> MjcfError {
    MjcfError::Invalid { line, message: message.into() }
}

impl Model {
    /// Reads a model file. Mesh paths are resolved against the file's folder and `meshdir`.
    pub fn read(path: &Path) -> Result<Model, MjcfError> {
        let text = std::fs::read_to_string(path)
            .map_err(|e| MjcfError::Io { path: path.display().to_string(), message: e.to_string() })?;
        parse(&text, path.parent().unwrap_or(Path::new("")))
    }

    /// Parses a model from text. Mesh paths are resolved against `meshdir` alone.
    pub fn parse(text: &str) -> Result<Model, MjcfError> {
        parse(text, Path::new(""))
    }
}

fn parse(text: &str, folder: &Path) -> Result<Model, MjcfError> {
    let doc = Document::parse(text).map_err(|e| MjcfError::Xml(e.to_string()))?;
    let mut p = Parser {
        doc: &doc,
        classes: HashMap::new(),
        radians: false,
        meshdir: String::new(),
        folder: folder.to_owned(),
        model: Model { name: String::new(), bodies: vec![], joints: vec![], materials: vec![], meshes: vec![] },
        names: Default::default(),
    };
    let root = doc.root_element();
    if root.tag_name().name() != "mujoco" {
        return Err(invalid(p.line(root), format!("the root element is <{}>, not <mujoco>", root.tag_name().name())));
    }
    p.model.name = root.attribute("model").unwrap_or("").to_owned();
    p.classes.insert("main".to_owned(), Class { parent: None, attrs: HashMap::new() });
    let sections: Vec<Node> = root.children().filter(Node::is_element).collect();
    for s in &sections {
        let tag = s.tag_name().name();
        if !(IGNORED_SECTIONS.contains(&tag) || ["compiler", "default", "asset", "worldbody"].contains(&tag)) {
            return Err(invalid(
                p.line(*s),
                format!("<{tag}> is not supported here (includes and unknown sections are refused)"),
            ));
        }
    }
    for s in sections.iter().filter(|s| s.has_tag_name("compiler")) {
        p.compiler(*s)?;
    }
    let mut seen_main = false;
    for s in sections.iter().filter(|s| s.has_tag_name("default")) {
        if std::mem::replace(&mut seen_main, true) {
            return Err(invalid(p.line(*s), "a second top-level <default>; put every class in one"));
        }
        if let Some(c) = s.attribute("class").filter(|c| *c != "main") {
            return Err(invalid(p.line(*s), format!("the top-level <default> is class `main`, not `{c}`")));
        }
        p.default(*s, "main", None, 0)?;
    }
    for s in sections.iter().filter(|s| s.has_tag_name("asset")) {
        p.assets(*s)?;
    }
    for s in sections.iter().filter(|s| s.has_tag_name("worldbody")) {
        for child in s.children().filter(Node::is_element) {
            match child.tag_name().name() {
                "body" => p.body(child, None, "main", 1)?,
                "light" | "camera" => {}
                tag => {
                    return Err(invalid(
                        p.line(child),
                        format!(
                            "<{tag}> directly in <worldbody> is not supported; only bodies, lights and cameras are"
                        ),
                    ));
                }
            }
        }
    }
    Ok(p.model)
}

impl Parser<'_, '_> {
    fn line(&self, node: Node) -> u32 {
        self.doc.text_pos_at(node.range().start).row
    }

    fn compiler(&mut self, node: Node) -> Result<(), MjcfError> {
        match node.attribute("angle") {
            None => {}
            Some("radian") => self.radians = true,
            Some("degree") => self.radians = false,
            Some(other) => {
                return Err(invalid(self.line(node), format!("angle=\"{other}\" is neither radian nor degree")));
            }
        }
        if let Some(dir) = node.attribute("meshdir") {
            dir.clone_into(&mut self.meshdir);
        }
        Ok(())
    }

    fn default(&mut self, node: Node, name: &str, parent: Option<&str>, depth: usize) -> Result<(), MjcfError> {
        if depth > MAX_DEPTH {
            return Err(invalid(self.line(node), format!("default classes nest more than {MAX_DEPTH} deep")));
        }
        let mut attrs: HashMap<String, Vec<(String, String)>> = HashMap::new();
        for child in node.children().filter(Node::is_element) {
            if child.has_tag_name("default") {
                let Some(class) = child.attribute("class") else {
                    return Err(invalid(self.line(child), "a nested <default> has no class"));
                };
                if self.classes.contains_key(class) || class == name {
                    return Err(invalid(self.line(child), format!("the class `{class}` is defined twice")));
                }
                // Reserve the name, so a descendant can't reuse it, then fill it in after this class.
                self.classes.insert(class.to_owned(), Class { parent: Some(name.to_owned()), attrs: HashMap::new() });
                self.default(child, class, Some(name), depth + 1)?;
            } else {
                let list = attrs.entry(child.tag_name().name().to_owned()).or_default();
                list.extend(child.attributes().map(|a| (a.name().to_owned(), a.value().to_owned())));
            }
        }
        self.classes.insert(name.to_owned(), Class { parent: parent.map(str::to_owned), attrs });
        Ok(())
    }

    /// The element's class: its own `class`, else the inherited `childclass`.
    fn class<'n>(&self, node: Node<'n, '_>, inherited: &'n str) -> Result<&'n str, MjcfError> {
        let class = node.attribute("class").unwrap_or(inherited);
        if self.classes.contains_key(class) {
            Ok(class)
        } else {
            Err(invalid(self.line(node), format!("the class `{class}` is not defined")))
        }
    }

    /// An attribute: the element's own, else its class's, else that class's parents'.
    fn attr<'s>(&'s self, kind: &str, node: Node<'s, '_>, class: &str, name: &str) -> Option<&'s str> {
        if let Some(v) = node.attribute(name) {
            return Some(v);
        }
        let mut class = Some(class);
        let mut hops = 0;
        while let Some(c) = class.and_then(|c| self.classes.get(c)) {
            if let Some((_, v)) = c.attrs.get(kind).and_then(|a| a.iter().rev().find(|(k, _)| k == name)) {
                return Some(v);
            }
            class = c.parent.as_deref();
            hops += 1;
            if hops > MAX_DEPTH + 1 {
                break;
            }
        }
        None
    }

    fn numbers(&self, node: Node, what: &str, text: &str, counts: &[usize]) -> Result<Vec<f64>, MjcfError> {
        let mut values = Vec::new();
        for word in text.split_ascii_whitespace() {
            match word.parse::<f64>() {
                Ok(v) if v.is_finite() => values.push(v),
                _ => {
                    return Err(invalid(
                        self.line(node),
                        format!("{what}=\"{text}\": `{word}` is not a finite number"),
                    ));
                }
            }
        }
        if counts.contains(&values.len()) {
            Ok(values)
        } else {
            let want: Vec<String> = counts.iter().map(usize::to_string).collect();
            Err(invalid(
                self.line(node),
                format!("{what}=\"{text}\" has {} numbers, not {}", values.len(), want.join(" or ")),
            ))
        }
    }

    fn vec3(&self, kind: &str, node: Node, class: &str, name: &str, default: DVec3) -> Result<DVec3, MjcfError> {
        match self.attr(kind, node, class, name) {
            None => Ok(default),
            Some(text) => {
                let v = self.numbers(node, name, text, &[3])?;
                Ok(DVec3::new(
                    v.first().copied().unwrap_or(0.0),
                    v.get(1).copied().unwrap_or(0.0),
                    v.get(2).copied().unwrap_or(0.0),
                ))
            }
        }
    }

    fn rgba(&self, kind: &str, node: Node, class: &str, default: [f64; 4]) -> Result<[f64; 4], MjcfError> {
        match self.attr(kind, node, class, "rgba") {
            None => Ok(default),
            Some(text) => {
                let v = self.numbers(node, "rgba", text, &[4])?;
                Ok(std::array::from_fn(|i| v.get(i).copied().unwrap_or(0.0)))
            }
        }
    }

    fn int(&self, kind: &str, node: Node, class: &str, name: &str, default: i64) -> Result<i64, MjcfError> {
        match self.attr(kind, node, class, name) {
            None => Ok(default),
            Some(text) => text
                .trim()
                .parse()
                .map_err(|_| invalid(self.line(node), format!("{name}=\"{text}\" is not an integer"))),
        }
    }

    /// `quat`, in MuJoCo's w x y z order, normalized as MuJoCo normalizes it; refuses every other way of giving one.
    fn quat(&self, kind: &str, node: Node, class: &str) -> Result<DQuat, MjcfError> {
        for other in OTHER_ORIENTATIONS {
            if self.attr(kind, node, class, other).is_some() {
                return Err(invalid(
                    self.line(node),
                    format!("{other} is not supported; give the orientation as quat"),
                ));
            }
        }
        let Some(text) = self.attr(kind, node, class, "quat") else { return Ok(DQuat::IDENTITY) };
        let v = self.numbers(node, "quat", text, &[4])?;
        let [w, x, y, z] = std::array::from_fn(|i| v.get(i).copied().unwrap_or(0.0));
        let norm = (w * w + x * x + y * y + z * z).sqrt();
        if norm < 1e-12 {
            return Err(invalid(self.line(node), format!("quat=\"{text}\" is zero")));
        }
        Ok(DQuat::from_xyzw(x / norm, y / norm, z / norm, w / norm))
    }

    fn unique(&mut self, which: usize, node: Node, kind: &str) -> Result<Option<String>, MjcfError> {
        let Some(name) = node.attribute("name") else { return Ok(None) };
        let line = self.line(node);
        let fresh = self.names.get_mut(which).is_some_and(|set| set.insert(name.to_owned()));
        if fresh { Ok(Some(name.to_owned())) } else { Err(invalid(line, format!("a second {kind} named `{name}`"))) }
    }

    fn assets(&mut self, node: Node) -> Result<(), MjcfError> {
        for child in node.children().filter(Node::is_element) {
            let class = self.class(child, "main")?;
            match child.tag_name().name() {
                "material" => {
                    let Some(name) = child.attribute("name") else {
                        return Err(invalid(self.line(child), "a <material> has no name"));
                    };
                    if self.model.materials.iter().any(|m| m.name == name) {
                        return Err(invalid(self.line(child), format!("a second material named `{name}`")));
                    }
                    let rgba = self.rgba("material", child, class, [1.0; 4])?;
                    self.model.materials.push(Material { name: name.to_owned(), rgba });
                }
                "mesh" => {
                    for refused in ["refpos", "refquat", "vertex", "face", "normal", "texcoord"] {
                        if self.attr("mesh", child, class, refused).is_some() {
                            return Err(invalid(self.line(child), format!("a mesh's {refused} is not supported")));
                        }
                    }
                    let Some(file) = child.attribute("file") else {
                        return Err(invalid(self.line(child), "a <mesh> has no file"));
                    };
                    let stem = Path::new(file).file_stem().and_then(|s| s.to_str()).unwrap_or(file);
                    let name = child.attribute("name").unwrap_or(stem).to_owned();
                    if self.model.meshes.iter().any(|m| m.name == name) {
                        return Err(invalid(self.line(child), format!("a second mesh named `{name}`")));
                    }
                    let scale = self.vec3("mesh", child, class, "scale", DVec3::ONE)?;
                    let path = self.folder.join(&self.meshdir).join(file);
                    self.model.meshes.push(Mesh { name, file: file.to_owned(), path, scale });
                }
                "texture" => {}
                tag => return Err(invalid(self.line(child), format!("<{tag}> assets are not supported"))),
            }
        }
        Ok(())
    }

    fn body(&mut self, node: Node, parent: Option<usize>, inherited: &str, depth: usize) -> Result<(), MjcfError> {
        if depth > MAX_DEPTH {
            return Err(invalid(self.line(node), format!("bodies nest more than {MAX_DEPTH} deep")));
        }
        let childclass = node.attribute("childclass").unwrap_or(inherited).to_owned();
        if !self.classes.contains_key(&childclass) {
            return Err(invalid(self.line(node), format!("the class `{childclass}` is not defined")));
        }
        let name = self.unique(0, node, "body")?;
        let pos = self.vec3("body", node, "main", "pos", DVec3::ZERO)?;
        let quat = self.quat("body", node, "main")?;
        let index = self.model.bodies.len();
        let line = self.line(node);
        self.model.bodies.push(Body { name, parent, pos, quat, joint: None, geoms: vec![], sites: vec![], line });
        for child in node.children().filter(Node::is_element) {
            match child.tag_name().name() {
                "body" => self.body(child, Some(index), &childclass, depth + 1)?,
                "joint" => self.joint(child, index, &childclass)?,
                "geom" => {
                    let geom = self.geom(child, &childclass)?;
                    if let Some(body) = self.model.bodies.get_mut(index) {
                        body.geoms.push(geom);
                    }
                }
                "site" => {
                    let site = self.site(child, &childclass)?;
                    if let Some(body) = self.model.bodies.get_mut(index) {
                        body.sites.push(site);
                    }
                }
                "inertial" | "light" | "camera" => {}
                tag => {
                    return Err(invalid(
                        self.line(child),
                        format!(
                            "<{tag}> in a body is not supported (bodies hold bodies, hinge joints, geoms and sites)"
                        ),
                    ));
                }
            }
        }
        Ok(())
    }

    fn joint(&mut self, node: Node, body: usize, inherited: &str) -> Result<(), MjcfError> {
        let class = self.class(node, inherited)?;
        let kind = self.attr("joint", node, class, "type").unwrap_or("hinge");
        if kind != "hinge" {
            return Err(invalid(self.line(node), format!("a {kind} joint is not supported; only hinges are")));
        }
        if self.model.bodies.get(body).is_some_and(|b| b.joint.is_some()) {
            return Err(invalid(self.line(node), "a second joint in one body is not supported"));
        }
        let axis = self.vec3("joint", node, class, "axis", DVec3::Z)?;
        let length = axis.length();
        if length < 1e-12 {
            return Err(invalid(self.line(node), "the joint's axis is zero"));
        }
        let pos = self.vec3("joint", node, class, "pos", DVec3::ZERO)?;
        let range = match self.attr("joint", node, class, "range") {
            None => None,
            Some(text) => {
                let v = self.numbers(node, "range", text, &[2])?;
                let [lo, hi] = std::array::from_fn(|i| v.get(i).copied().unwrap_or(0.0));
                Some(if self.radians { [lo, hi] } else { [lo.to_radians(), hi.to_radians()] })
            }
        };
        let name = self.unique(1, node, "joint")?;
        let line = self.line(node);
        let index = self.model.joints.len();
        self.model.joints.push(Joint { name, body, axis: axis / length, pos, range, line });
        if let Some(b) = self.model.bodies.get_mut(body) {
            b.joint = Some(index);
        }
        Ok(())
    }

    fn geom(&mut self, node: Node, inherited: &str) -> Result<Geom, MjcfError> {
        let class = self.class(node, inherited)?;
        if self.attr("geom", node, class, "fromto").is_some() {
            return Err(invalid(self.line(node), "fromto is not supported; give the geom's pos, quat and size"));
        }
        let kind = match self.attr("geom", node, class, "type").unwrap_or("sphere") {
            "plane" => GeomType::Plane,
            "sphere" => GeomType::Sphere,
            "capsule" => GeomType::Capsule,
            "ellipsoid" => GeomType::Ellipsoid,
            "cylinder" => GeomType::Cylinder,
            "box" => GeomType::Box,
            "mesh" => GeomType::Mesh,
            other => return Err(invalid(self.line(node), format!("geom type `{other}` is not supported"))),
        };
        let size = match self.attr("geom", node, class, "size") {
            None => vec![],
            Some(text) => self.numbers(node, "size", text, &[1, 2, 3])?,
        };
        let mesh = match self.attr("geom", node, class, "mesh") {
            None if kind == GeomType::Mesh => return Err(invalid(self.line(node), "a mesh geom names no mesh")),
            None => None,
            Some(name) => match self.model.meshes.iter().position(|m| m.name == name) {
                Some(i) => Some(i),
                None => return Err(invalid(self.line(node), format!("the mesh `{name}` is not defined"))),
            },
        };
        let material = match self.attr("geom", node, class, "material") {
            None => None,
            Some(name) => match self.model.materials.iter().position(|m| m.name == name) {
                Some(i) => Some(i),
                None => return Err(invalid(self.line(node), format!("the material `{name}` is not defined"))),
            },
        };
        Ok(Geom {
            name: node.attribute("name").map(str::to_owned),
            class: class.to_owned(),
            kind,
            size,
            pos: self.vec3("geom", node, class, "pos", DVec3::ZERO)?,
            quat: self.quat("geom", node, class)?,
            mesh,
            material,
            rgba: self.rgba("geom", node, class, DEFAULT_RGBA)?,
            group: self.int("geom", node, class, "group", 0)?,
            contype: self.int("geom", node, class, "contype", 1)?,
            conaffinity: self.int("geom", node, class, "conaffinity", 1)?,
            line: self.line(node),
        })
    }

    fn site(&mut self, node: Node, inherited: &str) -> Result<Site, MjcfError> {
        let class = self.class(node, inherited)?.to_owned();
        if self.attr("site", node, &class, "fromto").is_some() {
            return Err(invalid(self.line(node), "fromto is not supported; give the site's pos and quat"));
        }
        let pos = self.vec3("site", node, &class, "pos", DVec3::ZERO)?;
        let quat = self.quat("site", node, &class)?;
        let name = self.unique(2, node, "site")?;
        Ok(Site { name, pos, quat, line: self.line(node) })
    }
}
