//! The body tree.

use std::path::PathBuf;

use glam::{DQuat, DVec3};

/// A robot model: bodies in document order (a parent always before its children), with joints, materials and meshes.
#[derive(Debug, Clone, PartialEq)]
pub struct Model {
    /// `<mujoco model>`.
    pub name: String,
    /// The bodies, depth first in document order. The world body is not among them.
    pub bodies: Vec<Body>,
    /// The joints, in document order: the order of joint values everywhere in this crate.
    pub joints: Vec<Joint>,
    /// The materials.
    pub materials: Vec<Material>,
    /// The meshes.
    pub meshes: Vec<Mesh>,
}

/// A body.
#[derive(Debug, Clone, PartialEq)]
pub struct Body {
    /// Its name, if it has one.
    pub name: Option<String>,
    /// Its parent body, or `None` for a child of the world.
    pub parent: Option<usize>,
    /// Its position in the parent's frame (m).
    pub pos: DVec3,
    /// Its orientation in the parent's frame, normalized.
    pub quat: DQuat,
    /// Its joint, an index into [`Model::joints`].
    pub joint: Option<usize>,
    /// Its geoms.
    pub geoms: Vec<Geom>,
    /// Its sites.
    pub sites: Vec<Site>,
    /// Its line in the document.
    pub line: u32,
}

/// A hinge joint: the body turns about `axis` through `pos`, both in the body's frame.
#[derive(Debug, Clone, PartialEq)]
pub struct Joint {
    /// Its name, if it has one.
    pub name: Option<String>,
    /// The body it moves.
    pub body: usize,
    /// The rotation axis, normalized.
    pub axis: DVec3,
    /// A point on the axis (m).
    pub pos: DVec3,
    /// The range (rad), if given.
    pub range: Option<[f64; 2]>,
    /// Its line in the document.
    pub line: u32,
}

/// A geom's shape.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GeomType {
    /// `plane`.
    Plane,
    /// `sphere`: `size` is the radius.
    Sphere,
    /// `capsule`: `size` is the radius and the half-length of the cylinder part, along z.
    Capsule,
    /// `ellipsoid`: `size` is the three radii.
    Ellipsoid,
    /// `cylinder`: `size` is the radius and the half-length, along z.
    Cylinder,
    /// `box`: `size` is the three half-sizes.
    Box,
    /// `mesh`: [`Geom::mesh`] names the mesh.
    Mesh,
}

/// A geom.
#[derive(Debug, Clone, PartialEq)]
pub struct Geom {
    /// Its name, if it has one.
    pub name: Option<String>,
    /// The default class it resolved through (`main` if none): Menagerie names its classes `visual` and `collision`.
    pub class: String,
    /// Its shape.
    pub kind: GeomType,
    /// Its size parameters, as given (1 to 3 numbers; see [`GeomType`]).
    pub size: Vec<f64>,
    /// Its position in the body's frame (m).
    pub pos: DVec3,
    /// Its orientation in the body's frame, normalized.
    pub quat: DQuat,
    /// Its mesh, an index into [`Model::meshes`].
    pub mesh: Option<usize>,
    /// Its material, an index into [`Model::materials`].
    pub material: Option<usize>,
    /// Its own colour (MuJoCo's default is `0.5 0.5 0.5 1`).
    pub rgba: [f64; 4],
    /// Its group: Menagerie puts visual geoms in 2 and collision geoms in 3.
    pub group: i64,
    /// MuJoCo's `contype`.
    pub contype: i64,
    /// MuJoCo's `conaffinity`.
    pub conaffinity: i64,
    /// Its line in the document.
    pub line: u32,
}

/// MuJoCo's default geom colour.
pub(crate) const DEFAULT_RGBA: [f64; 4] = [0.5, 0.5, 0.5, 1.0];

impl Geom {
    /// Whether the geom collides: MuJoCo skips a geom whose `contype` and `conaffinity` are both 0.
    pub fn collides(&self) -> bool {
        self.contype != 0 || self.conaffinity != 0
    }

    /// The colour MuJoCo draws: the geom's own if it isn't the default, else its material's, else the default.
    pub fn color(&self, model: &Model) -> [f64; 4] {
        if self.rgba != DEFAULT_RGBA {
            return self.rgba;
        }
        self.material.and_then(|m| model.materials.get(m)).map_or(DEFAULT_RGBA, |m| m.rgba)
    }
}

/// A site: a named frame on a body.
#[derive(Debug, Clone, PartialEq)]
pub struct Site {
    /// Its name, if it has one.
    pub name: Option<String>,
    /// Its position in the body's frame (m).
    pub pos: DVec3,
    /// Its orientation in the body's frame, normalized.
    pub quat: DQuat,
    /// Its line in the document.
    pub line: u32,
}

/// A material.
#[derive(Debug, Clone, PartialEq)]
pub struct Material {
    /// Its name.
    pub name: String,
    /// Its colour (MuJoCo's default is `1 1 1 1`).
    pub rgba: [f64; 4],
}

/// A mesh asset.
#[derive(Debug, Clone, PartialEq)]
pub struct Mesh {
    /// Its name: the `name` attribute, else the file's stem.
    pub name: String,
    /// The `file` attribute, as written.
    pub file: String,
    /// The file's path: under the model file's folder and `meshdir` for [`Model::read`], under `meshdir` alone for
    /// [`Model::parse`].
    pub path: PathBuf,
    /// Its scale.
    pub scale: DVec3,
}
