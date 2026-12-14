//! The robot visual model: Menagerie's visual meshes, welded into compact triangle meshes, and where each sits.
//!
//! Each body `k` is drawn on DH frame `k` times its offset from that frame ([`vision_station::proxies::body_offsets`]),
//! the same offsets the link proxies use, so meshes and proxies move together on whatever DH the station uses.

use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::sync::Arc;

use ur_kinematics::{DAffine3, DVec3, Joints, Kinematics};
use vision_mjcf::Model;
use vision_station::proxies::{BODIES, body_offsets, menagerie};
use vision_types::ArmModel;

use crate::TelemetryError;

/// A triangle mesh: corners that share a position are one vertex.
#[derive(Debug, Clone, PartialEq)]
pub struct Mesh {
    /// Vertex positions, in the mesh's frame, scaled (m).
    pub positions: Vec<[f32; 3]>,
    /// Unit vertex normals: the area-weighted sum of the faces around each vertex.
    pub normals: Vec<[f32; 3]>,
    /// Triangles, counter-clockwise seen from outside, as vertex indices.
    pub triangles: Vec<[u32; 3]>,
}

fn mesh_err(path: &Path, line: usize, why: impl Into<String>) -> TelemetryError {
    TelemetryError::Mesh { path: path.to_owned(), line, why: why.into() }
}

fn index(token: &str, count: usize, path: &Path, line: usize) -> Result<usize, TelemetryError> {
    let first = token.split('/').next().unwrap_or_default();
    let i: i64 = first.parse().map_err(|_| mesh_err(path, line, format!("`{token}` is not a vertex index")))?;
    let resolved = if i < 0 { count as i64 + i } else { i - 1 };
    if i == 0 || resolved < 0 || resolved >= count as i64 {
        return Err(mesh_err(path, line, format!("vertex {i} is out of range (the file has {count} so far)")));
    }
    Ok(resolved as usize)
}

impl Mesh {
    /// Parses an OBJ's `v` and `f` lines (`path` is for messages), scales the positions, and welds corners with equal
    /// positions. Faces must be triangles; texture coordinates, normals and materials are ignored.
    pub fn parse_obj(text: &str, scale: DVec3, path: &Path) -> Result<Mesh, TelemetryError> {
        let mut raw: Vec<[f32; 3]> = Vec::new();
        let mut weld: HashMap<[u32; 3], u32> = HashMap::new();
        let mut of_raw: Vec<Option<u32>> = Vec::new();
        let mut mesh = Mesh { positions: Vec::new(), normals: Vec::new(), triangles: Vec::new() };
        for (n, line) in text.lines().enumerate() {
            let line_no = n + 1;
            let mut words = line.split_whitespace();
            match words.next() {
                Some("v") => {
                    let mut p = [0.0f64; 3];
                    for (slot, axis) in p.iter_mut().zip([scale.x, scale.y, scale.z]) {
                        let w = words.next().ok_or_else(|| mesh_err(path, line_no, "a vertex needs x, y and z"))?;
                        *slot =
                            w.parse::<f64>().map_err(|_| mesh_err(path, line_no, format!("`{w}` is not a number")))?
                                * axis;
                    }
                    raw.push(p.map(|v| v as f32));
                    of_raw.push(None);
                }
                Some("f") => {
                    let corners: Vec<&str> = words.collect();
                    if corners.len() != 3 {
                        return Err(mesh_err(
                            path,
                            line_no,
                            format!("a face has {} corners; only triangles are drawn", corners.len()),
                        ));
                    }
                    let mut tri = [0u32; 3];
                    for (slot, token) in tri.iter_mut().zip(&corners) {
                        let i = index(token, raw.len(), path, line_no)?;
                        let welded = match of_raw.get(i).copied().flatten() {
                            Some(v) => v,
                            None => {
                                let p = raw.get(i).copied().unwrap_or_default();
                                let next = mesh.positions.len() as u32;
                                let v = *weld.entry(p.map(f32::to_bits)).or_insert(next);
                                if v == next {
                                    mesh.positions.push(p);
                                }
                                if let Some(o) = of_raw.get_mut(i) {
                                    *o = Some(v);
                                }
                                v
                            }
                        };
                        *slot = welded;
                    }
                    mesh.triangles.push(tri);
                }
                _ => {}
            }
        }
        mesh.normals = normals(&mesh.positions, &mesh.triangles);
        Ok(mesh)
    }

    /// Reads and parses an OBJ file.
    pub fn read_obj(path: &Path, scale: DVec3) -> Result<Mesh, TelemetryError> {
        let text = std::fs::read_to_string(path)
            .map_err(|e| TelemetryError::Io { path: path.to_owned(), why: e.to_string() })?;
        Mesh::parse_obj(&text, scale, path)
    }

    /// The three corner positions of every triangle.
    pub fn corners(&self) -> impl Iterator<Item = [[f32; 3]; 3]> + '_ {
        self.triangles.iter().map(|t| t.map(|i| self.positions.get(i as usize).copied().unwrap_or_default()))
    }
}

fn normals(positions: &[[f32; 3]], triangles: &[[u32; 3]]) -> Vec<[f32; 3]> {
    let mut sum = vec![DVec3::ZERO; positions.len()];
    let at =
        |i: u32| positions.get(i as usize).map_or(DVec3::ZERO, |p| DVec3::new(p[0].into(), p[1].into(), p[2].into()));
    for t in triangles {
        // Twice the triangle's area times its unit normal.
        let n = (at(t[1]) - at(t[0])).cross(at(t[2]) - at(t[0]));
        for &i in t {
            if let Some(s) = sum.get_mut(i as usize) {
                *s += n;
            }
        }
    }
    sum.into_iter().map(|s| s.try_normalize().unwrap_or(DVec3::Z).as_vec3().to_array()).collect()
}

/// One visual geom: its mesh, its body, its pose in the body and its colour.
#[derive(Debug, Clone)]
pub struct VisualGeom {
    /// The mesh's name in the model (`base_0`, `forearm_2`, …): the entity name.
    pub name: String,
    /// Its body: 0 (`base`) to 6 (`wrist_3_link`), the DH frame it is drawn on.
    pub body: usize,
    /// The geom's pose in its body.
    pub t_body_geom: DAffine3,
    /// MuJoCo's colour for it, RGBA in 0..1.
    pub color: [f64; 4],
    /// The mesh, shared by every arm of the model.
    pub mesh: Arc<Mesh>,
}

/// An arm model's visual geometry.
#[derive(Debug, Clone)]
pub struct VisualModel {
    /// The arm model.
    pub model: ArmModel,
    /// Each body's pose in its DH frame of Menagerie's DH (0 = `base` … 6 = `wrist_3_link`).
    pub offsets: [DAffine3; 7],
    /// The visual geoms.
    pub geoms: Vec<VisualGeom>,
}

/// The Menagerie model file for an arm model under `menagerie_dir`.
pub fn model_path(model: ArmModel, menagerie_dir: &Path) -> Option<PathBuf> {
    menagerie(model).map(|(_, file)| menagerie_dir.join(file))
}

impl VisualModel {
    /// Loads an arm model's visual geoms from Menagerie (`.local/menagerie`): the geoms that don't collide and have a
    /// mesh. `None` for a model Menagerie doesn't have (the CB3 UR5).
    pub fn load(model: ArmModel, menagerie_dir: &Path) -> Result<Option<VisualModel>, TelemetryError> {
        let Some((dh, file)) = menagerie(model) else { return Ok(None) };
        let path = menagerie_dir.join(file);
        if !path.is_file() {
            return Err(TelemetryError::Model(format!(
                "{} is missing: run `cargo xtask assets fetch`",
                path.display()
            )));
        }
        let mjcf = Model::read(&path).map_err(|e| TelemetryError::Model(format!("{}: {e}", path.display())))?;
        let offsets = body_offsets(&mjcf, dh).map_err(|e| TelemetryError::Model(e.to_string()))?;
        let names: Vec<&str> = std::iter::once("base").chain(BODIES.iter().map(|b| b.0)).collect();
        let mut meshes: HashMap<usize, Arc<Mesh>> = HashMap::new();
        let mut geoms = Vec::new();
        for (b, body) in mjcf.bodies.iter().enumerate() {
            for g in body.geoms.iter().filter(|g| !g.collides()) {
                let Some(m) = g.mesh else { continue };
                let k = body.name.as_deref().and_then(|n| names.iter().position(|x| *x == n)).ok_or_else(|| {
                    TelemetryError::Model(format!(
                        "the visual geom at line {} of {} is on body {b}, which is not one of the arm's DH bodies",
                        g.line,
                        path.display()
                    ))
                })?;
                let asset =
                    mjcf.meshes.get(m).ok_or_else(|| TelemetryError::Model(format!("line {}: no mesh {m}", g.line)))?;
                let mesh = match meshes.get(&m) {
                    Some(mesh) => mesh.clone(),
                    None => {
                        let mesh = Arc::new(Mesh::read_obj(&asset.path, asset.scale)?);
                        meshes.insert(m, mesh.clone());
                        mesh
                    }
                };
                geoms.push(VisualGeom {
                    name: asset.name.clone(),
                    body: k,
                    t_body_geom: DAffine3::from_rotation_translation(g.quat, g.pos),
                    color: g.color(&mjcf),
                    mesh,
                });
            }
        }
        Ok(Some(VisualModel { model, offsets, geoms }))
    }

    /// Each body's pose in the base frame at `q`, on `kin`'s DH frames: frame `k` times body `k`'s offset.
    pub fn body_poses(&self, kin: &Kinematics, q: &Joints) -> [DAffine3; 7] {
        let frames = kin.frames(q);
        std::array::from_fn(|k| {
            frames.get(k).copied().unwrap_or(DAffine3::IDENTITY)
                * self.offsets.get(k).copied().unwrap_or(DAffine3::IDENTITY)
        })
    }
}
