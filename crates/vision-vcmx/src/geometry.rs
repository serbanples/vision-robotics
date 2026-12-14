//! Geometry as three.js 0.187 builds it: vertex positions stored as `f32` (`Float32BufferAttribute`), so every
//! transform rounds them again, and bounding boxes computed from the stored values. Box, cylinder and sphere follow
//! `BoxGeometry.js`, `CylinderGeometry.js` and `SphereGeometry.js`; 3DS meshes follow `TDSLoader.js`.

use std::f64::consts::PI;

use crate::three::{Box3, Matrix4, Quaternion, Vector3};

/// A triangle mesh: positions as `f32` triples, and triangle indices if it has them.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Geometry {
    /// `x, y, z` per vertex.
    pub positions: Vec<f32>,
    /// Three vertex indices per triangle.
    pub index: Option<Vec<u32>>,
}

fn f32s(values: &[f64]) -> Vec<f32> {
    values.iter().map(|&v| v as f32).collect()
}

impl Geometry {
    /// The vertices, widened to `f64` as JavaScript reads a `Float32Array`.
    pub fn vertices(&self) -> impl Iterator<Item = Vector3> + '_ {
        self.positions
            .as_chunks::<3>()
            .0
            .iter()
            .map(|[x, y, z]| Vector3::new(f64::from(*x), f64::from(*y), f64::from(*z)))
    }

    /// `applyMatrix4`: every vertex transformed in `f64`, then stored as `f32` again.
    pub fn apply_matrix4(mut self, m: &Matrix4) -> Geometry {
        let transformed: Vec<f64> = self.vertices().flat_map(|v| v.apply_matrix4(m).to_array()).collect();
        self.positions = f32s(&transformed);
        self
    }

    /// `translate(x, y, z)`.
    pub fn translate(self, x: f64, y: f64, z: f64) -> Geometry {
        self.apply_matrix4(&Matrix4::translation(x, y, z))
    }

    /// `rotateX(angle)`.
    pub fn rotate_x(self, angle: f64) -> Geometry {
        self.apply_matrix4(&Matrix4::rotation_x(angle))
    }

    /// `computeBoundingBox`.
    pub fn bounding_box(&self) -> Box3 {
        Box3::from_points(self.vertices())
    }

    /// `new BoxGeometry(width, height, depth)`, one segment per side, centred on the origin.
    pub fn cuboid(width: f64, height: f64, depth: f64) -> Geometry {
        let mut vertices: Vec<f64> = Vec::new();
        let mut index = Vec::new();
        let mut count = 0u32;
        // buildPlane(u, v, w, udir, vdir, width, height, depth), axes as 0 = x, 1 = y, 2 = z.
        let mut plane = |u: usize, v: usize, w: usize, udir: f64, vdir: f64, pw: f64, ph: f64, pd: f64| {
            let (half_w, half_h, half_d) = (pw / 2.0, ph / 2.0, pd / 2.0);
            for iy in 0..2 {
                let y = f64::from(iy) * ph - half_h;
                for ix in 0..2 {
                    let x = f64::from(ix) * pw - half_w;
                    let mut vector = [0.0; 3];
                    if let Some(slot) = vector.get_mut(u) {
                        *slot = x * udir;
                    }
                    if let Some(slot) = vector.get_mut(v) {
                        *slot = y * vdir;
                    }
                    if let Some(slot) = vector.get_mut(w) {
                        *slot = half_d;
                    }
                    vertices.extend(vector);
                }
            }
            let (a, b, c, d) = (count, count + 2, count + 3, count + 1);
            index.extend([a, b, d, b, c, d]);
            count += 4;
        };
        plane(2, 1, 0, -1.0, -1.0, depth, height, width);
        plane(2, 1, 0, 1.0, -1.0, depth, height, -width);
        plane(0, 2, 1, 1.0, 1.0, width, depth, height);
        plane(0, 2, 1, 1.0, -1.0, width, depth, -height);
        plane(0, 1, 2, 1.0, -1.0, width, height, depth);
        plane(0, 1, 2, -1.0, -1.0, width, height, -depth);
        Geometry { positions: f32s(&vertices), index: Some(index) }
    }

    /// `new CylinderGeometry(radiusTop, radiusBottom, height, radialSegments)`: one height segment, closed, its axis
    /// along y.
    pub fn cylinder(radius_top: f64, radius_bottom: f64, height: f64, radial_segments: u32) -> Geometry {
        let segments = radial_segments;
        let theta_length = PI * 2.0;
        let half = height / 2.0;
        let mut vertices: Vec<f64> = Vec::new();
        let mut index = Vec::new();
        let mut rows: Vec<Vec<u32>> = Vec::new();
        let mut next = 0u32;
        for y in 0..=1u32 {
            let v = f64::from(y);
            let radius = v * (radius_bottom - radius_top) + radius_top;
            let mut row = Vec::new();
            for x in 0..=segments {
                let u = f64::from(x) / f64::from(segments);
                let theta = u * theta_length;
                vertices.extend([radius * theta.sin(), -v * height + half, radius * theta.cos()]);
                row.push(next);
                next += 1;
            }
            rows.push(row);
        }
        let at = |y: usize, x: u32| rows.get(y).and_then(|r| r.get(x as usize)).copied().unwrap_or(0);
        for x in 0..segments {
            let (a, b, c, d) = (at(0, x), at(1, x), at(1, x + 1), at(0, x + 1));
            if radius_top > 0.0 {
                index.extend([a, b, d]);
            }
            if radius_bottom > 0.0 {
                index.extend([b, c, d]);
            }
        }
        for top in [true, false] {
            let radius = if top { radius_top } else { radius_bottom };
            if radius <= 0.0 || radius.is_nan() {
                continue;
            }
            let sign = if top { 1.0 } else { -1.0 };
            let center_start = next;
            for _ in 1..=segments {
                vertices.extend([0.0, half * sign, 0.0]);
                next += 1;
            }
            let center_end = next;
            for x in 0..=segments {
                let theta = f64::from(x) / f64::from(segments) * theta_length;
                vertices.extend([radius * theta.sin(), half * sign, radius * theta.cos()]);
                next += 1;
            }
            for x in 0..segments {
                let (c, i) = (center_start + x, center_end + x);
                index.extend(if top { [i, i + 1, c] } else { [i + 1, i, c] });
            }
        }
        Geometry { positions: f32s(&vertices), index: Some(index) }
    }

    /// `new SphereGeometry(radius, widthSegments, heightSegments)`.
    pub fn sphere(radius: f64, width_segments: u32, height_segments: u32) -> Geometry {
        let (ws, hs) = (width_segments.max(3), height_segments.max(2));
        let mut vertices: Vec<f64> = Vec::new();
        let mut grid: Vec<Vec<u32>> = Vec::new();
        let mut next = 0u32;
        for iy in 0..=hs {
            let v = f64::from(iy) / f64::from(hs);
            let theta = v * PI;
            let y = radius * theta.cos();
            let ring = (radius * radius - y * y).sqrt();
            let mut row = Vec::new();
            for ix in 0..=ws {
                let phi = f64::from(ix) / f64::from(ws) * (PI * 2.0);
                vertices.extend([-ring * phi.cos(), y, ring * phi.sin()]);
                row.push(next);
                next += 1;
            }
            grid.push(row);
        }
        let at = |y: u32, x: u32| grid.get(y as usize).and_then(|r| r.get(x as usize)).copied().unwrap_or(0);
        let mut index = Vec::new();
        for iy in 0..hs {
            for ix in 0..ws {
                let (a, b, c, d) = (at(iy, ix + 1), at(iy, ix), at(iy + 1, ix), at(iy + 1, ix + 1));
                if iy != 0 {
                    index.extend([a, b, d]);
                }
                if iy != hs - 1 {
                    index.extend([b, c, d]);
                }
            }
        }
        Geometry { positions: f32s(&vertices), index: Some(index) }
    }
}

// --- 3DS ---

/// A mesh read from a 3DS file, with its own transform (from the file's mesh matrix).
#[derive(Debug, Clone, PartialEq)]
pub struct TdsMesh {
    /// The mesh's name in the file.
    pub name: String,
    /// Its geometry, in its own frame.
    pub geometry: Geometry,
    /// Its position.
    pub position: Vector3,
    /// Its rotation.
    pub quaternion: Quaternion,
    /// Its scale.
    pub scale: Vector3,
}

/// What `TDSLoader.parse` gives: a group, scaled by the file's master scale, holding its meshes.
#[derive(Debug, Clone, PartialEq)]
pub struct Tds {
    /// The group's scale.
    pub scale: f64,
    /// The meshes, in file order.
    pub meshes: Vec<TdsMesh>,
}

const M3DMAGIC: u16 = 0x4D4D;
const MLIBMAGIC: u16 = 0x3DAA;
const CMAGIC: u16 = 0xC23D;
const MDATA: u16 = 0x3D3D;
const MASTER_SCALE: u16 = 0x0100;
const NAMED_OBJECT: u16 = 0x4000;
const N_TRI_OBJECT: u16 = 0x4100;
const POINT_ARRAY: u16 = 0x4110;
const FACE_ARRAY: u16 = 0x4120;
const MSH_MAT_GROUP: u16 = 0x4130;
const TEX_VERTS: u16 = 0x4140;
const MESH_MATRIX: u16 = 0x4160;

/// Why a 3DS file couldn't be read: a read past its end where `TDSLoader` throws.
#[derive(Debug, Clone, PartialEq, Eq, thiserror::Error)]
#[error("the 3DS data ends early ({0})")]
pub struct TdsError(pub &'static str);

struct Chunk<'a> {
    data: &'a [u8],
    position: usize,
    id: u16,
    size: usize,
    end: usize,
}

impl<'a> Chunk<'a> {
    fn new(data: &'a [u8], position: usize) -> Result<Chunk<'a>, TdsError> {
        let mut c = Chunk { data, position, id: 0, size: 0, end: 0 };
        c.id = c.word()?;
        c.size = c.dword()? as usize;
        c.end = position.saturating_add(c.size);
        Ok(c)
    }

    /// `readChunk`: the next sub-chunk, or none at the end or where its header can't be read. A chunk of size 0 would
    /// make `TDSLoader` loop forever; here it ends the chunk.
    fn next(&mut self) -> Option<Chunk<'a>> {
        if self.position >= self.end {
            return None;
        }
        let next = Chunk::new(self.data, self.position).ok()?;
        if next.size == 0 {
            self.position = self.end;
            return None;
        }
        self.position += next.size;
        Some(next)
    }

    fn bytes<const N: usize>(&mut self, what: &'static str) -> Result<[u8; N], TdsError> {
        let b = self
            .position
            .checked_add(N)
            .and_then(|end| self.data.get(self.position..end))
            .and_then(|s| <[u8; N]>::try_from(s).ok())
            .ok_or(TdsError(what))?;
        self.position += N;
        Ok(b)
    }

    fn byte(&mut self) -> Result<u8, TdsError> {
        Ok(self.bytes::<1>("a byte")?[0])
    }

    fn word(&mut self) -> Result<u16, TdsError> {
        Ok(u16::from_le_bytes(self.bytes("a 16-bit word")?))
    }

    fn dword(&mut self) -> Result<u32, TdsError> {
        Ok(u32::from_le_bytes(self.bytes("a 32-bit word")?))
    }

    /// `readFloat`: past the end it gives `undefined` (NaN once stored) without moving, as `TDSLoader` does.
    fn float(&mut self) -> f64 {
        self.bytes::<4>("a float").map_or(f64::NAN, |b| f64::from(f32::from_le_bytes(b)))
    }

    fn string(&mut self) -> Result<String, TdsError> {
        let mut s = String::new();
        loop {
            match self.byte()? {
                0 => return Ok(s),
                c => s.push(char::from(c)),
            }
        }
    }
}

/// Reads a 3DS file as `TDSLoader.parse` does. Materials are not read: megatron gives every mesh its own colour.
pub fn read_tds(data: &[u8]) -> Result<Tds, TdsError> {
    let mut out = Tds { scale: 1.0, meshes: Vec::new() };
    let mut chunk = Chunk::new(data, 0)?;
    if ![MLIBMAGIC, CMAGIC, M3DMAGIC].contains(&chunk.id) {
        return Ok(out);
    }
    while let Some(mut next) = chunk.next() {
        if next.id == MDATA {
            while let Some(mut item) = next.next() {
                match item.id {
                    MASTER_SCALE => out.scale = item.float(),
                    NAMED_OBJECT => {
                        let name = item.string()?;
                        while let Some(mut object) = item.next() {
                            if object.id == N_TRI_OBJECT {
                                let mut mesh = read_mesh(&mut object)?;
                                mesh.name.clone_from(&name);
                                out.meshes.push(mesh);
                            }
                        }
                    }
                    _ => {}
                }
            }
        }
    }
    Ok(out)
}

fn read_mesh(chunk: &mut Chunk) -> Result<TdsMesh, TdsError> {
    let mut mesh = TdsMesh {
        name: "mesh".to_owned(),
        geometry: Geometry::default(),
        position: Vector3::default(),
        quaternion: Quaternion::IDENTITY,
        scale: Vector3::new(1.0, 1.0, 1.0),
    };
    let mut has_positions = false;
    while let Some(mut next) = chunk.next() {
        match next.id {
            POINT_ARRAY => {
                let points = next.word()?;
                let mut vertices = Vec::with_capacity(usize::from(points) * 3);
                for _ in 0..usize::from(points) * 3 {
                    vertices.push(next.float());
                }
                mesh.geometry.positions = f32s(&vertices);
                has_positions = true;
            }
            FACE_ARRAY => {
                let faces = next.word()?;
                let mut index = Vec::with_capacity(usize::from(faces) * 3);
                for _ in 0..faces {
                    for _ in 0..3 {
                        index.push(u32::from(next.word()?));
                    }
                    next.word()?;
                }
                mesh.geometry.index = Some(index);
                while next.position < next.end {
                    let Some(mut sub) = next.next() else { return Err(TdsError("a face material group")) };
                    if sub.id == MSH_MAT_GROUP {
                        sub.string()?;
                        let count = sub.word()?;
                        for _ in 0..count {
                            sub.word()?;
                        }
                    }
                }
            }
            TEX_VERTS => {
                let texels = next.word()?;
                for _ in 0..usize::from(texels) * 2 {
                    next.float();
                }
            }
            MESH_MATRIX => {
                let v: Vec<f64> = (0..12).map(|_| next.float()).collect();
                let at = |i: usize| v.get(i).copied().unwrap_or(f64::NAN);
                let matrix = Matrix4([
                    at(0),
                    at(6),
                    at(3),
                    at(9),
                    at(2),
                    at(8),
                    at(5),
                    at(11),
                    at(1),
                    at(7),
                    at(4),
                    at(10),
                    0.0,
                    0.0,
                    0.0,
                    1.0,
                ])
                .transpose();
                if has_positions {
                    mesh.geometry = std::mem::take(&mut mesh.geometry).apply_matrix4(&matrix.invert());
                }
                (mesh.position, mesh.quaternion, mesh.scale) = matrix.decompose();
            }
            _ => {}
        }
    }
    Ok(mesh)
}
