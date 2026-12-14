//! `station.glb`: the equipment's meshes as a glTF 2.0 binary. Objects are drawn from their boxes and robots come from
//! Menagerie, so neither is here.
//!
//! One node per equipment box, named by the box's id, whose matrix is the mesh's world matrix in metres (the scene's
//! root scale is 0.001) and whose mesh holds its `f32` vertices in local millimetres. Normals are left out, which glTF
//! defines as flat shading. Colours are megatron's, converted from sRGB to glTF's linear factors. The bytes depend only
//! on the station, so a second import writes the same file.

use serde_json::json;

use crate::station::{BoxKind, Import};

/// glTF's component types and buffer targets.
const FLOAT: u32 = 5126;
const UNSIGNED_INT: u32 = 5125;
const ARRAY_BUFFER: u32 = 34962;
const ELEMENT_ARRAY_BUFFER: u32 = 34963;

fn linear(c: u8) -> f64 {
    let c = f64::from(c) / 255.0;
    if c <= 0.04045 { c / 12.92 } else { ((c + 0.055) / 1.055).powf(2.4) }
}

fn rgb(hex: &str) -> [f64; 3] {
    let channel = |i: usize| hex.get(1 + 2 * i..3 + 2 * i).and_then(|h| u8::from_str_radix(h, 16).ok()).unwrap_or(0);
    [linear(channel(0)), linear(channel(1)), linear(channel(2))]
}

impl Import {
    /// `station.glb`'s bytes.
    pub fn glb(&self) -> Vec<u8> {
        let mut bin: Vec<u8> = Vec::new();
        let (mut nodes, mut meshes, mut accessors, mut views, mut materials) =
            (Vec::new(), Vec::new(), Vec::new(), Vec::new(), Vec::<String>::new());
        let mut view = |bin: &mut Vec<u8>, bytes: &[u8], target: u32| {
            let offset = bin.len();
            bin.extend_from_slice(bytes);
            while !bin.len().is_multiple_of(4) {
                bin.push(0);
            }
            views.push(json!({"buffer": 0, "byteOffset": offset, "byteLength": bytes.len(), "target": target}));
            views.len() - 1
        };
        for (b, &object) in self.station.boxes.iter().zip(&self.box_objects) {
            if b.kind != BoxKind::Equipment {
                continue;
            }
            let Some(o) = self.scene.object(object) else { continue };
            let Some(mesh) = &o.mesh else { continue };
            let positions = &mesh.geometry.positions;
            if positions.len() < 3 {
                continue;
            }
            let bytes: Vec<u8> = positions.iter().flat_map(|v| v.to_le_bytes()).collect();
            let position_view = view(&mut bin, &bytes, ARRAY_BUFFER);
            let (mut min, mut max) = ([f32::INFINITY; 3], [f32::NEG_INFINITY; 3]);
            for p in positions.as_chunks::<3>().0 {
                for ((lo, hi), v) in min.iter_mut().zip(max.iter_mut()).zip(p) {
                    *lo = lo.min(*v);
                    *hi = hi.max(*v);
                }
            }
            accessors.push(json!({
                "bufferView": position_view, "componentType": FLOAT, "count": positions.len() / 3, "type": "VEC3",
                "min": min, "max": max,
            }));
            let mut primitive = serde_json::Map::new();
            primitive.insert("attributes".to_owned(), json!({"POSITION": accessors.len() - 1}));
            if let Some(index) = mesh.geometry.index.as_ref().filter(|i| !i.is_empty()) {
                let bytes: Vec<u8> = index.iter().flat_map(|v| v.to_le_bytes()).collect();
                let index_view = view(&mut bin, &bytes, ELEMENT_ARRAY_BUFFER);
                accessors.push(json!({
                    "bufferView": index_view, "componentType": UNSIGNED_INT, "count": index.len(), "type": "SCALAR",
                }));
                primitive.insert("indices".to_owned(), json!(accessors.len() - 1));
            }
            let material = materials.iter().position(|m| *m == mesh.color).unwrap_or_else(|| {
                materials.push(mesh.color.clone());
                materials.len() - 1
            });
            primitive.insert("material".to_owned(), json!(material));
            meshes.push(json!({"name": b.id, "primitives": [primitive]}));
            nodes.push(json!({"name": b.id, "mesh": meshes.len() - 1, "matrix": o.world.0}));
        }
        let materials: Vec<_> = materials
            .iter()
            .map(|hex| {
                let [r, g, b] = rgb(hex);
                json!({
                    "name": hex, "doubleSided": true,
                    "pbrMetallicRoughness": {"baseColorFactor": [r, g, b, 1.0], "metallicFactor": 0.18, "roughnessFactor": 0.58},
                })
            })
            .collect();
        let gltf = json!({
            "asset": {"version": "2.0", "generator": "vision-vcmx"},
            "scene": 0,
            "scenes": [{"name": "equipment", "nodes": (0..nodes.len()).collect::<Vec<_>>()}],
            "nodes": nodes, "meshes": meshes, "materials": materials, "accessors": accessors, "bufferViews": views,
            "buffers": [{"byteLength": bin.len()}],
        });
        let mut text = gltf.to_string().into_bytes();
        while !text.len().is_multiple_of(4) {
            text.push(b' ');
        }
        let total = 12 + 8 + text.len() + 8 + bin.len();
        let mut out = Vec::with_capacity(total);
        out.extend_from_slice(b"glTF");
        out.extend_from_slice(&2u32.to_le_bytes());
        out.extend_from_slice(&(total as u32).to_le_bytes());
        out.extend_from_slice(&(text.len() as u32).to_le_bytes());
        out.extend_from_slice(b"JSON");
        out.extend_from_slice(&text);
        out.extend_from_slice(&(bin.len() as u32).to_le_bytes());
        out.extend_from_slice(b"BIN\0");
        out.extend_from_slice(&bin);
        out
    }
}
