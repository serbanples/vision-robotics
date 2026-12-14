//! `station.glb`, read back: a valid glTF 2.0 binary with one node per equipment box (none for objects or robots),
//! consistent accessors, every node's mesh where its box is, and the same bytes every time.

mod common;

use common::{box_feature, component, layout_archive_with, layout_rsc, local_archive, robot};
use serde_json::Value;
use vision_vcmx::{Archive, Import, Layout, Limits, Station, StationOptions};

struct Glb {
    json: Value,
    bin: Vec<u8>,
}

fn u32_at(b: &[u8], at: usize) -> usize {
    u32::from_le_bytes(b[at..at + 4].try_into().unwrap()) as usize
}

fn read(bytes: &[u8]) -> Glb {
    assert_eq!(&bytes[..4], b"glTF");
    assert_eq!(u32_at(bytes, 4), 2, "version 2");
    assert_eq!(u32_at(bytes, 8), bytes.len(), "the header's length");
    let json_len = u32_at(bytes, 12);
    assert_eq!(&bytes[16..20], b"JSON");
    assert_eq!(json_len % 4, 0);
    let json: Value = serde_json::from_slice(&bytes[20..20 + json_len]).unwrap();
    let at = 20 + json_len;
    let bin_len = u32_at(bytes, at);
    assert_eq!(&bytes[at + 4..at + 8], b"BIN\0");
    assert_eq!(at + 8 + bin_len, bytes.len());
    assert_eq!(json["buffers"][0]["byteLength"].as_u64().unwrap() as usize, bin_len);
    Glb { json, bin: bytes[at + 8..].to_vec() }
}

impl Glb {
    fn view(&self, accessor: &Value) -> &[u8] {
        let view = &self.json["bufferViews"][accessor["bufferView"].as_u64().unwrap() as usize];
        let offset = view["byteOffset"].as_u64().unwrap() as usize;
        &self.bin[offset..offset + view["byteLength"].as_u64().unwrap() as usize]
    }

    fn floats(&self, accessor: &Value) -> Vec<f32> {
        self.view(accessor).chunks(4).map(|c| f32::from_le_bytes(c.try_into().unwrap())).collect()
    }

    fn ints(&self, accessor: &Value) -> Vec<u32> {
        self.view(accessor).chunks(4).map(|c| u32::from_le_bytes(c.try_into().unwrap())).collect()
    }
}

/// Checks every node against its equipment box, and returns the node count.
fn check(import: &Import) -> usize {
    let bytes = import.glb();
    assert_eq!(bytes, import.glb(), "the same bytes every time");
    let glb = read(&bytes);
    let j = &glb.json;
    assert_eq!(j["asset"]["version"], "2.0");
    let equipment: Vec<_> = import.station.equipment().collect();
    let nodes = j["nodes"].as_array().unwrap();
    assert_eq!(nodes.len(), equipment.len(), "one node per equipment box");
    let mut worst = 0.0f64;
    for (node, b) in nodes.iter().zip(&equipment) {
        assert_eq!(node["name"], b.id.as_str());
        let primitive = &j["meshes"][node["mesh"].as_u64().unwrap() as usize]["primitives"][0];
        let position = &j["accessors"][primitive["attributes"]["POSITION"].as_u64().unwrap() as usize];
        let p = glb.floats(position);
        assert_eq!(p.len(), 3 * position["count"].as_u64().unwrap() as usize);
        let (mut lo, mut hi) = ([f32::INFINITY; 3], [f32::NEG_INFINITY; 3]);
        for v in p.chunks(3) {
            for i in 0..3 {
                lo[i] = lo[i].min(v[i]);
                hi[i] = hi[i].max(v[i]);
            }
        }
        let bound = |k: &str| -> Vec<f32> {
            position[k].as_array().unwrap().iter().map(|x| x.as_f64().unwrap() as f32).collect()
        };
        assert_eq!((bound("min"), bound("max")), (lo.to_vec(), hi.to_vec()), "{}: accessor bounds", b.id);
        if let Some(i) = primitive.get("indices") {
            let index = glb.ints(&j["accessors"][i.as_u64().unwrap() as usize]);
            assert!(
                index.len().is_multiple_of(3) && index.iter().all(|&k| (k as usize) < p.len() / 3),
                "{}: indices",
                b.id
            );
        }
        // The box's centre is the mesh's local centre, placed by the node's matrix (metres) and scaled to mm.
        let m: Vec<f64> = node["matrix"].as_array().unwrap().iter().map(|x| x.as_f64().unwrap()).collect();
        let c: Vec<f64> = (0..3).map(|i| (f64::from(lo[i]) + f64::from(hi[i])) / 2.0).collect();
        for r in 0..3 {
            let world = (m[r] * c[0] + m[4 + r] * c[1] + m[8 + r] * c[2] + m[12 + r]) * 1000.0;
            worst = worst.max((world - b.transform[12 + r]).abs());
        }
    }
    assert!(worst < 1e-6, "a node's mesh is {worst:e} mm from its box");
    nodes.len()
}

#[test]
fn a_small_station() {
    let scene = component(10, "Plate", "Plate.vcmx", [100.0, 200.0, 0.0], &box_feature("100", 50.0, 10.0, ""), "")
        + &component(20, "Cube", "Cube.vcmx", [0.0; 3], &box_feature("10", 10.0, 10.0, ""), "")
        + &robot(5, &component(70, "Gripper", "Gripper.vcmx", [0.0; 3], &box_feature("20", 20.0, 40.0, ""), ""));
    let archive = Archive::from_bytes(&layout_archive_with(&layout_rsc(&scene), &[]), &Limits::DEFAULT).unwrap();
    let import = Station::build(&Layout::read(&archive).unwrap(), &archive, &StationOptions::default()).unwrap();
    assert_eq!(check(&import), 1, "the plate only: not the cube (an object), the robot or its tool");
}

#[test]
#[ignore = "needs the lab station data, which is not public"]
fn the_real_station() {
    let archive = Archive::read(&local_archive("DIGITAL_TWIN.vcmx")).unwrap();
    let import = Station::build(&Layout::read(&archive).unwrap(), &archive, &StationOptions::default()).unwrap();
    assert_eq!(check(&import), 154);
    println!("station.glb: {} bytes", import.glb().len());
}
