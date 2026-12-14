//! Geometry against three.js 0.187 (`tests/fixtures/three-0.187.json`): every vertex coordinate exactly, and every index, for
//! a box, a cone and a sphere built and transformed as megatron builds them; and the 3DS reader against `TDSLoader`.

use proptest::prelude::*;
use serde_json::Value;
use vision_vcmx::geometry::{Geometry, read_tds};

fn fixture() -> Value {
    serde_json::from_str(include_str!("fixtures/three-0.187.json")).unwrap()
}

fn floats(v: &Value) -> Vec<f32> {
    v.as_array().unwrap().iter().map(|x| x.as_f64().unwrap() as f32).collect()
}

fn ints(v: &Value) -> Vec<u32> {
    v.as_array().unwrap().iter().map(|x| x.as_u64().unwrap() as u32).collect()
}

fn args(v: &Value) -> Vec<f64> {
    v["args"].as_array().unwrap().iter().map(|x| x.as_f64().unwrap()).collect()
}

fn assert_vertices(got: &Geometry, want: &Value, what: &str) {
    let want = floats(&want["positions"]);
    assert_eq!(got.positions.len(), want.len(), "{what}: vertex count");
    // Equal as numbers: JSON writes −0 as 0, so the fixture can't tell them apart; every other bit must match.
    let off: Vec<usize> = (0..want.len()).filter(|&i| got.positions[i] != want[i]).collect();
    assert!(off.is_empty(), "{what}: {} coordinates differ, first at {}", off.len(), off[0]);
}

#[test]
fn box_cone_and_sphere_match_three() {
    let f = fixture();
    let g = &f["geometry"];
    let [l, w, h] = args(&g["box"])[..] else { panic!() };
    let cuboid = Geometry::cuboid(l, w, h).translate(l / 2.0, w / 2.0, h / 2.0);
    assert_vertices(&cuboid, &g["box"], "box");
    assert_eq!(Geometry::cuboid(1.0, 1.0, 1.0).index.unwrap(), ints(&g["box"]["index"]));
    let [top, bottom, height] = args(&g["cone"])[..] else { panic!() };
    let cone = Geometry::cylinder(top, bottom, height, 24).rotate_x(std::f64::consts::PI / 2.0).translate(
        0.0,
        0.0,
        height / 2.0,
    );
    assert_vertices(&cone, &g["cone"], "cone");
    assert_eq!(Geometry::cylinder(top, bottom, height, 24).index.unwrap(), ints(&g["cone"]["index"]));
    let sphere = Geometry::sphere(args(&g["sphere"])[0], 20, 12);
    assert_vertices(&sphere, &g["sphere"], "sphere");
    assert_eq!(sphere.index.unwrap(), ints(&g["sphere"]["index"]));
}

#[test]
fn a_cylinder_without_a_top_has_no_top_cap() {
    let open = Geometry::cylinder(0.0, 5.0, 10.0, 24);
    let closed = Geometry::cylinder(5.0, 5.0, 10.0, 24);
    assert_eq!(closed.positions.len() - open.positions.len(), 3 * (24 + 25), "a cap is 24 centres and 25 rim points");
}

fn tds_file() -> Vec<u8> {
    use base64_lite::decode;
    decode(fixture()["tds"]["file"].as_str().unwrap())
}

mod base64_lite {
    /// Standard base64, for the fixture's 3DS file.
    pub fn decode(s: &str) -> Vec<u8> {
        let value = |c: u8| match c {
            b'A'..=b'Z' => c - b'A',
            b'a'..=b'z' => c - b'a' + 26,
            b'0'..=b'9' => c - b'0' + 52,
            b'+' => 62,
            _ => 63,
        };
        let digits: Vec<u8> = s.bytes().filter(|&c| c != b'=').map(value).collect();
        digits
            .chunks(4)
            .flat_map(|c| {
                let n = c.iter().enumerate().fold(0u32, |n, (i, &d)| n | u32::from(d) << (18 - 6 * i));
                let bytes = [(n >> 16) as u8, (n >> 8) as u8, n as u8];
                bytes.into_iter().take(c.len() - 1)
            })
            .collect()
    }
}

#[test]
fn a_3ds_mesh_reads_as_tdsloader_reads_it() {
    let f = fixture();
    let t = &f["tds"];
    let tds = read_tds(&tds_file()).unwrap();
    assert_eq!(tds.scale, t["scale"].as_f64().unwrap());
    assert_eq!(tds.meshes.len(), 1);
    let mesh = &tds.meshes[0];
    assert_eq!(mesh.name, t["name"].as_str().unwrap());
    assert_vertices(&mesh.geometry, t, "3DS");
    assert_eq!(mesh.geometry.index.clone().unwrap(), ints(&t["index"]));
    let q = mesh.quaternion;
    let want: Vec<f64> = t["position"]
        .as_array()
        .unwrap()
        .iter()
        .chain(t["quaternion"].as_array().unwrap())
        .chain(t["scale3"].as_array().unwrap())
        .map(|x| x.as_f64().unwrap())
        .collect();
    let got = [
        mesh.position.x,
        mesh.position.y,
        mesh.position.z,
        q.x,
        q.y,
        q.z,
        q.w,
        mesh.scale.x,
        mesh.scale.y,
        mesh.scale.z,
    ];
    assert_eq!(got.to_vec(), want);
}

#[test]
fn a_truncated_3ds_file_never_panics() {
    let file = tds_file();
    for cut in 0..file.len() {
        let _ = read_tds(&file[..cut]);
    }
    assert!(read_tds(&file[..4]).is_err(), "a file shorter than a chunk header fails, as TDSLoader throws");
    assert_eq!(read_tds(b"\x00\x00\x06\x00\x00\x00").unwrap().meshes.len(), 0, "not a 3DS file: no meshes");
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(std::env::var("PROPTEST_CASES").ok().and_then(|v| v.parse().ok()).unwrap_or(2_000)))]

    #[test]
    fn random_bytes_never_panic(bytes in proptest::collection::vec(any::<u8>(), 0..256)) {
        let _ = read_tds(&bytes);
    }

    #[test]
    fn mutated_3ds_files_never_panic(at in 0usize..200, byte in any::<u8>()) {
        let mut file = tds_file();
        let at = at % file.len();
        file[at] = byte;
        let _ = read_tds(&file);
    }
}
