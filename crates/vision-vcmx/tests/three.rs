//! The three.js port against values three.js 0.187 computed (`tests/fixtures/three-0.187.json`, written by
//! `tools/export_three_fixture.mjs`). Bit for bit where no sine or cosine is involved, else within 1 ulp-scale.

use serde_json::Value;
use vision_vcmx::three::{Box3, Matrix4, Quaternion, Vector3};

fn fixture() -> Value {
    serde_json::from_str(include_str!("fixtures/three-0.187.json")).unwrap()
}

fn arr<const N: usize>(v: &Value) -> [f64; N] {
    let a: Vec<f64> = v.as_array().unwrap().iter().map(|x| x.as_f64().unwrap()).collect();
    a.try_into().unwrap()
}

fn m(v: &Value) -> Matrix4 {
    Matrix4(arr(v))
}

fn assert_bits(got: &[f64], want: &[f64], what: &str) {
    for (i, (g, w)) in got.iter().zip(want).enumerate() {
        assert!(g == w, "{what}[{i}]: {g:e} vs three.js {w:e}");
    }
}

#[test]
fn multiply_and_invert_are_bit_identical() {
    let f = fixture();
    let ab = m(&f["multiply"]["a"]).multiply(&m(&f["multiply"]["b"]));
    assert_bits(&ab.0, &arr::<16>(&f["multiply"]["ab"]), "a·b");
    assert_bits(&m(&f["invert"]["m"]).invert().0, &arr::<16>(&f["invert"]["inverse"]), "inverse");
    assert_eq!(Matrix4([0.0; 16]).invert(), Matrix4([0.0; 16]), "a singular matrix inverts to zeros");
}

#[test]
fn decompose_and_compose_match_for_a_rotation_a_mirror_and_a_scale() {
    let f = fixture();
    for case in ["rotation", "mirror", "scale"] {
        let c = &f["decompose"][case];
        let (p, q, s) = m(&c["m"]).decompose();
        assert_bits(&p.to_array(), &arr::<3>(&c["position"]), &format!("{case} position"));
        assert_bits(&[q.x, q.y, q.z, q.w], &arr::<4>(&c["quaternion"]), &format!("{case} quaternion"));
        assert_bits(&s.to_array(), &arr::<3>(&c["scale"]), &format!("{case} scale"));
        assert_bits(&Matrix4::compose(p, q, s).0, &arr::<16>(&c["composed"]), &format!("{case} composed"));
    }
    assert!(f["decompose"]["mirror"]["scale"][0].as_f64().unwrap() < 0.0, "a mirror is a negative x scale");
}

#[test]
fn quaternion_from_matrix_takes_each_branch() {
    let f = fixture();
    for (i, c) in f["quaternion"].as_array().unwrap().iter().enumerate() {
        let q = Quaternion::from_rotation_matrix(&m(&c["m"]));
        assert_bits(&[q.x, q.y, q.z, q.w], &arr::<4>(&c["q"]), &format!("branch {i}"));
    }
    let e = &f["euler"];
    let q = Quaternion::from_euler_xyz(0.0, 0.0, e["z"].as_f64().unwrap());
    assert_bits(&[q.x, q.y, q.z, q.w], &arr::<4>(&e["q"]), "euler");
}

#[test]
fn box_apply_matrix4() {
    let f = fixture();
    let b = Box3 { min: Vector3::new(-1.0, -2.0, -3.0), max: Vector3::new(4.0, 5.0, 6.0) }
        .apply_matrix4(&m(&f["box3"]["m"]));
    assert_bits(&b.min.to_array(), &arr::<3>(&f["box3"]["min"]), "min");
    assert_bits(&b.max.to_array(), &arr::<3>(&f["box3"]["max"]), "max");
    assert!(Box3::EMPTY.apply_matrix4(&Matrix4::IDENTITY).is_empty());
}
