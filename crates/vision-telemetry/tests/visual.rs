#![allow(clippy::unwrap_used, clippy::panic, clippy::indexing_slicing, missing_docs)]

mod common;

use std::path::Path;

use ur_kinematics::{DAffine3, DVec3, DhParams, Kinematics};
use vision_mjcf::Model;
use vision_telemetry::TelemetryError;
use vision_telemetry::visual::{Mesh, VisualModel, model_path};
use vision_types::ArmModel;

const CUBE: &str = "\
v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nv 0 0 1\nv 1 0 1\nv 1 1 1\nv 0 1 1
f 1 3 2\nf 1 4 3\nf 5 6 7\nf 5 7 8\nf 1 2 6\nf 1 6 5\nf 2 3 7\nf 2 7 6\nf 3 4 8\nf 3 8 7\nf 4 1 5\nf 4 5 8
";

/// The OBJ's own positions and corner normals, read independently of `Mesh`.
struct Raw {
    triangles: Vec<[[f32; 3]; 3]>,
    normals: Vec<[[f32; 3]; 3]>,
}

fn raw(path: &Path) -> Raw {
    let (mut v, mut n, mut triangles, mut normals) = (Vec::new(), Vec::new(), Vec::new(), Vec::new());
    for line in std::fs::read_to_string(path).unwrap().lines() {
        let w: Vec<&str> = line.split_whitespace().collect();
        let xyz = |w: &[&str]| [0, 1, 2].map(|i| w[i + 1].parse::<f64>().unwrap() as f32);
        match w.first() {
            Some(&"v") => v.push(xyz(&w)),
            Some(&"vn") => n.push(xyz(&w)),
            Some(&"f") => {
                let c: Vec<Vec<usize>> =
                    w[1..].iter().map(|c| c.split('/').map(|x| x.parse::<usize>().unwrap_or(0)).collect()).collect();
                triangles.push([0, 1, 2].map(|i| v[c[i][0] - 1]));
                normals.push([0, 1, 2].map(|i| n[c[i][2] - 1]));
            }
            _ => {}
        }
    }
    Raw { triangles, normals }
}

#[test]
fn the_weld_keeps_every_triangle_and_its_corners() {
    let dir = common::menagerie();
    for (model, triangles) in [(ArmModel::Ur5e, 121_783), (ArmModel::Ur10e, 129_619)] {
        let mjcf = Model::read(&model_path(model, &dir).unwrap()).unwrap();
        let (mut count, mut vertices, mut corners) = (0, 0, 0);
        for asset in &mjcf.meshes {
            let mesh = Mesh::read_obj(&asset.path, asset.scale).unwrap();
            let r = raw(&asset.path);
            assert_eq!(mesh.corners().collect::<Vec<_>>(), r.triangles, "{}", asset.name);
            assert_eq!(mesh.normals.len(), mesh.positions.len());
            count += mesh.triangles.len();
            vertices += mesh.positions.len();
            corners += 3 * mesh.triangles.len();
        }
        println!("{model:?}: {count} triangles, {vertices} vertices welded from {corners} corners");
        assert_eq!(count, triangles);
        assert!(vertices < corners / 4, "{vertices} of {corners}");
    }
}

#[test]
fn normals_are_unit_and_point_out() {
    let cube = Mesh::parse_obj(CUBE, DVec3::ONE, Path::new("cube.obj")).unwrap();
    assert_eq!((cube.positions.len(), cube.triangles.len()), (8, 12));
    let centre = DVec3::splat(0.5);
    for (p, n) in cube.positions.iter().zip(&cube.normals) {
        let (p, n) = (DVec3::from_array(p.map(f64::from)), DVec3::from_array(n.map(f64::from)));
        assert!((n.length() - 1.0).abs() < 1e-6);
        assert!(n.dot(p - centre) > 0.0, "the normal at {p} points in");
    }
    // Scaling applies to positions.
    let big = Mesh::parse_obj(CUBE, DVec3::new(2.0, 3.0, 4.0), Path::new("cube.obj")).unwrap();
    assert_eq!(big.positions[6], [2.0, 3.0, 4.0]);
}

#[test]
fn the_computed_normals_agree_with_the_files() {
    let dir = common::menagerie();
    for model in [ArmModel::Ur5e, ArmModel::Ur10e] {
        let mjcf = Model::read(&model_path(model, &dir).unwrap()).unwrap();
        let (mut agree, mut total) = (0usize, 0usize);
        for asset in &mjcf.meshes {
            let mesh = Mesh::read_obj(&asset.path, asset.scale).unwrap();
            let r = raw(&asset.path);
            for (t, file) in mesh.triangles.iter().zip(&r.normals) {
                for (v, f) in t.iter().zip(file) {
                    let n = mesh.normals[*v as usize];
                    total += 1;
                    agree += usize::from(n[0] * f[0] + n[1] * f[1] + n[2] * f[2] > 0.0);
                }
            }
        }
        let share = agree as f64 / total as f64;
        println!("{model:?}: {agree} of {total} corners ({:.2}%) have a normal on the file's side", 100.0 * share);
        assert!(share > 0.988, "{model:?}: {share}");
    }
}

#[test]
fn malformed_meshes_are_refused_with_file_and_line() {
    let p = Path::new("bad.obj");
    let quad = Mesh::parse_obj("v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nf 1 2 3 4\n", DVec3::ONE, p).unwrap_err();
    assert!(matches!(&quad, TelemetryError::Mesh { line: 5, .. }), "{quad}");
    assert!(quad.to_string().contains("bad.obj, line 5: a face has 4 corners"), "{quad}");
    let range = Mesh::parse_obj("v 0 0 0\nv 1 0 0\nf 1 2 3\n", DVec3::ONE, p).unwrap_err();
    assert!(range.to_string().contains("line 3: vertex 3 is out of range"), "{range}");
    let zero = Mesh::parse_obj("v 0 0 0\nf 0 1 1\n", DVec3::ONE, p).unwrap_err();
    assert!(zero.to_string().contains("vertex 0 is out of range"), "{zero}");
    // Negative indices count back from the last vertex.
    let neg = Mesh::parse_obj("v 0 0 0\nv 1 0 0\nv 0 1 0\nf -3 -2 -1\n", DVec3::ONE, p).unwrap();
    assert_eq!(neg.triangles, vec![[0, 1, 2]]);
    let missing = Mesh::read_obj(Path::new("/nonexistent/x.obj"), DVec3::ONE).unwrap_err();
    assert!(missing.to_string().contains("/nonexistent/x.obj"), "{missing}");
    let dir = tempfile::tempdir().unwrap();
    let no_menagerie = VisualModel::load(ArmModel::Ur5e, dir.path()).unwrap_err();
    assert!(no_menagerie.to_string().contains("run `cargo xtask assets fetch`"), "{no_menagerie}");
    assert!(VisualModel::load(ArmModel::Ur5Cb3, dir.path()).unwrap().is_none());
}

/// The largest distance between each visual geom placed by the visual model on `dh` and placed by MuJoCo's body chain,
/// over 200 poses: (metres, rotation-matrix element).
fn placement_error(model: ArmModel, dh: DhParams) -> (f64, f64) {
    let dir = common::menagerie();
    let vm = VisualModel::load(model, &dir).unwrap().unwrap();
    let mjcf = Model::read(&model_path(model, &dir).unwrap()).unwrap();
    let kin = Kinematics::new(dh);
    let names =
        ["base", "shoulder_link", "upper_arm_link", "forearm_link", "wrist_1_link", "wrist_2_link", "wrist_3_link"];
    let mut seed = 0x15u64;
    let mut next = || {
        seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        ((seed >> 11) as f64 / (1u64 << 53) as f64 * 2.0 - 1.0) * std::f64::consts::PI
    };
    let (mut moved, mut turned) = (0.0f64, 0.0f64);
    for _ in 0..200 {
        let q: [f64; 6] = std::array::from_fn(|_| next());
        let ours = vm.body_poses(&kin, &q);
        let theirs = mjcf.body_poses(&q).unwrap();
        for g in &vm.geoms {
            let a: DAffine3 = ours[g.body] * g.t_body_geom;
            let b: DAffine3 = theirs[mjcf.body(names[g.body]).unwrap()] * g.t_body_geom;
            moved = moved.max((a.translation - b.translation).length());
            turned = turned.max((a.matrix3 - b.matrix3).to_cols_array().iter().fold(0.0, |m, v| m.max(v.abs())));
        }
    }
    (moved, turned)
}

#[test]
fn meshes_sit_where_mujoco_puts_them_on_menageries_dh() {
    for (model, dh) in [(ArmModel::Ur5e, DhParams::UR5E_MENAGERIE), (ArmModel::Ur10e, DhParams::UR10E_MENAGERIE)] {
        let (moved, turned) = placement_error(model, dh);
        println!("{model:?} on Menagerie's DH: {moved:e} m, {turned:e}");
        assert!(moved < 1e-12 && turned < 1e-12, "{model:?}: {moved} m, {turned}");
    }
}

#[test]
fn on_nominal_dh_meshes_shift_as_the_proxies_do() {
    // Measured: Menagerie rounds the arm's dimensions, so on nominal DH every body sits up to this far from Menagerie's
    // own placement. The proxies, which sit elsewhere on the links, shift by up to 1.482 and 1.479 mm (step 14).
    for (model, measured) in [(ArmModel::Ur5e, 1.478e-3), (ArmModel::Ur10e, 1.534e-3)] {
        let (moved, turned) = placement_error(model, model.dh());
        println!("{model:?} on nominal DH: {:.3} mm, {turned:e}", moved * 1000.0);
        assert!((moved - measured).abs() < 5e-7, "{model:?}: {moved} m");
        assert!(turned < 1e-12, "{model:?}: {turned}");
    }
}

#[test]
fn meshes_and_proxies_use_the_same_offsets() {
    let dir = common::menagerie();
    for model in [ArmModel::Ur5e, ArmModel::Ur10e] {
        let vm = VisualModel::load(model, &dir).unwrap().unwrap();
        let (dh, _) = vision_station::proxies::menagerie(model).unwrap();
        let mjcf = Model::read(&model_path(model, &dir).unwrap()).unwrap();
        assert_eq!(vm.offsets, vision_station::proxies::body_offsets(&mjcf, dh).unwrap());
        assert_eq!(vm.geoms.len(), 20, "{model:?}");
        assert!(vm.geoms.iter().all(|g| g.body < 7));
    }
}
