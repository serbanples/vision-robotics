//! megatron's own shapes and answers (`assets/oracle/`) against Vision's: the kernels on 20,000 random pairs, the
//! shapes at home and at every recorded jog tick, and the pair sets at every tick of all 93 jog sessions.
//!
//! A disagreement is excused only as a numerical tie: growing both shapes by 1e-9 m (1e-6 mm) makes them intersect and
//! shrinking them by as much makes them not. Ties are counted and printed; none is expected.

mod common;

use std::collections::{BTreeMap, BTreeSet};
use std::fs;

use common::{megatron, megatron_ids, nums, oracle, root};
use serde_json::Value;
use ur_kinematics::{DMat3, DVec3};
use vision_station::kernels::intersects;
use vision_station::{Capsule, Obb, Shape, ShapeSet, Station};
use vision_vcmx::three::{Matrix4, Quaternion, Vector3};

const TIE: f64 = 1e-9;

fn is_tie(a: &Shape, b: &Shape) -> bool {
    intersects(&a.grown(TIE), &b.grown(TIE)) && !intersects(&a.grown(-TIE), &b.grown(-TIE))
}

/// A `pairs.json` shape, built as the exporter built it, then in metres.
fn pair_shape(v: &Value) -> Shape {
    if let Some(c) = v.get("capsule") {
        let c = nums(c);
        return Shape::Capsule(Capsule {
            a: DVec3::new(c[0], c[1], c[2]) / 1000.0,
            b: DVec3::new(c[3], c[4], c[5]) / 1000.0,
            radius: c[6] / 1000.0,
        });
    }
    let b = nums(&v["box"]);
    // three.js `Quaternion.normalize`: multiply by the reciprocal of the length.
    let (x, y, z, w) = (b[3], b[4], b[5], b[6]);
    let l = 1.0 / (x * x + y * y + z * z + w * w).sqrt();
    let q = Quaternion { x: x * l, y: y * l, z: z * l, w: w * l };
    let m = Matrix4::compose(Vector3::new(b[0], b[1], b[2]), q, Vector3::new(1.0, 1.0, 1.0));
    Shape::Box(obb_mm(&m.0, [b[7], b[8], b[9]]))
}

/// A box from a three.js column-major matrix and half sizes, in mm, as an `Obb` in metres.
fn obb_mm(m: &[f64], half: [f64; 3]) -> Obb {
    Obb {
        centre: DVec3::new(m[12], m[13], m[14]) / 1000.0,
        axes: DMat3::from_cols(
            DVec3::new(m[0], m[1], m[2]),
            DVec3::new(m[4], m[5], m[6]),
            DVec3::new(m[8], m[9], m[10]),
        ),
        half: DVec3::from(half) / 1000.0,
    }
}

#[test]
#[ignore = "needs the lab station data, which is not public"]
fn the_kernels_agree_on_all_20000_random_pairs() {
    let pairs = oracle("pairs.json");
    let records = pairs["records"].as_array().unwrap();
    let (mut agree, mut ties, mut hits) = (0, Vec::new(), 0);
    for (n, r) in records.iter().enumerate() {
        let (a, b) = (pair_shape(&r["a"]), pair_shape(&r["b"]));
        let expected = r["intersects"].as_bool().unwrap();
        hits += usize::from(expected);
        if intersects(&a, &b) == expected {
            agree += 1;
        } else {
            assert!(is_tie(&a, &b), "pair {n} disagrees and is not a tie: megatron says {expected}");
            ties.push(n);
        }
    }
    println!("pairs.json: {agree} of {} agree, {} ties {ties:?}, {hits} intersecting", records.len(), ties.len());
    assert_eq!(records.len(), 20_000);
    assert_eq!(hits, pairs["header"]["intersecting"].as_u64().unwrap() as usize);
    assert!(ties.is_empty(), "no ties expected: {ties:?}");
}

/// The largest differences between a megatron shape record and Vision's shape: (position m, axes, size m).
fn compare(record: &Value, shape: &Shape) -> (f64, f64, f64) {
    match (record["kind"].as_str().unwrap(), shape) {
        ("capsule", Shape::Capsule(c)) => {
            let start = DVec3::from_slice(&nums(&record["start"])) / 1000.0;
            let end = DVec3::from_slice(&nums(&record["end"])) / 1000.0;
            let p = (start - c.a).length().max((end - c.b).length());
            (p, 0.0, (record["radius"].as_f64().unwrap() / 1000.0 - c.radius).abs())
        }
        ("box", Shape::Box(b)) => {
            let m = obb_mm(&nums(&record["transform"]), nums(&record["halfSize"]).try_into().unwrap());
            let axes = (m.axes - b.axes).to_cols_array().iter().fold(0.0f64, |w, v| w.max(v.abs()));
            ((m.centre - b.centre).length(), axes, (m.half - b.half).abs().max_element())
        }
        (kind, other) => panic!("megatron's {kind} is Vision's {other:?}"),
    }
}

struct Worst {
    capsule: f64,
    box_position: f64,
    axes: f64,
    size: f64,
    count: usize,
}

impl Worst {
    fn add(&mut self, record: &Value, shape: &Shape) {
        let (p, a, s) = compare(record, shape);
        if record["kind"] == "capsule" {
            self.capsule = self.capsule.max(p);
        } else {
            self.box_position = self.box_position.max(p);
        }
        self.axes = self.axes.max(a);
        self.size = self.size.max(s);
        self.count += 1;
    }

    fn check(&self) {
        assert!(self.capsule <= 1e-12, "capsule ends {:e} m", self.capsule);
        assert!(
            self.box_position <= 1e-9 && self.axes <= 1e-9,
            "boxes {:e} m, axes {:e}",
            self.box_position,
            self.axes
        );
        assert!(self.size <= 1e-12, "sizes {:e} m", self.size);
    }
}

fn index(station: &Station, ids: &BTreeMap<String, String>, megatron: &str) -> usize {
    station.shape_index(&ids[megatron]).unwrap_or_else(|| panic!("{megatron} → {} is not a shape", ids[megatron]))
}

#[test]
#[ignore = "needs the lab station data, which is not public"]
fn every_shape_at_home_equals_megatrons() {
    let station = megatron();
    let ids = megatron_ids();
    let set = station.shape_set();
    let records = oracle("shapes/static.json");
    let records = records["records"].as_array().unwrap();
    let mut worst = Worst { capsule: 0.0, box_position: 0.0, axes: 0.0, size: 0.0, count: 0 };
    for r in records {
        let i = index(&station, &ids, r["id"].as_str().unwrap());
        worst.add(r, &set.shapes()[i]);
    }
    println!(
        "static.json: {} shapes; capsule ends {:e} m, boxes {:e} m, axes {:e}, sizes {:e} m",
        worst.count, worst.capsule, worst.box_position, worst.axes, worst.size
    );
    assert_eq!((worst.count, station.shapes().len()), (records.len(), records.len()), "one to one");
    worst.check();
}

/// The station's joints with `robot` (megatron's id) at `deg`, and the others at home.
fn joints(station: &Station, ids: &BTreeMap<String, String>, robot: &str, deg: &[f64]) -> Vec<[f64; 6]> {
    let mut q = station.home();
    let arm = station.arms().iter().position(|a| a.id.as_str() == ids[robot]).unwrap();
    q[arm] = std::array::from_fn(|i| deg[i].to_radians());
    q
}

fn sessions() -> Vec<String> {
    let mut names: Vec<String> = fs::read_dir(root().join("assets/oracle/jog"))
        .unwrap()
        .map(|e| e.unwrap().file_name().into_string().unwrap())
        .collect();
    names.sort();
    names
}

#[test]
#[ignore = "needs the lab station data, which is not public"]
fn the_moving_arms_shapes_equal_megatrons_at_every_recorded_tick() {
    let station = megatron();
    let ids = megatron_ids();
    let mut set: ShapeSet = station.shape_set();
    let mut worst = Worst { capsule: 0.0, box_position: 0.0, axes: 0.0, size: 0.0, count: 0 };
    let mut ticks = 0;
    for name in sessions() {
        let jog = oracle(&format!("jog/{name}"));
        let shapes = oracle(&format!("shapes/{name}"));
        let robot = jog["header"]["command"]["robotId"].as_str().unwrap();
        let by_k: BTreeMap<u64, &Value> =
            jog["records"].as_array().unwrap().iter().map(|r| (r["k"].as_u64().unwrap(), r)).collect();
        for record in shapes["records"].as_array().unwrap() {
            let tick = by_k[&record["k"].as_u64().unwrap()];
            station.update(&mut set, &joints(&station, &ids, robot, &nums(&tick["joints"]))).unwrap();
            for s in record["shapes"].as_array().unwrap() {
                worst.add(s, &set.shapes()[index(&station, &ids, s["id"].as_str().unwrap())]);
            }
            ticks += 1;
        }
    }
    println!(
        "shapes/: {ticks} ticks, {} shapes; capsule ends {:e} m, boxes {:e} m, axes {:e}, sizes {:e} m",
        worst.count, worst.capsule, worst.box_position, worst.axes, worst.size
    );
    worst.check();
}

#[test]
#[ignore = "needs the lab station data, which is not public"]
fn the_pair_sets_equal_megatrons_at_every_tick_of_every_session() {
    let station = megatron();
    let ids = megatron_ids();
    let mut set = station.shape_set();
    let mut found = Vec::new();
    let (mut ticks, mut pairs, mut ties, mut sessions_seen) = (0, 0, Vec::new(), 0);
    for name in sessions() {
        let jog = oracle(&format!("jog/{name}"));
        let header = &jog["header"];
        let robot = header["command"]["robotId"].as_str().unwrap();
        let named: Vec<(usize, usize)> = header["pairs"]
            .as_array()
            .unwrap()
            .iter()
            .map(|p| {
                let (a, b) =
                    (index(&station, &ids, p[0].as_str().unwrap()), index(&station, &ids, p[1].as_str().unwrap()));
                (a.min(b), a.max(b))
            })
            .collect();
        for r in jog["records"].as_array().unwrap() {
            station.update(&mut set, &joints(&station, &ids, robot, &nums(&r["joints"]))).unwrap();
            station.detect_into(&mut set, &mut found);
            let vision: BTreeSet<(usize, usize)> = found.iter().map(|p| (p.a, p.b)).collect();
            let megatron: BTreeSet<(usize, usize)> =
                r["collisions"].as_array().unwrap().iter().map(|c| named[c.as_u64().unwrap() as usize]).collect();
            for &(a, b) in vision.symmetric_difference(&megatron) {
                let (sa, sb) = (&set.shapes()[a], &set.shapes()[b]);
                assert!(
                    is_tie(sa, sb),
                    "{name} tick {}: {} – {} is found by {} only, and is not a tie",
                    r["k"],
                    station.shapes()[a].id,
                    station.shapes()[b].id,
                    if vision.contains(&(a, b)) { "Vision" } else { "megatron" }
                );
                ties.push(format!("{name}:{}", r["k"]));
            }
            pairs += megatron.len();
            ticks += 1;
        }
        sessions_seen += 1;
    }
    println!("jog/: {sessions_seen} sessions, {ticks} ticks, {pairs} pairs; {} ties {ties:?}", ties.len());
    assert_eq!(sessions_seen, 93);
    assert!(ties.is_empty(), "no ties expected: {ties:?}");
}
