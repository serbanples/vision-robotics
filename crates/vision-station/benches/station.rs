//! Station benchmarks (M0 step 18): placing every shape and detecting collisions for the committed station's 5 arms
//! and all its equipment.

#![allow(missing_docs, clippy::unwrap_used, clippy::panic, clippy::indexing_slicing)]

use std::hint::black_box;
use std::path::Path;

use criterion::{Criterion, criterion_group, criterion_main};
use ur_kinematics::Joints;
use vision_station::Station;

fn poses(station: &Station, n: usize) -> Vec<Vec<Joints>> {
    let mut seed = 0x18u64;
    let mut next = || {
        seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        ((seed >> 11) as f64 / (1u64 << 53) as f64 * 2.0 - 1.0) * std::f64::consts::PI
    };
    (0..n).map(|_| station.arms().iter().map(|_| std::array::from_fn(|_| next())).collect()).collect()
}

fn bench(c: &mut Criterion) {
    let station = Station::load(&Path::new(env!("CARGO_MANIFEST_DIR")).join("../../config/station.toml")).unwrap();
    let home = station.home();
    let random = poses(&station, 64);
    let mut set = station.shape_set();
    // Both of detect's paths get timed: some random pose collides, and the saved poses don't.
    station.update(&mut set, &home).unwrap();
    assert!(station.detect(&mut set).is_empty(), "the saved poses are collision-free");
    assert!(
        random.iter().any(|q| {
            station.update(&mut set, q).unwrap();
            !station.detect(&mut set).is_empty()
        }),
        "some random pose collides"
    );
    println!("{} shapes, {} arms", station.shapes().len(), station.arms().len());

    c.bench_function("station update (5 arms, saved poses)", |b| {
        b.iter(|| station.update(black_box(&mut set), black_box(&home)).unwrap())
    });
    let mut i = 0;
    c.bench_function("station update (5 arms, random poses)", |b| {
        b.iter(|| {
            i = (i + 1) % random.len();
            station.update(black_box(&mut set), black_box(&random[i])).unwrap()
        })
    });
    station.update(&mut set, &home).unwrap();
    let mut out = Vec::new();
    c.bench_function("station detect (saved poses)", |b| {
        b.iter(|| station.detect_into(black_box(&mut set), black_box(&mut out)))
    });
    c.bench_function("station update + detect (random poses)", |b| {
        b.iter(|| {
            i = (i + 1) % random.len();
            station.update(&mut set, &random[i]).unwrap();
            station.detect_into(black_box(&mut set), black_box(&mut out))
        })
    });
    station.update(&mut set, &home).unwrap();
    c.bench_function("station detect_exhaustive (saved poses)", |b| {
        b.iter(|| station.detect_exhaustive(black_box(&set)))
    });
}

criterion_group!(benches, bench);
criterion_main!(benches);
