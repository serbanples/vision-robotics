//! `cargo bench -p ur-kinematics`. Each benchmark cycles through the same 256 random configurations, so
//! branch prediction and caches see realistic variety rather than one pose.

use std::f64::consts::PI;
use std::hint::black_box;

use criterion::{Criterion, criterion_group, criterion_main};
use ur_kinematics::{DAffine3, DVec3, DhParams, DlsOptions, JointLimits, Joints, Kinematics, Twist};

const N: usize = 256;

/// Deterministic joint configurations, uniform in [-pi, pi), with no dependency on `rand`.
fn configs() -> Vec<Joints> {
    let mut s: u64 = 0x9E37_79B9_7F4A_7C15;
    let mut next = move || {
        s ^= s << 13;
        s ^= s >> 7;
        s ^= s << 17;
        (s >> 11) as f64 / (1u64 << 53) as f64 * 2.0 * PI - PI
    };
    (0..N).map(|_| std::array::from_fn(|_| next())).collect()
}

fn bench(c: &mut Criterion) {
    let kin = Kinematics::new(DhParams::UR5E).with_tool(DAffine3::from_translation(DVec3::new(0.0, 0.0, 0.1558)));
    let qs = configs();
    let poses: Vec<DAffine3> = qs.iter().map(|q| kin.fk(q)).collect();
    // DLS seeds 0.1 rad off the solution on every joint.
    let seeds: Vec<Joints> = qs.iter().map(|q| q.map(|v| v + 0.1)).collect();
    let limits = JointLimits::UR5E;
    let opts = DlsOptions::default();
    let twist = Twist::new(DVec3::new(0.001, -0.002, 0.001), DVec3::new(0.0, 0.01, 0.0));

    let mut i = 0;
    let mut next = || {
        i = (i + 1) % N;
        i
    };

    c.bench_function("fk (tcp)", |b| b.iter(|| kin.fk(black_box(&qs[next()]))));
    c.bench_function("frames (all 7)", |b| b.iter(|| kin.frames(black_box(&qs[next()]))));
    c.bench_function("jacobian", |b| b.iter(|| kin.jacobian(black_box(&qs[next()]))));
    c.bench_function("ik analytic (all 8)", |b| b.iter(|| kin.ik(black_box(&poses[next()]))));
    c.bench_function("ik nearest (8 + limits)", |b| {
        b.iter(|| {
            let k = next();
            kin.ik_nearest(black_box(&poses[k]), black_box(&qs[k]), &limits)
        })
    });
    c.bench_function("dls step", |b| b.iter(|| kin.dls_step(black_box(&qs[next()]), black_box(&twist), 1e-2)));
    c.bench_function("ik dls (to 1 um, seed 0.1 rad off)", |b| {
        b.iter(|| {
            let k = next();
            kin.ik_dls(black_box(&poses[k]), black_box(&seeds[k]), &opts)
        })
    });
}

criterion_group!(benches, bench);
criterion_main!(benches);
