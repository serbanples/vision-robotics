//! No public function of the crate allocates: they run inside the 500 Hz control loop (M0 §5.2).
//!
//! Linking `allocation-counter` installs a global allocator in this test binary that counts allocations per thread,
//! so tests running in parallel can't add to each other's counts. Inputs are built before measuring, and every result
//! goes through `black_box` so the calls can't be optimized away.

mod common;

use std::hint::black_box;

use allocation_counter::{AllocationInfo, measure};
use common::{MODELS, configs, tool};
use ur_kinematics::{DAffine3, DVec3, DlsOptions, IkError, JointLimits, Joints, Kinematics, Twist, pose_error};

/// Runs `f` and fails, naming `what`, if it allocated.
fn assert_allocation_free(what: &str, f: impl FnOnce()) {
    let info = measure(f);
    assert!(
        info.count_total == 0,
        "{what} allocated {} times ({} bytes); the control loop can't afford it",
        info.count_total,
        info.bytes_total
    );
}

/// The inputs for one model: configurations, their TCP poses, and DLS seeds 0.1 rad off.
struct Inputs {
    kin: Kinematics,
    qs: Vec<Joints>,
    poses: Vec<DAffine3>,
    seeds: Vec<Joints>,
}

fn inputs() -> Vec<(&'static str, Inputs)> {
    let qs = configs(256);
    MODELS
        .iter()
        .map(|&(name, dh)| {
            let kin = Kinematics::new(dh).with_tool(tool());
            let poses = qs.iter().map(|q| kin.fk(q)).collect();
            let seeds = qs.iter().map(|q| q.map(|v| v + 0.1)).collect();
            (name, Inputs { kin, qs: qs.clone(), poses, seeds })
        })
        .collect()
}

#[test]
fn kinematics_never_allocates() {
    let limits = JointLimits::UR5E;
    let opts = DlsOptions::default();
    let twist = Twist::new(DVec3::new(0.001, -0.002, 0.001), DVec3::new(0.0, 0.01, 0.0));
    for (name, i) in inputs() {
        let k = &i.kin;
        let each = |what: &str, f: &dyn Fn(usize)| {
            assert_allocation_free(&format!("{name}: {what}"), || (0..i.qs.len()).for_each(f));
        };
        each("fk", &|n| _ = black_box(k.fk(black_box(&i.qs[n]))));
        each("fk_flange", &|n| _ = black_box(k.fk_flange(black_box(&i.qs[n]))));
        each("frames", &|n| _ = black_box(k.frames(black_box(&i.qs[n]))));
        each("jacobian", &|n| _ = black_box(k.jacobian(black_box(&i.qs[n]))));
        each("singularities", &|n| _ = black_box(k.singularities(black_box(&i.qs[n]))));
        each("ik", &|n| _ = black_box(k.ik(black_box(&i.poses[n]))));
        each("ik_with_q6", &|n| _ = black_box(k.ik_with_q6(black_box(&i.poses[n]), 0.3)));
        each("ik_nearest", &|n| _ = black_box(k.ik_nearest(black_box(&i.poses[n]), &i.qs[n], &limits)));
        each("dls_step", &|n| _ = black_box(k.dls_step(black_box(&i.qs[n]), &twist, 1e-2)));
        each("ik_dls", &|n| _ = black_box(k.ik_dls(black_box(&i.poses[n]), &i.seeds[n], &opts)));
        each("pose_error", &|n| _ = black_box(pose_error(black_box(&i.poses[n]), &i.poses[0])));
        each("Jacobian::mul, transpose_mul, rows", &|n| {
            let jac = k.jacobian(&i.qs[n]);
            black_box((jac.mul(&i.qs[n]), jac.transpose_mul(&twist), jac.rows()));
        });
        each("JointLimits::contains, clamp, closest_equivalent", &|n| {
            let q = &i.seeds[n];
            black_box((limits.contains(q), limits.clamp(q), limits.closest_equivalent(n % 6, q[0], q[1])));
        });
    }
}

#[test]
fn failure_paths_never_allocate() {
    for (name, i) in inputs() {
        let k = &i.kin;
        let far = DAffine3::from_translation(DVec3::new(3.0, 0.0, 0.5));
        let seed = [0.0, -1.0, 1.0, -1.0, -1.0, 0.0];
        let wrist_singular = k.fk(&[0.3, -1.2, 1.4, -1.8, 0.0, 0.2]);
        let mut unreachable = (0, None, None);
        assert_allocation_free(&format!("{name}: unreachable ik, ik_nearest and ik_dls"), || {
            let err = k.ik_dls(black_box(&far), &seed, &DlsOptions::default()).err();
            unreachable = (k.ik(black_box(&far)).len(), k.ik_nearest(black_box(&far), &seed, &JointLimits::UR5E), err);
        });
        // The measured calls really took their failure paths.
        assert!(matches!(unreachable, (0, None, Some(IkError::NotConverged(_)))), "{name}: {unreachable:?}");
        assert_allocation_free(&format!("{name}: ik at a wrist singularity"), || {
            black_box(k.ik_with_q6(black_box(&wrist_singular), 0.2));
        });
    }
}

#[test]
#[should_panic(expected = "allocating closure allocated 1 times (48 bytes)")]
fn an_allocation_fails_the_check() {
    // The check's failing case: if the counting allocator weren't installed, this would count nothing and pass.
    assert_allocation_free("allocating closure", || {
        black_box(vec![0.0_f64; 6]);
    });
}

#[test]
fn the_counter_sees_one_allocation() {
    let info = measure(|| {
        black_box(vec![0.0_f64; 6]);
    });
    assert_eq!(
        info,
        AllocationInfo { count_total: 1, count_max: 1, bytes_total: 48, bytes_max: 48, ..Default::default() }
    );
}
