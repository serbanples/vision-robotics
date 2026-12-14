//! The stop profile: every joint still in time, speed never rising, deceleration within the caps.

mod common;

use proptest::prelude::*;
use vision_safety::StopProfile;

const ACC: [f64; 6] = [2.0, 2.0, 2.0, 1.5, 1.0, 2.0];

#[test]
fn already_still_gives_one_tick_in_place() {
    let p = StopProfile::new(ACC).unwrap();
    let q = [0.1, 0.2, 0.3, 0.4, 0.5, 0.6];
    let r = p.ramp(q, [0.0; 6]);
    assert_eq!(r.duration(), 0.0);
    assert_eq!(r.ticks(0.002).collect::<Vec<_>>(), vec![q]);
}

#[test]
fn a_non_finite_velocity_holds_that_joint() {
    let p = StopProfile::new(ACC).unwrap();
    let r = p.ramp([0.0; 6], [f64::NAN, 1.0, f64::INFINITY, 0.0, 0.0, 0.0]);
    let rest = r.rest();
    assert_eq!(rest[0], 0.0);
    assert_eq!(rest[2], 0.0);
    assert!((rest[1] - 0.25).abs() < 1e-15, "1.0²/(2·2.0) = 0.25 rad");
}

#[test]
fn a_bad_tick_length_stops_in_place() {
    let p = StopProfile::new(ACC).unwrap();
    let q = [0.5; 6];
    let r = p.ramp(q, [1.0; 6]);
    for dt in [0.0, -0.002, f64::NAN] {
        assert_eq!(r.ticks(dt).collect::<Vec<_>>(), vec![q]);
    }
}

#[test]
fn decelerations_must_be_finite_and_positive() {
    let mut a = ACC;
    a[4] = 0.0;
    assert_eq!(StopProfile::new(a).unwrap_err().message, "decel[4] is 0 rad/s²; give a finite positive deceleration");
    a[4] = f64::NAN;
    assert!(StopProfile::new(a).is_err());
}

#[test]
fn known_ramp() {
    // 1.05 rad/s at 2.0 rad/s² stops in 0.525 s, 0.275625 rad further on (M0 §5.4's numbers).
    let p = StopProfile::new([2.0; 6]).unwrap();
    let r = p.ramp([0.0; 6], [1.05, 0.0, 0.0, 0.0, 0.0, 0.0]);
    assert!((r.duration() - 0.525).abs() < 1e-15);
    assert!((r.rest()[0] - 0.275625).abs() < 1e-15);
}

proptest! {
    #![proptest_config(common::cases(2000))]

    #[test]
    fn stops_in_time_with_falling_speed(
        q in prop::array::uniform6(-6.0..6.0f64),
        qd in prop::array::uniform6(-3.2..3.2f64),
        acc in prop::array::uniform6(0.1..5.0f64),
        dt in 0.001..0.1f64,
    ) {
        let p = StopProfile::new(acc).unwrap();
        let r = p.ramp(q, qd);
        let bound = (0..6).map(|i| qd[i].abs() / acc[i]).fold(0.0, f64::max);
        prop_assert!(r.duration() <= bound + 1e-12);

        let ticks: Vec<_> = r.ticks(dt).collect();
        prop_assert!(ticks.len() as f64 * dt <= bound + dt + 1e-9, "{} ticks of {dt} s for {bound} s", ticks.len());
        prop_assert_eq!(*ticks.last().unwrap(), r.rest());
        prop_assert_eq!(r.at(r.duration()).1, [0.0; 6]);

        // Speed never rises, and the velocity changes by at most a·dt per tick.
        let mut prev_q = q;
        let mut prev_v = qd;
        for (k, tq) in ticks.iter().enumerate() {
            let t = ((k + 1) as f64 * dt).min(r.duration());
            let (_, v) = r.at(t);
            for i in 0..6 {
                prop_assert!(v[i].abs() <= prev_v[i].abs() + 1e-12, "joint {i} speeds up at tick {k}");
                prop_assert!(v[i] * qd[i] >= -1e-12, "joint {i} reverses");
                prop_assert!((prev_v[i] - v[i]).abs() <= acc[i] * dt + 1e-9, "joint {i} decelerates too hard");
                // Each joint moves monotonically towards its rest position, and never past it.
                let rest = r.rest()[i];
                prop_assert!((tq[i] - prev_q[i]) * qd[i] >= -1e-12);
                prop_assert!((rest - tq[i]) * qd[i] >= -1e-12);
            }
            prev_q = *tq;
            prev_v = v;
        }
        // Each joint stops in v²/(2a): the shortest distance at its cap.
        for i in 0..6 {
            let d = qd[i] * qd[i] / (2.0 * acc[i]);
            prop_assert!(((r.rest()[i] - q[i]).abs() - d).abs() < 1e-9);
        }
    }
}
