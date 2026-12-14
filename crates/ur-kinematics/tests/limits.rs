//! Joint limits and angle wrapping. Moved from the inline test module of ai-ur5's `src/limits.rs`, with the test
//! bodies unchanged.

use std::f64::consts::{PI, TAU};

use ur_kinematics::{JointLimits, wrap_angle};

#[test]
fn wrap_angle_range() {
    assert_eq!(wrap_angle(PI), PI);
    assert_eq!(wrap_angle(-PI), PI);
    assert!((wrap_angle(3.0 * PI / 2.0) + PI / 2.0).abs() < 1e-15);
    assert!((wrap_angle(-7.0) - (-7.0 + TAU)).abs() < 1e-15);
    assert_eq!(wrap_angle(0.25), 0.25);
}

#[test]
fn closest_equivalent_prefers_seed_side_within_limits() {
    let l = JointLimits::UR5E;
    // Base joint, seed near +2pi: -0.1 is closest as -0.1 + 2pi.
    assert!((l.closest_equivalent(0, -0.1, 6.0).unwrap() - (TAU - 0.1)).abs() < 1e-12);
    // 0.1 + 2pi would be closer to 6.0 but is past the limit, so 0.1 itself.
    assert!((l.closest_equivalent(0, 0.1, 6.0).unwrap() - 0.1).abs() < 1e-12);
    // Seed far outside the limits: the nearest in-range copy.
    assert!((l.closest_equivalent(0, -0.1, 12.0).unwrap() - (TAU - 0.1)).abs() < 1e-12);
    // Elbow is +-pi only: an angle of 3.0 seen from -3.0 must stay at 3.0, not -3.28.
    assert!((l.closest_equivalent(2, 3.0, -3.0).unwrap() - 3.0).abs() < 1e-12);
    let narrow = JointLimits { min: [0.0; 6], max: [1.0; 6] };
    assert_eq!(narrow.closest_equivalent(0, 2.0, 0.5), None);
}

#[test]
fn clamp_and_contains() {
    let l = JointLimits::UR5E;
    let q = [7.0, -7.0, 4.0, 0.0, 0.0, 0.0];
    assert!(!l.contains(&q));
    let c = l.clamp(&q);
    assert!(l.contains(&c));
    assert_eq!(c, [TAU, -TAU, PI, 0.0, 0.0, 0.0]);
}
