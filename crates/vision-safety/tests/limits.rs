//! Ceilings, defaults, and one failing case per limits rule.

mod common;

use std::f64::consts::PI;

use vision_safety::{
    DEFAULT_JOINT_ACC, DEFAULT_JOINT_MARGIN, DEFAULT_JOINT_VEL, DEFAULT_TCP_SPEED, Limits, ModelCeilings, Workspace,
};
use vision_types::ArmModel;

const DEG: f64 = PI / 180.0;

/// Universal Robots' `ur_description`, `config/{ur5e,ur10e,ur5}/joint_limits.yaml`, `max_velocity` in degrees per
/// second (rolling, commit 0eb1a861, fetched 2026-12-06). They cite the UR5e and UR10e User Manuals v5.8 and the
/// UR5/CB3 User Manual v3.13.
#[test]
fn velocity_ceilings_are_ur_description_s() {
    let deg_per_s = |m| match m {
        ArmModel::Ur5e | ArmModel::Ur5Cb3 => [180.0; 6],
        ArmModel::Ur10e => [120.0, 120.0, 180.0, 180.0, 180.0, 180.0],
    };
    for m in ArmModel::ALL {
        let c = ModelCeilings::of(m);
        for i in 0..6 {
            assert!((c.max_joint_vel[i] - deg_per_s(m)[i] * DEG).abs() < 1e-15, "{m} joint {i}");
        }
        assert_eq!(c.max_joint_acc, [2.0; 6], "{m}: no published acceleration limit, so the default is the ceiling");
        assert_eq!(c.max_tcp_speed, 0.25, "{m}: no cited TCP speed ceiling, so the default is the ceiling");
    }
}

#[test]
fn default_numbers() {
    assert_eq!(DEFAULT_JOINT_VEL, 1.05);
    assert_eq!(DEFAULT_JOINT_ACC, 2.0);
    assert_eq!(DEFAULT_TCP_SPEED, 0.25);
    assert!((DEFAULT_JOINT_MARGIN - 2.0 * DEG).abs() < 1e-15);
    assert_eq!(
        Workspace::default_for(ArmModel::Ur5e),
        Workspace { aabb: [(-0.8, 0.8); 3], r_inner: 0.2, r_outer: 0.8 }
    );
    assert_eq!(
        Workspace::default_for(ArmModel::Ur10e),
        Workspace { aabb: [(-1.2, 1.2); 3], r_inner: 0.2, r_outer: 1.2 }
    );
    assert_eq!(Workspace::default_for(ArmModel::Ur5Cb3), Workspace::default_for(ArmModel::Ur5e));
}

#[test]
fn defaults_narrow_the_arm_limits_and_validate() {
    for m in ArmModel::ALL {
        let l = common::limits(m);
        let hw = m.hardware_limits();
        for i in 0..6 {
            assert_eq!(l.joints.min[i], hw.min[i] + DEFAULT_JOINT_MARGIN);
            assert_eq!(l.joints.max[i], hw.max[i] - DEFAULT_JOINT_MARGIN);
        }
        assert_eq!(l.validate(m), Ok(()), "{m}");
    }
}

fn one_problem(l: &Limits, m: ArmModel) -> String {
    let problems = l.validate(m).unwrap_err();
    assert_eq!(problems.len(), 1, "{problems:?}");
    problems[0].message.clone()
}

#[test]
fn rule_caps_never_exceed_the_ceilings() {
    let mut l = common::limits(ArmModel::Ur10e);
    l.max_joint_vel[0] = 2.1;
    assert_eq!(
        one_problem(&l, ArmModel::Ur10e),
        "max_joint_vel[0] is 2.1000 rad/s, above the ur10e's ceiling of 2.0944 rad/s; lower it"
    );
    // The same number is fine on a UR5e, whose base turns at 180°/s.
    let mut l = common::limits(ArmModel::Ur5e);
    l.max_joint_vel[0] = 2.1;
    assert_eq!(l.validate(ArmModel::Ur5e), Ok(()));

    let mut l = common::limits(ArmModel::Ur5e);
    l.max_joint_acc[3] = 2.5;
    assert_eq!(
        one_problem(&l, ArmModel::Ur5e),
        "max_joint_acc[3] is 2.5000 rad/s², above the ur5e's ceiling of 2.0000 rad/s²; lower it"
    );
    let mut l = common::limits(ArmModel::Ur5e);
    l.max_tcp_speed = 0.3;
    assert_eq!(
        one_problem(&l, ArmModel::Ur5e),
        "max_tcp_speed is 0.3000 m/s, above the ur5e's ceiling of 0.2500 m/s; lower it"
    );
}

#[test]
fn rule_caps_are_finite_and_positive() {
    let mut l = common::limits(ArmModel::Ur5e);
    l.max_joint_vel[2] = f64::NAN;
    assert_eq!(one_problem(&l, ArmModel::Ur5e), "max_joint_vel[2] is NaN rad/s; give a finite positive number");
    let mut l = common::limits(ArmModel::Ur5e);
    l.max_joint_acc[0] = 0.0;
    assert_eq!(one_problem(&l, ArmModel::Ur5e), "max_joint_acc[0] is 0 rad/s²; give a finite positive number");
    let mut l = common::limits(ArmModel::Ur5e);
    l.max_tcp_speed = f64::INFINITY;
    assert_eq!(one_problem(&l, ArmModel::Ur5e), "max_tcp_speed is inf m/s; give a finite positive number");
}

#[test]
fn rule_joint_limits_are_ordered_finite_and_within_the_model() {
    let mut l = common::limits(ArmModel::Ur5e);
    l.joints.min[1] = 1.0;
    l.joints.max[1] = 1.0;
    assert_eq!(
        one_problem(&l, ArmModel::Ur5e),
        "joints[1] of joint 2 (shoulder) is 1.0000..1.0000 rad, which is empty; give min < max"
    );
    let mut l = common::limits(ArmModel::Ur5e);
    l.joints.max[2] = 3.2;
    assert_eq!(
        one_problem(&l, ArmModel::Ur5e),
        "joints[2] of joint 3 (elbow) is -3.1067..3.2000 rad, wider than the ur5e's -3.1416..3.1416 rad; narrow it"
    );
    let mut l = common::limits(ArmModel::Ur5e);
    l.joints.min[5] = f64::NEG_INFINITY;
    assert_eq!(
        one_problem(&l, ArmModel::Ur5e),
        "joints[5] of joint 6 (wrist 3) is not finite; give numbers in radians"
    );
}

#[test]
fn rule_workspace_is_well_formed() {
    let mut l = common::limits(ArmModel::Ur5e);
    l.workspace.r_inner = 0.8;
    assert_eq!(
        one_problem(&l, ArmModel::Ur5e),
        "workspace.r_outer is 0.800 m, not beyond r_inner 0.800 m; give r_inner < r_outer"
    );
    let mut l = common::limits(ArmModel::Ur5e);
    l.workspace.r_inner = -0.1;
    assert_eq!(one_problem(&l, ArmModel::Ur5e), "workspace.r_inner is -0.1 m; give a finite radius of 0 or more");
    let mut l = common::limits(ArmModel::Ur5e);
    l.workspace.r_outer = 0.0;
    assert_eq!(one_problem(&l, ArmModel::Ur5e), "workspace.r_outer is 0 m; give a finite positive radius");
    let mut l = common::limits(ArmModel::Ur5e);
    l.workspace.aabb[2] = (0.5, -0.5);
    assert_eq!(one_problem(&l, ArmModel::Ur5e), "workspace.aabb.z is +0.500..-0.500 m, which is empty; give min < max");
    let mut l = common::limits(ArmModel::Ur5e);
    l.workspace.aabb[0].1 = f64::NAN;
    assert_eq!(one_problem(&l, ArmModel::Ur5e), "workspace.aabb.x is not finite; give the box in metres");
}

#[test]
fn rule_the_margin_must_leave_a_range() {
    let m = ArmModel::Ur5e;
    let mut arm = m.hardware_limits();
    arm.min[2] = -0.03;
    arm.max[2] = 0.03;
    let e = Limits::defaults(m, arm).unwrap_err();
    assert_eq!(
        e.message,
        "joints[2] of joint 3 (elbow) has no range left: -0.0300..0.0300 rad narrowed by 0.0349 rad; widen the arm's limits or lower the margin"
    );
    assert_eq!(
        Limits::with_margin(m, m.hardware_limits(), -0.1).unwrap_err().message,
        "joint_margin is -0.1 rad; give a finite margin of 0 or more"
    );
    // A margin of 0 is allowed: the arm's own limits.
    assert_eq!(Limits::with_margin(m, m.hardware_limits(), 0.0).unwrap().joints, m.hardware_limits());
}

#[test]
fn every_problem_is_reported_at_once() {
    let mut l = common::limits(ArmModel::Ur5e);
    l.max_joint_vel[0] = 9.0;
    l.max_tcp_speed = -1.0;
    l.workspace.r_outer = f64::NAN;
    assert_eq!(l.validate(ArmModel::Ur5e).unwrap_err().len(), 3);
}
