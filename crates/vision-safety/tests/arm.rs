//! The arm's states at run time: connect, arm, servo, stop, re-arm.

mod common;

use common::START;
use vision_safety::{Arm, ArmToken, Refusal, ShieldError, Verdict};
use vision_types::{ArmId, ArmModel};

const M: ArmModel = ArmModel::Ur5e;
const DT: f64 = 0.002;

fn arm() -> Arm<vision_safety::Disconnected> {
    Arm::new(ArmId("ur5e-1".into()), M, common::limits(M), common::kin(M)).unwrap()
}

#[test]
fn a_full_cycle() {
    let monitoring = arm().connect();
    let mut armed = monitoring.arm(ArmToken::simulation(), START).unwrap();
    assert_eq!(armed.id().0, "ur5e-1");

    // Spin wrist 3 up to 0.5 rad/s through the shield.
    let mut v = 0.0f64;
    for _ in 0..200 {
        v = (v + 0.99 * 2.0 * DT).min(0.5);
        let mut t = armed.shield().last().0;
        t[5] += v * DT;
        assert!(matches!(armed.servo(&t, DT), Verdict::Pass(_)));
    }
    let (q, qd) = armed.shield().last();
    assert!((qd[5] - 0.5).abs() < 1e-12);

    // Stopping disarms and gives the ramp from the last target let through, at its velocity.
    let (monitoring, ramp) = armed.stop();
    assert_eq!(ramp.at(0.0), (q, qd));
    assert!((ramp.duration() - 0.25).abs() < 1e-12, "0.5 rad/s at 2.0 rad/s²");
    assert!((ramp.rest()[5] - (q[5] + 0.0625)).abs() < 1e-12, "0.5²/(2·2.0)");

    // Re-arming takes a new token, and starts the new shield at rest where the stop ended.
    let armed = monitoring.arm(ArmToken::simulation(), ramp.rest()).unwrap();
    assert_eq!(armed.shield().last(), (ramp.rest(), [0.0; 6]));
    let _disconnected = armed.stop().0.disconnect();
}

#[test]
fn a_refusal_latches_until_stopped_and_re_armed() {
    let mut armed = arm().connect().arm(ArmToken::simulation(), START).unwrap();
    let mut t = START;
    t[2] = 4.0;
    assert!(matches!(armed.servo(&t, DT), Verdict::Reject(Refusal::JointLimit { .. })));
    assert!(matches!(armed.servo(&START, DT), Verdict::Reject(Refusal::Latched { .. })));
    let (monitoring, ramp) = armed.stop();
    assert_eq!(ramp.duration(), 0.0, "at rest when refused");
    let mut armed = monitoring.arm(ArmToken::simulation(), START).unwrap();
    assert_eq!(armed.servo(&START, DT), Verdict::Pass(START));
}

#[test]
fn arming_outside_the_limits_gives_the_arm_back() {
    let mut bad = START;
    bad[2] = 3.13;
    let refused = arm().connect().arm(ArmToken::simulation(), bad).unwrap_err();
    assert!(matches!(refused.error, ShieldError::Start(Refusal::JointLimit { joint: 2, .. })), "{}", refused.error);
    // Still monitoring: it can be armed at a safe position.
    assert!(refused.arm.arm(ArmToken::simulation(), START).is_ok());
}

#[test]
fn an_arm_needs_good_limits() {
    let mut l = common::limits(M);
    l.max_joint_acc[0] = 10.0;
    let e = Arm::new(ArmId("ur5e-1".into()), M, l, common::kin(M)).unwrap_err();
    assert!(matches!(e, ShieldError::Limits(_)), "{e}");
}
