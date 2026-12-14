//! M0 §7's shield properties, over random arms, tools, starts and target sequences.
#![allow(clippy::needless_range_loop)]

mod common;

use proptest::prelude::*;
use ur_kinematics::{DAffine3, Joints, Kinematics};
use vision_safety::{Refusal, Shield, StopProfile, Verdict};
use vision_types::ArmModel;

/// How a target is made from the shield's last position.
#[derive(Clone, Debug)]
enum Step {
    /// A small step, at most 0.01 rad per joint.
    Small(Joints),
    /// A step of up to 0.3 rad per joint.
    Medium(Joints),
    /// A jump of up to 3 rad per joint.
    Jump(Joints),
    /// Keep going at a fixed velocity per joint, rad/s: pushes towards the limits and the workspace edge.
    Drift(Joints),
    /// One joint NaN.
    NotANumber(usize),
    /// A step the caps allow: the last velocity changed by a fraction (−1..1) of each joint's acceleration cap, at
    /// most 0.9 of its velocity cap. These pass unless the TCP or a limit intervenes.
    Follow(Joints),
}

fn step() -> impl Strategy<Value = Step> {
    prop_oneof![
        4 => prop::array::uniform6(-0.01..0.01f64).prop_map(Step::Small),
        3 => prop::array::uniform6(-0.3..0.3f64).prop_map(Step::Medium),
        1 => prop::array::uniform6(-3.0..3.0f64).prop_map(Step::Jump),
        4 => prop::array::uniform6(-2.0..2.0f64).prop_map(Step::Drift),
        1 => (0usize..6).prop_map(Step::NotANumber),
        6 => prop::array::uniform6(-1.0..1.0f64).prop_map(Step::Follow),
    ]
}

fn target(step: &Step, last: &Joints, last_qd: &Joints, limits: &vision_safety::Limits, dt: f64) -> Joints {
    match step {
        Step::Follow(f) => std::array::from_fn(|i| {
            let cap = 0.9 * limits.max_joint_vel[i];
            let v = (last_qd[i] + 0.99 * f[i] * limits.max_joint_acc[i] * dt).clamp(-cap, cap);
            last[i] + v * dt
        }),
        Step::Small(d) | Step::Medium(d) | Step::Jump(d) => std::array::from_fn(|i| last[i] + d[i]),
        Step::Drift(v) => std::array::from_fn(|i| last[i] + v[i] * dt),
        Step::NotANumber(j) => {
            let mut t = *last;
            t[*j] = f64::NAN;
            t
        }
    }
}

/// A start with the base and wrist joints anywhere within the limits (so the arm starts near its limits too), and
/// the shoulder and elbow as in `START`.
fn start() -> impl Strategy<Value = (f64, f64, f64, f64)> {
    let near = || {
        prop_oneof![
            -6.1..6.1f64,
            // within 0.3 rad of the narrowed limit ±(2π − 2°) ≈ ±6.2483
            5.95..6.248f64,
            -6.248..-5.95f64,
        ]
    };
    (near(), near(), near(), near())
}

fn check_sequence(
    model: ArmModel,
    tool: DAffine3,
    s: (f64, f64, f64, f64),
    steps: &[(Step, f64)],
) -> Result<(), TestCaseError> {
    let kin = Kinematics::new(model.dh()).with_tool(tool);
    let limits = common::limits(model);
    let mut q0 = common::START;
    (q0[0], q0[3], q0[4], q0[5]) = s;
    let shield = Shield::new(limits, model, kin, q0);
    prop_assume!(shield.is_ok(), "start outside the workspace with this tool");
    let mut shield = shield.unwrap();
    let stop = StopProfile::new(limits.max_joint_acc).unwrap();
    let tol = 1e-9;

    for (k, (st, dt)) in steps.iter().enumerate() {
        let dt = *dt;
        let (last_q, last_qd) = shield.last();
        let t = target(st, &last_q, &last_qd, &limits, dt);
        let verdict = shield.check(&t, dt);
        let q = match &verdict {
            Verdict::Pass(q) => {
                prop_assert_eq!(*q, t, "Pass returns the target exactly");
                *q
            }
            Verdict::Limited { q, .. } => *q,
            Verdict::Reject(_) => {
                prop_assert_eq!(shield.last(), (last_q, last_qd), "a Reject changes no state");
                // Latched from now on, whatever comes.
                let again = shield.check(&last_q, dt);
                prop_assert!(matches!(again, Verdict::Reject(Refusal::Latched { .. })), "tick {}: {:?}", k, again);
                return Ok(());
            }
        };

        // Position: inside the narrowed limits and the workspace.
        for i in 0..6 {
            prop_assert!(
                q[i] >= limits.joints.min[i] && q[i] <= limits.joints.max[i],
                "tick {k}: joint {i} at {}",
                q[i]
            );
        }
        let p = kin.fk(&q).translation;
        prop_assert!(limits.workspace.check(p).is_ok(), "tick {}: {:?}", k, limits.workspace.check(p));

        // Velocity, acceleration and TCP speed caps.
        let v = common::vel(&last_q, &q, dt);
        for i in 0..6 {
            prop_assert!(v[i].abs() <= limits.max_joint_vel[i] + tol, "tick {k}: joint {i} at {} rad/s", v[i]);
            prop_assert!(
                (v[i] - last_qd[i]).abs() <= limits.max_joint_acc[i] * dt + tol,
                "tick {k}: joint {i} velocity {} → {} in {dt} s",
                last_qd[i],
                v[i]
            );
        }
        let tcp = kin.fk(&last_q).translation.distance(p) / dt;
        prop_assert!(tcp <= limits.max_tcp_speed * (1.0 + tol), "tick {k}: TCP at {tcp} m/s");

        // From every emitted state, a stop at the acceleration caps ends inside the narrowed limits.
        let (sq, sqd) = shield.last();
        let rest = stop.ramp(sq, sqd).rest();
        for i in 0..6 {
            prop_assert!(
                rest[i] >= limits.joints.min[i] - tol && rest[i] <= limits.joints.max[i] + tol,
                "tick {k}: joint {i} at {} moving {} stops at {}",
                sq[i],
                sqd[i],
                rest[i]
            );
        }
    }
    Ok(())
}

proptest! {
    #![proptest_config(common::cases(2000))]

    #[test]
    fn emitted_targets_respect_every_limit(
        model in common::model(),
        tool in common::tool(),
        s in start(),
        steps in prop::collection::vec((step(), 0.001..0.1f64), 1..200),
    ) {
        check_sequence(model, tool, s, &steps)?;
    }

}

proptest! {
    // Each case is up to 2000 ticks; 256 cases keep the gate's debug build quick. Results records a release soak.
    #![proptest_config(common::cases(256))]

    #[test]
    fn drifting_into_a_limit_slows_down_in_time(
        model in common::model(),
        s in start(),
        v in prop::array::uniform6(-2.0..2.0f64),
        dt in prop::sample::select(vec![0.002, 0.008, 0.02]),
    ) {
        // A steady push for 4 s: long enough to reach a joint limit or the workspace edge from anywhere.
        let n = (4.0 / dt) as usize;
        let steps = vec![(Step::Drift(v), dt); n];
        check_sequence(model, DAffine3::IDENTITY, s, &steps)?;
    }
}
