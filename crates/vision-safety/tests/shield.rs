//! One case per shield rule, with the full sentences.

mod common;

use common::START;
use ur_kinematics::Kinematics;
use vision_safety::{
    Constraint, Intervention, PreflightKind, Refusal, Shield, ShieldError, Verdict, WorkspaceViolation,
};
use vision_types::ArmModel;

const M: ArmModel = ArmModel::Ur5e;
const DT: f64 = 0.002;

fn reject(v: Verdict) -> Refusal {
    match v {
        Verdict::Reject(r) => r,
        other => panic!("expected a Reject, got {other:?}"),
    }
}

/// Ramps a joint from rest to `v` rad/s, then holds it there for `ticks`; every tick must pass.
fn ramp_to(shield: &mut Shield, joint: usize, v: f64, ticks: usize) {
    let a = shield.limits().max_joint_acc[joint];
    let mut vel = 0.0f64;
    for _ in 0..ticks {
        vel = if v > 0.0 { (vel + a * DT * 0.99).min(v) } else { (vel - a * DT * 0.99).max(v) };
        let mut t = shield.last().0;
        t[joint] += vel * DT;
        assert!(matches!(shield.check(&t, DT), Verdict::Pass(_)), "ramp to {v} rad/s");
    }
}

#[test]
fn a_target_past_a_joint_limit_is_refused_with_a_sentence() {
    let mut s = common::shield(M);
    let mut t = START;
    t[2] = 3.12;
    let r = reject(s.check(&t, DT));
    assert_eq!(
        r,
        Refusal::JointLimit { joint: 2, value: 3.12, min: s.limits().joints.min[2], max: s.limits().joints.max[2] }
    );
    assert_eq!(r.to_string(), "joint 3 (elbow) target 3.1200 rad is outside the allowed -3.1067..3.1067 rad");
}

#[test]
fn non_finite_targets_and_bad_time_steps_are_refused() {
    let mut t = START;
    t[4] = f64::NAN;
    let r = reject(common::shield(M).check(&t, DT));
    assert_eq!(r.to_string(), "joint 5 (wrist 2) target is NaN, not a finite number");
    for dt in [0.0, -0.002, f64::NAN, f64::INFINITY] {
        let r = reject(common::shield(M).check(&START, dt));
        assert!(matches!(r, Refusal::BadTimeStep { dt: d } if d.to_bits() == dt.to_bits()), "{r:?}");
    }
    assert_eq!(Refusal::BadTimeStep { dt: 0.0 }.to_string(), "time step 0 s is not a finite positive number");
}

#[test]
fn workspace_sentences() {
    let ws = common::limits(M).workspace;
    let at = |x, y, z| ws.check(ur_kinematics::DVec3::new(x, y, z)).unwrap_err().to_string();
    assert_eq!(at(0.5, 0.0, 0.9), "TCP z +0.900 m is outside the workspace box -0.800..+0.800 m (base frame)");
    // The reach cylinder is checked before the box: here both are broken.
    assert_eq!(
        at(-0.85, 0.0, 0.0),
        "TCP is 0.850 m from the base column, beyond the 0.800 m reach limit; move the target closer"
    );
    let mut narrow = ws;
    narrow.aabb[1] = (-0.1, 0.1);
    assert_eq!(
        narrow.check(ur_kinematics::DVec3::new(0.5, 0.2, 0.0)).unwrap_err().to_string(),
        "TCP y +0.200 m is outside the workspace box -0.100..+0.100 m (base frame)"
    );
    assert_eq!(
        at(0.1, 0.1, 0.3),
        "TCP is 0.141 m from the base column, inside the 0.200 m keep-out; move the target away from the base"
    );
    assert_eq!(
        at(0.6, 0.6, 0.3),
        "TCP is 0.849 m from the base column, beyond the 0.800 m reach limit; move the target closer"
    );
    assert!(ws.check(ur_kinematics::DVec3::new(0.5, 0.0, 0.3)).is_ok());
    // On the bounds is inside.
    assert!(ws.check(ur_kinematics::DVec3::new(0.8, 0.0, 0.8)).is_ok());
    assert!(ws.check(ur_kinematics::DVec3::new(0.2, 0.0, -0.8)).is_ok());
}

#[test]
fn a_target_outside_the_workspace_is_refused() {
    let kin = common::kin(M);
    // Folding the elbow pulls the TCP inside the keep-out; stretching the arm out pushes it past the reach limit.
    let mut folded = START;
    folded[2] = 2.9;
    folded[1] = -0.3;
    let mut stretched = START;
    stretched[2] = 0.0;
    stretched[1] = -0.3;
    for (t, too_close) in [(folded, true), (stretched, false)] {
        let p = kin.fk(&t).translation;
        let r = reject(common::shield(M).check(&t, DT));
        match r {
            Refusal::Workspace(WorkspaceViolation::TooClose { r, .. }) if too_close => assert!(r < 0.2, "{p}"),
            Refusal::Workspace(WorkspaceViolation::TooFar { r, .. }) if !too_close => assert!(r > 0.8, "{p}"),
            other => panic!("{other:?} at {p}"),
        }
    }
    // Each box face, 1 mm past the start's TCP, with the reach cylinder out of the way.
    let p = kin.fk(&START).translation.to_array();
    for axis in 0..3 {
        for side in [-1.0, 1.0] {
            let mut l = common::limits(M);
            l.workspace.r_inner = 0.0;
            if side > 0.0 {
                l.workspace.aabb[axis].1 = p[axis] + 0.001;
            } else {
                l.workspace.aabb[axis].0 = p[axis] - 0.001;
            }
            let shield = Shield::new(l, M, kin, START).unwrap();
            // A 0.05 rad step on some joint crosses the face.
            let crossing = (0..5).flat_map(|j| [(j, 0.05), (j, -0.05)]).find_map(|(j, d)| {
                let mut t = START;
                t[j] += d;
                let pt = kin.fk(&t).translation.to_array();
                ((pt[axis] - p[axis]) * side > 0.002).then_some(t)
            });
            let t = crossing.unwrap_or_else(|| panic!("no joint crosses axis {axis} side {side}"));
            let r = reject(shield.clone().check(&t, DT));
            assert!(matches!(r, Refusal::Workspace(WorkspaceViolation::Box { axis: a, .. }) if a == axis), "{r:?}");
        }
    }
}

#[test]
fn a_too_fast_step_is_scaled_keeping_its_direction() {
    let mut s = common::shield(M);
    // Wrist 3 turning a TCP on the flange doesn't move it, so the TCP speed cap stays out of the way.
    ramp_to(&mut s, 5, 1.0, 300);
    let (q, qd) = s.last();
    assert!((qd[5] - 1.0).abs() < 1e-12);
    // Ask for 2 rad/s on wrist 3 and 0.004 rad/s on wrist 2 (at rest, so 0.004 is all it may reach this tick). Wrist
    // 3's acceleration cap allows 1.0 + 2.0·0.002 = 1.004 rad/s, so the whole step is scaled by 0.502.
    let mut t = q;
    t[5] += 2.0 * DT;
    t[4] += 0.004 * DT;
    let Verdict::Limited { q: sent, why } = s.check(&t, DT) else { panic!() };
    let Intervention::Scaled { scale, cause, joint, requested, allowed } = why else { panic!("{why:?}") };
    assert_eq!((cause, joint), (Constraint::Acceleration, 5));
    assert!((requested - 2.0).abs() < 1e-9);
    assert!((allowed - 1.004).abs() < 1e-9);
    assert!((scale - 0.502).abs() < 1e-9);
    // Same direction: both joints scaled by the same factor.
    assert!(((sent[4] - q[4]) / DT - 0.002008).abs() < 1e-9);
    assert_eq!(
        why.to_string(),
        "step scaled to 0.502: joint 6 (wrist 3) asked +2.0000 rad/s, its acceleration cap allows +1.0040 rad/s"
    );
}

#[test]
fn the_velocity_cap_binds_at_full_speed() {
    let mut s = common::shield(M);
    ramp_to(&mut s, 5, 1.049, 600);
    // The acceleration cap would allow 1.053 rad/s; the velocity cap allows 1.05.
    let mut t = s.last().0;
    t[5] += 1.06 * DT;
    let Verdict::Limited { why: Intervention::Scaled { cause, allowed, .. }, .. } = s.check(&t, DT) else { panic!() };
    assert_eq!(cause, Constraint::Velocity);
    assert!((allowed - 1.05).abs() < 1e-12);
}

#[test]
fn a_reversal_too_sharp_to_scale_is_redirected() {
    let mut s = common::shield(M);
    ramp_to(&mut s, 5, 1.0, 300);
    // Wrist 3 reverses while wrist 2 starts: no single scale can turn wrist 3 around in one tick, so each joint is
    // clamped.
    let (q, _) = s.last();
    let mut t = q;
    t[5] -= 1.0 * DT;
    t[4] += 0.001 * DT;
    let Verdict::Limited { q: sent, why } = s.check(&t, DT) else { panic!() };
    let Intervention::Redirected { joint, requested, allowed } = why else { panic!("{why:?}") };
    assert_eq!(joint, 5);
    assert!((requested + 1.0).abs() < 1e-9);
    assert!((allowed - 0.996).abs() < 1e-9, "decelerates at the cap: 1.0 − 2.0·0.002");
    assert!((sent[5] - (q[5] + 0.996 * DT)).abs() < 1e-12, "the clamped step overshoots the target, still inside");
    assert!((sent[4] - t[4]).abs() < 1e-15, "wrist 2 gets its target");
}

#[test]
fn the_tcp_speed_cap_slows_the_step() {
    let mut s = common::shield(M);
    // Shoulder at 0.6 rad/s swings the TCP faster than 0.25 m/s at START's reach.
    let a = s.limits().max_joint_acc[1];
    let mut slowed = None;
    let mut vel = 0.0f64;
    for _ in 0..400 {
        vel = (vel + a * DT * 0.99).min(0.6);
        let mut t = s.last().0;
        t[1] += vel * DT;
        match s.check(&t, DT) {
            Verdict::Pass(_) => {}
            Verdict::Limited { why: why @ Intervention::TcpSpeed { .. }, .. } => {
                slowed = Some(why);
                break;
            }
            other => panic!("{other:?}"),
        }
    }
    let Some(Intervention::TcpSpeed { requested, sent, cap }) = slowed else { panic!("never slowed") };
    // Slowed to 99% of the cap, leaving headroom for the next tick.
    assert!(requested > cap && sent <= 0.99 * cap + 1e-12 && sent > 0.98 * cap, "{requested} {sent} {cap}");
}

#[test]
fn the_tcp_too_fast_sentence() {
    // Reached only when neither braking every joint towards 0 nor braking the previous velocity uniformly gets the TCP
    // under its cap. Step 6's Results records how often the drift soak hit it.
    assert_eq!(
        Refusal::TcpTooFast { speed: 0.3, cap: 0.25 }.to_string(),
        "TCP would move at 0.300 m/s, above the 0.250 m/s cap, and the arm can't slow down within its acceleration caps"
    );
}

#[test]
fn speed_towards_a_limit_is_capped_but_not_away_from_it() {
    let mut l = common::limits(M);
    l.joints.max[5] = 0.3;
    l.joints.min[5] = -6.2;
    let mut s = Shield::new(l, M, common::kin(M), START).unwrap();
    // Drive wrist 3 towards +0.3 at 1 rad/s: it must slow down in time and never pass the limit.
    let mut saw_brake = false;
    for _ in 0..1000 {
        let mut t = s.last().0;
        t[5] = (t[5] + 1.0 * DT).min(0.3);
        match s.check(&t, DT) {
            Verdict::Pass(_) => {}
            Verdict::Limited { why: Intervention::Scaled { cause, .. }, .. } => {
                saw_brake |= cause == Constraint::StoppingDistance;
            }
            other => panic!("{other:?}"),
        }
        assert!(s.last().0[5] <= 0.3);
    }
    assert!(saw_brake, "the stopping-distance cap bound on the way in");
    // Away from the limit: back off at full acceleration with no stopping-distance intervention.
    for _ in 0..200 {
        let mut t = s.last().0;
        let v = s.last().1[5] - 0.99 * 2.0 * DT;
        t[5] += v.max(-1.0) * DT;
        match s.check(&t, DT) {
            Verdict::Pass(_) => {}
            other => panic!("moving away was limited: {other:?}"),
        }
    }
}

#[test]
fn after_a_refusal_everything_is_refused() {
    let mut s = common::shield(M);
    let mut t = START;
    t[2] = 4.0;
    let first = reject(s.check(&t, DT));
    let again = reject(s.check(&START, DT));
    assert_eq!(again, Refusal::Latched { first: Box::new(first.clone()) });
    assert_eq!(s.latched(), Some(&first));
    assert_eq!(
        again.to_string(),
        "the shield is latched after an earlier refusal (joint 3 (elbow) target 4.0000 rad is outside the allowed -3.1067..3.1067 rad); stop the arm and re-arm it"
    );
}

#[test]
fn a_shield_needs_good_limits_and_a_safe_start() {
    let mut l = common::limits(M);
    l.max_tcp_speed = 1.0;
    let e = Shield::new(l, M, common::kin(M), START).unwrap_err();
    assert!(matches!(&e, ShieldError::Limits(v) if v.len() == 1), "{e}");
    let mut bad = START;
    bad[2] = 3.13;
    let e = Shield::new(common::limits(M), M, common::kin(M), bad).unwrap_err();
    assert!(matches!(e, ShieldError::Start(Refusal::JointLimit { joint: 2, .. })), "{e}");
    let e = Shield::new(common::limits(M), M, Kinematics::new(M.dh()), [0.0, -1.57, 0.0, 0.0, 0.0, 0.0]).unwrap_err();
    assert!(matches!(e, ShieldError::Start(Refusal::Workspace(_))), "{e}");
}

#[test]
fn preflight_finds_every_problem_and_changes_nothing() {
    let s = common::shield(M);
    // A clean trajectory: the base ramps up to 0.3 rad/s, which keeps the TCP under 0.25 m/s at START's reach.
    let mut traj = Vec::new();
    let mut q = START;
    for k in 1..=300 {
        q[0] += (k as f64 * 2.0 * DT * 0.99).min(0.3) * DT;
        traj.push(q);
    }
    assert_eq!(s.preflight(&traj, DT), vec![]);

    // A joint-limit sample at 50: refused, and the dry run ends there, since `check` would latch.
    let mut bad = traj.clone();
    bad[50][2] = 3.5;
    let problems = s.preflight(&bad, DT);
    assert_eq!(problems.len(), 1, "{problems:#?}");
    assert_eq!(problems[0].index, 50);
    assert_eq!(
        problems[0].to_string(),
        "sample 50: refused: joint 3 (elbow) target 3.5000 rad is outside the allowed -3.1067..3.1067 rad"
    );

    // Too fast from 120 on: the base asks for 0.6 rad/s, so every later sample is limited as the shield falls behind.
    let mut fast = traj[..120].to_vec();
    let mut q = traj[119];
    for _ in 120..140 {
        q[0] += 0.6 * DT;
        fast.push(q);
    }
    let problems = s.preflight(&fast, DT);
    assert_eq!(problems.first().map(|p| p.index), Some(120), "{problems:#?}");
    assert!(problems.iter().all(|p| matches!(p.kind, PreflightKind::Limited(_))));
    assert!(problems.iter().map(|p| p.index).eq(120..140));

    // The shield is unchanged and not latched.
    assert_eq!(s.last(), (START, [0.0; 6]));
    assert_eq!(s.latched(), None);
}

#[test]
fn a_clamped_step_that_overshoots_out_of_the_workspace_is_refused() {
    // Spin the base up to 0.3 rad/s, then ask it to stop dead. It can only slow by 0.004 rad/s per tick, so the step
    // sent overshoots the target. Put a box face between the target and where that step lands: the shield must refuse
    // the step, not send the TCP outside.
    let kin = common::kin(M);
    let ramp = |shield: &mut Shield| {
        let mut v = 0.0f64;
        for _ in 0..80 {
            v = (v + 0.99 * 2.0 * DT).min(0.3);
            let mut t = shield.last().0;
            t[0] += v * DT;
            assert!(matches!(shield.check(&t, DT), Verdict::Pass(_)));
        }
    };
    let mut probe = common::shield(M);
    ramp(&mut probe);
    let (q, qd) = probe.last();
    let here = kin.fk(&q).translation.to_array();
    let mut next = q;
    next[0] += (qd[0] - 2.0 * DT) * DT;
    let there = kin.fk(&next).translation.to_array();
    let axis = (0..3).max_by(|&a, &b| (there[a] - here[a]).abs().total_cmp(&(there[b] - here[b]).abs())).unwrap();
    let face = 0.5 * (here[axis] + there[axis]);

    let mut l = common::limits(M);
    if there[axis] > here[axis] {
        l.workspace.aabb[axis].1 = face;
    } else {
        l.workspace.aabb[axis].0 = face;
    }
    let mut shield = Shield::new(l, M, kin, START).unwrap();
    ramp(&mut shield);
    assert_eq!(shield.last(), (q, qd));
    let r = reject(shield.check(&q, DT));
    assert!(matches!(r, Refusal::Workspace(WorkspaceViolation::Box { axis: a, .. }) if a == axis), "{r:?}");
}
