//! The shield: every target a backend receives passes [`Shield::check`] first.

use std::fmt;

use ur_kinematics::{Joints, Kinematics};
use vision_types::ArmModel;

use crate::limits::{Limits, LimitsError, WorkspaceViolation, joint_label};

/// What the shield did with a target.
#[derive(Clone, Debug, PartialEq)]
pub enum Verdict {
    /// The target is safe as it is; send it.
    Pass(Joints),
    /// The target was too fast; send `q` instead, a shorter step towards it.
    Limited {
        /// The position to send.
        q: Joints,
        /// Why the step was changed.
        why: Intervention,
    },
    /// The target is refused. The caller must stop; the shield refuses everything after this.
    Reject(Refusal),
}

/// Why a target was refused. The message is a sentence with numbers.
#[derive(Clone, Debug, PartialEq, thiserror::Error)]
pub enum Refusal {
    /// A joint target outside the shield's (narrowed) limits.
    #[error("{} target {value:.4} rad is outside the allowed {min:.4}..{max:.4} rad", joint_label(*joint))]
    JointLimit {
        /// Joint index, 0-based in RTDE order.
        joint: usize,
        /// The target, rad.
        value: f64,
        /// The lower limit, rad.
        min: f64,
        /// The upper limit, rad.
        max: f64,
    },
    /// The TCP would leave the workspace.
    #[error("{0}")]
    Workspace(WorkspaceViolation),
    /// A joint target that is NaN or infinite.
    #[error("{} target is {value}, not a finite number", joint_label(*joint))]
    NonFinite {
        /// Joint index.
        joint: usize,
        /// The value given.
        value: f64,
    },
    /// A time step that is not finite and positive.
    #[error("time step {dt} s is not a finite positive number")]
    BadTimeStep {
        /// The time step given, s.
        dt: f64,
    },
    /// The TCP can't be kept under its speed cap without decelerating faster than the joints' caps allow.
    #[error(
        "TCP would move at {speed:.3} m/s, above the {cap:.3} m/s cap, and the arm can't slow down within its acceleration caps"
    )]
    TcpTooFast {
        /// The slowest TCP speed the joints' caps allow, m/s.
        speed: f64,
        /// The cap, m/s.
        cap: f64,
    },
    /// The shield refused a target before and refuses everything until the arm is stopped and re-armed.
    #[error("the shield is latched after an earlier refusal ({first}); stop the arm and re-arm it")]
    Latched {
        /// The first refusal.
        first: Box<Refusal>,
    },
}

/// The constraint that made a step shorter.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Constraint {
    /// A joint's velocity cap.
    Velocity,
    /// A joint's acceleration cap.
    Acceleration,
    /// A joint's speed towards its limit, capped so a stop at the acceleration cap ends inside the limits.
    StoppingDistance,
}

/// How a step was changed.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Intervention {
    /// The whole step was scaled by `scale`, keeping its direction, because of `cause` at `joint`.
    Scaled {
        /// The factor applied to the requested step, in `[0, 1)`.
        scale: f64,
        /// The binding constraint.
        cause: Constraint,
        /// Where it binds.
        joint: usize,
        /// The velocity the target asked of that joint, rad/s.
        requested: f64,
        /// The most that joint was allowed, rad/s.
        allowed: f64,
    },
    /// No single scale fitted every joint (the target turns the arm faster than it can decelerate), so each joint was
    /// clamped to its own range and the direction changed. `joint` is the first one clamped.
    Redirected {
        /// The first joint clamped.
        joint: usize,
        /// The velocity the target asked of it, rad/s.
        requested: f64,
        /// The velocity it got, rad/s.
        allowed: f64,
    },
    /// The step was slowed to keep the TCP under its speed cap.
    TcpSpeed {
        /// The TCP speed the target asked for, m/s.
        requested: f64,
        /// The TCP speed sent, m/s.
        sent: f64,
        /// The cap, m/s.
        cap: f64,
    },
}

impl fmt::Display for Intervention {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match *self {
            Self::Scaled { scale, cause, joint, requested, allowed } => {
                let what = match cause {
                    Constraint::Velocity => "velocity cap",
                    Constraint::Acceleration => "acceleration cap",
                    Constraint::StoppingDistance => "stopping distance to its limit",
                };
                write!(
                    f,
                    "step scaled to {scale:.3}: {} asked {requested:+.4} rad/s, its {what} allows {allowed:+.4} rad/s",
                    joint_label(joint)
                )
            }
            Self::Redirected { joint, requested, allowed } => write!(
                f,
                "step redirected: {} asked {requested:+.4} rad/s but can only reach {allowed:+.4} rad/s this tick",
                joint_label(joint)
            ),
            Self::TcpSpeed { requested, sent, cap } => {
                write!(f, "step slowed: TCP asked {requested:.3} m/s, sent {sent:.3} m/s under the {cap:.3} m/s cap")
            }
        }
    }
}

/// A problem [`Shield::preflight`] found in a trajectory.
#[derive(Clone, Debug, PartialEq)]
pub struct PreflightProblem {
    /// The sample's index in the trajectory.
    pub index: usize,
    /// What `check` would do with it.
    pub kind: PreflightKind,
}

/// What `check` would do with a sample.
#[derive(Clone, Debug, PartialEq)]
pub enum PreflightKind {
    /// It would refuse it.
    Refused(Refusal),
    /// It would slow it down.
    Limited(Intervention),
}

impl fmt::Display for PreflightProblem {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match &self.kind {
            PreflightKind::Refused(r) => write!(f, "sample {}: refused: {r}", self.index),
            PreflightKind::Limited(i) => write!(f, "sample {}: would be limited: {i}", self.index),
        }
    }
}

/// Why a shield could not be built.
#[derive(Clone, Debug, PartialEq, thiserror::Error)]
pub enum ShieldError {
    /// The limits are wrong.
    #[error("the limits are wrong: {}", join(.0))]
    Limits(Vec<LimitsError>),
    /// The starting position is outside the limits or the workspace.
    #[error("the starting position is not safe: {0}")]
    Start(Refusal),
}

fn join(errors: &[LimitsError]) -> String {
    errors.iter().map(|e| e.message.as_str()).collect::<Vec<_>>().join("; ")
}

/// When the TCP is over its cap, the step is slowed to this fraction of the cap, so the next tick has headroom for the
/// change in the arm's geometry.
const TCP_AIM: f64 = 0.99;
/// Bisection steps when slowing the TCP: 2⁻³² of the step, far below a joint encoder's resolution.
const TCP_BISECTIONS: u32 = 32;

/// The last emitted target and its velocity.
#[derive(Clone, Copy, Debug, PartialEq)]
struct State {
    q: Joints,
    qd: Joints,
}

/// The per-tick safety check for one arm. It remembers the last target it let through and its velocity, so the
/// velocity, acceleration and stopping-distance caps hold from tick to tick.
#[derive(Clone, Debug)]
pub struct Shield {
    limits: Limits,
    kinematics: Kinematics,
    state: State,
    latched: Option<Refusal>,
}

impl Shield {
    /// A shield for an arm at rest at `start`. `kinematics` carries the tool, so the workspace and TCP speed are the
    /// TCP's. Fails if the limits are wrong for `model` or `start` is outside them.
    pub fn new(limits: Limits, model: ArmModel, kinematics: Kinematics, start: Joints) -> Result<Self, ShieldError> {
        limits.validate(model).map_err(ShieldError::Limits)?;
        let shield = Self { limits, kinematics, state: State { q: start, qd: [0.0; 6] }, latched: None };
        shield.position_ok(&start).map_err(ShieldError::Start)?;
        Ok(shield)
    }

    /// The limits the shield enforces.
    pub fn limits(&self) -> &Limits {
        &self.limits
    }

    /// The last target let through and its velocity (rad, rad/s).
    pub fn last(&self) -> (Joints, Joints) {
        (self.state.q, self.state.qd)
    }

    /// The refusal that latched the shield, if any.
    pub fn latched(&self) -> Option<&Refusal> {
        self.latched.as_ref()
    }

    /// Checks one target, `dt` seconds after the last. A `Reject` latches the shield: every later check is refused
    /// until a new shield is built.
    pub fn check(&mut self, target: &Joints, dt: f64) -> Verdict {
        if let Some(first) = &self.latched {
            return Verdict::Reject(Refusal::Latched { first: Box::new(first.clone()) });
        }
        match self.evaluate(&self.state, target, dt) {
            Ok((verdict, next)) => {
                self.state = next;
                verdict
            }
            Err(refusal) => {
                self.latched = Some(refusal.clone());
                Verdict::Reject(refusal)
            }
        }
    }

    /// A dry run of `check` over `traj`, `dt` seconds per sample, from the shield's current state: every sample it
    /// would limit, with its index, up to and including the first it would refuse. A refusal latches the shield, so
    /// `check` would refuse everything after it too. A limited sample moves the dry run to the limited position, as
    /// `check` would. The shield itself is not changed or latched. Empty means the trajectory would pass tick by tick,
    /// unchanged.
    pub fn preflight(&self, traj: &[Joints], dt: f64) -> Vec<PreflightProblem> {
        let mut problems = Vec::new();
        let mut state = self.state;
        for (index, target) in traj.iter().enumerate() {
            match self.evaluate(&state, target, dt) {
                Ok((verdict, next)) => {
                    state = next;
                    if let Verdict::Limited { why, .. } = verdict {
                        problems.push(PreflightProblem { index, kind: PreflightKind::Limited(why) });
                    }
                }
                Err(r) => {
                    problems.push(PreflightProblem { index, kind: PreflightKind::Refused(r) });
                    break;
                }
            }
        }
        problems
    }

    /// Joint limits and workspace for a position.
    fn position_ok(&self, q: &Joints) -> Result<(), Refusal> {
        let j = &self.limits.joints;
        for (i, &value) in q.iter().enumerate() {
            if !value.is_finite() {
                return Err(Refusal::NonFinite { joint: i, value });
            }
            if value < j.min[i] || value > j.max[i] {
                return Err(Refusal::JointLimit { joint: i, value, min: j.min[i], max: j.max[i] });
            }
        }
        let p = self.kinematics.fk(q).translation;
        self.limits.workspace.check(p).map_err(Refusal::Workspace)
    }

    /// The TCP speed of a step from `from` to `to` over `dt`, m/s.
    fn tcp_speed(&self, from: &Joints, to: &Joints, dt: f64) -> f64 {
        let a = self.kinematics.fk(from).translation;
        let b = self.kinematics.fk(to).translation;
        a.distance(b) / dt
    }

    /// The shield's decision for `target` from `state`, and the state after it.
    fn evaluate(&self, state: &State, target: &Joints, dt: f64) -> Result<(Verdict, State), Refusal> {
        if !dt.is_finite() || dt <= 0.0 {
            return Err(Refusal::BadTimeStep { dt });
        }
        self.position_ok(target)?;

        let lim = &self.limits;
        let requested: Joints = std::array::from_fn(|i| (target[i] - state.q[i]) / dt);
        let bounds: [Bounds; 6] = std::array::from_fn(|i| {
            Bounds::new(
                state.q[i],
                state.qd[i],
                lim.joints.min[i],
                lim.joints.max[i],
                lim.max_joint_vel[i],
                lim.max_joint_acc[i],
                dt,
            )
        });

        // The largest s in [0, 1] with s·requested inside every joint's range keeps the step's direction.
        let mut s_lo: f64 = 0.0;
        let mut s_hi: f64 = 1.0;
        let mut binding: Option<usize> = None;
        for (i, b) in bounds.iter().enumerate() {
            let r = requested[i];
            let (lo_s, hi_s) = if r > 0.0 {
                (b.lo / r, b.hi / r)
            } else if r < 0.0 {
                (b.hi / r, b.lo / r)
            } else if b.lo <= 0.0 && b.hi >= 0.0 {
                (f64::NEG_INFINITY, f64::INFINITY)
            } else {
                (f64::INFINITY, f64::NEG_INFINITY)
            };
            s_lo = s_lo.max(lo_s);
            if hi_s < s_hi {
                s_hi = hi_s;
                binding = Some(i);
            }
        }
        let scalable = s_lo <= s_hi;
        let s0 = if scalable { s_hi.max(0.0) } else { 1.0 };
        let velocity_at = |s: f64| -> Joints { std::array::from_fn(|i| bounds[i].clamp(s * requested[i])) };

        let mut qd = velocity_at(s0);
        let mut why = if scalable {
            binding.filter(|_| s0 < 1.0).map(|joint| Intervention::Scaled {
                scale: s0,
                cause: bounds[joint].binding_upper(requested[joint]),
                joint,
                requested: requested[joint],
                allowed: qd[joint],
            })
        } else {
            let joint = (0..6).find(|&i| qd[i] != requested[i]).unwrap_or(0);
            Some(Intervention::Redirected { joint, requested: requested[joint], allowed: qd[joint] })
        };

        // TCP speed. Over the cap, the step is slowed to TCP_AIM of the cap, leaving headroom for the next tick's change
        // in geometry. The slowest candidates are every joint towards 0 and the previous velocity braked uniformly
        // (which keeps the joints' mix, so contributions that cancel keep cancelling). Every candidate is inside each
        // joint's range, and the ranges form a box, so any blend of two candidates is too.
        let cap = lim.max_tcp_speed;
        let step = |qd: &Joints| -> Joints { std::array::from_fn(|i| state.q[i] + qd[i] * dt) };
        let speed_of = |qd: &Joints| self.tcp_speed(&state.q, &step(qd), dt);
        let speed0 = speed_of(&qd);
        if speed0 > cap {
            let aim = cap * TCP_AIM;
            let towards_zero = velocity_at(0.0);
            let brake = (0..6)
                .filter(|&i| state.qd[i] != 0.0)
                .map(|i| 1.0 - lim.max_joint_acc[i] * dt / state.qd[i].abs())
                .fold(0.0, f64::max);
            let braked: Joints = std::array::from_fn(|i| bounds[i].clamp(brake * state.qd[i]));
            let (floor, floor_speed) = [towards_zero, braked]
                .into_iter()
                .map(|c| (c, speed_of(&c)))
                .fold((towards_zero, f64::INFINITY), |best, c| if c.1 < best.1 { c } else { best });
            if floor_speed > cap {
                return Err(Refusal::TcpTooFast { speed: floor_speed, cap });
            }
            let blend =
                |l: f64| -> Joints { std::array::from_fn(|i| bounds[i].clamp(floor[i] + l * (qd[i] - floor[i]))) };
            let (mut good, mut bad) = (0.0, 1.0);
            if floor_speed <= aim {
                for _ in 0..TCP_BISECTIONS {
                    let mid = 0.5 * (good + bad);
                    if speed_of(&blend(mid)) <= aim {
                        good = mid;
                    } else {
                        bad = mid;
                    }
                }
            }
            qd = blend(good);
            let sent = speed_of(&qd);
            let asked = self.tcp_speed(&state.q, target, dt);
            why = Some(Intervention::TcpSpeed { requested: asked, sent, cap });
        }

        match why {
            None => {
                let next = State { q: *target, qd: requested };
                Ok((Verdict::Pass(*target), next))
            }
            Some(why) => {
                let q = step(&qd);
                // A clamped step can overshoot the target: check where it actually goes.
                self.position_ok(&q)?;
                Ok((Verdict::Limited { q, why }, State { q, qd }))
            }
        }
    }
}

/// One joint's allowed velocity range for the next tick.
#[derive(Clone, Copy, Debug)]
struct Bounds {
    lo: f64,
    hi: f64,
    vel: f64,
    acc_lo: f64,
    acc_hi: f64,
    brake_lo: f64,
    brake_hi: f64,
}

impl Bounds {
    /// The range is the intersection of the velocity cap, the acceleration cap from the current velocity, and the
    /// stopping-distance cap towards each limit.
    ///
    /// Stopping distance: after a tick at velocity `v` the joint is at `q + v·dt`, and stopping from there at `a` takes
    /// `v²/(2a)` more. Keeping `v·dt + v²/(2a) ≤ d`, with `d` the distance to the limit, gives
    /// `v ≤ −a·dt + √(a²·dt² + 2·a·d)`. If the current state can stop inside the limits, so can the state after any
    /// step this allows, so the range is never empty.
    fn new(q: f64, qd: f64, min: f64, max: f64, vel: f64, acc: f64, dt: f64) -> Self {
        let brake = |d: f64| -acc * dt + (acc * acc * dt * dt + 2.0 * acc * d.max(0.0)).sqrt();
        let acc_lo = qd - acc * dt;
        let acc_hi = qd + acc * dt;
        let brake_hi = brake(max - q);
        let brake_lo = -brake(q - min);
        let lo = (-vel).max(acc_lo).max(brake_lo);
        let hi = vel.min(acc_hi).min(brake_hi);
        // Rounding can leave lo a hair above hi; settle on the bound that decelerates.
        let (lo, hi) = if lo <= hi { (lo, hi) } else { (hi.min(lo), hi.min(lo)) };
        Self { lo, hi, vel, acc_lo, acc_hi, brake_lo, brake_hi }
    }

    fn clamp(&self, v: f64) -> f64 {
        v.clamp(self.lo, self.hi)
    }

    /// Which constraint sets the bound a requested velocity `r` runs into.
    fn binding_upper(&self, r: f64) -> Constraint {
        let (bound, vel, acc, brake) = if r >= 0.0 {
            (self.hi, self.vel, self.acc_hi, self.brake_hi)
        } else {
            (-self.lo, self.vel, -self.acc_lo, -self.brake_lo)
        };
        if bound == brake && brake < vel && brake <= acc {
            Constraint::StoppingDistance
        } else if bound == acc && acc < vel {
            Constraint::Acceleration
        } else {
            Constraint::Velocity
        }
    }
}
