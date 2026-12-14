//! Motion limits, their per-model ceilings, and their defaults.

use std::f64::consts::PI;
use std::fmt;

use ur_kinematics::{DVec3, JointLimits};
use vision_types::ArmModel;

/// Default joint velocity cap, rad/s (60°/s): M0 §5.4's bring-up choice, below every model's ceiling.
pub const DEFAULT_JOINT_VEL: f64 = 1.05;
/// Default joint acceleration cap, rad/s²: M0 §5.4's choice. UR publishes no acceleration limits, so it is also the
/// ceiling.
pub const DEFAULT_JOINT_ACC: f64 = 2.0;
/// Default TCP speed cap, m/s: M0 §5.4's bring-up choice. With no cited ceiling, it is also the ceiling.
pub const DEFAULT_TCP_SPEED: f64 = 0.25;
/// Default margin between the arm's joint limits and the shield's, rad (2°): M0 §5.4's choice.
pub const DEFAULT_JOINT_MARGIN: f64 = 2.0 * PI / 180.0;

/// Joint names in RTDE order, for messages.
pub(crate) const JOINT_NAMES: [&str; 6] = ["base", "shoulder", "elbow", "wrist 1", "wrist 2", "wrist 3"];

/// `joint 3 (elbow)`: joints are numbered from 1 in messages.
pub(crate) fn joint_label(i: usize) -> String {
    format!("joint {} ({})", i + 1, JOINT_NAMES.get(i).copied().unwrap_or("?"))
}

/// The most a configuration may allow for a model. Config may lower any limit, never raise it above these.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ModelCeilings {
    /// Joint velocity maxima, rad/s.
    pub max_joint_vel: [f64; 6],
    /// Joint acceleration maxima, rad/s².
    pub max_joint_acc: [f64; 6],
    /// TCP speed maximum, m/s.
    pub max_tcp_speed: f64,
}

impl ModelCeilings {
    /// The ceilings for `model`.
    ///
    /// - Joint velocity: `max_velocity` in Universal Robots' `ur_description`, `config/<model>/joint_limits.yaml`
    ///   (rolling, commit `0eb1a861`, fetched 2026-12-06), which cites the UR5e and UR10e User Manuals v5.8 and the
    ///   UR5/CB3 User Manual v3.13. UR5e and CB3 UR5: 180°/s on every joint. UR10e: 120°/s base and shoulder, 180°/s
    ///   the rest.
    /// - Joint acceleration and TCP speed: UR publishes no limits (every `joint_limits.yaml` says "acceleration limits
    ///   are not publicly available"), so the defaults are the ceilings until a source is recorded.
    pub const fn of(model: ArmModel) -> Self {
        const FAST: f64 = PI; // 180°/s
        const SLOW: f64 = 2.0 * PI / 3.0; // 120°/s
        let max_joint_vel = match model {
            ArmModel::Ur5e | ArmModel::Ur5Cb3 => [FAST; 6],
            ArmModel::Ur10e => [SLOW, SLOW, FAST, FAST, FAST, FAST],
        };
        Self { max_joint_vel, max_joint_acc: [DEFAULT_JOINT_ACC; 6], max_tcp_speed: DEFAULT_TCP_SPEED }
    }
}

/// Where the TCP may be, in the arm's base frame: inside an axis-aligned box **and** at a horizontal distance from the
/// base column between `r_inner` and `r_outer`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Workspace {
    /// `(min, max)` for x, y and z, metres.
    pub aabb: [(f64, f64); 3],
    /// The keep-out radius around the base column, metres.
    pub r_inner: f64,
    /// The outer reach limit, metres.
    pub r_outer: f64,
}

impl Workspace {
    /// The default workspace for `model`: `r_inner` / `r_outer` with the box around the reach cylinder (x, y and z
    /// each within ±`r_outer`), so by default the box adds nothing.
    ///
    /// - UR5e 0.20 / 0.80 m: v1 `python_urtde/common/safety.py` `REACH`, "pulled in from the arm's nominal reach".
    /// - UR10e 0.20 / 1.20 m: chosen in M0 §5.4.
    /// - CB3 UR5 0.20 / 0.80 m: the UR5e's numbers.
    pub const fn default_for(model: ArmModel) -> Self {
        let r_outer = match model {
            ArmModel::Ur5e | ArmModel::Ur5Cb3 => 0.80,
            ArmModel::Ur10e => 1.20,
        };
        Self { aabb: [(-r_outer, r_outer); 3], r_inner: 0.20, r_outer }
    }

    /// Whether `p` (the TCP in the base frame) is inside; the first bound it breaks otherwise, the reach cylinder
    /// before the box.
    pub fn check(&self, p: DVec3) -> Result<(), WorkspaceViolation> {
        let r = p.x.hypot(p.y);
        if r < self.r_inner {
            return Err(WorkspaceViolation::TooClose { r, r_inner: self.r_inner });
        }
        if r > self.r_outer {
            return Err(WorkspaceViolation::TooFar { r, r_outer: self.r_outer });
        }
        let v = p.to_array();
        for (axis, (&value, &(lo, hi))) in v.iter().zip(self.aabb.iter()).enumerate() {
            if !(lo..=hi).contains(&value) {
                return Err(WorkspaceViolation::Box { axis, value, lo, hi });
            }
        }
        Ok(())
    }
}

/// The workspace bound a TCP position breaks.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum WorkspaceViolation {
    /// Outside the box on one axis (0 = x, 1 = y, 2 = z).
    Box {
        /// The axis.
        axis: usize,
        /// The TCP's coordinate, metres.
        value: f64,
        /// The box's lower bound, metres.
        lo: f64,
        /// The box's upper bound, metres.
        hi: f64,
    },
    /// Closer to the base column than `r_inner`.
    TooClose {
        /// The TCP's horizontal distance from the base column, metres.
        r: f64,
        /// The keep-out radius, metres.
        r_inner: f64,
    },
    /// Farther from the base column than `r_outer`.
    TooFar {
        /// The TCP's horizontal distance from the base column, metres.
        r: f64,
        /// The reach limit, metres.
        r_outer: f64,
    },
}

impl fmt::Display for WorkspaceViolation {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match *self {
            Self::Box { axis, value, lo, hi } => write!(
                f,
                "TCP {} {value:+.3} m is outside the workspace box {lo:+.3}..{hi:+.3} m (base frame)",
                ["x", "y", "z"].get(axis).copied().unwrap_or("?")
            ),
            Self::TooClose { r, r_inner } => write!(
                f,
                "TCP is {r:.3} m from the base column, inside the {r_inner:.3} m keep-out; move the target away from the base"
            ),
            Self::TooFar { r, r_outer } => write!(
                f,
                "TCP is {r:.3} m from the base column, beyond the {r_outer:.3} m reach limit; move the target closer"
            ),
        }
    }
}

/// The shield's limits for one arm. Build them with [`Limits::defaults`] and lower what config asks; [`Limits::validate`]
/// refuses anything above the model's [`ModelCeilings`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Limits {
    /// Joint position limits: the arm's limits narrowed by a margin on each side, rad.
    pub joints: JointLimits,
    /// Joint velocity caps, rad/s.
    pub max_joint_vel: [f64; 6],
    /// Joint acceleration caps, rad/s². Stops decelerate at these too.
    pub max_joint_acc: [f64; 6],
    /// TCP speed cap, m/s.
    pub max_tcp_speed: f64,
    /// Where the TCP may be, in the arm's base frame.
    pub workspace: Workspace,
}

/// A limit that is wrong: where it is and a sentence saying what to change.
#[derive(Clone, Debug, PartialEq, thiserror::Error)]
#[error("{message}")]
pub struct LimitsError {
    /// The limit, such as `max_joint_vel[0]`.
    pub field: String,
    /// A sentence that starts with the field, says what is wrong and how to fix it.
    pub message: String,
}

impl LimitsError {
    fn new(field: impl Into<String>, what: impl fmt::Display) -> Self {
        let field = field.into();
        let message = format!("{field} {what}");
        Self { field, message }
    }
}

impl Limits {
    /// The defaults for `model`, with `arm_limits` (the station's limits for the arm) narrowed by
    /// [`DEFAULT_JOINT_MARGIN`].
    pub fn defaults(model: ArmModel, arm_limits: JointLimits) -> Result<Self, LimitsError> {
        Self::with_margin(model, arm_limits, DEFAULT_JOINT_MARGIN)
    }

    /// The defaults for `model`, with `arm_limits` narrowed by `margin` radians on each side.
    pub fn with_margin(model: ArmModel, arm_limits: JointLimits, margin: f64) -> Result<Self, LimitsError> {
        if !margin.is_finite() || margin < 0.0 {
            return Err(LimitsError::new(
                "joint_margin",
                format_args!("is {margin} rad; give a finite margin of 0 or more"),
            ));
        }
        let mut joints = arm_limits;
        for i in 0..6 {
            joints.min[i] += margin;
            joints.max[i] -= margin;
            if !ordered(joints.min[i], joints.max[i]) {
                return Err(LimitsError::new(
                    format!("joints[{i}]"),
                    format_args!(
                        "of {} has no range left: {:.4}..{:.4} rad narrowed by {margin:.4} rad; widen the arm's limits or lower the margin",
                        joint_label(i),
                        arm_limits.min[i],
                        arm_limits.max[i],
                    ),
                ));
            }
        }
        Ok(Self {
            joints,
            max_joint_vel: [DEFAULT_JOINT_VEL; 6],
            max_joint_acc: [DEFAULT_JOINT_ACC; 6],
            max_tcp_speed: DEFAULT_TCP_SPEED,
            workspace: Workspace::default_for(model),
        })
    }

    /// Every problem with these limits for `model`: numbers must be finite and positive, no cap may exceed the
    /// model's ceiling, joint limits must be ordered and within the model's, and the workspace must be well formed.
    pub fn validate(&self, model: ArmModel) -> Result<(), Vec<LimitsError>> {
        let mut problems = Vec::new();
        let ceil = ModelCeilings::of(model);
        let hw = model.hardware_limits();

        for i in 0..6 {
            let (lo, hi) = (self.joints.min[i], self.joints.max[i]);
            let field = format!("joints[{i}]");
            if !lo.is_finite() || !hi.is_finite() {
                problems.push(LimitsError::new(
                    field,
                    format_args!("of {} is not finite; give numbers in radians", joint_label(i)),
                ));
            } else if lo >= hi {
                problems.push(LimitsError::new(
                    field,
                    format_args!("of {} is {lo:.4}..{hi:.4} rad, which is empty; give min < max", joint_label(i)),
                ));
            } else if lo < hw.min[i] || hi > hw.max[i] {
                problems.push(LimitsError::new(
                    field,
                    format_args!(
                        "of {} is {lo:.4}..{hi:.4} rad, wider than the {model}'s {:.4}..{:.4} rad; narrow it",
                        joint_label(i),
                        hw.min[i],
                        hw.max[i],
                    ),
                ));
            }
        }
        for i in 0..6 {
            cap(
                &mut problems,
                &format!("max_joint_vel[{i}]"),
                self.max_joint_vel[i],
                ceil.max_joint_vel[i],
                "rad/s",
                model,
            );
        }
        for i in 0..6 {
            cap(
                &mut problems,
                &format!("max_joint_acc[{i}]"),
                self.max_joint_acc[i],
                ceil.max_joint_acc[i],
                "rad/s²",
                model,
            );
        }
        cap(&mut problems, "max_tcp_speed", self.max_tcp_speed, ceil.max_tcp_speed, "m/s", model);

        let ws = &self.workspace;
        for (axis, &(lo, hi)) in ws.aabb.iter().enumerate() {
            let field = format!("workspace.aabb.{}", ["x", "y", "z"][axis]);
            if !lo.is_finite() || !hi.is_finite() {
                problems.push(LimitsError::new(field, "is not finite; give the box in metres"));
            } else if lo >= hi {
                problems.push(LimitsError::new(
                    field,
                    format_args!("is {lo:+.3}..{hi:+.3} m, which is empty; give min < max"),
                ));
            }
        }
        if !ws.r_inner.is_finite() || ws.r_inner < 0.0 {
            problems.push(LimitsError::new(
                "workspace.r_inner",
                format_args!("is {} m; give a finite radius of 0 or more", ws.r_inner),
            ));
        }
        if !ws.r_outer.is_finite() || ws.r_outer <= 0.0 {
            problems.push(LimitsError::new(
                "workspace.r_outer",
                format_args!("is {} m; give a finite positive radius", ws.r_outer),
            ));
        } else if ws.r_inner.is_finite() && ws.r_inner >= ws.r_outer {
            problems.push(LimitsError::new(
                "workspace.r_outer",
                format_args!("is {:.3} m, not beyond r_inner {:.3} m; give r_inner < r_outer", ws.r_outer, ws.r_inner),
            ));
        }

        if problems.is_empty() { Ok(()) } else { Err(problems) }
    }
}

fn cap(problems: &mut Vec<LimitsError>, field: &str, value: f64, ceiling: f64, unit: &str, model: ArmModel) {
    if !value.is_finite() || value <= 0.0 {
        problems.push(LimitsError::new(field, format_args!("is {value} {unit}; give a finite positive number")));
    } else if value > ceiling {
        problems.push(LimitsError::new(
            field,
            format_args!("is {value:.4} {unit}, above the {model}'s ceiling of {ceiling:.4} {unit}; lower it"),
        ));
    }
}

/// `lo < hi`, false when either is NaN.
fn ordered(lo: f64, hi: f64) -> bool {
    lo < hi
}
