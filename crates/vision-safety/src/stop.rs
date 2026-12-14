//! The stop: each joint decelerates at its acceleration cap until it is still, like URScript `stopj`.

use ur_kinematics::Joints;

use crate::limits::LimitsError;

/// Per-joint deceleration for stops, rad/s².
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StopProfile {
    decel: [f64; 6],
}

impl StopProfile {
    /// A profile decelerating each joint at `decel[i]`, which must be finite and positive.
    pub fn new(decel: [f64; 6]) -> Result<Self, LimitsError> {
        for (i, &a) in decel.iter().enumerate() {
            if !a.is_finite() || a <= 0.0 {
                return Err(LimitsError {
                    field: format!("decel[{i}]"),
                    message: format!("decel[{i}] is {a} rad/s²; give a finite positive deceleration"),
                });
            }
        }
        Ok(Self { decel })
    }

    /// A profile for an arm already at rest: used only to hold position.
    pub(crate) const fn hold() -> Self {
        Self { decel: [1.0; 6] }
    }

    /// The stop from position `q` moving at `qd`. Each joint decelerates at its full cap, so each stops in the
    /// shortest time and distance it can: joint `i` after `|qd_i| / a_i`, `qd_i² / (2·a_i)` further on. A non-finite
    /// velocity is taken as 0: that joint holds.
    pub fn ramp(&self, q: Joints, qd: Joints) -> StopRamp {
        let v0: Joints = std::array::from_fn(|i| if qd[i].is_finite() { qd[i] } else { 0.0 });
        let t_stop: Joints = std::array::from_fn(|i| v0[i].abs() / self.decel[i]);
        let duration = t_stop.iter().copied().fold(0.0, f64::max);
        StopRamp { q0: q, v0, decel: self.decel, t_stop, duration }
    }
}

/// A planned stop: positions and velocities over time, in closed form.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StopRamp {
    q0: Joints,
    v0: Joints,
    decel: [f64; 6],
    t_stop: Joints,
    duration: f64,
}

impl StopRamp {
    /// Time until every joint is still, s.
    pub fn duration(&self) -> f64 {
        self.duration
    }

    /// Where each joint comes to rest.
    pub fn rest(&self) -> Joints {
        self.at(self.duration).0
    }

    /// Position and velocity `t` seconds into the stop (clamped to `0..=duration`).
    pub fn at(&self, t: f64) -> (Joints, Joints) {
        let t = if t.is_finite() { t.clamp(0.0, self.duration) } else { self.duration };
        let mut q = self.q0;
        let mut qd = [0.0; 6];
        for i in 0..6 {
            let ti = t.min(self.t_stop[i]);
            let a = self.decel[i] * self.v0[i].signum();
            q[i] = self.q0[i] + self.v0[i] * ti - 0.5 * a * ti * ti;
            qd[i] = if t < self.t_stop[i] { self.v0[i] - a * ti } else { 0.0 };
        }
        (q, qd)
    }

    /// One target per tick of `dt` seconds, the last at exactly the end of the stop. An arm already still gets one
    /// tick at its position. A `dt` that is not finite and positive gives one tick at the starting position: an
    /// immediate stop.
    pub fn ticks(&self, dt: f64) -> impl Iterator<Item = Joints> + '_ {
        let valid = dt.is_finite() && dt > 0.0;
        let n = if !valid || self.duration == 0.0 { 1 } else { ((self.duration / dt).ceil() as usize).max(1) };
        (1..=n).map(move |k| {
            if !valid {
                self.q0
            } else if k == n {
                self.rest()
            } else {
                self.at(k as f64 * dt).0
            }
        })
    }
}
