//! The arm's connection state as types: motion exists only on an armed arm, and arming takes a token.

use ur_kinematics::{Joints, Kinematics};
use vision_types::{ArmId, ArmModel};

use crate::limits::Limits;
use crate::shield::{Shield, ShieldError, Verdict};
use crate::stop::{StopProfile, StopRamp};

/// Not connected.
#[derive(Debug)]
pub struct Disconnected;
/// Connected and reading state; it can't move.
#[derive(Debug)]
pub struct Monitoring;
/// Armed: it can move, through its shield.
#[derive(Debug)]
pub struct Armed {
    shield: Shield,
}

/// Permission to arm once. It can't be written outside this crate, copied or cloned, and arming uses it up, so
/// nothing re-arms by itself (invariant 7).
///
/// In M0 the only way to get one is [`ArmToken::simulation`]. M3 adds the operator-authenticated path for a real arm
/// and splits tokens by backend.
#[derive(Debug)]
pub struct ArmToken {
    _private: (),
}

impl ArmToken {
    /// A token for arming a simulated arm.
    pub fn simulation() -> Self {
        Self { _private: () }
    }
}

/// Arming was refused: the arm, still monitoring, and why.
#[derive(Debug)]
pub struct ArmRefused {
    /// The arm, still monitoring.
    pub arm: Arm<Monitoring>,
    /// Why it was refused.
    pub error: ShieldError,
}

/// One arm, in state `S`: [`Disconnected`], [`Monitoring`] or [`Armed`].
#[derive(Debug)]
pub struct Arm<S> {
    id: ArmId,
    model: ArmModel,
    limits: Limits,
    kinematics: Kinematics,
    state: S,
}

impl<S> Arm<S> {
    /// The arm's id.
    pub fn id(&self) -> &ArmId {
        &self.id
    }

    /// The limits its shield enforces when armed.
    pub fn limits(&self) -> &Limits {
        &self.limits
    }

    fn into_state<T>(self, state: T) -> Arm<T> {
        Arm { id: self.id, model: self.model, limits: self.limits, kinematics: self.kinematics, state }
    }
}

impl Arm<Disconnected> {
    /// A disconnected arm. Fails if the limits are wrong for `model`.
    pub fn new(id: ArmId, model: ArmModel, limits: Limits, kinematics: Kinematics) -> Result<Self, ShieldError> {
        limits.validate(model).map_err(ShieldError::Limits)?;
        Ok(Self { id, model, limits, kinematics, state: Disconnected })
    }

    /// Connects (in M0 there are no backends, so only the state changes).
    pub fn connect(self) -> Arm<Monitoring> {
        self.into_state(Monitoring)
    }
}

impl Arm<Monitoring> {
    /// Arms at rest at position `at`, using up `token`. Gives the arm back, still monitoring, if `at` is outside the
    /// limits or the workspace.
    pub fn arm(self, token: ArmToken, at: Joints) -> Result<Arm<Armed>, Box<ArmRefused>> {
        let ArmToken { _private: () } = token;
        match Shield::new(self.limits, self.model, self.kinematics, at) {
            Ok(shield) => Ok(self.into_state(Armed { shield })),
            Err(error) => Err(Box::new(ArmRefused { arm: self, error })),
        }
    }

    /// Disconnects.
    pub fn disconnect(self) -> Arm<Disconnected> {
        self.into_state(Disconnected)
    }
}

impl Arm<Armed> {
    /// Sends one target through the shield, `dt` seconds after the last. Send only what a `Pass` or `Limited`
    /// returns; after a `Reject`, call [`Arm::stop`].
    pub fn servo(&mut self, target: &Joints, dt: f64) -> Verdict {
        self.state.shield.check(target, dt)
    }

    /// The shield.
    pub fn shield(&self) -> &Shield {
        &self.state.shield
    }

    /// Stops and disarms: the ramp from the last target let through, at its velocity, decelerating at the
    /// acceleration caps. Arming again takes a new token.
    pub fn stop(self) -> (Arm<Monitoring>, StopRamp) {
        let (q, qd) = self.state.shield.last();
        let ramp = match StopProfile::new(self.limits.max_joint_acc) {
            Ok(profile) => profile.ramp(q, qd),
            // Unreachable: the limits were validated when the arm was made. Hold position rather than panic.
            Err(_) => StopProfile::hold().ramp(q, [0.0; 6]),
        };
        (self.into_state(Monitoring), ramp)
    }
}
