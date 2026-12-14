//! Body poses along the chain.

use glam::{DAffine3, DQuat};

use crate::{MjcfError, Model};

impl Model {
    /// Each body's pose in the model's world frame, at joint values `q` (rad, in [`Model::joints`] order).
    ///
    /// A body's pose is its parent's, times `T(pos)·R(quat)`, times its joint's rotation about the joint's axis through
    /// the joint's position: `T(p)·R(axis, q)·T(−p)`.
    pub fn body_poses(&self, q: &[f64]) -> Result<Vec<DAffine3>, MjcfError> {
        if q.len() != self.joints.len() {
            return Err(MjcfError::JointCount { expected: self.joints.len(), given: q.len() });
        }
        let mut poses: Vec<DAffine3> = Vec::with_capacity(self.bodies.len());
        for body in &self.bodies {
            let parent = body.parent.and_then(|p| poses.get(p)).copied().unwrap_or(DAffine3::IDENTITY);
            let mut pose = parent * DAffine3::from_rotation_translation(body.quat, body.pos);
            if let Some((joint, angle)) = body.joint.and_then(|j| Some((self.joints.get(j)?, *q.get(j)?))) {
                pose = pose
                    * DAffine3::from_translation(joint.pos)
                    * DAffine3::from_quat(DQuat::from_axis_angle(joint.axis, angle))
                    * DAffine3::from_translation(-joint.pos);
            }
            poses.push(pose);
        }
        Ok(poses)
    }

    /// The named site's pose in the model's world frame, at joint values `q`.
    pub fn site_pose(&self, name: &str, q: &[f64]) -> Result<DAffine3, MjcfError> {
        let poses = self.body_poses(q)?;
        for (body, pose) in self.bodies.iter().zip(&poses) {
            if let Some(site) = body.sites.iter().find(|s| s.name.as_deref() == Some(name)) {
                return Ok(*pose * DAffine3::from_rotation_translation(site.quat, site.pos));
            }
        }
        Err(MjcfError::NoSite(name.to_owned()))
    }

    /// The body with this name.
    pub fn body(&self, name: &str) -> Option<usize> {
        self.bodies.iter().position(|b| b.name.as_deref() == Some(name))
    }
}
