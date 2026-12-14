//! The Visual Components joint chain and its mapping to UR's DH kinematics (decision 0003).
//!
//! megatron moves each arm along its VC chain: per joint a fixed `offset` matrix, then a rotation about the joint's
//! axis (`Z Y Y Y X Z`) through `sign · q`, in degrees and millimetres. Vision moves arms with `ur-kinematics`' DH
//! model. [`VcDhMapping::UR`] maps one onto the other exactly, for the UR5e and the UR10e chains in the station, and
//! [`check_chain`] measures how well a chain follows it, so an import can refuse one that doesn't.

use std::f64::consts::FRAC_PI_2;

use ur_kinematics::{DAffine3, DMat3, DVec3, DhParams, Joints, Kinematics, rotation_log};

use crate::station::StationRobot;
use crate::three::{Matrix4, deg_to_rad};

/// megatron's `forwardKinematics` (`src/simulation/kinematics.ts`): the flange pose in the world, in millimetres, at
/// joint values `q_deg` in degrees. Its arithmetic is three.js's, so it reproduces megatron's numbers.
pub fn vc_fk(robot: &StationRobot, q_deg: &[f64; 6]) -> Matrix4 {
    let mut chain = Matrix4(robot.base);
    for (joint, q) in robot.joints.iter().zip(q_deg) {
        let angle = deg_to_rad(q * joint.sign);
        let rotation = match joint.axis {
            'X' => Matrix4::rotation_x(angle),
            'Y' => Matrix4::rotation_y(angle),
            _ => Matrix4::rotation_z(angle),
        };
        chain = chain.multiply(&Matrix4(joint.offset)).multiply(&rotation);
    }
    chain
}

/// megatron's chain frames: the base, then the frame after each joint (mm, world). Frame `i + 1`'s origin is where
/// joint `i`'s offset puts it, so it lies on joint `i`'s axis.
pub fn vc_frames(robot: &StationRobot, q_deg: &[f64; 6]) -> [Matrix4; 7] {
    let mut frames = [Matrix4(robot.base); 7];
    let mut chain = Matrix4(robot.base);
    for (i, (joint, q)) in robot.joints.iter().zip(q_deg).enumerate() {
        let angle = deg_to_rad(q * joint.sign);
        let rotation = match joint.axis {
            'X' => Matrix4::rotation_x(angle),
            'Y' => Matrix4::rotation_y(angle),
            _ => Matrix4::rotation_z(angle),
        };
        chain = chain.multiply(&Matrix4(joint.offset)).multiply(&rotation);
        if let Some(f) = frames.get_mut(i + 1) {
            *f = chain;
        }
    }
    frames
}

/// Decision 0003's tolerance for [`check_chain`]: the largest difference measured over megatron's 10,000 FK samples,
/// rounded up to the next power of ten. Positions in mm.
pub const CHAIN_POSITION_MM: f64 = 1e-12;
/// Decision 0003's tolerance for [`check_chain`]: rotations in rad.
pub const CHAIN_ROTATION_RAD: f64 = 1e-15;

/// How a VC chain maps onto a DH model: `q_dh[i] = joint_sign[i] · rad(q_vc[i]) + joint_zero[i]`, and
/// `T_world_vcflange = T_world_vcbase · base · FK_dh(q_dh) · flange`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct VcDhMapping {
    /// Each joint's direction.
    pub joint_sign: [f64; 6],
    /// Each joint's zero offset (radians).
    pub joint_zero: [f64; 6],
    /// `T_vcbase_dhbase`: the DH base frame in the VC base frame (metres).
    pub base: DAffine3,
    /// `T_dhflange_vcflange`: the VC flange frame in the DH flange frame (metres).
    pub flange: DAffine3,
}

impl VcDhMapping {
    /// Decision 0003's mapping for UR arms: joints one to one, the same base, and the VC flange turned a quarter turn
    /// about the flange's z axis.
    pub const UR: VcDhMapping = VcDhMapping {
        joint_sign: [1.0; 6],
        joint_zero: [0.0; 6],
        base: DAffine3::IDENTITY,
        flange: DAffine3 { matrix3: DMat3::from_cols(DVec3::Y, DVec3::NEG_X, DVec3::Z), translation: DVec3::ZERO },
    };

    /// The angle of [`VcDhMapping::UR`]'s flange turn, for the record: +90°.
    pub const UR_FLANGE_TURN: f64 = FRAC_PI_2;

    /// DH joint values (radians) for VC joint values (degrees).
    pub fn joints_to_dh(&self, q_vc_deg: &[f64; 6]) -> Joints {
        std::array::from_fn(|i| {
            self.joint_sign.get(i).copied().unwrap_or(1.0) * q_vc_deg.get(i).copied().unwrap_or(0.0).to_radians()
                + self.joint_zero.get(i).copied().unwrap_or(0.0)
        })
    }

    /// The VC flange in the world (metres), computed with DH kinematics.
    pub fn vc_flange(&self, kin: &Kinematics, t_world_vcbase: &DAffine3, q_vc_deg: &[f64; 6]) -> DAffine3 {
        *t_world_vcbase * self.base * kin.fk_flange(&self.joints_to_dh(q_vc_deg)) * self.flange
    }
}

/// A column-major 4×4 in millimetres as an affine transform in metres.
pub fn affine_m(m: &[f64; 16]) -> DAffine3 {
    let c = |i: usize| m.get(i).copied().unwrap_or(0.0);
    DAffine3::from_cols_array(&[
        c(0),
        c(1),
        c(2),
        c(4),
        c(5),
        c(6),
        c(8),
        c(9),
        c(10),
        c(12) / 1000.0,
        c(13) / 1000.0,
        c(14) / 1000.0,
    ])
}

/// The difference between two poses: position (mm) and rotation angle (rad).
pub fn pose_difference(a: &DAffine3, b: &DAffine3) -> (f64, f64) {
    let position = (a.translation - b.translation).length() * 1000.0;
    let rotation = rotation_log(&(a.matrix3.transpose() * b.matrix3)).length();
    (position, rotation)
}

/// How closely a chain follows a DH model under a mapping: the largest differences over [`check_poses`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ChainAgreement {
    /// The largest flange position difference (mm).
    pub position_mm: f64,
    /// The joint values (degrees) where it occurred.
    pub position_at: [f64; 6],
    /// The largest flange rotation difference (rad).
    pub rotation_rad: f64,
    /// The joint values (degrees) where it occurred.
    pub rotation_at: [f64; 6],
}

impl ChainAgreement {
    /// Whether both differences are within the given tolerances.
    pub fn within(&self, position_mm: f64, rotation_rad: f64) -> bool {
        self.position_mm <= position_mm && self.rotation_rad <= rotation_rad
    }
}

/// The 64 joint vectors (degrees) [`check_chain`] compares at: the zero pose, then 63 from a fixed splitmix64 sequence,
/// uniform over ±360° in whole millidegrees.
pub fn check_poses() -> Vec<[f64; 6]> {
    let mut state: u64 = 0x5eed_0003;
    let mut next = || {
        state = state.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = state;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        z ^ (z >> 31)
    };
    let mut poses = vec![[0.0; 6]];
    for _ in 0..63 {
        poses.push(std::array::from_fn(|_| (next() % 720_001) as f64 / 1000.0 - 360.0));
    }
    poses
}

/// Compares a robot's VC chain ([`vc_fk`]) with a DH model under `mapping`, at [`check_poses`].
pub fn check_chain(robot: &StationRobot, dh: &DhParams, mapping: &VcDhMapping) -> ChainAgreement {
    let kin = Kinematics::new(*dh);
    let base = affine_m(&robot.base);
    let mut agreement =
        ChainAgreement { position_mm: 0.0, position_at: [0.0; 6], rotation_rad: 0.0, rotation_at: [0.0; 6] };
    for q in check_poses() {
        let vc = affine_m(&vc_fk(robot, &q).0);
        let (position, rotation) = pose_difference(&vc, &mapping.vc_flange(&kin, &base, &q));
        // A NaN counts as the worst, so a broken chain can't pass.
        if position.is_nan() || position > agreement.position_mm {
            agreement.position_mm = position;
            agreement.position_at = q;
        }
        if rotation.is_nan() || rotation > agreement.rotation_rad {
            agreement.rotation_rad = rotation;
            agreement.rotation_at = q;
        }
    }
    agreement
}
