// `stop` consumes the armed arm: it can't be moved afterwards.
use ur_kinematics::Kinematics;
use vision_safety::{Arm, ArmToken, Limits};
use vision_types::{ArmId, ArmModel};

fn main() {
    let m = ArmModel::Ur5e;
    let limits = Limits::defaults(m, m.hardware_limits()).unwrap();
    let q = [0.0, -1.2, 1.5, -1.9, -1.57, 0.0];
    let arm = Arm::new(ArmId("a".into()), m, limits, Kinematics::new(m.dh())).unwrap().connect();
    let mut armed = arm.arm(ArmToken::simulation(), q).unwrap();
    let _stopped = armed.stop();
    armed.servo(&q, 0.002);
}
