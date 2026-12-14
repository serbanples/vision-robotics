// `servo` exists only on an armed arm.
use ur_kinematics::Kinematics;
use vision_safety::{Arm, Limits};
use vision_types::{ArmId, ArmModel};

fn main() {
    let m = ArmModel::Ur5e;
    let limits = Limits::defaults(m, m.hardware_limits()).unwrap();
    let mut arm = Arm::new(ArmId("a".into()), m, limits, Kinematics::new(m.dh())).unwrap().connect();
    arm.servo(&[0.0; 6], 0.002);
}
