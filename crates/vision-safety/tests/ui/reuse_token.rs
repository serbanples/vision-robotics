// Arming uses the token up: it can't arm twice.
use ur_kinematics::Kinematics;
use vision_safety::{Arm, ArmToken, Limits};
use vision_types::{ArmId, ArmModel};

fn main() {
    let m = ArmModel::Ur5e;
    let limits = Limits::defaults(m, m.hardware_limits()).unwrap();
    let new = || Arm::new(ArmId("a".into()), m, limits, Kinematics::new(m.dh())).unwrap().connect();
    let q = [0.0, -1.2, 1.5, -1.9, -1.57, 0.0];
    let token = ArmToken::simulation();
    let _a = new().arm(token, q);
    let _b = new().arm(token, q);
}
