//! Each arm model has its own name, DH table and hardware limits, from `ur-kinematics`.

use ur_kinematics::{DhParams, JointLimits};
use vision_types::{ArmModel, JointLimitsDef};

#[test]
fn each_model_has_its_constants() {
    let table = [
        (ArmModel::Ur5e, "ur5e", DhParams::UR5E, JointLimits::UR5E),
        (ArmModel::Ur10e, "ur10e", DhParams::UR10E, JointLimits::UR10E),
        (ArmModel::Ur5Cb3, "ur5_cb3", DhParams::UR5_CB3, JointLimits::UR5_CB3),
    ];
    assert_eq!(table.map(|row| row.0), ArmModel::ALL);
    for (model, name, dh, limits) in table {
        assert_eq!(model.as_str(), name);
        assert_eq!(model.to_string(), name);
        assert_eq!(serde_json::to_string(&model).unwrap(), format!("\"{name}\""));
        assert_eq!(serde_json::from_str::<ArmModel>(&format!("\"{name}\"")).unwrap(), model);
        assert_eq!(model.dh(), dh);
        assert_eq!(model.hardware_limits(), limits);
    }
}

#[test]
fn unknown_models_are_refused() {
    for bad in ["ur3e", "UR5e", "Ur5e", "ur5", ""] {
        let err = serde_json::from_str::<ArmModel>(&format!("\"{bad}\"")).unwrap_err().to_string();
        assert!(
            err.starts_with(&format!("unknown variant `{bad}`, expected one of `ur5e`, `ur10e`, `ur5_cb3`")),
            "{err}"
        );
    }
}

#[test]
fn joint_limits_convert_both_ways() {
    let l = JointLimits { min: [-1.0, -2.0, -3.0, -4.0, -5.0, -6.0], max: [1.0, 2.0, 3.0, 4.0, 5.0, 6.0] };
    let def = JointLimitsDef::from(l);
    assert_eq!((def.min, def.max), (l.min, l.max));
    assert_eq!(JointLimits::from(def), l);
}
