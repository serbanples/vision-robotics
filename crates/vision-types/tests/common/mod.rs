//! Shared test helpers: proptest strategies for any value (valid or not) and for valid stations only, and a
//! hand-written valid station that the validation tests break one thing at a time.

#![allow(dead_code)]

use std::f64::consts::FRAC_PI_2;

use proptest::prelude::*;
use proptest::sample::Index;
use vision_types::{
    ArmDef, ArmId, ArmModel, BoxProxy, CapsuleDef, EquipmentDef, EquipmentId, Frame, Freshness, JointLimitsDef, Joints,
    ObjectDef, ObjectId, Pose, SessionId, SessionTime, ShapeId, Source, SourceKind, Stamped, StationDef, StationId,
    ToolDef, UnixTime,
};

/// 2000 cases by default, or `PROPTEST_CASES`, like `ur-kinematics`.
pub fn config() -> ProptestConfig {
    let cases = std::env::var("PROPTEST_CASES").ok().and_then(|v| v.parse().ok()).unwrap_or(2000);
    ProptestConfig { cases, ..ProptestConfig::default() }
}

// ---- Any value, valid or not: for round trips and schemas, which don't depend on validity. ----

/// Any finite `f64`, from every class: normal, subnormal and zero, either sign, over the whole exponent range.
pub fn finite() -> impl Strategy<Value = f64> {
    use proptest::num::f64::{NEGATIVE, NORMAL, POSITIVE, SUBNORMAL, ZERO};
    prop_oneof![POSITIVE | NEGATIVE | NORMAL | SUBNORMAL | ZERO, -10.0..10.0]
}

pub fn text() -> impl Strategy<Value = String> {
    prop_oneof![any::<String>(), "[a-z0-9_-]{1,12}"]
}

fn small<T: std::fmt::Debug>(s: impl Strategy<Value = T>) -> impl Strategy<Value = Vec<T>> {
    prop::collection::vec(s, 0..3)
}

pub fn any_pose() -> impl Strategy<Value = Pose> {
    (prop::array::uniform3(finite()), prop::array::uniform4(finite()))
        .prop_map(|(translation, rotation)| Pose { translation, rotation })
}

pub fn any_box() -> impl Strategy<Value = BoxProxy> {
    (text(), text(), any_pose(), prop::array::uniform3(finite())).prop_map(|(id, name, pose, size)| BoxProxy {
        id: ShapeId(id),
        name,
        pose,
        size,
    })
}

pub fn any_capsule() -> impl Strategy<Value = CapsuleDef> {
    (text(), any::<u8>(), prop::array::uniform3(finite()), prop::array::uniform3(finite()), finite())
        .prop_map(|(id, frame, a, b, radius)| CapsuleDef { id: ShapeId(id), frame, a, b, radius })
}

pub fn any_model() -> impl Strategy<Value = ArmModel> {
    prop::sample::select(ArmModel::ALL.to_vec())
}

pub fn any_joints() -> impl Strategy<Value = Joints> {
    prop::array::uniform6(finite())
}

pub fn any_arm() -> impl Strategy<Value = ArmDef> {
    (
        (text(), text(), any_model(), any_pose(), any_joints()),
        (any_pose(), finite(), prop::array::uniform3(finite())),
        (small(any_capsule()), small(any_box()), any_joints(), any_joints()),
    )
        .prop_map(
            |((id, name, model, t_world_base, home), (t_flange_tcp, mass_kg, cog_m), (caps, att, min, max))| ArmDef {
                id: ArmId(id),
                name,
                model,
                t_world_base,
                home,
                tool: ToolDef { t_flange_tcp, mass_kg, cog_m },
                link_capsules: caps,
                attachments: att,
                limits: JointLimitsDef { min, max },
            },
        )
}

pub fn any_object() -> impl Strategy<Value = ObjectDef> {
    (text(), text(), text(), any_pose(), small(any_box())).prop_map(|(id, name, kind, pose, boxes)| ObjectDef {
        id: ObjectId(id),
        name,
        kind,
        pose,
        boxes,
    })
}

pub fn any_equipment() -> impl Strategy<Value = EquipmentDef> {
    (text(), text(), text(), any_pose(), small(any_box())).prop_map(|(id, name, kind, pose, boxes)| EquipmentDef {
        id: EquipmentId(id),
        name,
        kind,
        pose,
        boxes,
    })
}

pub fn any_station() -> impl Strategy<Value = StationDef> {
    (
        (text(), text()),
        small(any_arm()),
        small(any_equipment()),
        small(any_object()),
        small((text(), text())),
        small(text()),
    )
        .prop_map(|((id, name), arms, equipment, objects, pairs, omissions)| StationDef {
            id: StationId(id),
            name,
            arms,
            equipment,
            objects,
            excluded_pairs: pairs.into_iter().map(|(a, b)| (ShapeId(a), ShapeId(b))).collect(),
            omissions,
        })
}

pub fn any_source() -> impl Strategy<Value = Source> {
    prop::sample::select(Source::ALL.to_vec())
}

pub fn any_freshness() -> impl Strategy<Value = Freshness> {
    prop::sample::select(vec![Freshness::Fresh, Freshness::Stale, Freshness::Unknown])
}

pub fn any_stamped<S: SourceKind>() -> impl Strategy<Value = Stamped<Joints, S>> {
    (any_joints(), text(), any::<u64>(), any::<u64>(), any::<i64>(), text()).prop_map(
        |(value, arm, seq, t_mono, t_wall, session)| Stamped {
            value,
            source: S::default(),
            arm: ArmId(arm),
            seq,
            t_mono: SessionTime(t_mono),
            t_wall: UnixTime(t_wall),
            session: SessionId(session),
        },
    )
}

/// Ids as [`vision_types::is_valid_id`] accepts them.
pub fn valid_id() -> impl Strategy<Value = String> {
    "[a-z0-9][a-z0-9_-]{0,63}"
}

/// Every form of frame (only well-formed ids parse, so only those round-trip).
pub fn any_frame() -> impl Strategy<Value = Frame> {
    prop_oneof![
        Just(Frame::World),
        valid_id().prop_map(|id| Frame::Base(ArmId(id))),
        valid_id().prop_map(|id| Frame::Flange(ArmId(id))),
        valid_id().prop_map(|id| Frame::Tcp(ArmId(id))),
        valid_id().prop_map(Frame::Camera),
    ]
}

// ---- Valid stations only. ----

pub fn unit_quaternion() -> impl Strategy<Value = [f64; 4]> {
    prop::array::uniform4(-1.0..1.0_f64).prop_filter_map("too short to normalize", |q| {
        let n = q.iter().map(|c| c * c).sum::<f64>().sqrt();
        (n > 0.1).then(|| q.map(|c| c / n))
    })
}

pub fn valid_pose() -> impl Strategy<Value = Pose> {
    (prop::array::uniform3(-10.0..10.0_f64), unit_quaternion())
        .prop_map(|(translation, rotation)| Pose { translation, rotation })
}

fn valid_name() -> impl Strategy<Value = String> {
    "[A-Za-z][A-Za-z0-9 ]{0,15}"
}

/// A valid box whose id is `{prefix}-{suffix}`, so ids with different prefixes never collide.
fn valid_box(prefix: String) -> impl Strategy<Value = BoxProxy> {
    ("[a-z0-9]{0,6}", valid_name(), valid_pose(), prop::array::uniform3(1e-3..5.0_f64)).prop_map(
        move |(suffix, name, pose, size)| BoxProxy { id: ShapeId(format!("{prefix}-{suffix}")), name, pose, size },
    )
}

fn valid_capsule(prefix: String) -> impl Strategy<Value = CapsuleDef> {
    (0..=6_u8, prop::array::uniform3(-1.0..1.0_f64), prop::array::uniform3(-1.0..1.0_f64), 1e-3..0.5_f64)
        .prop_map(move |(frame, a, b, radius)| CapsuleDef { id: ShapeId(prefix.clone()), frame, a, b, radius })
}

/// Limits within the model's, and a home within them.
fn valid_limits(model: ArmModel) -> impl Strategy<Value = (JointLimitsDef, Joints)> {
    let hw = model.hardware_limits();
    prop::array::uniform6((0.0..1.0_f64, 0.0..1.0_f64, 0.0..=1.0_f64)).prop_filter_map("min == max", move |draws| {
        let mut limits = JointLimitsDef { min: hw.min, max: hw.max };
        let mut home = [0.0; 6];
        for (j, (a, b, c)) in draws.into_iter().enumerate() {
            let span = hw.max[j] - hw.min[j];
            let (lo, hi) = (hw.min[j] + span * a.min(b), hw.min[j] + span * a.max(b));
            if lo >= hi {
                return None;
            }
            limits.min[j] = lo.max(hw.min[j]);
            limits.max[j] = hi.min(hw.max[j]);
            home[j] = (lo + (hi - lo) * c).clamp(limits.min[j], limits.max[j]);
        }
        Some((limits, home))
    })
}

fn valid_arm(i: usize) -> impl Strategy<Value = ArmDef> {
    let id = format!("arm-{i}");
    any_model().prop_flat_map(move |model| {
        let id = id.clone();
        let caps: Vec<_> = (0..6).map(|k| valid_capsule(format!("{id}-link-{k}"))).collect();
        let atts = (0..3_usize).prop_flat_map({
            let id = id.clone();
            move |n| (0..n).map(|k| valid_box(format!("{id}-att-{k}"))).collect::<Vec<_>>()
        });
        (
            (valid_name(), valid_pose(), valid_limits(model)),
            (valid_pose(), 0.0..20.0_f64, prop::array::uniform3(-0.5..0.5_f64)),
            (caps, atts),
        )
            .prop_map(
                move |((name, t_world_base, (limits, home)), (t_flange_tcp, mass_kg, cog_m), (caps, atts))| ArmDef {
                    id: ArmId(id.clone()),
                    name,
                    model,
                    t_world_base,
                    home,
                    tool: ToolDef { t_flange_tcp, mass_kg, cog_m },
                    link_capsules: caps,
                    attachments: atts,
                    limits,
                },
            )
    })
}

fn valid_object(i: usize) -> impl Strategy<Value = ObjectDef> {
    let id = format!("obj-{i}");
    (valid_name(), valid_name(), valid_pose(), 0..3_usize).prop_flat_map(move |(name, kind, pose, n)| {
        let boxes: Vec<_> = (0..n).map(|k| valid_box(format!("{id}-box-{k}"))).collect();
        let id = id.clone();
        boxes.prop_map(move |boxes| ObjectDef {
            id: ObjectId(id.clone()),
            name: name.clone(),
            kind: kind.clone(),
            pose,
            boxes,
        })
    })
}

fn valid_equipment(i: usize) -> impl Strategy<Value = EquipmentDef> {
    let id = format!("eq-{i}");
    (valid_name(), valid_name(), valid_pose(), 0..3_usize).prop_flat_map(move |(name, kind, pose, n)| {
        let boxes: Vec<_> = (0..n).map(|k| valid_box(format!("{id}-box-{k}"))).collect();
        let id = id.clone();
        boxes.prop_map(move |boxes| EquipmentDef {
            id: EquipmentId(id.clone()),
            name: name.clone(),
            kind: kind.clone(),
            pose,
            boxes,
        })
    })
}

/// A station that breaks no rule: 1 to 3 arms, up to 3 equipment components and objects, and up to 4 excluded pairs
/// between distinct existing shapes, none repeated.
pub fn valid_station() -> impl Strategy<Value = StationDef> {
    (1..=3_usize, 0..=3_usize, 0..=3_usize).prop_flat_map(|(na, ne, no)| {
        let arms: Vec<_> = (0..na).map(valid_arm).collect();
        let equipment: Vec<_> = (0..ne).map(valid_equipment).collect();
        let objects: Vec<_> = (0..no).map(valid_object).collect();
        (
            (valid_id(), valid_name()),
            arms,
            equipment,
            objects,
            prop::collection::vec((any::<Index>(), any::<Index>()), 0..5),
            small(valid_name()),
        )
            .prop_map(|((id, name), arms, equipment, objects, picks, omissions)| {
                let mut s = StationDef {
                    id: StationId(id),
                    name,
                    arms,
                    equipment,
                    objects,
                    excluded_pairs: Vec::new(),
                    omissions,
                };
                let shapes = shape_ids(&s);
                for (a, b) in picks {
                    let (a, b) = (a.get(&shapes).clone(), b.get(&shapes).clone());
                    let repeated = s.excluded_pairs.iter().any(|(x, y)| (x, y) == (&a, &b) || (x, y) == (&b, &a));
                    if a != b && !repeated {
                        s.excluded_pairs.push((a, b));
                    }
                }
                s
            })
    })
}

/// Every collision shape's id: link capsules, attachments, equipment and object boxes.
pub fn shape_ids(s: &StationDef) -> Vec<ShapeId> {
    let arms = s
        .arms
        .iter()
        .flat_map(|a| a.link_capsules.iter().map(|c| c.id.clone()).chain(a.attachments.iter().map(|b| b.id.clone())));
    let objects = s.objects.iter().flat_map(|o| o.boxes.iter().map(|b| b.id.clone()));
    let equipment = s.equipment.iter().flat_map(|e| e.boxes.iter().map(|b| b.id.clone()));
    arms.chain(equipment).chain(objects).collect()
}

// ---- A hand-written valid station. ----

fn pose(translation: [f64; 3]) -> Pose {
    Pose { translation, ..Pose::IDENTITY }
}

fn box_proxy(id: &str, name: &str, translation: [f64; 3], size: [f64; 3]) -> BoxProxy {
    BoxProxy { id: ShapeId::from(id), name: name.to_owned(), pose: pose(translation), size }
}

fn arm(id: &str, name: &str, model: ArmModel, x: f64) -> ArmDef {
    let capsule = |k: u8, b: [f64; 3], radius: f64| CapsuleDef {
        id: ShapeId(format!("{id}-link-{k}")),
        frame: k + 1,
        a: [0.0; 3],
        b,
        radius,
    };
    ArmDef {
        id: ArmId::from(id),
        name: name.to_owned(),
        model,
        t_world_base: pose([x, 0.0, 0.0]),
        home: [0.0, -FRAC_PI_2, FRAC_PI_2, -FRAC_PI_2, -FRAC_PI_2, 0.0],
        tool: ToolDef { t_flange_tcp: pose([0.0, 0.0, 0.15]), mass_kg: 1.0, cog_m: [0.0, 0.0, 0.05] },
        link_capsules: vec![capsule(0, [0.0, 0.0, -0.16], 0.08), capsule(1, [0.42, 0.0, 0.0], 0.06)],
        attachments: vec![box_proxy(&format!("{id}-gripper"), "Gripper", [0.0, 0.0, 0.07], [0.08, 0.08, 0.14])],
        limits: model.hardware_limits().into(),
    }
}

/// Two arms, a table (one box), a cube and an excluded pair; no problems.
pub fn good_station() -> StationDef {
    StationDef {
        id: StationId::from("lab"),
        name: "Lab station".to_owned(),
        arms: vec![arm("ur5e-1", "UR5e 1", ArmModel::Ur5e, -0.6), arm("ur10e-1", "UR10e 1", ArmModel::Ur10e, 0.6)],
        equipment: vec![EquipmentDef {
            id: EquipmentId::from("table"),
            name: "Table".to_owned(),
            kind: "Table A".to_owned(),
            pose: pose([0.0, 0.0, 0.0]),
            boxes: vec![box_proxy("table-1", "Table", [0.0, 0.0, -0.4], [2.0, 1.0, 0.8])],
        }],
        objects: vec![ObjectDef {
            id: ObjectId::from("cube-1"),
            name: "Cube".to_owned(),
            kind: "Cube".to_owned(),
            pose: pose([0.0, 0.3, 0.025]),
            boxes: vec![box_proxy("cube-1-box", "Cube", [0.0; 3], [0.05; 3])],
        }],
        excluded_pairs: vec![(ShapeId::from("ur5e-1-link-0"), ShapeId::from("table-1"))],
        omissions: vec!["Collision checks use capsules and boxes; gaps and false positives are possible.".to_owned()],
    }
}
