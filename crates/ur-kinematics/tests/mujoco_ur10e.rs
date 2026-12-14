//! Forward and inverse kinematics against UR10e poses recorded from MuJoCo Menagerie
//! (`tools/export_mujoco_fixture.py --arm ur10e`).
//!
//! The fixture's `flange` is a site the exporter adds at the URDF's `wrist_3_length` (0.117 m), because Menagerie's own
//! `attachment_site` sits at 0.100 m; see `DhParams::UR10E_MENAGERIE`.

mod common;

use common::{Fixture, dist, fixture, tool};
use ur_kinematics::{DAffine3, DVec3, DhParams, JointLimits, Kinematics, wrap_angle};

fn load() -> Fixture {
    fixture(include_str!("fixtures/mujoco_ur10e_fk.json"))
}

/// The worst (position, orientation) error of `pairs`.
fn worst(pairs: impl Iterator<Item = (DAffine3, DAffine3)>) -> (f64, f64) {
    pairs.map(|(a, b)| dist(&a, &b)).fold((0.0_f64, 0.0_f64), |m, d| (m.0.max(d.0), m.1.max(d.1)))
}

#[test]
fn fixture_is_the_pinned_ur10e_with_the_test_tool() {
    let f = load();
    assert_eq!(f.doc["arm"], "ur10e");
    assert_eq!(f.doc["menagerie_commit"], "370c43965323c0944b433b202aac5058b5f907a9");
    assert_eq!(f.doc["mujoco_version"], "4.0.1");
    assert_eq!(f.samples.len(), 130);
    assert!(f.samples.iter().all(|s| s.attachment_site.is_some()));
    let (dp, dr) = dist(&f.tool, &tool());
    assert!(dp < 1e-12 && dr < 1e-12, "the recorded tool is {dp:.2e} m, {dr:.2e} rad from the exporter's");
}

#[test]
fn fk_matches_mujoco_with_menagerie_geometry() {
    let f = load();
    let kin = Kinematics::new(DhParams::UR10E_MENAGERIE).with_tool(f.tool);
    let flange = worst(f.samples.iter().map(|s| (kin.fk_flange(&s.q), s.flange)));
    let tcp = worst(f.samples.iter().map(|s| (kin.fk(&s.q), s.tcp)));
    println!(
        "worst flange error {:.2e} m, {:.2e} rad; worst TCP error {:.2e} m, {:.2e} rad",
        flange.0, flange.1, tcp.0, tcp.1
    );
    for (what, (dp, dr)) in [("flange", flange), ("TCP", tcp)] {
        assert!(dp < 1e-9 && dr < 1e-9, "{what}: {dp:.2e} m, {dr:.2e} rad");
    }
}

#[test]
fn menagerie_attachment_site_is_17_mm_short_of_the_flange() {
    // Menagerie's `attachment_site` is at 0.100 m (the UR5e's value), the flange at 0.117 m. If Menagerie fixes the
    // site and the fixture is exported again, this fails: then use `attachment_site` and drop the exporter's own site.
    let f = load();
    let kin = Kinematics::new(DhParams::UR10E_MENAGERIE);
    let short = DAffine3::from_translation(DVec3::new(0.0, 0.0, -0.017));
    let (dp, dr) = worst(f.samples.iter().map(|s| (kin.fk_flange(&s.q) * short, s.attachment_site.unwrap())));
    assert!(dp < 1e-12 && dr < 1e-12, "{dp:.2e} m, {dr:.2e} rad");
}

#[test]
fn nominal_ur10e_is_within_1_6_mm_of_mujoco() {
    // Menagerie (and the URDF it came from) rounds UR's DH values to whole millimetres; this bounds what that costs at
    // the flange. Measured over this fixture: 1.531 mm. No configuration can exceed 1.9 mm, the sum of the six
    // rounding differences (0.3 + 0.3 + 0.55 + 0.15 + 0.15 + 0.45 mm).
    let f = load();
    let kin = Kinematics::new(DhParams::UR10E);
    let (dp, dr) = worst(f.samples.iter().map(|s| (kin.fk_flange(&s.q), s.flange)));
    println!("nominal UR10e: worst flange error {:.3} mm, {dr:.2e} rad", dp * 1e3);
    assert!(dp < 1.6e-3, "worst flange position error {:.3} mm", dp * 1e3);
    assert!(dr < 1e-12, "same joint axes, so no orientation error: {dr:.2e} rad");
}

#[test]
fn analytic_ik_recovers_recorded_joints() {
    let f = load();
    let kin = Kinematics::new(DhParams::UR10E_MENAGERIE).with_tool(f.tool);
    for s in &f.samples {
        let sols = kin.ik(&s.tcp);
        let found = sols.iter().any(|sol| (0..6).all(|i| wrap_angle(sol[i] - s.q[i]).abs() < 1e-7));
        assert!(found, "q={:?} not among {} solutions {:?}", s.q, sols.len(), sols.as_slice());

        let near = kin.ik_nearest(&s.tcp, &s.q, &JointLimits::UR10E).unwrap();
        assert!((0..6).all(|i| (near[i] - s.q[i]).abs() < 1e-7), "{near:?} vs {:?}", s.q);
    }
}
