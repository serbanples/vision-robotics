//! The parser's rules, on small models written here: defaults, poses, ranges, meshes, and every refusal with its line.

use std::f64::consts::{FRAC_PI_2, PI};

use glam::{DQuat, DVec3};
use proptest::prelude::*;
use vision_mjcf::{GeomType, MjcfError, Model};

fn model(xml: &str) -> Model {
    Model::parse(xml).unwrap_or_else(|e| panic!("{e}\n{xml}"))
}

/// The refusal's line and message.
fn refusal(xml: &str) -> (u32, String) {
    match Model::parse(xml) {
        Err(MjcfError::Invalid { line, message }) => (line, message),
        other => panic!("expected a refusal, got {other:?}"),
    }
}

/// A model: `defaults` inside `<default>`, `assets` inside `<asset>`, `bodies` inside `<worldbody>`.
fn mjcf(defaults: &str, assets: &str, bodies: &str) -> String {
    format!(
        "<mujoco model=\"t\">\n<compiler angle=\"radian\" meshdir=\"m\"/>\n<default>\n{defaults}</default>\n\
         <asset>\n{assets}</asset>\n<worldbody>\n{bodies}</worldbody>\n</mujoco>\n"
    )
}

fn close(a: DVec3, b: DVec3) -> bool {
    (a - b).length() < 1e-12
}

const CLASSES: &str = "<geom type=\"box\" group=\"1\"/>\n\
    <default class=\"outer\">\n<geom type=\"capsule\" size=\"0.1 0.2\"/>\n<joint axis=\"0 1 0\"/>\n\
    <default class=\"inner\">\n<geom size=\"0.3 0.4\"/>\n</default>\n</default>\n\
    <default class=\"other\">\n<geom type=\"cylinder\"/>\n</default>\n";

#[test]
fn defaults_resolve_as_in_mujoco() {
    let m = model(&mjcf(
        CLASSES,
        "",
        "<body name=\"a\" childclass=\"outer\">\n<joint/>\n<geom/>\n<geom class=\"inner\"/>\n<geom class=\"other\"/>\n\
         <geom class=\"inner\" size=\"0.5 0.6\"/>\n<body name=\"b\">\n<geom/>\n</body>\n</body>\n<body name=\"c\">\n<geom/>\n</body>\n",
    ));
    let a = &m.bodies[0].geoms;
    assert_eq!(
        (a[0].kind, a[0].size.clone(), a[0].group),
        (GeomType::Capsule, vec![0.1, 0.2], 1),
        "childclass applies to the body's own geoms; main's group is inherited"
    );
    assert_eq!(
        (a[1].kind, a[1].size.clone()),
        (GeomType::Capsule, vec![0.3, 0.4]),
        "a nested class inherits and overrides"
    );
    assert_eq!(a[2].kind, GeomType::Cylinder, "an element's class overrides childclass");
    assert_eq!(a[3].size, vec![0.5, 0.6], "the element's own attribute wins");
    assert_eq!((a[0].class.as_str(), a[1].class.as_str()), ("outer", "inner"));
    assert_eq!(m.bodies[1].geoms[0].kind, GeomType::Capsule, "childclass reaches descendants");
    assert_eq!(m.bodies[2].geoms[0].kind, GeomType::Box, "outside it, main applies");
    assert_eq!(m.joints[0].axis, DVec3::Y, "joints take defaults too");
}

#[test]
fn mujocos_own_defaults() {
    let m = model("<mujoco><worldbody><body><joint/><geom/><site/></body></worldbody></mujoco>");
    let (b, g, j) = (&m.bodies[0], &m.bodies[0].geoms[0], &m.joints[0]);
    assert_eq!((b.pos, b.quat), (DVec3::ZERO, DQuat::IDENTITY));
    assert_eq!((g.kind, g.rgba, g.group, g.contype, g.conaffinity), (GeomType::Sphere, [0.5, 0.5, 0.5, 1.0], 0, 1, 1));
    assert!(g.collides());
    assert_eq!((j.axis, j.pos, j.range), (DVec3::Z, DVec3::ZERO, None));
    assert_eq!(m.name, "");
}

#[test]
fn quaternions_are_w_first_and_normalized() {
    // MuJoCo's `quat="1 0 1 0"` is a quarter turn about y: the child at x = 1 ends up at z = −1.
    let m =
        model(&mjcf("", "", "<body quat=\"1 0 1 0\">\n<body pos=\"1 0 0\">\n<site name=\"s\"/>\n</body>\n</body>\n"));
    assert!((m.bodies[0].quat.length() - 1.0).abs() < 1e-15);
    let s = m.site_pose("s", &[]).unwrap();
    assert!(close(s.translation, DVec3::new(0.0, 0.0, -1.0)), "{:?}", s.translation);
}

#[test]
fn a_hinge_turns_about_its_own_point() {
    let m = model(&mjcf("", "", "<body>\n<joint axis=\"0 0 2\" pos=\"1 0 0\"/>\n<site name=\"s\"/>\n</body>\n"));
    assert_eq!(m.joints[0].axis, DVec3::Z, "the axis is normalized");
    let s = m.site_pose("s", &[FRAC_PI_2]).unwrap();
    assert!(close(s.translation, DVec3::new(1.0, -1.0, 0.0)), "{:?}", s.translation);
    let half = m.site_pose("s", &[PI]).unwrap();
    assert!(close(half.translation, DVec3::new(2.0, 0.0, 0.0)));
}

#[test]
fn ranges_follow_the_compilers_angle() {
    let degrees = model("<mujoco><worldbody><body><joint range=\"-90 180\"/></body></worldbody></mujoco>");
    assert_eq!(degrees.joints[0].range, Some([-FRAC_PI_2, PI]), "MuJoCo's default unit is the degree");
    let radians = model(&mjcf("", "", "<body>\n<joint range=\"-1 2\"/>\n</body>\n"));
    assert_eq!(radians.joints[0].range, Some([-1.0, 2.0]));
}

#[test]
fn meshes_materials_and_colours() {
    let m = model(&mjcf(
        "<material rgba=\"0 0 1 1\"/>\n",
        "<material name=\"red\" rgba=\"1 0 0 1\"/>\n<material name=\"plain\"/>\n<mesh file=\"part.obj\"/>\n\
         <mesh name=\"named\" file=\"x/y.stl\" scale=\"2 2 2\"/>\n",
        "<body>\n<geom type=\"mesh\" mesh=\"part\" material=\"red\"/>\n<geom type=\"mesh\" mesh=\"named\" material=\"red\" rgba=\"0 1 0 1\"/>\n\
         <geom material=\"plain\"/>\n</body>\n",
    ));
    assert_eq!((m.meshes[0].name.as_str(), m.meshes[0].path.to_str().unwrap()), ("part", "m/part.obj"));
    assert_eq!((m.meshes[1].name.as_str(), m.meshes[1].scale), ("named", DVec3::splat(2.0)));
    assert_eq!(m.materials[1].rgba, [0.0, 0.0, 1.0, 1.0], "materials take main's defaults");
    let g = &m.bodies[0].geoms;
    assert_eq!(g[0].color(&m), [1.0, 0.0, 0.0, 1.0], "the material's colour");
    assert_eq!(g[1].color(&m), [0.0, 1.0, 0.0, 1.0], "a geom's own colour wins over its material's");
    assert_eq!(g[0].mesh, Some(0));
}

#[test]
fn every_refusal_names_its_line() {
    let body = |inner: &str| {
        mjcf("", "<mesh file=\"a.obj\"/>\n<material name=\"mat\"/>\n", &format!("<body>\n{inner}\n</body>\n"))
    };
    // Line 11 is the first line inside the body.
    let cases: Vec<(String, &str)> = vec![
        (body("<geom euler=\"0 0 1\"/>"), "euler is not supported"),
        (body("<geom axisangle=\"0 0 1 1\"/>"), "axisangle is not supported"),
        (body("<site xyaxes=\"1 0 0 0 1 0\"/>"), "xyaxes is not supported"),
        (body("<body zaxis=\"0 0 1\"/>"), "zaxis is not supported"),
        (body("<geom fromto=\"0 0 0 1 1 1\"/>"), "fromto is not supported"),
        (body("<freejoint/>"), "<freejoint> in a body is not supported"),
        (body("<frame/>"), "<frame> in a body is not supported"),
        (body("<joint type=\"slide\"/>"), "a slide joint is not supported"),
        (body("<joint/><joint/>"), "a second joint in one body"),
        (body("<geom class=\"nope\"/>"), "the class `nope` is not defined"),
        (body("<geom type=\"mesh\" mesh=\"b\"/>"), "the mesh `b` is not defined"),
        (body("<geom type=\"mesh\"/>"), "a mesh geom names no mesh"),
        (body("<geom material=\"other\"/>"), "the material `other` is not defined"),
        (body("<geom type=\"hfield\"/>"), "geom type `hfield` is not supported"),
        (body("<geom size=\"0.1 x\"/>"), "`x` is not a finite number"),
        (body("<geom size=\"inf\"/>"), "`inf` is not a finite number"),
        (body("<geom pos=\"1 2\"/>"), "has 2 numbers, not 3"),
        (body("<geom size=\"1 2 3 4\"/>"), "has 4 numbers, not 1 or 2 or 3"),
        (body("<geom quat=\"0 0 0 0\"/>"), "is zero"),
        (body("<joint axis=\"0 0 0\"/>"), "the joint's axis is zero"),
        (body("<geom group=\"two\"/>"), "is not an integer"),
        (body("<body name=\"x\"/><body name=\"x\"/>"), "a second body named `x`"),
        (body("<site name=\"s\"/><site name=\"s\"/>"), "a second site named `s`"),
    ];
    for (xml, message) in &cases {
        let (line, got) = refusal(xml);
        assert!(got.contains(message), "expected `{message}`, got `{got}`");
        assert_eq!(line, 11, "`{message}` at line {line}");
    }
    let assets = |inner: &str| mjcf("", &format!("{inner}\n"), "");
    for (xml, message) in [
        (assets("<mesh file=\"a.obj\" refpos=\"0 0 0\"/>"), "refpos is not supported"),
        (assets("<mesh vertex=\"0 0 0 1 0 0 0 1 0\"/>"), "vertex is not supported"),
        (assets("<mesh name=\"m\"/>"), "has no file"),
        (assets("<mesh file=\"a.obj\"/><mesh file=\"b/a.stl\"/>"), "a second mesh named `a`"),
        (assets("<material/>"), "has no name"),
        (assets("<hfield/>"), "<hfield> assets are not supported"),
    ] {
        let (line, got) = refusal(&xml);
        assert!(got.contains(message), "expected `{message}`, got `{got}`");
        assert_eq!(line, 6, "the first line inside <asset>");
    }
    for (xml, line, message) in [
        ("<mujoco><include file=\"x.xml\"/></mujoco>", 1, "<include> is not supported"),
        ("<robot/>", 1, "not <mujoco>"),
        ("<mujoco>\n<compiler angle=\"turn\"/></mujoco>", 2, "neither radian nor degree"),
        ("<mujoco><worldbody>\n<geom/></worldbody></mujoco>", 2, "directly in <worldbody>"),
        ("<mujoco><default>\n<default><geom/></default></default></mujoco>", 2, "has no class"),
        ("<mujoco><default class=\"x\"/></mujoco>", 1, "is class `main`"),
        ("<mujoco><default/>\n<default/></mujoco>", 2, "a second top-level <default>"),
        ("<mujoco><default><default class=\"a\"/>\n<default class=\"a\"/></default></mujoco>", 2, "defined twice"),
        ("<mujoco><worldbody>\n<body childclass=\"x\"/></worldbody></mujoco>", 2, "the class `x` is not defined"),
    ] {
        let (got_line, got) = refusal(xml);
        assert!(got.contains(message), "expected `{message}`, got `{got}`");
        assert_eq!(got_line, line, "`{message}`");
    }
    assert!(matches!(Model::parse("<mujoco"), Err(MjcfError::Xml(_))));
    assert!(matches!(Model::read(std::path::Path::new("/nonexistent/x.xml")), Err(MjcfError::Io { .. })));
    let deep = format!("<mujoco><worldbody>{}{}</worldbody></mujoco>", "<body>".repeat(65), "</body>".repeat(65));
    assert!(refusal(&deep).1.contains("nest more than 64"));
    let m = model(&mjcf("", "", "<body>\n<joint/>\n<site name=\"s\"/>\n</body>\n"));
    assert_eq!(m.body_poses(&[]), Err(MjcfError::JointCount { expected: 1, given: 0 }));
    assert_eq!(m.site_pose("t", &[0.0]), Err(MjcfError::NoSite("t".to_owned())));
}

#[test]
fn ignored_sections_and_elements_are_ignored() {
    let m = model(
        "<mujoco><option timestep=\"0.002\"/><actuator><general joint=\"j\"/></actuator><keyframe><key qpos=\"0\"/></keyframe>\
         <contact/><sensor/><tendon/><equality/><asset><texture name=\"t\"/></asset>\
         <worldbody><light/><camera/><body><inertial mass=\"1\" pos=\"0 0 0\"/><light/><camera/><joint name=\"j\" damping=\"3\"/></body></worldbody></mujoco>",
    );
    assert_eq!((m.bodies.len(), m.joints.len()), (1, 1));
}

const VALID: &str = "<mujoco model=\"p\"><compiler angle=\"radian\"/><default><default class=\"c\"><geom type=\"capsule\" size=\"0.1 0.2\"/></default></default>\
    <asset><material name=\"m\" rgba=\"1 0 0 1\"/><mesh file=\"a.obj\"/></asset><worldbody><body name=\"b\" pos=\"0 0 1\" quat=\"1 0 1 0\" childclass=\"c\">\
    <joint axis=\"0 1 0\" range=\"-1 1\"/><geom/><geom type=\"mesh\" mesh=\"a\" material=\"m\"/><site name=\"s\" pos=\"0 0.1 0\"/></body></worldbody></mujoco>";

proptest! {
    #![proptest_config(ProptestConfig::with_cases(std::env::var("PROPTEST_CASES").ok().and_then(|v| v.parse().ok()).unwrap_or(2_000)))]

    #[test]
    fn random_bytes_never_panic(bytes in proptest::collection::vec(any::<u8>(), 0..512)) {
        let _ = Model::parse(&String::from_utf8_lossy(&bytes));
    }

    #[test]
    fn edited_models_never_panic(at in 0usize..VALID.len(), c in proptest::char::range(' ', '~'), q in proptest::collection::vec(-10.0f64..10.0, 1)) {
        let mut text: Vec<char> = VALID.chars().collect();
        let at = at % text.len();
        text[at] = c;
        let edited: String = text.into_iter().collect();
        if let Ok(m) = Model::parse(&edited) {
            let qs = vec![q[0]; m.joints.len()];
            let _ = m.body_poses(&qs);
        }
    }
}
