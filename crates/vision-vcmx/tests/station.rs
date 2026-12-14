//! The station on small layouts the tests build: each rule of the scene and station, with its failing case.

mod common;

use common::{box_feature, component, layout_archive_with, layout_rsc, robot};
use vision_vcmx::{Archive, BoxKind, Import, Layout, Limits, Station, StationOptions};

fn build(scene: &str, extra: &[(&str, &[u8])]) -> Import {
    let archive = Archive::from_bytes(&layout_archive_with(&layout_rsc(scene), extra), &Limits::DEFAULT).unwrap();
    let layout = Layout::read(&archive).unwrap();
    Station::build(&layout, &archive, &StationOptions::default()).unwrap()
}

fn close(a: &[f64], b: &[f64]) -> bool {
    a.iter().zip(b).all(|(x, y)| (x - y).abs() < 1e-9)
}

#[test]
fn a_box_feature_becomes_one_equipment_box() {
    let s =
        build(&component(10, "Plate", "Plate.vcmx", [100.0, 200.0, 0.0], &box_feature("100", 50.0, 10.0, ""), ""), &[])
            .station;
    assert_eq!(s.boxes.len(), 1);
    let b = &s.boxes[0];
    assert_eq!((b.id.as_str(), b.name.as_str(), b.kind), ("equipment:10:0", "Plate", BoxKind::Equipment));
    assert!(close(&b.size, &[100.0, 50.0, 10.0]), "{:?}", b.size);
    assert!(close(&b.transform[12..15], &[150.0, 225.0, 5.0]), "the centre: {:?}", &b.transform[12..15]);
    assert_eq!(s.diagnostics.primitives, 1);
}

#[test]
fn hidden_features_and_switches_draw_nothing() {
    let hidden = box_feature("100", 50.0, 10.0, "Visible 0\n");
    let switch = |choice: &str| {
        format!(
            "Feature \"rSwitchFeature\"\n{{\nName \"S\"\nValExpression\n{{\nExpression \"{choice}\"\n}}\n{}}}\n",
            box_feature("10", 10.0, 10.0, "")
        )
    };
    let features = hidden + &switch("0") + &switch("1") + &switch("2");
    let s = build(&component(10, "Panel", "Panel.vcmx", [0.0; 3], &features, ""), &[]).station;
    assert_eq!(s.boxes.len(), 1, "only the switch on choice 1 shows its box");
    assert_eq!(s.diagnostics.skipped.len(), 1);
    assert_eq!(s.diagnostics.skipped[0].reason, "Unsupported switch choice 2");
}

#[test]
fn an_object_component_becomes_an_object() {
    let s = build(&component(10, "Cube", "Cube.vcmx", [0.0; 3], &box_feature("100", 80.0, 30.0, ""), ""), &[]).station;
    assert_eq!(s.boxes[0].kind, BoxKind::Object);
    assert_eq!((s.equipment().count(), s.objects().count()), (0, 1));
    let none = StationOptions { object_components: vec![] };
    let archive = Archive::from_bytes(
        &layout_archive_with(
            &layout_rsc(&component(10, "Cube", "Cube.vcmx", [0.0; 3], &box_feature("1", 1.0, 1.0, ""), "")),
            &[],
        ),
        &Limits::DEFAULT,
    )
    .unwrap();
    let s = Station::build(&Layout::read(&archive).unwrap(), &archive, &none).unwrap().station;
    assert_eq!(s.boxes[0].kind, BoxKind::Equipment, "the list of object components is configurable");
}

#[test]
fn a_tool_on_a_robot_becomes_an_attachment_in_flange_coordinates() {
    let tool = component(70, "Gripper", "Gripper.vcmx", [0.0; 3], &box_feature("20", 20.0, 40.0, ""), "");
    let s = build(&robot(5, &tool), &[]).station;
    assert_eq!(s.boxes.len(), 0, "a tool is not equipment");
    let r = &s.robots[0];
    assert_eq!((r.id.as_str(), r.model.as_str()), ("5", "UR|UR5e"));
    assert!(close(&r.base[12..15], &[0.0, 0.0, 0.0]));
    assert_eq!(r.joints.len(), 6);
    assert_eq!(r.joints[1].axis, 'Y');
    assert!(close(&r.joints[0].offset[12..15], &[0.0, 0.0, 100.0]));
    let a = &r.attachments[0];
    assert_eq!((a.id.as_str(), a.name.as_str()), ("tool:70", "Arm / Gripper"));
    assert!(close(&a.size, &[20.0, 20.0, 40.0]), "{:?}", a.size);
    assert!(
        close(&a.transform[12..15], &[10.0, 10.0, 20.0]),
        "the tool's centre, from the flange: {:?}",
        &a.transform[12..15]
    );
}

#[test]
fn a_base_inside_a_box_is_excluded() {
    let table = component(80, "Table", "Table.vcmx", [-50.0, -50.0, -100.0], &box_feature("100", 100.0, 100.0, ""), "");
    let far = component(90, "Far", "Table.vcmx", [500.0, 0.0, 0.0], &box_feature("100", 100.0, 100.0, ""), "");
    let s = build(&(robot(5, "") + &table + &far), &[]).station;
    assert_eq!(s.excluded_pairs, [("5:link:0".to_owned(), "equipment:80:0".to_owned())]);
}

#[test]
fn unsupported_missing_and_failing_features_are_reported_with_their_lines() {
    let features = "Feature \"rExtrudeFeature\"\n{\nName \"E\"\n}\n".to_owned()
        + "Feature \"rGeoFeature\"\n{\nName \"G\"\nUri \"vcid:abc#part.prt\"\n}\n"
        + &box_feature("Nope + 1", 1.0, 1.0, "");
    let rsc = layout_rsc(&component(10, "Odd", "Odd.vcmx", [0.0; 3], &features, ""));
    let line_of = |needle: &str| rsc.lines().position(|l| l.contains(needle)).unwrap() as u32 + 1;
    let s = build(&component(10, "Odd", "Odd.vcmx", [0.0; 3], &features, ""), &[]).station;
    let skipped: Vec<(u32, &str)> = s.diagnostics.skipped.iter().map(|k| (k.line, k.reason.as_str())).collect();
    assert_eq!(
        skipped,
        [
            (line_of("rExtrudeFeature"), "Unsupported feature: rExtrudeFeature"),
            (line_of("rGeoFeature"), "External geometry: vcid:abc#part.prt"),
            (line_of("rPrimitiveBoxFeature"), "Missing property Nope"),
        ]
    );
    assert!(s.boxes.is_empty());
    assert!(s.omissions[2].starts_with("3 unsupported"));
}

#[test]
fn an_embedded_3ds_mesh_is_used() {
    let fixture: serde_json::Value = serde_json::from_str(include_str!("fixtures/three-0.187.json")).unwrap();
    let file = decode(fixture["tds"]["file"].as_str().unwrap());
    let feature = "Feature \"rGeoFeature\"\n{\nName \"G\"\nUri \"geo-1\"\n}\n";
    let s = build(&component(10, "Packed", "Packed.vcmx", [0.0; 3], feature, ""), &[("geo-1", &file)]).station;
    assert_eq!(s.diagnostics.embedded_meshes, 1);
    assert_eq!(s.boxes.len(), 1, "the mesh's box");
    let missing = build(&component(10, "Packed", "Packed.vcmx", [0.0; 3], feature, ""), &[]).station;
    assert_eq!(missing.diagnostics.skipped[0].reason, "the geometry geo-1 is not in the archive");
}

fn decode(s: &str) -> Vec<u8> {
    let value = |c: u8| match c {
        b'A'..=b'Z' => c - b'A',
        b'a'..=b'z' => c - b'a' + 26,
        b'0'..=b'9' => c - b'0' + 52,
        b'+' => 62,
        _ => 63,
    };
    let digits: Vec<u8> = s.bytes().filter(|&c| c != b'=').map(value).collect();
    digits
        .chunks(4)
        .flat_map(|c| {
            let n = c.iter().enumerate().fold(0u32, |n, (i, &d)| n | u32::from(d) << (18 - 6 * i));
            [(n >> 16) as u8, (n >> 8) as u8, n as u8].into_iter().take(c.len() - 1)
        })
        .collect()
}

#[test]
fn a_sheared_feature_transform_loses_its_shear_as_three_js_does() {
    // Sx(2).Rz(45) scales after rotating: a shear. three.js's applyMatrix4 decomposes it into position, quaternion and
    // scale, which can't hold a shear, so megatron's box is rotated and scaled but square-cornered.
    let feature = format!(
        "Feature \"rTransformFeature\"\n{{\nName \"T\"\nTransform\n{{\nExpression \"Sx(2).Rz(45)\"\n}}\n{}}}\n",
        box_feature("100", 100.0, 100.0, "")
    );
    let s = build(&component(10, "Skew", "Skew.vcmx", [0.0; 3], &feature, ""), &[]).station;
    let t = &s.boxes[0].transform;
    let column = |c: usize| [t[4 * c], t[4 * c + 1], t[4 * c + 2]];
    let dot = |a: [f64; 3], b: [f64; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    for (a, b) in [(0, 1), (0, 2), (1, 2)] {
        assert!(dot(column(a), column(b)).abs() < 1e-12, "the box's axes {a} and {b} are not perpendicular: {t:?}");
    }
    for c in 0..3 {
        assert!((dot(column(c), column(c)) - 1.0).abs() < 1e-12, "the box's axis {c} is not a unit vector");
    }
}
