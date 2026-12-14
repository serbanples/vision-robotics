//! The layout rules, on small layouts in test archives: a valid one reads, and each rule has its failing case.

mod common;

use common::{ZipEntry, layout_archive, layout_rsc, zip};
use vision_vcmx::{Archive, Layout, Limits, VcmxError};

fn read(rsc: &str) -> Result<Layout, VcmxError> {
    Layout::read(&Archive::from_bytes(&layout_archive(rsc), &Limits::DEFAULT).unwrap())
}

/// A robot component with `joints` rotational joints, as a chain of links.
fn robot(id: u32, joints: u32) -> String {
    let mut s = format!(
        "Node \"rSimResource\"\n{{\nName \"Arm{id}\"\nId {id}\nVCID \"robot-vcid\"\n\
         OriginalUri \"https://example.invalid/cat/UR5e+robot%20arm.vcmx\"\n\
         Location 1 0 0 0 0 1 0 0 0 0 1 0 100 200 300 1\n\
         VariableSpace \"\"\n{{\nVariable \"rTVariable<rString>\"\n{{\nName \"RobotModelID\"\nValue \"UR|UR5e\"\n}}\n}}\n"
    );
    for j in 0..joints {
        s += &format!(
            "Node \"rSimLink\"\n{{\nName \"J{j}\"\nId {}\nDof \"Rotational\"\n{{\nName \"J{}\"\nJointValue {}\nMinLimit -360\nMaxLimit 360\n}}\n",
            id * 10 + j,
            j + 1,
            j * 10
        );
    }
    s += &"}\n".repeat(joints as usize);
    s += "Functionality \"rPythonScript\"\n{\nName \"Script\"\nScript \"print('never read')\"\n}\n}\n";
    s
}

#[test]
fn a_valid_layout_reads() {
    let layout = read(&layout_rsc(&(robot(1, 6) + "Node \"rSimResource\"\n{\nName \"Box\"\nId 2\n}\n"))).unwrap();
    assert_eq!(layout.nodes.len(), 8);
    assert_eq!(layout.stats.components, 2);
    let arm = &layout.robots[0];
    assert_eq!(arm.name.as_deref(), Some("Arm1"));
    assert_eq!(arm.model.as_str(), Some("UR|UR5e"));
    assert_eq!(
        arm.joints.iter().map(|j| j.value_deg.as_f64().unwrap()).collect::<Vec<_>>(),
        [0.0, 10.0, 20.0, 30.0, 40.0, 50.0]
    );
    let node = &layout.nodes[0];
    assert_eq!(node.source_component.as_deref(), Some("UR5e robot arm.vcmx"), "`+` and %20 both decode to a space");
    assert_eq!(node.parent_id, None);
    assert_eq!(layout.nodes[1].parent_id.as_deref(), Some("1"));
    assert_eq!(layout.nodes[6].component_id.as_deref(), Some("1"), "links belong to their component");
    // The behaviour is kept by type, name and line, and its script is never read.
    assert_eq!(node.behaviours.len(), 1);
    assert_eq!(
        (node.behaviours[0].kind.as_deref(), node.behaviours[0].name.as_deref()),
        (Some("rPythonScript"), Some("Script"))
    );
    assert!(!layout.to_json().to_string().contains("never read"));
    let json = layout.to_json();
    assert_eq!(json["nodes"][0]["parentId"], serde_json::Value::Null);
    assert_eq!(json["nodes"][0]["location"][12], 100);
}

#[test]
fn no_header() {
    let rsc = layout_rsc("").replacen("VCMD0000000000000000COMPONENT", "SOMETHING", 1);
    assert_eq!(
        read(&rsc).unwrap_err().to_string(),
        "layout.rsc doesn't start with a VCMD…COMPONENT header; it is not a VC layout, or it is damaged."
    );
}

#[test]
fn no_scene_root() {
    let rsc = "VCMD0000000000000000COMPONENT\nNode \"rSimWorld\"\n{\nName \"Empty\"\n}\n";
    assert_eq!(
        read(rsc).unwrap_err().to_string(),
        "layout.rsc has no scene root (an rSimWorld node with child nodes); it is not a VC layout, or it is damaged."
    );
}

#[test]
fn no_pack_and_go_field() {
    let rsc = layout_rsc(&robot(1, 6)).replace("Name \"PackAndGo\"", "Name \"Other\"");
    assert!(read(&rsc).unwrap_err().to_string().starts_with("layout.rsc has no PackAndGo field"));
}

#[test]
fn a_duplicate_node_id() {
    let scene = "Node \"rSimResource\"\n{\nName \"A\"\nId 7\n}\nNode \"rSimResource\"\n{\nName \"B\"\nId 7\n}\n";
    let err = read(&layout_rsc(scene)).unwrap_err();
    assert!(matches!(err, VcmxError::DuplicateNodeId { ref id, .. } if id == "7"), "{err}");
    assert!(err.to_string().contains("gives a scene node the id 7, which the node at line"), "{err}");
}

#[test]
fn a_robot_with_five_rotational_joints() {
    let err = read(&layout_rsc(&robot(1, 5))).unwrap_err();
    assert!(matches!(err, VcmxError::RobotJoints { count: 5, .. }), "{err}");
    assert!(err.to_string().ends_with("the robot `Arm1` has 5 rotational joints, not 6."), "{err}");
}

#[test]
fn a_malformed_original_uri() {
    let err = read(&layout_rsc(&robot(1, 6).replace("%20", "%zz"))).unwrap_err();
    assert!(err.to_string().contains("a component's OriginalUri has a malformed %-escape"), "{err}");
}

#[test]
fn a_truncated_layout_names_the_line() {
    let full = layout_rsc(&robot(1, 6));
    let cut = &full[..full.find("J3").unwrap()];
    let lines = cut.lines().count();
    let err = read(cut).unwrap_err();
    assert_eq!(
        err.to_string(),
        format!("layout.rsc:{lines} ends inside a quoted string or a block; the file is truncated or damaged.")
    );
}

#[test]
fn no_materials() {
    let bytes = zip(&[
        ZipEntry::new("model.xml", b"<VcModel><ModelUrl>layout.rsc</ModelUrl></VcModel>"),
        ZipEntry::new("layout.rsc", layout_rsc(&robot(1, 6)).as_bytes()),
    ]);
    let err = Layout::read(&Archive::from_bytes(&bytes, &Limits::DEFAULT).unwrap()).unwrap_err();
    assert_eq!(err.to_string(), "the archive has no materials.dat, which every VC layout has.");
}

#[test]
fn a_shared_class_defined_twice_takes_the_last_definition() {
    let class = |id: u32, feature: &str| {
        format!("NodeClass\n{{\nId {id}\nMaterial \"m{feature}\"\nFeature \"{feature}\"\n{{\nName \"F\"\n}}\n}}\n")
    };
    let scene = format!(
        "Node \"rBaseNode\"\n{{\nName \"Defs\"\nId 1\n{}{}}}\nNode \"rSimResource\"\n{{\nName \"Uses\"\nId 2\nSharedNodeClass 9\n}}\n",
        class(9, "rPrimitiveBoxFeature"),
        class(9, "rPrimitiveCylinderFeature")
    );
    let layout = read(&layout_rsc(&scene)).unwrap();
    let uses = &layout.nodes[1];
    assert_eq!(uses.features[0].get("type").and_then(|t| t.as_str()), Some("rPrimitiveCylinderFeature"));
    assert_eq!(uses.material.as_deref(), Some("mrPrimitiveCylinderFeature"));
    // A node's own `NodeClass` child comes first: `Defs` holds both definitions and takes the first as its own.
    assert_eq!(layout.nodes[0].features[0].get("type").and_then(|t| t.as_str()), Some("rPrimitiveBoxFeature"));
    assert_eq!(layout.stats.node_classes, 1, "one distinct id");
}
