//! The proto's style rules (step 2), in place of `buf lint`, which isn't installed: names, zero values, comments on
//! everything, and SI units. Each rule also runs on a small descriptor that breaks it.

use prost::Message;
use prost_types::field_descriptor_proto::Type;
use prost_types::source_code_info::Location;
use prost_types::{
    DescriptorProto, EnumDescriptorProto, EnumValueDescriptorProto, FieldDescriptorProto, FileDescriptorProto,
    FileDescriptorSet, SourceCodeInfo,
};
use vision_proto::FILE_DESCRIPTOR_SET;

/// Vision's own files (the set also holds imports, but `vision.v1` imports nothing else).
fn files() -> Vec<FileDescriptorProto> {
    let set = FileDescriptorSet::decode(FILE_DESCRIPTOR_SET).unwrap();
    assert_eq!(set.file.len(), 4, "types, session, station, control");
    set.file
}

fn is_pascal(s: &str) -> bool {
    s.chars().next().is_some_and(|c| c.is_ascii_uppercase()) && s.chars().all(|c| c.is_ascii_alphanumeric())
}

fn is_snake(s: &str) -> bool {
    s.chars().next().is_some_and(|c| c.is_ascii_lowercase())
        && s.chars().all(|c| c.is_ascii_lowercase() || c.is_ascii_digit() || c == '_')
}

fn is_screaming(s: &str) -> bool {
    s.chars().next().is_some_and(|c| c.is_ascii_uppercase())
        && s.chars().all(|c| c.is_ascii_uppercase() || c.is_ascii_digit() || c == '_')
}

/// `JogAxis` → `JOG_AXIS`.
fn screaming(pascal: &str) -> String {
    let mut out = String::new();
    for (i, c) in pascal.chars().enumerate() {
        if c.is_ascii_uppercase() && i > 0 {
            out.push('_');
        }
        out.push(c.to_ascii_uppercase());
    }
    out
}

/// Every problem with names and zero values in a file.
fn naming_problems(file: &FileDescriptorProto) -> Vec<String> {
    let mut out = Vec::new();
    if file.package() != "vision.v1" {
        out.push(format!("{}: package {} is not vision.v1", file.name(), file.package()));
    }
    for m in &file.message_type {
        message_naming(m, &mut out);
    }
    for e in &file.enum_type {
        enum_naming(e, &mut out);
    }
    for s in &file.service {
        if !is_pascal(s.name()) {
            out.push(format!("service {} is not PascalCase", s.name()));
        }
        for m in &s.method {
            if !is_pascal(m.name()) {
                out.push(format!("rpc {}.{} is not PascalCase", s.name(), m.name()));
            }
        }
    }
    out
}

fn message_naming(m: &DescriptorProto, out: &mut Vec<String>) {
    if !is_pascal(m.name()) {
        out.push(format!("message {} is not PascalCase", m.name()));
    }
    for f in &m.field {
        if !is_snake(f.name()) {
            out.push(format!("field {}.{} is not snake_case", m.name(), f.name()));
        }
    }
    for o in &m.oneof_decl {
        if !is_snake(o.name()) {
            out.push(format!("oneof {}.{} is not snake_case", m.name(), o.name()));
        }
    }
    for n in &m.nested_type {
        message_naming(n, out);
    }
    for e in &m.enum_type {
        enum_naming(e, out);
    }
}

fn enum_naming(e: &EnumDescriptorProto, out: &mut Vec<String>) {
    if !is_pascal(e.name()) {
        out.push(format!("enum {} is not PascalCase", e.name()));
    }
    let prefix = format!("{}_", screaming(e.name()));
    for v in &e.value {
        if !is_screaming(v.name()) || !v.name().starts_with(&prefix) {
            out.push(format!("enum value {} is not SCREAMING_SNAKE_CASE with prefix {prefix}", v.name()));
        }
    }
    let unspecified = format!("{prefix}UNSPECIFIED");
    match e.value.iter().find(|v| v.number() == 0) {
        Some(v) if v.name() == unspecified => {}
        Some(v) => out.push(format!("enum {}'s zero value is {}, not {unspecified}", e.name(), v.name())),
        None => out.push(format!("enum {} has no zero value", e.name())),
    }
}

/// Every element with no leading comment, by its source path: messages (4), their fields (2) and oneofs (8), enums
/// (5) and their values (2), services (6) and their methods (2).
fn undocumented(file: &FileDescriptorProto) -> Vec<String> {
    let commented: Vec<&Vec<i32>> = file
        .source_code_info
        .iter()
        .flat_map(|i| &i.location)
        .filter(|l| l.leading_comments.as_deref().is_some_and(|c| !c.trim().is_empty()))
        .map(|l| &l.path)
        .collect();
    let has = |path: &[i32]| commented.iter().any(|p| p.as_slice() == path);
    let mut out = Vec::new();
    for (i, m) in file.message_type.iter().enumerate() {
        let i = i as i32;
        if !has(&[4, i]) {
            out.push(format!("message {}", m.name()));
        }
        for (j, f) in m.field.iter().enumerate() {
            if !has(&[4, i, 2, j as i32]) {
                out.push(format!("field {}.{}", m.name(), f.name()));
            }
        }
        for (j, o) in m.oneof_decl.iter().enumerate() {
            if !has(&[4, i, 8, j as i32]) {
                out.push(format!("oneof {}.{}", m.name(), o.name()));
            }
        }
        assert!(m.nested_type.is_empty() && m.enum_type.is_empty(), "nested types: extend this rule first");
    }
    for (i, e) in file.enum_type.iter().enumerate() {
        let i = i as i32;
        if !has(&[5, i]) {
            out.push(format!("enum {}", e.name()));
        }
        for (j, v) in e.value.iter().enumerate() {
            if !has(&[5, i, 2, j as i32]) {
                out.push(format!("enum value {}", v.name()));
            }
        }
    }
    for (i, s) in file.service.iter().enumerate() {
        let i = i as i32;
        if !has(&[6, i]) {
            out.push(format!("service {}", s.name()));
        }
        for (j, m) in s.method.iter().enumerate() {
            if !has(&[6, i, 2, j as i32]) {
                out.push(format!("rpc {}.{}", s.name(), m.name()));
            }
        }
    }
    out
}

/// Floating-point fields named in non-SI units: everything on the wire is SI.
fn non_si(file: &FileDescriptorProto) -> Vec<String> {
    let mut out = Vec::new();
    for m in &file.message_type {
        for f in &m.field {
            let float = matches!(f.r#type(), Type::Double | Type::Float);
            if float && ["_mm", "_deg", "_ms"].iter().any(|s| f.name().ends_with(s)) {
                out.push(format!("{}.{}", m.name(), f.name()));
            }
        }
    }
    out
}

#[test]
fn names_and_zero_values_follow_the_style() {
    let problems: Vec<String> = files().iter().flat_map(naming_problems).collect();
    assert!(problems.is_empty(), "{problems:#?}");
}

#[test]
fn everything_is_documented() {
    let missing: Vec<String> = files().iter().flat_map(undocumented).collect();
    assert!(missing.is_empty(), "no comment on: {missing:#?}");
}

#[test]
fn every_value_is_si() {
    let bad: Vec<String> = files().iter().flat_map(non_si).collect();
    assert!(bad.is_empty(), "non-SI fields: {bad:?}");
}

// The rules on descriptors that break them.

fn field(name: &str, t: Type) -> FieldDescriptorProto {
    FieldDescriptorProto { name: Some(name.to_owned()), number: Some(1), r#type: Some(t as i32), ..Default::default() }
}

fn value(name: &str, number: i32) -> EnumValueDescriptorProto {
    EnumValueDescriptorProto { name: Some(name.to_owned()), number: Some(number), ..Default::default() }
}

fn file_with(messages: Vec<DescriptorProto>, enums: Vec<EnumDescriptorProto>) -> FileDescriptorProto {
    FileDescriptorProto {
        name: Some("bad.proto".to_owned()),
        package: Some("vision.v1".to_owned()),
        message_type: messages,
        enum_type: enums,
        ..Default::default()
    }
}

#[test]
fn the_naming_rules_catch_bad_names() {
    let message = DescriptorProto {
        name: Some("arm_state".to_owned()),
        field: vec![field("jointSpeed", Type::Double)],
        ..Default::default()
    };
    let wrong_zero = EnumDescriptorProto {
        name: Some("JogAxis".to_owned()),
        value: vec![value("JOG_AXIS_NONE", 0), value("X", 1)],
        ..Default::default()
    };
    let mut file = file_with(vec![message], vec![wrong_zero]);
    file.package = Some("vision".to_owned());
    let problems = naming_problems(&file);
    assert_eq!(problems.len(), 5, "{problems:#?}");
    assert!(problems.iter().any(|p| p.contains("zero value is JOG_AXIS_NONE")));
    assert!(problems.iter().any(|p| p.contains("enum value X")));
}

#[test]
fn the_comment_rule_catches_an_undocumented_field() {
    let message = DescriptorProto {
        name: Some("Arm".to_owned()),
        field: vec![field("id", Type::String), field("model", Type::String)],
        ..Default::default()
    };
    let mut file = file_with(vec![message], vec![]);
    let commented =
        |path: Vec<i32>| Location { path, leading_comments: Some(" a comment\n".to_owned()), ..Default::default() };
    file.source_code_info = Some(SourceCodeInfo { location: vec![commented(vec![4, 0]), commented(vec![4, 0, 2, 0])] });
    assert_eq!(undocumented(&file), ["field Arm.model"]);
}

#[test]
fn the_unit_rule_catches_millimetres_degrees_and_milliseconds() {
    let message = DescriptorProto {
        name: Some("Bad".to_owned()),
        field: vec![
            field("x_mm", Type::Double),
            field("angle_deg", Type::Float),
            field("age_ms", Type::Double),
            field("age_s", Type::Double),
            field("count_ms", Type::Uint64),
        ],
        ..Default::default()
    };
    assert_eq!(non_si(&file_with(vec![message], vec![])), ["Bad.x_mm", "Bad.angle_deg", "Bad.age_ms"]);
}
