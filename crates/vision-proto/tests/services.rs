//! The services have exactly M1 §5.5's RPCs, with its streaming shapes (step 2).

use prost::Message;
use prost_types::{FileDescriptorSet, ServiceDescriptorProto};
use vision_proto::FILE_DESCRIPTOR_SET;

fn set() -> FileDescriptorSet {
    FileDescriptorSet::decode(FILE_DESCRIPTOR_SET).unwrap()
}

fn service(name: &str) -> ServiceDescriptorProto {
    set().file.into_iter().flat_map(|f| f.service).find(|s| s.name() == name).unwrap_or_else(|| panic!("{name}"))
}

/// Unary, client stream, server stream, or both.
#[derive(Debug, PartialEq, Clone, Copy)]
enum Shape {
    Unary,
    ClientStream,
    ServerStream,
    Bidi,
}

fn shapes(name: &str) -> Vec<(String, Shape)> {
    service(name)
        .method
        .iter()
        .map(|m| {
            let shape = match (m.client_streaming(), m.server_streaming()) {
                (false, false) => Shape::Unary,
                (true, false) => Shape::ClientStream,
                (false, true) => Shape::ServerStream,
                (true, true) => Shape::Bidi,
            };
            (m.name().to_owned(), shape)
        })
        .collect()
}

fn expect(rpcs: &[(&str, Shape)]) -> Vec<(String, Shape)> {
    rpcs.iter().map(|(n, s)| ((*n).to_owned(), *s)).collect()
}

#[test]
fn session_has_its_rpcs() {
    use Shape::*;
    assert_eq!(
        shapes("Session"),
        expect(&[("Open", Unary), ("Heartbeat", Bidi), ("AcquireLease", Unary), ("ReleaseLease", Unary)])
    );
}

#[test]
fn station_has_its_rpcs() {
    use Shape::*;
    assert_eq!(
        shapes("Station"),
        expect(&[("GetStation", Unary), ("WatchState", ServerStream), ("WatchEvents", ServerStream)])
    );
}

#[test]
fn control_has_its_rpcs() {
    use Shape::*;
    assert_eq!(
        shapes("Control"),
        expect(&[
            ("Jog", ClientStream),
            ("MoveJ", Unary),
            ("MoveL", Unary),
            ("Home", Unary),
            ("Stop", Unary),
            ("SetSpeedScale", Unary),
            ("SavePose", Unary),
            ("ListPoses", Unary),
            ("ResetSim", Unary),
        ])
    );
}

#[test]
fn jog_and_stop_take_their_messages() {
    let control = service("Control");
    let method = |n: &str| control.method.iter().find(|m| m.name() == n).unwrap().clone();
    assert_eq!(method("Jog").input_type(), ".vision.v1.JogInput");
    assert_eq!(method("Jog").output_type(), ".vision.v1.JogResult");
    assert_eq!(method("Stop").input_type(), ".vision.v1.StopRequest");
    assert_eq!(method("Stop").output_type(), ".vision.v1.StopReply");
}

#[test]
fn there_are_exactly_three_services() {
    let mut names: Vec<String> =
        set().file.iter().flat_map(|f| f.service.iter().map(|s| s.name().to_owned())).collect();
    names.sort();
    assert_eq!(names, ["Control", "Session", "Station"]);
}
