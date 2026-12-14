#![allow(clippy::unwrap_used, missing_docs)]

mod common;

use std::net::{TcpListener, TcpStream};
use std::time::{Duration, Instant};

use vision_telemetry::{GrpcConfig, Telemetry, TelemetryConfig, TelemetryError};

/// Whether something accepts connections on the port within 5 s (`want`), or stops accepting within 5 s (`!want`).
fn becomes(port: u16, want: bool) -> bool {
    let start = Instant::now();
    while start.elapsed() < Duration::from_secs(5) {
        if TcpStream::connect(("127.0.0.1", port)).is_ok() == want {
            return true;
        }
        std::thread::sleep(Duration::from_millis(20));
    }
    false
}

#[test]
#[ignore = "needs the lab station data, which is not public"]
fn the_grpc_server_listens_while_telemetry_lives() {
    let port = TcpListener::bind("127.0.0.1:0").unwrap().local_addr().unwrap().port();
    let cfg = TelemetryConfig {
        session: "grpc-test".to_owned(),
        rrd: None,
        grpc: Some(GrpcConfig { bind: "127.0.0.1".to_owned(), port }),
    };
    let t = Telemetry::start(&cfg, &common::station(), &common::assets()).unwrap();
    assert!(becomes(port, true), "the server accepts connections on {port}");
    drop(t);
    assert!(becomes(port, false), "dropping telemetry stops the server");
}

#[test]
#[ignore = "needs the lab station data, which is not public"]
fn telemetry_needs_a_sink() {
    let cfg = TelemetryConfig { session: "none".to_owned(), rrd: None, grpc: None };
    let err = Telemetry::start(&cfg, &common::station(), &common::assets()).err().unwrap();
    assert!(matches!(err, TelemetryError::NoSink), "{err}");
    assert!(err.to_string().contains("give an .rrd path, a gRPC address, or both"));
}
