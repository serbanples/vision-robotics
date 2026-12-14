//! Compiles `proto/vision/v1/*.proto` with protox (pure Rust; `protoc` isn't needed), writes the encoded descriptor
//! set to `OUT_DIR/vision_v1.bin`, and generates the tonic/prost code from it.

use std::path::PathBuf;

const FILES: [&str; 4] = [
    "proto/vision/v1/types.proto",
    "proto/vision/v1/session.proto",
    "proto/vision/v1/station.proto",
    "proto/vision/v1/control.proto",
];

fn main() -> Result<(), Box<dyn std::error::Error>> {
    println!("cargo:rerun-if-changed=proto");
    let mut compiler = protox::Compiler::new(["proto"])?;
    compiler.include_source_info(true).include_imports(true);
    compiler.open_files(FILES)?;
    let out = PathBuf::from(std::env::var("OUT_DIR")?);
    std::fs::write(out.join("vision_v1.bin"), compiler.encode_file_descriptor_set())?;
    tonic_prost_build::configure()
        .build_transport(false)
        .emit_rerun_if_changed(false)
        .compile_fds(compiler.file_descriptor_set())?;
    Ok(())
}
