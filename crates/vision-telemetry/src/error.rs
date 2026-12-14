use std::path::PathBuf;

/// Why telemetry couldn't do what it was asked.
#[derive(Debug, thiserror::Error)]
pub enum TelemetryError {
    /// The configuration has neither an `.rrd` path nor a gRPC address.
    #[error("telemetry needs a sink: give an .rrd path, a gRPC address, or both")]
    NoSink,
    /// Rerun refused.
    #[error("Rerun: {0}")]
    Rerun(String),
    /// A file couldn't be read or written.
    #[error("can't use {path}: {why}")]
    Io {
        /// The file.
        path: PathBuf,
        /// Why.
        why: String,
    },
    /// A mesh file is malformed.
    #[error("{path}, line {line}: {why}")]
    Mesh {
        /// The file.
        path: PathBuf,
        /// The line, counted from 1.
        line: usize,
        /// What is wrong.
        why: String,
    },
    /// The robot model can't be drawn.
    #[error("the visual model: {0}")]
    Model(String),
    /// A sample names an arm the station doesn't have.
    #[error("the arm `{0}` is not in the station")]
    UnknownArm(String),
}

impl TelemetryError {
    pub(crate) fn rerun(e: impl std::fmt::Display) -> Self {
        Self::Rerun(e.to_string())
    }
}
