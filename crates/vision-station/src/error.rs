//! Why a station can't be loaded or updated.

use std::path::PathBuf;

use vision_types::Problem;

/// Why a station can't be loaded, built or updated.
#[derive(Debug, thiserror::Error)]
pub enum StationError {
    /// The file can't be read.
    #[error("can't read {path}: {source}")]
    Io {
        /// The file.
        path: PathBuf,
        /// Why.
        source: std::io::Error,
    },
    /// The file isn't a station definition.
    #[error("{path} is not a station definition: {message}")]
    Toml {
        /// The file.
        path: PathBuf,
        /// The parser's message.
        message: String,
    },
    /// The definition breaks validation rules.
    #[error("the station definition is not valid: {}", list(.0))]
    Invalid(Vec<Problem>),
    /// Joint values that can't be used.
    #[error("{0}")]
    Joints(String),
    /// Link proxies that can't be built from a model.
    #[error("{0}")]
    Proxies(String),
}

fn list(problems: &[Problem]) -> String {
    problems.iter().map(ToString::to_string).collect::<Vec<_>>().join("; ")
}
