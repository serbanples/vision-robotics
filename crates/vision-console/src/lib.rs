//! Vision's operator console (M1 §5.7, decisions 0002 and 0006): Vision's panels around Rerun's viewer, in one window.
//!
//! The input → command logic ([`input`]) and the I/O thread ([`bridge`]) are plain Rust, tested without a window. The
//! panels ([`panels`]) draw from a state and return actions, so they are tested with `egui_kittest`. [`app`] ties them
//! together around the viewer.
//!
//! In M1 step 1 there is no core yet: the console records what it would send. The console never opens a robot
//! connection (invariant 1); STOP and the jog watchdog live in the core, and the console only stops sending
//! heartbeats.

#![deny(clippy::unwrap_used, clippy::expect_used, clippy::indexing_slicing, clippy::panic)]

pub mod app;
pub mod bridge;
pub mod input;
pub mod panels;

pub use app::run;
pub use vision_viewer::{DEFAULT_URL, egui};

/// Why the arguments were refused. Each message says what to pass instead.
#[derive(Debug, Clone, PartialEq, Eq, thiserror::Error)]
pub enum ArgsError {
    /// The URL isn't a Rerun gRPC URL.
    #[error(transparent)]
    Url(#[from] vision_viewer::ArgsError),
    /// `--rerun` without a URL.
    #[error("--rerun needs a URL: --rerun rerun+http://127.0.0.1:9876/proxy")]
    NoUrl,
    /// Anything else.
    #[error("unexpected argument `{0}`: usage is vision-console [--rerun <rerun+http://host:port/proxy>]")]
    Extra(String),
}

/// Reads the command line (without the program name): nothing (telemetry's local server) or `--rerun <url>`. Returns
/// the Rerun URL the viewer follows.
pub fn parse_args(args: &[String]) -> Result<String, ArgsError> {
    let mut it = args.iter();
    let url = match it.next().map(String::as_str) {
        None => DEFAULT_URL.to_owned(),
        Some("--rerun") => {
            let url = it.next().ok_or(ArgsError::NoUrl)?;
            vision_viewer::check_url(url)?;
            url.clone()
        }
        Some(other) => return Err(ArgsError::Extra(other.to_owned())),
    };
    if let Some(extra) = it.next() {
        return Err(ArgsError::Extra(extra.clone()));
    }
    Ok(url)
}
