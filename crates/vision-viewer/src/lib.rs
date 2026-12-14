//! Vision's viewer (M0 §5.8, decision 0005): Rerun's viewer at exactly the SDK's version (`=0.43.2`), held by an egui
//! app that draws its own panels around it. The M1 console grows from this app (decision 0002).
//!
//! This crate is the one place that calls `re_viewer` (M1 §5.7), so a Rerun upgrade touches only it. Apps that draw
//! around the viewer implement [`Around`] and start with [`run_with`]; they reach egui and eframe through the
//! re-exports here, which are exactly the viewer's versions.
//!
//! The viewer only reads Rerun data: it never opens a robot connection (invariant 1), and on startup it connects only
//! to the Rerun server it is given, by default telemetry's local one (invariant 7).

#![deny(clippy::unwrap_used, clippy::expect_used, clippy::indexing_slicing, clippy::panic)]

use std::path::PathBuf;

pub use re_viewer::external::{eframe, egui};

/// Telemetry's local gRPC server (`vision-telemetry`'s default).
pub const DEFAULT_URL: &str = "rerun+http://127.0.0.1:9876/proxy";

/// What the viewer opens.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Target {
    /// An `.rrd` recording.
    File(PathBuf),
    /// A Rerun gRPC server.
    Connect(String),
}

impl Target {
    /// What `re_viewer` is asked to open: a path or a URL.
    pub fn as_url(&self) -> String {
        match self {
            Target::File(p) => p.display().to_string(),
            Target::Connect(u) => u.clone(),
        }
    }
}

/// Why the arguments were refused. Each message says what to pass instead.
#[derive(Debug, Clone, PartialEq, Eq, thiserror::Error)]
pub enum ArgsError {
    /// The `.rrd` doesn't exist.
    #[error("{0} doesn't exist: pass an existing .rrd recording")]
    Missing(PathBuf),
    /// The file isn't an `.rrd`.
    #[error("{0} is not an .rrd recording: pass a path ending in .rrd, or --connect <rerun+http://host:port/proxy>")]
    NotRrd(PathBuf),
    /// The URL isn't a Rerun gRPC URL.
    #[error("`{0}` is not a Rerun server URL: pass rerun+http://host:port/proxy (or rerun+https://…)")]
    BadUrl(String),
    /// `--connect` without a URL.
    #[error("--connect needs a URL: --connect rerun+http://127.0.0.1:9876/proxy")]
    NoUrl,
    /// More arguments than the viewer takes.
    #[error("unexpected argument `{0}`: usage is vision-viewer [<recording.rrd> | --connect <url>]")]
    Extra(String),
}

/// Applies the viewer's style and fonts to `ctx`, as `re_viewer::App` does at start. egui is built without its own
/// fonts (Rerun's feature set), so a UI drawn without the viewer, such as a test harness, needs this first.
pub fn apply_style(ctx: &egui::Context) {
    re_viewer::external::re_ui::apply_style_and_install_loaders(ctx);
}

/// Accepts only a Rerun gRPC URL (`rerun+http://…` or `rerun+https://…`).
pub fn check_url(url: &str) -> Result<(), ArgsError> {
    if url.starts_with("rerun+http://") || url.starts_with("rerun+https://") {
        Ok(())
    } else {
        Err(ArgsError::BadUrl(url.to_owned()))
    }
}

/// Reads the command line (without the program name): nothing (telemetry's local server), an `.rrd` path, or
/// `--connect <url>`.
pub fn parse_args(args: &[String]) -> Result<Target, ArgsError> {
    let mut it = args.iter();
    let target = match it.next().map(String::as_str) {
        None => Target::Connect(DEFAULT_URL.to_owned()),
        Some("--connect") => {
            let url = it.next().ok_or(ArgsError::NoUrl)?;
            check_url(url)?;
            Target::Connect(url.clone())
        }
        Some(path) => {
            let path = PathBuf::from(path);
            if path.extension().and_then(|e| e.to_str()) != Some("rrd") {
                return Err(ArgsError::NotRrd(path));
            }
            if !path.is_file() {
                return Err(ArgsError::Missing(path));
            }
            Target::File(path)
        }
    };
    if let Some(extra) = it.next() {
        return Err(ArgsError::Extra(extra.clone()));
    }
    Ok(target)
}

/// What an app draws around the viewer. Its hooks run before the viewer's, every frame.
pub trait Around: 'static {
    /// Sees (and may change) the frame's raw input before egui and the viewer do. The console takes its jog keys here,
    /// so the viewer's shortcuts never see them.
    fn raw_input_hook(&mut self, _ctx: &egui::Context, _raw: &mut egui::RawInput) {}

    /// Runs once per frame, before any drawing.
    fn logic(&mut self, _ctx: &egui::Context) {}

    /// Draws the app's panels; the viewer takes the rest of the window.
    fn panels(&mut self, ui: &mut egui::Ui);
}

/// `vision-viewer`'s own panel: a one-line bar naming what is open.
pub struct Bar {
    /// What is open: a path or a URL.
    pub title: String,
}

impl Around for Bar {
    fn panels(&mut self, ui: &mut egui::Ui) {
        egui::Panel::top("vision-bar").show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.strong("Vision");
                ui.label(&self.title);
            });
        });
    }
}

/// Rerun's viewer, with an app's panels around it.
pub struct ViewerApp<A: Around> {
    inner: re_viewer::App,
    around: A,
}

impl<A: Around> eframe::App for ViewerApp<A> {
    fn raw_input_hook(&mut self, ctx: &egui::Context, raw_input: &mut egui::RawInput) {
        self.around.raw_input_hook(ctx, raw_input);
        self.inner.raw_input_hook(ctx, raw_input);
    }

    fn logic(&mut self, ctx: &egui::Context, frame: &mut eframe::Frame) {
        self.around.logic(ctx);
        self.inner.logic(ctx, frame);
    }

    fn ui(&mut self, ui: &mut egui::Ui, frame: &mut eframe::Frame) {
        self.around.panels(ui);
        self.inner.ui(ui, frame);
    }

    fn save(&mut self, storage: &mut dyn eframe::Storage) {
        self.inner.save(storage);
    }

    fn clear_color(&self, visuals: &egui::Visuals) -> [f32; 4] {
        self.inner.clear_color(visuals)
    }

    fn persist_egui_memory(&self) -> bool {
        self.inner.persist_egui_memory()
    }
}

/// Opens the viewer on `target` with `vision-viewer`'s bar, and returns when its window closes. Must run on the main
/// thread.
pub fn run(target: Target) -> anyhow::Result<()> {
    let title = target.as_url();
    run_with(&target, "vision-viewer", move |_| Ok(Bar { title }))
}

/// Opens the viewer on `target`, with the panels `make` builds around it, and returns when the window closes. Must run
/// on the main thread. `app_name` names the app to Rerun (its settings and window title). An error from `make` closes
/// the window and is returned.
pub fn run_with<A: Around>(
    target: &Target,
    app_name: &str,
    make: impl FnOnce(&eframe::CreationContext<'_>) -> anyhow::Result<A> + 'static,
) -> anyhow::Result<()> {
    let runtime = tokio::runtime::Runtime::new()?;
    let handle = runtime.handle().clone();
    let token = re_viewer::MainThreadToken::i_promise_i_am_on_the_main_thread();
    let startup = re_viewer::StartupOptions::default();
    let backend = startup.force_wgpu_backend.clone();
    let url = target.as_url();
    let name = app_name.to_owned();
    re_viewer::run_native_app(
        token,
        Box::new(move |cc| {
            let app = re_viewer::App::new(
                token,
                re_build_info::cargo_build_info!(),
                re_viewer::AppEnvironment::Custom(name),
                startup,
                cc,
                None,
                re_viewer::AsyncRuntimeHandle::new_native(handle),
            );
            app.open_url_or_file(&url);
            let around = make(cc).map_err(|e| -> Box<dyn std::error::Error + Send + Sync> { e.into() })?;
            Ok(Box::new(ViewerApp { inner: app, around }))
        }),
        backend.as_deref(),
    )
    .map_err(|e| anyhow::anyhow!("the viewer failed: {e}"))
}
