#![allow(dead_code, clippy::unwrap_used, clippy::expect_used, clippy::panic, missing_docs)]

use std::collections::BTreeMap;
use std::fs::File;
use std::io::BufReader;
use std::path::{Path, PathBuf};

use re_chunk::Chunk;
use re_log_msg::LogMsg;
use re_log_types::StoreKind;
use vision_station::Station;
use vision_telemetry::StationAssets;

pub fn root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../..")
}

/// `.local/menagerie`, or a failure that says how to get it.
pub fn menagerie() -> PathBuf {
    let dir = root().join(".local/menagerie");
    assert!(
        dir.join("universal_robots_ur5e/ur5e.xml").is_file(),
        "{} is missing: run `cargo xtask assets fetch`",
        dir.display()
    );
    dir
}

pub fn station() -> Station {
    Station::load(&root().join("config/station.toml")).unwrap()
}

pub fn assets() -> StationAssets {
    StationAssets { glb: Some(root().join("assets/station/station.glb")), menagerie: menagerie() }
}

/// One decoded chunk, reduced to what the tests look at.
#[derive(Debug, Clone)]
pub struct Logged {
    pub blueprint: bool,
    pub path: String,
    pub is_static: bool,
    pub components: Vec<String>,
    pub timelines: Vec<String>,
    pub rows: usize,
    pub chunk: Chunk,
}

/// Every chunk in an `.rrd`, in order.
pub fn decode(path: &Path) -> Vec<Logged> {
    let reader = BufReader::new(File::open(path).unwrap());
    let mut out = Vec::new();
    for msg in re_log_encoding::DecoderApp::decode_lazy(reader) {
        if let LogMsg::ArrowMsg(store, arrow) = msg.unwrap() {
            let chunk = Chunk::from_arrow_msg(&arrow).unwrap();
            let mut components: Vec<String> = chunk.component_descriptors().map(|d| d.component.to_string()).collect();
            components.sort();
            let mut timelines: Vec<String> = chunk.timelines().keys().map(|t| t.to_string()).collect();
            timelines.sort();
            out.push(Logged {
                blueprint: store.kind() == StoreKind::Blueprint,
                path: chunk.entity_path().to_string().trim_start_matches('/').to_owned(),
                is_static: chunk.is_static(),
                components,
                timelines,
                rows: chunk.num_rows(),
                chunk,
            });
        }
    }
    out
}

/// Recording chunks by path.
pub fn by_path(chunks: &[Logged]) -> BTreeMap<String, Vec<Logged>> {
    let mut map: BTreeMap<String, Vec<Logged>> = BTreeMap::new();
    for c in chunks.iter().filter(|c| !c.blueprint) {
        map.entry(c.path.clone()).or_default().push(c.clone());
    }
    map
}
