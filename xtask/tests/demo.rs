//! M0 step 17: the demo recording, decoded.

#![allow(clippy::unwrap_used, missing_docs)]

use std::collections::BTreeSet;
use std::fs::File;
use std::io::BufReader;
use std::path::{Path, PathBuf};

use re_chunk::Chunk;
use re_log_msg::LogMsg;

fn root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).parent().unwrap().to_path_buf()
}

#[test]
#[ignore = "needs the lab station data, which is not public"]
fn the_demo_has_the_station_the_arms_and_the_jogs_as_simulated_data() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("demo.rrd");
    let mut out = String::new();
    let vcmx = root().join(".local/vcmx/DIGITAL_TWIN.vcmx");
    assert!(vcmx.is_file(), "{} is missing: run `cargo xtask assets fetch`", vcmx.display());
    let demo = xtask::demo::run(&root(), &vcmx, &path, &mut out).unwrap();
    println!("{out}");
    assert_eq!(demo.sessions, 93);
    let mut paths = BTreeSet::new();
    for msg in re_log_encoding::DecoderApp::decode_lazy(BufReader::new(File::open(&path).unwrap())) {
        if let LogMsg::ArrowMsg(_, arrow) = msg.unwrap() {
            paths.insert(
                Chunk::from_arrow_msg(&arrow).unwrap().entity_path().to_string().trim_start_matches('/').to_owned(),
            );
        }
    }
    assert!(paths.contains("world/station"));
    for arm in ["ur5e", "ur5e-2", "ur5e-3", "ur5e-4", "ur10e"] {
        assert!(paths.contains(&format!("world/arms/{arm}/simulated/forearm/forearm_0")), "{arm}'s meshes");
        assert!(paths.contains(&format!("world/arms/{arm}/simulated/tcp_trail")), "{arm}'s jog trail");
        assert!(paths.contains(&format!("plots/{arm}/q/0/simulated")), "{arm}'s joint plot");
        assert!(paths.contains(&format!("events/{arm}")), "{arm}'s events");
    }
    assert!(paths.contains("world/collisions"));
    for source in ["measured", "commanded", "planned", "estimated"] {
        assert!(!paths.iter().any(|p| p.split('/').any(|part| part == source)), "nothing is {source}");
    }
}
