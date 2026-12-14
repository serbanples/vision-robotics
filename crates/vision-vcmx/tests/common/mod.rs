//! Shared test helpers: the local archives, and a small zip writer for test archives.

#![allow(dead_code)]

use std::io::Write;
use std::path::PathBuf;

use flate2::Compression;
use flate2::write::DeflateEncoder;
use std::collections::BTreeSet;
use vision_vcmx::Archive;

/// The repository root.
pub fn root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..")
}

/// The pinned SHA-256s of the two station archives (M0 §2).
pub const FIRST_SHA256: &str = "65f9431801705d05abc3084d74a7d43adce81ada84d53a2f7fa8910146912126";
pub const SECOND_SHA256: &str = "cfa71da490a664a5c27fcc22c7095848fbb536b635656b79cc234fad27a228e3";

/// A local archive, or a failure that names the command that fetches it. Never skipped.
pub fn local_archive(name: &str) -> PathBuf {
    let path = root().join(".local/vcmx").join(name);
    assert!(path.is_file(), "{} is missing: run `cargo xtask assets fetch`", path.display());
    path
}

/// How an entry is stored in a test archive.
#[derive(Clone, Copy)]
pub enum Method {
    Stored,
    Deflated,
}

/// One entry of a test archive, with every header field a test may want to falsify.
#[derive(Clone)]
pub struct ZipEntry {
    pub name: String,
    pub data: Vec<u8>,
    pub method: Method,
    /// The uncompressed size the headers declare; the real size if `None`.
    pub declared_size: Option<u32>,
    pub flags: u16,
}

impl ZipEntry {
    pub fn new(name: &str, data: &[u8]) -> ZipEntry {
        ZipEntry { name: name.to_owned(), data: data.to_vec(), method: Method::Deflated, declared_size: None, flags: 0 }
    }
}

/// Writes a zip archive: local headers and data, then the central directory and its end record.
pub fn zip(entries: &[ZipEntry]) -> Vec<u8> {
    let mut out = Vec::new();
    let mut central = Vec::new();
    for e in entries {
        let (method, packed) = match e.method {
            Method::Stored => (0u16, e.data.clone()),
            Method::Deflated => {
                let mut enc = DeflateEncoder::new(Vec::new(), Compression::default());
                enc.write_all(&e.data).unwrap();
                (8, enc.finish().unwrap())
            }
        };
        let crc = crc32fast::hash(&e.data);
        let size = e.declared_size.unwrap_or(e.data.len() as u32);
        let offset = out.len() as u32;
        let header = |sig: u32, central: bool| {
            let mut h = Vec::new();
            h.extend(sig.to_le_bytes());
            if central {
                h.extend(20u16.to_le_bytes());
            }
            h.extend(20u16.to_le_bytes());
            h.extend(e.flags.to_le_bytes());
            h.extend(method.to_le_bytes());
            h.extend([0u8; 4]);
            h.extend(crc.to_le_bytes());
            h.extend((packed.len() as u32).to_le_bytes());
            h.extend(size.to_le_bytes());
            h.extend((e.name.len() as u16).to_le_bytes());
            h.extend(0u16.to_le_bytes());
            if central {
                // Comment length, disk, internal and external attributes.
                h.extend([0u8; 10]);
                h.extend(offset.to_le_bytes());
            }
            h.extend(e.name.as_bytes());
            h
        };
        out.extend(header(0x0403_4b50, false));
        out.extend(&packed);
        central.extend(header(0x0201_4b50, true));
    }
    let cd_offset = out.len() as u32;
    let n = entries.len() as u16;
    out.extend(&central);
    out.extend(0x0605_4b50u32.to_le_bytes());
    out.extend([0u8; 4]);
    out.extend(n.to_le_bytes());
    out.extend(n.to_le_bytes());
    out.extend((central.len() as u32).to_le_bytes());
    out.extend(cd_offset.to_le_bytes());
    out.extend(0u16.to_le_bytes());
    out
}

/// A minimal VC layout's `.rsc` text around the given scene nodes (inside the world node).
pub fn layout_rsc(scene: &str) -> String {
    format!(
        "VCMD0000000000000000COMPONENT\nInfo\n{{\nField\n{{\nName \"PackAndGo\"\nValue \"false\"\n}}\n}}\n\
         Node \"rSimWorld\"\n{{\nName \"World\"\n{scene}\n}}\n"
    )
}

/// A test archive holding `model.xml`, the layout and an empty `materials.dat`.
pub fn layout_archive(rsc: &str) -> Vec<u8> {
    zip(&[
        ZipEntry::new("model.xml", b"\xef\xbb\xbf<VcModel><ModelUrl>layout.rsc</ModelUrl></VcModel>"),
        ZipEntry::new("layout.rsc", rsc.as_bytes()),
        ZipEntry::new("materials.dat", b"Materials\n{\n}\n"),
    ])
}

/// Every string the archive uses as a network address or host: IPv4-shaped strings that aren't revision numbers, and
/// every `HostName` setting's value. Kept in memory and never printed.
pub fn candidates(archive: &Archive) -> BTreeSet<Vec<u8>> {
    let mut found = BTreeSet::new();
    let mut host_settings = 0;
    for entry in archive.entries() {
        let b = entry.bytes.as_slice();
        let mut i = 0;
        while i < b.len() {
            if !b[i].is_ascii_digit() || (i > 0 && (b[i - 1].is_ascii_digit() || b[i - 1] == b'.')) {
                i += 1;
                continue;
            }
            let start = i;
            while i < b.len() && (b[i].is_ascii_digit() || b[i] == b'.') {
                i += 1;
            }
            let mut run = &b[start..i];
            while let [rest @ .., b'.'] = run {
                run = rest;
            }
            let parts: Vec<&[u8]> = run.split(|&c| c == b'.').collect();
            let shaped = parts.len() == 4
                && parts.iter().all(|p| {
                    (1..=3).contains(&p.len()) && std::str::from_utf8(p).unwrap().parse::<u16>().unwrap() <= 255
                });
            let mut before = &b[start.saturating_sub(40)..start];
            while let [rest @ .., b'"' | b'\'' | b'>' | b' ' | b'\n' | b'\r' | b'\t'] = before {
                before = rest;
            }
            if shaped && !before.ends_with(b"DetailedRevision") {
                found.insert(run.to_vec());
            }
        }
        let label = b"HostName>";
        for at in (0..b.len()).filter(|&at| b[at..].starts_with(label)) {
            let value: Vec<u8> = b[at + label.len()..]
                .iter()
                .skip_while(|c| c.is_ascii_whitespace())
                .take_while(|&&c| c != b'<' && !c.is_ascii_whitespace() && c != b'\\')
                .copied()
                .collect();
            if !value.is_empty() {
                host_settings += 1;
                found.insert(value);
            }
        }
    }
    assert!(host_settings > 0, "the archive has no HostName settings; the scan no longer matches its format");
    found
}

/// How many of `found` appear in `bytes`.
pub fn leaks(found: &BTreeSet<Vec<u8>>, bytes: &[u8]) -> usize {
    found.iter().filter(|c| bytes.windows(c.len()).any(|w| w == c.as_slice())).count()
}

/// A test archive holding the layout and extra entries (such as embedded 3DS meshes).
pub fn layout_archive_with(rsc: &str, extra: &[(&str, &[u8])]) -> Vec<u8> {
    let mut entries = vec![
        ZipEntry::new("model.xml", b"<VcModel><ModelUrl>layout.rsc</ModelUrl></VcModel>"),
        ZipEntry::new("layout.rsc", rsc.as_bytes()),
        ZipEntry::new("materials.dat", b"Materials\n{\n}\n"),
    ];
    entries.extend(extra.iter().map(|(name, bytes)| ZipEntry::new(name, bytes)));
    zip(&entries)
}

/// A component node from `file`, at `(x, y, z)`, holding `features` (Feature records) and `children` (nodes).
pub fn component(id: u32, name: &str, file: &str, at: [f64; 3], features: &str, children: &str) -> String {
    let [x, y, z] = at;
    format!(
        "Node \"rSimResource\"\n{{\nName \"{name}\"\nId {id}\nOriginalUri \"https://example.invalid/catalog/{}\"\n\
         Location 1 0 0 0 0 1 0 0 0 0 1 0 {x} {y} {z} 1\nNodeClass\n{{\nId {}\n{features}}}\n{children}}}\n",
        file.replace(' ', "+"),
        id + 1000
    )
}

/// A box feature, `l × w × h` mm, from the origin; `extra` goes inside its record (such as `Visible 0`).
pub fn box_feature(l: &str, w: f64, h: f64, extra: &str) -> String {
    format!(
        "Feature \"rPrimitiveBoxFeature\"\n{{\nName \"B\"\nLength\n{{\nExpression \"{l}\"\n}}\nWidth {w}\nHeight {h}\n{extra}}}\n"
    )
}

/// A UR5e-like robot at the origin with 6 joints 100 mm apart along z, and `tool` (nodes) on its last link.
pub fn robot(id: u32, tool: &str) -> String {
    robot_with(id, "Arm", "UR|UR5e", [0.0; 3], &["Tz(100)"; 6], [1.0; 6], [0.0; 6], tool)
}

/// megatron's UR5e chain as VC expressions (`station.v1.json`'s offsets), with its joint signs.
pub const UR5E_OFFSETS: [&str; 6] =
    ["Tz(162.5)", "Ty(-133.3).Ry(-90)", "Tz(425)", "Tz(392.2)", "Rx(90)", "Tx(-99.7).Tz(99.6)"];
/// The UR5e chain's joint signs.
pub const UR5E_SIGNS: [f64; 6] = [1.0, -1.0, -1.0, -1.0, -1.0, 1.0];

/// A UR5e as the archive holds one, named `name`, at `at` (mm), with `tool` on its last link.
pub fn ur5e(id: u32, name: &str, at: [f64; 3], tool: &str) -> String {
    robot_with(
        id,
        name,
        "Universal Robots|UR5e",
        at,
        &UR5E_OFFSETS,
        UR5E_SIGNS,
        [-90.0, -90.0, -90.0, -90.0, 90.0, 0.0],
        tool,
    )
}

/// A robot node with 6 rotational links: `offsets` (VC expressions), `signs`, `saved` joints (degrees), and `tool`
/// (nodes) on its last link.
#[allow(clippy::too_many_arguments)]
pub fn robot_with(
    id: u32,
    name: &str,
    model: &str,
    at: [f64; 3],
    offsets: &[&str; 6],
    signs: [f64; 6],
    saved: [f64; 6],
    tool: &str,
) -> String {
    let [x, y, z] = at;
    let mut s = format!(
        "Node \"rSimResource\"\n{{\nName \"{name}\"\nId {id}\nOriginalUri \"https://example.invalid/catalog/UR5e.vcmx\"\n\
        Location 1 0 0 0 0 1 0 0 0 0 1 0 {x} {y} {z} 1\nVariableSpace \"\"\n{{\n\
        Variable \"rTVariable<rString>\"\n{{\nName \"RobotModelID\"\nValue \"{model}\"\n}}\n"
    );
    for (j, sign) in signs.iter().enumerate() {
        s += &format!("Variable \"rTVariable<rDouble>\"\n{{\nName \"JointSign{}\"\nValue {sign}\n}}\n", j + 1);
    }
    s += "}\n";
    for (j, offset) in offsets.iter().enumerate() {
        s += &format!(
            "Node \"rSimLink\"\n{{\nName \"J{j}\"\nId {}\nOffset\n{{\nExpression \"{offset}\"\n}}\n\
             Dof \"Rotational\"\n{{\nName \"J{}\"\nJointValue {}\nMinLimit -360\nMaxLimit 360\n}}\n",
            id as usize * 10 + j,
            j + 1,
            saved[j]
        );
    }
    s += tool;
    s += &"}\n".repeat(6);
    s += "}\n";
    s
}
