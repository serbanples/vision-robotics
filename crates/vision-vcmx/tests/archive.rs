//! Archive reading, on archives the test builds: a valid one reads, and every rule has its failing case and sentence.

mod common;

use common::{Method, ZipEntry, zip};
use vision_vcmx::{Archive, Limits, VcmxError};

const MODEL: &[u8] = b"<VcModel><ModelUrl>layout.rsc</ModelUrl></VcModel>";

fn valid() -> Vec<ZipEntry> {
    vec![ZipEntry::new("model.xml", MODEL), ZipEntry::new("layout.rsc", b"VCMD COMPONENT\n")]
}

fn read(entries: &[ZipEntry]) -> Result<Archive, VcmxError> {
    Archive::from_bytes(&zip(entries), &Limits::DEFAULT)
}

fn refusal(entries: &[ZipEntry]) -> String {
    read(entries).expect_err("the archive should be refused").to_string()
}

#[test]
fn a_valid_archive_reads() {
    let mut entries = valid();
    entries.push(ZipEntry { method: Method::Stored, ..ZipEntry::new("geo/mesh", b"stored bytes") });
    entries.push(ZipEntry::new("geo/", b""));
    let archive = read(&entries).unwrap();
    let names: Vec<&str> = archive.entries().iter().map(|e| e.name.as_str()).collect();
    assert_eq!(names, ["model.xml", "layout.rsc", "geo/mesh"], "directories are left out, order is kept");
    assert_eq!(archive.model().name, "layout.rsc");
    assert_eq!(archive.entry("geo/mesh").unwrap().bytes, b"stored bytes");
    assert_eq!(archive.entry("geo/mesh").unwrap().sha256, sha256_hex(b"stored bytes"));
    assert_eq!(archive.sha256(), sha256_hex(&zip(&entries)));
}

fn sha256_hex(bytes: &[u8]) -> String {
    use sha2::{Digest, Sha256};
    Sha256::digest(bytes).iter().map(|b| format!("{b:02x}")).collect()
}

#[test]
fn a_model_xml_with_a_bom_reads() {
    let mut entries = valid();
    entries[0] = ZipEntry::new("model.xml", &[b"\xef\xbb\xbf".as_slice(), MODEL].concat());
    assert!(read(&entries).is_ok());
}

#[test]
fn not_a_zip() {
    let err = Archive::from_bytes(b"VCMD not a zip at all", &Limits::DEFAULT).unwrap_err();
    assert_eq!(err.to_string(), "the archive is not a zip file: it has no end-of-archive record.");
    let mut cut = zip(&valid());
    cut.drain(10..40);
    assert!(Archive::from_bytes(&cut, &Limits::DEFAULT).is_err(), "a damaged archive is refused");
}

#[test]
fn no_model_xml() {
    let err = refusal(&[ZipEntry::new("layout.rsc", b"x")]);
    assert_eq!(err, "the archive has no model.xml, so it is not a VC archive.");
}

#[test]
fn no_model_url() {
    let err = refusal(&[ZipEntry::new("model.xml", b"<VcModel></VcModel>"), ZipEntry::new("layout.rsc", b"x")]);
    assert_eq!(err, "model.xml has no <ModelUrl> naming the layout file, so it is not a VC archive.");
}

#[test]
fn model_url_naming_a_missing_entry() {
    let err = refusal(&[ZipEntry::new("model.xml", MODEL)]);
    assert_eq!(err, "model.xml names `layout.rsc` as the layout file, but the archive has no such entry.");
}

#[test]
fn names_that_escape_their_folder() {
    for (name, why) in [
        ("../x", "escapes its folder (`..`)"),
        ("a/../../x", "escapes its folder (`..`)"),
        ("/x", "is an absolute path"),
        ("C:/x", "starts with a drive letter"),
        ("a\\b", "contains a backslash"),
        ("", "has an empty name"),
    ] {
        let mut entries = valid();
        entries.push(ZipEntry::new(name, b"x"));
        assert_eq!(refusal(&entries), format!("the archive entry `{name}` {why}; this is not a VC archive."));
    }
}

#[test]
fn a_name_twice() {
    let mut entries = valid();
    entries.push(ZipEntry::new("layout.rsc", b"again"));
    assert_eq!(refusal(&entries), "the archive lists `layout.rsc` twice; this is not a VC archive.");
}

#[test]
fn more_entries_than_the_limit() {
    let limits = Limits { entries: 2, ..Limits::DEFAULT };
    let mut entries = valid();
    entries.push(ZipEntry::new("third", b"x"));
    let err = Archive::from_bytes(&zip(&entries), &limits).unwrap_err();
    assert_eq!(err.to_string(), "the archive has 3 entries, more than the 2 allowed; this is not a VC archive.");
    assert!(Archive::from_bytes(&zip(&valid()), &limits).is_ok(), "2 entries are allowed");
}

#[test]
fn an_entry_over_the_size_limit_as_declared() {
    let limits = Limits { entry_bytes: 100, ..Limits::DEFAULT };
    let mut entries = valid();
    entries.push(ZipEntry::new("big", &[7; 101]));
    let err = Archive::from_bytes(&zip(&entries), &limits).unwrap_err();
    assert_eq!(err, VcmxError::EntryTooLarge { name: "big".to_owned(), limit: 100 });
    assert_eq!(err.to_string(), "the archive entry `big` is larger than the 100 bytes allowed for one entry.");
}

#[test]
fn an_entry_over_the_size_limit_as_read() {
    // The header declares 10 bytes; the data inflates to 1 MB. Reading stops one byte past the limit.
    let limits = Limits { entry_bytes: 100, ..Limits::DEFAULT };
    let mut entries = valid();
    entries.push(ZipEntry { declared_size: Some(10), ..ZipEntry::new("bomb", &vec![0; 1 << 20]) });
    let err = Archive::from_bytes(&zip(&entries), &limits).unwrap_err();
    assert_eq!(err, VcmxError::EntryTooLarge { name: "bomb".to_owned(), limit: 100 });
}

#[test]
fn an_entry_whose_size_doesnt_match_its_header() {
    let mut entries = valid();
    entries.push(ZipEntry { declared_size: Some(3), ..ZipEntry::new("short", b"twelve bytes") });
    assert_eq!(
        refusal(&entries),
        "the archive entry `short` is damaged: it holds 12 bytes, not the 3 its header declares."
    );
}

#[test]
fn the_total_over_the_limit() {
    let limits = Limits { entry_bytes: 100, total_bytes: 150, ..Limits::DEFAULT };
    let mut entries = valid();
    entries.push(ZipEntry::new("a", &[1; 90]));
    entries.push(ZipEntry::new("b", &[2; 90]));
    let err = Archive::from_bytes(&zip(&entries), &limits).unwrap_err();
    assert_eq!(err.to_string(), "the archive's entries add up to more than the 150 bytes allowed.");
}

#[test]
fn encryption_and_other_methods() {
    let mut entries = valid();
    entries.push(ZipEntry { flags: 1, ..ZipEntry::new("secret", b"x") });
    assert_eq!(refusal(&entries), "the archive uses encryption, which a VC archive doesn't; this is not a VC archive.");
}

#[test]
fn a_bad_checksum() {
    let mut bytes = zip(&[
        ZipEntry::new("model.xml", MODEL),
        ZipEntry { method: Method::Stored, ..ZipEntry::new("layout.rsc", b"abcdef") },
    ]);
    let at = bytes.windows(6).position(|w| w == b"abcdef").unwrap();
    bytes[at] = b'X';
    let err = Archive::from_bytes(&bytes, &Limits::DEFAULT).unwrap_err();
    assert_eq!(err.to_string(), "the archive entry `layout.rsc` is damaged: its checksum doesn't match its data.");
}
