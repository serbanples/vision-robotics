//! The archive: its entries, in their own order, with their hashes, and which entry is the layout.

use std::fs;
use std::path::Path;

use sha2::{Digest, Sha256};

use crate::VcmxError;

/// The most an archive may hold. Reading stops at the first limit crossed, before the memory for it is used.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Limits {
    /// Entries in the archive, directories included.
    pub entries: usize,
    /// Bytes in one entry, decompressed.
    pub entry_bytes: u64,
    /// Bytes in all entries together, decompressed; also the largest archive file read.
    pub total_bytes: u64,
}

impl Limits {
    /// The limits [`Archive::read`] uses: 1,024 entries, 64 MiB an entry, 256 MiB in all. The station archive has 12
    /// entries and 8.2 MB.
    pub const DEFAULT: Limits = Limits { entries: 1024, entry_bytes: 64 << 20, total_bytes: 256 << 20 };
}

/// One file in the archive.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Entry {
    /// Its name in the archive.
    pub name: String,
    /// Its bytes, decompressed.
    pub bytes: Vec<u8>,
    /// The SHA-256 of `bytes`, as 64 lowercase hex digits.
    pub sha256: String,
}

/// A VC archive (`.vcmx`), read and checked. Nothing in it is executed or interpreted beyond finding the layout.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Archive {
    sha256: String,
    entries: Vec<Entry>,
    model: usize,
}

impl Archive {
    /// Reads the archive at `path` with [`Limits::DEFAULT`].
    pub fn read(path: &Path) -> Result<Archive, VcmxError> {
        let io = |reason: String| VcmxError::Io { path: path.display().to_string(), reason };
        let size = fs::metadata(path).map_err(|e| io(e.to_string()))?.len();
        if size > Limits::DEFAULT.total_bytes {
            return Err(VcmxError::TotalTooLarge { limit: Limits::DEFAULT.total_bytes });
        }
        let bytes = fs::read(path).map_err(|e| io(e.to_string()))?;
        Archive::from_bytes(&bytes, &Limits::DEFAULT)
    }

    /// Reads an archive from its bytes.
    pub fn from_bytes(bytes: &[u8], limits: &Limits) -> Result<Archive, VcmxError> {
        let entries: Vec<Entry> = crate::zip::read(bytes, limits)?
            .into_iter()
            .map(|(name, bytes)| Entry { sha256: sha256_hex(&bytes), name, bytes })
            .collect();
        let xml = entries.iter().find(|e| e.name == "model.xml").ok_or(VcmxError::NoModelXml)?;
        let text = String::from_utf8_lossy(&xml.bytes);
        let url = text
            .split_once("<ModelUrl>")
            .and_then(|(_, rest)| rest.split_once("</ModelUrl>"))
            .map(|(url, _)| url.trim())
            .filter(|url| !url.is_empty())
            .ok_or(VcmxError::NoModelUrl)?;
        let model =
            entries.iter().position(|e| e.name == url).ok_or_else(|| VcmxError::MissingModel(url.to_owned()))?;
        Ok(Archive { sha256: sha256_hex(bytes), entries, model })
    }

    /// The SHA-256 of the whole archive file.
    pub fn sha256(&self) -> &str {
        &self.sha256
    }

    /// Every file in the archive, in the archive's order.
    pub fn entries(&self) -> &[Entry] {
        &self.entries
    }

    /// The entry called `name`.
    pub fn entry(&self, name: &str) -> Option<&Entry> {
        self.entries.iter().find(|e| e.name == name)
    }

    /// The layout's `.rsc` entry, the one `model.xml`'s `<ModelUrl>` names.
    pub fn model(&self) -> &Entry {
        // `model` was found in `entries` when the archive was read, and entries never change.
        self.entries.get(self.model).unwrap_or_else(|| unreachable!("the model entry exists"))
    }
}

/// The SHA-256 of `bytes`, as 64 lowercase hex digits.
pub(crate) fn sha256_hex(bytes: &[u8]) -> String {
    Sha256::digest(bytes).iter().map(|b| format!("{b:02x}")).collect()
}
