//! A zip reader for exactly what VC writes: one disk, no zip64, no encryption, entries stored or deflated. Anything
//! else is refused. Every size is checked against [`Limits`] before memory is used for it, and again as data is read.

use std::io::Read;

use flate2::read::DeflateDecoder;

use crate::{Limits, VcmxError};

const EOCD: u32 = 0x0605_4b50;
const CENTRAL: u32 = 0x0201_4b50;
const LOCAL: u32 = 0x0403_4b50;
const EOCD_LEN: usize = 22;

fn u16_at(b: &[u8], at: usize) -> Option<u16> {
    Some(u16::from_le_bytes(b.get(at..at.checked_add(2)?)?.try_into().ok()?))
}

fn u32_at(b: &[u8], at: usize) -> Option<u32> {
    Some(u32::from_le_bytes(b.get(at..at.checked_add(4)?)?.try_into().ok()?))
}

fn not_zip(why: &str) -> VcmxError {
    VcmxError::NotZip(why.to_owned())
}

/// The archive's files (directories left out), in the central directory's order, decompressed and checked.
pub(crate) fn read(bytes: &[u8], limits: &Limits) -> Result<Vec<(String, Vec<u8>)>, VcmxError> {
    let eocd = find_eocd(bytes).ok_or_else(|| not_zip("it has no end-of-archive record"))?;
    let field16 = |k| u16_at(bytes, eocd + k).ok_or_else(|| not_zip("its end-of-archive record is cut short"));
    let field32 = |k| u32_at(bytes, eocd + k).ok_or_else(|| not_zip("its end-of-archive record is cut short"));
    let (disk, cd_disk, on_disk, count) = (field16(4)?, field16(6)?, field16(8)?, field16(10)?);
    let (cd_size, cd_offset) = (field32(12)?, field32(16)?);
    if count == u16::MAX || cd_size == u32::MAX || cd_offset == u32::MAX {
        return Err(VcmxError::Unsupported("the zip64 format".to_owned()));
    }
    if disk != 0 || cd_disk != 0 || on_disk != count {
        return Err(VcmxError::Unsupported("several parts (a split archive)".to_owned()));
    }
    let count = usize::from(count);
    if count > limits.entries {
        return Err(VcmxError::TooManyEntries { count, limit: limits.entries });
    }

    let mut out: Vec<(String, Vec<u8>)> = Vec::with_capacity(count);
    let mut total: u64 = 0;
    let mut at = cd_offset as usize;
    for _ in 0..count {
        let cut = || not_zip("its central directory is cut short");
        if u32_at(bytes, at).ok_or_else(cut)? != CENTRAL {
            return Err(not_zip("its central directory is damaged"));
        }
        let flags = u16_at(bytes, at + 8).ok_or_else(cut)?;
        let method = u16_at(bytes, at + 10).ok_or_else(cut)?;
        let crc = u32_at(bytes, at + 16).ok_or_else(cut)?;
        let packed = u32_at(bytes, at + 20).ok_or_else(cut)? as usize;
        let declared = u64::from(u32_at(bytes, at + 24).ok_or_else(cut)?);
        let name_len = usize::from(u16_at(bytes, at + 28).ok_or_else(cut)?);
        let extra_len = usize::from(u16_at(bytes, at + 30).ok_or_else(cut)?);
        let comment_len = usize::from(u16_at(bytes, at + 32).ok_or_else(cut)?);
        let local = u32_at(bytes, at + 42).ok_or_else(cut)? as usize;
        let raw_name = bytes.get(at + 46..at + 46 + name_len).ok_or_else(cut)?;
        at += 46 + name_len + extra_len + comment_len;

        let name = String::from_utf8(raw_name.to_vec()).map_err(|_| VcmxError::BadName {
            name: String::from_utf8_lossy(raw_name).into_owned(),
            why: "is not UTF-8 text",
        })?;
        check_name(&name)?;
        if name.ends_with('/') {
            continue;
        }
        if out.iter().any(|(n, _)| *n == name) {
            return Err(VcmxError::DuplicateName(name));
        }
        if flags & 1 != 0 {
            return Err(VcmxError::Unsupported("encryption".to_owned()));
        }
        if declared > limits.entry_bytes {
            return Err(VcmxError::EntryTooLarge { name, limit: limits.entry_bytes });
        }
        total += declared;
        if total > limits.total_bytes {
            return Err(VcmxError::TotalTooLarge { limit: limits.total_bytes });
        }

        let damaged = |why: &str| VcmxError::Damaged { name: name.clone(), why: why.to_owned() };
        if u32_at(bytes, local) != Some(LOCAL) {
            return Err(damaged("its local header is missing"));
        }
        let local_name =
            usize::from(u16_at(bytes, local + 26).ok_or_else(|| damaged("its local header is cut short"))?);
        let local_extra =
            usize::from(u16_at(bytes, local + 28).ok_or_else(|| damaged("its local header is cut short"))?);
        let start = local + 30 + local_name + local_extra;
        let data = start
            .checked_add(packed)
            .and_then(|end| bytes.get(start..end))
            .ok_or_else(|| damaged("its data runs past the end of the archive"))?;

        let content = match method {
            0 => data.to_vec(),
            8 => {
                let mut content = Vec::new();
                DeflateDecoder::new(data)
                    .take(limits.entry_bytes + 1)
                    .read_to_end(&mut content)
                    .map_err(|e| damaged(&format!("its compressed data is invalid ({e})")))?;
                content
            }
            other => return Err(VcmxError::Unsupported(format!("compression method {other}"))),
        };
        let size = content.len() as u64;
        if size > limits.entry_bytes {
            return Err(VcmxError::EntryTooLarge { name, limit: limits.entry_bytes });
        }
        if size != declared {
            return Err(damaged(&format!("it holds {size} bytes, not the {declared} its header declares")));
        }
        if crc32fast::hash(&content) != crc {
            return Err(damaged("its checksum doesn't match its data"));
        }
        out.push((name, content));
    }
    Ok(out)
}

/// The end-of-central-directory record: the last signature whose comment runs exactly to the end of the file.
fn find_eocd(bytes: &[u8]) -> Option<usize> {
    let last = bytes.len().checked_sub(EOCD_LEN)?;
    let first = last.saturating_sub(usize::from(u16::MAX));
    (first..=last).rev().find(|&at| {
        u32_at(bytes, at) == Some(EOCD)
            && u16_at(bytes, at + 20).is_some_and(|comment| at + EOCD_LEN + usize::from(comment) == bytes.len())
    })
}

/// Refuses a name that could point outside the folder it was extracted to.
fn check_name(name: &str) -> Result<(), VcmxError> {
    let bad = |why| Err(VcmxError::BadName { name: name.to_owned(), why });
    let b = name.as_bytes();
    if name.is_empty() || name == "/" {
        return bad("has an empty name");
    }
    if name.starts_with('/') {
        return bad("is an absolute path");
    }
    if name.contains('\\') {
        return bad("contains a backslash");
    }
    if b.get(1) == Some(&b':') {
        return bad("starts with a drive letter");
    }
    if name.split('/').any(|part| part == "..") {
        return bad("escapes its folder (`..`)");
    }
    Ok(())
}
