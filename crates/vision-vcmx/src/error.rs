//! Every way reading an archive can fail, each as a sentence that says what is wrong and what it means.

use crate::rsc::RscError;

/// Why an archive, its `.rsc` files or its layout could not be read.
#[derive(Debug, Clone, PartialEq, Eq, thiserror::Error)]
pub enum VcmxError {
    /// The file could not be read from disk.
    #[error("{path} could not be read ({reason}).")]
    Io {
        /// The path that was read.
        path: String,
        /// What the operating system said.
        reason: String,
    },
    /// The bytes are not a zip archive, or its directory is damaged.
    #[error("the archive is not a zip file: {0}.")]
    NotZip(String),
    /// The archive uses a zip feature a VC archive never uses.
    #[error("the archive uses {0}, which a VC archive doesn't; this is not a VC archive.")]
    Unsupported(String),
    /// An entry's name could point outside a folder it was extracted to.
    #[error("the archive entry `{name}` {why}; this is not a VC archive.")]
    BadName {
        /// The name, as the archive gives it.
        name: String,
        /// What is wrong with it.
        why: &'static str,
    },
    /// Two entries have the same name.
    #[error("the archive lists `{0}` twice; this is not a VC archive.")]
    DuplicateName(String),
    /// More entries than [`Limits::entries`](crate::Limits::entries).
    #[error("the archive has {count} entries, more than the {limit} allowed; this is not a VC archive.")]
    TooManyEntries {
        /// The entries the archive declares.
        count: usize,
        /// The limit.
        limit: usize,
    },
    /// An entry, as declared or as read, is larger than [`Limits::entry_bytes`](crate::Limits::entry_bytes).
    #[error("the archive entry `{name}` is larger than the {limit} bytes allowed for one entry.")]
    EntryTooLarge {
        /// The entry.
        name: String,
        /// The limit.
        limit: u64,
    },
    /// The entries add up to more than [`Limits::total_bytes`](crate::Limits::total_bytes).
    #[error("the archive's entries add up to more than the {limit} bytes allowed.")]
    TotalTooLarge {
        /// The limit.
        limit: u64,
    },
    /// An entry's data doesn't match its header.
    #[error("the archive entry `{name}` is damaged: {why}.")]
    Damaged {
        /// The entry.
        name: String,
        /// What doesn't match.
        why: String,
    },
    /// No `model.xml`.
    #[error("the archive has no model.xml, so it is not a VC archive.")]
    NoModelXml,
    /// `model.xml` doesn't name the layout file.
    #[error("model.xml has no <ModelUrl> naming the layout file, so it is not a VC archive.")]
    NoModelUrl,
    /// `model.xml` names a layout file that isn't in the archive.
    #[error("model.xml names `{0}` as the layout file, but the archive has no such entry.")]
    MissingModel(String),
    /// An entry the layout needs is missing.
    #[error("the archive has no {0}, which every VC layout has.")]
    MissingEntry(&'static str),
    /// A `.rsc` file couldn't be parsed.
    #[error("{entry}:{line} {message}", line = .error.line(), message = .error.message())]
    Rsc {
        /// The entry that was parsed.
        entry: String,
        /// What went wrong, and where.
        error: RscError,
    },
    /// The layout doesn't hold what a VC layout holds.
    #[error("{entry} {why}; it is not a VC layout, or it is damaged.")]
    NotALayout {
        /// The entry that was read.
        entry: String,
        /// What is missing.
        why: &'static str,
    },
    /// Two scene nodes share an id.
    #[error("{entry}:{line} gives a scene node the id {id}, which the node at line {first} already has.")]
    DuplicateNodeId {
        /// The layout entry.
        entry: String,
        /// The id.
        id: String,
        /// The first node's line.
        first: u32,
        /// The second node's line.
        line: u32,
    },
    /// A robot doesn't have 6 rotational joints.
    #[error("{entry}:{line}: the robot `{name}` has {count} rotational joints, not 6.")]
    RobotJoints {
        /// The layout entry.
        entry: String,
        /// The robot's name.
        name: String,
        /// The robot node's line.
        line: u32,
        /// How many rotational joints it has.
        count: usize,
    },
    /// A component's `OriginalUri` isn't valid percent-encoding.
    #[error("{entry}:{line}: a component's OriginalUri has a malformed %-escape.")]
    BadUri {
        /// The layout entry.
        entry: String,
        /// The node's line.
        line: u32,
    },
    /// The station couldn't be built from the layout.
    #[error("the station can't be built: {0}.")]
    Station(String),
}
