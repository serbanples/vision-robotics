//! What can go wrong reading a model.

/// An error reading an MJCF model. Where the problem is in the document, `line` is its 1-based line.
#[derive(Debug, thiserror::Error, PartialEq)]
pub enum MjcfError {
    /// The file couldn't be read.
    #[error("can't read {path}: {message}")]
    Io {
        /// The file.
        path: String,
        /// The operating system's message.
        message: String,
    },
    /// The document isn't well-formed XML.
    #[error("not well-formed XML: {0}")]
    Xml(String),
    /// The document is XML, but not a model this parser reads.
    #[error("line {line}: {message}")]
    Invalid {
        /// Where.
        line: u32,
        /// What, and how to fix it.
        message: String,
    },
    /// A pose was asked for with the wrong number of joint values.
    #[error("the model has {expected} joints, but {given} joint values were given")]
    JointCount {
        /// The model's joint count.
        expected: usize,
        /// How many were given.
        given: usize,
    },
    /// A site that isn't in the model.
    #[error("the model has no site named `{0}`")]
    NoSite(String),
}
