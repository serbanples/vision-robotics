//! VC's serialized record tree (`.rsc`, `.dat`), parsed as data. A port of miercuri's `vc-parser.mjs`
//! (see `PROVENANCE.md`), with its semantics kept exactly, since megatron's manifest was made with it.
//!
//! A record is a line of tokens, `Key value…`, optionally followed by a `{ … }` block of child records. A token is a run
//! of non-space characters, or a quoted string, which may hold spaces, braces and line breaks and takes the escapes
//! `\"`, `\\`, `\n`, `\r`, `\t`, and a backslash before a line break (LF or CRLF) to join wrapped lines. Any other
//! backslash is kept as it is. A `{` belongs to the last record of the enclosing block, even one on an earlier line.
//!
//! A record's [`line`](Record::line) is the line where it *ends*: where its `{` is, or its last line, which is later
//! than its first only when a quoted value spans lines. Nesting deeper than [`MAX_DEPTH`] is refused, so a hostile file
//! can't exhaust the stack.

use std::fmt;

/// The deepest nesting [`parse`] accepts. The station's `layout.rsc` nests 22 deep.
pub const MAX_DEPTH: usize = 256;

/// One record: its key, its values, and the records in its block.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct Record {
    /// The first token.
    pub key: String,
    /// The tokens after the key.
    pub values: Vec<String>,
    /// The records in its `{ … }` block, in order.
    pub children: Vec<Record>,
    /// The line where the record ends (counted from 1). The root's is 0.
    pub line: u32,
}

impl Record {
    /// The first child with this key.
    pub fn child(&self, key: &str) -> Option<&Record> {
        self.children.iter().find(|c| c.key == key)
    }

    /// Every child with this key, in order.
    pub fn children<'a>(&'a self, key: &'a str) -> impl Iterator<Item = &'a Record> + 'a {
        self.children.iter().filter(move |c| c.key == key)
    }

    /// The first value of the first child with this key.
    pub fn value(&self, key: &str) -> Option<&str> {
        self.child(key).and_then(|c| c.values.first()).map(String::as_str)
    }

    /// The record's first value.
    pub fn first_value(&self) -> Option<&str> {
        self.values.first().map(String::as_str)
    }

    /// This record and every record below it, depth first, parents before children.
    pub fn walk(&self) -> impl Iterator<Item = &Record> {
        let mut stack = vec![self];
        std::iter::from_fn(move || {
            let next = stack.pop()?;
            stack.extend(next.children.iter().rev());
            Some(next)
        })
    }
}

/// Why a `.rsc` text couldn't be parsed, with the line (counted from 1).
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum RscError {
    /// A `{` with no record before it in its block.
    UnownedBlock {
        /// Where.
        line: u32,
    },
    /// A `}` with no open block.
    UnexpectedClose {
        /// Where.
        line: u32,
    },
    /// The text ends inside a string or a block.
    Unclosed {
        /// The last line.
        line: u32,
    },
    /// Blocks nest deeper than [`MAX_DEPTH`].
    TooDeep {
        /// Where the block that crosses the limit opens.
        line: u32,
    },
}

impl RscError {
    /// The line the problem is on.
    pub fn line(&self) -> u32 {
        match *self {
            RscError::UnownedBlock { line }
            | RscError::UnexpectedClose { line }
            | RscError::Unclosed { line }
            | RscError::TooDeep { line } => line,
        }
    }

    /// What is wrong, as the rest of a sentence that starts with the place.
    pub fn message(&self) -> String {
        match self {
            RscError::UnownedBlock { .. } => {
                "has a `{` with no record before it; the file is damaged or not a VC layout.".to_owned()
            }
            RscError::UnexpectedClose { .. } => {
                "has a `}` with no open block; the file is damaged or not a VC layout.".to_owned()
            }
            RscError::Unclosed { .. } => {
                "ends inside a quoted string or a block; the file is truncated or damaged.".to_owned()
            }
            RscError::TooDeep { .. } => format!(
                "opens a block nested more than {MAX_DEPTH} deep; a VC layout nests far less, so the file is damaged."
            ),
        }
    }
}

impl fmt::Display for RscError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "line {} {}", self.line(), self.message())
    }
}

impl std::error::Error for RscError {}

/// Whether `c` is white space to JavaScript's `\s`: Unicode's space separators, the ASCII spaces, and U+FEFF, but not
/// U+0085 (which Rust's `char::is_whitespace` counts).
pub(crate) fn js_space(c: char) -> bool {
    matches!(
        c,
        '\t' | '\n' | '\u{b}' | '\u{c}' | '\r' | ' ' | '\u{a0}' | '\u{1680}' | '\u{2000}'
            ..='\u{200a}' | '\u{2028}' | '\u{2029}' | '\u{202f}' | '\u{205f}' | '\u{3000}' | '\u{feff}'
    )
}

/// Parses a `.rsc` text into a root record (key `$root`, line 0) whose children are the top-level records.
pub fn parse(source: &str) -> Result<Record, RscError> {
    struct State {
        stack: Vec<Record>,
        tokens: Vec<String>,
        token: String,
        in_token: bool,
    }
    impl State {
        fn flush_token(&mut self) {
            if self.in_token {
                self.tokens.push(std::mem::take(&mut self.token));
            }
            self.token.clear();
            self.in_token = false;
        }
        fn flush_record(&mut self, line: u32) {
            self.flush_token();
            if self.tokens.is_empty() {
                return;
            }
            let mut tokens = std::mem::take(&mut self.tokens).into_iter();
            let key = tokens.next().unwrap_or_default();
            if let Some(top) = self.stack.last_mut() {
                top.children.push(Record { key, values: tokens.collect(), children: Vec::new(), line });
            }
        }
    }

    let root = Record { key: "$root".to_owned(), ..Record::default() };
    let mut st = State { stack: vec![root], tokens: Vec::new(), token: String::new(), in_token: false };
    let bytes = source.as_bytes();
    let at = |k: usize| bytes.get(k).copied();
    let mut quoted = false;
    let mut line: u32 = 1;
    let mut i = 0;
    while let Some(c) = source.get(i..).and_then(|rest| rest.chars().next()) {
        let width = c.len_utf8();
        if quoted {
            if c == '\\' {
                let next = at(i + 1);
                let (text, skip) = match next {
                    Some(b'\r') if at(i + 2) == Some(b'\n') => {
                        line += 1;
                        (None, 3)
                    }
                    Some(b'\n') => {
                        line += 1;
                        (None, 2)
                    }
                    Some(b'"') => (Some('"'), 2),
                    Some(b'\\') => (Some('\\'), 2),
                    Some(b'n') => (Some('\n'), 2),
                    Some(b'r') => (Some('\r'), 2),
                    Some(b't') => (Some('\t'), 2),
                    _ => (Some('\\'), 1),
                };
                st.token.extend(text);
                i += skip;
                continue;
            } else if c == '"' {
                quoted = false;
            } else {
                st.token.push(c);
                if c == '\n' {
                    line += 1;
                }
            }
        } else if c == '"' {
            quoted = true;
            st.in_token = true;
        } else if c == '{' {
            st.flush_record(line);
            let owner = st.stack.last_mut().and_then(|top| top.children.pop());
            let Some(owner) = owner else { return Err(RscError::UnownedBlock { line }) };
            if st.stack.len() > MAX_DEPTH {
                return Err(RscError::TooDeep { line });
            }
            st.stack.push(owner);
        } else if c == '}' {
            st.flush_record(line);
            if st.stack.len() == 1 {
                return Err(RscError::UnexpectedClose { line });
            }
            if let Some(done) = st.stack.pop()
                && let Some(parent) = st.stack.last_mut()
            {
                parent.children.push(done);
            }
        } else if c == '\n' {
            st.flush_record(line);
            line += 1;
        } else if js_space(c) {
            st.flush_token();
        } else {
            st.token.push(c);
            st.in_token = true;
        }
        i += width;
    }
    st.flush_record(line);
    if quoted || st.stack.len() != 1 {
        return Err(RscError::Unclosed { line });
    }
    Ok(st.stack.pop().unwrap_or_default())
}

/// Writes a record tree back as text: the root's children, every token quoted and escaped, one record per line and
/// each block's braces on lines of their own. [`parse`] reads it back to the same tree, apart from line numbers.
pub fn print(root: &Record) -> String {
    fn quote(out: &mut String, token: &str) {
        out.push('"');
        for c in token.chars() {
            match c {
                '"' => out.push_str("\\\""),
                '\\' => out.push_str("\\\\"),
                '\n' => out.push_str("\\n"),
                '\r' => out.push_str("\\r"),
                '\t' => out.push_str("\\t"),
                c => out.push(c),
            }
        }
        out.push('"');
    }
    // Iterative, like `parse`, so printing a deep tree can't exhaust the stack.
    enum Step<'a> {
        Open(&'a Record),
        Close,
    }
    let mut out = String::new();
    let mut steps: Vec<Step> = root.children.iter().rev().map(Step::Open).collect();
    while let Some(step) = steps.pop() {
        match step {
            Step::Close => out.push_str("}\n"),
            Step::Open(record) => {
                quote(&mut out, &record.key);
                for value in &record.values {
                    out.push(' ');
                    quote(&mut out, value);
                }
                out.push('\n');
                if !record.children.is_empty() {
                    out.push_str("{\n");
                    steps.push(Step::Close);
                    steps.extend(record.children.iter().rev().map(Step::Open));
                }
            }
        }
    }
    out
}
