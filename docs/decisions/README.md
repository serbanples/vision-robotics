# Decision records

A decision record explains one significant choice: the problem, the options considered, what was chosen and why, and
what follows from it. A decision is never changed by editing its record. A new record supersedes it, and the old
record's status says so.

## When to write one

- Every spike ends in a record. The milestone plans name them (for example 0003, the VC→DH mapping, in M0).
- A crate opts out of `unsafe_code = "forbid"`. The allowlist in `Cargo.toml` names the record.
- Any choice that would be expensive to reverse: a language, a framework, a protocol, or replacing a pinned
  dependency.

## Format

`cargo xtask check` enforces this (policy rule 7).
- **File:** `NNNN-title.md`: the next free four-digit number, a hyphen, then a lowercase, hyphenated title.
- **Status:** `proposed`, `accepted YYYY-MM-DD` (the date it was agreed) or `superseded by NNNN`.
- **Context** holds facts from the repository and measurements, never estimates (invariant 8).
- Every record is linked from the index below.

```markdown
# NNNN: Title

**Status:** proposed
**Related:** links to the plans and records it affects

## Context

The problem and the forces at play.

## Options

Each option considered, with what speaks for and against it.

## Decision

The option chosen, and why.

## Consequences

What follows: what gets built, what is ruled out, the risks, and what would reopen the decision.
```

## Index

- [0001: Rust and Python training split](0001-rust-and-python-training-split.md)
- [0002: egui console with the Rerun viewer embedded](0002-egui-console-with-embedded-viewer.md)
- [0003: The VC joint chain maps exactly onto UR DH](0003-vc-to-dh-mapping.md)
- [0004: The arms' link proxies are Menagerie's collision geoms](0004-menagerie-link-proxies.md)
- [0005: The viewer embeds `re_viewer::App` in Vision's own egui app](0005-viewer-embedding.md)
- [0006: The console's input, I/O bridge and embedding](0006-console-input-and-embedding.md)

All of M0's planned records are written. M1 plans 0006 (step 1) and 0007 (step 11).
