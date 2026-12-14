# M0 · Step 1: Bootstrap

**Status:** approved and built 2026-12-03.
**Milestone plan:** [M0 §6, row 1](../M0-foundations.md#6-work-breakdown).

## Goal

An empty Rust workspace where `cargo xtask check` is green, the repo's rules are checked by code instead of by memory,
and README.md, AGENTS.md and CLAUDE.md exist. No crates under `crates/` yet; step 3 adds the first one.

## Files

| File | Contents |
|---|---|
| `Cargo.toml` | Workspace: `resolver = "3"`, members `crates/*` and `xtask`. `[workspace.package]`: edition 2024, `rust-version = "1.99"`, `publish = false`. `[workspace.lints.rust]`: `unsafe_code = "forbid"`, `missing_docs = "warn"`. `[workspace.lints.clippy]`: `all = "warn"`. These match ai-ur5's workspace, so `ur-kinematics` copies over unchanged. `[profile.dev] debug = "line-tables-only"`, `[profile.release] lto = "thin"`. |
| `rust-toolchain.toml` | `channel = "1.99.0"`, components `rustfmt` and `clippy`. The machine's default is stable 1.90; this file selects 1.99.0 inside the repo. |
| `rustfmt.toml` | `max_width = 120`, `use_small_heuristics = "Max"` (same as ai-ur5) |
| `.cargo/config.toml` | `[alias] xtask = "run --package xtask --quiet --"`; `[build] jobs = 4` (the 8 GB memory budget) |
| `.gitignore` | `target/`, `.local/`, `runs/`, `.DS_Store` |
| `Cargo.lock` | committed, so every cargo call in `check` uses `--locked` |
| `xtask/` | the task runner (below). Dependencies: `clap` (derive), `toml`, `anyhow`; dev: `tempfile`. |
| `README.md` | what Vision is, status, prerequisites, how to build and check, the current layout, links to the plan. Only what exists. |
| `AGENTS.md` | read first (VISION.md, the milestone plan, the step plan); hard rules (the 8 invariants, v1 repos read-only, provenance for copied code, the `.vcmx` and lab addresses never committed); the step workflow (plan → approval → tests and code → `cargo xtask check` green → step record → one commit on the milestone branch); commands; a link to the conventions in `docs/milestones/README.md`; test levels; commit style. |
| `CLAUDE.md` | exactly `@AGENTS.md` |

## `xtask` design

```
xtask/
  src/main.rs     parse the command line, dispatch, map the result to an exit code
  src/cli.rs      clap definitions: `check` (later steps add assets, station, demo-rrd, bench)
  src/check.rs    the check steps as data (a pure function) and the runner
  src/policy.rs   the repo rules: read files under a root, return a list of problems
```

**`cargo xtask check`** runs these in order. It prints each step's name, result and time, and stops at the first failure.
Exit code: 0 when green, 1 when a step fails, 2 for a usage error.
1. **policy:** the rules below, checked in-process.
2. `cargo fmt --all --check`
3. `cargo clippy --workspace --all-targets --locked -- -D warnings`
4. `cargo test --workspace --locked`

The runner calls commands through a small `Exec` trait, so tests can swap in a fake that records calls and returns
chosen exit codes.

**Policy rules.** Each failure is a sentence that says the file, the rule and the fix, e.g. "crates/foo/Cargo.toml has
no `[lints] workspace = true`, so the workspace's `unsafe_code = "forbid"` does not apply to it. Add that table."
1. `rust-toolchain.toml` pins exactly `1.99.0` and lists `rustfmt` and `clippy`.
2. The workspace sets `unsafe_code = "forbid"`, edition 2024 and `rust-version = "1.99"`.
3. Every member crate has `[lints] workspace = true` and `edition.workspace = true`.
4. A crate may opt out of the workspace lints only if it is on the `unsafe` allowlist, and every allowlist entry names
   a decision record that exists. The list is empty now; `vision-mujoco-sys` joins it in M4.
5. `CLAUDE.md` contains exactly `@AGENTS.md`.

Rules added by later steps when they become relevant: an exact Rerun version pin (step 15), `unwrap`/`expect` denied in
`vision-safety` (step 6).

## Tests

All automated, all run by `cargo test` (and so by `cargo xtask check`).

| Area | Test |
|---|---|
| Command line | `check` parses; an unknown command fails with usage text; `--help` works |
| Step list | the pure step-list function returns exactly the four steps above, with the exact programs, arguments and order |
| Runner | with a fake executor: all steps pass → success; a failing step → stops there, names it, and later steps never run; a command that can't start (e.g. cargo missing) → a clear error |
| Policy, good case | a minimal valid workspace built in a temp dir by the test → no problems |
| Policy, one failing case per rule | starting from the good workspace, break exactly one thing → exactly one problem, with the expected sentence. Cases: toolchain not 1.99.0; toolchain missing clippy; `unsafe_code` not forbid; wrong edition; member without `[lints] workspace = true`; member without `edition.workspace = true`; allowlisted crate whose decision record is missing; `CLAUDE.md` with other content; `CLAUDE.md` missing |
| Policy, real repo | the policy check on this repository returns no problems, so a bad commit fails `cargo test` too |

**Deliberate failures, done once by hand** in a scratch worktree, so the real tree is never touched. Each must turn
`cargo xtask check` red at the expected step, with exit code 1:
1. a misformatted file → **fmt**;
2. a clippy warning → **clippy**;
3. a failing test → **test**;
4. a crate without `[lints] workspace = true` → **policy**.

## Done when

- [x] `cargo xtask check` is green.
- [x] It is also green from a fresh `git clone` of the branch into a scratch folder.
- [x] All the tests above pass.
- [x] The 4 deliberate failures each fail at the expected step.
- [x] The "Results" section below is filled in, and the step is one commit on `m0`.

## Not in this step

- Decision records 0001 and 0002 (step 2).
- Any crate under `crates/` (step 3 on).
- CI. GitHub Actions isn't in the plan.

## Results

Built 2026-12-03.

**What exists:** the workspace files in the table above, `xtask` (`check` with the policy rules), README.md, AGENTS.md
and CLAUDE.md. `xtask` is a library (`src/lib.rs` with `check`, `cli` and `policy`) and a thin binary (`src/main.rs`);
its tests are in `xtask/tests/`. `xtask` depends on `clap` 4.6.10 (derive) and `toml` 1.2.3, with `tempfile` 3.27.0 for tests.

**Different from the plan:**
- **`members = ["xtask"]`, not `["crates/*", "xtask"]`.** Cargo reads a glob that matches nothing as a literal path,
  so `crates/*` with no `crates/` directory fails to load the workspace. (A placeholder such as `crates/.gitkeep` makes
  it load only because the glob then matches a file that Cargo filters out, which is too fragile to rely on.) **Step 3
  adds `"crates/*"`** with `ur-kinematics`. The policy reports a `dir/*` pattern that matches no crate directory.
- **`clippy::all` is `{ level = "warn", priority = -1 }`,** ai-ur5's exact form, rather than `all = "warn"`. The lower
  priority lets single clippy lints be set above the group later (step 6 denies `unwrap_used` in `vision-safety`).
- **The `unsafe` allowlist lives in `Cargo.toml`** as `[workspace.metadata.vision.unsafe-allowlist]`
  (`crate-name = "docs/decisions/NNNN-title.md"`). The plan didn't say where. It is empty.
- **All tests live in `xtask/tests/`, none in `src/`** (the user's request after the first build). Files in `tests/`
  only see a crate's public API, so `xtask` became a library plus a thin binary instead of the plan's binary-only
  layout. AGENTS.md now states the rule for every crate, and **policy rule 6** enforces it: any attribute in a member's
  `src/` that mentions `test` as a word outside strings and comments (`#[test]`, `#[cfg(test)]`, `#[tokio::test]`,
  `#[cfg(all(test, unix))]`, `#![cfg(test)]`) is reported, once per file, at its first line.
- **`anyhow` is not a dependency yet.** Nothing in `check` needs it: problems and step failures are values, and the
  only I/O error is writing to stdout. The first task with fallible I/O adds it.
- **More policy checks than the 5 rules,** so that nothing the check can't read passes silently: `AGENTS.md` must exist
  (CLAUDE.md imports it); an allowlist entry must be a path under `docs/decisions/`; a missing or unparseable
  `Cargo.toml`, `rust-toolchain.toml` or member manifest, a missing `[workspace]` table or `members` list, a member
  that isn't a string, and a member pattern other than a plain path or `dir/*` are each reported. Each has its own
  failing-case test.

**Tests:** 64, all in `xtask/tests/`, all passing.
- `cli.rs` (10). Parsing: `check` parses; an unknown command and a missing command fail with usage text; `check` takes
  no arguments; `--help` lists `check`; the clap definition is valid. The built binary: `--help` and `check --help`
  exit 0; an unknown command and no command exit 2 with usage text on stderr.
- `check.rs` (10): the exact step list; all green → exit code 0, commands run in the repository root with the exact
  arguments; a failure at fmt, at clippy or at test stops the run there, names the step, and later commands never run
  (exit code 1); policy problems are printed and no command runs; a command that can't start and one ended by a signal
  are clear failures; the real executor reports exit codes and a missing program.
- `policy.rs` (44): the good workspace (plain-path and `dir/*` members, with sources and a test in `tests/`) has no
  problems; the real repository has no
  problems; 4 more good variants (`unsafe_code` as a table, an allowlisted crate with its record, CLAUDE.md without a
  trailing newline, plain-path members only); every problem is reported, not just the first; and **30 failing cases,
  each breaking exactly one thing and asserting exactly one problem with its full sentence**: toolchain missing, not
  1.99.0, no channel, no clippy, no rustfmt, invalid TOML; `unsafe_code` deny, unset; edition 2021; rust-version 1.85;
  `Cargo.toml` missing, without `[workspace]`, invalid TOML, without `members`; a glob member with no directory, with
  no crate directory; a member that isn't a string; an unsupported pattern; a member without `[lints] workspace = true`,
  with `workspace = false`, without `edition.workspace = true`, without a manifest, with invalid TOML; an allowlisted
  crate whose record is missing, outside `docs/decisions/`, not a path; an allowlist that isn't a table; CLAUDE.md with
  other content, missing; AGENTS.md missing. Rule 6 (7 tests): `#[cfg(test)]` in a nested source file, `#[test]` in a
  binary's `main.rs`, `#[tokio::test]`, `#[cfg(all(test, unix))]` and `#![cfg(test)]` each give one problem naming the
  file and line; a file is reported once, at its first test attribute; and lookalikes are not test code (`#[test]` in a
  doc comment, a comment or a string; `#[cfg(feature = "test-utils")]`; a trailing `// test`).

**`cargo xtask check`:** green, exit code 0. Measured on the dev Mac with everything already built: policy 0.00 s,
fmt 0.12 s, clippy 0.17 s, test 0.74 s; 1.04 s in total.

**Deliberate failures** (run again after the tests moved to `xtask/tests/`, with the same results), each in its own scratch copy of the tree (own target directory) so the real tree was never
touched. All four failed at the expected step with exit code 1:

| Change | Failed at | Output |
|---|---|---|
| a misformatted function in `xtask/src/main.rs` | fmt | `<== fmt: FAILED, exit code 1` |
| `names.len() == 0` in `main` | clippy | `error: length comparison to zero`; `<== clippy: FAILED, exit code 101` |
| a test asserting something false | test | `deliberately_fails ... FAILED`; `<== test: FAILED, exit code 101` |
| `crates/demo` without `[lints]`, `crates/*` added to members | policy | `crates/demo/Cargo.toml has no [lints] workspace = true, …`; `<== policy: FAILED, 1 problem` |

A first attempt shared one target directory between the four copies; `rsync -a` kept the file times, so Cargo reused
the first copy's `xtask` binary (which checks its own copy) and all four "failed at fmt". With separate target
directories each copy ran its own binary.

**Fresh clone:** `git clone --branch m0` into a scratch folder, then `cargo xtask check`: green, exit code 0. With
the crates already in the local Cargo cache it took 9 s in all, including building `xtask`; the check itself took 4.86 s
(clippy 2.07 s, test 2.67 s). Re-run after the tests moved to `xtask/tests/`.
