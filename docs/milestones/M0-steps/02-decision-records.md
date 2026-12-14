# M0 · Step 2: Decision records 0001 and 0002

**Status:** approved and built 2026-12-03. 0002 changed from GPUI to egui during review (see Results).
**Milestone plan:** [M0 §6, row 2](../M0-foundations.md#6-work-breakdown).

## Goal

Two decisions that were made while planning are written down as decision records:
- **0001:** training stays in Python, and Rust supervises it;
- **0002:** the operator console is GPUI, and Rerun's viewer runs beside it in its own window.

The records' format is checked by code, like the other repo rules, so later records (0003–0005 in M0, then 0006+)
can't drift.

## Files

| File | Contents |
|---|---|
| `docs/decisions/README.md` | What a decision record is, when to write one, the template, and an index table (number, title, status) of every record. |
| `docs/decisions/0001-rust-and-python-training-split.md` | The record below. |
| `docs/decisions/0002-gpui-console-and-companion-viewer.md` | The record below. |
| `xtask/src/policy/` | `policy.rs` becomes `policy/mod.rs`, and the new rule goes in `policy/decisions.rs` (`policy.rs` is ~380 lines already). |
| `xtask/tests/decisions.rs` | The new rule's tests. The shared temp-workspace helpers move to `xtask/tests/common/mod.rs`. |
| `AGENTS.md` | One line pointing to `docs/decisions/README.md` for when and how to write a record. |

## Record format

```
# NNNN: Title

**Status:** accepted 2026-12-03          (or: proposed · superseded by NNNN)
**Related:** links to the plans and records it affects

## Context      the problem and the forces at play, with facts from the repo (no estimated numbers)
## Options      each option considered, with its pros and cons
## Decision     the option chosen, and why
## Consequences what follows from it: what gets built, what is ruled out, risks, and what would reopen it
```

## Content

**0001: Rust and Python training split.** Status: accepted 2026-12-03 (the date VISION.md was approved).
- *Context:* Vision is Rust everywhere. Training needs MuJoCo Playground, MuJoCo Warp and rsl_rl on GPUs, which exist
  only in Python. ai-ur5's Python pipeline already trains Reach to 100% success over 3 seeds. The robot PC runs the
  500 Hz loop and must stay one Rust binary.
- *Options:* (a) all Rust, with training rewritten on a Rust ML stack and MuJoCo FFI; (b) Python training as a worker
  that Rust supervises, with a file contract between them (ONNX policy + `policy_spec.json` + parity fixture), and Rust
  running inference with `ort`; (c) Python on the robot too, like megatron's `python_urtde`; (d) Python embedded in the
  Rust core with `pyo3`.
- *Decision:* (b).
- *Consequences:* the trainer is a `trainer/` uv project with ai-ur5's lock (M5); a Rust job manager runs it locally or
  on SLURM; the robot PC never runs Python; Rust and PyTorch must agree within 1e-4 on every parity row (M5 gate); the
  twin uses MuJoCo 4.0.1 like the trainer (M4); there are two toolchains to maintain. Reopened only if the Python-only
  pieces (Playground, Warp, rsl_rl) get usable Rust equivalents.

**0002: GPUI console and companion viewer.** Status: accepted 2026-12-03.
- *Context:* the operator needs an arm list, a jog pad with a held-key deadman (key down/up and focus loss), move forms,
  saved poses, a STOP that is always visible, and an event timeline, and it must work from a second machine over gRPC.
  The 3D view and telemetry come from Rerun, whose viewer is built on egui and wgpu and owns its own window and event
  loop. Electron is out of scope.
- *Options:* (a) build the controls into Rerun's viewer as custom egui panels; (b) an egui console that embeds
  `re_viewer` in the same window; (c) a GPUI console with `vision-viewer` beside it in a separate window, plus an M1
  spike for 3D inside GPUI; (d) a web UI (Tauri).
- *Decision:* (c). **Why GPUI over (a) and (b) is your call and isn't written down anywhere yet: see the question below.**
- *Consequences:* two windows, with the console launching the viewer; `vision-viewer` pins exactly the SDK's Rerun
  version, so no separate `rerun` install is needed; GPUI 0.2 and gpui-component are pinned to exact versions because
  their APIs churn; tokio runs on its own thread with channels to GPUI; the M1 spike (decision 0006) measures 3D inside
  GPUI, and the companion viewer stays unless the spike holds ≥ 60 fps at 1280×720 without hurting console
  responsiveness.

## Policy rule 7: decision records

Checked on `docs/decisions/` by `cargo xtask check`. Every problem is one sentence that names the file and the fix.
1. Every file except `README.md` is named `NNNN-title.md`: four digits, then a lowercase, hyphenated title.
2. No two records share a number.
3. The first line is `# NNNN: Title`, with the file's number.
4. A `**Status:**` line says `proposed`, `accepted YYYY-MM-DD` or `superseded by NNNN`, where NNNN is a record that
   exists.
5. The sections `## Context`, `## Options`, `## Decision` and `## Consequences` all appear, in that order.
6. `docs/decisions/README.md` exists once there is a record, links every record, and links no file that doesn't exist.

## Tests

All in `xtask/tests/` and run by `cargo xtask check`.

| Area | Test |
|---|---|
| Good cases | a workspace with no `docs/decisions/` has no problems; a valid record plus its index has none; a superseded record pointing at a real record has none |
| One failing case per rule | starting from the good case, break exactly one thing and get exactly one problem with its full sentence: a badly named file (`1-x.md`, `0001_X.md`); two records numbered 0007; a heading with the wrong number; no heading; no status; status `maybe`; `accepted` without a date; `superseded by 0099`, which doesn't exist; each of the 4 sections missing; two sections out of order; a record missing from the index; an index link to a missing file; no index |
| Real repository | the policy check on this repository has no problems, so 0001, 0002 and the index are checked on every run |

## Done when

- [x] You have reviewed and accepted the text of 0001 and 0002.
- [x] `cargo xtask check` is green, and every sub-rule of rule 7 has a failing-case test.
- [x] The "Results" section below is filled in, and the step is one commit on `m0`.

## Not in this step

- Records 0003–0005 (M0 steps 10, 14 and 16).
- A link check for all of the repo's Markdown. It's worth having, but it's a separate rule; it could be its own small
  step.
- M1's plan calls a record "0006a". Rule 7 allows four digits only, so it will become a plain number when M1's steps
  are planned.

## Results

Built 2026-12-03.

**0002 changed from GPUI to egui during review** (all on 2026-12-03):
1. Asked why GPUI, the user answered: "ok, move to gpui if it doesnt affect the simulation rendering." The first 0002
   kept GPUI for the console, with the simulation rendered only by `vision-viewer` in a second window.
2. Reviewing it, the user asked whether the console could be egui, like Rerun's viewer, so there is only one window,
   and whether egui can render the simulation in 3D. It can: Rerun's 3D views are its own wgpu renderer inside egui
   panels, and Rerun 0.43.2 ships an example (`extend_viewer_ui`) of an app that wraps `re_viewer::App` with its own
   egui panels in one window. (Checked in the 0.43.2 sources: `examples/rust/extend_viewer_ui/{src/main.rs,
   README.md, Cargo.toml}`.)
3. The user said: "ok, change to egui and commit." The GPUI version was never committed. It is replaced by
   `0002-egui-console-with-embedded-viewer.md`, in which GPUI is the rejected option (c). The user's condition still
   holds, because Rerun's viewer is still the only thing that renders the simulation.

**Plans changed to match the new 0002:**
- **VISION.md:** the operator-UI decision, the architecture diagram, the crate list, the M1 summary, and risks 1 and 4.
- **M1 plan:** the goal, prerequisites, scope and deliverables; §5.7 rewritten for an egui console that embeds the
  viewer (layout, keyboard, heartbeats that follow the frame loop); §5.8 (the 3D-in-GPUI spike) deleted; work-breakdown
  row 1 is now a console spike (decision 0006), row 12 is gone; the console tests, gate and risks are updated. The
  "0006a" record noted under "Not in this step" no longer exists: 0006 is the console spike and 0007 is still Rerun's
  LAN exposure.
- **M0 plan:** row 2's description, and §5.8 notes that option A is also how the console embeds the viewer.
- **Milestones README:** M1's demo line, the `unsafe` exceptions (the GPUI interop crate is gone) and the memory budget.
- **One safety point, new in 0002 and M1:** the console and the viewer share a process, so the jog heartbeats follow
  the UI's frame loop. A frozen frame loop stops the heartbeats, and the core ends the jog within 250 ms. M1 has a test
  for it.

**What exists:** `docs/decisions/README.md` (when to write a record, the format, the template, the index), records 0001
and 0002, and policy rule 7 in `xtask/src/policy/decisions.rs` (`policy.rs` became `policy/mod.rs`). The test helpers
shared by `tests/policy.rs` and `tests/decisions.rs` are in `tests/common/mod.rs`.

**Different from the plan:**
- **The index has no status column.** The status lives only in each record, so the two can't disagree. Nothing would
  have checked that a copy in the index stayed in step.
- **0001 leaves the trainer's Python tests to M5.** M5's plan doesn't say how they run, so the record doesn't decide it.
- **Two more checks inside rule 7:** an empty record is reported once (instead of as a missing heading, status and four
  sections), and hidden files (`.DS_Store`) and subfolders (such as images) are ignored.
- AGENTS.md says when to write a record and points to the README. README.md's layout lists `docs/decisions/`.
- An older allowlist test wrote a one-line stub as its decision record. Rule 7 rejected it, so the test now writes a
  valid record and an index.

**Tests:** 85 in all, passing. `tests/decisions.rs` has 21: 6 good cases and 15 failing-case tests that cover 27 cases,
each breaking one thing and asserting exactly one problem with its full sentence:
- Good cases: no `docs/decisions/`; an empty folder (no index needed); an accepted and a proposed record with their
  index; a record superseded by one that exists; index links written `./0001-….md` and `….md#anchor`; hidden files and
  subfolders.
- Names (6): `1-x.md`, `0001_X.md`, `0003-Upper-case.md`, `0003-trailing-.md`, `0003-.md`, `0003-notes.txt`.
- Numbers: two records numbered 0002.
- Heading (4): the wrong number; no title; no heading; an empty file.
- Status (7): no status line; `maybe`, `accepted` without a date, `accepted 3 December 2026`, `accepted 2026-13-01`,
  `superseded by 2`; superseded by 0099, which doesn't exist.
- Sections (6): each of the four missing; `### Options` instead of `## Options`; Options after Decision.
- Index (3): a record not linked; a link to a record that doesn't exist; no index.

**`cargo xtask check`:** green, exit code 0; 1.56 s with everything already built (before the egui change), and
green again after it.

**Against the real records,** in a scratch copy (with the GPUI version of 0002): renaming 0002's `## Options` heading
and removing 0001 from the index failed the check at **policy** with exactly those 2 problems, exit code 1. After the
egui change, the policy check passes on the renamed record and its index, and a script that followed every relative
link in the 10 new and changed Markdown files found none broken.
