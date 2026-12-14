# M0 · Step 7: megatron oracle export

**Status:** approved 2026-12-06 and built 2026-12-06.
**Milestone plan:** [M0 §6, row 7](../M0-foundations.md#6-work-breakdown), [§5.6](../M0-foundations.md#56-station-import-and-assets)
(the `export-megatron-oracle.mjs` list) and the differential tests in [§7](../M0-foundations.md#7-tests).

## Goal

Record megatron's own outputs once, as committed test oracles, so later steps can check Vision against them without
Node: the manifest, the expressions, the station, FK samples, jog sessions, collision shapes and random shape pairs.
megatron is only read. Done when the outputs are committed with their provenance, re-running the export gives identical
bytes, and no output holds a network address from the archive.

## What the spikes showed (scratch runs, 2026-12-06, nothing written to megatron)

- **megatron runs in plain Node.** Its sources are TypeScript with extensionless imports and one parameter property
  (`constructor(readonly station)`). Node 22.18.0's `--experimental-transform-types`, plus a 15-line resolve hook that
  adds the missing `.ts`/`.js`, loads `station.ts`, `recovered-scene.js`, `engine.ts`, `kinematics.ts` and
  `collisions.ts` straight from `~/Work/megatron/megatron/`, with megatron's own `node_modules` (three 0.187.0).
  The whole station builds in 0.6 s: 5 robots, 224 equipment boxes, 6 excluded pairs. megatron's tests use vitest's
  `node` environment, so `TDSLoader` needs no browser. M0 §2 planned to install Node 24.15 (megatron's pin) only if 22
  failed; it didn't.
- **Expressions can be recorded exactly.** The same hook gives megatron's modules a wrapper of `vc-expression.js`
  that calls the real `evaluate` and records each top-level call with its variables: 943 calls, 309 distinct variable
  sets, 9 failures ("Non-finite expression result", "Missing property J1"), about 160 KB.
- **The engine is deterministic** with explicit `now` and `elapsed`. megatron's app ticks every 20 ms and heartbeats
  every 80 ms (`useJogControls.ts`). Without heartbeats a jog stops at 260 ms. With them, none of the 90 two-second jog
  sessions stopped by itself (10–50 mm/s for 2 s stays in reach), so the three scripted stop cases matter.
- **Sizes, raw JSON:** manifest 938 KB, station 56 KB, FK 3.6 MB per 2,000 samples per arm (18 MB at §7's 10,000), jog
  sessions 5.9 MB, the moving robot's collision shapes at every tick 16 MB.
- **The archive holds 6 IPv4-like strings** (counted, not printed). The repository today has none, apart from the
  loopback addresses 127.0.0.1 and 0.0.0.0 in the docs.
- **`git status` writes megatron's `.git/index`** (it refreshes stat data). The script reads megatron's commit with
  `git --no-optional-locks rev-parse`, which writes nothing.

## Changes to M0 §5.6 and §7, proposed

1. **Fewer FK samples: 2,000 per arm, not 10,000** (3.6 MB instead of 18 MB). The VC→DH mapping either agrees or it
   doesn't, and its error is systematic, so 10,000 samples over 5 arms is ample for decision 0003.
2. **Shapes at every 10th tick, not every tick** (about 1.6 MB instead of 16 MB). Plus the static shapes (equipment and
   idle arms) once, and the moving arm's shapes at every tick where the session's collision set changes, and the tick
   before it. The collision differential (step 13) still covers every tick. megatron's shapes are a fixed function of
   its own joint chain (4×4 offsets, axes, signs in `station.v1.json`), so step 13 can rebuild them in its test and
   check the rebuild against these recorded shapes first. Decided in step 13; recorded in the step index.
3. **20,000 random shape pairs, not 100,000** (about 1.8 MB instead of 9). Each shape is stored as small integers
   (centre and half-sizes in whole mm, an unnormalized quaternion with integer components). Both sides build the same
   boxes from them, and the stored answer is megatron's `shapesIntersect`. Pairs are placed near contact so the answer
   varies.
4. **Two new policy rules** (§5.6 asked whether rule 8 should see `assets/oracle/`). Rule 8 checks *copied* code
   against its source, but these are *generated* outputs with no source file. So:
   - **Rule 9:** `assets/oracle/PROVENANCE.md` lists every file under `assets/oracle/` with its SHA-256, and the
     tools that made them with theirs. A file that's missing, unlisted or different fails the gate. So a hand edit, or
     a changed script without a re-export, is caught.
   - **Rule 10:** no tracked text file contains an IPv4 address other than 127.0.0.1 and 0.0.0.0. It runs on every
     commit, without the archive. Host names can't be caught by a pattern; the export-time scan below covers them.

Total, about 10 MB of JSON. If that's still too much, the next cut is FK at 1,000 per arm.

## Files

| File | Contents |
|---|---|
| `assets/tools/export-megatron-oracle.mjs` | The export. Reads megatron and the archive, writes `assets/oracle/`. Nothing in megatron is written, and Vision gains no JS dependencies. |
| `assets/tools/megatron-loader.mjs` | Registers the resolve hook (`--import`): adds `.ts`/`.js` to megatron's extensionless relative imports, and gives megatron's `recovery/` modules `record-expressions.mjs` in place of `vc-expression.js`. |
| `assets/tools/record-expressions.mjs` | Calls megatron's real `evaluate` and records each top-level call: expression, variables, result or error. |
| `assets/oracle/layout-manifest.json` | megatron's `public/assets/recovered/layout-manifest.json`, byte for byte. |
| `assets/oracle/station.v1.json` | `createStation`'s output (mm, deg, VC joint chains, column-major 4×4s). |
| `assets/oracle/expressions.json` | `{ vars: [...], calls: [{ input, vars, result \| error }] }`. Each distinct variable set is stored once and calls refer to it by index. Results are tagged: `number`, `string`, `boolean`, `matrix4` (16 elements, column-major), `vector3`, or `passthrough` (a non-expression input returned as is). |
| `assets/oracle/fk-samples.json` | Per arm: 2,000 joint samples in millidegrees (integers, uniform within the joint limits, a seeded PRNG) with megatron's flange matrix (3×4, mm) at each. |
| `assets/oracle/jog/<robot>_<axis>_<dir>_<speed>.json` | 90 sessions: every robot × axis {x, y, z} × direction {−1, +1} × speed {10, 25, 50} mm/s, 2 s of 20 ms ticks, heartbeat every 80 ms. Per tick: time, joints, TCP position, jogging, the message when it changes, and the collision set as indices into the session's pair table. |
| `assets/oracle/jog/stop_*.json` | 3 scripted stops, each on the first robot: a heartbeat gap over 250 ms, a tick with `elapsed` over 100 ms, and a jog continued until the solver gives up (capped at 120 s). |
| `assets/oracle/shapes/static.json`, `shapes/<session>.json` | `collisionShapes` output: equipment and idle arms once; the moving arm's shapes at the ticks in change 2. |
| `assets/oracle/pairs.json` | 20,000 random shape pairs and megatron's `shapesIntersect` for each (change 3). |
| `assets/oracle/PROVENANCE.md` | megatron's commit, Node and three versions, the PRNG seed, the archive's SHA-256 and its address-scan count, the command, the date, and the `## Files` table (rule 9). |
| `xtask/src/policy/oracle.rs`, `xtask/src/policy/addresses.rs` | Rules 9 and 10. |
| `xtask/tests/…` | A failing case per new rule (below). |
| `docs/milestones/M0-foundations.md`, `docs/milestones/M0-steps/README.md` | §5.6 and §7 updated to the changes above, once approved; step 13's note about rebuilding shapes. |

## Design

**Running it:** from the Vision root,
`node --experimental-transform-types --no-warnings --import ./assets/tools/megatron-loader.mjs assets/tools/export-megatron-oracle.mjs [--megatron ~/Work/megatron] [--vcmx ~/Work/miercuri/twin/DIGITAL_TWIN.vcmx] [--check]`.
- `--check` regenerates everything in memory and compares it with the committed bytes. Exit code 0 if identical, 1
  with the differing files listed. This is the reproducibility check. It needs Node and megatron, so it's a recorded hand
  check, not part of the gate; rule 9 guards the committed files on every commit.
- **Refuses to run** if megatron's `src/`, `shared/`, `public/` or `tests/` differ from its commit
  (`git --no-optional-locks status --porcelain`), or if Node isn't 22.18.0 (a different V8 could print a float
  differently). The pinned version can be overridden with `--node-ok` only for an explicit re-pin.

**Determinism:**
- Every random number comes from one seeded 32-bit PRNG (splitmix32 with `Math.imul`), and the seed is recorded.
- Times are explicit: tick k is at `now = 20·k` ms with `elapsed = 20`. A heartbeat is sent when `now % 80 == 0`.
- JSON is written with a fixed key order, 2-space indentation for small files and one record per line for large ones
  (readable diffs), and `\n` endings. Numbers use JavaScript's shortest round-trip form, which `serde_json` reads back
  exactly with `float_roundtrip` (step 5).
- Outputs are built in memory, scanned, and then written; a failed scan writes nothing.

**Address scan:** before writing, the script opens the archive (its own small zip reader over `zlib.inflateRawSync`).
It collects candidates in memory: every IPv4-like string in any entry, and every quoted value in `layout.rsc` whose key
names a host, address, IP, server or URL. Then it searches every output for each candidate. Any match stops the export,
naming the output file but not the candidate. `PROVENANCE.md` records only the number of candidates and that 0 were
found. The archive is read, never copied.

**Units:** everything stays in megatron's units (mm, degrees, column-major `Matrix4`), as megatron produced it. Vision's
tests convert. Each file's header says so.

## Tests

The outputs themselves are tested by the steps that consume them (8–14). This step tests the guards:

| Where | Tests |
|---|---|
| `xtask/tests/policy_oracle.rs` (rule 9) | A tree whose `assets/oracle/PROVENANCE.md` lists every file with the right hash passes. **Failing cases:** a file changed by one byte; a file not listed; a listed file missing; a tool script changed; a malformed table row; a missing `PROVENANCE.md` while `assets/oracle/` exists. Each is one problem, with its sentence. |
| `xtask/tests/policy_addresses.rs` (rule 10) | `127.0.0.1` and `0.0.0.0` pass; so do version-like and decimal strings that aren't four octets (`1.2.3`, `4.9.2`, `0.187.0`, `1.5e-3`). **Failing cases:** a private-range address, a public one, one at the start and end of a line, one inside JSON quotes, and one followed by `:port`; each names the file and line but **not** the address (so the gate's own output never repeats it). An out-of-range quad like `999.1.1.1` is not an address and passes. |
| Hand checks, recorded in Results | The export run twice gives identical SHA-256s (`--check` exits 0 after a fresh export). megatron's tree and `.git` are untouched: `git --no-optional-locks status` is unchanged, and `find ~/Work/megatron -newer <stamp>` lists nothing. A deliberately planted candidate (an output with a fake address string added in a scratch copy) stops the export. |

## Done when

- [x] You have approved this plan (and the four changes).
- [x] `assets/oracle/` is committed with `PROVENANCE.md`, and `--check` reproduces it byte for byte.
- [x] The address scan found 0 candidates in the outputs, and rules 9 and 10 have their failing-case tests.
- [x] `cargo xtask check` is green.
- [x] The "Results" section is filled in, and the step is one commit on `m0`.

## Not in this step

- Anything that reads the oracle (steps 8–14), and rebuilding megatron's shapes in Rust (step 13).
- `xtask assets fetch` and `.local/vcmx/` (step 8). The export reads the archive where it is now, read-only.
- The second archive's station comparison (step 9). It is on disk after all (see Results).

## Results

Built 2026-12-06.

**What exists:**
- `assets/tools/`: the export, the loader and its hook, and the expression recorder (4 files).
- `assets/oracle/`: 193 files, 11.3 MB, written in 15 s:
  - the manifest (940 KB) and the station (5 robots, 224 equipment boxes, 6 excluded pairs);
  - 943 expression evaluations over 22 distinct variable sets (520 numbers, 369 matrices, 35 pass-throughs,
    10 strings, 9 failures);
  - 10,000 FK samples (3.0 MB);
  - 93 jog sessions and their shapes (2.9 MB and 1.9 MB);
  - 259 static shapes;
  - 20,000 random pairs (2.2 MB), 4,320 of them intersecting.
- Policy rules 9 (`xtask/src/policy/oracle.rs`) and 10 (`addresses.rs`), with 12 tests. M0 §5.6, §7 and the layout
  describe the four approved changes; README lists `assets/`.

**Different from the plan:**
- **The address scan had to learn the archive's format.** Its first run stopped the export: megatron's manifest holds
  an IPv4-shaped string from the archive. With every digit masked, its context is
  `<Property name="DetailedRevision">#.#.#.##</Property>`: a component revision number, which VC writes in the
  form of an address. The real addresses are the values of 4 `<UrRtde:HostName>` settings in `layout.rsc`, a format
  the planned keyword rule (`Key "value"` lines) didn't match. The scan now takes every IPv4-shaped string except a
  number right after a `DetailedRevision` label, plus every `HostName` value whatever its form. It fails if the archive
  has no `HostName` settings at all, so a format change can't make it pass silently. 4 candidates, 1 revision left
  out, 0 found in any output. Policy rule 10 uses the same revision exception. No address was printed at any point;
  the diagnostics masked every digit.
- **Heartbeats are stamped at 80, 160, … ms,** each sent just before that tick. The first build stamped them 20 ms
  early. The heartbeat-gap stop now comes at 420 ms, 260 ms after the last heartbeat at 160.
- **The unreachable stop** uses robot `84` (UR5e #4), +z at 50 mm/s, the direction that stops soonest among its six:
  292 ticks (5.84 s), "Motion stopped: unreachable target, joint limit, or singularity".
- **`PROVENANCE.md` has no date.** `--check` compares it byte for byte too, so it holds only what the run determines.
  Its commit date dates it.
- **Expression variables are recorded as a snapshot when each call is made** (a JSON string), and results too, since a
  caller could later change a returned matrix. Deduplicated by content: 22 sets, not the 309 objects the spike counted
  by identity.
- **Test file names** follow `xtask/tests/`'s existing ones: `oracle.rs` and `addresses.rs`, not `policy_*.rs`.
- **The second archive is on disk:** `~/Work/proiect_miercuri/course/twin/DIGITAL_TWIN.vcmx`, the one M0 §2 names, with
  the SHA-256 recorded there (`cfa71da4…`, checked). The export's scan was also run against it (`--check --vcmx …`):
  no candidate from it appears in any output (only `PROVENANCE.md` differed, since it records the archive's hash).

**Hand checks:**

| Check | Result |
|---|---|
| Two separate full exports | `diff -r` finds no difference in any of the 193 files |
| `--check` after each export, twice | exit 0, "all 193 files identical" |
| megatron untouched | `git --no-optional-locks status --porcelain` identical before and after; `find ~/Work/megatron -newer <stamp>`: 0 files |
| Planted candidate: a scratch archive whose `HostName` is `Flange` (a string in the outputs) | exit 1, "layout-manifest.json contains a string the archive uses as a network address or host; nothing was written" |
| A file that isn't a zip as `--vcmx` | exit 1, "the archive is not a zip file" |
| One byte changed in `assets/oracle/jog/84_x_pos_25.json` | `cargo xtask check` fails at policy with rule 9's sentence; passes again once restored |
| megatron's sources dirty, or another Node | refused before loading (by construction; not run, since megatron is read-only) |

**Findings for later steps** (in the step index):
- **No recorded jog session changes its collision set,** not even the 5.8 s unreachable one. The baseline pairs hold
  throughout, so the collision differential's variety comes from `pairs.json`.
- The station's robot ids are megatron's node ids (`84`, `122`, `183`, `205`, `227`), and its shape ids contain `:`
  (`84:link:0`, `equipment:<node>:<n>`). Step 9's id mapping must handle both.

**Tests:** 258 in all, passing: 114 in `xtask` (12 new: rule 9's 8, rule 10's 4), 42 in `vision-safety`, 40 in
`vision-types`, 62 in `ur-kinematics`.

**`cargo xtask check`:** green, exit code 0. With everything built: policy 0.37 s (0.01 s before: it now hashes and
scans the 11 MB oracle), fmt 0.34 s, clippy 0.99 s, test 23.30 s; 25.00 s in all.
