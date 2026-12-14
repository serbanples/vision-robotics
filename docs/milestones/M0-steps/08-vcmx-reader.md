# M0 · Step 8: `vision-vcmx` part 1, and `xtask assets fetch`

**Status:** approved 2026-12-06 and built 2026-12-06.
**Milestone plan:** [M0 §6, row 8](../M0-foundations.md#6-work-breakdown), [§5.6](../M0-foundations.md#56-station-import-and-assets)
items 1–3 and `xtask assets fetch`, and the importer tests in [§7](../M0-foundations.md#7-tests).

## Goal

Read the station archive in Rust, up to the layout model: the zip archive, VC's `.rsc` record tree, and the layout
(components, scene nodes, node classes, features, variables, DOFs, robots, behaviours by name, missing meshes). Done
when the layout read from the real archive equals megatron's manifest (`assets/oracle/layout-manifest.json`) field by
field, the parser's property and malformed-input tests pass, and `cargo xtask assets fetch` sets up `.local/`.

## What the oracle is, and what "field by field" means

The manifest was written by miercuri's `electron-viewer/scripts/import-vcmx.mjs` with its `vc-parser.mjs` (66 and
112 lines, uncommitted in miercuri, so identified by SHA-256). Vision ports both. The comparison: Vision's layout,
serialized in the manifest's JSON shape, equals the oracle **exactly**. Every number compares by value, every string
byte for byte, and every list in order. There are two exceptions, both things miercuri computed outside the archive:
- `source`, the path miercuri was run from;
- `inventory[].extractedCopyMatches`, which compared each entry with a loose copy in miercuri's `twin/` folder.

Exactness needs a few of miercuri's semantics kept on purpose:
- **Line numbers** are the line where a record *ends*: where its `{` is, or its last line. That's where `vc-parser.mjs`
  records them, and the manifest's `line` fields come from there.
- **Numbers** are converted the way JavaScript's `Number()` does (`scalar`): surrounding whitespace allowed, hex `0x…`,
  `1.`, `.5`, exponents; a whitespace-only value becomes 0; anything non-finite stays a string. Rust's `f64` parsing
  differs (it accepts `inf` and `nan`, and rejects hex), so a small `js_number` does this, tested case by case against
  values Node gives.
- **Repeated keys:** the last one wins, as with `Object.fromEntries` and `result[name] = …`.
- **The header** (`VCMD…COMPONENT`) is a record like any other (the 182,554 count includes it and the root).

## Files

| File | Contents |
|---|---|
| `crates/vision-vcmx/Cargo.toml` | `zip` 9.9 (default features off, `deflate` on), `sha2`, `serde`, `serde_json`, `thiserror`. Dev: `proptest`, `zip` with `deflate` for writing test archives. Only `xtask` will depend on this crate (step 12). |
| `src/lib.rs` | Re-exports, crate docs, `#![deny(clippy::unwrap_used, clippy::expect_used, clippy::indexing_slicing)]`: the parser reads untrusted input and must never panic. |
| `src/archive.rs` | `Archive::read(path)`, `Archive::from_bytes(bytes, &Limits)`. |
| `src/rsc.rs` | `Record`, `parse`, `print`, `walk`. |
| `src/js.rs` | `js_number`. |
| `src/layout.rs` | `Layout::read(&Archive)`, the layout types, and their manifest-shaped `Serialize`. |
| `src/error.rs` | `VcmxError`: every failure as a sentence (below). |
| `crates/vision-vcmx/PROVENANCE.md` | Rule 8's table: `src/rsc.rs` ← `vc-parser.mjs`, `src/layout.rs` ← `import-vcmx.mjs`, `src/js.rs` ← `vc-parser.mjs` (`scalar`), each `changed: ported to Rust`, with what differs. |
| `crates/vision-vcmx/tests/*.rs` | Below. |
| `xtask/src/assets.rs`, `xtask/src/cli.rs` | `cargo xtask assets fetch`. |
| `xtask/tests/assets.rs` | Below. |
| `README.md`, `docs/milestones/M0-foundations.md` | The crate and the fetch command; §5.6 where the plan settles details. |

## Design

**Archive** (§5.6 item 1). It holds the entries in the archive's own order (name, bytes, SHA-256), the archive's
SHA-256, and the `.rsc` entry named by `model.xml`'s `<ModelUrl>`.
- **Limits** (`Limits::DEFAULT`; tests pass smaller ones): at most 1,024 entries, 64 MiB per entry, 256 MiB in all.
  The real archive has 12 entries and 8.2 MB. Sizes are checked as declared *and* as read: a read stops one byte past
  the limit, so a lying header can't inflate past it.
- **Names:** an entry name that is empty, absolute, has a drive letter or a backslash, or contains a `..` component is
  refused, and so is a name that appears twice. Nothing is ever written out, but a name like that means the archive
  wasn't made by VC.
- **`model.xml`:** a leading BOM is skipped (the real one has one). `<ModelUrl>` is found as text, without an XML
  parser, since only that element is needed. A missing element, or one naming no entry, is an error.

**`.rsc` parser** (§5.6 item 2), a port of `vc-parser.mjs`:
- `Record { key, values: Vec<String>, children: Vec<Record>, line: u32 }`. A record is a line of tokens `Key value…`,
  optionally followed by `{ children }`. Quoted strings may hold braces, spaces and newlines. They take the escapes
  `\"`, `\\`, `\n`, `\r`, `\t`, and `\` before a line break (LF or CRLF) to join wrapped lines; any other backslash is
  kept as it is.
- Iterative, with an explicit stack, and a nesting limit of 256 (the real file nests 22 deep). Dropping a record tree
  millions of levels deep would overflow the stack, so depth is refused rather than trusted.
- `print(&Record) -> String` writes a tree back, every value quoted and escaped, so that `parse(print(t)) == t`. Used by
  the property test, and handy for debugging.
- The `.rsc` bytes are decoded as UTF-8 with invalid sequences replaced, as `Buffer.toString('utf8')` did. The real file
  is valid UTF-8.

**Layout model** (§5.6 item 3), a port of `import-vcmx.mjs`. The same walk: the first `rSimWorld` node with child nodes
is the scene root; `rSimResource`, `rSimLink` and `rBaseNode` nodes are converted, depth first. Node classes come by id
(the last definition of an id wins), and shared classes by `SharedNodeClass`.
- **Types:** `Layout { sha256, pack_and_go, inventory, metadata, stats, robots, nodes, materials, missing_components, missing_geometry }`,
  `Node`, `Feature`, `Dof`, `Robot`, `Joint`, `Behaviour { kind, name, line }`.
- Values stay as data, `Value::{Null, Number, String, Expression(Option<String>), List, Records}`, mirroring
  `data()` and `properties()`. Nothing is evaluated here (step 9).
- **Behaviours are kept as type, name and line only.** Their contents (scripts, signals, connection settings, the RTDE
  `HostName`s) never enter the layout, so no address can reach an output.
- **Checks Vision adds** (megatron's `parseManifest` made the first two; the third is new):
  - node ids are unique;
  - every robot has exactly 6 rotational joints;
  - the first record is a `VCMD…COMPONENT` header ("not a VC layout" otherwise).

**Errors:** `VcmxError`, one variant per failure, each message a sentence naming the entry or the line and what to do.
For example: "layout.rsc:4817 has a `}` with no open block; the file is damaged or not a VC layout." Or: "the archive
entry `../x` escapes its folder; this is not a VC archive."

**`cargo xtask assets fetch [--vcmx <path>] [--second-vcmx <path>]`:**
- **Menagerie:** step 4's commands, done by code. A sparse, shallow checkout of
  `google-deepmind/mujoco_menagerie` at `370c4396…` into `.local/menagerie/`, now with `robotiq_2f85/` as well
  (§5.6), then a check that `HEAD` is the pinned commit. If it's already there at that commit with those folders,
  nothing is fetched.
- **Archives:** copies both, checking each SHA-256 before the copy is kept.
  - `~/Work/miercuri/twin/DIGITAL_TWIN.vcmx` (`65f94318…`) → `.local/vcmx/DIGITAL_TWIN.vcmx`;
  - `~/Work/proiect_miercuri/course/twin/DIGITAL_TWIN.vcmx` (`cfa71da4…`) → `.local/vcmx/DIGITAL_TWIN.second.vcmx`.
  - A missing source or a wrong hash is an error that names the path and the expected hash. The sources are only read.
- The pinned commit and hashes are constants in `xtask/src/assets.rs`, each with its source.
- Tests that need `.local/` fail with "run `cargo xtask assets fetch`", never skip.

## Tests

| File | Tests |
|---|---|
| `vision-vcmx/tests/rsc.rs` | **One case per syntax form:** nesting, a key with no values, several values, quoted strings with each escape, an unknown escape kept, a backslash-LF and a backslash-CRLF line join, braces and spaces inside quotes, an empty quoted value, numbers as text, CRLF line ends, and line numbers (a record's last line; a multi-line string). miercuri's own parser test, ported. **Errors, each with its line:** `{` with no record before it, an extra `}`, an unclosed string, an unclosed block, nesting past 256. **proptest:** random record trees `print` and `parse` back to themselves (2,000 cases); random bytes and random strings built from the syntax characters never panic (2,000 each). |
| `vision-vcmx/tests/js_number.rs` | `js_number` against `Number()` for ~40 strings (decimal, signs, `1.`, `.5`, exponents, hex, `0o`/`0b`, whitespace, whitespace-only, empty, `inf`, `nan`, `Infinity`, `1_000`, `0x` with a sign, very long digit strings). The expected values were printed by Node 22.18.0 and are written in the test. |
| `vision-vcmx/tests/archive.rs` | Archives built by the test (`zip` writer), so they run on any checkout. A minimal valid archive reads. **One failing case per rule:** not a zip; `model.xml` missing; no `<ModelUrl>`; `<ModelUrl>` naming a missing entry; an entry named `../x`, `/x`, `C:/x`, `a\b`; a name twice; more entries than the limit; an entry over the size limit, declared and actual; the total over the limit. Each gives its own sentence. |
| `vision-vcmx/tests/layout_rules.rs` | Small layouts in test archives: a valid one; no header; no scene root; a duplicate node id; a robot with 5 rotational joints; a truncated `.rsc` (cut mid-block), whose error names the line. |
| `vision-vcmx/tests/real_archive.rs` | Needs `.local/vcmx/` (fails with the fetch command otherwise). The archive's SHA-256 is the pinned one; `layout.rsc` gives 182,554 records; **the layout equals `layout-manifest.json`** apart from the two fields above (on a difference, the test names the first differing JSON path). Plus the counts the step's "done when" names: 271 nodes, 100 components, 5 robots, 79 missing meshes, 7 missing components. **The second archive** gives the same layout except its archive and entry hashes. **No addresses:** the test extracts the archive's `HostName` values and IPv4-shaped strings (not revision numbers) in memory and checks that none appears in the serialized layout, without printing them. |
| `xtask/tests/assets.rs` | Archive copy with a temp source: a good hash copies, a wrong hash copies nothing and names both hashes, and a missing source names the path and `--vcmx`. Menagerie fetch from a **local** git repository made by the test (a `file://` URL; the repository allows fetching by commit): the checkout holds only the sparse folders and is at the commit, a second run fetches nothing, and a commit the repository doesn't have fails with a sentence. No network in the gate. |

**Hand checks, recorded in Results:** `cargo xtask assets fetch` on this Mac against the real Menagerie remote (once,
then a second run fetches nothing); deliberate failures in a scratch copy: the line number taken at a record's start
instead of its end (the manifest comparison must fail), `js_number` using Rust's `parse::<f64>`, the nesting limit
removed (a deep input must crash or fail), and behaviour contents kept.

## Done when

- [x] You have approved this plan.
- [x] The layout read from the real archive equals the manifest field by field (apart from the two fields above), and
      the second archive's equals it apart from hashes.
- [x] The parser's property and malformed-input tests pass; every archive and layout rule has a failing case.
- [x] `cargo xtask assets fetch` sets up `.local/` and its tests pass without the network.
- [x] `cargo xtask check` is green, the Results section is filled in, and the step is one commit on `m0`.

## Not in this step

- Evaluating expressions, geometry, station extraction, `station.glb`, the import report (step 9).
- Mapping robot models to `ArmModel` and unknown models (step 9), `config/station.toml` (step 12).
- PackAndGo archives' embedded meshes beyond counting them (step 9).

## Results

Built 2026-12-06.

**What exists:**
- `crates/vision-vcmx/` (7 source files): `Archive` (its own zip reader), `rsc::{parse, print, Record}`,
  `js_number` and `decode_uri_component`, `Layout` with `to_json`, and `VcmxError`. `PROVENANCE.md` lists the two
  ported miercuri scripts by hash, with what was kept on purpose and what differs.
- `cargo xtask assets fetch [--vcmx <path>] [--second-vcmx <path>]` (`xtask/src/assets.rs`).
- Docs: M0 §5.6 (both archives, the zip reader), README (the crate and the fetch command), AGENTS.md's command table.

**The layout read from the real archive equals megatron's manifest exactly,** apart from the two fields miercuri took
from outside the archive. Every value matches, every string byte for byte, every list in order: 182,554 records,
271 nodes, 100 components, 5 robots, 79 missing meshes, 7 missing components. No address or host string from either
archive (4 `HostName` values and the IPv4-shaped strings, revision numbers aside) appears in the serialized layout.

**Different from the plan:**
- **No `zip` crate.** `zip` 9.9, even with default features off, brought 50 crates, among them `nix` and a compressor.
  Vision reads the zip itself (`src/zip.rs`, 158 lines) over `flate2`'s pure-Rust inflate and `crc32fast`: 37
  crates in all. It reads exactly what VC writes: one disk, no zip64, no encryption, stored or deflated. Anything else
  is refused with a sentence. Every entry's CRC is checked. The tests write their archives with a small writer in
  `tests/common/`, not the `zip` crate. `serde` isn't needed either; `serde_json` builds the JSON.
- **Values are JavaScript values** (`Value::{Undefined, Null, Bool, Number, String, List, Object}`, with `Object`
  keeping JavaScript's key order), not the planned `Expression`/`Records` variants. Being exact needed it: features and
  DOFs are built with object spreads, so a field may override `type` or `line`, and `undefined` must vanish from
  objects but be `null` in lists.
- **`parentId` and `componentId` are `null`, not missing,** for a node without them. The first comparison caught it:
  `convert(n, parentId = null, componentId = null)` uses default parameters, which turn an `undefined` argument into
  `null`. Only a component without an `Id` keeps `undefined`, and the robots' filter follows JavaScript's `===`.
- **The second archive is not byte-identical.** Its `layout.rsc` is 8 bytes longer: 4 `PortIndex` values in a
  behaviour's connectivity settings differ (found with every digit masked). Behaviours aren't read, so its layout
  equals the first's apart from the hashes and `layout.rsc`'s size, and the test says exactly that.
- **One more layout test**, `a_shared_class_defined_twice_takes_the_last_definition`: the real archive never defines a
  class id twice, so nothing else caught a mutation that made the first definition win.

**Hand checks:**

| Check | Result |
|---|---|
| `cargo xtask assets fetch` against GitHub, on step 4's checkout (2 folders) | 3.0 s, "menagerie: fetched", `robotiq_2f85/` added, `HEAD` at `370c4396…` |
| The same, a second time | "already in place" for Menagerie and both archives; nothing fetched or copied |
| `.local/vcmx/` moved away, then fetch | both archives "copied", byte-identical to the sources |
| `--vcmx /nonexistent` with the copy already in place | exit 0, "already in place": a good copy is never re-read from its source (by design) |

**Mutations** (each applied, `cargo test --no-fail-fast -p vision-vcmx`, then reverted):

| Mutation | Caught by |
|---|---|
| A record's line taken where it starts | `a_record_spanning_lines_has_its_last_line`, `an_unclosed_string_or_block`. Not by the manifest comparison: the real archive has no quoted value spanning lines, so start and end lines agree there. |
| `js_number` as Rust's `parse::<f64>` | `matches_javascripts_number` only: no number in the real archive parses differently |
| The nesting limit removed | `nesting_past_the_limit` |
| Behaviour contents kept (fields in the name) | `a_valid_layout_reads` ("never read") and `layout_equals_megatrons_manifest` |
| `parentId` left `undefined` at the top | `layout_equals_megatrons_manifest` |
| The first class definition wins | `a_shared_class_defined_twice_takes_the_last_definition` |

**Tests:** 319 in all, passing. `vision-vcmx` has 52: 15 archive rules, 2 JavaScript conversions (67 `Number()`
cases and 13 `decodeURIComponent` cases from Node 22.18.0), 10 layout rules, 3 on the real archives, 21 parser tests
(3 properties at 2,000 cases each), and the doctest. `xtask` gained 9 for `assets fetch`. The Menagerie tests use a
local repository with fetching by commit allowed, so the gate needs no network.

**`cargo xtask check`:** green, exit code 0. Warm: policy 0.38 s, fmt 0.22 s, clippy 0.37 s, test 28.58 s; 29.54 s in
all (25.0 s after step 7). The real-archive tests take 1.3 s and the parser's properties 2.6 s.
