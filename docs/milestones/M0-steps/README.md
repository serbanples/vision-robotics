# M0 steps: where we are

The index of M0's work-breakdown steps ([M0 §6](../M0-foundations.md#6-work-breakdown)), with what each remaining
step must take into account from the steps already built. Updated 2026-12-08: M0's steps are all built, reviewed, and its gate is met.

## Handover (2026-12-08): where to pick up

**State:**
- **M0 is done.** Branch `m0` holds all 18 steps, and every §8 gate box is met: see
  [`docs/reports/M0.md`](../../reports/M0.md).
- **Settled by you on 2026-12-08:**
  - you checked the viewer window on the demo;
  - you accepted decisions 0003, 0004 and 0005;
  - you reviewed steps 9 and 11–18.
- **Pushed and merged:** `m0` was pushed and `main` fast-forwarded to it on 2026-12-08, as you asked.
- **Gate:** `cargo xtask check` is green, with 460 tests. From a clean `target/` it takes 15 min 3 s, most of it
  building Rerun's viewer (step 16).
- **Local assets:** `.local/` holds Menagerie at `370c439` and both station archives. On a fresh checkout,
  `cargo xtask assets fetch` restores them.

**Still open (outside the gate):**
1. **Q5, asset rights.**
2. **Menagerie's UR10e `attachment_site`:** whether to report it upstream. It is public, so it is your call.
3. **Step 15 changed copied code** (`ur_kinematics::rotation_log` returns NaN for a non-finite matrix). It was reviewed
   with step 15. Keep it in mind when re-syncing from ai-ur5.

**Next:** M1, the operator console: see [`M1-steps/README.md`](../M1-steps/README.md).

**To resume:**
1. Read [AGENTS.md](../../../AGENTS.md), then this file, then the step file being worked on.
2. Run `cargo xtask check` to confirm the gate is green.
3. If `.local/` is missing, run `cargo xtask assets fetch`.

**Learned the hard way (keep in mind):**
- **The v1 repositories are read-only.** Use `git --no-optional-locks` there.
- **Never print the archives' network addresses.** When comparing archives, mask digits with `#`.
- **megatron's `utils/station.json` holds addresses too** (its `twin_rtde_servers`): use the committed extract,
  `assets/oracle/station-reference.json`, never the source.
- **`config/station.toml` is hand-maintained from now on.** `cargo xtask station import` never overwrites one that
  differs; after a converter change, review `config/station.imported.toml` and the diff before replacing it.
- **Tests that need `.local/` must fail with the fetch command,** never skip.
- **Last-bit differences are expected.** V8's `Math.sin`/`cos` differ from macOS libm in the last bit on 5,154 of the
  60,000 angles in `fk-samples.json`. Expect such differences wherever megatron's trigonometry is compared (steps 9 and 10 measured and explained
  them).
- **rustfmt can need two passes** on long `format!` lines. Run `cargo fmt --all` twice before the gate.
- **Check each hand check's mutation before trusting it.** Step 9's first float32 mutation was a no-op.
- **Rerun turns on glam's `debug-glam-assert` across the workspace** (feature unification). In debug builds, glam
  calls that need unit vectors assert. Check finiteness before handing glam unchecked input (step 15).
- **A mutation script must touch the files it restores.** A restored copy with an older modification time makes cargo
  reuse the mutated build (step 13).
- **Scratch scripts stay uncommitted,** in the session scratchpad. Docs quote only numbers that committed tests
  measure.

## Done

| # | Step | Commit | Plan and results |
|---|---|---|---|
| 1 | Bootstrap: workspace, toolchain, lints, `cargo xtask check` with policy rules | `aa257fd` | [01](01-bootstrap.md) |
| 2 | Decision records 0001 and 0002, checked by xtask | `3411fc0` | [02](02-decision-records.md) |
| 3 | `ur-kinematics` copied from ai-ur5, UR10e and CB3 UR5 added, no allocation; policy rule 8 (PROVENANCE) | `24dcf6a` | [03](03-ur-kinematics.md) |
| 4 | UR10e MuJoCo fixture and `DhParams::UR10E_MENAGERIE` | `27ad524` | [04](04-ur10e-fixture.md) |
| 5 | `vision-types`: ids, models, poses, frames, provenance, station definition and validation, JSON Schemas | `560774f` | [05](05-vision-types.md) |
| 6 | `vision-safety`: limits with sourced ceilings, shield, preflight, watchdog, stop profile, type-state, trybuild | `a8d253e` | [06](06-vision-safety.md) |
| 7 | megatron oracle export → `assets/oracle/` (11.3 MB, reproducible), policy rules 9 (oracle hashes) and 10 (no IPv4 addresses) | `01c632a` | [07](07-megatron-oracle.md) |
| 8 | `vision-vcmx` part 1: zip reader, `.rsc` parser, layout model equal to megatron's manifest; `xtask assets fetch` | `2c7c87e` | [08](08-vcmx-reader.md) |
| 9 | `vision-vcmx` part 2: expressions, three.js math, geometry, station equal to megatron's (largest difference 0 mm), equipment/objects split, `station.glb`, import report | `e150766` | [09](09-vcmx-station.md) |
| 10 | Decision 0003: the VC chain maps exactly onto UR DH (9.2e-13 mm over 10,000 samples); `vc_fk`, `VcDhMapping`, `check_chain` | `3728433` | [10](10-vc-dh-mapping.md) |
| 11 | `vision-mjcf`: MJCF parser with MuJoCo's defaults; Menagerie's body chain equals `UR5E_MENAGERIE`/`UR10E_MENAGERIE` and MuJoCo's poses (≤ 1.1e-15 m) | `9f8e913` | [11](11-menagerie-mjcf.md) |
| 12 | `xtask station import` → `config/station.toml` (equal to megatron shape by shape, ≤ 4.6e-13 m), `EquipmentDef`; `xtask station check` 78/78, gate 13/13 | `bfcc070` | [12](12-station-import.md) |
| 13 | `vision-station`: megatron's kernels and pair rules, sweep-and-prune, clearance; 100% agreement on 20,000 pairs and every tick of 93 jog sessions | `5d04358` | [13](13-collision.md) |
| 14 | Decision 0004: Menagerie link proxies in `config/station.toml`; `xtask station compare` explains all 11 differences at the saved poses | `b1c9eb9` | [14](14-link-proxies.md) |
| 15 | `vision-telemetry`: `.rrd` + gRPC sinks, per-source entity paths, welded Menagerie meshes on the proxies' offsets, blueprint; `.rrd` read back and checked | `60ba67b` | [15](15-telemetry.md) |
| 16 | `vision-viewer`: `re_viewer::App` embedded in Vision's eframe app, `.rrd` or `rerun+http(s)` only; decision 0005 | `4c9e227` | [16](16-viewer.md) |
| 17 | `xtask jog-replay` (93 sessions agree within 0.019 mm, identical stops) and `xtask demo-rrd` | `59385fe` | [17](17-demo-rrd.md) |
| 18 | Station benchmarks; `docs/reports/M0.md` goes through §8 box by box | `133e61b` | [18](18-benchmarks-report.md) |

## Remaining

Each row's "done when" is in [M0 §6](../M0-foundations.md#6-work-breakdown), and the tests in
[M0 §7](../M0-foundations.md#7-tests).

None: all 18 steps are built. What remains is in the handover above and in [M0.md](../../reports/M0.md#still-open).

## Open items, outside the steps

- **Menagerie's UR10e `attachment_site` upstream:** not reported. Filing it is public, so it waits for your say; a draft
  can be written on request.
- **Disk and feature sets (step 17):** each `cargo -p …` selection that resolves different Rerun features builds its own copy of the viewer stack. `target/` reached 27 GB and filled the disk; `cargo clean` fixed it. Run the whole gate (`cargo xtask check`) rather than many `-p` selections, and check `du -sh target` now and then.
- **Gate time:** `cargo xtask check` takes 25–61 s once built (60.8 s after step 15, 59.9 s after step 14, 56.9 s after step 13, 48.4 s after step 12, 41.6 s after step 11, 37.3 s after step 10, 36.1 s after step 9, 29.5 s after step 8, 27.7 s after step 6, 15 s after step 5, 2.75 s after step 4), mostly the
  2000-case properties of `vision-types` and `vision-safety` in a debug build. If it grows, lower the case counts or
  optimize test builds.
- **The stop and the workspace (from step 6):** the shield keeps a stop inside the joint limits, but not inside the
  workspace. Step 6 measured the worst overrun (see its Results); whether to cap it is for M1, when the stop is wired
  into the control loop.
- **Deferred on purpose:** command and event types (M1); a committed snapshot of the JSON Schemas (M2); enforcing that
  only hardware creates `Measured` samples (M3).
- **Open question Q5,** asset rights ([M0 §10](../M0-foundations.md#10-open-questions)).
