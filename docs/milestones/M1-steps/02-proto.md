# M1 · Step 2: `vision-proto`, the gRPC API

**Status:** planned 2026-12-09 and built without waiting for approval, as you chose at M1's check-in. Review it with
the Results.
**Milestone plan:** [M1 §6, row 2](../M1-operator-console.md#6-work-breakdown),
[§5.5](../M1-operator-console.md#55-grpc-api-visionv1) (the services),
[conventions](../README.md#conventions-all-milestones) (units, frames, poses, sources).

## Goal

The wire contract between the core and its clients, written once, before the core (step 3) and the services (step 6)
are built on it. Done when:
- `crates/vision-proto` holds `proto/vision/v1/*.proto` with §5.5's three services and every message they use, and
  builds their tonic/prost code in `build.rs`, without `protoc`.
- **Tests check the contract:**
  - every RPC is there with §5.5's streaming shape;
  - the proto follows the lint rules below (in place of `buf`, which isn't installed);
  - a generated client and server talk over a real socket.
- Conversions to and from `vision-types` (poses, sources, joints) refuse malformed values with a sentence.

## What reading the sources found

- **Already in the lockfile through Rerun:** tonic 0.14.9, tonic-prost 0.14.9, prost and prost-types 0.14.6, and
  prost-reflect. Rerun turns on tonic's `transport`, `server`, `channel`, `codegen` and TLS features, so the core and
  the console use them without rebuilding tonic.
- **`protoc` isn't installed.**
  - `protox` 0.10.0 is a protobuf compiler in pure Rust, built on prost 0.14. Its `Compiler` gives the
    `FileDescriptorSet` with source info (comments), and the encoded bytes.
  - `tonic-prost-build` 0.14.9's `compile_fds` generates the code from that set.
  - New in the lockfile, for the build script only: `protox`, `protox-parse`, `tonic-prost-build`, `tonic-build`,
    `prost-build`, `logos`, `miette`, `multimap`, `prettyplease` and `pulldown-cmark-to-cmark`. Every version already
    in the lockfile is unchanged.

## Design

**Files:**
```
crates/vision-proto/
  build.rs                       protox → descriptor set (written to OUT_DIR) → tonic-prost-build
  proto/vision/v1/types.proto    shared types: Pose, Joints, Source, ArmRef, Empty, enums
  proto/vision/v1/session.proto  service Session
  proto/vision/v1/station.proto  service Station: StationInfo, StationState, ArmSnapshot, Event
  proto/vision/v1/control.proto  service Control: Jog, MoveJ, MoveL, Home, Stop, …
  src/lib.rs                     pub mod v1 (the generated code), FILE_DESCRIPTOR_SET, header names
  src/convert.rs                 vision-types ↔ v1
  tests/
```

**Wire rules** (from the conventions):
- **Units:** every value is SI (m, rad, s; speeds in m/s and rad/s). §5.5's `freshness_ms` becomes `freshness_s`.
  No field name ends in `_mm`, `_deg` or `_ms`. The console converts for display.
- **Poses:** `Pose { repeated double translation (3, metres); repeated double rotation (4, a unit quaternion
  qx, qy, qz, qw) }`, the same shape as `vision_types::Pose`.
- **Frames** are strings in `vision_types::Frame`'s form (`world`, `base/<arm>`, `tcp/<arm>`, …).
- **Sources:** an enum with the five sources (measured, simulated, commanded, planned, estimated). An unspecified
  source is refused on conversion, never defaulted.
- **Joints:** `repeated double` with exactly 6 values, in RTDE order.
- **Enums** start with `<NAME>_UNSPECIFIED = 0`. A value the receiver doesn't know is refused.
- **Session and auth** go in request metadata: `vision-session-id` (from `Session.Open`) and
  `authorization: Bearer <token>` (LAN mode, step 6). The names are constants in `vision_proto`.

**Services**, §5.5's RPCs and their shapes:

| Service | RPC | Shape |
|---|---|---|
| Session | `Open`, `AcquireLease`, `ReleaseLease` | unary |
| Session | `Heartbeat` | bidirectional stream |
| Station | `GetStation` | unary |
| Station | `WatchState`, `WatchEvents` | server stream |
| Control | `Jog` | client stream (first message `JogStart`, then `JogHeartbeat`s) |
| Control | `MoveJ`, `MoveL`, `Home`, `Stop`, `SetSpeedScale`, `SavePose`, `ListPoses`, `ResetSim` | unary |

**Messages:**
- `ArmSnapshot` carries §5.5's fields, with `freshness_s`, `gripper` (state and width) and
  `last_intervention`.
- `JogResult`, `MotionResult` and `StopReply` say why a motion ended or was refused: an enum reason and a sentence.
  `MotionResult` also carries `Refusal { sample, distance_m, reason }` for a refused MoveL.
- `Event` has a `seq` (`WatchEvents` resumes from `since_seq`), a wall-clock time in nanoseconds, a kind, an optional
  arm and a sentence.

**Codegen:** generated client and server, without tonic's transport helpers (`build_transport(false)`), so
`vision-proto` needs only tonic's `codegen` feature. The core and the console bring the transport.
`FILE_DESCRIPTOR_SET` is the encoded set, for the lint tests and later for gRPC reflection. The generated module
allows `missing_docs` and clippy: it is generated code. The proto files' comments become the docs.

**Conversions** (`src/convert.rs`, `thiserror` errors with a sentence):
- `Pose` ↔ `vision_types::Pose`: wrong lengths are refused.
- `Source` ↔ `vision_types::Source`: unspecified or unknown values are refused.
- `Joints` ↔ `[f64; 6]`: anything but 6 values is refused.

## Tests

**`tests/services.rs`**, from the descriptor set:
- each service has exactly the table's RPCs, with the table's client and server streaming flags;
- `Control.Stop` takes `StopRequest`, and `Control.Jog` takes `stream JogInput`.

**`tests/lint.rs`** (the rules `buf` would check, plus Vision's), over every file in the set:
- package `vision.v1`;
- message and enum names in PascalCase, fields in snake_case, enum values in SCREAMING_SNAKE_CASE prefixed with the
  enum's name;
- every enum's zero value is `<ENUM>_UNSPECIFIED`;
- every message, field, enum, service and RPC has a comment;
- no double or float field name ends in `_mm`, `_deg` or `_ms`.

Each rule has a failing case: the rule functions also run on small hand-written descriptors that break them.

**`tests/convert.rs`:**
- round trips for poses, sources and joints;
- each refusal: a 2-value translation, a 3-value rotation, 5 joints, `SOURCE_UNSPECIFIED`, an unknown enum value.
  Each refusal's message names the field and what was expected.

**`tests/roundtrip.rs`:** a tonic server for `Control` (only `Stop` answers, the rest are `unimplemented`) on
`127.0.0.1:0`, and a generated client calls `Stop` through it. The answer comes back, and so does the
`vision-session-id` metadata. This proves the generated code works with the transport the core will use. tokio and
tonic's transport are dev-dependencies, already built for Rerun.

**Hand checks** (mutations): remove `ResetSim` from `control.proto`; make `Jog` unary; rename an enum's zero value;
rename `freshness_s` to `freshness_ms`; let a 5-value `Joints` convert.

## Done when

- [ ] `vision-proto` builds its code from the `.proto` files without `protoc`.
- [ ] The service, lint, conversion and round-trip tests pass, and each mutation turns a test red.
- [ ] §5.5 says `freshness_s`, and the metadata names are in the plan.
- [ ] `cargo xtask check` is green; Results filled in; one commit on `m1`.

## Results

Built 2026-12-09 on branch `m1`.

**What was built:**
- **`crates/vision-proto`:**
  - four `.proto` files: `types`, `session`, `station` and `control`;
  - `build.rs`, which compiles them with protox, writes the descriptor set, and generates code with
    tonic-prost-build;
  - `src/lib.rs`: `v1`, `FILE_DESCRIPTOR_SET`, `SESSION_HEADER` and `AUTH_HEADER`;
  - `src/convert.rs`: poses, joints, sources, and a generic `enum_from_wire` that refuses unspecified and unknown
    values.
- **§5.5 in the milestone plan:** `freshness_s`; where the messages live; the metadata names.

**Different from the plan, and why:**
- **More messages than §5.5 lists.**
  - `ArmInfo` carries the joint limits, the speed and acceleration caps, `T_world_base` and `T_flange_tcp`. The console
    needs them for limit bars and frames.
  - `Lease` reports who holds each arm.
  - `StopReason` is one enum shared by jogs, moves and refusals.
  - The caps aren't in `ArmDef`: they are `vision-safety`'s shield limits. The core fills them in from there (step 6).
- **`JogStart.frame` and `MoveLRequest.frame` are strings** in `vision_types::Frame`'s form, so the console and the
  core parse frames the same way. They aren't a proto enum.
- **The lint's comment rule asserts that no message nests types.** If one ever does, the test fails until the rule
  walks nested paths.
- **After the mutations, the `.proto` files were touched.** The mutation script restores each file's mtime. For a file
  that `build.rs` reads, restoring the mtime could leave cargo using code generated from the mutated file. Touching
  the files reruns the build script. The generated code was checked afterwards: `reset_sim` is there.

**Verification:**
- **`vision-proto` tests: 18.**

  | File | Tests |
  |---|---:|
  | `services.rs` | 5 |
  | `lint.rs` | 6 (3 rules, each with a failing descriptor) |
  | `convert.rs` | 6 |
  | `roundtrip.rs` | 1 (a real socket on `127.0.0.1:0`) |

- **Mutations:** each one turns a test red.

  | Mutation | Failing test |
  |---|---|
  | `ResetSim` removed | `control_has_its_rpcs` |
  | `Jog` made unary | `control_has_its_rpcs` |
  | `JOG_AXIS_UNSPECIFIED` renamed | `names_and_zero_values_follow_the_style` |
  | `freshness_s` renamed to `freshness_ms` | `every_value_is_si` |
  | 5 joints accepted (padded) | `joints_round_trip_and_need_exactly_six` |

- **A race in M0's gate, found by a clean gate, and fixed.**
  - What happened: `cargo xtask check` from a clean `target/` passed policy, fmt and clippy, then had 421 tests pass and
    one fail. `the_committed_report_is_current` read `docs/reports/jog-replay.md` as empty.
  - The cause: `jog_replay_exits_0`, in the same test binary, runs `cargo xtask jog-replay`, which rewrote the report
    with `fs::write`. That truncates the file first, so a reader running in parallel can see it empty. The race has
    been there since M0 step 17; warm gates never hit it.
  - The fix: `xtask::write_atomic` writes to a temporary file in the same directory, then renames it over the report.
    `jog-replay`, `station compare` and the station import now use it.
  - The test: `xtask/tests/write.rs` races a reader against 200 rewrites of a 1 MiB file. It passes with
    `write_atomic`. With plain `fs::write` inside `write_atomic` it failed 3 times out of 3.
  - The clean gate's step times: clippy 180 s, tests 518 s. The Mac slept during the run, so the wall time means
    nothing.
- **Gate: not rerun after the fix, at your request** (2026-12-11), so that you could free disk space. Before the fix,
  and before the clean, the warm gate was green with 510 tests. After the fix, only `xtask`'s `write` test ran.
  **Run `cargo xtask check` before building on this commit.**
