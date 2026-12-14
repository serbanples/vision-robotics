# M1 Operator console on the simulated station

## 1. Goal and demo

`vision-core` runs the five-arm station on the in-process **sim** backend, with a dedicated control thread per arm, the
shield, motion generation, collision warnings and a gRPC API. **`vision-console`** operates it like megatron did:
select an arm, hold a key to jog, move, home, save poses, and STOP. The console is an egui app with Rerun's viewer
embedded, so the controls and the live 3D station share one window
([decision 0002](../decisions/0002-egui-console-with-embedded-viewer.md)).

**Demo:**
1. Run `vision-core --config config/cell.toml` and `vision-console --core 127.0.0.1:7100`.
2. Select an arm and hold → to jog it along station +X at 25 mm/s. Release, and it stops.
3. Press Esc and every arm stops.
4. The same console works from a second machine on the LAN.

## 2. Prerequisites

- M0 done: `vision-station`, `vision-safety`, `vision-telemetry`, `vision-viewer`, jog fixtures.
- M0 step 16's viewer decision (0005): **option A**, accepted 2026-12-08. The console embeds `re_viewer::App` through
  `vision-viewer`.
- A second machine on the same LAN for the remote check (any OS eframe supports; macOS is easiest). There is none yet
  (2026-12-08): step 11's LAN check waits for one.
- No robot hardware.

## 3. Scope

**In scope:**
- `vision-proto`, `vision-core` (sim backend only), `vision-console`.
- Joint and Cartesian jog, MoveJ, MoveL, home, STOP, speed scaling, saved poses.
- Collision warnings and blocking rules.
- Control leases for multiple consoles. LAN mode with token + TLS.
- A console spike at the start (timeboxed): embedding the viewer, key handling, the test harness.

**Out of scope:**
- MCP, plans, approvals (M2).
- Real robots (M3), MuJoCo (M4).
- Gripper actuation. In sim the gripper is only state (open/closed); it gets a real driver in M3.

## 4. Deliverables

```
crates/vision-proto/      proto/vision/v1/*.proto + tonic/prost codegen (build.rs)
crates/vision-core/       lib + bin `vision-core`
  src/arm/                ArmRuntime, control thread, backend trait, sim backend
  src/motion/             jog, movej, movel, home, stop, speed scaling
  src/station_guard.rs    collision checks over all arms
  src/api/                tonic services, sessions, leases, auth
  src/telemetry_pump.rs   decimated snapshots → vision-telemetry
crates/vision-console/    lib + bin `vision-console` (eframe + egui, embeds `re_viewer`)
config/cell.toml          example config (station, arms → sim, server, telemetry, safety)
docs/acceptance/M1-sim-console.md   manual checklist (megatron parity)
docs/reports/M1.md
```

## 5. Design

### 5.1 Process and threads (`vision-core`)

```
tokio runtime (multi-thread)
 ├ tonic gRPC server (Station, Control, Session services)
 ├ session/lease manager
 ├ telemetry pump (50 Hz) ──► vision-telemetry (Rerun gRPC sink + .rrd)
 └ station guard (collision over all arms, every tick batch)
per arm: OS thread "arm-<id>" (std::thread), fixed period (sim: 2 ms = 500 Hz, configurable)
   loop: read backend → deadman/heartbeat/watchdog → motion generator → station guard verdict
         → shield.check → backend.servo → publish snapshot (latest-value) → enqueue telemetry sample
```

**Handoff between async and control.** No locks are held across a tick, and nothing allocates in the loop: buffers are
preallocated; M3 adds a counting allocator to prove it.
- **STOP:** an `AtomicBool` per arm plus a global one. gRPC sets it directly and the control thread checks it every tick.
  **It is never queued.**
- **Discrete commands** (jog start, MoveJ, MoveL, home, set speed): a bounded SPSC queue (`rtrb`), capacity 8. A full
  queue returns `ResourceExhausted` to the client; nothing is silently dropped.
- **Jog heartbeat and axis updates:** a latest-value slot (`AtomicU64` timestamp plus a small `triple_buffer` for the
  axis/speed).
- **State out:** `arc_swap::ArcSwap<ArmSnapshot>` holds the latest state, and a `tokio::broadcast` carries events.
- **Telemetry:** a bounded queue to the pump. When it's full, the oldest samples are dropped, so the loop never blocks.

**Cross-arm collision.** Each arm thread publishes its *proposed* next joints to a shared latest-value table. The station
guard task, or the arm thread itself via a cheap read, checks the proposal against the other arms' *current* joints.
This is discrete checking at the control rate, as in megatron; swept checking comes later.

### 5.2 Backend trait (stable from here on)

```rust
pub trait ArmBackend: Send + 'static {
    fn kind(&self) -> BackendKind;                 // Sim | Twin | Rtde
    fn source(&self) -> Source;                    // Simulated | Measured
    fn period(&self) -> Duration;
    fn read(&mut self, now: Instant) -> Result<ArmState, BackendError>;   // q, qd, tcp, modes, ft?, gripper?
    fn servo(&mut self, target: &ServoTarget) -> Result<(), BackendError>; // reached only via Arm<Armed>
    fn stop(&mut self, profile: &StopProfile) -> Result<(), BackendError>;
}
```

**`SimBackend`:**
- Tracks the target subject to the velocity and acceleration caps.
- Optional first-order lag τ (default 0) to imitate servoJ tracking.
- Reports `Source::Simulated`. Deterministic given the inputs.
- The sim gripper state is open/closed/width.

### 5.3 Motion generators (`motion/`)

All motion is produced as joint targets at the control rate. Every target goes through the station guard and then the
shield.

**Cartesian jog** (megatron parity, plus rotations):
- Frames: `world` (station, the default, as in megatron), `base`, `tool`.
- Axes: X, Y, Z translation and Rx, Ry, Rz rotation.
- Speeds: 10, 25, 50 mm/s for translation (megatron's set) and 5, 10, 20 °/s for rotation.
- Each tick computes a twist (translation along the axis in the chosen frame, with orientation held for translation
  jogs), then `dq = dls_step(q, twist·dt, λ)`.
- The jog **stops** on any of these, with a reason: `|dq_i|/dt > max_joint_vel_i` (singularity), a joint limit, the
  workspace, or a *new* collision pair.
- This matches megatron's behaviour. megatron's "3° per 20 ms step" corresponds to 150°/s, above Vision's default
  60°/s cap, so Vision's rule is stricter. The difference goes in the report.
- **Joint jog:** ±°/s on a single joint.

**Deadman:**
- The console holds a client-streaming `Jog` RPC open for as long as the key or button is held, sending a heartbeat
  every 80 ms (megatron).
- The core stops the jog when there's no heartbeat for **250 ms**, when the stream closes or is cancelled, when the
  control lease is lost, or when a scheduling gap exceeds **100 ms** (megatron). It never catches up missed motion.

**MoveJ:**
- Time-synchronised trapezoidal profile: every joint starts and stops together; the slowest joint sets the duration.
- Uses the per-joint velocity and acceleration caps × the speed fraction.
- The **whole trajectory is preflighted** (shield + station guard) before the first target is sent.

**MoveL:**
- Straight line in Cartesian space with slerped orientation and a trapezoidal profile along the path, in 2 mm or 1°
  sample steps.
- IK uses `ik_nearest`, seeded by the previous sample.
- **Rejected before starting** if consecutive samples jump more than 5° on any joint (a branch flip or singularity), or
  if any sample fails the shield or guard. The refusal names the first failing sample (distance along the path, and why).

**Other commands:**
- **Home:** MoveJ to `ArmDef.home`.
- **Saved poses:** named joint sets per arm, stored in `runs/poses.toml`. Go-to is a MoveJ.
- **STOP:** `StopProfile`, the stopJ equivalent. "STOP all" sets the global flag. STOP wins over everything, including a
  queued command that arrives on the same tick.
- **Speed scaling:** a global 0–100% that multiplies every limit-derived speed. The default is 100% in sim.

### 5.4 Collision policy (station guard)

- Pairs already in contact when a motion starts are **listed, not blocking**. megatron's saved poses intersect because
  its recovered capsules are approximate. With Menagerie's proxies (decision 0004) the saved poses are collision-free
  (M0 step 18's benchmark asserts it), but the rule stays: a motion may start from any pose the arm is in.
- A motion that would **create a new pair** is refused at preflight (MoveJ/MoveL) or stopped (jog).
- Configurable per station: `collision_policy = "block_new" | "warn"`. The default is `block_new`. `warn` reproduces
  megatron exactly, for parity tests.
- Colliding pairs are published every tick to state and to Rerun (`world/collisions`).

### 5.5 gRPC API (`vision.v1`)

```proto
service Session {
  rpc Open(OpenRequest) returns (OpenReply);              // operator name, client kind → session_id
  rpc Heartbeat(stream SessionPing) returns (stream SessionPong); // liveness; lease renewal
  rpc AcquireLease(LeaseRequest) returns (LeaseReply);    // control lease per arm (exclusive), TTL 2 s, renewed by Heartbeat
  rpc ReleaseLease(LeaseRequest) returns (Empty);
}
service Station {
  rpc GetStation(Empty) returns (StationInfo);            // arms, models, frames, limits, workspace, home, equipment
  rpc WatchState(WatchRequest) returns (stream StationState); // latest-value, ≤ 60 Hz, per-arm snapshots + collisions
  rpc WatchEvents(WatchRequest) returns (stream Event);   // ordered, with seq; reconnect with since_seq
}
service Control {                                          // every call needs a lease on its arm, except Stop
  rpc Jog(stream JogInput) returns (JogResult);           // first msg: arm, frame, axis, dir, speed; then heartbeats
  rpc MoveJ(MoveJRequest) returns (MotionResult);         // returns when done/failed (server-streams progress optional)
  rpc MoveL(MoveLRequest) returns (MotionResult);
  rpc Home(ArmRef) returns (MotionResult);
  rpc Stop(StopRequest) returns (StopReply);              // arm or all; never needs a lease; never queued
  rpc SetSpeedScale(SpeedScale) returns (Empty);
  rpc SavePose(SavePoseRequest) returns (Empty);
  rpc ListPoses(ArmRef) returns (PoseList);
  rpc ResetSim(Empty) returns (Empty);                    // sim only: restore every arm to home
}
```

`ArmSnapshot` carries:
- `arm`, `backend`, `source`, `freshness_s`, `armed`;
- `motion` (idle, jogging, moving, stopping, fault) and `active_command_id`;
- `q`, `qd`, `tcp_world`, `tcp_base`, gripper;
- `speed_scale`, `last_intervention`, `message`.

Every value is SI. The console converts for display. The full messages are in `crates/vision-proto/proto/vision/v1/`
(M1 step 2). Calls carry the session in the `vision-session-id` metadata and, in LAN mode, the token in
`authorization: Bearer <token>`.

**Leases:** only one console controls a given arm at a time; everyone else observes. A lease expires 2 s after the last
heartbeat. STOP is always allowed, from any session, for any arm.

**Network:**
- The default bind is `127.0.0.1:7100`.
- LAN mode (`[server] bind = "0.0.0.0:7100"`) **requires** `tls = { cert, key }` and `token`.
  - The console pins the server certificate's fingerprint, trust on first use with confirmation, and sends the bearer token.
  - Without TLS and a token, the core refuses to bind beyond localhost.
- The Rerun stream follows the same rule. In LAN mode it binds the LAN interface for the viewer; Rerun's gRPC has no
  auth, which is documented.
  - **Spike:** tunnel it through the core (proxy) or rely on network isolation. Decision 0007.

### 5.6 Configuration (`config/cell.toml`)

```toml
[station]
file = "config/station.toml"
collision_policy = "block_new"

[[arms]]
id = "ur5e-3"
backend = "sim"            # sim | twin (M4) | rtde (M3)
rate_hz = 500
# per-arm safety overrides; can only tighten the station/model defaults
[arms.safety]
max_tcp_speed = 0.25

[server]
bind = "127.0.0.1:7100"
# tls = { cert = "…", key = "…" }   token_file = "…"   (both required for non-localhost)

[telemetry]
rerun_bind = "127.0.0.1"
rerun_port = 9876
rate_hz = 50
runs_dir = "runs"
```

### 5.7 Console (`vision-console`, egui)

**Stack:** `eframe` and `egui` through `re_viewer`'s re-exports (`re_viewer::external`), so exactly the versions
`re_viewer` 0.43.2 uses. The console builds on `vision-viewer` (decisions 0005 and 0006). The pattern is Rerun's
`extend_viewer_ui` example:
- The console's eframe app holds a `re_viewer::App`. Each frame it draws its own panels (top bar, station and arm
  panel, events) and gives the rest of the window to the viewer, which follows the core's Rerun stream
  (`rerun+http://<core>:9876/proxy`) with the Vision blueprint.
- All viewer calls sit in one module, `vision-viewer` (`ViewerApp<A: Around>`), so a Rerun upgrade touches one place.
- `tonic` runs on a **tokio runtime in a background thread**. Channels connect it to the UI; the tokio side calls
  `request_repaint` when new state arrives.
- The input → command logic (keys, focus, staleness → jog open/close, STOP) is plain Rust, separate from drawing, so it
  is tested without a window.

**Layout** (miercuri `ELECTRON_APP_PLAN.md`):
```
┌ VISION ─ core 127.0.0.1:7100 ● 4 ms ─ session: serban (lease: ur5e-3) ─ speed [■■■■■■□□ 75%] ─ [ STOP ALL ] ┐
├ STATION ──────────────────────────────────────┬ VIEWER (Rerun, Vision blueprint) ───────────────────────────────┤
│ ● ur5e-4 idle  ● ur5e-3 jogging  ● ur10e idle │                                                                │
├ ARM ur5e-3 · SIM · simulated · fresh 2 ms ────┤   3D: the station and 5 arms (simulated solid, commanded       │
│ Joints (deg)  J1 …  [limit bars]              │   ghost), collisions in red, TCP trails                        │
│ TCP (mm/deg)  frame [world ▾]  x y z rx ry rz │                                                                │
│ Jog  frame [world ▾]  speed (10)(25)(50)      │   plots: q simulated vs commanded                              │
│   [X−][X+] [Y−][Y+] [Z−][Z+] [Rx…] joint jog  │                                                                │
│ MoveJ [j1 … j6] [Go]  MoveL [x … rz] [Go]     │                                                                │
│ [Home]  Saved poses [list] [Go] [Save as…]    │                                                                │
│ Collisions  ur5e-3/link4 ↔ Conveyor #3 (pre)  │                                                                │
├───────────────────────────────────────────────┴────────────────────────────────────────────────────────────────┤
│ Events: 12:04:01 ur5e-3 jog +X 25 mm/s · 12:04:02 stopped (released) · 12:04:09 MoveL refused: sample 41 mm …   │
└────────────────────────────────────────────────────────────────────────────────────────────────────────────────┘
```
STOP ALL and the arm controls are Vision's own panels, outside the viewer's layout, so changing the viewer's layout can
never hide them.

**Keyboard** (megatron):
- ←/→ = X−/X+, ↓/↑ = Y−/Y+, PageDown/PageUp = Z−/Z+, **Esc = STOP ALL**.
- A held key is the deadman.
- Key repeat is ignored, and key events are ignored while a text field has focus.
- **Jog keys are taken out of egui's input before the viewer runs each frame**, so the viewer's own shortcuts never
  see them.
- **Releasing a key, the window losing focus, or the window being minimised releases the jog.**
  - Verified in the console spike (decision 0006): key-up and focus loss are reported. **Minimising isn't reported on
    macOS** (egui-winit 0.37); there it takes the focus away, and the frame-loop stall below also ends the jog.

**Heartbeats follow the frame loop** (the console and the viewer share one process):
- While a jog key is held, the console asks for a new frame at least every 40 ms.
- A heartbeat is sent every 80 ms, but only if a frame saw the key held within the last 80 ms.
- So if anything freezes the frame loop (the viewer included), the heartbeats stop and the core ends the jog within
  250 ms. STOP and the watchdog live in the core, not in the console.

**Badges:** every arm shows backend, source, freshness and armed state. An **unknown or stale** state greys out the
motion controls.

**Units:** mm and ° are displayed; SI is sent.

## 6. Work breakdown

| # | Task | Done when |
|---|---|---|
| 1 | **Console spike** (1–2 days): an eframe app embedding `re_viewer::App` and following a core's Rerun stream with the Vision blueprint; key down/up, focus loss, minimise; jog keys taken before the viewer's shortcuts; the tokio bridge; `egui_kittest` harness | decision 0006: API facts confirmed or workarounds listed |
| 2 | `vision-proto` with the services above; codegen; JSON-schema-free (gRPC only). tonic 0.14.9 and prost 0.14.6, the versions Rerun already uses; codegen without `protoc`, which isn't installed (planned: `protox`, pure Rust; step 2 confirms) | compiles; proto lint (`buf` optional) |
| 3 | `ArmBackend` + `SimBackend` + `ArmRuntime` thread + handoff primitives | unit tests: tracking, caps, determinism |
| 4 | Motion: jog (Cartesian + joint), deadman, MoveJ, MoveL, home, STOP, speed scale | unit + property tests (§7) |
| 5 | Station guard + collision policy | new-pair blocking tests; `warn` parity mode |
| 6 | API: sessions, leases, auth (localhost / LAN with TLS + token), services | integration tests (§7) |
| 7 | Telemetry pump: simulated + commanded ghost + collisions + events | `.rrd` contains the expected entities during a scripted session |
| 8 | Console: layout, station list, arm panel, jog pad + keyboard, move forms, poses, events, STOP, embedded viewer | console tests (§7) + manual checklist rows pass |
| 9 | Jog parity vs megatron fixtures (core in `warn` mode) | §8 numbers met |
| 10 | Latency measurements: STOP, jog start/stop, round trip, loop period histogram | numbers in `M1.md` |
| 11 | LAN check from a second machine; Rerun exposure decision 0007 | checklist rows pass |

## 7. Tests

**Unit and property tests:**
- Trapezoid profiles never exceed the caps, start and end at rest, and their duration is minimal for the slowest joint.
- MoveL samples stay on the line (≤ 0.1 mm off) and orientation follows the slerp.
- Jog integrates the exact distance (speed × time) to within one tick.
- STOP from any state reaches zero velocity within the `StopProfile` bound.
- Heartbeat, gap and lease timers are tested with an injected clock.

**Differential test (megatron jog fixtures, `collision_policy = "warn"`):**
- Each fixture's command and elapsed sequence is replayed through `ArmRuntime` driven by fixture time (the sim backend
  accepts injected time).
- Assert that per-tick TCP positions agree within 0.1 mm while both continue. Stop-decision differences come from
  Vision's stricter speed rule and are listed in the report.

**Integration tests** (core in process + tonic client):
1. Opening a jog stream and dropping it stops within ≤ 1 tick plus decel time.
2. Pausing heartbeats for 300 ms stops the jog with reason "heartbeat lost".
3. STOP during MoveL: the decel starts on the next tick, and no queued command runs afterwards.
4. Two clients: B cannot move A's arm, but B *can* STOP it. When A's lease expires, B can acquire it.
5. A MoveL through an equipment box is refused with the sample index. A MoveJ into another arm is refused.
6. A non-localhost bind without TLS or a token is refused at startup.

**Console tests** (the input → command logic directly, and the panels with `egui_kittest`, without the embedded viewer):
- Key down sends a jog-stream open; key up, focus loss and minimising close it.
- Esc sends Stop(all).
- Controls are disabled when the snapshot is stale.
- A frozen frame loop (no frames for 300 ms with the key held) stops the heartbeats.
- Jog keys never reach the viewer's input.

**Manual:** `docs/acceptance/M1-sim-console.md` (§8).

## 8. Gate

**megatron parity** (from megatron's implementation report and README):
- [ ] All 5 arms are selected and jogged independently, along station X, Y and Z, on both UR5e and UR10e models.
- [ ] Holding +X for ≈0.9 s at 25 mm/s moves the flange ≈22 mm with the other coordinates fixed (measured from `.rrd`),
      and release stops it.
- [ ] Losing focus, hiding the window, changing arm or speed, or a pointer cancel all stop the jog.
- [ ] A heartbeat loss over 250 ms stops the jog; so does a scheduling gap over 100 ms (tested with an injected stall).
- [ ] Unreachable or discontinuous IK stops the jog with a message; a fresh press is required to resume.
- [ ] Collisions are listed and highlighted in the console's 3D view, and resetting restores every arm.

**Vision additions:**
- [ ] MoveJ, MoveL, home and saved poses work. Refusals name the failing sample and the reason.
- [ ] **STOP latency is measured:** gRPC receipt to the first decelerating target, p50/p99 over 1000 trials, in `M1.md`.
      The target is ≤ 1 control period plus 1 ms on localhost.
- [ ] Jog parity numbers versus the fixtures are in `M1.md`.
- [ ] **The console works from a second machine on the LAN**, with TLS and a token, including STOP and jog with the
      deadman. The round-trip time is recorded.
- [ ] Decisions 0006 (console spike: embedding and input facts) and 0007 (Rerun exposure on the LAN) are written.

## 9. Risks and spikes

| Risk | Timebox | Fallback |
|---|---|---|
| Embedding `re_viewer` (not a stable API) | 2 days at the start | exact Rerun pin; every viewer call in one module; if blocked, the console beside the standalone `vision-viewer` in a second window (decision 0002) |
| egui key-up, focus or minimise not reported as needed | in the console spike | release the jog on whichever of these egui does report, and list each gap and its workaround in decision 0006 |
| The viewer's shortcuts fight the jog keys | in the console spike | take jog keys out of the input before the viewer runs; otherwise remap the jog keys |
| One process: a viewer stall stalls the controls | n/a | heartbeats follow the frame loop, so a stall stops the jog within 250 ms (tested); STOP and the watchdog live in the core |
| tokio ↔ egui frame loop | in the console spike | dedicated tokio thread + channels + `request_repaint` (planned) |
| macOS scheduler jitter at 500 Hz in sim | n/a | sim rate configurable (125 Hz); real timing work is M3 |
| Rerun gRPC has no auth on the LAN | 0.5 day | bind localhost only and view on the core machine; or an SSH tunnel |

## 10. Open questions

- Will remote operators connect over a trusted lab LAN only, or does access need to go beyond it (VPN)? That decides
  how far LAN mode needs to go. Still open on 2026-12-08, with no second machine yet; step 11 needs one.

## 11. Reused from v1

| v1 path | Use |
|---|---|
| `megatron/megatron/src/simulation/engine.ts` | jog semantics: target integration, 250 ms heartbeat, 100 ms gap, stop messages |
| `megatron/megatron/src/components/useJogControls.ts` | key map, 80 ms heartbeat, release on blur, pointer cancel or visibility, ignore repeat and text fields |
| `megatron/megatron/README.md` (Controls) | speeds 10/25/50 mm/s, behaviour descriptions |
| `megatron/megatron/.agent/implementation-report.md` | parity checks (≈22 mm in 0.9 s) |
| `miercuri/ELECTRON_APP_PLAN.md` | console layout; actual vs target vs planned layers; persistent STOP |
| `ai-ur5/docs/RUST_ROADMAP.md` §4 | dedicated control thread, latest-value handoff, no allocation in the loop |
