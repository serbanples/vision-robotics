# M3 Real UR5e over RTDE

## 1. Goal and demo

Connect `vision-core` to a real UR5e through Vision's own **`vision-rtde`** crate, with the 500 Hz control loop and the
type-state shield. Prove it first against **URSim**, then bring up the real arm in stages:
monitoring → shadow → 10% speed → live, using a written acceptance checklist.

**Demo:**
1. The console shows the real arm **measured** (green "MEASURED · fresh 2 ms") beside the simulated station arms.
2. The operator arms it (the console requires deliberate confirmation) and jogs and moves it at 10% speed.
3. STOP, and killing `vision-core`, both stop the arm. The watchdog response is measured.

## 2. Prerequisites

### Hardware and site (open questions 1–4 in [README](README.md))
- **UR5e** e-Series controller. Record the PolyScope version and serial. URSim should match the major.minor; the local
  image is 5.24.0.
- **Network:** a dedicated wired link between the controller and the robot PC, with static IPs. Ports reachable:
  29999 (dashboard), 30001/30002 (primary/secondary), 30004 (RTDE), and the gripper port.
- **Controller settings:**
  - **Remote Control** enabled. Script upload and dashboard `play` need it on e-Series. RTDE read-only works in Local mode.
  - The **safety configuration** is reviewed and its checksum recorded. Vision's limits must sit *inside* the controller's.
  - The tool's TCP and payload are configured.
- **Gripper:** confirm the type (open question 1).
  - **Robotiq 2F-85** with its URCap: ASCII socket on port 63352.
  - **OnRobot RG2/RG6:** Compute Box Modbus TCP, or the URCap's script functions.
  - This milestone implements **one** driver: whichever is on the arm.
- **Robot PC** (open question 2):
  - Linux recommended (Ubuntu 24.04; PREEMPT_RT kernel: mainline 6.12+ or Ubuntu's real-time kernel).
  - macOS works for development, with the measured jitter documented.
- **People and procedure:** an operator trained on the pendant and the E-stop; the lab's procedure for first motion; the
  E-stop within reach; a clear area for first motion.

### Software
- M1 (console, core, shield). M2 is needed only before *agents* touch the real arm.
- Docker with `universalrobots/ursim_e-series:5.24.0` (already pulled). **URSim is amd64-only.** On the M1 it runs under
  emulation, so **timing tests (watchdog, jitter) must run on an x86 machine or the robot PC.** On the M1, only the
  functional tests count.

## 3. Scope

**In scope:**
- `vision-rtde`: RTDE client, dashboard client, primary-interface reader (version and kinematics info), the Vision servo
  URScript, and the register protocol.
- `RtdeBackend` for core. The arming flow. TCP and payload verification. The gripper driver (one type).
- Measured telemetry and freshness. Shadow mode.
- The 500 Hz loop discipline: no allocation, jitter histogram, real-time priority on Linux.
- URSim system tests. Fuzzing. The hardware acceptance checklist.

**Out of scope:**
- Force mode and compliance (M7, peg-in-hole and handshake).
- Two-arm sync (M7).
- Running skills on hardware (M5).
- Agent actions on hardware without M2's approvals.

## 4. Deliverables

```
crates/vision-rtde/
  src/rtde/        codec (packages, recipes, types), client (handshake, start/pause, data loop), recipes.rs
  src/dashboard.rs line protocol client with hard timeouts
  src/primary.rs   reader for version + KinematicsInfo (calibrated DH) sub-packages (read-only)
  src/script/      vision_servo.script.tmpl (URScript), register map, handshake
  src/gripper/     robotiq.rs | onrobot.rs (whichever is installed)
  fuzz/            cargo-fuzz targets: rtde_package, recipe_reply, dashboard_reply, primary_package
crates/vision-core/src/arm/rtde_backend.rs   ArmBackend impl + arming flow + shadow mode
xtask: ursim-up / ursim-down / ursim-test
docs/decisions/00xx-rtde-build-vs-buy.md
docs/acceptance/M3-ur5e.md       hardware checklist (filled per run)
docs/reports/M3.md
```

## 5. Design

### 5.1 Build vs buy (decide first; half a day)

| Option | Notes |
|---|---|
| **Own client (planned)** | full control of hot-path allocation, type-state, fuzzing and error semantics; RTDE is documented and small |
| `ur-driver` 0.1.0 | pure-Rust port of UR's client library; **21 downloads**, sparse docs; worth reading as a reference |
| C++ `ur_rtde` via FFI | proven semantics, used by `python_urtde`; adds a C++ build and `unsafe` |

The decision record compares API fit, maturity and test strategy. The expected answer is **own client, with
`ur-driver` and UR's client library as references**.

### 5.2 RTDE client (port 30004, protocol v2)

Verify every byte-level detail against UR's RTDE guide for the controller's version; the URSim tests make that concrete.

**Framing:** `u16 size (incl. 3-byte header), u8 type`, big-endian. Package types:

| Type | Name | Direction |
|---|---|---|
| `V` | REQUEST_PROTOCOL_VERSION | out/in |
| `v` | GET_URCONTROL_VERSION | out/in |
| `O` | CONTROL_PACKAGE_SETUP_OUTPUTS | out (`f64` frequency + names) / in (recipe id + types) |
| `I` | CONTROL_PACKAGE_SETUP_INPUTS | out / in |
| `S`, `P` | START, PAUSE | out/in |
| `U` | DATA_PACKAGE | both |
| `M` | TEXT_MESSAGE | in |

- Types: BOOL, UINT8, UINT32, UINT64, INT32, DOUBLE, VECTOR3D, VECTOR6D, VECTOR6INT32, VECTOR6UINT32.
- A recipe reply of `NOT_FOUND` or `IN_USE` is a hard error naming the variable. For `IN_USE`, the message suggests which
  URCap or fieldbus likely owns the register.

**Output recipe (500 Hz):** `timestamp`, `actual_q`, `actual_qd`, `target_q`, `actual_TCP_pose`, `actual_TCP_speed`,
`actual_TCP_force`, `ft_raw_wrench`, `tcp_offset`, `payload`, `robot_mode`, `safety_mode`, `safety_status_bits`,
`runtime_state`, `speed_scaling`, `target_speed_fraction`, plus the script's `output_int_register_{state}` and
`output_int_register_{ack_seq}`. Confirm each name exists on the controller version; the client degrades gracefully if
an optional one is missing.

**Input recipe:** `input_int_register_{cmd}`, `input_int_register_{seq}`, `input_int_register_{heartbeat}`,
`input_double_register_{q0..q5}`, `input_double_register_{servo_t, lookahead, gain}`, `speed_slider_mask`,
`speed_slider_fraction`.

**Registers:**
- **Lower range (0–23) by default.** It's configurable. The upper range (24–47) is a fallback only; `python_urtde` found
  that leftover scripts on the upper range make later connections hang.
- The register map is one struct, shared by the client and the script template, so they can't drift.

**Hot path:**
- Decoding writes into a preallocated `RtdeState` struct, with no allocation.
- The socket uses `TCP_NODELAY` and a 50 ms read timeout. A missed packet doesn't block the loop; the state's age just
  grows.
- **Never panic.** All parsing returns `Result`, and the crate denies `unwrap` and `expect`.

### 5.3 The Vision servo script (URScript, uploaded on arming)

`vision_servo.script.tmpl` is rendered with the register map and Vision's limits.

```
# sketch: the real file is versioned and reviewed; see the URScript manual for exact signatures
rtde_set_watchdog("input_int_register_<hb>", <min_hz>, "stop")   # Vision dead → controller stops the script
write_output_integer_register(<state>, READY)
while True:
  cmd = read_input_integer_register(<cmd>)
  if cmd == SERVO:   servoj([q0..q5], 0, 0, <t=0.002>, <lookahead>, <gain>)
  elif cmd == STOP:  stopj(<decel>)   ; write state STOPPED
  elif cmd == IDLE:  sync()
  write_output_integer_register(<ack_seq>, read_input_integer_register(<seq>))
end
```

- **Watchdog:**
  - The RTDE watchdog stops the script if Vision's heartbeat register isn't updated (`min_hz` e.g. 100 Hz → 10 ms).
  - Vision's own watchdog (no fresh target for 100 ms) runs a decel stop from Vision's side as well.
  - **Gate:** the arm stops within 150 ms of the Vision process dying.
- **STOP** is checked every cycle (2 ms) and never waits behind a servo target.
- **Upload** goes through the secondary interface (30002). Before uploading, Vision runs the stale-script check through
  the dashboard (§5.4).
- **Disarm order:** command STOP → wait for STOPPED → stop the script → disconnect. Never just close the socket
  (`python_urtde` `Robot.close`).

### 5.4 Dashboard (29999) and primary interface (30001)

**Dashboard:**
- A line protocol. Every call has a **hard timeout** (connect 2 s, reply 1 s).
- Read the banner once. Never block the control thread: the dashboard runs on the async side.
- Used for: `PolyscopeVersion`, `get serial number`, `get robot model`, `robotmode`, `safetystatus`, `programState`,
  `running`, `is in remote control`, `stop`, `unlock protective stop`, `close safety popup`. Power on and brake release
  are **operator-only** buttons.
- **Stale-script cleanup** (from `python_urtde` `clear_stale_control_script`): if `running` is true while `programState`
  is STOPPED, it's an orphaned script. Stop it and log that it was found.

**Primary interface (read-only):**
- Version message.
- **KinematicsInfo:** the per-robot **calibrated** DH (θ, a, d, α deltas plus checksum).
- Vision uses the calibrated DH for this arm's `ur-kinematics` model when present. This needs a small extension to
  ur-kinematics for full DH with α/θ offsets.
- **Target:** Vision's FK of `actual_q` agrees with `actual_TCP_pose` to **≤ 0.5 mm** with calibration, versus about
  ≤ 5 mm with nominal DH. Both numbers are measured and reported.

### 5.5 Connection type-state and arming

```
Arm<Disconnected> --connect(monitor)--> Arm<Monitoring>   (RTDE outputs only; no script; safe in Local mode)
Arm<Monitoring>  --arm(ArmToken)-----> Arm<Armed>         (script uploaded, handshake READY, watchdog active)
Arm<Armed>       --disarm()----------> Arm<Monitoring>    (STOP → STOPPED → stop script)
any              --fault------------> Arm<Monitoring> or Disconnected (never auto-re-arm)
```

**Arming preconditions.** All are checked by core; each failure is shown as a sentence.
- Operator session holds the lease and confirms in a dialog that names the arm and its IP, with a 2 s hold-to-arm.
- `robot_mode == RUNNING`, `safety_mode == NORMAL`, and the controller is in Remote Control.
- RTDE state fresh (< 20 ms) for the last 2 s.
- TCP and payload verified this session (§5.6).
- The stale-script check is clean.
- The controller's safety checksum matches `cell.toml`, if it's readable; otherwise operator confirmation that it wasn't
  checked.
- `speed_slider_fraction` is set to the bring-up cap (10%).

**Never** connect or arm automatically on startup, and **never** re-arm after a crash or reconnect (Crazyflie PROTOCOL).

### 5.6 TCP and payload verification

`python_urtde/common/safety.py::verify_tcp` showed that `setTcp` can be silently lost: every Z is then wrong by the tool
length. On arm:
1. Read `tcp_offset` and `payload` from RTDE and compare them with `cell.toml` (≤ 1 mm / 0.1°; ≤ 0.05 kg).
2. Compare FK(`actual_q`) × tool with `actual_TCP_pose`, within the §5.4 tolerance.

A mismatch blocks arming, and the message says which value differs and by how much.

### 5.7 Control loop (real-time discipline)

- A dedicated thread per real arm, woken by the **incoming RTDE packet** (500 Hz), not a sleep timer.
- On Linux: `SCHED_FIFO` priority 80 (needs `CAP_SYS_NICE` or rtprio limits), CPU affinity, and `mlockall` where
  allowed. Every step that fails falls back with a warning.
- **No allocation in the loop:** proven by a counting global allocator in a test that runs 10k ticks against a fake
  RTDE peer. `ur-kinematics` already has its own zero-allocation test from M0.
- **Jitter:** a `hdrhistogram` of the packet-to-command latency and of the loop period, logged to Rerun
  (`plots/{arm}/loop_period_us`) and reported as p50/p99/p99.9/max. Measured idle and under telemetry load.

### 5.8 Measured telemetry, freshness, shadow mode

- **Snapshots** from `RtdeBackend` are `Source::Measured` with `freshness_ms` = the age of the last RTDE packet.
  - Over 20 ms: motion commands are disabled.
  - Over 100 ms: Vision's watchdog stop runs.
  - The console badge turns amber or red.
- **Shadow mode** (`Arm<Monitoring>`):
  - The core runs the full motion and shield pipeline on the measured state and logs what it *would* send as
    `commanded` (a ghost arm), without sending anything.
  - Used for bring-up, and in M5 for validating skills.
- **The real arm in Rerun:** `world/arms/<arm>/measured/…` (solid) and `…/commanded/…` (ghost). Plots show measured vs
  target q. `events/<arm>` carries robot and safety mode changes.

### 5.9 Gripper (whichever is installed)

**Robotiq 2F-85 (URCap socket 63352, ASCII):**
- `SET ACT 1` (activate), `SET GTO 1`, `SET POS <0–255>`, `SET SPE <0–255>`, `SET FOR <0–255>`, `GET POS`, `GET OBJ`
  (object detected), `GET STA`.
- Runs on the async side with timeouts. Width ↔ position calibration is per gripper.

**OnRobot RG2/RG6:** via the Compute Box's Modbus TCP (register map from OnRobot's documentation for the installed
firmware), or via the URCap's URScript functions called from Vision's script. Choose after seeing the installation.

**Either way:** commands go through the same `Step::Gripper`. The gripper state is measured when the device reports it
(`Estimated` when it's inferred).

### 5.10 URSim harness

- `cargo xtask ursim-up`: `docker run` of `universalrobots/ursim_e-series:5.24.0` (`ROBOT_MODEL=UR5`), ports
  29999/30001–30004 and the web VNC on 6080. Then power on, brake release and remote control (dashboard, plus one manual
  web-VNC step if the image needs it; document it).
- `cargo xtask ursim-test` runs the `#[ignore]`d system tests with `VISION_URSIM=127.0.0.1`.

## 6. Work breakdown

| # | Task | Done when |
|---|---|---|
| 1 | Build-vs-buy decision | record written |
| 2 | RTDE codec + recipes + client; fake RTDE peer for tests | unit + fuzz targets run 10 min clean |
| 3 | Dashboard client (+ stale-script cleanup) + primary reader (version, KinematicsInfo) | URSim: reads version, mode, calibration |
| 4 | Servo script template + register map + handshake; disarm order | URSim: script READY, servo tracks a sine, STOP works |
| 5 | `RtdeBackend` + type-state arming flow + preconditions + console arming dialog | every precondition failure tested with a message |
| 6 | TCP/payload verification; calibrated-DH support in ur-kinematics | FK vs `actual_TCP_pose` numbers recorded (URSim, then real) |
| 7 | Loop discipline: packet-driven thread, RT priority (Linux), counting allocator, histograms | no-alloc test green; histograms in Rerun |
| 8 | Measured telemetry + freshness gating + shadow mode | stale-injection tests; shadow ghost visible |
| 9 | Gripper driver (installed type) | open/close/width at 10% speed on hardware |
| 10 | URSim system tests (functional on Mac; **timing on x86**) | §7 list green |
| 11 | Hardware acceptance run(s) | `docs/acceptance/M3-ur5e.md` filled and signed |
| 12 | Report | `M3.md` with all numbers |

## 7. Tests

**Unit and fuzz:**
- codec round trips for every type;
- recipe negotiation including `NOT_FOUND` and `IN_USE`;
- truncated and oversized packets give errors, not panics;
- dashboard replies with junk or no banner;
- `cargo fuzz` on all four parsers (≥ 10 min each in `xtask fuzz`; corpus committed).

**Fake-peer integration:** a scripted RTDE server in tests that drops packets, delays them, and sends malformed frames.
Check the backend's freshness, watchdog and error paths, and the **no-allocation** tick.

**URSim system tests:**
1. Handshake, and 500 Hz output (count packets per second; **on x86 only**).
2. Servo tracking of a 0.2 rad, 0.5 Hz sine on each joint: tracking error reported.
3. STOP while moving: time to `actual_qd` ≈ 0.
4. **Watchdog:** `kill -9` vision-core while servoing. A second, read-only RTDE monitor measures the time until
   `actual_qd` ≈ 0. **Target < 150 ms. Measured on x86.**
5. Stale script: leave a script running, reconnect, and confirm the cleanup is detected and logged.
6. Recipe `IN_USE`: occupy a register from a second client; the error names it.
7. Disarm order leaves no running program.

**Hardware:** see §8 and the checklist.

## 8. Gate

**URSim (x86 for timing):**
- [ ] URSim tracks servo targets (tracking error reported).
- [ ] **Watchdog stop < 150 ms** after `kill -9`, measured.
- [ ] STOP latency measured.
- [ ] Parsers fuzzed ≥ 10 min each with no crashes.
- [ ] **500 Hz loop jitter histogram (p50/p99/p99.9/max)** in the README, idle and under logging load. A counting
      allocator proves there's no allocation in the loop.

**Real UR5e** (`docs/acceptance/M3-ur5e.md`; the actual results are recorded, not just ticked):
- [ ] **Monitoring:** connected in Local mode; telemetry fresh; FK vs `actual_TCP_pose` within tolerance; no motion possible.
- [ ] **Shadow:** ghost commands plausible for jog and MoveL; nothing sent.
- [ ] **Arming:** every precondition blocks when violated (tested one at a time: Local mode, wrong TCP, stale data,
      protective stop).
- [ ] **10% speed:** jog each axis, MoveJ and MoveL small (≤ 100 mm), home, gripper open and close.
- [ ] **STOP** (console button, Esc, a remote console) stops the arm, and the latency is measured.
- [ ] **Vision dies:** `kill -9` stops the arm, and the measured time is recorded.
- [ ] **Network loss:** cable pulled at low speed stops the arm, with the time recorded. Performed with the lab's procedure.
- [ ] Remote console on the LAN: jog with the deadman, and STOP.
- [ ] Protective-stop recovery path documented and exercised (the operator unlocks; Vision does not auto-recover).

## 9. Risks and spikes

| Risk | Timebox | Fallback |
|---|---|---|
| URSim under emulation on the M1 | n/a | timing tests on x86 or the robot PC; functional tests on the Mac |
| Register range conflicts (URCaps, fieldbus) | n/a | configurable map; clear `IN_USE` message; upper range as an explicit choice |
| `KinematicsInfo` parsing per controller version | 1 day | nominal DH with a 5 mm tolerance; report it |
| No Linux robot PC | n/a | macOS with the jitter documented; arm only at ≤ 10% until a Linux PC exists |
| Unknown gripper | n/a | arm without a gripper first; gripper after confirmation |

## 10. Open questions

1–4 from [README](README.md). Also: is a second person required to be present for first motion? Follow the lab's rules.

## 11. Reused from v1

| v1 path | Use |
|---|---|
| `megatron/python_urtde/common/robot_io.py` | stale-script fingerprint and cleanup; constructor timeout; default vs upper register range; close order; thread-safety lesson (one owner) |
| `megatron/python_urtde/common/safety.py` | `verify_tcp`; preflight before motion; `safe_blend_radius` (if blended paths are added); refusal wording |
| `megatron/python_urtde/common/mock_robot.py` | behaviours worth mirroring in the fake peer |
| `megatron/megatron/modules/crazyflie/docs/HARDWARE_ACCEPTANCE.md` | checklist format: record environment, and never tick boxes from mocks |
| `ai-ur5/docs/RUST_ROADMAP.md` §2–4 | build-vs-buy, fuzzing, type-state, loop discipline, jitter histogram |
| `miercuri/PYTHON_FREE_OPTIONS.md` | the behaviours that must survive replacing `ur_rtde`: preemptive stop, TCP readback, recovery |
