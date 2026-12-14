# M2 MCP direct mode and plan approvals (sim)

## 1. Goal and demo

`vision-core` serves an **MCP server**, so Claude (Claude Code, Claude Desktop, and later Vision's own Mind) can see and
move the station through the same shield as the operator. Building it adds the machinery every later milestone relies on:
**plans, rehearsal, hashing, approval, step revalidation, and an audit log.**

**Demo:**
1. Run `claude mcp add --transport http vision http://127.0.0.1:7300/mcp --header "Authorization: Bearer <token>"`.
2. In Claude Code, ask: "move ur5e-3's tool 50 mm up, then over the conveyor's left end, then home". The sim station
   does it, and you watch in the viewer.
3. Flip one arm to `treat_as_real = true`. Now Claude's motion calls return "pending approval", ghosts appear in the
   viewer, and nothing moves until you approve in the console.

## 2. Prerequisites

- M1 done: core, sim backend, gRPC, console, telemetry.
- Claude Code installed (it already is), to drive the demo.
- No hardware.

## 3. Scope

**In scope:**
- MCP server (rmcp 3.12.x, streamable HTTP).
- Tool registry: one definition, reused by the Mind in M6.
- Plan model, canonical hashing, kinematic rehearsal, approval lifecycle, invalidation, step-by-step execution with
  revalidation.
- Console approvals panel. Audit log.

**Out of scope:**
- Physics rehearsal (M4 upgrades the rehearsal backend).
- Skills as plan steps (M5).
- Vision's own Claude loop (M6).
- Real arms (M3). The real-arm policy is proven here with `treat_as_real`.

## 4. Deliverables

```
crates/vision-core/src/plans/      Plan, Step, canonical encoding, hash, lifecycle, executor
crates/vision-core/src/rehearsal/  RehearsalBackend trait; KinematicRehearsal (clones sim/station state)
crates/vision-core/src/tools/      ToolRegistry: name, description, input/output schema (schemars), handler, PhysicalEffect flag
crates/vision-core/src/mcp/        rmcp server adapter over ToolRegistry, auth, client identity
crates/vision-core/src/audit.rs    append-only JSONL audit log
crates/vision-proto/               + Plans service (List/Get/Approve/Reject/Execute/Abort/WatchPlans)
crates/vision-console/             + Approvals panel
docs/reference/mcp-tools.md        generated from the registry (names, schemas, descriptions)
docs/reports/M2.md
```

## 5. Design

### 5.1 Autonomy policy (from the user's decision)

| Backend | Who may move it | How |
|---|---|---|
| `sim`, `twin` | operator, MCP clients, Mind | directly, one action at a time; rehearsal optional but logged |
| `rtde` **or** any arm with `treat_as_real = true` | operator directly (console, with lease and deadman); **agents only through approved plans** | agent motion → plan → rehearsal → operator approves the exact hash → execution with per-step revalidation |
| any | anyone | **STOP is always allowed and never needs approval** |

### 5.2 Plan model

```rust
pub struct Plan {
    pub id: PlanId,                       // UUIDv7
    pub revision: u32,                    // editing creates a new revision (new hash)
    pub author: Author,                   // Operator(name) | McpClient{name, session} | Mind{conversation}
    pub arms: Vec<ArmId>,
    pub steps: Vec<Step>,
    pub rationale: String,                // shown to the operator
    pub assumptions: Vec<String>,         // e.g. "conveyor is empty"
}
pub enum Step {
    MoveJ { arm, joints: Joints, speed_frac: f64 },
    MoveL { arm, target: Pose, frame: Frame, speed: f64 },
    MoveRelative { arm, delta: Pose, frame: Frame, speed: f64 },
    Home { arm },
    Gripper { arm, command: GripperCommand },
    Wait { seconds: f64 },
    // M5: Skill { arm, skill, version, params }
}
```

**Canonical hash:**
- serde → canonical JSON with sorted keys, no whitespace, and floats printed by `ryu` shortest round-trip, so the bytes
  are the same everywhere.
- `plan_hash = sha256(canonical(plan without id/author))`.
- `context_hash = sha256(station_config_hash ‖ cell_config_hash ‖ calibration_hash ‖ tool_defs_hash)`.
- An approval binds `(plan_hash, context_hash, rehearsal_report_hash)`.

### 5.3 Rehearsal

```rust
pub trait RehearsalBackend { fn rehearse(&self, plan: &Plan, start: &StationSnapshot) -> RehearsalReport; }
```

**`KinematicRehearsal` (M2):**
- Clones the station state into a private sim: the arms' current joints, **from measured state when the arm is real**.
- Runs every step through the **same** motion generators, station guard and shield, faster than real time.
- There are no dynamics. M4's `PhysicsRehearsal` replaces it and adds contacts and forces.

**`RehearsalReport`:**
- `{ plan_hash, start_snapshot_hash, outcome: Ok | Failed{step, reason} }`;
- per step: `{ duration, end_joints, end_tcp, interventions[], new_collision_pairs[], min_clearance_m }`;
- `total_duration`.

Rehearsals are logged to Rerun under `plans/{plan_id}/r{revision}/…` as ghost arms and TCP paths, on their own
timeline `rehearsal_time`, so they never mix with live data.

### 5.4 Lifecycle and invalidation

```
Draft → Rehearsing → Rehearsed(ok|failed) → PendingApproval → Approved → Executing(step k) → Done
                                     ↘ Rejected        ↘ Expired / Invalidated        ↘ Aborted(reason)
```

**Approval:**
- Only an **operator session in the console** can approve or reject. No MCP or Mind tool can.
- An approval expires after **5 minutes** if execution hasn't started (configurable).
- Approve and Execute are separate buttons. Execute requires holding the arm's control lease.

**Invalidation:** the approval is voided and execution stops at the current step boundary, or immediately via
STOP-profile if mid-motion, when:
- the plan or the `context_hash` changes;
- the arm's lease is lost;
- the measured start of step k deviates from the rehearsed end of step k−1 by more than **0.5° on any joint** or **5 mm
  TCP** (configurable);
- freshness goes stale; a shield `Reject` happens during execution; a new collision pair appears; the operator presses STOP.

**Revalidation per step:** right before step k, its motion is re-preflighted from the **current** state, not the
rehearsed state.

### 5.5 Tool registry and MCP

**One registry; two transports:** MCP (now) and the Mind (M6). Each tool declares:
- `name`, `description` (written for a model: units, frames, what happens, what refusal looks like);
- `input_schema` (schemars; `additionalProperties: false`; every field required or given a default; units in field
  names), `output_schema`;
- `effect: ReadOnly | Physical`, and `handler`.

**Tools (M2):**

| Tool | Effect | Input (units in names) | Returns |
|---|---|---|---|
| `get_station` | read | none | arms (id, model, backend, `treat_as_real`), frames explained, home poses, joint limits (deg), workspace boxes (mm), equipment list |
| `get_state` | read | `arm?` | per arm: `joints_deg`, `tcp_position_mm`, `tcp_rotation_deg` (rpy) in world and base, source, `freshness_ms`, motion state, collisions, last 5 events |
| `check_reachability` | read | `arm, position_mm, orientation, frame` | IK solutions found, nearest `joints_deg`, shield verdict and reason, collisions at that pose |
| `move_joints` | physical | `arm, joints_deg[6], speed_percent` | outcome, final state, `duration_s`, interventions; **or** `{pending_approval, plan_id}` |
| `move_tcp` | physical | `arm, position_mm, orientation ("down" \| "keep" \| {rpy_deg}), frame ("world" \| "base"), motion ("linear" \| "joint"), speed_mm_s` | same |
| `move_tcp_relative` | physical | `arm, delta_mm[3], frame ("world" \| "base" \| "tool"), speed_mm_s` | same |
| `gripper` | physical | `arm, action ("open" \| "close" \| {width_mm}), force_percent?` | same (sim: state only) |
| `home` | physical | `arm` | same |
| `stop` | **always allowed** | `arm? (all if omitted)` | stopped arms |
| `propose_plan` | read (creates a plan) | `steps[], rationale, assumptions[]` | `plan_id`, rehearsal summary |
| `get_plan` | read | `plan_id` | status, report, approval state |
| `execute_plan` | physical | `plan_id` | on sim: runs; on real: only if approved, else the state it's waiting in |
| `get_events` | read | `since_seq?, arm?` | events |

Rules for physical tools:
- **One physical action at a time per arm.** A second physical call on a busy arm returns an error that names the
  running action.
- Calls **block until the motion ends** (or fails), with a 120 s cap, so the client always observes the result before
  acting again (ai-ur5 M6 rule).
- On a real arm, a physical tool call becomes a **single-step plan** in `PendingApproval` and returns at once with
  `{status: "pending_approval", plan_id, rehearsal}`. The client polls `get_plan`.

**Server:**
- `rmcp` 3.12.x with `server` + `transport-streamable-http-server`, mounted on axum at `127.0.0.1:7300/mcp`.
  - At the start, read the rmcp 3.12 sources and examples to confirm the router and handler API; it changed across
    major versions.
- **Auth:** a bearer token from `config` (Claude Code passes it with `--header`). Localhost only, unless LAN mode applies
  the same TLS and token rules as M1.
- **Client identity:** the MCP `clientInfo` name plus the token label, recorded as `Author::McpClient` and in the audit log.
- MCP clients never get a control lease. The core runs their motions under an internal "agent" lease that the
  operator's lease pre-empts: an operator jog takes over, and the agent's action is stopped with a reason.

### 5.6 Audit log

`runs/<session>/audit.jsonl` is append-only and fsynced per entry, so it survives a crash. One entry per:
- MCP call: client, tool, args, result summary, duration;
- plan created, rehearsed, approved or rejected (by whom), executed, aborted;
- STOP; lease change; invalidation reason.

The console can show it filtered.

### 5.7 Console: Approvals panel

- A queue of `PendingApproval` plans: author badge (MCP: client name), arms, step count, duration, outcome.
- Detail view:
  - a step table with arm, kind, target (mm/°), speed and the rehearsed duration;
  - the rationale and assumptions;
  - **interventions, new collision pairs and the minimum clearance**, highlighted;
  - a "Show in viewer" button that selects the rehearsal entities and timeline;
  - **Approve**, **Reject** (with reason), then **Execute** (needs the lease) and **Abort**.
- Executing plans show the current step and progress. STOP stays global and always visible.

## 6. Work breakdown

| # | Task | Done when |
|---|---|---|
| 1 | rmcp 3.12 API study + hello-world server mounted on axum; Claude Code connects | `claude mcp list` shows the tools |
| 2 | ToolRegistry + schemas + generated `docs/reference/mcp-tools.md` | schema snapshot tests (`insta`) |
| 3 | Read-only tools | integration tests via rmcp client |
| 4 | Plan model + canonical encoding + hashes | proptests (§7) |
| 5 | KinematicRehearsal + report + Rerun rehearsal entities | rehearsal of a refused MoveL reports the failing sample |
| 6 | Lifecycle state machine + invalidation triggers + per-step revalidation executor | one test per trigger |
| 7 | Physical tools for sim (direct) and real-flagged arms (pending approval) | gate test (§8) |
| 8 | Plans gRPC service + console Approvals panel | manual checklist |
| 9 | Audit log | crash test: kill -9 mid-plan → log readable, last entry complete |
| 10 | Claude Code demo script + report | `M2.md` with transcripts of 3 sessions |

## 7. Tests

**Hashing** (proptest):
- serialize → parse → serialize gives identical bytes;
- any single field mutation gives a different hash;
- float formatting is stable across runs.

**Lifecycle:** every transition in §5.4 is tested, illegal transitions are rejected, approvals expire, and each
invalidation trigger fires (config edit, lease loss, injected state deviation, stale freshness, shield reject, new
collision, STOP).

**MCP integration** (rmcp client in Rust tests):
- tool listing matches the snapshot;
- `move_tcp` on sim moves the arm, and the returned state matches `get_state`;
- a second physical call while busy gets an error;
- `stop` always succeeds;
- malformed input returns a schema error, not a panic.

**The real-flag test, the core of the gate.** With `treat_as_real = true` on `ur5e-3`:
1. Fire every physical tool with valid args, 1000 times with random args (proptest-driven).
2. Assert the arm's commanded joints **never change**.
3. Assert every call returns `pending_approval` (or an error).
4. Then approve one plan via the operator API: it executes.
5. Change `station.toml`: the approval is invalidated, and Execute is refused.

**Manual:** Claude Code session transcripts. Rerun ghosts are shown before approval.

## 8. Gate

- [ ] Claude Code (HTTP MCP, token) drives the sim station: 3 multi-step requests completed. Transcripts are in `M2.md`.
- [ ] **On an arm with `treat_as_real = true`, a test proves no MCP call moves it without an approved plan** (§7). Every
      invalidation trigger is tested.
- [ ] The console shows pending plans with their rehearsal reports and ghosts. Approve, Execute and Abort work. STOP
      aborts a running plan.
- [ ] The audit log records every call and decision, and survives `kill -9`.
- [ ] `docs/reference/mcp-tools.md` is generated from the registry and committed.

## 9. Risks and spikes

| Risk | Timebox | Fallback |
|---|---|---|
| rmcp 3.x API differs from older examples | 1 day | read the crate source; stdio transport via `vision-core mcp-stdio` if HTTP is awkward |
| Models misuse units or frames | ongoing | unit-suffixed fields, the `describe` output of `get_station`, and refusals that say which unit or frame was expected |
| Blocking tool calls vs client timeouts | 0.5 day | return `{running, action_id}` after 30 s plus `wait_action` and `get_action` tools |

## 10. Open questions

- Should **operators** be able to *pre-approve* classes of agent actions on real arms (for example, "relative moves of
  ≤ 20 mm at ≤ 25 mm/s inside box B")? The plan currently says no: every real action needs an exact-hash approval. It
  could be added later as an explicit, audited policy.

## 11. Reused from v1

| v1 path | Use |
|---|---|
| `megatron/megatron/README.md` ("Subsequent stages" §3) | approval of the exact plan; invalidation when inputs change; agents never connect directly |
| `miercuri/ELECTRON_APP_PLAN.md`, `TAURI_APP_PLAN.md` (Agentic AI stages) | read-only tools first → structured plan drafts as ghosts → deterministic validation → operator review → fresh-state revalidation |
| `ai-ur5/docs/PLAN.md` M6 | one physical action at a time; re-observe after each; no exec of model-written code |
| `megatron/megatron/modules/crazyflie/docs/PROTOCOL.md` | request ids, sessions, replies acknowledge acceptance not completion (Vision makes physical tools blocking instead) |
