// Records megatron's outputs as Vision's test oracles in assets/oracle/ (M0 step 7). Vision's station data never comes
// from here: these files only check Vision's own code (steps 8–14).
//
// Run from the Vision root:
//   node --experimental-transform-types --no-warnings --import ./assets/tools/megatron-loader.mjs \
//     assets/tools/export-megatron-oracle.mjs [--megatron <dir>] [--vcmx <file>] [--check]
//
// --megatron  megatron's repository (default ~/Work/megatron), read only.
// --vcmx      the station archive (default ~/Work/miercuri/twin/DIGITAL_TWIN.vcmx), read only, for the address scan.
// --check     regenerate everything in memory and compare with the committed files; write nothing. Exit 0 if identical.
//
// Deterministic: one seeded PRNG, explicit engine times, fixed key order. It refuses to run on another Node version or
// on a megatron tree that differs from its commit, and writes nothing if any output contains an address-like string from
// the archive.
import { execFileSync } from 'node:child_process'
import { createHash } from 'node:crypto'
import { existsSync, mkdirSync, readdirSync, readFileSync, rmSync, writeFileSync } from 'node:fs'
import { homedir } from 'node:os'
import { dirname, join, relative, resolve } from 'node:path'
import { fileURLToPath, pathToFileURL } from 'node:url'
import { inflateRawSync } from 'node:zlib'

const NODE_VERSION = 'v22.18.0'
const SEED = 0x5eed0007
const FK_SAMPLES = 2000
const PAIRS = 20000
const TICK_MS = 20
const HEARTBEAT_MS = 80
const SESSION_TICKS = 100 // 2 s
const SHAPE_EVERY = 10
const UNREACHABLE_CAP_TICKS = 6000 // 120 s

// ---------------------------------------------------------------------------------------------------------- arguments

const VISION = resolve(dirname(fileURLToPath(import.meta.url)), '../..')
const OUT = join(VISION, 'assets/oracle')
const TOOLS = ['assets/tools/export-megatron-oracle.mjs', 'assets/tools/megatron-loader.mjs',
  'assets/tools/megatron-hooks.mjs', 'assets/tools/record-expressions.mjs']

const args = process.argv.slice(2)
const option = (name, fallback) => {
  const i = args.indexOf(name)
  if (i < 0) return fallback
  const value = args[i + 1]
  if (!value || value.startsWith('--')) fail(`${name} needs a value`)
  return value
}
const known = new Set(['--megatron', '--vcmx', '--check'])
for (let i = 0; i < args.length; i++) {
  if (!known.has(args[i])) fail(`unknown argument ${args[i]}; see the header of ${relative(VISION, fileURLToPath(import.meta.url))}`)
  if (args[i] !== '--check') i++
}
const MEGATRON_REPO = resolve(option('--megatron', join(homedir(), 'Work/megatron')))
const MEGATRON = join(MEGATRON_REPO, 'megatron')
const VCMX = resolve(option('--vcmx', join(homedir(), 'Work/miercuri/twin/DIGITAL_TWIN.vcmx')))
const CHECK = args.includes('--check')

function fail(message) {
  console.error(`export-megatron-oracle: ${message}`)
  process.exit(1)
}

// ------------------------------------------------------------------------------------------------------ preconditions

if (process.version !== NODE_VERSION) {
  fail(`Node ${process.version}, but the oracle is pinned to ${NODE_VERSION} (another V8 could print a number differently)`)
}
const git = (...a) => execFileSync('git', ['-C', MEGATRON_REPO, '--no-optional-locks', ...a], { encoding: 'utf8' }).trim()
const COMMIT = git('rev-parse', 'HEAD')
const dirty = git('status', '--porcelain', '--', 'megatron/src', 'megatron/shared', 'megatron/public', 'megatron/tests')
if (dirty) fail(`megatron's sources differ from its commit ${COMMIT.slice(0, 7)}; the oracle must come from a commit`)
if (!existsSync(VCMX)) fail(`no archive at ${VCMX}; pass --vcmx <file>`)

// ---------------------------------------------------------------------------------------------------------- megatron

const load = path => import(pathToFileURL(join(MEGATRON, path)).href)
const recorder = await import('./record-expressions.mjs')
await recorder.useReal(pathToFileURL(join(MEGATRON, 'src/recovery/vc-expression.js')).href)
const THREE = await load('node_modules/three/build/three.module.js')
const { TDSLoader } = await load('node_modules/three/examples/jsm/loaders/TDSLoader.js')
const { parseManifest, createStation } = await load('src/recovery/station.ts')
const { buildRecoveredScene } = await load('src/recovery/recovered-scene.js')
const { SimulationEngine } = await load('src/simulation/engine.ts')
const { forwardKinematics } = await load('src/simulation/kinematics.ts')
const { collisionShapes, shapesIntersect } = await load('src/simulation/collisions.ts')
const THREE_VERSION = JSON.parse(readFileSync(join(MEGATRON, 'node_modules/three/package.json'), 'utf8')).version

const manifestBytes = readFileSync(join(MEGATRON, 'public/assets/recovered/layout-manifest.json'))
const manifest = parseManifest(JSON.parse(manifestBytes.toString('utf8')))
const tds = new TDSLoader()
const model = await buildRecoveredScene(manifest, async uri => {
  const bytes = readFileSync(join(MEGATRON, `public/assets/recovered/${uri}.3ds`))
  return tds.parse(bytes.buffer.slice(bytes.byteOffset, bytes.byteOffset + bytes.byteLength), '')
})
const station = createStation(manifest, model)
const expressionCalls = recorder.calls.splice(0)

// --------------------------------------------------------------------------------------------------------- utilities

/** splitmix32: a 32-bit PRNG with integer arithmetic only, so any language can reproduce it. */
let state = SEED >>> 0
function next32() {
  state = (state + 0x9e3779b9) | 0
  let z = state
  z = Math.imul(z ^ (z >>> 16), 0x85ebca6b)
  z = Math.imul(z ^ (z >>> 13), 0xc2b2ae35)
  return (z ^ (z >>> 16)) >>> 0
}
/** A uniform integer in [lo, hi]. */
const int = (lo, hi) => lo + Math.floor((next32() / 2 ** 32) * (hi - lo + 1))

/** JSON with no non-finite numbers (JSON would turn them into null silently). */
function json(value, indent) {
  return JSON.stringify(value, (key, v) => {
    if (typeof v === 'number' && !Number.isFinite(v)) throw new Error(`non-finite number at "${key}"`)
    return v
  }, indent)
}
/** A file of a header object and one record per line: small diffs, easy to read. */
function lines(header, records) {
  return `{\n  "header": ${json(header)},\n  "records": [\n${records.map(r => `    ${json(r)}`).join(',\n')}\n  ]\n}\n`
}
const elements = m => [...m.elements]
const sha256 = bytes => createHash('sha256').update(bytes).digest('hex')

/** megatron's shape, as data: capsules by their segment, boxes by their transform (column-major) and half-size. */
function shapeData(s) {
  const common = { id: s.id, name: s.name, robotId: s.robotId ?? null, link: s.link ?? null }
  return s.kind === 'capsule'
    ? { kind: 'capsule', ...common, start: s.start.toArray(), end: s.end.toArray(), radius: s.radius }
    : { kind: 'box', ...common, transform: elements(s.transform), halfSize: s.halfSize.toArray() }
}

const outputs = new Map() // path under assets/oracle → Buffer
const put = (path, text) => outputs.set(path, Buffer.isBuffer(text) ? text : Buffer.from(text, 'utf8'))
const UNITS = 'megatron units: millimetres, degrees, 4×4 matrices as three.js column-major arrays'

// ------------------------------------------------------------------------------------------- manifest, station, exprs

put('layout-manifest.json', manifestBytes)
put('station.v1.json', `${json({ units: UNITS, station }, 2)}\n`)

{
  const varSets = new Map()
  const records = expressionCalls.map(call => {
    if (!varSets.has(call.vars)) varSets.set(call.vars, varSets.size)
    const record = { input: call.input, vars: varSets.get(call.vars) }
    if ('error' in call) record.error = call.error
    else if ('matrix4' in call.result) record.result = { matrix4: call.result.matrix4 }
    else if ('vector3' in call.result) record.result = { vector3: call.result.vector3 }
    else {
      const v = call.result.value
      const isExpression = call.input && typeof call.input === 'object' && 'expression' in call.input
      record.result = !isExpression ? { passthrough: v ?? null }
        : typeof v === 'number' ? { number: v } : typeof v === 'string' ? { string: v }
          : typeof v === 'boolean' ? { boolean: v } : { other: v ?? null }
    }
    return record
  })
  const header = {
    units: UNITS,
    what: 'every top-level evaluate() call made while building the station (recovered-scene.js, station.ts), in order',
    vars: [...varSets.keys()].map(s => JSON.parse(s)),
  }
  put('expressions.json', lines(header, records))
}

// ------------------------------------------------------------------------------------------------------------- FK

{
  const records = []
  for (const robot of station.robots) {
    for (let n = 0; n < FK_SAMPLES; n++) {
      const mdeg = robot.joints.map(j => int(Math.ceil(j.min * 1000), Math.floor(j.max * 1000)))
      const q = mdeg.map(v => v / 1000)
      const e = forwardKinematics(robot, q).flange.elements
      records.push({ robot: robot.id, mdeg, flange: [e[0], e[1], e[2], e[4], e[5], e[6], e[8], e[9], e[10], e[12], e[13], e[14]] })
    }
  }
  put('fk-samples.json', lines({
    units: UNITS,
    what: `${FK_SAMPLES} samples per robot: joints in integer millidegrees, uniform within the joint limits; megatron's flange pose`,
    flange: 'column-major 3×4: x axis, y axis, z axis, translation (mm)',
    seed: SEED,
  }, records))
}

// ------------------------------------------------------------------------------------------------------- jog sessions

const robotById = new Map(station.robots.map(r => [r.id, r]))

/**
 * Runs one jog session and records it. `plan(k, now)` returns `{ heartbeat, elapsed }` for tick k (1-based) or null to
 * end the session. Shapes of the moving robot are kept at tick 0, every SHAPE_EVERY ticks, and at each tick where the
 * collision set changes together with the tick before it.
 */
function session(name, command, plan, maxTicks) {
  const engine = new SimulationEngine(station)
  engine.command(command, 0)
  const pairs = new Map()
  const pairIndex = key => { if (!pairs.has(key)) pairs.set(key, pairs.size); return pairs.get(key) }
  const ticks = []
  const shapes = new Map()
  const robotShapes = s => collisionShapes(station, new Map(s.robots.map(r => [r.id, r.joints])))
    .filter(sh => sh.robotId === command.robotId).map(shapeData)
  let previousKey = null
  let previousShapes = null
  let message = null
  let now = 0
  const heartbeats = []
  const record = (k, s) => {
    const me = s.robots.find(r => r.id === command.robotId)
    const set = s.collisions.map(c => pairIndex(`${c.a}|${c.b}`))
    const tick = { k, now, joints: me.joints, position: me.position, jogging: s.jogging, collisions: set }
    if (s.message !== message) { tick.message = s.message; message = s.message }
    ticks.push(tick)
    const key = set.join(',')
    const current = robotShapes(s)
    if (k === 0 || k % SHAPE_EVERY === 0) shapes.set(k, current)
    if (previousKey !== null && key !== previousKey) {
      shapes.set(k, current)
      if (!shapes.has(k - 1)) shapes.set(k - 1, previousShapes)
    }
    previousKey = key
    previousShapes = current
  }
  record(0, engine.snapshot())
  for (let k = 1; k <= maxTicks; k++) {
    const step = plan(k, now)
    if (!step) break
    if (step.heartbeat !== undefined) {
      engine.command({ type: 'heartbeat' }, step.heartbeat)
      heartbeats.push(step.heartbeat)
    }
    now += step.elapsed
    record(k, engine.tick(step.elapsed, now))
    if (!engine.jogging) break
  }
  const header = { units: UNITS, command, heartbeats: heartbeats.slice(0, 8).concat(heartbeats.length > 8 ? ['…'] : []),
    heartbeatCount: heartbeats.length, pairs: [...pairs.keys()].map(key => key.split('|')),
    what: 'the jog command at now = 0, then ticks; each tick is the engine state after tick(elapsed, now); collisions index into pairs' }
  put(`jog/${name}.json`, lines(header, ticks))
  const shapeRecords = [...shapes.entries()].sort((a, b) => a[0] - b[0]).map(([k, list]) => ({ k, shapes: list }))
  put(`shapes/${name}.json`, lines({ units: UNITS, robot: command.robotId,
    what: `the moving robot's collisionShapes() at tick 0, every ${SHAPE_EVERY}th tick, and each tick where the collision set changes with the tick before it` },
  shapeRecords))
  return ticks
}

/** A normal jog: a tick every 20 ms with elapsed 20, and a heartbeat at 80, 160, … ms, sent just before that tick. */
const steady = (k, now) => {
  const at = now + TICK_MS
  return { elapsed: TICK_MS, heartbeat: at % HEARTBEAT_MS === 0 ? at : undefined }
}
const sessionName = (robot, axis, direction, speed) =>
  `${robot.id}_${'xyz'[axis]}_${direction < 0 ? 'neg' : 'pos'}_${speed}`

for (const robot of station.robots) {
  for (const axis of [0, 1, 2]) for (const direction of [-1, 1]) for (const speed of [10, 25, 50]) {
    session(sessionName(robot, axis, direction, speed), { type: 'jog', robotId: robot.id, axis, direction, speed },
      steady, SESSION_TICKS)
  }
}

// Scripted stops, on the first robot.
const first = station.robots[0]
const jog = { type: 'jog', robotId: first.id, axis: 0, direction: 1, speed: 25 }
// Heartbeats at 80 and 160 ms, then none: the engine stops on the first tick more than 250 ms after the last one.
session('stop_heartbeat_gap', jog, (k, now) => now + TICK_MS <= 160 ? steady(k, now) : { elapsed: TICK_MS }, 50)
// Ten normal ticks, then one 120 ms tick (over the 100 ms limit).
session('stop_elapsed', jog, (k, now) => k <= 10 ? steady(k, now) : { elapsed: 120 }, 20)
// Jog until the solver stops: robot 1's direction at 50 mm/s that stops soonest.
{
  let best = null
  for (const axis of [0, 1, 2]) for (const direction of [-1, 1]) {
    const engine = new SimulationEngine(station)
    engine.command({ type: 'jog', robotId: first.id, axis, direction, speed: 50 }, 0)
    let now = 0
    for (let k = 1; k <= UNREACHABLE_CAP_TICKS; k++) {
      const step = steady(k, now)
      if (step.heartbeat !== undefined) engine.command({ type: 'heartbeat' }, step.heartbeat)
      now += step.elapsed
      if (!engine.tick(step.elapsed, now).jogging) {
        if (!best || k < best.k) best = { k, axis, direction }
        break
      }
    }
  }
  if (!best) fail(`no direction of robot ${first.id} stopped within ${UNREACHABLE_CAP_TICKS} ticks`)
  session('stop_unreachable', { type: 'jog', robotId: first.id, axis: best.axis, direction: best.direction, speed: 50 },
    steady, UNREACHABLE_CAP_TICKS)
}

// --------------------------------------------------------------------------------------------------- static shapes

put('shapes/static.json', lines({ units: UNITS,
  what: 'collisionShapes() with every robot at its initial joints: equipment boxes, link capsules, attachments' },
collisionShapes(station, new Map(station.robots.map(r => [r.id, r.initial]))).map(shapeData)))

// --------------------------------------------------------------------------------------------- random shape pairs

{
  // Integers only, so Vision builds exactly the same inputs: centres and half-sizes in whole millimetres, and an
  // unnormalized quaternion with integer components (normalized by both sides).
  const randomShape = (centre) => {
    if (next32() % 2 === 0) {
      const a = centre.map(c => c + int(-150, 150))
      const b = centre.map(c => c + int(-150, 150))
      return { capsule: [...a, ...b, int(5, 80)] }
    }
    let q
    do { q = [int(-100, 100), int(-100, 100), int(-100, 100), int(-100, 100)] } while (q.every(v => v === 0))
    return { box: [...centre, ...q, int(5, 150), int(5, 150), int(5, 150)] }
  }
  const build = data => {
    if (data.capsule) {
      const c = data.capsule
      return { kind: 'capsule', id: '', name: '', start: new THREE.Vector3(c[0], c[1], c[2]), end: new THREE.Vector3(c[3], c[4], c[5]), radius: c[6] }
    }
    const b = data.box
    const quaternion = new THREE.Quaternion(b[3], b[4], b[5], b[6]).normalize()
    return { kind: 'box', id: '', name: '', transform: new THREE.Matrix4().compose(new THREE.Vector3(b[0], b[1], b[2]), quaternion, new THREE.Vector3(1, 1, 1)),
      halfSize: new THREE.Vector3(b[7], b[8], b[9]) }
  }
  const records = []
  let hits = 0
  for (let n = 0; n < PAIRS; n++) {
    // The second shape's centre is within reach of the first's, so both answers are common.
    const a = randomShape([0, 0, 0])
    const b = randomShape([int(-250, 250), int(-250, 250), int(-250, 250)])
    const intersects = shapesIntersect(build(a), build(b))
    if (intersects) hits++
    records.push({ a, b, intersects })
  }
  put('pairs.json', lines({ units: UNITS, seed: SEED,
    what: `${PAIRS} random shape pairs and megatron's shapesIntersect(). capsule: [start xyz, end xyz, radius]; box: [centre xyz, quaternion xyzw (integers, normalize it), half-size xyz]; a box's rotation is three.js Matrix4.compose(centre, normalized quaternion, 1)`,
    intersecting: hits }, records))
}

// -------------------------------------------------------------------------------------------------- address scan

/** The entries of a zip archive: name → bytes. Only stored and deflated entries; anything else stops the export. */
function unzip(bytes) {
  const eocd = bytes.lastIndexOf(Buffer.from([0x50, 0x4b, 0x05, 0x06]))
  if (eocd < 0) fail('the archive is not a zip file')
  const count = bytes.readUInt16LE(eocd + 10)
  let at = bytes.readUInt32LE(eocd + 16)
  const entries = new Map()
  for (let i = 0; i < count; i++) {
    if (bytes.readUInt32LE(at) !== 0x02014b50) fail('the archive has a broken central directory')
    const method = bytes.readUInt16LE(at + 10)
    const compressedSize = bytes.readUInt32LE(at + 20)
    const nameLength = bytes.readUInt16LE(at + 28)
    const extra = bytes.readUInt16LE(at + 30)
    const comment = bytes.readUInt16LE(at + 32)
    const local = bytes.readUInt32LE(at + 42)
    const name = bytes.toString('utf8', at + 46, at + 46 + nameLength)
    if (bytes.readUInt32LE(local) !== 0x04034b50) fail(`archive entry ${name} has a broken local header`)
    const dataAt = local + 30 + bytes.readUInt16LE(local + 26) + bytes.readUInt16LE(local + 28)
    const raw = bytes.subarray(dataAt, dataAt + compressedSize)
    if (method === 0) entries.set(name, raw)
    else if (method === 8) entries.set(name, inflateRawSync(raw))
    else fail(`archive entry ${name} uses compression method ${method}`)
    at += 46 + nameLength + extra + comment
  }
  return entries
}

const archive = readFileSync(VCMX)
// Candidates: every IPv4-shaped string except component revision numbers (`DetailedRevision`, same shape), and every
// host name setting (`<UrRtde:HostName>…<`, one per RTDE connection), whatever its form. Kept in memory only.
const candidates = new Set()
const revisions = new Set()
let hostSettings = 0
for (const [, bytes] of unzip(archive)) {
  const text = bytes.toString('latin1')
  for (const m of text.matchAll(/(?<![0-9.])(?:\d{1,3}\.){3}\d{1,3}(?![0-9]|\.\d)/g)) {
    if (!m[0].split('.').every(o => Number(o) <= 255)) continue
    if (/DetailedRevision["'>\s]*$/.test(text.slice(Math.max(0, m.index - 40), m.index))) revisions.add(m[0])
    else candidates.add(m[0])
  }
  for (const m of text.matchAll(/HostName>\s*([^<\s\\]+)/g)) {
    hostSettings++
    candidates.add(m[1])
  }
}
for (const revision of revisions) if (candidates.has(revision)) fail('a revision number is also used as an address; check the scan')
if (hostSettings === 0) fail('the archive has no HostName settings; the address scan no longer matches its format')
for (const [path, bytes] of outputs) {
  const text = bytes.toString('utf8')
  for (const candidate of candidates) {
    if (text.includes(candidate)) fail(`${path} contains a string the archive uses as a network address or host; nothing was written`)
  }
}

// ----------------------------------------------------------------------------------------------- provenance, write

const toolHashes = TOOLS.map(path => [path, sha256(readFileSync(join(VISION, path)))])
const outputHashes = [...outputs.keys()].sort().map(path => [`assets/oracle/${path}`, sha256(outputs.get(path))])
const jogCount = [...outputs.keys()].filter(p => p.startsWith('jog/')).length
const provenance = `# Provenance: megatron oracle

Test oracles recorded from megatron's own code by \`assets/tools/export-megatron-oracle.mjs\`
([M0 step 7](../../docs/milestones/M0-steps/07-megatron-oracle.md)). They check Vision's code; Vision's station data never
comes from them. Everything is in megatron's units: millimetres, degrees, three.js column-major matrices.

- **megatron:** \`~/Work/megatron\`, commit \`${COMMIT.slice(0, 7)}\` (\`${COMMIT}\`), read only; its \`src/\`, \`shared/\`,
  \`public/\` and \`tests/\` matched the commit.
- **Node:** ${NODE_VERSION} with \`--experimental-transform-types\`; **three:** ${THREE_VERSION} (megatron's \`node_modules\`).
- **PRNG:** splitmix32, seed \`0x${SEED.toString(16)}\`.
- **Archive:** \`DIGITAL_TWIN.vcmx\`, SHA-256 \`${sha256(archive)}\`, read for the address scan only (never copied).
  The scan took ${candidates.size} candidates from it (every IPv4-shaped string and every value of its ${hostSettings}
  \`HostName\` settings, leaving out ${revisions.size} component revision number(s) of the same shape); none appears in
  any output.
- **Contents:** the manifest (a byte copy of megatron's \`public/assets/recovered/layout-manifest.json\`), the station,
  ${expressionCalls.length} expression evaluations, ${FK_SAMPLES} FK samples for each of ${station.robots.length} robots,
  ${jogCount} jog sessions with their shapes, the static shapes, and ${PAIRS} random shape pairs.

Re-run, from the Vision root:

\`\`\`sh
node --experimental-transform-types --no-warnings --import ./assets/tools/megatron-loader.mjs \\
  assets/tools/export-megatron-oracle.mjs          # add --check to compare without writing
\`\`\`

\`cargo xtask check\` (policy rule 9) re-hashes every file below, so a changed output or tool fails until it is
re-exported.

## Files

| File | SHA-256 |
|---|---|
${[...toolHashes, ...outputHashes].map(([p, h]) => `| ${p} | ${h} |`).join('\n')}
`

if (CHECK) {
  const differing = []
  for (const [path, bytes] of outputs) {
    const file = join(OUT, path)
    if (!existsSync(file) || !readFileSync(file).equals(bytes)) differing.push(path)
  }
  const listed = new Set(outputs.keys())
  const walk = dir => readdirSync(dir, { withFileTypes: true }).flatMap(e => e.isDirectory() ? walk(join(dir, e.name)) : [join(dir, e.name)])
  for (const file of existsSync(OUT) ? walk(OUT) : []) {
    const path = relative(OUT, file)
    if (path !== 'PROVENANCE.md' && !listed.has(path)) differing.push(`${path} (not produced)`)
  }
  const committed = existsSync(join(OUT, 'PROVENANCE.md')) ? readFileSync(join(OUT, 'PROVENANCE.md'), 'utf8') : ''
  if (committed !== provenance) differing.push('PROVENANCE.md')
  if (differing.length) {
    console.error(`export-megatron-oracle --check: ${differing.length} file(s) differ:\n  ${differing.join('\n  ')}`)
    process.exit(1)
  }
  console.log(`export-megatron-oracle --check: all ${outputs.size + 1} files identical`)
} else {
  rmSync(OUT, { recursive: true, force: true })
  for (const [path, bytes] of outputs) {
    mkdirSync(dirname(join(OUT, path)), { recursive: true })
    writeFileSync(join(OUT, path), bytes)
  }
  writeFileSync(join(OUT, 'PROVENANCE.md'), provenance)
  const total = [...outputs.values()].reduce((sum, b) => sum + b.length, 0)
  console.log(`export-megatron-oracle: wrote ${outputs.size + 1} files, ${(total / 1e6).toFixed(1)} MB, to assets/oracle/`)
}
