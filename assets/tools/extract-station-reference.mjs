// Writes assets/oracle/station-reference.json: megatron's utils/station.json without its `twin_rtde_servers` section,
// which holds the lab's RTDE server addresses (M0 step 12). Run from the Vision root:
//
//   node assets/tools/extract-station-reference.mjs [path to megatron] [--check]
//
// The source is read only and checked against its pinned SHA-256. The output keeps every other section, in order, and
// is refused if anything shaped like an IPv4 address is left in it.

import { createHash } from 'node:crypto'
import { readFileSync, writeFileSync } from 'node:fs'
import { homedir } from 'node:os'
import { join } from 'node:path'

const PINNED = 'f8e087d50ee95da096f0f4c6243bcc0cd5aa75117bb867a53ddc665ab5e30fff'
const DROPPED = 'twin_rtde_servers'
const OUT = 'assets/oracle/station-reference.json'

const args = process.argv.slice(2)
const check = args.includes('--check')
const megatron = args.find(a => a !== '--check') ?? join(homedir(), 'Work/megatron')
const source = join(megatron, 'utils/station.json')
const bytes = readFileSync(source)
const sha = createHash('sha256').update(bytes).digest('hex')
if (sha !== PINNED) throw new Error(`${source} has SHA-256 ${sha}, not the pinned ${PINNED}; nothing was written.`)

const reference = JSON.parse(bytes.toString('utf8'))
if (!(DROPPED in reference)) throw new Error(`${source} has no ${DROPPED} section; the extract no longer matches it.`)
const extract = {
  extracted_from: 'megatron utils/station.json',
  source_sha256: PINNED,
  dropped: [DROPPED],
}
for (const [key, value] of Object.entries(reference)) if (key !== DROPPED) extract[key] = value
const text = JSON.stringify(extract, null, 2) + '\n'
if (/(^|[^0-9.])\d{1,3}\.\d{1,3}\.\d{1,3}\.\d{1,3}(?![0-9.])/.test(text)) {
  throw new Error('the extract still holds an IPv4-shaped string; nothing was written.')
}
if (check) {
  const current = readFileSync(OUT, 'utf8')
  if (current !== text) throw new Error(`${OUT} differs from a fresh extract.`)
  console.log(`${OUT} matches a fresh extract.`)
} else {
  writeFileSync(OUT, text)
  console.log(`Wrote ${OUT} (${Object.keys(extract).length - 3} sections, ${DROPPED} left out).`)
}
