// Writes tests/fixtures/three-0.187.json: values computed by three.js 0.187 for the functions vision-vcmx ports.
// Run from this crate's folder with megatron's three.js (only read):
//   node tools/export_three_fixture.mjs ~/Work/megatron/megatron/node_modules/three > tests/fixtures/three-0.187.json
const threeDir = process.argv[2]
if (!threeDir) throw new Error('usage: node tools/export_three_fixture.mjs <path to three>')
const T = await import(`${threeDir}/build/three.module.js`)
const { TDSLoader } = await import(`${threeDir}/examples/jsm/loaders/TDSLoader.js`)
const { readFileSync } = await import('node:fs')
const pkg = JSON.parse(readFileSync(`${threeDir}/package.json`, 'utf8'))
if (pkg.version !== '0.187.0') throw new Error(`three ${pkg.version}, not 0.187.0`)

const A = new T.Matrix4().makeRotationZ(0.3).multiply(new T.Matrix4().makeTranslation(12.5, -3, 7)).multiply(new T.Matrix4().makeRotationX(1.1))
const B = new T.Matrix4().makeRotationY(-0.7).multiply(new T.Matrix4().makeScale(2, 3, 0.5)).setPosition(100, 200, -50)
const mirror = new T.Matrix4().makeScale(-1, 1, 1).multiply(A)
const roundTrip = m => { const p = new T.Vector3(), q = new T.Quaternion(), s = new T.Vector3(); m.decompose(p, q, s); return { position: p.toArray(), quaternion: q.toArray(), scale: s.toArray(), composed: new T.Matrix4().compose(p, q, s).toArray() } }
const quat = m => new T.Quaternion().setFromRotationMatrix(m).toArray()
const branches = [new T.Matrix4().makeRotationZ(0.2), new T.Matrix4().makeRotationX(Math.PI * 0.9), new T.Matrix4().makeRotationY(Math.PI * 0.9), new T.Matrix4().makeRotationZ(Math.PI * 0.9)]
const box = new T.Box3(new T.Vector3(-1, -2, -3), new T.Vector3(4, 5, 6)).applyMatrix4(A)
const positions = g => Array.from(g.attributes.position.array)
const index = g => Array.from(g.index.array)
const geometry = {
  box: { args: [230, 140.3, 10.7], positions: positions(new T.BoxGeometry(230, 140.3, 10.7).translate(115, 70.15, 5.35)), index: index(new T.BoxGeometry(1, 1, 1)) },
  cone: { args: [5.5, 7.25, 30.1], positions: positions(new T.CylinderGeometry(5.5, 7.25, 30.1, 24).rotateX(Math.PI / 2).translate(0, 0, 15.05)), index: index(new T.CylinderGeometry(5.5, 7.25, 30.1, 24)) },
  sphere: { args: [12.3], positions: positions(new T.SphereGeometry(12.3, 20, 12)), index: index(new T.SphereGeometry(12.3, 20, 12)) },
}

// A 3DS file: one named object with 4 points, 2 faces and a mesh matrix, and a master scale.
const chunk = (id, body) => { const b = Buffer.alloc(6 + body.length); b.writeUInt16LE(id, 0); b.writeUInt32LE(6 + body.length, 2); body.copy(b, 6); return b }
const f32 = values => { const b = Buffer.alloc(4 * values.length); values.forEach((v, i) => b.writeFloatLE(v, 4 * i)); return b }
const u16 = values => { const b = Buffer.alloc(2 * values.length); values.forEach((v, i) => b.writeUInt16LE(v, 2 * i)); return b }
const points = chunk(0x4110, Buffer.concat([u16([4]), f32([0, 0, 0, 10.5, 0, 0, 10.5, 20.25, 0, 0, 20.25, 3])]))
const faces = chunk(0x4120, u16([2, 0, 1, 2, 7, 0, 2, 3, 7]))
const matrix = chunk(0x4160, f32([0, 1, 0, -1, 0, 0, 0, 0, 1, 5, 6, 7]))
const object = chunk(0x4000, Buffer.concat([Buffer.from('Part\0'), chunk(0x4100, Buffer.concat([points, faces, matrix]))]))
const file = chunk(0x4D4D, chunk(0x3D3D, Buffer.concat([chunk(0x0100, f32([2.5])), object])))
const group = new TDSLoader().parse(file.buffer.slice(file.byteOffset, file.byteOffset + file.byteLength), '')
const mesh = group.children[0]
const tds = { file: file.toString('base64'), scale: group.scale.x, name: mesh.name, positions: positions(mesh.geometry), index: index(mesh.geometry), position: mesh.position.toArray(), quaternion: mesh.quaternion.toArray(), scale3: mesh.scale.toArray() }

console.log(JSON.stringify({
  three: pkg.version,
  multiply: { a: A.toArray(), b: B.toArray(), ab: A.clone().multiply(B).toArray() },
  invert: { m: B.toArray(), inverse: B.clone().invert().toArray() },
  decompose: { rotation: { m: A.toArray(), ...roundTrip(A) }, mirror: { m: mirror.toArray(), ...roundTrip(mirror) }, scale: { m: B.toArray(), ...roundTrip(B) } },
  quaternion: branches.map(m => ({ m: m.toArray(), q: quat(m) })),
  euler: { z: 0.7, q: new T.Quaternion().setFromEuler(new T.Euler(0, 0, 0.7)).toArray() },
  box3: { m: A.toArray(), min: box.min.toArray(), max: box.max.toArray() },
  geometry,
  tds,
}))
