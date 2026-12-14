// Stands in for megatron's `src/recovery/vc-expression.js` (see megatron-loader.mjs): calls the real `evaluate` and
// records each top-level call with a snapshot of its variables, taken when the call is made.

/** Every recorded call: `{ input, vars, result }` or `{ input, vars, error }`. `vars` is a JSON string. */
export const calls = []

let real

/** Loads megatron's real `evaluate` from `url` (export-megatron-oracle.mjs calls this first). */
export async function useReal(url) {
  real = (await import(`${url}?real`)).evaluate
}

/** A copy of a result as it is now, since a caller could change a returned matrix later. */
function snapshot(value) {
  if (value?.isMatrix4) return { matrix4: [...value.elements] }
  if (value?.isVector3) return { vector3: [value.x, value.y, value.z] }
  return { value: structuredClone(value) }
}

export function evaluate(input, vars = {}, depth = 0) {
  if (!real) throw new Error('record-expressions.mjs: useReal() was not called before evaluate()')
  const call = { input, vars: JSON.stringify(vars) }
  calls.push(call)
  try {
    const result = real(input, vars, depth)
    call.result = snapshot(result)
    return result
  } catch (error) {
    call.error = error instanceof Error ? error.message : String(error)
    throw error
  }
}
