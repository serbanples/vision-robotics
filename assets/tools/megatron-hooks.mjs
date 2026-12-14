// The resolve hook registered by megatron-loader.mjs. See that file.
import { existsSync } from 'node:fs'
import { fileURLToPath } from 'node:url'

const RECORDER = new URL('./record-expressions.mjs', import.meta.url).href

export async function resolve(specifier, context, next) {
  const parent = context.parentURL ?? ''
  // megatron's recovery modules get the recorder; the recorder itself imports the real module (`?real`).
  if (specifier === './vc-expression.js' && parent.includes('/megatron/src/recovery/')) {
    return { url: RECORDER, shortCircuit: true }
  }
  if ((specifier.startsWith('./') || specifier.startsWith('../')) && !/\.[cm]?[jt]sx?$/.test(specifier) && parent) {
    for (const ext of ['.ts', '.js']) {
      const url = new URL(specifier + ext, parent)
      if (existsSync(fileURLToPath(url))) return next(url.href, context)
    }
  }
  return next(specifier, context)
}
