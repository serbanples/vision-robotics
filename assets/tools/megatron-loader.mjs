// Loads megatron's TypeScript sources in plain Node for export-megatron-oracle.mjs (M0 step 7).
//
// Use with `node --experimental-transform-types --import ./assets/tools/megatron-loader.mjs ...`. It registers a
// resolve hook that:
// - adds `.ts` or `.js` to megatron's extensionless relative imports (megatron is built by Vite, which resolves them);
// - gives megatron's `src/recovery/` modules record-expressions.mjs in place of `vc-expression.js`, so every
//   expression the station builders evaluate is recorded.
// It reads files only; nothing is written anywhere.
import { register } from 'node:module'

register('./megatron-hooks.mjs', import.meta.url)
