# Technical Steering — Nocturne Sanctum

## Stack & Constraints
- **Frontend:** Vite 6 + React 19 + TypeScript 5.8 (`strict: true`, `noUnusedLocals: true`, `noUnusedParameters: true`) + Tailwind CSS 3 + `gsap` + `lucide-react`.
- **Testing:** `vitest` + `fast-check` Property-Based Testing (`npm run verify` runs `tsc --noEmit && vitest run`).
- **Zero Package Drift:** Do NOT edit `package.json` or install extra dependencies. Use only packages already installed.

## Clean Architecture Rules
1. **Pure Deterministic Kernel (`src/engine/`):** `ritualTypes.ts`, `ritualKernel.ts`, and `chronicleExporter.ts` MUST have **zero DOM, zero `window`, zero `localStorage`, and zero `Date.now()` side effects** (pass timestamps/seeds explicitly where needed) so `vitest` + `fast-check` executes cleanly in Node.
2. **Bidirectional 3D Iframe Bridge (`src/components/SanctumViewport3D.tsx`):**
   - Loads `./sanctum-3d/index.html` full-bleed inside an interactive `<iframe title="Nocturne Sanctum 3D Chamber" />`.
   - Posts `{ type: 'SANCTUM_CMD', candlesLit, phase, relicsUnlocked, spawnWraith }` via `iframe.contentWindow.postMessage(..., '*')` whenever ritual state changes.
   - Listens to `window.addEventListener('message', ...)` for `{ type: 'SANCTUM_3D_EVENT', event: 'WRAITH_BANISHED' | 'PROP_CLICKED', prop?: string }` and dispatches into the React ritual state.
3. **Reduced Motion & 60 FPS:** Respect `prefers-reduced-motion` in GSAP transitions; animate `transform` and `opacity` only.
4. **Zero Mock Metrics:** Never use `Math.random()` for user stats or essence calculations. Every candle, relic, and chronicle line derives deterministically from `SanctumState`.
