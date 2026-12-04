# Implementation Plan — `nocturne-sanctum`

- [x] 1. Implement the pure deterministic Ritual Kernel (`src/engine/ritualTypes.ts`, `src/engine/ritualKernel.ts`, `src/engine/chronicleExporter.ts`) with pre-seeded Grimoire tasks, 4 Relic definitions, candle/essence derivation, and Markdown Chronicle export.
  - _Requirements: 1.1, 1.2, 1.3, 1.4, 1.5_

- [x] 2. Write the Vitest + `fast-check` Property-Based Test suite (`src/engine/__tests__/ritualKernel.pbt.test.ts`) proving Correctness Properties `P1–P6` with at least 18 total test cases and verify `npm run verify` passes.
  - _Requirements: 1.1, 1.2, 1.3, 1.4, 1.5_

- [x] 3. Implement the Procedural 4-Channel Web Audio Synthesizer (`src/audio/sanctumAudio.ts`) with lazy gesture unlock, `DynamicsCompressorNode` master limiter, smooth `setTargetAtTime` channel ramps (`rain`, `hearth`, `gammaDrone`, `chimes`), and one-shot cue chimes (`playChimeCue`).
  - _Requirements: 2.1, 2.2_

- [x] 4. Build the Bidirectional 3D Chamber Bridge (`src/components/SanctumViewport3D.tsx`) and Gothic GSAP HUD components (`src/components/TopSanctumBar.tsx`, `src/components/RitualTimerDock.tsx`, `src/components/GrimoireRightDock.tsx`, `src/components/ChronicleModal.tsx`).
  - _Requirements: 3.1, 3.2, 3.3_

- [x] 5. Wire `src/App.tsx` with `localStorage` persistence, `1s` timer interval, bidirectional 3D bridge sync, GSAP entrance choreography (respecting `prefers-reduced-motion`), arcane event toast notifications, and run `npm run verify` + `npm run build` with `0` errors.
  - _Requirements: 3.1, 3.2, 3.3_
