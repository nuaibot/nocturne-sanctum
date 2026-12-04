# Nocturne Sanctum — 3D Haunted Focus Ritual & Alchemist Grimoire

> **Kiroween 2026 — Costume Contest Entry**  
> A living, interactive 3D Haunted Alchemist's Study wrapped around a real deep-work Pomodoro Ritual Timer, Task Grimoire, 4-Channel Procedural Binaural Soundscape Mixer, and Markdown Session Chronicle exporter — built with **Kiro IDE Spec-Driven Development** and **Google Labs Pillowfort**.

---

## Key Features
- **Interactive 3D Haunted Alchemist Chamber (`public/sanctum-3d/`):** Drag-to-orbit 3D gothic study featuring volumetric moonlight shafts, flickering hearth fire, glowing potion shelves, a spinning brass Arcane Astrolabe, 7 ignitable brass candlesticks, 4 materializing relic pedestals, and clickable Distraction Wraiths.
- **Bidirectional React ↔ 3D Chamber Bridge (`postMessage`):** Completing focus sprints or Grimoire tasks dynamically lights candles (`0 → 7`), shifts lighting mood (`idle` / `focus` / `break`), and materializes 3D relics (`Obsidian Hourglass`, `Raven Skull`, `Spectral Lantern`, `Philosopher's Crystal`). Clicking drifting wraiths in 3D banishes them in golden sparks and awards `+15` Arcane Essence in React.
- **Zero-Asset 4-Channel Web Audio Soundscape (`src/audio/sanctumAudio.ts`):** Independently mix **Rain on Stained Glass**, **Hearth Crackling**, **40Hz Gamma Focus Drone**, and **Cathedral Chimes**, routed through a `DynamicsCompressorNode` safety limiter with zero-click `setTargetAtTime` transitions.
- **Deterministic Ritual Kernel + `fast-check` PBTs (`src/engine/`):** 100% pure TypeScript reducer and selectors verified against 6 formal Correctness Properties (`P1–P6`) via `vitest` + `fast-check`.
- **GSAP Gothic Glass HUD + 1-Click Zen Mode:** Full-bleed unobstructed 3D viewport with collapsible translucent obsidian-and-gold docks and one-click Markdown Session Chronicle export.

## Quick Start
```bash
npm install
npm run verify   # Runs TypeScript strict check + Vitest fast-check PBT suite
npm run dev      # Launch locally
npm run build    # Production static bundle in dist/
```

## How Kiro Was Used
All application specs, steering rules, agent hooks, custom agent instructions, and feature modules live under `.kiro/` and `src/`:
- `.kiro/specs/nocturne-sanctum/` — EARS `requirements.md`, technical `design.md` with Correctness Properties `P1–P6`, and atomic `tasks.md`
- `.kiro/steering/` — `product.md`, `tech.md`, `gothic-ui-tokens.md`, and `audio-dsp-safety.md`
- `.kiro/hooks/` — `verify-on-agent-stop.json` and `json-syntax-on-save.json`
- `.kiro/agents/sanctum-architect.md` — Dedicated Kiro implementation specialist

## License
MIT — see [LICENSE](./LICENSE).
