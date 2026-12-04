# Devpost Submission — Nocturne Sanctum (Kiroween 2026 — Costume Contest)

## Project Title
**Nocturne Sanctum**

## Tagline (≤ 60 chars)
3D Haunted Alchemist Study, Focus Ritual & Binaural Grimoire

## Category
**Costume Contest**

## Inspiration
Most productivity and Pomodoro timers feel like sterile white spreadsheets — the exact opposite of the calm, immersive state developers and creators crave during deep work. For **Kiroween's Costume Contest**, we asked: *What if your deep-work workspace felt like stepping inside a living, moonlit haunted alchemist's study that physically responds to every focus sprint you complete?*

## What It Does
**Nocturne Sanctum** transforms everyday focus rituals into an atmospheric 3D sanctuary:
- **Living 3D Haunted Alchemist Chamber:** Drag-to-orbit interactive 3D gothic study (`Google Labs Pillowfort` + custom Three.js/WebGL bridge) complete with volumetric moonlight shafts, a flickering hearth fireplace, glowing potion bookshelves, an illuminated open Grimoire, 7 brass candlesticks, a spinning Arcane Astrolabe, and 4 stone relic pedestals.
- **Ritual Focus & Rest Timer (`5m` / `15m` / `25m` / `50m`):** Starting a Focus Ritual warms the chamber in amber candlelight and accelerates the spinning Astrolabe; completing sprints or tasks monotonically ignites the **7 ritual candles**, awards **Arcane Essence**, and physically materializes **4 Mystical Relics** (`Obsidian Hourglass`, `Raven Skull`, `Spectral Lantern`, `Philosopher's Crystal`) in the 3D scene.
- **Click-to-Banish Distraction Wraiths:** Translucent violet-cyan Distraction Wraiths drift across the chamber; clicking any wraith shatters it into golden sparks and sends a live `SANCTUM_3D_EVENT` back to React, awarding `+15` bonus Arcane Essence and triggering a crystalline chime.
- **Zero-Asset 4-Channel Binaural Soundscape Mixer:** Synthesizes **Rain on Stained Glass**, **Hearth Crackling**, **40Hz Gamma Focus Drone**, and **Cathedral Chimes** live in the browser via the Web Audio API routed through a `DynamicsCompressorNode` safety limiter.
- **GSAP Gothic Glass HUD + Zen Mode + Markdown Chronicle Export:** Slim translucent obsidian-and-gold docks keep the 3D centerpiece unobstructed, with a 1-click **Zen Mode** and one-click **Markdown Session Chronicle (`.md`)** export.

## How We Built It (Kiro Spec-Driven Development)
We architected **Nocturne Sanctum** using Kiro's full spec-driven workflow (`.kiro/` committed in full):
- **EARS Specs (`.kiro/specs/nocturne-sanctum/`):** Formalized all timer, candle, relic, audio, and 3D `postMessage` bridge contracts in `requirements.md`, exact TypeScript interfaces & Correctness Properties `P1–P6` in `design.md`, and a 5-step atomic execution plan in `tasks.md`.
- **Workspace Steering (`.kiro/steering/`):** Enforced pure deterministic Node-testable state kernels (`tech.md`), zero-obstruction floating glass tokens (`gothic-ui-tokens.md`), and click-free `DynamicsCompressorNode` Web Audio safety (`audio-dsp-safety.md`).
- **Agent Hooks & Custom Agent (`.kiro/hooks/`, `.kiro/agents/sanctum-architect.md`):** Automated `npm run verify` (`tsc --noEmit` + Vitest `fast-check` Property-Based Tests) on every agent stop and JSON syntax validation on save.

## Built With
`Kiro`, `React 19`, `TypeScript`, `Vite`, `Tailwind CSS`, `GSAP`, `Three.js`, `Web Audio API`, `Vitest`, `fast-check`, `Google Labs Pillowfort`
