# Product Steering — Nocturne Sanctum (Kiroween Costume Contest)

## Vision
**Nocturne Sanctum** is a haunting, tactile deep-work Pomodoro sanctuary, Task Grimoire, and 4-Channel Binaural Soundscape Mixer built around a live interactive 3D Haunted Alchemist's Study (`public/sanctum-3d/`).

## Core User Loop
1. **Enter the Sanctum:** Full-bleed interactive 3D Haunted Alchemist Study loads immediately at 60 FPS with drag-to-orbit camera, flickering hearth, moonlit rain window, glowing grimoire, and spinning Arcane Astrolabe.
2. **Inscribe Tasks in the Grimoire:** Add, prioritize, toggle, or delete deep-work tasks (pre-seeded with 3 realistic tasks so judges experience instant utility on first click).
3. **Run Focus & Rest Rituals:** Start a Focus Sprint (`25m` default, plus `5m` Quick Demo / `15m` / `50m` presets and a `1-click Complete Sprint` preview button for hackathon judges). Completing sprints or tasks ignites the **7 ritual candles** (`0..7`), awards **Arcane Essence**, and unlocks the **4 Mystical Relics** (`Obsidian Hourglass`, `Raven Skull`, `Spectral Lantern`, `Philosopher's Crystal`) in real time inside the 3D room.
4. **Banish Distraction Wraiths:** Clicking drifting violet-cyan wraiths in the 3D chamber sends `SANCTUM_3D_EVENT` (`WRAITH_BANISHED`) back to React, awarding bonus `+15` Essence, triggering a gothic chime, and logging the banishment.
5. **Mix Binaural Soundscapes:** Independent 0–100% sliders for **Rain on Stained Glass**, **Hearth Crackling**, **40Hz Gamma Focus Drone**, and **Cathedral Chimes** synthesized 100% procedurally via Web Audio API.
6. **Export Session Chronicle:** Download or copy a clean Markdown Focus Chronicle (`.md`) summarizing completed tasks, focus minutes, essence earned, relics unlocked, and wraiths banished.
