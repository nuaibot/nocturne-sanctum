# Requirements Document — Nocturne Sanctum

## 1. Pure Ritual Timer & Arcane Progression Kernel (`src/engine/`)
- **1.1 (Focus & Rest State Machine):** WHEN the user starts, pauses, resets, ticks, or completes a ritual phase (`focus`, `short-break`, `long-break`), THE SYSTEM SHALL deterministically update `remainingSeconds`, `phase`, `isRunning`, `completedSprints`, and `totalFocusMinutes` without negative durations.
- **1.2 (Candle Arc Ignition):** WHEN the user completes a focus sprint or marks a Grimoire task complete, THE SYSTEM SHALL ignite candles monotonically within the strict range `[0, 7]` (`candlesLit = clamp(completedSprints + completedTasks, 0, 7)`).
- **1.3 (Arcane Essence & Relic Unlocks):** WHEN the user completes a focus sprint (`+50` Essence), completes a Grimoire task (`+25` Essence), or banishes a 3D Distraction Wraith (`+15` Essence), THE SYSTEM SHALL accumulate `essence` monotonically and automatically unlock the 4 Mystical Relics at deterministic thresholds:
  - `Obsidian Hourglass` (`25` Essence)
  - `Raven Skull` (`75` Essence)
  - `Spectral Lantern` (`150` Essence)
  - `Philosopher's Crystal` (`250` Essence)
- **1.4 (Task Grimoire CRUD):** WHEN the user adds, toggles, or deletes a task in the Grimoire, THE SYSTEM SHALL trim whitespace, reject blank titles, preserve stable IDs, and recompute `candlesLit`, `essence`, and `relicsUnlocked` deterministically.
- **1.5 (Markdown Session Chronicle Export):** WHEN the user requests a Session Chronicle export, THE SYSTEM SHALL generate a valid Markdown document containing session stats (`completedSprints`, `totalFocusMinutes`, `essence`, `wraithsBanished`, `candlesLit/7`), unlocked relics, and all Grimoire tasks with `[x]` / `[ ]` checkboxes.

## 2. Procedural 4-Channel Binaural & Gothic Soundscape (`src/audio/`)
- **2.1 (Zero-Asset Web Audio DSP):** WHEN the user adjusts any of the 4 mixer sliders (`rain`, `hearth`, `gammaDrone`, `chimes`) or toggles audio on, THE SYSTEM SHALL synthesize continuous rain noise, crackling hearth embers, a 40Hz binaural/modulated gamma focus drone, and resonant gothic chimes through a shared `DynamicsCompressorNode` safety limiter with click-free `setTargetAtTime` ramps.
- **2.2 (Event One-Shot Cues):** WHEN a candle ignites, a wraith is banished, or a sprint completes, THE SYSTEM SHALL play a brief synthesized crystalline bell/chime cue if audio is unlocked and unmuted.

## 3. Bidirectional 3D Chamber Bridge & GSAP Gothic HUD (`src/components/`)
- **3.1 (Full-Bleed 3D Study & `postMessage` Sync):** WHEN `candlesLit`, `phase`, `relicsUnlocked`, or a manual `Summon Wraith` trigger changes, THE SYSTEM SHALL post `{ type: 'SANCTUM_CMD', candlesLit, phase, relicsUnlocked, spawnWraith }` to the embedded `./sanctum-3d/index.html` iframe.
- **3.2 (Inbound 3D Click Handling):** WHEN the 3D chamber posts `{ type: 'SANCTUM_3D_EVENT', event: 'WRAITH_BANISHED' }` or `{ event: 'PROP_CLICKED', prop }`, THE SYSTEM SHALL dispatch `banishWraith` (awarding `+15` Essence and displaying a transient arcane toast) or surface a subtle prop lore whisper.
- **3.3 (Zero-Obstruction GSAP HUD & Zen Mode):** THE SYSTEM SHALL keep the center 3D desk, astrolabe, and moonlit window unobstructed, animate dock entrances and toast transitions with `gsap` (respecting `prefers-reduced-motion`), and provide a 1-click **Zen Mode** toggle to hide side panels and admire/orbit the 3D study full-screen.
