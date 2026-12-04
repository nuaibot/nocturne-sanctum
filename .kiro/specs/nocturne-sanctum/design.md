# Technical Design — Nocturne Sanctum

## 1. Exact File Layout
```text
src/
  engine/
    ritualTypes.ts               # All shared types, constants, Relic definitions, Bridge message types
    ritualKernel.ts              # Pure deterministic reducer & selectors (zero DOM)
    chronicleExporter.ts         # Pure Markdown session report generator
    __tests__/
      ritualKernel.pbt.test.ts   # Vitest + fast-check Property-Based Tests (P1-P6)
  audio/
    sanctumAudio.ts              # Procedural 4-channel Web Audio synth + DynamicsCompressorNode
  components/
    SanctumViewport3D.tsx        # Full-bleed ./sanctum-3d/index.html iframe + postMessage bridge
    TopSanctumBar.tsx            # Brand crest, 7-candle arc, essence, wraiths, Zen toggle, Chronicle modal trigger
    RitualTimerDock.tsx          # Left dock: SVG progress dial, controls, presets (5/25/50m), Complete Sprint & Summon Wraith
    GrimoireRightDock.tsx        # Right dock with 3 tabs: Grimoire Tasks, 4-Ch Soundscape Mixer, 4 Relics Vault
    ChronicleModal.tsx           # Copy / Download .md Session Chronicle modal
  App.tsx                        # Main state orchestration, localStorage persistence, GSAP entrance, toast feed
```

## 2. Core TypeScript Interfaces (`src/engine/ritualTypes.ts`)
```ts
export type RitualPhase = 'focus' | 'short-break' | 'long-break';
export type SceneMood = 'idle' | 'focus' | 'break';

export interface GrimoireTask {
  id: string;
  title: string;
  completed: boolean;
  createdAt: number;
}

export interface RelicDefinition {
  id: 'hourglass' | 'raven-skull' | 'spectral-lantern' | 'philosopher-crystal';
  name: string;
  thresholdEssence: number;
  lore: string;
}

export interface SanctumState {
  phase: RitualPhase;
  focusDurationMinutes: number;
  remainingSeconds: number;
  isRunning: boolean;
  completedSprints: number;
  totalFocusMinutes: number;
  wraithsBanished: number;
  tasks: GrimoireTask[];
  lastEventMessage: string | null;
}

export interface DerivedSanctumMetrics {
  essence: number;
  candlesLit: number; // strictly 0..7
  relicsUnlockedCount: number; // strictly 0..4
  unlockedRelicIds: RelicDefinition['id'][];
  sceneMood: SceneMood;
  completedTasksCount: number;
  progressRatio: number; // strictly 0..1
}

export interface Sanctum3DCommand {
  type: 'SANCTUM_CMD';
  candlesLit: number;
  phase: SceneMood;
  relicsUnlocked: number;
  spawnWraith?: boolean;
}

export interface Sanctum3DEvent {
  type: 'SANCTUM_3D_EVENT';
  event: 'WRAITH_BANISHED' | 'PROP_CLICKED';
  prop?: string;
}

export interface AudioMixState {
  enabled: boolean;
  muted: boolean;
  rain: number;       // 0..1
  hearth: number;     // 0..1
  gammaDrone: number; // 0..1
  chimes: number;     // 0..1
}
```

## 3. Correctness Properties (`src/engine/__tests__/ritualKernel.pbt.test.ts`)
- **P1 (Candle Bounds Invariant):** For any arbitrary sequence of sprints (`0..50`) and tasks (`0..50`), `0 <= deriveMetrics(state).candlesLit <= 7`.
- **P2 (Non-Negative Remaining Time):** For any number of `tickRitual(state, seconds)` calls (`seconds >= 0`), `remainingSeconds >= 0` and `totalFocusMinutes >= previous.totalFocusMinutes`.
- **P3 (Essence & Relic Monotonicity):** Adding a completed sprint (`+50`), completing a task (`+25`), or banishing a wraith (`+15`) strictly increases `essence` and never decreases `relicsUnlockedCount` (`0..4`).
- **P4 (Blank Task Rejection):** Adding any whitespace-only task string leaves `state.tasks` unchanged.
- **P5 (Progress Ratio Clamping):** For any valid `SanctumState`, `0 <= deriveMetrics(state).progressRatio <= 1`.
- **P6 (Chronicle Completeness):** `exportSessionChronicle(state, '2026-12-04')` always contains every task title, exact `candlesLit/7`, and exact `essence` count.
