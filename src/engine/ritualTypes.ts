// ─── Nocturne Sanctum — Shared Types & Constants ──────────────────────────────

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
  candlesLit: number;        // strictly 0..7
  relicsUnlockedCount: number; // strictly 0..4
  unlockedRelicIds: RelicDefinition['id'][];
  sceneMood: SceneMood;
  completedTasksCount: number;
  progressRatio: number;     // strictly 0..1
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
  rain: number;        // 0..1
  hearth: number;      // 0..1
  gammaDrone: number;  // 0..1
  chimes: number;      // 0..1
}

// ─── Relic Definitions ────────────────────────────────────────────────────────

export const RELIC_DEFINITIONS: RelicDefinition[] = [
  {
    id: 'hourglass',
    name: 'The Alchemist\'s Hourglass',
    thresholdEssence: 50,
    lore: 'Forged in the first sprint, its sands count the hours stolen from the mundane world.',
  },
  {
    id: 'raven-skull',
    name: 'Raven Skull of Augury',
    thresholdEssence: 150,
    lore: 'The raven saw the fracture between realms and left its skull as a waypoint for lost scholars.',
  },
  {
    id: 'spectral-lantern',
    name: 'Spectral Lantern',
    thresholdEssence: 300,
    lore: 'Burns with ghost-light harvested from every wraith you have banished. Never goes dark.',
  },
  {
    id: 'philosopher-crystal',
    name: 'Philosopher\'s Crystal',
    thresholdEssence: 500,
    lore: 'The final transmutation. All prior relics fold into this shard of pure concentrated focus.',
  },
];

// ─── Pre-seeded Grimoire Tasks ─────────────────────────────────────────────────

export const INITIAL_TASKS: GrimoireTask[] = [
  { id: 'task-seed-1', title: 'Transcribe the forbidden codex', completed: false, createdAt: 1700000001000 },
  { id: 'task-seed-2', title: 'Distil the essence of three chapters', completed: false, createdAt: 1700000002000 },
  { id: 'task-seed-3', title: 'Catalogue the astral specimens', completed: false, createdAt: 1700000003000 },
  { id: 'task-seed-4', title: 'Sharpen the alchemical notation', completed: false, createdAt: 1700000004000 },
  { id: 'task-seed-5', title: 'Bind the loose vellum scrolls', completed: false, createdAt: 1700000005000 },
];

// ─── Default initial state ─────────────────────────────────────────────────────

export const DEFAULT_SANCTUM_STATE: SanctumState = {
  phase: 'focus',
  focusDurationMinutes: 25,
  remainingSeconds: 25 * 60,
  isRunning: false,
  completedSprints: 0,
  totalFocusMinutes: 0,
  wraithsBanished: 0,
  tasks: INITIAL_TASKS,
  lastEventMessage: null,
};

// ─── Default audio mix ────────────────────────────────────────────────────────

export const DEFAULT_AUDIO_MIX: AudioMixState = {
  enabled: false,
  muted: false,
  rain: 0.5,
  hearth: 0.4,
  gammaDrone: 0.3,
  chimes: 0.2,
};
