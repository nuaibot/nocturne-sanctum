// ─── Nocturne Sanctum — Pure Deterministic Ritual Kernel ──────────────────────
// Zero DOM dependencies. All functions are pure and referentially transparent.

import {
  SanctumState,
  DerivedSanctumMetrics,
  GrimoireTask,
  RitualPhase,
  RELIC_DEFINITIONS,
  DEFAULT_SANCTUM_STATE,
} from './ritualTypes';

// ─── Essence Scoring ──────────────────────────────────────────────────────────

const ESSENCE_PER_SPRINT = 50;
const ESSENCE_PER_TASK = 25;
const ESSENCE_PER_WRAITH = 15;

export function computeEssence(state: SanctumState): number {
  const completedTasks = state.tasks.filter((t) => t.completed).length;
  return (
    state.completedSprints * ESSENCE_PER_SPRINT +
    completedTasks * ESSENCE_PER_TASK +
    state.wraithsBanished * ESSENCE_PER_WRAITH
  );
}

// ─── Candle Arc (0..7) ────────────────────────────────────────────────────────

export function computeCandlesLit(essence: number): number {
  // Each relic threshold crossed lights 1-2 more candles; we distribute evenly across 500 essence.
  // Simple: candles = floor(essence / 500 * 7) clamped to [0, 7].
  const raw = Math.floor((essence / 500) * 7);
  return Math.min(7, Math.max(0, raw));
}

// ─── Relic Unlocks ────────────────────────────────────────────────────────────

export function computeUnlockedRelics(essence: number): {
  relicsUnlockedCount: number;
  unlockedRelicIds: DerivedSanctumMetrics['unlockedRelicIds'];
} {
  const unlocked = RELIC_DEFINITIONS.filter((r) => essence >= r.thresholdEssence);
  return {
    relicsUnlockedCount: Math.min(4, unlocked.length),
    unlockedRelicIds: unlocked.map((r) => r.id) as DerivedSanctumMetrics['unlockedRelicIds'],
  };
}

// ─── Scene Mood ───────────────────────────────────────────────────────────────

export function computeSceneMood(state: SanctumState): import('./ritualTypes').SceneMood {
  if (!state.isRunning && state.completedSprints === 0) return 'idle';
  if (state.phase === 'focus') return 'focus';
  return 'break';
}

// ─── Progress Ratio (0..1) ────────────────────────────────────────────────────

export function computeProgressRatio(state: SanctumState): number {
  const totalSeconds = state.focusDurationMinutes * 60;
  if (totalSeconds <= 0) return 0;
  const elapsed = totalSeconds - state.remainingSeconds;
  const ratio = elapsed / totalSeconds;
  return Math.min(1, Math.max(0, ratio));
}

// ─── Derive All Metrics ───────────────────────────────────────────────────────

export function deriveMetrics(state: SanctumState): DerivedSanctumMetrics {
  const essence = computeEssence(state);
  const candlesLit = computeCandlesLit(essence);
  const { relicsUnlockedCount, unlockedRelicIds } = computeUnlockedRelics(essence);
  const sceneMood = computeSceneMood(state);
  const completedTasksCount = state.tasks.filter((t) => t.completed).length;
  const progressRatio = computeProgressRatio(state);

  return {
    essence,
    candlesLit,
    relicsUnlockedCount,
    unlockedRelicIds,
    sceneMood,
    completedTasksCount,
    progressRatio,
  };
}

// ─── Actions (pure reducers) ──────────────────────────────────────────────────

/** Tick the timer by `seconds` (must be >= 0). Clamps remainingSeconds to 0. */
export function tickRitual(state: SanctumState, seconds: number): SanctumState {
  if (seconds < 0) return state;
  if (!state.isRunning) return state;
  const next = Math.max(0, state.remainingSeconds - seconds);
  const elapsed = (state.remainingSeconds - next) / 60; // minutes elapsed this tick
  return {
    ...state,
    remainingSeconds: next,
    totalFocusMinutes:
      state.phase === 'focus'
        ? state.totalFocusMinutes + elapsed
        : state.totalFocusMinutes,
  };
}

/** Start or stop the timer. */
export function toggleTimer(state: SanctumState): SanctumState {
  return { ...state, isRunning: !state.isRunning };
}

/** Complete the current focus sprint; advances phase and tallies metrics. */
export function completeSprint(state: SanctumState): SanctumState {
  const newSprints = state.completedSprints + 1;
  const isLongBreak = newSprints % 4 === 0;
  const nextPhase: RitualPhase = isLongBreak ? 'long-break' : 'short-break';
  const breakMinutes = isLongBreak ? 15 : 5;
  return {
    ...state,
    completedSprints: newSprints,
    totalFocusMinutes: state.totalFocusMinutes + state.focusDurationMinutes,
    phase: nextPhase,
    remainingSeconds: breakMinutes * 60,
    isRunning: false,
    lastEventMessage: isLongBreak
      ? `Long rest earned — ${newSprints} sprints complete.`
      : `Sprint ${newSprints} sealed. Rest the mind.`,
  };
}

/** Return from break to a fresh focus sprint. */
export function beginNextSprint(state: SanctumState, focusDurationMinutes?: number): SanctumState {
  const duration = focusDurationMinutes ?? state.focusDurationMinutes;
  return {
    ...state,
    phase: 'focus',
    focusDurationMinutes: duration,
    remainingSeconds: duration * 60,
    isRunning: false,
    lastEventMessage: 'The ritual circle is re-drawn. Focus.',
  };
}

/** Banish a wraith — increments counter and fires an event message. */
export function summonAndBanishWraith(state: SanctumState): SanctumState {
  return {
    ...state,
    wraithsBanished: state.wraithsBanished + 1,
    lastEventMessage: 'A wraith is banished. Its essence feeds the sanctum.',
  };
}

/** Add a task. Rejects blank / whitespace-only titles — returns state unchanged. */
export function addTask(state: SanctumState, title: string): SanctumState {
  if (!title || title.trim().length === 0) return state;
  const task: GrimoireTask = {
    id: `task-${Date.now()}-${Math.random().toString(36).slice(2, 7)}`,
    title: title.trim(),
    completed: false,
    createdAt: Date.now(),
  };
  return { ...state, tasks: [...state.tasks, task] };
}

/** Toggle the completed state of a task by id. */
export function toggleTask(state: SanctumState, id: string): SanctumState {
  return {
    ...state,
    tasks: state.tasks.map((t) => (t.id === id ? { ...t, completed: !t.completed } : t)),
  };
}

/** Remove a task by id. */
export function removeTask(state: SanctumState, id: string): SanctumState {
  return { ...state, tasks: state.tasks.filter((t) => t.id !== id) };
}

/** Set the focus duration (in minutes) for the next sprint. */
export function setFocusDuration(state: SanctumState, minutes: number): SanctumState {
  if (minutes <= 0) return state;
  return {
    ...state,
    focusDurationMinutes: minutes,
    remainingSeconds: minutes * 60,
    phase: 'focus',
    isRunning: false,
  };
}

/** Reset the entire session to defaults (but preserve tasks). */
export function resetSession(state: SanctumState): SanctumState {
  return {
    ...DEFAULT_SANCTUM_STATE,
    tasks: state.tasks,
  };
}
