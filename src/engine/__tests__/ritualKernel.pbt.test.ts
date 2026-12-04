// ─── Nocturne Sanctum — Property-Based Tests (P1–P6) ─────────────────────────
// Vitest + fast-check: 18+ test cases covering all correctness properties.

import { describe, it, expect } from 'vitest';
import * as fc from 'fast-check';
import {
  SanctumState,
  INITIAL_TASKS,
  DEFAULT_SANCTUM_STATE,
  GrimoireTask,
} from '../ritualTypes';
import {
  deriveMetrics,
  computeEssence,
  tickRitual,
  summonAndBanishWraith,
  addTask,
} from '../ritualKernel';
import { exportSessionChronicle } from '../chronicleExporter';

// ─── Arbitrary helpers ────────────────────────────────────────────────────────

const arbTask = (): fc.Arbitrary<GrimoireTask> =>
  fc.record({
    id: fc.uuid(),
    title: fc.string({ minLength: 1, maxLength: 80 }),
    completed: fc.boolean(),
    createdAt: fc.integer({ min: 0, max: 2_000_000_000_000 }),
  });

const arbSanctumState = (): fc.Arbitrary<SanctumState> =>
  fc.record({
    phase: fc.constantFrom('focus' as const, 'short-break' as const, 'long-break' as const),
    focusDurationMinutes: fc.integer({ min: 1, max: 120 }),
    remainingSeconds: fc.integer({ min: 0, max: 7200 }),
    isRunning: fc.boolean(),
    completedSprints: fc.integer({ min: 0, max: 50 }),
    totalFocusMinutes: fc.float({ min: 0, max: 5000, noNaN: true }),
    wraithsBanished: fc.integer({ min: 0, max: 50 }),
    tasks: fc.array(arbTask(), { minLength: 0, maxLength: 20 }),
    lastEventMessage: fc.option(fc.string({ minLength: 1, maxLength: 200 }), { nil: null }),
  });

// ─── P1: Candle Bounds Invariant ──────────────────────────────────────────────

describe('P1 — Candle Bounds Invariant', () => {
  it('candlesLit is always 0..7 for any arbitrary state', () => {
    fc.assert(
      fc.property(arbSanctumState(), (state) => {
        const { candlesLit } = deriveMetrics(state);
        expect(candlesLit).toBeGreaterThanOrEqual(0);
        expect(candlesLit).toBeLessThanOrEqual(7);
      }),
      { numRuns: 300 },
    );
  });

  it('candlesLit stays in bounds after up to 50 completed sprints', () => {
    fc.assert(
      fc.property(
        fc.integer({ min: 0, max: 50 }),
        fc.integer({ min: 0, max: 50 }),
        (sprints, tasks) => {
          const taskList: GrimoireTask[] = Array.from({ length: tasks }, (_, i) => ({
            id: `t${i}`,
            title: `Task ${i}`,
            completed: true,
            createdAt: Date.now(),
          }));
          const state: SanctumState = {
            ...DEFAULT_SANCTUM_STATE,
            completedSprints: sprints,
            tasks: taskList,
          };
          const { candlesLit } = deriveMetrics(state);
          expect(candlesLit).toBeGreaterThanOrEqual(0);
          expect(candlesLit).toBeLessThanOrEqual(7);
        },
      ),
      { numRuns: 200 },
    );
  });

  it('candlesLit is exactly 7 when essence >= 500', () => {
    const state: SanctumState = { ...DEFAULT_SANCTUM_STATE, completedSprints: 10 }; // 500 essence
    const { essence, candlesLit } = deriveMetrics(state);
    expect(essence).toBeGreaterThanOrEqual(500);
    expect(candlesLit).toBe(7);
  });
});

// ─── P2: Non-Negative Remaining Time ─────────────────────────────────────────

describe('P2 — Non-Negative Remaining Time', () => {
  it('remainingSeconds never goes below 0 after tickRitual', () => {
    fc.assert(
      fc.property(
        arbSanctumState(),
        fc.integer({ min: 0, max: 7200 }),
        (state, seconds) => {
          const running = { ...state, isRunning: true };
          const next = tickRitual(running, seconds);
          expect(next.remainingSeconds).toBeGreaterThanOrEqual(0);
        },
      ),
      { numRuns: 300 },
    );
  });

  it('totalFocusMinutes never decreases after a focus tick', () => {
    fc.assert(
      fc.property(
        arbSanctumState(),
        fc.integer({ min: 0, max: 300 }),
        (state, seconds) => {
          const running = { ...state, isRunning: true, phase: 'focus' as const };
          const next = tickRitual(running, seconds);
          expect(next.totalFocusMinutes).toBeGreaterThanOrEqual(state.totalFocusMinutes);
        },
      ),
      { numRuns: 200 },
    );
  });

  it('tickRitual with seconds=0 is a no-op for time fields', () => {
    fc.assert(
      fc.property(arbSanctumState(), (state) => {
        const running = { ...state, isRunning: true };
        const next = tickRitual(running, 0);
        expect(next.remainingSeconds).toBe(running.remainingSeconds);
        expect(next.totalFocusMinutes).toBeCloseTo(running.totalFocusMinutes, 10);
      }),
      { numRuns: 100 },
    );
  });
});

// ─── P3: Essence & Relic Monotonicity ─────────────────────────────────────────

describe('P3 — Essence & Relic Monotonicity', () => {
  it('completing a sprint strictly increases essence', () => {
    fc.assert(
      fc.property(arbSanctumState(), (state) => {
        const before = computeEssence(state);
        const after = computeEssence({ ...state, completedSprints: state.completedSprints + 1 });
        expect(after).toBeGreaterThan(before);
      }),
      { numRuns: 200 },
    );
  });

  it('completing a task strictly increases essence', () => {
    fc.assert(
      fc.property(arbSanctumState(), (state) => {
        const extraTask: GrimoireTask = {
          id: 'extra',
          title: 'Extra Task',
          completed: true,
          createdAt: Date.now(),
        };
        const before = computeEssence(state);
        const after = computeEssence({ ...state, tasks: [...state.tasks, extraTask] });
        expect(after).toBeGreaterThan(before);
      }),
      { numRuns: 200 },
    );
  });

  it('banishing a wraith strictly increases essence', () => {
    fc.assert(
      fc.property(arbSanctumState(), (state) => {
        const before = computeEssence(state);
        const next = summonAndBanishWraith(state);
        const after = computeEssence(next);
        expect(after).toBeGreaterThan(before);
      }),
      { numRuns: 200 },
    );
  });

  it('relicsUnlockedCount never decreases when essence increases', () => {
    fc.assert(
      fc.property(arbSanctumState(), (state) => {
        const before = deriveMetrics(state).relicsUnlockedCount;
        const after = deriveMetrics({ ...state, completedSprints: state.completedSprints + 1 })
          .relicsUnlockedCount;
        expect(after).toBeGreaterThanOrEqual(before);
        expect(after).toBeGreaterThanOrEqual(0);
        expect(after).toBeLessThanOrEqual(4);
      }),
      { numRuns: 200 },
    );
  });
});

// ─── P4: Blank Task Rejection ─────────────────────────────────────────────────

describe('P4 — Blank Task Rejection', () => {
  it('adding whitespace-only title leaves tasks unchanged', () => {
    fc.assert(
      fc.property(
        arbSanctumState(),
        fc.string().filter((s) => s.trim().length === 0),
        (state, blankTitle) => {
          const before = state.tasks.length;
          const next = addTask(state, blankTitle);
          expect(next.tasks.length).toBe(before);
          expect(next.tasks).toStrictEqual(state.tasks);
        },
      ),
      { numRuns: 200 },
    );
  });

  it('adding a non-blank title always adds exactly one task', () => {
    fc.assert(
      fc.property(
        arbSanctumState(),
        fc.string({ minLength: 1, maxLength: 80 }).filter((s) => s.trim().length > 0),
        (state, title) => {
          const before = state.tasks.length;
          const next = addTask(state, title);
          expect(next.tasks.length).toBe(before + 1);
        },
      ),
      { numRuns: 200 },
    );
  });

  it('adding empty string leaves tasks unchanged', () => {
    const state = { ...DEFAULT_SANCTUM_STATE };
    const next = addTask(state, '');
    expect(next.tasks.length).toBe(state.tasks.length);
  });

  it('adding a string of only spaces leaves tasks unchanged', () => {
    const state = { ...DEFAULT_SANCTUM_STATE };
    const next = addTask(state, '   ');
    expect(next.tasks.length).toBe(state.tasks.length);
  });
});

// ─── P5: Progress Ratio Clamping ─────────────────────────────────────────────

describe('P5 — Progress Ratio Clamping', () => {
  it('progressRatio is always 0..1 for any valid state', () => {
    fc.assert(
      fc.property(arbSanctumState(), (state) => {
        const { progressRatio } = deriveMetrics(state);
        expect(progressRatio).toBeGreaterThanOrEqual(0);
        expect(progressRatio).toBeLessThanOrEqual(1);
      }),
      { numRuns: 300 },
    );
  });

  it('progressRatio is exactly 0 when no time has elapsed', () => {
    fc.assert(
      fc.property(fc.integer({ min: 1, max: 120 }), (minutes) => {
        const state: SanctumState = {
          ...DEFAULT_SANCTUM_STATE,
          focusDurationMinutes: minutes,
          remainingSeconds: minutes * 60,
        };
        expect(deriveMetrics(state).progressRatio).toBe(0);
      }),
      { numRuns: 100 },
    );
  });

  it('progressRatio is exactly 1 when remainingSeconds is 0', () => {
    fc.assert(
      fc.property(fc.integer({ min: 1, max: 120 }), (minutes) => {
        const state: SanctumState = {
          ...DEFAULT_SANCTUM_STATE,
          focusDurationMinutes: minutes,
          remainingSeconds: 0,
        };
        expect(deriveMetrics(state).progressRatio).toBe(1);
      }),
      { numRuns: 100 },
    );
  });
});

// ─── P6: Chronicle Completeness ───────────────────────────────────────────────

describe('P6 — Chronicle Completeness', () => {
  it('chronicle always contains every task title', () => {
    fc.assert(
      fc.property(arbSanctumState(), (state) => {
        const chronicle = exportSessionChronicle(state, '2026-12-04');
        for (const task of state.tasks) {
          expect(chronicle).toContain(task.title);
        }
      }),
      { numRuns: 200 },
    );
  });

  it('chronicle always contains the exact candlesLit/7 string', () => {
    fc.assert(
      fc.property(arbSanctumState(), (state) => {
        const { candlesLit } = deriveMetrics(state);
        const chronicle = exportSessionChronicle(state, '2026-12-04');
        expect(chronicle).toContain(`${candlesLit}/7`);
      }),
      { numRuns: 200 },
    );
  });

  it('chronicle always contains the exact essence count', () => {
    fc.assert(
      fc.property(arbSanctumState(), (state) => {
        const essence = computeEssence(state);
        const chronicle = exportSessionChronicle(state, '2026-12-04');
        expect(chronicle).toContain(String(essence));
      }),
      { numRuns: 200 },
    );
  });

  it('chronicle contains the provided date string', () => {
    fc.assert(
      fc.property(
        arbSanctumState(),
        fc.string({ minLength: 1, maxLength: 20 }),
        (state, date) => {
          const chronicle = exportSessionChronicle(state, date);
          expect(chronicle).toContain(date);
        },
      ),
      { numRuns: 200 },
    );
  });

  it('chronicle for a seeded state includes all INITIAL_TASKS titles', () => {
    const state = DEFAULT_SANCTUM_STATE;
    const chronicle = exportSessionChronicle(state, '2026-12-04');
    for (const task of INITIAL_TASKS) {
      expect(chronicle).toContain(task.title);
    }
  });
});
