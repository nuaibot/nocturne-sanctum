// ─── Nocturne Sanctum — Pure Markdown Session Chronicle Exporter ──────────────

import { SanctumState } from './ritualTypes';
import { deriveMetrics } from './ritualKernel';

/**
 * Generates a Markdown session report for the current Sanctum state.
 * Pure function — no side effects, no DOM dependencies.
 *
 * @param state  The current SanctumState snapshot.
 * @param date   ISO date string, e.g. '2026-12-04'.
 * @returns      Markdown string containing the full chronicle.
 */
export function exportSessionChronicle(state: SanctumState, date: string): string {
  const metrics = deriveMetrics(state);
  const { essence, candlesLit, relicsUnlockedCount, unlockedRelicIds } = metrics;

  const completedTasks = state.tasks.filter((t) => t.completed);
  const pendingTasks = state.tasks.filter((t) => !t.completed);

  const relicList =
    unlockedRelicIds.length > 0
      ? unlockedRelicIds.map((id) => `  - ${id}`).join('\n')
      : '  - *none yet*';

  const completedTaskLines =
    completedTasks.length > 0
      ? completedTasks.map((t) => `  - [x] ${t.title}`).join('\n')
      : '  - *no tasks completed*';

  const pendingTaskLines =
    pendingTasks.length > 0
      ? pendingTasks.map((t) => `  - [ ] ${t.title}`).join('\n')
      : '  - *none pending*';

  const totalFocusFormatted = state.totalFocusMinutes.toFixed(1);

  return [
    `# 🕯 Nocturne Sanctum — Session Chronicle`,
    ``,
    `**Date:** ${date}`,
    ``,
    `---`,
    ``,
    `## Ritual Metrics`,
    ``,
    `| Metric | Value |`,
    `|--------|-------|`,
    `| Essence Accumulated | ${essence} |`,
    `| Candles Lit | ${candlesLit}/7 |`,
    `| Sprints Completed | ${state.completedSprints} |`,
    `| Total Focus Time | ${totalFocusFormatted} min |`,
    `| Wraiths Banished | ${state.wraithsBanished} |`,
    `| Relics Unlocked | ${relicsUnlockedCount}/4 |`,
    ``,
    `---`,
    ``,
    `## Relics Awakened`,
    ``,
    relicList,
    ``,
    `---`,
    ``,
    `## Grimoire — Completed Scrolls`,
    ``,
    completedTaskLines,
    ``,
    `## Grimoire — Pending Scrolls`,
    ``,
    pendingTaskLines,
    ``,
    `---`,
    ``,
    `*Chronicle sealed by the Nocturne Sanctum at the close of the ${date} vigil.*`,
    ``,
  ].join('\n');
}
