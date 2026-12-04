// ─── RitualTimerDock — Left dock: SVG dial, controls, presets, sprint actions ──

import { useEffect, useRef } from 'react';
import { gsap } from 'gsap';
import { Play, Pause, RotateCcw, Zap, Ghost } from 'lucide-react';
import { SanctumState, DerivedSanctumMetrics } from '../engine/ritualTypes';

interface RitualTimerDockProps {
  state: SanctumState;
  metrics: DerivedSanctumMetrics;
  zenMode: boolean;
  onToggleTimer: () => void;
  onCompleteSprint: () => void;
  onSummonWraith: () => void;
  onSetDuration: (minutes: number) => void;
  onReset: () => void;
}

const PRESETS = [5, 25, 50] as const;

/** SVG circular progress dial */
function ProgressDial({ ratio, phase }: { ratio: number; phase: SanctumState['phase'] }) {
  const size = 160;
  const stroke = 7;
  const r = (size - stroke) / 2;
  const circumference = 2 * Math.PI * r;
  const dashOffset = circumference * (1 - ratio);

  const colorMap = {
    focus: 'stroke-amber-400',
    'short-break': 'stroke-emerald-400',
    'long-break': 'stroke-purple-400',
  };

  return (
    <svg
      width={size}
      height={size}
      viewBox={`0 0 ${size} ${size}`}
      className="drop-shadow-[0_0_12px_rgba(251,191,36,0.3)] -rotate-90"
      aria-hidden="true"
    >
      {/* Track */}
      <circle
        cx={size / 2}
        cy={size / 2}
        r={r}
        fill="none"
        stroke="rgba(255,255,255,0.06)"
        strokeWidth={stroke}
      />
      {/* Progress */}
      <circle
        cx={size / 2}
        cy={size / 2}
        r={r}
        fill="none"
        strokeWidth={stroke}
        strokeLinecap="round"
        strokeDasharray={circumference}
        strokeDashoffset={dashOffset}
        className={`${colorMap[phase]} transition-all duration-1000`}
      />
    </svg>
  );
}

function formatTime(seconds: number): string {
  const m = Math.floor(seconds / 60);
  const s = seconds % 60;
  return `${String(m).padStart(2, '0')}:${String(s).padStart(2, '0')}`;
}

export default function RitualTimerDock({
  state,
  metrics,
  zenMode,
  onToggleTimer,
  onCompleteSprint,
  onSummonWraith,
  onSetDuration,
  onReset,
}: RitualTimerDockProps) {
  const dockRef = useRef<HTMLDivElement>(null);

  useEffect(() => {
    if (!dockRef.current) return;
    if (window.matchMedia('(prefers-reduced-motion: reduce)').matches) return;
    gsap.fromTo(
      dockRef.current,
      { x: -64, opacity: 0 },
      { x: 0, opacity: 1, duration: 0.95, ease: 'power3.out', delay: 0.25 },
    );
  }, []);

  const phaseLabel = {
    focus: 'FOCUS RITUAL',
    'short-break': 'SHORT REST',
    'long-break': 'LONG REST',
  }[state.phase];

  return (
    <div
      ref={dockRef}
      className={`absolute left-4 top-1/2 -translate-y-1/2 z-30 w-52 flex flex-col items-center gap-4 py-5 px-4 sanctum-glass rounded-2xl transition-opacity duration-500 ${zenMode ? 'opacity-0 pointer-events-none' : 'opacity-100'}`}
    >
      {/* Phase label */}
      <span className="text-[10px] tracking-[0.22em] text-amber-400/60 font-mono uppercase">
        {phaseLabel}
      </span>

      {/* Dial */}
      <div className="relative flex items-center justify-center">
        <ProgressDial ratio={metrics.progressRatio} phase={state.phase} />
        {/* Centre time */}
        <div className="absolute flex flex-col items-center">
          <span className="text-2xl font-mono tabular-nums text-amber-100 leading-none">
            {formatTime(state.remainingSeconds)}
          </span>
          <span className="text-[9px] font-mono text-amber-400/50 mt-1 tracking-widest">
            {state.focusDurationMinutes}m RITUAL
          </span>
        </div>
      </div>

      {/* Play / Pause */}
      <button
        onClick={onToggleTimer}
        className={`flex items-center justify-center w-12 h-12 rounded-full border-2 transition-all duration-200 ${
          state.isRunning
            ? 'border-amber-400/70 bg-amber-400/15 text-amber-300 hover:bg-amber-400/25'
            : 'border-amber-500/40 bg-amber-500/10 text-amber-400 hover:bg-amber-500/20 hover:border-amber-500/70'
        }`}
        aria-label={state.isRunning ? 'Pause ritual' : 'Begin ritual'}
      >
        {state.isRunning ? (
          <Pause className="w-5 h-5" strokeWidth={2} />
        ) : (
          <Play className="w-5 h-5 ml-0.5" strokeWidth={2} />
        )}
      </button>

      {/* Preset buttons */}
      <div className="flex gap-2">
        {PRESETS.map((min) => (
          <button
            key={min}
            onClick={() => onSetDuration(min)}
            className={`px-2 py-1 rounded text-[10px] font-mono tracking-wider border transition-all duration-150 ${
              state.focusDurationMinutes === min && state.phase === 'focus'
                ? 'border-amber-400/70 bg-amber-400/15 text-amber-300'
                : 'border-amber-500/20 text-amber-400/50 hover:border-amber-500/50 hover:text-amber-400'
            }`}
            aria-label={`Set ${min} minute ritual`}
          >
            {min}m
          </button>
        ))}
      </div>

      {/* Divider */}
      <div className="w-full h-px bg-amber-500/15" />

      {/* Complete Sprint */}
      <button
        onClick={onCompleteSprint}
        className="flex items-center gap-2 w-full justify-center px-3 py-2 rounded-lg border border-amber-500/30 hover:border-amber-500/60 hover:bg-amber-500/10 text-amber-300/80 hover:text-amber-200 text-xs tracking-wider transition-all duration-200"
        aria-label="Complete current sprint"
      >
        <Zap className="w-3.5 h-3.5" strokeWidth={2} />
        Complete Sprint
      </button>

      {/* Summon Wraith */}
      <button
        onClick={onSummonWraith}
        className="flex items-center gap-2 w-full justify-center px-3 py-2 rounded-lg border border-purple-500/30 hover:border-purple-500/60 hover:bg-purple-500/10 text-purple-300/80 hover:text-purple-200 text-xs tracking-wider transition-all duration-200"
        aria-label="Summon and banish a wraith"
      >
        <Ghost className="w-3.5 h-3.5" strokeWidth={1.5} />
        Summon Wraith
      </button>

      {/* Reset */}
      <button
        onClick={onReset}
        className="flex items-center gap-1 text-[10px] text-zinc-500 hover:text-zinc-400 transition-colors duration-200"
        aria-label="Reset session"
      >
        <RotateCcw className="w-3 h-3" strokeWidth={2} />
        Reset Session
      </button>

      {/* Sprint count */}
      <span className="text-[10px] font-mono text-amber-400/40 tracking-widest">
        {state.completedSprints} SPRINTS SEALED
      </span>
    </div>
  );
}
