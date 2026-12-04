// ─── TopSanctumBar — Brand crest, 7-candle arc, essence, wraiths, Zen toggle ──

import { useEffect, useRef } from 'react';
import { gsap } from 'gsap';
import { Skull, BookOpen, Moon } from 'lucide-react';
import { DerivedSanctumMetrics, SanctumState } from '../engine/ritualTypes';

interface TopSanctumBarProps {
  state: SanctumState;
  metrics: DerivedSanctumMetrics;
  zenMode: boolean;
  onToggleZen: () => void;
  onOpenChronicle: () => void;
}

/** Seven candles arranged in a subtle arc. */
function CandleArc({ lit }: { lit: number }) {
  // 7 positions, slight arc using translateY
  const positions = [-3, -5, -6, -6, -6, -5, -3];
  return (
    <div className="flex items-end gap-1" aria-label={`${lit} of 7 candles lit`}>
      {positions.map((yOff, i) => {
        const isLit = i < lit;
        return (
          <div
            key={i}
            className="flex flex-col items-center"
            style={{ transform: `translateY(${yOff}px)` }}
          >
            {/* flame */}
            <div
              className={`w-1 h-2 rounded-full mb-0.5 transition-all duration-700 ${
                isLit
                  ? 'bg-amber-300 shadow-[0_0_6px_2px_rgba(251,191,36,0.6)] animate-pulse'
                  : 'bg-zinc-700/50'
              }`}
            />
            {/* taper */}
            <div
              className={`w-1 h-5 rounded-sm transition-colors duration-700 ${
                isLit ? 'bg-amber-200/80' : 'bg-zinc-700/40'
              }`}
            />
          </div>
        );
      })}
    </div>
  );
}

export default function TopSanctumBar({
  state,
  metrics,
  zenMode,
  onToggleZen,
  onOpenChronicle,
}: TopSanctumBarProps) {
  const barRef = useRef<HTMLDivElement>(null);

  // GSAP entrance
  useEffect(() => {
    if (!barRef.current) return;
    if (window.matchMedia('(prefers-reduced-motion: reduce)').matches) return;
    gsap.fromTo(
      barRef.current,
      { y: -48, opacity: 0 },
      { y: 0, opacity: 1, duration: 0.9, ease: 'power3.out', delay: 0.1 },
    );
  }, []);

  return (
    <div
      ref={barRef}
      className={`absolute top-0 left-0 right-0 z-30 flex items-center justify-between px-5 py-3 sanctum-glass transition-opacity duration-500 ${zenMode ? 'opacity-0 pointer-events-none' : 'opacity-100'}`}
    >
      {/* Brand crest */}
      <div className="flex items-center gap-2 select-none">
        <Skull className="w-5 h-5 text-amber-400 opacity-90" strokeWidth={1.5} />
        <span className="font-display text-sm tracking-[0.18em] text-amber-200/90 uppercase">
          Nocturne Sanctum
        </span>
      </div>

      {/* 7-candle arc (centre) */}
      <div className="flex flex-col items-center gap-1">
        <CandleArc lit={metrics.candlesLit} />
        <span className="text-[10px] font-mono text-amber-400/60 tracking-widest">
          {metrics.candlesLit}/7 CANDLES
        </span>
      </div>

      {/* Stats + controls (right) */}
      <div className="flex items-center gap-4">
        {/* Essence */}
        <div className="flex flex-col items-end">
          <span className="text-[10px] text-amber-400/50 tracking-widest font-mono">ESSENCE</span>
          <span className="text-sm font-mono text-amber-300 tabular-nums">{metrics.essence}</span>
        </div>

        {/* Wraiths */}
        <div className="flex flex-col items-end">
          <span className="text-[10px] text-purple-400/50 tracking-widest font-mono">WRAITHS</span>
          <span className="text-sm font-mono text-purple-300 tabular-nums">
            {state.wraithsBanished}
          </span>
        </div>

        {/* Chronicle button */}
        <button
          onClick={onOpenChronicle}
          className="flex items-center gap-1.5 px-2.5 py-1.5 rounded-md border border-amber-500/25 hover:border-amber-400/60 hover:bg-amber-500/15 transition-all duration-200 text-[10px] font-mono tracking-wider text-amber-300/90 uppercase"
          title="Open Chronicle"
          aria-label="Open Chronicle Modal"
        >
          <BookOpen className="w-3.5 h-3.5 text-amber-400" strokeWidth={1.5} />
          Chronicle
        </button>

        {/* Zen toggle */}
        <button
          onClick={onToggleZen}
          className={`flex items-center gap-1.5 px-2.5 py-1.5 rounded-md border transition-all duration-200 text-[10px] font-mono tracking-wider uppercase ${
            zenMode
              ? 'border-purple-400/60 bg-purple-500/20 text-purple-200'
              : 'border-amber-500/25 hover:border-amber-400/60 hover:bg-amber-500/15 text-amber-300/90'
          }`}
          title="Toggle Zen Mode"
          aria-label="Toggle Zen Mode"
        >
          <Moon className="w-3.5 h-3.5" strokeWidth={1.5} />
          Zen
        </button>
      </div>
    </div>
  );
}
