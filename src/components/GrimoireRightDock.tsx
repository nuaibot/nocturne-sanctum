// ─── GrimoireRightDock — 3-tab right dock: Tasks, Soundscape, Relics ─────────

import { useEffect, useRef, useState } from 'react';
import { gsap } from 'gsap';
import { ScrollText, Music2, Gem, Plus, Trash2, Check } from 'lucide-react';
import {
  SanctumState,
  DerivedSanctumMetrics,
  AudioMixState,
  RELIC_DEFINITIONS,
} from '../engine/ritualTypes';

type TabId = 'grimoire' | 'soundscape' | 'relics';

interface GrimoireRightDockProps {
  state: SanctumState;
  metrics: DerivedSanctumMetrics;
  audioMix: AudioMixState;
  zenMode: boolean;
  onAddTask: (title: string) => void;
  onToggleTask: (id: string) => void;
  onRemoveTask: (id: string) => void;
  onAudioMixChange: (mix: AudioMixState) => void;
}

// ─── Grimoire Tab ─────────────────────────────────────────────────────────────

function GrimoireTab({
  state,
  onAddTask,
  onToggleTask,
  onRemoveTask,
}: Pick<GrimoireRightDockProps, 'state' | 'onAddTask' | 'onToggleTask' | 'onRemoveTask'>) {
  const [input, setInput] = useState('');

  const handleAdd = () => {
    if (input.trim()) {
      onAddTask(input.trim());
      setInput('');
    }
  };

  return (
    <div className="flex flex-col h-full gap-3">
      {/* Input */}
      <div className="flex gap-2">
        <input
          type="text"
          value={input}
          onChange={(e) => setInput(e.target.value)}
          onKeyDown={(e) => e.key === 'Enter' && handleAdd()}
          placeholder="New scroll…"
          className="flex-1 bg-black/30 border border-amber-500/20 rounded-lg px-3 py-2 text-xs text-amber-100 placeholder:text-amber-400/30 focus:outline-none focus:border-amber-500/50 transition-colors"
          aria-label="New grimoire task"
        />
        <button
          onClick={handleAdd}
          className="p-2 rounded-lg border border-amber-500/30 hover:border-amber-500/60 hover:bg-amber-500/10 text-amber-400 transition-all duration-150"
          aria-label="Add task"
        >
          <Plus className="w-3.5 h-3.5" strokeWidth={2} />
        </button>
      </div>

      {/* Task list */}
      <div className="flex-1 overflow-y-auto sanctum-scroll flex flex-col gap-1.5 pr-1">
        {state.tasks.length === 0 && (
          <p className="text-center text-xs text-amber-400/30 mt-4">The grimoire awaits your first scroll.</p>
        )}
        {state.tasks.map((task) => (
          <div
            key={task.id}
            className={`flex items-start gap-2 px-3 py-2 rounded-lg border transition-all duration-200 group ${
              task.completed
                ? 'border-amber-500/15 bg-amber-500/5 opacity-60'
                : 'border-amber-500/20 bg-black/20 hover:border-amber-500/40'
            }`}
          >
            <button
              onClick={() => onToggleTask(task.id)}
              className={`mt-0.5 w-4 h-4 rounded-sm border flex-shrink-0 flex items-center justify-center transition-all duration-150 ${
                task.completed
                  ? 'border-amber-400/60 bg-amber-400/20'
                  : 'border-amber-500/30 hover:border-amber-400/60'
              }`}
              aria-label={task.completed ? 'Mark incomplete' : 'Mark complete'}
            >
              {task.completed && <Check className="w-2.5 h-2.5 text-amber-400" strokeWidth={2.5} />}
            </button>

            <span
              className={`flex-1 text-xs leading-relaxed ${
                task.completed ? 'line-through text-amber-400/50' : 'text-amber-100/85'
              }`}
            >
              {task.title}
            </span>

            <button
              onClick={() => onRemoveTask(task.id)}
              className="opacity-0 group-hover:opacity-100 transition-opacity duration-150 text-zinc-600 hover:text-red-400"
              aria-label={`Remove task: ${task.title}`}
            >
              <Trash2 className="w-3 h-3" strokeWidth={1.5} />
            </button>
          </div>
        ))}
      </div>
    </div>
  );
}

// ─── Soundscape Tab ───────────────────────────────────────────────────────────

interface ChannelSliderProps {
  label: string;
  value: number;
  onChange: (v: number) => void;
  color: string;
}

const SLIDER_ACCENT: Record<string, string> = {
  blue: 'accent-sky-400',
  orange: 'accent-orange-400',
  purple: 'accent-violet-400',
  amber: 'accent-amber-400',
};

function ChannelSlider({ label, value, onChange, color }: ChannelSliderProps) {
  return (
    <div className="flex flex-col gap-1.5">
      <div className="flex justify-between items-center">
        <span className="text-[10px] tracking-widest font-mono text-amber-300/80">{label}</span>
        <span className="text-[10px] font-mono text-amber-300/70 tabular-nums">
          {Math.round(value * 100)}%
        </span>
      </div>
      <input
        type="range"
        min={0}
        max={1}
        step={0.01}
        value={value}
        onChange={(e) => onChange(parseFloat(e.target.value))}
        className={`w-full h-1.5 rounded-full cursor-pointer bg-zinc-800 ${SLIDER_ACCENT[color] ?? 'accent-amber-400'}`}
        aria-label={`${label} volume`}
      />
    </div>
  );
}

function SoundscapeTab({
  audioMix,
  onAudioMixChange,
}: Pick<GrimoireRightDockProps, 'audioMix' | 'onAudioMixChange'>) {
  const update = (patch: Partial<AudioMixState>) =>
    onAudioMixChange({ ...audioMix, ...patch });

  return (
    <div className="flex flex-col gap-5">
      {/* Master toggle */}
      <div className="flex items-center justify-between px-1">
        <span className="text-xs text-amber-200/70 tracking-wide">Sanctum Soundscape</span>
        <button
          onClick={() => update({ enabled: !audioMix.enabled })}
          className={`relative w-10 h-5 rounded-full border transition-all duration-200 ${
            audioMix.enabled
              ? 'border-amber-400/60 bg-amber-400/20'
              : 'border-zinc-600/40 bg-zinc-800/40'
          }`}
          aria-label="Toggle soundscape"
          role="switch"
          aria-checked={audioMix.enabled}
        >
          <span
            className={`absolute top-0.5 h-4 w-4 rounded-full transition-all duration-200 ${
              audioMix.enabled ? 'left-5 bg-amber-400' : 'left-0.5 bg-zinc-600'
            }`}
          />
        </button>
      </div>

      {/* Mute toggle */}
      <div className="flex items-center justify-between px-1">
        <span className="text-xs text-amber-200/50 tracking-wide">Mute All</span>
        <button
          onClick={() => update({ muted: !audioMix.muted })}
          className={`text-[10px] font-mono px-2 py-1 rounded border transition-all duration-150 ${
            audioMix.muted
              ? 'border-red-400/50 bg-red-400/10 text-red-400'
              : 'border-zinc-600/30 text-zinc-500 hover:border-zinc-500'
          }`}
          aria-pressed={audioMix.muted}
        >
          {audioMix.muted ? 'MUTED' : 'LIVE'}
        </button>
      </div>

      <div className="w-full h-px bg-amber-500/10" />

      {/* Channel sliders */}
      <ChannelSlider
        label="🌧 RAIN"
        value={audioMix.rain}
        onChange={(v) => update({ rain: v })}
        color="blue"
      />
      <ChannelSlider
        label="🔥 HEARTH"
        value={audioMix.hearth}
        onChange={(v) => update({ hearth: v })}
        color="orange"
      />
      <ChannelSlider
        label="〜 GAMMA DRONE"
        value={audioMix.gammaDrone}
        onChange={(v) => update({ gammaDrone: v })}
        color="purple"
      />
      <ChannelSlider
        label="🔔 CHIMES"
        value={audioMix.chimes}
        onChange={(v) => update({ chimes: v })}
        color="amber"
      />
    </div>
  );
}

// ─── Relics Tab ───────────────────────────────────────────────────────────────

function RelicsTab({ metrics }: Pick<GrimoireRightDockProps, 'metrics'>) {
  return (
    <div className="flex flex-col gap-3">
      <p className="text-[10px] text-amber-400/40 tracking-wide text-center">
        {metrics.relicsUnlockedCount}/4 RELICS AWAKENED
      </p>
      {RELIC_DEFINITIONS.map((relic) => {
        const unlocked = metrics.unlockedRelicIds.includes(relic.id);
        return (
          <div
            key={relic.id}
            className={`px-3 py-2.5 rounded-xl border transition-all duration-500 ${
              unlocked
                ? 'border-amber-400/50 bg-amber-500/10 shadow-[0_0_16px_rgba(245,158,11,0.12)]'
                : 'border-zinc-700/40 bg-zinc-900/40 opacity-80'
            }`}
          >
            <div className="flex items-center gap-2 mb-1">
              <Gem
                className={`w-3.5 h-3.5 flex-shrink-0 ${unlocked ? 'text-amber-400' : 'text-zinc-500'}`}
                strokeWidth={1.5}
              />
              <span
                className={`text-xs font-display tracking-wider ${
                  unlocked ? 'text-amber-200' : 'text-zinc-300'
                }`}
              >
                {relic.name}
              </span>
            </div>
            <p className={`text-[10px] leading-relaxed ${unlocked ? 'text-amber-100/75' : 'text-zinc-400/80'}`}>
              {unlocked ? relic.lore : `Requires ${relic.thresholdEssence} essence to awaken.`}
            </p>
          </div>
        );
      })}
    </div>
  );
}

// ─── Main Component ───────────────────────────────────────────────────────────

const TABS: { id: TabId; icon: typeof ScrollText; label: string }[] = [
  { id: 'grimoire', icon: ScrollText, label: 'Grimoire' },
  { id: 'soundscape', icon: Music2, label: 'Soundscape' },
  { id: 'relics', icon: Gem, label: 'Relics' },
];

export default function GrimoireRightDock(props: GrimoireRightDockProps) {
  const { state, metrics, audioMix, zenMode, onAddTask, onToggleTask, onRemoveTask, onAudioMixChange } = props;
  const [activeTab, setActiveTab] = useState<TabId>('grimoire');
  const dockRef = useRef<HTMLDivElement>(null);

  useEffect(() => {
    if (!dockRef.current) return;
    if (window.matchMedia('(prefers-reduced-motion: reduce)').matches) return;
    gsap.fromTo(
      dockRef.current,
      { x: 64, opacity: 0 },
      { x: 0, opacity: 1, duration: 0.95, ease: 'power3.out', delay: 0.3 },
    );
  }, []);

  return (
    <div
      ref={dockRef}
      className={`absolute right-4 top-1/2 -translate-y-1/2 z-30 w-64 flex flex-col sanctum-glass rounded-2xl overflow-hidden transition-opacity duration-500 ${zenMode ? 'opacity-0 pointer-events-none' : 'opacity-100'}`}
      style={{ maxHeight: 'calc(100vh - 120px)' }}
    >
      {/* Tab bar */}
      <div className="flex border-b border-amber-500/15">
        {TABS.map(({ id, icon: Icon, label }) => (
          <button
            key={id}
            onClick={() => setActiveTab(id)}
            className={`flex-1 flex flex-col items-center gap-1 py-3 text-[9px] tracking-widest font-mono transition-all duration-200 ${
              activeTab === id
                ? 'text-amber-300 border-b-2 border-amber-400/60 -mb-px bg-amber-500/5'
                : 'text-amber-400/40 hover:text-amber-400/70'
            }`}
            aria-label={label}
          >
            <Icon className="w-3.5 h-3.5" strokeWidth={1.5} />
            {label.toUpperCase()}
          </button>
        ))}
      </div>

      {/* Tab content */}
      <div className="flex-1 overflow-y-auto sanctum-scroll p-4" style={{ minHeight: 0 }}>
        {activeTab === 'grimoire' && (
          <GrimoireTab
            state={state}
            onAddTask={onAddTask}
            onToggleTask={onToggleTask}
            onRemoveTask={onRemoveTask}
          />
        )}
        {activeTab === 'soundscape' && (
          <SoundscapeTab audioMix={audioMix} onAudioMixChange={onAudioMixChange} />
        )}
        {activeTab === 'relics' && <RelicsTab metrics={metrics} />}
      </div>
    </div>
  );
}
