// ─── Nocturne Sanctum — App.tsx ───────────────────────────────────────────────
// Main state orchestration: localStorage persistence, 1s timer interval,
// 3D bridge sync, GSAP entrance choreography, arcane toast notifications.

import { useEffect, useRef, useState, useCallback } from 'react';
import { gsap } from 'gsap';

import {
  SanctumState,
  AudioMixState,
  DEFAULT_SANCTUM_STATE,
  DEFAULT_AUDIO_MIX,
  Sanctum3DEvent,
} from './engine/ritualTypes';
import {
  deriveMetrics,
  tickRitual,
  toggleTimer,
  completeSprint,
  summonAndBanishWraith,
  addTask,
  toggleTask,
  removeTask,
  setFocusDuration,
  resetSession,
} from './engine/ritualKernel';

import { sanctumAudio } from './audio/sanctumAudio';

import SanctumViewport3D, { SanctumViewport3DHandle } from './components/SanctumViewport3D';
import TopSanctumBar from './components/TopSanctumBar';
import RitualTimerDock from './components/RitualTimerDock';
import GrimoireRightDock from './components/GrimoireRightDock';
import ChronicleModal from './components/ChronicleModal';

// ─── LocalStorage helpers ─────────────────────────────────────────────────────

const LS_STATE_KEY = 'nocturne:state';
const LS_AUDIO_KEY = 'nocturne:audio';

function loadState(): SanctumState {
  try {
    const raw = localStorage.getItem(LS_STATE_KEY);
    if (!raw) return DEFAULT_SANCTUM_STATE;
    const parsed = JSON.parse(raw) as SanctumState;
    // Always pause on load — don't resume mid-sprint
    return { ...DEFAULT_SANCTUM_STATE, ...parsed, isRunning: false };
  } catch {
    return DEFAULT_SANCTUM_STATE;
  }
}

function saveState(state: SanctumState) {
  try {
    localStorage.setItem(LS_STATE_KEY, JSON.stringify(state));
  } catch {
    /* quota exceeded — silent fail */
  }
}

function loadAudio(): AudioMixState {
  try {
    const raw = localStorage.getItem(LS_AUDIO_KEY);
    if (!raw) return DEFAULT_AUDIO_MIX;
    return { ...DEFAULT_AUDIO_MIX, ...JSON.parse(raw) } as AudioMixState;
  } catch {
    return DEFAULT_AUDIO_MIX;
  }
}

function saveAudio(mix: AudioMixState) {
  try {
    localStorage.setItem(LS_AUDIO_KEY, JSON.stringify(mix));
  } catch {
    /* silent */
  }
}

// ─── Toast types ──────────────────────────────────────────────────────────────

interface Toast {
  id: number;
  message: string;
  kind: 'info' | 'wraith' | 'relic';
}

let _toastId = 0;

// ─── App ──────────────────────────────────────────────────────────────────────

export default function App() {
  const [state, setState] = useState<SanctumState>(loadState);
  const [audioMix, setAudioMix] = useState<AudioMixState>(loadAudio);
  const [zenMode, setZenMode] = useState(false);
  const [showChronicle, setShowChronicle] = useState(false);
  const [toasts, setToasts] = useState<Toast[]>([]);

  const viewport3DRef = useRef<SanctumViewport3DHandle>(null);
  const appRef = useRef<HTMLDivElement>(null);

  const metrics = deriveMetrics(state);

  // ─── Persist to localStorage ───────────────────────────────────────────────

  useEffect(() => { saveState(state); }, [state]);
  useEffect(() => { saveAudio(audioMix); }, [audioMix]);

  // ─── 1-second timer interval ───────────────────────────────────────────────

  useEffect(() => {
    if (!state.isRunning) return;
    const id = setInterval(() => {
      setState((prev) => {
        const next = tickRitual(prev, 1);
        // Auto-complete sprint when time reaches 0
        if (next.remainingSeconds === 0 && next.phase === 'focus' && prev.remainingSeconds > 0) {
          sanctumAudio.playChimeCue('sprint');
          return completeSprint(next);
        }
        return next;
      });
    }, 1000);
    return () => clearInterval(id);
  }, [state.isRunning]);

  // ─── Sync 3D viewport on metric changes ───────────────────────────────────

  useEffect(() => {
    viewport3DRef.current?.sendCommand({
      candlesLit: metrics.candlesLit,
      phase: metrics.sceneMood,
      relicsUnlocked: metrics.relicsUnlockedCount,
    });
  }, [metrics.candlesLit, metrics.sceneMood, metrics.relicsUnlockedCount]);

  // ─── Apply audio mix whenever it changes ──────────────────────────────────

  useEffect(() => {
    sanctumAudio.applyMix(audioMix);
  }, [audioMix]);

  // ─── GSAP entrance choreography ───────────────────────────────────────────

  useEffect(() => {
    if (!appRef.current) return;
    const reducedMotion = window.matchMedia('(prefers-reduced-motion: reduce)').matches;
    if (reducedMotion) return;

    // Stagger all sanctum-glass panels in
    const panels = appRef.current.querySelectorAll<HTMLElement>('.sanctum-glass');
    gsap.fromTo(
      panels,
      { opacity: 0 },
      { opacity: 1, duration: 1.2, ease: 'power2.out', stagger: 0.12, delay: 0.05 },
    );
  }, []);

  // ─── Toast helper ─────────────────────────────────────────────────────────

  const pushToast = useCallback((message: string, kind: Toast['kind'] = 'info') => {
    const id = ++_toastId;
    setToasts((prev) => [...prev.slice(-4), { id, message, kind }]);
    setTimeout(() => setToasts((prev) => prev.filter((t) => t.id !== id)), 4000);
  }, []);

  // ─── Event messages → toasts ──────────────────────────────────────────────

  useEffect(() => {
    if (state.lastEventMessage) {
      pushToast(state.lastEventMessage, 'info');
    }
  }, [state.lastEventMessage, pushToast]);

  // ─── Relic unlock toasts ──────────────────────────────────────────────────

  const prevRelicsRef = useRef(metrics.relicsUnlockedCount);
  useEffect(() => {
    if (metrics.relicsUnlockedCount > prevRelicsRef.current) {
      sanctumAudio.playChimeCue('relic');
      pushToast('✦ A relic stirs awake in the vault!', 'relic');
    }
    prevRelicsRef.current = metrics.relicsUnlockedCount;
  }, [metrics.relicsUnlockedCount, pushToast]);

  // ─── 3D bridge events ─────────────────────────────────────────────────────

  const handle3DEvent = useCallback((evt: Sanctum3DEvent) => {
    if (evt.event === 'WRAITH_BANISHED') {
      setState((prev) => summonAndBanishWraith(prev));
      sanctumAudio.playChimeCue('wraith');
      pushToast('👻 Wraith banished from the 3D chamber.', 'wraith');
      viewport3DRef.current?.sendCommand({
        candlesLit: metrics.candlesLit,
        phase: metrics.sceneMood,
        relicsUnlocked: metrics.relicsUnlockedCount,
        spawnWraith: false,
      });
    } else if (evt.event === 'PROP_CLICKED') {
      pushToast(`🏺 ${evt.prop ?? 'A relic'} stirs in the sanctum.`, 'info');
    }
  }, [metrics, pushToast]);

  // ─── Action handlers ──────────────────────────────────────────────────────

  const handleToggleTimer = useCallback(async () => {
    // Unlock audio on first gesture
    if (!sanctumAudio.isUnlocked) {
      await sanctumAudio.unlock();
    }
    setState((prev) => toggleTimer(prev));
  }, []);

  const handleCompleteSprint = useCallback(() => {
    setState((prev) => completeSprint(prev));
    sanctumAudio.playChimeCue('sprint');
    pushToast('🕯 Sprint sealed. The circle holds.', 'info');
  }, [pushToast]);

  const handleSummonWraith = useCallback(() => {
    setState((prev) => summonAndBanishWraith(prev));
    sanctumAudio.playChimeCue('wraith');
    pushToast('👻 A wraith has been summoned and banished.', 'wraith');
    // Tell the 3D scene to spawn+banish a wraith
    viewport3DRef.current?.sendCommand({
      candlesLit: metrics.candlesLit,
      phase: metrics.sceneMood,
      relicsUnlocked: metrics.relicsUnlockedCount,
      spawnWraith: true,
    });
  }, [metrics, pushToast]);

  const handleSetDuration = useCallback((minutes: number) => {
    setState((prev) => setFocusDuration(prev, minutes));
  }, []);

  const handleReset = useCallback(() => {
    setState((prev) => resetSession(prev));
    pushToast('🔄 Session reset. The ritual circle is redrawn.', 'info');
  }, [pushToast]);

  const handleAddTask = useCallback((title: string) => {
    setState((prev) => addTask(prev, title));
  }, []);

  const handleToggleTask = useCallback((id: string) => {
    setState((prev) => toggleTask(prev, id));
  }, []);

  const handleRemoveTask = useCallback((id: string) => {
    setState((prev) => removeTask(prev, id));
  }, []);

  const handleAudioMixChange = useCallback(async (mix: AudioMixState) => {
    if (!sanctumAudio.isUnlocked && mix.enabled) {
      await sanctumAudio.unlock();
    }
    setAudioMix(mix);
    sanctumAudio.applyMix(mix);
  }, []);

  // ─── Render ───────────────────────────────────────────────────────────────

  return (
    <div ref={appRef} className="relative w-screen h-screen overflow-hidden bg-[#09070f]">
      {/* Full-bleed 3D chamber */}
      <SanctumViewport3D ref={viewport3DRef} onEvent={handle3DEvent} />

      {/* Top HUD bar */}
      <TopSanctumBar
        state={state}
        metrics={metrics}
        zenMode={zenMode}
        onToggleZen={() => setZenMode((z) => !z)}
        onOpenChronicle={() => setShowChronicle(true)}
      />

      {/* Left timer dock */}
      <RitualTimerDock
        state={state}
        metrics={metrics}
        zenMode={zenMode}
        onToggleTimer={handleToggleTimer}
        onCompleteSprint={handleCompleteSprint}
        onSummonWraith={handleSummonWraith}
        onSetDuration={handleSetDuration}
        onReset={handleReset}
      />

      {/* Right grimoire dock */}
      <GrimoireRightDock
        state={state}
        metrics={metrics}
        audioMix={audioMix}
        zenMode={zenMode}
        onAddTask={handleAddTask}
        onToggleTask={handleToggleTask}
        onRemoveTask={handleRemoveTask}
        onAudioMixChange={handleAudioMixChange}
      />

      {/* Chronicle modal */}
      {showChronicle && (
        <ChronicleModal state={state} onClose={() => setShowChronicle(false)} />
      )}

      {/* Zen mode hint */}
      {zenMode && (
        <div className="absolute bottom-6 left-1/2 -translate-x-1/2 z-40">
          <button
            onClick={() => setZenMode(false)}
            className="text-[10px] font-mono text-amber-400/30 tracking-widest hover:text-amber-400/60 transition-colors duration-300 uppercase"
          >
            ✦ Zen Mode — click to restore HUD ✦
          </button>
        </div>
      )}

      {/* Toast feed */}
      <div
        className="fixed bottom-6 right-6 z-50 flex flex-col gap-2 items-end pointer-events-none"
        aria-live="polite"
        aria-atomic="false"
      >
        {toasts.map((toast) => (
          <div
            key={toast.id}
            className={`px-4 py-2.5 rounded-xl border text-xs font-mono tracking-wide max-w-xs sanctum-glass animate-fade-in-up ${
              toast.kind === 'wraith'
                ? 'border-purple-500/40 text-purple-200/80'
                : toast.kind === 'relic'
                ? 'border-amber-400/60 text-amber-200'
                : 'border-amber-500/25 text-amber-100/70'
            }`}
          >
            {toast.message}
          </div>
        ))}
      </div>
    </div>
  );
}
