// ─── Nocturne Sanctum — Procedural 4-Channel Web Audio Synthesizer ────────────
// Lazy gesture-unlock, DynamicsCompressorNode master limiter, smooth ramps via
// setTargetAtTime, one-shot chime cue playback.

import { AudioMixState } from '../engine/ritualTypes';

// ─── SanctumAudioEngine ───────────────────────────────────────────────────────

export class SanctumAudioEngine {
  private ctx: AudioContext | null = null;
  private masterGain: GainNode | null = null;
  private compressor: DynamicsCompressorNode | null = null;

  // Channel gain nodes (created once context is live)
  private rainGain: GainNode | null = null;
  private hearthGain: GainNode | null = null;
  private gammaGain: GainNode | null = null;
  private chimesGain: GainNode | null = null;

  // Oscillator / noise sources
  private rainSource: AudioBufferSourceNode | null = null;
  private hearthSource: AudioBufferSourceNode | null = null;
  private gammaOsc: OscillatorNode | null = null;
  private chimesOsc: OscillatorNode | null = null;

  private unlocked = false;
  private started = false;

  // ─── Lazy initialisation (requires user gesture) ──────────────────────────

  private async init(): Promise<void> {
    if (this.ctx) return;

    this.ctx = new AudioContext();

    // Master compressor / limiter
    this.compressor = this.ctx.createDynamicsCompressor();
    this.compressor.threshold.setValueAtTime(-18, this.ctx.currentTime);
    this.compressor.knee.setValueAtTime(10, this.ctx.currentTime);
    this.compressor.ratio.setValueAtTime(6, this.ctx.currentTime);
    this.compressor.attack.setValueAtTime(0.003, this.ctx.currentTime);
    this.compressor.release.setValueAtTime(0.25, this.ctx.currentTime);

    // Master gain
    this.masterGain = this.ctx.createGain();
    this.masterGain.gain.setValueAtTime(0.72, this.ctx.currentTime);

    this.compressor.connect(this.masterGain);
    this.masterGain.connect(this.ctx.destination);

    // Per-channel gain nodes
    this.rainGain = this.ctx.createGain();
    this.hearthGain = this.ctx.createGain();
    this.gammaGain = this.ctx.createGain();
    this.chimesGain = this.ctx.createGain();

    for (const g of [this.rainGain, this.hearthGain, this.gammaGain, this.chimesGain]) {
      g.gain.setValueAtTime(0, this.ctx.currentTime);
      g.connect(this.compressor);
    }

    // Build sources
    this.rainSource = this.buildPinkNoise(this.rainGain);
    this.hearthSource = this.buildHearthNoise(this.hearthGain);
    this.gammaOsc = this.buildGammaOsc(this.gammaGain);
    this.chimesOsc = this.buildChimesOsc(this.chimesGain);
  }

  // ─── Noise Buffer Builders ────────────────────────────────────────────────

  /** Pink-ish noise for rain channel using a simple IIR approximation. */
  private buildPinkNoise(destination: GainNode): AudioBufferSourceNode {
    const ctx = this.ctx!;
    const bufLen = ctx.sampleRate * 4; // 4-second loop
    const buffer = ctx.createBuffer(1, bufLen, ctx.sampleRate);
    const data = buffer.getChannelData(0);

    // Paul Kellett's pink noise algorithm (simplified)
    let b0 = 0, b1 = 0, b2 = 0, b3 = 0, b4 = 0, b5 = 0, b6 = 0;
    for (let i = 0; i < bufLen; i++) {
      const white = Math.random() * 2 - 1;
      b0 = 0.99886 * b0 + white * 0.0555179;
      b1 = 0.99332 * b1 + white * 0.0750759;
      b2 = 0.96900 * b2 + white * 0.1538520;
      b3 = 0.86650 * b3 + white * 0.3104856;
      b4 = 0.55000 * b4 + white * 0.5329522;
      b5 = -0.7616 * b5 - white * 0.0168980;
      data[i] = (b0 + b1 + b2 + b3 + b4 + b5 + b6 + white * 0.5362) * 0.11;
      b6 = white * 0.115926;
    }

    const src = ctx.createBufferSource();
    src.buffer = buffer;
    src.loop = true;
    src.connect(destination);
    src.start();
    return src;
  }

  /** Low-frequency hearth rumble — brown noise filtered low. */
  private buildHearthNoise(destination: GainNode): AudioBufferSourceNode {
    const ctx = this.ctx!;
    const bufLen = ctx.sampleRate * 3;
    const buffer = ctx.createBuffer(1, bufLen, ctx.sampleRate);
    const data = buffer.getChannelData(0);

    let last = 0;
    for (let i = 0; i < bufLen; i++) {
      const white = Math.random() * 2 - 1;
      last = (last + 0.02 * white) / 1.02;
      data[i] = last * 3.5;
    }

    // Low-pass filter to warm it up
    const filter = ctx.createBiquadFilter();
    filter.type = 'lowpass';
    filter.frequency.setValueAtTime(300, ctx.currentTime);
    filter.Q.setValueAtTime(0.5, ctx.currentTime);
    filter.connect(destination);

    const src = ctx.createBufferSource();
    src.buffer = buffer;
    src.loop = true;
    src.connect(filter);
    src.start();
    return src;
  }

  /** 40 Hz binaural gamma-range drone oscillator. */
  private buildGammaOsc(destination: GainNode): OscillatorNode {
    const ctx = this.ctx!;
    const osc = ctx.createOscillator();
    osc.type = 'sine';
    osc.frequency.setValueAtTime(40, ctx.currentTime); // 40 Hz gamma
    osc.connect(destination);
    osc.start();
    return osc;
  }

  /** High, airy chimes oscillator (triangle wave at ~880 Hz with tremolo). */
  private buildChimesOsc(destination: GainNode): OscillatorNode {
    const ctx = this.ctx!;
    // Tremolo LFO
    const lfo = ctx.createOscillator();
    const lfoGain = ctx.createGain();
    lfo.frequency.setValueAtTime(3.5, ctx.currentTime); // 3.5 Hz tremolo
    lfoGain.gain.setValueAtTime(0.3, ctx.currentTime);
    lfo.connect(lfoGain);

    const tremoloGain = ctx.createGain();
    tremoloGain.gain.setValueAtTime(1, ctx.currentTime);
    lfoGain.connect(tremoloGain.gain);
    tremoloGain.connect(destination);

    const osc = ctx.createOscillator();
    osc.type = 'triangle';
    osc.frequency.setValueAtTime(880, ctx.currentTime);
    osc.connect(tremoloGain);
    osc.start();
    lfo.start();
    return osc;
  }

  // ─── Public API ───────────────────────────────────────────────────────────

  /** Must be called from a user-gesture handler (click, keydown, etc.). */
  async unlock(): Promise<void> {
    if (this.unlocked) return;
    await this.init();
    if (this.ctx?.state === 'suspended') {
      await this.ctx.resume();
    }
    this.unlocked = true;
    this.started = true;
  }

  /** Apply a full AudioMixState snapshot, smoothly ramping all channels. */
  applyMix(mix: AudioMixState): void {
    if (!this.ctx || !this.unlocked) return;
    const t = this.ctx.currentTime;
    const timeConstant = 0.4; // seconds for exponential approach

    const target = mix.enabled && !mix.muted ? 1 : 0;
    // Master mute
    this.masterGain?.gain.setTargetAtTime(target * 0.72, t, timeConstant);

    if (mix.enabled && !mix.muted) {
      this.rainGain?.gain.setTargetAtTime(mix.rain * 0.8, t, timeConstant);
      this.hearthGain?.gain.setTargetAtTime(mix.hearth * 0.6, t, timeConstant);
      this.gammaGain?.gain.setTargetAtTime(mix.gammaDrone * 0.15, t, timeConstant);
      this.chimesGain?.gain.setTargetAtTime(mix.chimes * 0.25, t, timeConstant);
    } else {
      this.rainGain?.gain.setTargetAtTime(0, t, timeConstant);
      this.hearthGain?.gain.setTargetAtTime(0, t, timeConstant);
      this.gammaGain?.gain.setTargetAtTime(0, t, timeConstant);
      this.chimesGain?.gain.setTargetAtTime(0, t, timeConstant);
    }
  }

  /**
   * Play a one-shot chime cue (e.g., sprint complete / wraith banished).
   * Uses a brief sine-tone envelope so no extra samples are needed.
   */
  playChimeCue(type: 'sprint' | 'wraith' | 'relic' = 'sprint'): void {
    if (!this.ctx || !this.unlocked) return;
    const ctx = this.ctx;
    const t = ctx.currentTime;

    const freqMap = { sprint: 528, wraith: 396, relic: 741 };
    const durMap  = { sprint: 1.2, wraith: 0.9, relic: 2.0 };

    const freq = freqMap[type];
    const dur  = durMap[type];

    const osc = ctx.createOscillator();
    const env = ctx.createGain();

    osc.type = 'sine';
    osc.frequency.setValueAtTime(freq, t);
    // Slight detuned harmonic for richness
    const osc2 = ctx.createOscillator();
    osc2.type = 'triangle';
    osc2.frequency.setValueAtTime(freq * 1.5, t);

    env.gain.setValueAtTime(0, t);
    env.gain.linearRampToValueAtTime(0.18, t + 0.03);
    env.gain.setTargetAtTime(0, t + 0.08, dur * 0.3);

    osc.connect(env);
    osc2.connect(env);
    env.connect(this.compressor!);

    osc.start(t);
    osc2.start(t);
    osc.stop(t + dur + 0.05);
    osc2.stop(t + dur + 0.05);
  }

  /** Suspend (pause) audio without destroying the context. */
  suspend(): void {
    this.ctx?.suspend();
  }

  /** Resume a previously suspended context. */
  resume(): void {
    this.ctx?.resume();
  }

  /** Fully destroy the engine and release all resources. */
  dispose(): void {
    try {
      this.rainSource?.stop();
      this.hearthSource?.stop();
      this.gammaOsc?.stop();
      this.chimesOsc?.stop();
    } catch {
      // sources may already be stopped
    }
    this.ctx?.close();
    this.ctx = null;
    this.unlocked = false;
    this.started = false;
  }

  get isUnlocked(): boolean {
    return this.unlocked;
  }

  get isStarted(): boolean {
    return this.started;
  }
}

// ─── Singleton instance ───────────────────────────────────────────────────────

export const sanctumAudio = new SanctumAudioEngine();
