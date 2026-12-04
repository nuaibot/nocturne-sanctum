# Web Audio DSP Safety Steering — Nocturne Sanctum

1. **Lazy Gesture Unlock:** Never create or resume `AudioContext` on page load. Initialize/resume `AudioContext` strictly inside user click/pointer handlers (`unlockAudio()`).
2. **Master Safety Limiter:** Route all 4 channels (`rain`, `hearth`, `gammaDrone`, `chimes`) through a shared `DynamicsCompressorNode` (`threshold: -12`, `knee: 18`, `ratio: 6`, `attack: 0.005`, `release: 0.15`) before `ctx.destination` to guarantee zero clipping.
3. **Zero Click/Pop Transitions:** Always use `gain.setTargetAtTime(target, ctx.currentTime, 0.04)` instead of abrupt `gain.value = ...` assignments.
4. **Graceful Teardown:** Provide `dispose()` to stop oscillators/buffer sources and close the `AudioContext` cleanly on unmount.
5. **Headless / SSR Safety:** Guard `window.AudioContext || webkitAudioContext` so calling audio helpers in Node or headless browsers never throws.
