# Nocturne Sanctum — Verification & Handoff Guide

## Verification Commands
```bash
npm run verify   # tsc --noEmit && vitest run
npm run build    # tsc --noEmit && vite build --base=./
```

## Kiro IDE Execution Prompt (Step 2)
Open `d:\antigravity_projects\Random Projects\nocturne-sanctum` in **Kiro Desktop IDE**, click **Trust Workspace**, and run:
```text
Execute all 5 tasks in #spec:nocturne-sanctum (.kiro/specs/nocturne-sanctum/tasks.md) sequentially in a single clean pass. Follow every exact file path and TypeScript interface in design.md, do not modify package.json or install extra packages, and ensure `npm run verify` and `npm run build` pass with 0 errors.
```
