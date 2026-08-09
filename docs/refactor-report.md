# Backing-session refactor report

## Context and scope

The simulator had accumulated physics, controls, demo automation, rendering,
path adaptation, persistence, and attempt bookkeeping in one 4,981-line React
component. Several retired coaching planners still existed beside the current
certified campsite planner, and the renderer received six copied path arrays.

This refactor consolidates the live simulation and campsite coaching
capabilities. It intentionally does not retain compatibility adapters for old
settings or deleted planner APIs.

The pre-refactor source is preserved by the annotated git tag
`pre-refactor-backing-session-b2d0d70` at commit
`b2d0d70385d0717c2c1d50870bfdd121d1da917d`.

## Architecture before and after

Before:

- `BackingCoachApp` held physics, collision checks, trace retention, metrics,
  controls, demo bridges, path tracking, and nearly 1,000 lines of canvas code.
- manual and demo actions reached the same behavior through separate UI paths;
- campsite guidance was copied into setup/backing state, steering, and point
  arrays, while an older coaching planner and canonical-ghost recovery path
  remained available;
- steering feedback selected among a tuned list of discrete offsets.

After:

- `backing-session.ts` is the authoritative command/advance/snapshot boundary
  for guidance tracking, demo and recovery progression, tutorial progression,
  physical steering and speed slew, rig integration, safety stops, placement,
  metrics, pull-ups, rewind, and a bounded copy-on-write attempt trace;
- manual and demo driving dispatch the same `BackingSessionCommand` union;
- React receives one immutable session snapshot at the UI publication cadence;
  it no longer mutates guidance or demo state while rendering;
- `simulator-canvas.ts` owns rendering behind one `renderSimulator` operation;
- `backing-coach-controls.tsx` owns the cohesive setup and direct-driving
  surfaces, including the wheel-wrap canvas effect;
- `maneuver-guidance.ts` owns continuous model-based tracking using local
  sensitivity and a bounded least-squares correction;
- `practice-model.ts` owns rig presets, scenario construction, persistence
  validation, placement rules, and scoring policy;
- the validated `CampsiteManeuverResult` flows directly through the app and
  renderer; planner failure stays an explicit failure;
- settings from any obsolete schema version reset to current defaults instead
  of entering migration branches.

## Measured structural change

| Measure | Before | After |
| --- | ---: | ---: |
| `BackingCoachApp.tsx` lines | 4,981 | 1,791 |
| React `useRef` calls | 49 | 5 |
| React `useState` calls | 45 | 27 |
| Backing-session public exports | 0 | 4 |
| Runtime TypeScript lines (`app`) | 10,078 | 9,190 |
| TypeScript plus test lines (`app`, `tests`) | 13,166 | 12,163 |

The composition root is 3,190 lines smaller, and the complete codebase is 1,003
code lines smaller after adding the session, renderer, controls, guidance, and
focused tests. The app component remains the UI composition root; all live
simulation state now belongs to the session instead of mirrored React refs.

## Deleted and folded paths

- removed the old campsite coaching-guide and backing-guide builders and their
  steering-target helper;
- removed canonical-ghost recovery generation and its private data types;
- removed the robustness compatibility alias;
- removed dead replanned-ghost state and drawing;
- removed the obsolete coaching sample-interval constant;
- removed synthetic demo keyboard events and steering-slider keyboard control;
- removed pre-v3 settings migration branches;
- replaced duplicated `GhostPath` arrays with the certified maneuver result;
- replaced discrete feedback offsets and their filter/hysteresis constants with
  one continuous local model correction.

## Migration

The React composition root uses only the `BackingSession` command, advance, and
snapshot boundary for live behavior. Session internals call the focused
guidance, demo-control, recovery, physics, and campsite-planner modules. There
is no compatibility shim. Persisted settings whose version is not exactly
version 3 are discarded and recreated from current defaults.

## Verification

Focused engine, guidance, demo-controller, recovery-planner, and physics tests
cover:

- manual and demo motion through the same session command state;
- physical steering slew without target snapping;
- stationary steering without guide-cursor or ideal-path drift;
- tutorial and recovery progression inside the session;
- manual steering and true model-derived wheel lock;
- bounded trace retention and deterministic replay;
- continuous nearby-state steering corrections;
- gear-transition waiting and same-gear continuous motion;
- campsite and recovery planning plus collision/articulation behavior.

Final verification:

- `npm run test:unit`: production build plus 42/42 unit and server-render tests;
- `npm run lint`: zero errors and zero warnings;
- `npm run test:e2e`: 39 passed and 7 intentionally skipped across the laptop
  and embedded-browser projects, including phone fit, stationary guidance,
  smooth physical-rate steering, fast demo placement, recovery, and the
  complete canonical back-in;
- `tsc --noEmit` reports only the repository's three pre-existing Cloudflare
  ambient-type gaps (`cloudflare:workers`, `Fetcher`, and `D1Database`), with no
  application or test type errors.

This repository has no benchmark suite, so this refactor makes no quantitative
runtime-performance claim.
