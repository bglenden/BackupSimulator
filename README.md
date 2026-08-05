# Backing Coach

Practice the geometry before you reach the campsite.

Backing Coach is a top-down trailer-backing simulator calibrated by default for
a 2017 Ford F-150 SuperCab with a 145-inch wheelbase and a 2021 Expedition 2.0
trailer. It uses low-speed truck-and-trailer kinematics in metres and radians,
while presenting familiar imperial measurements in the interface.

## Features

- direct, multi-turn steering-wheel control with a realistic steering ratio
- hold-to-move `W` and `S` controls that stop on release
- driver- and passenger-side 90-degree campsite scenarios
- Learn, Practice, and Challenge geometry
- gradual scoop/back-in coach path, live trajectory, and optional hand-position coaching
- collision and jackknife pauses with rewind and planned recovery
- scorecards, personal bests, replay, and browser-local practice history
- one editable browser-local custom rig profile

## Run locally

Requires Node.js `>=22.13.0`.

```bash
npm install
npm run dev
```

## Verify

```bash
npm run lint
npm test
node --test tests/simulator-model.test.mjs tests/recovery-planner.test.mjs
```

The site is built with vinext for the Sites hosting runtime. Browser-local
storage is used for settings and progress; no database or object storage is
required.
