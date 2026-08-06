# Backing Coach maneuver planner

## Why the original planner was replaced

The first planner encoded a named sequence of straight, away, counter-swoop,
and correction controls.  Its reverse controller did not receive the target,
road, pad, or obstacles, so it could only reproduce one memorized maneuver.
That made the displayed setup and backing lines disagree at the handoff and
allowed a visually reversed swoop.

The current planner has one public operation:

```ts
planCampsiteManeuver(request)
```

It either returns a high-resolution, verified maneuver or an explicit failure.
There is no silent fallback to the old recipe.

## Stable direct-shooting formulation

The state is

```text
R = (truck rear-axle x, truck rear-axle y,
     truck heading, trailer heading)
```

For truck rear-axle arc length `s`, road-wheel angle `delta`, wheelbase `W`,
rear-axle-to-hitch distance `a`, trailer hitch-to-axle distance `L`, and
articulation `alpha = truck heading - trailer heading`:

```text
dx/ds              = cos(truck heading)
dy/ds              = sin(truck heading)
d(truck heading)/ds = tan(delta) / W
d(trailer heading)/ds
  = (sin(alpha) - a * tan(delta) / W * cos(alpha)) / L
```

The articulation linearization contains `-alpha / L`, so this forward
coordinate is numerically stable.  By contrast, prescribing a trailer curve
and reconstructing the truck produces an unstable `+alpha / a` mode; small
curve-fit errors grow exponentially.

The no-pull-up topology contains two smooth steering functions:

1. integrate the actual setup forward from the starting state;
2. place an aligned rig at the target and integrate a pull-out forward;
3. require the two complete rig states to meet at one handoff;
4. reverse the pull-out controls and speed for the actual back-in.

Each steering function is a clamped cubic B-spline.  This supplies smooth,
local control without predetermined waypoints or steering angles.

## Best-practice swoop constraint

The scenario intentionally asks for the commonly taught away-then-toward
swoop.  The constraint is measured on the **trailer rear center**, because
that is the real-world observable and the exact point drawn by the coach line:

- the rear center must move a visible distance away from the campsite;
- it must return toward the campsite before the gear change.

The truck path is not used as a proxy.  Trailer lag makes those two conditions
materially different.

## Deterministic solve and certification

Default-rig warm starts are generated offline by
`scripts/solve-campsite-maneuver.py`.  Runtime code never trusts a stored
coefficient set directly:

1. integrate both legs with the current rig geometry;
2. form the four-state handoff Jacobian, choose four well-conditioned dependent
   variables, and project every candidate step onto that equality manifold;
3. apply at most two Newton corrections, then rank feasible candidates
   lexicographically by safety margin before secondary smoothness/length costs;
4. replay the selected path at high spatial resolution through `advanceRig`;
5. verify every sampled truck, trailer body, wheel envelope, and tongue rail.

Certification checks:

- complete-body containment in the road-plus-pad polygon;
- positive road/pad boundary margin;
- obstacle clearance;
- no truck/trailer self-intersection;
- articulation reserve below the warning angle;
- steering-wheel range and configured steering slew;
- continuous handoff;
- final trailer position and heading.

If any check fails, guided coaching is unavailable for that geometry.  Free
driving and guided recovery remain available.

## Executable coaching, not just a plotted curve

The browser coach follows the same integrated samples that produced the
certificate:

- stopped steering transitions advance sequentially with a keyboard/mouse
  tolerance, so discrete wheel input cannot trap the guide between samples;
- after reverse begins, sample progress is parameterized by actual rear-axle
  distance, the same arc-length coordinate used by the planner;
- live creep is capped below the certified sample speed when steering slew is
  limiting;
- a short-horizon model prediction tries nearby wheel corrections against
  `advanceRig` and adds the best correction to the feed-forward wheel target.

That last feedback step matters because trailer reverse dynamics amplify small
human steering errors. It keeps the displayed wheel cue tied to the *current*
rig state while the coach path remains the certified trailer-rear trajectory.

The v1 training levels share one fixed 7.4 m road. They vary pad width,
obstacle clearance, and scoring tolerance; they do not silently substitute a
different road scenario. Editable road geometry remains a future capability.
