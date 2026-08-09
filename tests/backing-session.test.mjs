import assert from "node:assert/strict";
import { mkdtemp, readFile, readdir, writeFile } from "node:fs/promises";
import { tmpdir } from "node:os";
import { join } from "node:path";
import test from "node:test";
import ts from "typescript";

const appDirectory = new URL("../app/", import.meta.url);
const compiledDirectory = await mkdtemp(join(tmpdir(), "backing-session-test-"));
for (const fileName of await readdir(appDirectory)) {
  if (!fileName.endsWith(".ts")) continue;
  const source = await readFile(new URL(fileName, appDirectory), "utf8");
  const output = ts.transpileModule(source, {
    fileName,
    compilerOptions: {
      module: ts.ModuleKind.ESNext,
      target: ts.ScriptTarget.ES2022,
    },
  }).outputText.replaceAll(/(from\s+["']\.\/[^"']+)(["'])/g, "$1.js$2");
  await writeFile(join(compiledDirectory, fileName.replace(/\.ts$/, ".js")), output);
}

const model = await import(new URL(`file://${compiledDirectory}/simulator-model.js`));
const session = await import(new URL(`file://${compiledDirectory}/backing-session.js`));

const stateAt = (x, y = 0) => ({
  truckRearAxle: { x, y },
  truckHeadingRad: 0,
  trailerHeadingRad: 0,
});

const makeScenario = (tutorial = false) => ({
  difficulty: "learn",
  side: "passenger",
  sideSign: 1,
  roadCenterY: 0,
  roadWidthM: 10,
  pad: { x: 15, y: -4, width: 20, height: 8 },
  targetPose: { position: { x: 28, y: 0 }, headingRad: 0 },
  drivableArea: [
    { x: -20, y: -20 },
    { x: 40, y: -20 },
    { x: 40, y: 20 },
    { x: -20, y: 20 },
  ],
  setupRearAxle: { x: 2, y: 0 },
  startState: stateAt(0),
  obstacles: [],
  tutorial,
});

const makeManeuverPlan = () => ({
  ok: true,
  maneuver: {
    samples: [
      { timeSeconds: 0, phase: "setup", gear: "forward", state: stateAt(0), steeringWheelDeg: 0, trailerRearCenter: { x: -4, y: 0 } },
      { timeSeconds: 1, phase: "setup", gear: "forward", state: stateAt(1), steeringWheelDeg: 90, trailerRearCenter: { x: -3, y: 0 } },
      { timeSeconds: 2, phase: "setup", gear: "stopped", state: stateAt(2), steeringWheelDeg: 90, trailerRearCenter: { x: -2, y: 0 } },
      { timeSeconds: 3, phase: "backing", gear: "reverse", state: stateAt(2), steeringWheelDeg: -90, trailerRearCenter: { x: -2, y: 0 } },
      { timeSeconds: 4, phase: "backing", gear: "reverse", state: stateAt(1), steeringWheelDeg: -90, trailerRearCenter: { x: -3, y: 0 } },
    ],
    segments: [],
    reversalSampleIndex: 2,
    endState: stateAt(1),
    certificate: {},
  },
});

const createSession = (overrides = {}) =>
  session.createBackingSession({
    scenario: makeScenario(),
    maneuverPlan: makeManeuverPlan(),
    config: model.DEFAULT_RIG_CONFIG,
    mode: "guided",
    tutorialActive: false,
    maximumWheelTurnsPerSecond: 0.25,
    ...overrides,
  });

test("manual direction is a select-to-move, select-again-to-stop command", () => {
  const backing = createSession();
  backing.dispatch({ type: "select-manual-direction", direction: -1 });
  assert.equal(backing.getSnapshot().controls.direction, -1);
  backing.dispatch({ type: "select-manual-direction", direction: -1 });
  assert.equal(backing.getSnapshot().controls.direction, 0);
});

test("manual steering obeys wheel lock without creating an automation target", () => {
  const backing = createSession();
  backing.dispatch({ type: "set-wheel", wheelDeg: 900 });
  assert.equal(
    backing.getSnapshot().controls.wheelDeg,
    model.maximumSteeringWheelAngleDeg(model.DEFAULT_RIG_CONFIG.steering),
  );
  assert.equal(backing.getSnapshot().controls.steeringTargetDeg, null);
});

test("stationary steering does not move the guide cursor or invent a new path", () => {
  const backing = createSession();
  const before = backing.getSnapshot().guidance;
  backing.dispatch({ type: "set-wheel", wheelDeg: 180 });
  backing.advance(0.1);
  const after = backing.getSnapshot().guidance;
  assert.equal(after.sampleIndex, before.sampleIndex);
  assert.equal(after.rawWheelTargetDeg, before.rawWheelTargetDeg);
  assert.deepEqual(backing.getSnapshot().rigState, makeScenario().startState);
});

test("demo uses the session steering slew and drive command path", () => {
  const backing = createSession();
  backing.dispatch({ type: "start-demo", fast: true });
  backing.advance(0.1);
  const snapshot = backing.getSnapshot();
  assert.equal(snapshot.demo.active, true);
  assert.equal(snapshot.controls.wheelDeg, 9);
  assert.equal(snapshot.controls.direction, 1);
  assert.notDeepEqual(snapshot.rigState, makeScenario().startState);
});

test("tutorial progression is session-owned", () => {
  const backing = createSession({ scenario: makeScenario(true), tutorialActive: true });
  assert.equal(backing.getSnapshot().tutorial.step, 0);
  backing.dispatch({ type: "set-wheel", wheelDeg: 40 });
  assert.equal(backing.getSnapshot().tutorial.step, 1);
});

test("attempt trace retention is derived from duration and sampling period", () => {
  const backing = createSession({
    traceSampleIntervalSeconds: 0.1,
    traceRetentionSeconds: 0.5,
    traceEvictionSeconds: 0.2,
  });
  backing.dispatch({ type: "select-manual-direction", direction: 1 });
  for (let index = 0; index < 20; index += 1) backing.advance(0.1);
  assert.ok(backing.getSnapshot().frames.length <= 6);
});

test("identical command and time sequences produce identical snapshots", () => {
  const first = createSession();
  const second = createSession();
  for (const backing of [first, second]) {
    backing.dispatch({ type: "set-wheel", wheelDeg: 120 });
    backing.dispatch({ type: "select-manual-direction", direction: -1 });
    for (let index = 0; index < 10; index += 1) backing.advance(0.04);
  }
  assert.deepEqual(first.getSnapshot(), second.getSnapshot());
});
