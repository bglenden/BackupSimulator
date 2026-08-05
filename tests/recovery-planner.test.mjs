import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import test from "node:test";
import ts from "typescript";

const compilerOptions = {
  module: ts.ModuleKind.ESNext,
  target: ts.ScriptTarget.ES2022,
};

async function transpiledDataUrl(path, replacements = []) {
  const source = await readFile(new URL(path, import.meta.url), "utf8");
  let output = ts.transpileModule(source, {
    fileName: path,
    compilerOptions,
  }).outputText;
  for (const [needle, replacement] of replacements) {
    output = output.replace(needle, replacement);
  }
  return `data:text/javascript;base64,${Buffer.from(output).toString("base64")}`;
}

const modelUrl = await transpiledDataUrl("../app/simulator-model.ts");
const plannerUrl = await transpiledDataUrl("../app/recovery-planner.ts", [
  [
    'from "./simulator-model"',
    `from ${JSON.stringify(modelUrl)}`,
  ],
]);
const model = await import(modelUrl);
const planner = await import(plannerUrl);

const {
  DEFAULT_RIG_CONFIG,
  advanceRig,
  computeTrailerPlacementError,
  createRigState,
  degreesToRadians,
  getArticulationAngleRad,
  getRigCollisions,
  getTrailerPose,
} = model;
const {
  buildCanonicalGhost,
  planRecovery,
  validateRecoveryPlan,
} = planner;

function assertSuccessful(result) {
  assert.equal(
    result.ok,
    true,
    result.ok ? undefined : `${result.reason}: ${result.message}`,
  );
  return result;
}

test("plans both forward and reverse straight motion with compact controls", () => {
  const start = createRigState();

  for (const speedMps of [0.8, -0.8]) {
    const targetState = advanceRig(
      start,
      { steeringWheelDeg: 0, speedMps },
      4,
    );
    const target = getTrailerPose(targetState);
    const result = assertSuccessful(
      planRecovery(start, target, {
        maxMilliseconds: 1_000,
        maxNodes: 5_000,
      }),
    );

    assert.equal(result.controls.length, 1);
    assert.equal(
      result.controls[0].gear,
      speedMps > 0 ? "forward" : "reverse",
    );
    assert.ok(result.samples.length > 2);
    assert.equal(result.samples[0].gear, "stopped");
    assert.ok(
      computeTrailerPlacementError(result.endState, target).distanceM <=
        result.goalTolerance.positionM,
    );
    const validation = validateRecoveryPlan(result);
    assert.equal(validation.valid, true);
    assert.ok(
      Math.hypot(
        validation.endState.truckRearAxle.x - result.endState.truckRearAxle.x,
        validation.endState.truckRearAxle.y - result.endState.truckRearAxle.y,
      ) < 1e-9,
    );
  }
});

test("finds a pragmatic perpendicular back-in using forward and reverse", () => {
  const start = createRigState();
  const target = {
    position: { x: 3, y: -5 },
    headingRad: Math.PI / 2,
  };
  const result = assertSuccessful(
    planRecovery(start, target, {
      maxMilliseconds: 3_000,
      maxNodes: 30_000,
      searchMarginM: 18,
    }),
  );

  assert.ok(result.stats.gearChanges >= 1);
  assert.ok(result.controls.some((control) => control.gear === "forward"));
  assert.ok(result.controls.some((control) => control.gear === "reverse"));
  assert.ok(
    Math.abs(computeTrailerPlacementError(result.endState, target).headingRad) <=
      result.goalTolerance.headingRad,
  );
  assert.ok(
    result.samples.every(
      (sample) =>
        Math.abs(getArticulationAngleRad(sample.state)) <
        degreesToRadians(DEFAULT_RIG_CONFIG.articulation.criticalAngleDeg),
    ),
  );
  assert.equal(validateRecoveryPlan(result, { searchMarginM: 18 }).valid, true);
});

test("rejects obstacle-crossing paths and cannot accept a blocked target", () => {
  const start = createRigState();
  const targetState = advanceRig(
    start,
    { steeringWheelDeg: 0, speedMps: -0.8 },
    4,
  );
  const target = getTrailerPose(targetState);
  const unobstructed = assertSuccessful(
    planRecovery(start, target, { maxMilliseconds: 1_000 }),
  );
  const pathObstacle = {
    id: "truck-path-blocker",
    kind: "circle",
    center: { x: -1.3, y: 0 },
    radiusM: 0.2,
  };
  const validation = validateRecoveryPlan(unobstructed, {
    obstacles: [pathObstacle],
  });
  assert.equal(validation.valid, false);
  assert.match(validation.reason, /obstacle|unsafe/);

  const targetObstacle = {
    id: "target-blocker",
    kind: "circle",
    center: target.position,
    radiusM: 1.25,
  };
  const blocked = planRecovery(start, target, {
    obstacles: [targetObstacle],
    maxMilliseconds: 1_000,
    maxNodes: 500,
  });
  assert.equal(blocked.ok, false);
  assert.ok(["node-cap", "no-path"].includes(blocked.reason));
  if (blocked.ok) return;
  assert.match(blocked.message, /No .*found/i);
});

test("fine-validates recovery controls for transient collisions", () => {
  const start = {
    truckRearAxle: {
      x: 29.051931015215814,
      y: 7.921598147600889,
    },
    truckHeadingRad: -0.49510795297679633,
    trailerHeadingRad: 0.40739071739003574,
  };
  const obstacle = {
    id: "entry-tree-east",
    kind: "circle",
    center: { x: 26.77, y: 9.45 },
    radiusM: 0.34,
  };
  const input = { steeringWheelDeg: -544, speedMps: 0.8 };
  const durationSeconds = 0.15;
  const endState = advanceRig(start, input, durationSeconds);
  const plan = {
    ok: true,
    targetTrailerAxlePose: getTrailerPose(endState),
    goalTolerance: {
      positionM: 0.01,
      headingRad: degreesToRadians(1),
      finalArticulationRad: degreesToRadians(60),
    },
    controls: [
      {
        gear: "forward",
        speedMps: input.speedMps,
        steeringWheelDeg: input.steeringWheelDeg,
        durationSeconds,
        distanceM: input.speedMps * durationSeconds,
        startSampleIndex: 0,
        endSampleIndex: 1,
      },
    ],
    samples: [{ state: start }],
    endState,
    stats: {
      expandedNodes: 1,
      generatedNodes: 1,
      elapsedMilliseconds: 0,
      closestTrailerDistanceM: 0,
      gearChanges: 0,
    },
  };

  assert.equal(getRigCollisions(endState, [obstacle]).length, 0);
  const validation = validateRecoveryPlan(plan, {
    obstacles: [obstacle],
  });
  assert.equal(validation.valid, false);
  assert.match(validation.reason, /obstacle|unsafe/);
});

test("enforces deterministic node and time caps", () => {
  const start = createRigState();
  const target = { position: { x: 30, y: 20 }, headingRad: Math.PI / 2 };
  const nodeLimited = planRecovery(start, target, {
    clock: () => 0,
    maxMilliseconds: 1_000,
    maxNodes: 1,
  });
  assert.equal(nodeLimited.ok, false);
  assert.equal(nodeLimited.reason, "node-cap");
  assert.equal(nodeLimited.stats.generatedNodes, 1);

  let tick = 0;
  const timeLimited = planRecovery(start, target, {
    clock: () => tick++,
    maxMilliseconds: 2,
    maxNodes: 1_000,
  });
  assert.equal(timeLimited.ok, false);
  assert.equal(timeLimited.reason, "time-cap");
});

test("rejects new critical articulation and can forbid unsafe starts", () => {
  const start = createRigState();
  const targetState = advanceRig(
    start,
    { steeringWheelDeg: 0, speedMps: -0.8 },
    3,
  );
  const target = getTrailerPose(targetState);
  const safePlan = assertSuccessful(
    planRecovery(start, target, { maxMilliseconds: 1_000 }),
  );
  const deliberatelyUnsafe = {
    ...safePlan,
    controls: [
      {
        ...safePlan.controls[0],
        steeringWheelDeg: 10_000,
        durationSeconds: 8,
        distanceM: 6.4,
      },
    ],
  };
  const validation = validateRecoveryPlan(deliberatelyUnsafe);
  assert.equal(validation.valid, false);
  assert.match(validation.reason, /unsafe/);

  const jackknifed = createRigState(
    { x: 0, y: 0 },
    degreesToRadians(60),
    0,
  );
  const forbidden = planRecovery(jackknifed, target, {
    allowUnsafeStartEscape: false,
    maxMilliseconds: 1_000,
  });
  assert.equal(forbidden.ok, false);
  assert.equal(forbidden.reason, "unsafe-start");
});

test("builds and validates a continuous canonical ghost through setup", () => {
  const start = createRigState();
  const setup = advanceRig(
    start,
    { steeringWheelDeg: 0, speedMps: 0.8 },
    2.5,
  );
  const finalState = advanceRig(
    setup,
    { steeringWheelDeg: 0, speedMps: -0.8 },
    5,
  );
  const target = getTrailerPose(finalState);
  const result = buildCanonicalGhost(start, setup, target, {
    maxMilliseconds: 1_000,
    maxNodes: 10_000,
  });

  assert.equal(
    result.ok,
    true,
    result.ok ? undefined : `${result.stage}: ${result.failure.message}`,
  );
  if (!result.ok) return;
  assert.ok(result.setupSampleIndex > 0);
  assert.ok(result.setupSampleIndex < result.ghost.samples.length - 1);
  assert.ok(result.ghost.stats.gearChanges >= 1);
  assert.equal(result.ghost.controls[0].gear, "forward");
  assert.equal(result.ghost.controls.at(-1).gear, "reverse");
  assert.equal(result.validation.valid, true);
  assert.equal(
    getRigCollisions(result.ghost.endState, []).length,
    0,
  );
});
