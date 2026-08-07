import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import test from "node:test";
import ts from "typescript";

const source = await readFile(
  new URL("../app/guided-demo-controller.ts", import.meta.url),
  "utf8",
);
const { outputText } = ts.transpileModule(source, {
  fileName: "guided-demo-controller.ts",
  compilerOptions: {
    module: ts.ModuleKind.ESNext,
    target: ts.ScriptTarget.ES2022,
  },
});
const controller = await import(
  `data:text/javascript;base64,${Buffer.from(outputText).toString("base64")}`
);

const {
  computeGuidedDemoControl,
  computeGuidedDemoSteeringTarget,
} = controller;

test("keeps moving in the requested gear while steering catches up", () => {
  const control = computeGuidedDemoControl({
    currentWheelDeg: -180,
    targetWheelDeg: 90,
    rawTargetWheelDeg: 150,
    gear: "reverse",
    previousMovingGear: "reverse",
    fastRequested: true,
  });

  assert.equal(control.steeringDirection, 1);
  assert.equal(control.driveDirection, -1);
  assert.equal(
    control.fastMotion,
    false,
    "large steering error should reduce speed instead of stopping",
  );
  assert.equal(
    control.speedScale,
    0.25,
    "large steering error should use a controlled crawl, not an almost-stall",
  );
});

test("waits at a forward-to-reverse transition until the new steering setpoint is reached", () => {
  const control = computeGuidedDemoControl({
    currentWheelDeg: -360,
    targetWheelDeg: -340,
    rawTargetWheelDeg: -270,
    gear: "reverse",
    previousMovingGear: "forward",
    fastRequested: true,
  });

  assert.equal(control.steeringDirection, 1);
  assert.equal(control.driveDirection, 0);
  assert.equal(control.fastMotion, false);
  assert.equal(control.nextMovingGear, "forward");
  assert.equal(control.waitingForGearTransition, true);
});

test("starts the new gear once the physical wheel and guide have reached the transition setpoint", () => {
  const control = computeGuidedDemoControl({
    currentWheelDeg: -271,
    targetWheelDeg: -271,
    rawTargetWheelDeg: -270,
    gear: "reverse",
    previousMovingGear: "forward",
    fastRequested: true,
  });

  assert.equal(control.steeringDirection, 0);
  assert.equal(control.driveDirection, -1);
  assert.equal(control.fastMotion, true);
  assert.equal(control.speedScale, 1);
  assert.equal(control.nextMovingGear, "reverse");
  assert.equal(control.waitingForGearTransition, false);
});

test("a planned stop preserves the previous moving gear for the following transition", () => {
  const control = computeGuidedDemoControl({
    currentWheelDeg: -180,
    targetWheelDeg: -150,
    rawTargetWheelDeg: -90,
    gear: "stopped",
    previousMovingGear: "forward",
    fastRequested: true,
  });

  assert.equal(control.driveDirection, 0);
  assert.equal(control.nextMovingGear, "forward");
});

test("filters alternating reactive corrections without steering-target hunting", () => {
  let state = {
    filteredCorrectionDeg: 0,
    appliedCorrectionDeg: 0,
  };
  const targets = [];
  for (let index = 0; index < 24; index += 1) {
    const result = computeGuidedDemoSteeringTarget(
      {
        plannedWheelDeg: 0,
        reactiveWheelDeg: index % 2 === 0 ? 30 : 0,
        demoActive: true,
      },
      state,
    );
    state = result.state;
    targets.push(result.targetWheelDeg);
  }
  const directions = targets
    .slice(1)
    .map((target, index) => Math.sign(target - targets[index]))
    .filter((direction) => direction !== 0);
  const reversals = directions
    .slice(1)
    .filter(
      (direction, index) => direction !== directions[index],
    );

  assert.equal(reversals.length, 0);
});

test("admits a sustained feedback correction instead of remaining open loop", () => {
  let state = {
    filteredCorrectionDeg: 0,
    appliedCorrectionDeg: 0,
  };
  let targetWheelDeg = 0;
  for (let index = 0; index < 12; index += 1) {
    const result = computeGuidedDemoSteeringTarget(
      {
        plannedWheelDeg: 18,
        reactiveWheelDeg: 108,
        demoActive: true,
      },
      state,
    );
    state = result.state;
    targetWheelDeg = result.targetWheelDeg;
  }

  assert.ok(
    targetWheelDeg >= 58,
    `sustained path error should add a material correction, received ${targetWheelDeg}°`,
  );
});
