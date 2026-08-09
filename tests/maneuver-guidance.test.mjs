import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import test from "node:test";
import ts from "typescript";

const compilerOptions = {
  module: ts.ModuleKind.ESNext,
  target: ts.ScriptTarget.ES2022,
};
const modelSource = await readFile(
  new URL("../app/simulator-model.ts", import.meta.url),
  "utf8",
);
const modelOutput = ts.transpileModule(modelSource, {
  fileName: "simulator-model.ts",
  compilerOptions,
}).outputText;
const modelUrl = `data:text/javascript;base64,${Buffer.from(modelOutput).toString("base64")}`;
const model = await import(modelUrl);

const guidanceSource = await readFile(
  new URL("../app/maneuver-guidance.ts", import.meta.url),
  "utf8",
);
const guidanceOutput = ts
  .transpileModule(guidanceSource, {
    fileName: "maneuver-guidance.ts",
    compilerOptions,
  })
  .outputText.replace('"./simulator-model"', JSON.stringify(modelUrl));
const guidance = await import(
  `data:text/javascript;base64,${Buffer.from(guidanceOutput).toString("base64")}`
);

function straightReverseSamples() {
  const samples = [];
  let state = model.createRigState({ x: 10, y: 14 }, 0, 0);
  for (let index = 0; index < 24; index += 1) {
    samples.push({
      timeSeconds: index * 0.2,
      phase: "backing",
      gear: "reverse",
      state,
      steeringWheelDeg: 0,
      trailerRearCenter: model.getTrailerRearCenterPoint(
        state,
        model.DEFAULT_RIG_CONFIG,
      ),
    });
    state = model.advanceRig(
      state,
      { steeringWheelDeg: 0, speedMps: -0.5 },
      0.2,
      model.DEFAULT_RIG_CONFIG,
    );
  }
  return samples;
}

test("an on-path rig receives the planned continuous steering target", () => {
  const samples = straightReverseSamples();
  const target = guidance.trackManeuverSteering(
    samples[4].state,
    samples,
    4,
    model.DEFAULT_RIG_CONFIG,
  );
  assert.ok(Math.abs(target) < 1e-6);
});

test("nearby tracking errors produce nearby bounded steering targets", () => {
  const samples = straightReverseSamples();
  const base = samples[4].state;
  const offsetState = (offsetM) => ({
    ...base,
    truckRearAxle: {
      ...base.truckRearAxle,
      y: base.truckRearAxle.y + offsetM,
    },
  });
  const first = guidance.trackManeuverSteering(
    offsetState(0.12),
    samples,
    4,
    model.DEFAULT_RIG_CONFIG,
  );
  const second = guidance.trackManeuverSteering(
    offsetState(0.13),
    samples,
    4,
    model.DEFAULT_RIG_CONFIG,
  );
  const limit = model.maximumSteeringWheelAngleDeg(
    model.DEFAULT_RIG_CONFIG.steering,
  );
  assert.ok(Number.isFinite(first));
  assert.ok(Number.isFinite(second));
  assert.ok(Math.abs(first) <= limit);
  assert.ok(Math.abs(second) <= limit);
  assert.ok(
    Math.abs(second - first) < 20,
    "a one-centimetre state change must not jump between discrete wheel commands",
  );
});
