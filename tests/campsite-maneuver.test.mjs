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
const maneuverUrl = await transpiledDataUrl("../app/campsite-maneuver.ts", [
  [
    'from "./simulator-model"',
    `from ${JSON.stringify(modelUrl)}`,
  ],
]);
const viewUrl = await transpiledDataUrl("../app/simulator-view.ts");
const model = await import(modelUrl);
const { planCampsiteManeuver } = await import(maneuverUrl);
const { projectPointForView } = await import(viewUrl);

const {
  DEFAULT_RIG_CONFIG,
  computeTrailerPlacementError,
  createRigState,
  degreesToRadians,
  getRigCollisions,
  normalizeAngle,
  rigSelfIntersects,
} = model;

const closeTo = (actual, expected, tolerance = 1e-8) => {
  assert.ok(
    Math.abs(actual - expected) <= tolerance,
    `expected ${actual} to be within ${tolerance} of ${expected}`,
  );
};

function requestFor(side) {
  // This is the current app mapping: passenger is sideSign -1 and its pad is
  // below the eastbound approach in model coordinates.
  const sideSign = side === "driver" ? 1 : -1;
  return {
    startState: createRigState({ x: 10, y: 14 }, 0, 0),
    side,
    targetTrailerPose: {
      position: { x: 23.5, y: 14 + sideSign * 10.9 },
      headingRad: -sideSign * Math.PI * 0.5,
    },
    obstacles: [],
    config: DEFAULT_RIG_CONFIG,
    maxSteeringWheelTurnsPerSecond: 0.25,
    minimumVisibleScoopM: 0.5,
  };
}

function obstaclesFor(difficulty, side) {
  const sideSign = side === "driver" ? 1 : -1;
  const geometry = {
    learn: { road: 7.4, padWidth: 5.3, treeRadius: 0.34 },
    practice: { road: 6.1, padWidth: 4.4, treeRadius: 0.46 },
    challenge: { road: 5.4, padWidth: 3.65, treeRadius: 0.56 },
  }[difficulty];
  const padX = 23.5 - geometry.padWidth / 2;
  const entranceY = 14 + sideSign * (geometry.road / 2);
  const farY = entranceY + sideSign * 10.4;
  const treeOffset =
    difficulty === "challenge" ? 1 : difficulty === "practice" ? 0.7 : 0.62;
  return [
    {
      id: "entry-tree-west",
      kind: "circle",
      center: {
        x: padX - treeOffset,
        y: entranceY + sideSign * 0.85,
      },
      radiusM: geometry.treeRadius,
    },
    {
      id: "entry-tree-east",
      kind: "circle",
      center: {
        x: padX + geometry.padWidth + treeOffset,
        y: entranceY + sideSign * 0.85,
      },
      radiusM: geometry.treeRadius,
    },
    {
      id: "utility-post",
      kind: "circle",
      center: {
        x: padX + geometry.padWidth + 0.48,
        y: farY - sideSign * 1.15,
      },
      radiusM: difficulty === "learn" ? 0.2 : 0.29,
    },
  ];
}

test("passenger scoop first moves campsite-side, then swings away, and mirrors driver", () => {
  const passenger = planCampsiteManeuver(requestFor("passenger"));
  const driver = planCampsiteManeuver(requestFor("driver"));

  assert.equal(
    passenger.ok,
    true,
    passenger.ok ? undefined : `${passenger.reason}: ${passenger.message}`,
  );
  assert.equal(
    driver.ok,
    true,
    driver.ok ? undefined : `${driver.reason}: ${driver.message}`,
  );
  if (!passenger.ok || !driver.ok) return;

  const passengerSetup = passenger.maneuver.samples.filter(
    (sample) => sample.phase === "setup" && sample.gear === "forward",
  );
  const firstExcursion = passengerSetup.find(
    (sample) => Math.abs(sample.state.truckRearAxle.y - 14) >= 0.15,
  );
  assert.ok(firstExcursion, "setup should make a visible lateral excursion");
  assert.ok(
    firstExcursion.state.truckRearAxle.y < 14,
    "passenger-side setup must turn toward the campsite first",
  );
  const mostSitewardY = Math.min(
    ...passengerSetup.map((sample) => sample.state.truckRearAxle.y),
  );
  assert.ok(
    passengerSetup.at(-1).state.truckRearAxle.y >= mostSitewardY + 0.4,
    "the tow vehicle must then swing away before reverse",
  );

  assert.equal(
    passenger.maneuver.samples.length,
    driver.maneuver.samples.length,
  );
  for (let index = 0; index < passenger.maneuver.samples.length; index += 1) {
    const passengerSample = passenger.maneuver.samples[index];
    const driverSample = driver.maneuver.samples[index];
    assert.equal(passengerSample.phase, driverSample.phase);
    assert.equal(passengerSample.gear, driverSample.gear);
    closeTo(passengerSample.timeSeconds, driverSample.timeSeconds);
    closeTo(
      passengerSample.state.truckRearAxle.x,
      driverSample.state.truckRearAxle.x,
    );
    closeTo(
      passengerSample.state.truckRearAxle.y + driverSample.state.truckRearAxle.y,
      28,
    );
    closeTo(
      normalizeAngle(
        passengerSample.state.truckHeadingRad +
          driverSample.state.truckHeadingRad,
      ),
      0,
    );
    closeTo(
      normalizeAngle(
        passengerSample.state.trailerHeadingRad +
          driverSample.state.trailerHeadingRad,
      ),
      0,
    );
    closeTo(
      passengerSample.steeringWheelDeg +
        driverSample.steeringWheelDeg,
      0,
    );
  }

  for (const maneuver of [passenger.maneuver, driver.maneuver]) {
    for (let index = 1; index < maneuver.samples.length; index += 1) {
      const previous = maneuver.samples[index - 1];
      const current = maneuver.samples[index];
      const deltaSeconds = current.timeSeconds - previous.timeSeconds;
      assert.ok(deltaSeconds > 0);
      assert.ok(
        Math.abs(current.steeringWheelDeg - previous.steeringWheelDeg) <=
          0.25 * 360 * deltaSeconds + 1e-8,
        "every planned wheel movement must respect the configured slew rate",
      );
    }
  }
});

test("the rendered passenger scoop visibly moves toward the campsite before swinging away", () => {
  const result = planCampsiteManeuver(requestFor("passenger"));
  assert.equal(
    result.ok,
    true,
    result.ok ? undefined : `${result.reason}: ${result.message}`,
  );
  if (!result.ok) return;

  const setup = result.maneuver.samples.filter(
    (sample) => sample.phase === "setup" && sample.gear === "forward",
  );
  const roadScreenX = projectPointForView(
    requestFor("passenger").startState.truckRearAxle,
    "backing",
  ).x;
  const campsiteScreenX = projectPointForView(
    requestFor("passenger").targetTrailerPose.position,
    "backing",
  ).x;
  const campsiteDirection = Math.sign(campsiteScreenX - roadScreenX);
  const firstAwayIndex = setup.findIndex(
    (sample) => sample.steeringWheelDeg > 20,
  );
  assert.ok(firstAwayIndex > 0, "the setup must eventually swing away");

  const visibleTowardExcursionM = Math.max(
    ...setup.slice(0, firstAwayIndex).map(
      (sample) =>
        (projectPointForView(sample.state.truckRearAxle, "backing").x -
          roadScreenX) *
        campsiteDirection,
    ),
  );
  assert.ok(
    visibleTowardExcursionM >= 0.5,
    `the initial campsite-side scoop is only ${visibleTowardExcursionM.toFixed(2)} m and is visually lost behind the away arc`,
  );
});

test("one certified maneuver clears both sides of every campsite difficulty", () => {
  for (const difficulty of ["learn", "practice", "challenge"]) {
    for (const side of ["driver", "passenger"]) {
      const request = {
        ...requestFor(side),
        obstacles: obstaclesFor(difficulty, side),
        minimumVisibleScoopM: difficulty === "learn" ? 0.5 : 0.1,
      };
      const result = planCampsiteManeuver(request);
      assert.equal(
        result.ok,
        true,
        result.ok
          ? undefined
          : `${difficulty} ${side}: ${result.reason}: ${result.message}`,
      );
      if (!result.ok) continue;

      const { certificate, endState, samples } = result.maneuver;
      assert.ok(
        certificate.minimumClearanceM >= 0.15,
        `${difficulty} ${side} clearance ${certificate.minimumClearanceM}`,
      );
      assert.ok(
        certificate.maximumAbsArticulationRad <
          degreesToRadians(DEFAULT_RIG_CONFIG.articulation.warningAngleDeg - 10),
      );
      const error = computeTrailerPlacementError(
        endState,
        request.targetTrailerPose,
      );
      assert.ok(error.distanceM < 0.08);
      assert.ok(Math.abs(error.headingRad) < degreesToRadians(1));
      assert.ok(
        samples.every(
          (sample) =>
            getRigCollisions(
              sample.state,
              request.obstacles,
              DEFAULT_RIG_CONFIG,
            ).length === 0 && !rigSelfIntersects(sample.state),
        ),
      );
      for (let index = 1; index < samples.length; index += 1) {
        const previous = samples[index - 1];
        const current = samples[index];
        const deltaSeconds =
          current.timeSeconds - previous.timeSeconds;
        assert.ok(deltaSeconds > 0);
        assert.ok(
          Math.abs(
            current.steeringWheelDeg -
              previous.steeringWheelDeg,
          ) <=
            request.maxSteeringWheelTurnsPerSecond *
              360 *
              deltaSeconds +
              1e-8,
          `${difficulty} ${side} exceeded steering slew at sample ${index}`,
        );
      }
      assert.deepEqual(
        result.maneuver.segments.flatMap((segment) =>
          samples.slice(
            segment.startSampleIndex,
            segment.endSampleIndex + 1,
          ),
        ),
        samples,
        "semantic segments should cover every sample exactly once",
      );
      if (difficulty === "challenge") {
        assert.ok(
          result.maneuver.segments.some(
            (segment) =>
              segment.phase === "pull-up" &&
              segment.gear === "forward",
          ),
          "Challenge should deliberately pull forward instead of grazing the entry tree",
        );
        assert.ok(
          result.maneuver.segments.some(
            (segment) =>
              segment.phase === "final-backing" &&
              segment.gear === "reverse",
          ),
        );
      }
    }
  }
});
