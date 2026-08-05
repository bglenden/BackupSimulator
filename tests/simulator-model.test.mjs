import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import test from "node:test";
import ts from "typescript";

// Compile the single pure TypeScript module in memory so these focused tests
// also run on the project's minimum Node 22 release, before native type
// stripping became unflagged.
const source = await readFile(
  new URL("../app/simulator-model.ts", import.meta.url),
  "utf8",
);
const { outputText } = ts.transpileModule(source, {
  fileName: "simulator-model.ts",
  compilerOptions: {
    module: ts.ModuleKind.ESNext,
    target: ts.ScriptTarget.ES2022,
  },
});
const model = await import(
  `data:text/javascript;base64,${Buffer.from(outputText).toString("base64")}`
);

const {
  DEFAULT_RIG_CONFIG,
  EXPEDITION_2_2021,
  F150_2017_SUPERCAB_145,
  advanceRig,
  buildCampsiteBackingGuide,
  buildCampsiteCoachingGuide,
  computePoseError,
  computeTrailerPlacementError,
  createRigState,
  degreesToRadians,
  distanceBetweenPolygons,
  getArticulationAngleRad,
  getHitchPoint,
  getJackknifeRisk,
  getMinimumRigClearanceM,
  getRigBodyPolygons,
  getRigCollisions,
  getTrailerAxlePoint,
  getTrailerPose,
  getTrailerRearCenterPoint,
  inchesToMetres,
  localPointToWorld,
  maximumSteeringWheelAngleDeg,
  pointInPolygon,
  polygonIntersectsCircle,
  polygonsIntersect,
  rigSelfIntersects,
  simulateFutureTrajectory,
  steeringWheelDegToRoadWheelRad,
  worldPointToLocal,
} = model;

const closeTo = (actual, expected, tolerance = 1e-9) => {
  assert.ok(
    Math.abs(actual - expected) <= tolerance,
    `expected ${actual} to be within ${tolerance} of ${expected}`,
  );
};

test("ships the agreed real-rig default geometry in SI units", () => {
  closeTo(F150_2017_SUPERCAB_145.wheelbaseM, inchesToMetres(145));
  closeTo(EXPEDITION_2_2021.hitchToAxleM, inchesToMetres(120));
  closeTo(EXPEDITION_2_2021.axleToBodyRearM, inchesToMetres(46));
  assert.equal(DEFAULT_RIG_CONFIG.truck, F150_2017_SUPERCAB_145);
  assert.equal(DEFAULT_RIG_CONFIG.trailer, EXPEDITION_2_2021);
});

test("maps multi-turn steering-wheel rotation through ratio and road-wheel lock", () => {
  const steering = { steeringRatio: 16, maxRoadWheelAngleDeg: 30 };
  closeTo(
    steeringWheelDegToRoadWheelRad(240, steering),
    degreesToRadians(15),
  );
  closeTo(
    steeringWheelDegToRoadWheelRad(10_000, steering),
    degreesToRadians(30),
  );
  closeTo(
    steeringWheelDegToRoadWheelRad(-10_000, steering),
    degreesToRadians(-30),
  );
  assert.equal(maximumSteeringWheelAngleDeg(steering), 480);
  assert.throws(
    () => steeringWheelDegToRoadWheelRad(10, { ...steering, steeringRatio: 0 }),
    /steeringRatio/,
  );
});

test("moves an aligned rig straight forward and reverse while preserving constraints", () => {
  const initial = createRigState({ x: 3, y: -2 }, 0, 0);
  const forward = advanceRig(initial, { steeringWheelDeg: 0, speedMps: 1 }, 2);
  closeTo(forward.truckRearAxle.x, 5, 1e-10);
  closeTo(forward.truckRearAxle.y, -2, 1e-10);
  closeTo(getArticulationAngleRad(forward), 0);

  const reverse = advanceRig(forward, { steeringWheelDeg: 0, speedMps: -1 }, 2);
  closeTo(reverse.truckRearAxle.x, initial.truckRearAxle.x, 1e-10);
  closeTo(reverse.truckRearAxle.y, initial.truckRearAxle.y, 1e-10);
  closeTo(reverse.truckHeadingRad, 0);
  closeTo(reverse.trailerHeadingRad, 0);

  const hitch = getHitchPoint(reverse);
  const trailerAxle = getTrailerAxlePoint(reverse);
  closeTo(
    Math.hypot(hitch.x - trailerAxle.x, hitch.y - trailerAxle.y),
    DEFAULT_RIG_CONFIG.trailer.hitchToAxleM,
  );
});

test("builds a gradual, kinematically feasible scoop and back-in guide", () => {
  const start = createRigState({ x: 10, y: 14 }, 0, 0);
  const target = {
    position: { x: 23.5, y: 24.9 },
    headingRad: -Math.PI / 2,
  };
  const guide = buildCampsiteCoachingGuide(start, 1);
  const setupTrailerHeadingDeg =
    guide.setupState.trailerHeadingRad * (180 / Math.PI);
  const finalError = computeTrailerPlacementError(guide.endState, target);

  assert.ok(guide.setupRearPath.length > 100);
  assert.ok(guide.backingRearPath.length > 100);
  assert.equal(
    guide.setupTruckRearAxlePath.length,
    guide.setupStates.length,
  );
  assert.ok(
    Math.max(...guide.setupTruckRearAxlePath.map((point) => point.y)) -
      Math.min(...guide.setupTruckRearAxlePath.map((point) => point.y)) >
      1.5,
    "the forward guide should expose the truck scoop that the trailer-rear trace visually understates",
  );
  assert.equal(
    guide.setupSteeringWheelDeg.length,
    guide.setupStates.length,
  );
  assert.ok(
    Math.min(...guide.setupSteeringWheelDeg) < -250 &&
      Math.max(...guide.setupSteeringWheelDeg) > 300,
    "the setup guide should expose both halves of the forward steering scoop",
  );
  assert.ok(
    Math.min(...guide.setupRearPath.map((point) => point.y)) < 13.7,
    "the setup should visibly scoop away from the driver-side campsite",
  );
  assert.ok(
    setupTrailerHeadingDeg < -12 && setupTrailerHeadingDeg > -20,
    "the scoop should pre-angle the trailer toward the entrance",
  );
  assert.ok(
    finalError.distanceM < 0.08,
    `expected final distance under 0.08 m, received ${finalError.distanceM} at ${JSON.stringify(getTrailerPose(guide.endState))}; setup ${JSON.stringify(guide.setupState)}; steering ${Math.min(...guide.backingSteeringWheelDeg)}..${Math.max(...guide.backingSteeringWheelDeg)}; articulation ${getArticulationAngleRad(guide.endState) * (180 / Math.PI)}°`,
  );
  assert.ok(
    Math.abs(finalError.headingRad) < degreesToRadians(1),
    `expected final heading under 1°, received ${finalError.headingRad * (180 / Math.PI)}°`,
  );
  closeTo(
    getTrailerRearCenterPoint(guide.endState).x,
    target.position.x,
    0.03,
  );
  assert.ok(
    guide.maximumAbsArticulationRad <
      degreesToRadians(DEFAULT_RIG_CONFIG.articulation.warningAngleDeg - 10),
    "the coaching guide should remain well below the warning angle",
  );
  assert.ok(
    Math.abs(getArticulationAngleRad(guide.endState)) <
      degreesToRadians(2),
    "the guide should finish with truck and trailer nearly aligned",
  );

  const passengerGuide = buildCampsiteCoachingGuide(start, -1);
  assert.ok(
    passengerGuide.setupState.trailerHeadingRad > 0,
    "the passenger-side setup should mirror the trailer angle",
  );
  assert.ok(
    Math.abs(
      getTrailerPose(passengerGuide.endState).position.x -
        getTrailerPose(guide.endState).position.x,
    ) < 1e-8,
  );
  closeTo(
    getTrailerRearCenterPoint(passengerGuide.endState).x,
    target.position.x,
    0.03,
  );

  const learnObstacles = [
    {
      id: "entry-tree-west",
      kind: "circle",
      center: { x: 20.23, y: 18.55 },
      radiusM: 0.34,
    },
    {
      id: "entry-tree-east",
      kind: "circle",
      center: { x: 26.77, y: 18.55 },
      radiusM: 0.34,
    },
    {
      id: "utility-post",
      kind: "circle",
      center: { x: 26.63, y: 26.95 },
      radiusM: 0.2,
    },
  ];
  for (const state of [...guide.setupStates, ...guide.backingStates]) {
    assert.equal(getRigCollisions(state, learnObstacles).length, 0);
    assert.equal(rigSelfIntersects(state), false);
  }

  const perturbedSetup = {
    truckRearAxle: {
      x: guide.setupState.truckRearAxle.x + 0.12,
      y: guide.setupState.truckRearAxle.y - 0.08,
    },
    truckHeadingRad:
      guide.setupState.truckHeadingRad + degreesToRadians(1.5),
    trailerHeadingRad:
      guide.setupState.trailerHeadingRad - degreesToRadians(1),
  };
  const perturbedBacking = buildCampsiteBackingGuide(perturbedSetup, 1);
  assert.ok(
    perturbedBacking.maximumAbsArticulationRad < degreesToRadians(35),
    "closed-loop guide generation should tolerate a slightly imperfect setup",
  );
  for (const state of perturbedBacking.states) {
    assert.equal(rigSelfIntersects(state), false);
  }
});

test("coaching paths respect a realistic steering-wheel turn rate", () => {
  const guide = buildCampsiteCoachingGuide(
    createRigState({ x: 10, y: 14 }, 0, 0),
    1,
    DEFAULT_RIG_CONFIG,
  );
  const maximumSetupDeltaDeg = Math.max(
    ...guide.setupSteeringWheelDeg.slice(1).map((command, index) =>
      Math.abs(command - guide.setupSteeringWheelDeg[index]),
    ),
  );
  const maximumBackingDeltaDeg = Math.max(
    ...guide.backingSteeringWheelDeg.slice(1).map((command, index) =>
      Math.abs(command - guide.backingSteeringWheelDeg[index]),
    ),
  );

  // Setup samples are at most 0.16 seconds apart; backing samples are 0.12
  // seconds apart. At 0.25 turns/second those permit 14.4° and 10.8° changes.
  assert.ok(maximumSetupDeltaDeg <= 14.4 + 1e-9);
  assert.ok(maximumBackingDeltaDeg <= 10.8 + 1e-9);
  closeTo(guide.backingSteeringWheelDeg[0], 0);
});

test("the slow canonical guide clears every campsite difficulty", () => {
  const guide = buildCampsiteCoachingGuide(
    createRigState({ x: 10, y: 14 }, 0, 0),
    1,
  );
  const obstaclesByDifficulty = {
    learn: [
      { id: "west", kind: "circle", center: { x: 20.23, y: 18.55 }, radiusM: 0.34 },
      { id: "east", kind: "circle", center: { x: 26.77, y: 18.55 }, radiusM: 0.34 },
      { id: "post", kind: "circle", center: { x: 26.63, y: 26.95 }, radiusM: 0.2 },
    ],
    practice: [
      { id: "west", kind: "circle", center: { x: 20.6, y: 17.9 }, radiusM: 0.46 },
      { id: "east", kind: "circle", center: { x: 26.4, y: 17.9 }, radiusM: 0.46 },
      { id: "post", kind: "circle", center: { x: 26.18, y: 26.3 }, radiusM: 0.29 },
    ],
    challenge: [
      { id: "west", kind: "circle", center: { x: 20.675, y: 17.55 }, radiusM: 0.56 },
      { id: "east", kind: "circle", center: { x: 26.325, y: 17.55 }, radiusM: 0.56 },
      { id: "post", kind: "circle", center: { x: 25.805, y: 25.95 }, radiusM: 0.29 },
    ],
  };
  const states = [...guide.setupStates, ...guide.backingStates];
  for (const [difficulty, obstacles] of Object.entries(
    obstaclesByDifficulty,
  )) {
    const clearance = Math.min(
      ...states.map((state) =>
        getMinimumRigClearanceM(
          state,
          obstacles,
          DEFAULT_RIG_CONFIG,
        ),
      ),
    );
    assert.ok(
      clearance > 0.05,
      `${difficulty} guide should retain positive clearance, received ${clearance}`,
    );
  }
});

test("curved backing evolves truck and trailer articulation deterministically", () => {
  const initial = createRigState();
  const input = { steeringWheelDeg: 360, speedMps: -0.75 };
  const first = advanceRig(initial, input, 2.4);
  const second = advanceRig(initial, input, 2.4);
  assert.deepEqual(first, second);
  assert.ok(first.truckHeadingRad < 0, "reverse with left lock turns truck clockwise");
  assert.ok(first.trailerHeadingRad > 0, "rear overhang initially pushes trailer the other way");
  assert.ok(Math.abs(getArticulationAngleRad(first)) > degreesToRadians(10));

  const hitch = getHitchPoint(first);
  const axle = getTrailerAxlePoint(first);
  closeTo(
    Math.hypot(hitch.x - axle.x, hitch.y - axle.y),
    DEFAULT_RIG_CONFIG.trailer.hitchToAxleM,
    1e-10,
  );
});

test("world and local point transforms round-trip", () => {
  const frame = {
    position: { x: 8, y: -3 },
    headingRad: degreesToRadians(37),
  };
  const local = { x: 2.4, y: -1.7 };
  const world = localPointToWorld(local, frame);
  const recovered = worldPointToLocal(world, frame);
  closeTo(recovered.x, local.x);
  closeTo(recovered.y, local.y);

  const error = computePoseError(
    { position: localPointToWorld({ x: 3, y: -2 }, frame), headingRad: frame.headingRad + 0.2 },
    frame,
  );
  closeTo(error.longitudinalM, 3);
  closeTo(error.lateralM, -2);
  closeTo(error.headingRad, 0.2);
});

test("exposes the trailer rear center as the observable backing reference", () => {
  const aligned = createRigState({ x: 0, y: 0 }, 0, 0);
  const axle = getTrailerAxlePoint(aligned);
  const rear = getTrailerRearCenterPoint(aligned);

  closeTo(rear.x, axle.x - DEFAULT_RIG_CONFIG.trailer.axleToBodyRearM);
  closeTo(rear.y, axle.y);
  closeTo(
    Math.hypot(rear.x - axle.x, rear.y - axle.y),
    DEFAULT_RIG_CONFIG.trailer.axleToBodyRearM,
  );
});

test("builds truck, trailer body, and separate A-frame footprints", () => {
  const state = createRigState({ x: 10, y: 5 }, Math.PI / 2, Math.PI / 2);
  const polygons = getRigBodyPolygons(state);
  assert.equal(polygons.truck.length, 4);
  assert.equal(polygons.trailer.length, 4);
  assert.equal(polygons.trailerTongue.length, 2);
  assert.ok(
    polygons.trailerTongue.every((rail) => rail.length === 4),
    "each tongue arm should be a narrow collision polygon",
  );
  assert.ok(polygons.truck.every((point) => Number.isFinite(point.x + point.y)));
  assert.ok(polygons.trailer.every((point) => Number.isFinite(point.x + point.y)));
  assert.ok(
    polygons.trailerTongue
      .flat()
      .every((point) => Number.isFinite(point.x + point.y)),
  );
  assert.ok(pointInPolygon(state.truckRearAxle, polygons.truck));
  assert.ok(pointInPolygon(getTrailerAxlePoint(state), polygons.trailer));
});

test("the real-rig default permits a realistic recovery angle before intervention", () => {
  const fiftyFiveDegrees = createRigState(
    { x: 0, y: 0 },
    degreesToRadians(55),
    0,
  );
  const seventyDegrees = createRigState(
    { x: 0, y: 0 },
    degreesToRadians(70),
    0,
  );

  assert.equal(
    rigSelfIntersects(fiftyFiveDegrees),
    false,
    "narrow A-frame arms should not create a filled triangular false contact",
  );
  assert.equal(getJackknifeRisk(fiftyFiveDegrees), "warning");
  assert.equal(getJackknifeRisk(seventyDegrees), "critical");
});

test("detects polygon containment, edge touching, circles, and clearance", () => {
  const square = [
    { x: 0, y: 0 },
    { x: 2, y: 0 },
    { x: 2, y: 2 },
    { x: 0, y: 2 },
  ];
  const inside = [
    { x: 0.5, y: 0.5 },
    { x: 1.5, y: 0.5 },
    { x: 1.5, y: 1.5 },
    { x: 0.5, y: 1.5 },
  ];
  const touching = [
    { x: 2, y: 0.5 },
    { x: 3, y: 0.5 },
    { x: 3, y: 1.5 },
    { x: 2, y: 1.5 },
  ];
  const separate = touching.map(({ x, y }) => ({ x: x + 2, y }));

  assert.ok(polygonsIntersect(square, inside));
  assert.ok(polygonsIntersect(square, touching));
  assert.equal(polygonsIntersect(square, separate), false);
  closeTo(distanceBetweenPolygons(square, separate), 2);
  assert.ok(polygonIntersectsCircle(square, { x: 2.5, y: 1 }, 0.5));
  assert.equal(polygonIntersectsCircle(square, { x: 4, y: 1 }, 0.5), false);
});

test("reports which rig component collides with named obstacles", () => {
  const state = createRigState();
  const truckObstacle = {
    id: "truck-cone",
    kind: "circle",
    center: { x: 1, y: 0 },
    radiusM: 0.1,
  };
  const trailerAxle = getTrailerAxlePoint(state);
  const trailerObstacle = {
    id: "trailer-tree",
    kind: "circle",
    center: trailerAxle,
    radiusM: 0.1,
  };
  const collisions = getRigCollisions(state, [truckObstacle, trailerObstacle]);
  assert.deepEqual(collisions, [
    { obstacleId: "truck-cone", component: "truck" },
    { obstacleId: "trailer-tree", component: "trailer" },
  ]);
  assert.equal(getMinimumRigClearanceM(state, [truckObstacle]), 0);

  const farObstacle = {
    id: "far-tree",
    kind: "circle",
    center: { x: 100, y: 100 },
    radiusM: 1,
  };
  assert.ok(getMinimumRigClearanceM(state, [farObstacle]) > 100);
});

test("future trajectory includes exact endpoints and responds to signed motion", () => {
  const initial = createRigState();
  const samples = simulateFutureTrajectory(
    initial,
    { steeringWheelDeg: -280, speedMps: -0.6 },
    {
      durationSeconds: 1,
      integrationStepSeconds: 1 / 120,
      sampleIntervalSeconds: 0.25,
    },
  );

  assert.deepEqual(
    samples.map((sample) => sample.timeSeconds),
    [0, 0.25, 0.5, 0.75, 1],
  );
  assert.deepEqual(samples[0].state, initial);
  assert.ok(samples.at(-1).state.truckRearAxle.x < 0);
  assert.ok(samples.at(-1).articulationAngleRad > 0);
  for (const sample of samples) {
    closeTo(
      Math.hypot(
        sample.hitch.x - sample.trailerAxle.x,
        sample.hitch.y - sample.trailerAxle.y,
      ),
      DEFAULT_RIG_CONFIG.trailer.hitchToAxleM,
      1e-9,
    );
  }
});
