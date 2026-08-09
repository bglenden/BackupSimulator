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
const model = await import(modelUrl);
const { planCampsiteManeuver } = await import(maneuverUrl);

const {
  DEFAULT_RIG_CONFIG,
  computeTrailerPlacementError,
  createRigState,
  degreesToRadians,
  getRigBodyPolygons,
  getRigCollisions,
  getTrailerRearCenterPoint,
  inchesToMetres,
  pointInPolygon,
  rigSelfIntersects,
} = model;

const GX_550_EXPEDITION_2_CONFIG = {
  ...DEFAULT_RIG_CONFIG,
  truck: {
    wheelbaseM: inchesToMetres(112.2),
    rearAxleToHitchM: inchesToMetres(51.7),
    rearAxleToFrontBumperM: inchesToMetres(197.05 - 47.05),
    rearAxleToRearBumperM: inchesToMetres(47.05),
    bodyWidthM: inchesToMetres(77.95),
  },
  steering: {
    steeringRatio: 17.65,
    maxRoadWheelAngleDeg: 32.63,
  },
};

function requestFor(side, difficulty = "learn") {
  // This is the current app mapping: passenger is sideSign -1 and its pad is
  // below the eastbound approach in model coordinates.
  const sideSign = side === "driver" ? 1 : -1;
  const geometry = {
    learn: { road: 7.4, padWidth: 5.3 },
    practice: { road: 7.4, padWidth: 4.4 },
    challenge: { road: 7.4, padWidth: 3.72 },
  }[difficulty];
  const roadMinimumY = 14 - geometry.road / 2;
  const roadMaximumY = 14 + geometry.road / 2;
  const padMinimumX = 23.5 - geometry.padWidth / 2;
  const padMaximumX = 23.5 + geometry.padWidth / 2;
  const padFarY =
    14 + sideSign * (geometry.road / 2 + 12.5);
  const drivableArea =
    sideSign === -1
      ? [
          { x: 0, y: roadMinimumY },
          { x: padMinimumX, y: roadMinimumY },
          { x: padMinimumX, y: padFarY },
          { x: padMaximumX, y: padFarY },
          { x: padMaximumX, y: roadMinimumY },
          { x: 44, y: roadMinimumY },
          { x: 44, y: roadMaximumY },
          { x: 0, y: roadMaximumY },
        ]
      : [
          { x: 0, y: roadMinimumY },
          { x: 44, y: roadMinimumY },
          { x: 44, y: roadMaximumY },
          { x: padMaximumX, y: roadMaximumY },
          { x: padMaximumX, y: padFarY },
          { x: padMinimumX, y: padFarY },
          { x: padMinimumX, y: roadMaximumY },
          { x: 0, y: roadMaximumY },
        ];
  return {
    startState: createRigState({ x: 10, y: 14 }, 0, 0),
    side,
    targetTrailerPose: {
      position: {
        x: 23.5,
        y:
          padFarY -
          sideSign *
            (1.6 + DEFAULT_RIG_CONFIG.trailer.axleToBodyRearM),
      },
      headingRad: -sideSign * Math.PI * 0.5,
    },
    approachRoadWidthM: geometry.road,
    drivableArea,
    obstacles: [],
    config: DEFAULT_RIG_CONFIG,
    maxSteeringWheelTurnsPerSecond: 0.25,
  };
}

function obstaclesFor(difficulty, side) {
  const sideSign = side === "driver" ? 1 : -1;
  const geometry = {
    learn: { road: 7.4, padWidth: 5.3, treeRadius: 0.34 },
    practice: { road: 7.4, padWidth: 4.4, treeRadius: 0.46 },
    challenge: { road: 7.4, padWidth: 3.72, treeRadius: 0.56 },
  }[difficulty];
  const padX = 23.5 - geometry.padWidth / 2;
  const entranceY = 14 + sideSign * (geometry.road / 2);
  const farY = entranceY + sideSign * 12.5;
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

function cross(a, b, c) {
  return (
    (b.x - a.x) * (c.y - a.y) -
    (b.y - a.y) * (c.x - a.x)
  );
}

function pointOnSegment(point, start, end) {
  return (
    Math.abs(cross(start, end, point)) <= 1e-9 &&
    point.x >= Math.min(start.x, end.x) - 1e-9 &&
    point.x <= Math.max(start.x, end.x) + 1e-9 &&
    point.y >= Math.min(start.y, end.y) - 1e-9 &&
    point.y <= Math.max(start.y, end.y) + 1e-9
  );
}

function segmentsIntersect(aStart, aEnd, bStart, bEnd) {
  const d1 = cross(aStart, aEnd, bStart);
  const d2 = cross(aStart, aEnd, bEnd);
  const d3 = cross(bStart, bEnd, aStart);
  const d4 = cross(bStart, bEnd, aEnd);
  if (
    ((d1 > 1e-9 && d2 < -1e-9) ||
      (d1 < -1e-9 && d2 > 1e-9)) &&
    ((d3 > 1e-9 && d4 < -1e-9) ||
      (d3 < -1e-9 && d4 > 1e-9))
  ) {
    return true;
  }
  return (
    (Math.abs(d1) <= 1e-9 &&
      pointOnSegment(bStart, aStart, aEnd)) ||
    (Math.abs(d2) <= 1e-9 &&
      pointOnSegment(bEnd, aStart, aEnd)) ||
    (Math.abs(d3) <= 1e-9 &&
      pointOnSegment(aStart, bStart, bEnd)) ||
    (Math.abs(d4) <= 1e-9 &&
      pointOnSegment(aEnd, bStart, bEnd))
  );
}

function assertPolygonContained(body, container, context) {
  for (const point of body) {
    assert.ok(pointInPolygon(point, container), context);
  }
  for (let bodyIndex = 0; bodyIndex < body.length; bodyIndex += 1) {
    const bodyStart = body[bodyIndex];
    const bodyEnd = body[(bodyIndex + 1) % body.length];
    for (
      let containerIndex = 0;
      containerIndex < container.length;
      containerIndex += 1
    ) {
      assert.equal(
        segmentsIntersect(
          bodyStart,
          bodyEnd,
          container[containerIndex],
          container[(containerIndex + 1) % container.length],
        ),
        false,
        context,
      );
    }
  }
}

test("planner rejects a missing drivable area", () => {
  const result = planCampsiteManeuver({
    ...requestFor("passenger"),
    drivableArea: [],
  });

  assert.deepEqual(result, {
    ok: false,
    reason: "invalid-request",
    message: "The maneuver request must include a valid drivable-area polygon.",
  });
});

test("the complete rig stays inside the declared drivable area", () => {
  const request = requestFor("passenger");
  const result = planCampsiteManeuver(request);

  assert.equal(
    result.ok,
    true,
    result.ok ? undefined : `${result.reason}: ${result.message}`,
  );
  if (!result.ok) return;

  for (const sample of result.maneuver.samples) {
    assert.deepEqual(
      sample.trailerRearCenter,
      getTrailerRearCenterPoint(sample.state, DEFAULT_RIG_CONFIG),
      "every plotted coaching sample must use the observable trailer rear center",
    );
    const bodies = getRigBodyPolygons(sample.state, DEFAULT_RIG_CONFIG);
    const polygons = [
      bodies.truck,
      bodies.trailer,
      bodies.trailerWheels,
      ...bodies.trailerTongue,
    ];
    for (const polygon of polygons) {
      assertPolygonContained(
        polygon,
        request.drivableArea,
        `rig left the drivable area during ${sample.phase}`,
      );
    }
  }
});

test("the setup is an observable away-then-toward swoop with a continuous handoff", () => {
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
  const awayCoordinates = setup.map(
    (sample) => sample.trailerRearCenter.y - 14,
  );
  const peakAwayM = Math.max(...awayCoordinates);
  const returnedM =
    peakAwayM - (awayCoordinates.at(-1) ?? 0);
  assert.ok(
    peakAwayM >= 0.35,
    `the setup should visibly use the roadway away from the site, got ${peakAwayM.toFixed(3)} m`,
  );
  assert.ok(
    returnedM >= 0.25,
    `the setup should return toward the site before reversing, got ${returnedM.toFixed(3)} m`,
  );

  const handoff =
    result.maneuver.samples[result.maneuver.reversalSampleIndex];
  const reverse = result.maneuver.samples.filter(
    (sample, index) =>
      index > result.maneuver.reversalSampleIndex &&
      sample.gear === "reverse",
  );
  const firstMetre = [];
  for (const sample of reverse) {
    firstMetre.push(sample);
    if (
      Math.hypot(
        sample.trailerRearCenter.x - handoff.trailerRearCenter.x,
        sample.trailerRearCenter.y - handoff.trailerRearCenter.y,
      ) >= 1
    ) {
      break;
    }
  }
  assert.ok(firstMetre.length > 0, "guide must include the first metre of reverse");
  assert.ok(
    Math.hypot(
      reverse[0].state.truckRearAxle.x -
        handoff.state.truckRearAxle.x,
      reverse[0].state.truckRearAxle.y -
        handoff.state.truckRearAxle.y,
    ) < 0.08,
    "the reverse trajectory must begin at the setup handoff without a teleport",
  );
  let previousSiteCoordinate = -handoff.trailerRearCenter.y;
  for (const sample of firstMetre) {
    const siteCoordinate = -sample.trailerRearCenter.y;
    assert.ok(
      siteCoordinate >= previousSiteCoordinate - 0.01,
      "the trailer rear must not initially wander away from the campsite",
    );
    previousSiteCoordinate = siteCoordinate;
  }
  assert.ok(
    previousSiteCoordinate - -handoff.trailerRearCenter.y >= 0.15,
    "the first reverse metre must make visible progress into the campsite",
  );
});

test("the trailer rear finishes deep in the pad on a straight final leg", () => {
  const result = planCampsiteManeuver(requestFor("passenger"));
  assert.equal(
    result.ok,
    true,
    result.ok ? undefined : `${result.reason}: ${result.message}`,
  );
  if (!result.ok) return;

  const finalSample = result.maneuver.samples.at(-1);
  assert.ok(finalSample);
  const padFarY = 14 - 7.4 / 2 - 12.5;
  assert.ok(
    Math.abs(finalSample.trailerRearCenter.y - padFarY - 1.6) < 0.08,
    "the trailer rear should stop 1.6 m from the back of the pad",
  );

  const finalMetre = result.maneuver.samples.filter(
    (sample) =>
      sample.gear === "reverse" &&
      Math.hypot(
        sample.trailerRearCenter.x -
          finalSample.trailerRearCenter.x,
        sample.trailerRearCenter.y -
          finalSample.trailerRearCenter.y,
      ) <= 1,
  );
  assert.ok(finalMetre.length > 2);
  assert.ok(
    finalMetre.every(
      (sample) =>
        Math.abs(sample.steeringWheelDeg) < 1e-6 &&
        Math.abs(
          sample.state.truckHeadingRad -
            sample.state.trailerHeadingRad,
        ) < degreesToRadians(0.2),
    ),
    "the final metre should be a straight, aligned backing segment",
  );
});

test("driver- and passenger-side maneuvers are exact geometric mirrors", () => {
  const passenger = planCampsiteManeuver(requestFor("passenger"));
  const driver = planCampsiteManeuver(requestFor("driver"));
  assert.equal(passenger.ok, true);
  assert.equal(driver.ok, true);
  if (!passenger.ok || !driver.ok) return;

  assert.equal(
    passenger.maneuver.samples.length,
    driver.maneuver.samples.length,
  );
  passenger.maneuver.samples.forEach((sample, index) => {
    const mirror = driver.maneuver.samples[index];
    assert.ok(
      Math.abs(
        sample.state.truckRearAxle.x -
          mirror.state.truckRearAxle.x,
      ) < 1e-7,
    );
    assert.ok(
      Math.abs(
        sample.state.truckRearAxle.y +
          mirror.state.truckRearAxle.y -
          28,
      ) < 1e-7,
    );
    assert.ok(
      Math.abs(
        sample.state.truckHeadingRad +
          mirror.state.truckHeadingRad,
      ) < 1e-7,
    );
    assert.ok(
      Math.abs(
        sample.state.trailerHeadingRad +
          mirror.state.trailerHeadingRad,
      ) < 1e-7,
    );
    assert.ok(
      Math.abs(
        sample.steeringWheelDeg +
          mirror.steeringWheelDeg,
      ) < 1e-7,
    );
  });
});

test("a modest custom-rig change is refined and re-certified", () => {
  const customConfig = {
    ...DEFAULT_RIG_CONFIG,
    truck: {
      ...DEFAULT_RIG_CONFIG.truck,
      wheelbaseM: DEFAULT_RIG_CONFIG.truck.wheelbaseM * 1.025,
      rearAxleToHitchM:
        DEFAULT_RIG_CONFIG.truck.rearAxleToHitchM * 1.02,
    },
    trailer: {
      ...DEFAULT_RIG_CONFIG.trailer,
      hitchToAxleM:
        DEFAULT_RIG_CONFIG.trailer.hitchToAxleM * 1.02,
    },
  };
  const result = planCampsiteManeuver({
    ...requestFor("passenger"),
    config: customConfig,
  });
  assert.equal(
    result.ok,
    true,
    result.ok ? undefined : `${result.reason}: ${result.message}`,
  );
  if (!result.ok) return;
  assert.ok(result.maneuver.certificate.minimumDrivableMarginM >= 0.1);
  assert.ok(result.maneuver.certificate.finalPositionErrorM < 0.08);
});

test("the GX 550 and Expedition 2.0 reach the deeper campsite target", () => {
  const side = "driver";
  const sideSign = 1;
  const padFarY = 14 + sideSign * (7.4 / 2 + 12.5);
  const request = {
    ...requestFor(side),
    config: GX_550_EXPEDITION_2_CONFIG,
    obstacles: obstaclesFor("learn", side),
    targetTrailerPose: {
      position: {
        x: 23.5,
        y:
          padFarY -
          sideSign *
            (0.75 +
              GX_550_EXPEDITION_2_CONFIG.trailer.axleToBodyRearM),
      },
      headingRad: -sideSign * Math.PI * 0.5,
    },
  };

  const result = planCampsiteManeuver(request);
  assert.equal(
    result.ok,
    true,
    result.ok ? undefined : `${result.reason}: ${result.message}`,
  );
  if (!result.ok) return;

  const { certificate, endState, samples } = result.maneuver;
  assert.ok(certificate.minimumDrivableMarginM >= 0.1);
  assert.ok(certificate.minimumObstacleClearanceM >= 0.15);
  assert.ok(
    certificate.maximumAbsArticulationRad < degreesToRadians(34),
    `GX articulation should retain several degrees of certified reserve, got ${
      certificate.maximumAbsArticulationRad * 180 / Math.PI
    } deg`,
  );
  assert.ok(certificate.handoffPositionMismatchM <= 0.04);
  assert.ok(
    certificate.handoffHeadingMismatchRad <= degreesToRadians(1),
  );

  const setup = samples.filter(
    (sample) => sample.phase === "setup" && sample.gear === "forward",
  );
  const materialSteeringDirections = setup
    .map((sample) =>
      Math.abs(sample.steeringWheelDeg) < 30
        ? 0
        : Math.sign(sample.steeringWheelDeg),
    )
    .filter((direction) => direction !== 0)
    .filter(
      (direction, index, directions) =>
        index === 0 || direction !== directions[index - 1],
    );
  assert.deepEqual(
    materialSteeringDirections,
    [-sideSign, sideSign],
    `the setup should be exactly one away-then-toward scoop, not ${materialSteeringDirections.length} separate steering episodes: ${materialSteeringDirections.join(", ")}`,
  );
  const awayCoordinates = setup.map(
    (sample) => sideSign * (14 - sample.trailerRearCenter.y),
  );
  const peakAwayM = Math.max(...awayCoordinates);
  assert.ok(
    peakAwayM >= 0.5,
    `the GX setup should be materially more visible than the old 0.420m path, got ${peakAwayM.toFixed(3)}m`,
  );
  const returnTowardSiteM =
    peakAwayM - (awayCoordinates.at(-1) ?? 0);
  assert.ok(
    returnTowardSiteM >= 0.2,
    `the GX setup should visibly counter-steer before reversing, got ${returnTowardSiteM.toFixed(3)}m`,
  );
  const error = computeTrailerPlacementError(
    endState,
    request.targetTrailerPose,
    GX_550_EXPEDITION_2_CONFIG,
  );
  assert.ok(error.distanceM < 0.08);
  assert.ok(Math.abs(error.headingRad) < degreesToRadians(1));
  assert.ok(
    samples.every(
      (sample) =>
        getRigCollisions(
          sample.state,
          request.obstacles,
          GX_550_EXPEDITION_2_CONFIG,
        ).length === 0 &&
        !rigSelfIntersects(sample.state, GX_550_EXPEDITION_2_CONFIG),
    ),
  );
});

test("one certified maneuver clears both sides of every campsite difficulty", () => {
  for (const difficulty of ["learn", "practice", "challenge"]) {
    for (const side of ["driver", "passenger"]) {
      const request = {
        ...requestFor(side, difficulty),
        obstacles: obstaclesFor(difficulty, side),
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
        certificate.minimumDrivableMarginM >= 0.1,
        `${difficulty} ${side} road margin ${certificate.minimumDrivableMarginM}`,
      );
      assert.ok(
        certificate.minimumObstacleClearanceM >= 0.15,
        `${difficulty} ${side} obstacle clearance ${certificate.minimumObstacleClearanceM}`,
      );
      assert.ok(
        certificate.maximumAbsArticulationRad <
          degreesToRadians(DEFAULT_RIG_CONFIG.articulation.warningAngleDeg - 7.5),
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
    }
  }
});
