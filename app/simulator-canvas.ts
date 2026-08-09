import {
  getHitchPoint,
  getRigBodyPolygons,
  getTrailerAxlePoint,
  getTrailerRearCenterPoint,
  inchesToMetres,
  localPointToWorld,
  simulateFutureTrajectory,
  steeringWheelDegToRoadWheelRad,
  transformPolygon,
  type Obstacle,
  type Point,
  type Pose,
  type RigConfig,
  type RigState,
} from "./simulator-model";
import { projectBoundsForView, projectPointForView } from "./simulator-view";
import type { CampsiteManeuverResult } from "./campsite-maneuver";

interface Rect {
  x: number;
  y: number;
  width: number;
  height: number;
}

interface RenderScenario {
  difficulty: "learn" | "practice" | "challenge";
  side: "driver" | "passenger";
  sideSign: 1 | -1;
  roadCenterY: number;
  roadWidthM: number;
  pad: Rect;
  targetPose: Pose;
  drivableArea: readonly Point[];
  setupRearAxle: Point;
  startState: RigState;
  obstacles: Obstacle[];
  tutorial: boolean;
}

interface RenderAttemptFrame {
  timeSeconds: number;
  state: RigState;
  steeringWheelDeg: number;
  direction: -1 | 0 | 1;
}

const WORLD = { minX: 0, maxX: 44, minY: -2.5, maxY: 30.5 };
const SIMULATOR_CAMERA = { ...WORLD, minX: 2 };
const SIMULATOR_VIEW = "backing" as const;

export interface SimulatorScene {
  state: RigState;
  scenario: RenderScenario;
  config: RigConfig;
  vehicleStyle: "pickup" | "suv";
  steeringWheelDeg: number;
  direction: -1 | 0 | 1;
  lastDirection: -1 | 1;
  hasReversed: boolean;
  driveSpeedMps: number;
  ghostOn: boolean;
  predictionOn: boolean;
  maneuverPlan: CampsiteManeuverResult;
  actualFrames: RenderAttemptFrame[];
  replayIndex: number | null;
  incidentObstacleId?: string;
  recoveryActive: boolean;
  recoveryPath: readonly Point[];
  recoveryCheckpoint?: Point;
}

export function renderSimulator(canvas: HTMLCanvasElement, options: SimulatorScene): void {
  const rect = canvas.getBoundingClientRect();
  if (rect.width < 1 || rect.height < 1) return;
  const dpr = Math.min(window.devicePixelRatio || 1, 2);
  const pixelWidth = Math.round(rect.width * dpr);
  const pixelHeight = Math.round(rect.height * dpr);
  if (canvas.width !== pixelWidth || canvas.height !== pixelHeight) {
    canvas.width = pixelWidth;
    canvas.height = pixelHeight;
  }
  const context = canvas.getContext("2d");
  if (!context) return;
  context.setTransform(dpr, 0, 0, dpr, 0, 0);
  context.clearRect(0, 0, rect.width, rect.height);

  const margin = 18;
  const viewBounds = projectBoundsForView(SIMULATOR_CAMERA, SIMULATOR_VIEW);
  const scale = Math.min(
    (rect.width - margin * 2) / (viewBounds.maxX - viewBounds.minX),
    (rect.height - margin * 2) / (viewBounds.maxY - viewBounds.minY),
  );
  const viewWidth = (viewBounds.maxX - viewBounds.minX) * scale;
  const viewHeight = (viewBounds.maxY - viewBounds.minY) * scale;
  const offsetX = (rect.width - viewWidth) / 2;
  const offsetY = (rect.height - viewHeight) / 2;
  const map = (point: Point) => {
    const projected = projectPointForView(point, SIMULATOR_VIEW);
    return {
      x: offsetX + (projected.x - viewBounds.minX) * scale,
      y:
        rect.height -
        offsetY -
        (projected.y - viewBounds.minY) * scale,
    };
  };
  const worldRect = (world: Rect, fill: string, stroke?: string) => {
    const points = [
      map({ x: world.x, y: world.y }),
      map({ x: world.x + world.width, y: world.y }),
      map({ x: world.x + world.width, y: world.y + world.height }),
      map({ x: world.x, y: world.y + world.height }),
    ];
    context.beginPath();
    context.moveTo(points[0].x, points[0].y);
    for (const point of points.slice(1)) context.lineTo(point.x, point.y);
    context.closePath();
    context.fillStyle = fill;
    context.fill();
    if (stroke) {
      context.strokeStyle = stroke;
      context.lineWidth = 1.4;
      context.stroke();
    }
  };
  const polyline = (
    points: readonly Point[],
    stroke: string,
    width: number,
    dash: number[] = [],
  ) => {
    if (points.length < 2) return;
    context.beginPath();
    const first = map(points[0]);
    context.moveTo(first.x, first.y);
    for (const point of points.slice(1)) {
      const mapped = map(point);
      context.lineTo(mapped.x, mapped.y);
    }
    context.strokeStyle = stroke;
    context.lineWidth = width;
    context.setLineDash(dash);
    context.lineCap = "round";
    context.lineJoin = "round";
    context.stroke();
    context.setLineDash([]);
  };
  const polygon = (
    points: readonly Point[],
    fill: string,
    stroke: string,
    width = 1.5,
  ) => {
    if (points.length < 3) return;
    context.beginPath();
    const first = map(points[0]);
    context.moveTo(first.x, first.y);
    for (const point of points.slice(1)) {
      const mapped = map(point);
      context.lineTo(mapped.x, mapped.y);
    }
    context.closePath();
    context.fillStyle = fill;
    context.fill();
    context.strokeStyle = stroke;
    context.lineWidth = width;
    context.stroke();
  };
  const localRectangle = (
    pose: Pose,
    centerX: number,
    centerY: number,
    length: number,
    width: number,
  ) =>
    transformPolygon(
      [
        { x: centerX + length / 2, y: centerY + width / 2 },
        { x: centerX - length / 2, y: centerY + width / 2 },
        { x: centerX - length / 2, y: centerY - width / 2 },
        { x: centerX + length / 2, y: centerY - width / 2 },
      ],
      pose,
    );
  const worldCircle = (
    center: Point,
    radiusM: number,
    fill: string,
    stroke?: string,
    width = 1.5,
  ) => {
    const mapped = map(center);
    context.beginPath();
    context.arc(mapped.x, mapped.y, radiusM * scale, 0, Math.PI * 2);
    context.fillStyle = fill;
    context.fill();
    if (stroke) {
      context.strokeStyle = stroke;
      context.lineWidth = width;
      context.stroke();
    }
  };

  context.fillStyle = "#dde3d3";
  context.fillRect(0, 0, rect.width, rect.height);
  context.strokeStyle = "rgba(69, 91, 67, .12)";
  context.lineWidth = 1;
  for (let y = WORLD.minY + 1; y < WORLD.maxY; y += 2.2) {
    for (
      let x = WORLD.minX + 1 + (Math.floor(y) % 2) * 0.7;
      x < WORLD.maxX - 2;
      x += 2.6
    ) {
      const blade = map({ x, y });
      context.beginPath();
      context.moveTo(blade.x - 2, blade.y + 2);
      context.lineTo(blade.x, blade.y - 2);
      context.lineTo(blade.x + 1.5, blade.y + 1);
      context.stroke();
    }
  }

  const road: Rect = {
    x: WORLD.minX,
    y: options.scenario.roadCenterY - options.scenario.roadWidthM / 2,
    width: WORLD.maxX - WORLD.minX,
    height: options.scenario.roadWidthM,
  };
  worldRect(road, "#c9c4ba", "#a29d93");
  const roadTop = map({
    x: WORLD.minX,
    y: options.scenario.roadCenterY + options.scenario.roadWidthM / 2,
  });
  const roadTopEnd = map({
    x: WORLD.maxX,
    y: options.scenario.roadCenterY + options.scenario.roadWidthM / 2,
  });
  const roadBottom = map({
    x: WORLD.minX,
    y: options.scenario.roadCenterY - options.scenario.roadWidthM / 2,
  });
  const roadBottomEnd = map({
    x: WORLD.maxX,
    y: options.scenario.roadCenterY - options.scenario.roadWidthM / 2,
  });
  context.strokeStyle = "rgba(79, 75, 67, .28)";
  context.lineWidth = 4;
  context.beginPath();
  context.moveTo(roadTop.x, roadTop.y);
  context.lineTo(roadTopEnd.x, roadTopEnd.y);
  context.moveTo(roadBottom.x, roadBottom.y);
  context.lineTo(roadBottomEnd.x, roadBottomEnd.y);
  context.stroke();
  const centreLeft = map({
    x: WORLD.minX,
    y: options.scenario.roadCenterY,
  });
  const centreRight = map({
    x: WORLD.maxX,
    y: options.scenario.roadCenterY,
  });
  context.beginPath();
  context.moveTo(centreLeft.x, centreLeft.y);
  context.lineTo(centreRight.x, centreRight.y);
  context.setLineDash([13, 12]);
  context.strokeStyle = "rgba(255,255,255,.55)";
  context.lineWidth = 1.5;
  context.stroke();
  context.setLineDash([]);

  if (!options.scenario.tutorial) {
    worldRect(options.scenario.pad, "#d9c39a");
    const padEntranceY =
      options.scenario.sideSign === 1
        ? options.scenario.pad.y
        : options.scenario.pad.y + options.scenario.pad.height;
    const padFarY =
      options.scenario.sideSign === 1
        ? options.scenario.pad.y + options.scenario.pad.height
        : options.scenario.pad.y;
    const padOutline = [
      map({ x: options.scenario.pad.x, y: padEntranceY }),
      map({ x: options.scenario.pad.x, y: padFarY }),
      map({
        x: options.scenario.pad.x + options.scenario.pad.width,
        y: padFarY,
      }),
      map({
        x: options.scenario.pad.x + options.scenario.pad.width,
        y: padEntranceY,
      }),
    ];
    context.beginPath();
    context.moveTo(padOutline[0].x, padOutline[0].y);
    for (const point of padOutline.slice(1)) {
      context.lineTo(point.x, point.y);
    }
    context.strokeStyle = "#8d7654";
    context.lineWidth = 1.4;
    context.stroke();
    const padCenterX =
      options.scenario.pad.x + options.scenario.pad.width / 2;
    const padStart = map({
      x: padCenterX,
      y: options.scenario.pad.y + 0.55,
    });
    const padEnd = map({
      x: padCenterX,
      y: options.scenario.pad.y + options.scenario.pad.height - 0.55,
    });
    context.beginPath();
    context.moveTo(padStart.x, padStart.y);
    context.lineTo(padEnd.x, padEnd.y);
    context.setLineDash([5, 8]);
    context.strokeStyle = "rgba(104,80,49,.55)";
    context.lineWidth = 1.2;
    context.stroke();
    context.setLineDash([]);
    for (
      let y = options.scenario.pad.y + 0.8;
      y < options.scenario.pad.y + options.scenario.pad.height - 0.5;
      y += 1.2
    ) {
      const left = map({ x: options.scenario.pad.x + 0.45, y });
      const right = map({
        x: options.scenario.pad.x + options.scenario.pad.width - 0.45,
        y: y + 0.45,
      });
      context.beginPath();
      context.moveTo(left.x, left.y);
      context.lineTo(right.x, right.y);
      context.strokeStyle = "rgba(122, 92, 54, .12)";
      context.lineWidth = 1;
      context.stroke();
    }
  }

  for (const obstacle of options.scenario.obstacles) {
    if (obstacle.kind === "circle") {
      const center = map(obstacle.center);
      const active = obstacle.id === options.incidentObstacleId;
      context.beginPath();
      context.arc(center.x, center.y, obstacle.radiusM * scale, 0, Math.PI * 2);
      context.fillStyle = active ? "#c75143" : "#52674b";
      context.fill();
      context.strokeStyle = active ? "#fff1df" : "#31452f";
      context.lineWidth = active ? 4 : 2;
      context.stroke();
      context.beginPath();
      context.arc(
        center.x,
        center.y,
        Math.max(2, obstacle.radiusM * scale * 0.26),
        0,
        Math.PI * 2,
      );
      context.fillStyle = "#d8c5a0";
      context.fill();
    } else {
      polygon(obstacle.points, "#52674b", "#31452f");
    }
  }

  if (options.ghostOn && !options.scenario.tutorial) {
    const maneuver = options.maneuverPlan.ok
      ? options.maneuverPlan.maneuver
      : null;
    if (maneuver) {
      polyline(
        maneuver.samples
          .slice(0, maneuver.reversalSampleIndex + 1)
          .map((sample) => sample.trailerRearCenter),
        "rgba(39,112,122,.52)",
        4,
        [10, 8],
      );
      polyline(
        maneuver.samples
          .slice(maneuver.reversalSampleIndex)
          .map((sample) => sample.trailerRearCenter),
        "rgba(39,112,122,.82)",
        5,
        [11, 7],
      );
    }
  }

  const frameLimit =
    options.replayIndex === null
      ? options.actualFrames.length
      : Math.min(options.actualFrames.length, options.replayIndex + 1);
  const traceVertexBudget = Math.max(2, Math.floor(rect.width));
  const actualStride = Math.max(
    1,
    Math.ceil(frameLimit / traceVertexBudget),
  );
  const actualPath = options.actualFrames
    .slice(0, frameLimit)
    .filter((_, index) => index % actualStride === 0)
    .map((frame) => getTrailerRearCenterPoint(frame.state, options.config));
  polyline(actualPath, "rgba(31,38,33,.35)", 2);

  if (options.predictionOn) {
    const predictionDirection =
      options.direction === 0 ? options.lastDirection : options.direction;
    const samples = simulateFutureTrajectory(
      options.state,
      {
        steeringWheelDeg: options.steeringWheelDeg,
        speedMps: predictionDirection * options.driveSpeedMps,
      },
      {
        durationSeconds: 3.2,
        sampleIntervalSeconds: 0.18,
        config: options.config,
      },
    );
    polyline(
      samples.map((sample) =>
        getTrailerRearCenterPoint(sample.state, options.config),
      ),
      "#db6f36",
      3.5,
      [3, 7],
    );
  }

  if (!options.scenario.tutorial) {
    const target = options.scenario.targetPose;
    const trailer = options.config.trailer;
    const targetPolygon = transformPolygon(
      [
        { x: trailer.axleToBodyFrontM, y: trailer.bodyWidthM / 2 },
        { x: -trailer.axleToBodyRearM, y: trailer.bodyWidthM / 2 },
        { x: -trailer.axleToBodyRearM, y: -trailer.bodyWidthM / 2 },
        { x: trailer.axleToBodyFrontM, y: -trailer.bodyWidthM / 2 },
      ],
      target,
    );
    const targetWheels = transformPolygon(
      [
        {
          x: trailer.wheelEnvelopeLengthM / 2,
          y: trailer.overallWidthM / 2,
        },
        {
          x: -trailer.wheelEnvelopeLengthM / 2,
          y: trailer.overallWidthM / 2,
        },
        {
          x: -trailer.wheelEnvelopeLengthM / 2,
          y: -trailer.overallWidthM / 2,
        },
        {
          x: trailer.wheelEnvelopeLengthM / 2,
          y: -trailer.overallWidthM / 2,
        },
      ],
      target,
    );
    context.setLineDash([5, 5]);
    polygon(
      targetWheels,
      "rgba(255,255,255,.06)",
      "rgba(255,255,255,.55)",
      1.5,
    );
    polygon(
      targetPolygon,
      "rgba(255,255,255,.12)",
      "rgba(255,255,255,.88)",
      2,
    );
    context.setLineDash([]);
    const targetRear = localPointToWorld(
      { x: -trailer.axleToBodyRearM, y: 0 },
      target,
    );
    worldCircle(targetRear, 0.13, "#fffdf7", "#2d7f88", 2);
    const targetRearLabel = map(targetRear);
    context.fillStyle = "rgba(25,34,28,.72)";
    context.font = "700 8px ui-monospace, SFMono-Regular, Menlo, monospace";
    context.fillText("REAR TARGET", targetRearLabel.x + 7, targetRearLabel.y - 6);
  }

  const truckPose: Pose = {
    position: options.state.truckRearAxle,
    headingRad: options.state.truckHeadingRad,
  };
  const trailerAxle = getTrailerAxlePoint(options.state, options.config);
  const trailerPose: Pose = {
    position: trailerAxle,
    headingRad: options.state.trailerHeadingRad,
  };
  const roadWheelAngleRad = steeringWheelDegToRoadWheelRad(
    options.steeringWheelDeg,
    options.config.steering,
  );

  const bodies = getRigBodyPolygons(options.state, options.config);
  const truck = options.config.truck;
  const trailer = options.config.trailer;
  const truckTireWidthM = 0.28;
  const truckTireLengthM = 0.78;
  for (const axleX of [0, truck.wheelbaseM]) {
    for (const side of [-1, 1]) {
      const tireCenter = localPointToWorld(
        {
          x: axleX,
          y: side * (truck.bodyWidthM / 2 + truckTireWidthM * 0.24),
        },
        truckPose,
      );
      const tirePose: Pose = {
        position: tireCenter,
        headingRad:
          truckPose.headingRad +
          (axleX === truck.wheelbaseM ? roadWheelAngleRad : 0),
      };
      polygon(
        localRectangle(tirePose, 0, 0, truckTireLengthM, truckTireWidthM),
        "#171d19",
        "#080b09",
        1,
      );
    }
  }

  const trailerSideEnvelopeM = Math.max(
    0.18,
    (trailer.overallWidthM - trailer.bodyWidthM) / 2,
  );
  for (const side of [-1, 1]) {
    const sideCenter =
      side * (trailer.bodyWidthM / 2 + trailerSideEnvelopeM / 2);
    polygon(
      localRectangle(
        trailerPose,
        0,
        sideCenter,
        trailer.wheelEnvelopeLengthM,
        trailerSideEnvelopeM,
      ),
      "#1b211d",
      "#080b09",
      1.25,
    );
    polygon(
      localRectangle(
        trailerPose,
        0.04,
        side * (trailer.bodyWidthM / 2 + trailerSideEnvelopeM * 0.18),
        trailer.wheelEnvelopeLengthM + 0.16,
        Math.max(0.1, trailerSideEnvelopeM * 0.46),
      ),
      "#495149",
      "#202621",
      1,
    );
  }

  for (const rail of bodies.trailerTongue) {
    polygon(rail, "#4a504b", "#171b18", 1.25);
  }

  polygon(bodies.trailer, "#d97a43", "#5e3427", 2.2);
  const trailerBodyLength =
    trailer.axleToBodyFrontM + trailer.axleToBodyRearM;
  const trailerBodyCenter =
    (trailer.axleToBodyFrontM - trailer.axleToBodyRearM) / 2;
  polygon(
    localRectangle(
      trailerPose,
      trailerBodyCenter,
      0,
      Math.max(0.3, trailerBodyLength - 0.3),
      Math.max(0.3, trailer.bodyWidthM - 0.24),
    ),
    "#df8950",
    "rgba(255, 228, 197, .55)",
    1.2,
  );
  polygon(
    localRectangle(
      trailerPose,
      0.45,
      0,
      1.25,
      Math.min(0.92, trailer.bodyWidthM * 0.64),
    ),
    "#355d62",
    "#1d3d41",
    1.2,
  );
  for (const dividerX of [0.12, 0.45, 0.78]) {
    const solarA = localPointToWorld(
      { x: dividerX, y: Math.min(0.46, trailer.bodyWidthM * 0.32) },
      trailerPose,
    );
    const solarB = localPointToWorld(
      { x: dividerX, y: -Math.min(0.46, trailer.bodyWidthM * 0.32) },
      trailerPose,
    );
    polyline([solarA, solarB], "rgba(210,235,230,.42)", 0.8);
  }
  worldCircle(
    localPointToWorld({ x: -0.72, y: 0 }, trailerPose),
    0.27,
    "#f0d9ba",
    "#78472f",
    1.2,
  );
  for (const rackX of [
    trailer.axleToBodyFrontM - 0.42,
    -trailer.axleToBodyRearM + 0.48,
  ]) {
    polyline(
      [
        localPointToWorld(
          { x: rackX, y: trailer.bodyWidthM / 2 - 0.1 },
          trailerPose,
        ),
        localPointToWorld(
          { x: rackX, y: -trailer.bodyWidthM / 2 + 0.1 },
          trailerPose,
        ),
      ],
      "rgba(83,50,37,.72)",
      2,
    );
  }

  const truckFrontM = truck.rearAxleToFrontBumperM;
  const truckRearM = truck.rearAxleToRearBumperM;
  if (options.vehicleStyle === "suv") {
    const incognito = "#8c8f8b";
    const incognitoHighlight = "#a5a7a2";
    const incognitoShadow = "#6e726f";
    const darkTrim = "#303735";
    const roofGlass = "#29383a";
    polygon(bodies.truck, incognito, "#303633", 2.2);

    // A continuous roof and cargo cabin distinguishes the GX from the
    // separate cab-and-bed pickup silhouette.
    polygon(
      transformPolygon(
        [
          { x: 2.58, y: truck.bodyWidthM / 2 - 0.2 },
          { x: -0.62, y: truck.bodyWidthM / 2 - 0.16 },
          { x: -0.78, y: truck.bodyWidthM / 2 - 0.34 },
          { x: -0.78, y: -truck.bodyWidthM / 2 + 0.34 },
          { x: -0.62, y: -truck.bodyWidthM / 2 + 0.16 },
          { x: 2.58, y: -truck.bodyWidthM / 2 + 0.2 },
        ],
        truckPose,
      ),
      incognitoHighlight,
      "rgba(238,239,232,.42)",
      1,
    );
    polygon(
      localRectangle(
        truckPose,
        -0.87,
        0,
        0.38,
        truck.bodyWidthM - 0.16,
      ),
      incognitoShadow,
      darkTrim,
      1,
    );
    polyline(
      [
        localPointToWorld(
          { x: -0.94, y: truck.bodyWidthM / 2 - 0.14 },
          truckPose,
        ),
        localPointToWorld(
          { x: -0.94, y: -truck.bodyWidthM / 2 + 0.14 },
          truckPose,
        ),
      ],
      "#a64232",
      2.4,
    );

    const roofWidth = truck.bodyWidthM - 0.46;
    for (const [centerX, length] of [
      [-0.14, 0.72],
      [0.65, 0.72],
      [1.46, 0.74],
    ] as const) {
      polygon(
        localRectangle(
          truckPose,
          centerX,
          0,
          length,
          roofWidth,
        ),
        roofGlass,
        "#1d2829",
        0.9,
      );
    }
    polygon(
      transformPolygon(
        [
          { x: 2.44, y: roofWidth / 2 - 0.04 },
          { x: 1.86, y: roofWidth / 2 },
          { x: 1.86, y: -roofWidth / 2 },
          { x: 2.44, y: -roofWidth / 2 + 0.04 },
        ],
        truckPose,
      ),
      "#334548",
      "#1d2829",
      1,
    );
    polygon(
      localRectangle(
        truckPose,
        (2.56 + truckFrontM - 0.12) / 2,
        0,
        Math.max(0.35, truckFrontM - 2.68),
        truck.bodyWidthM - 0.22,
      ),
      incognito,
      "rgba(234,236,229,.42)",
      1,
    );
    for (const side of [-1, 1]) {
      polyline(
        [
          localPointToWorld(
            { x: -0.48, y: side * (truck.bodyWidthM / 2 - 0.24) },
            truckPose,
          ),
          localPointToWorld(
            { x: 2.22, y: side * (truck.bodyWidthM / 2 - 0.24) },
            truckPose,
          ),
        ],
        darkTrim,
        1.7,
      );
      polygon(
        localRectangle(
          truckPose,
          2.25,
          side * (truck.bodyWidthM / 2 + 0.1),
          0.25,
          0.18,
        ),
        darkTrim,
        "#151a19",
        0.8,
      );
    }
    polyline(
      [
        localPointToWorld(
          { x: truckFrontM - 0.17, y: truck.bodyWidthM * 0.26 },
          truckPose,
        ),
        localPointToWorld(
          { x: truckFrontM - 0.17, y: -truck.bodyWidthM * 0.26 },
          truckPose,
        ),
      ],
      darkTrim,
      2.4,
    );
  } else {
    const blueJeans = "#2d526c";
    const blueJeansHighlight = "#456d86";
    const blueJeansShadow = "#1e3c52";
    const pickupGlass = "#21363f";
    const pickupTrim = "#102633";
    const pickupBedLengthM = inchesToMetres(78.9);
    const pickupTailgateInsetM = inchesToMetres(4.7);
    const pickupBedRearX = -truckRearM + pickupTailgateInsetM;
    const pickupBedFrontX = pickupBedRearX + pickupBedLengthM;
    const pickupBedCenterX = (pickupBedRearX + pickupBedFrontX) / 2;
    const pickupCabFrontX = 3.3;
    const pickupCabCenterX =
      (pickupBedFrontX + pickupCabFrontX) / 2;
    polygon(bodies.truck, blueJeans, pickupTrim, 2.2);

    // The 145-inch-wheelbase SuperCab places its 6.5-foot bed behind a
    // visibly longer two-row cab, with a separate hood ahead of it.
    polygon(
      localRectangle(
        truckPose,
        pickupBedCenterX,
        0,
        pickupBedLengthM,
        truck.bodyWidthM - 0.2,
      ),
      blueJeansShadow,
      "rgba(210,226,235,.34)",
      1,
    );
    polygon(
      localRectangle(
        truckPose,
        pickupBedCenterX,
        0,
        Math.max(0.45, pickupBedLengthM - 0.2),
        truck.bodyWidthM - 0.46,
      ),
      "#172f40",
      pickupTrim,
      1,
    );
    for (const railSide of [-1, 1]) {
      polyline(
        [
          localPointToWorld(
            {
              x: pickupBedRearX + 0.05,
              y: railSide * (truck.bodyWidthM / 2 - 0.13),
            },
            truckPose,
          ),
          localPointToWorld(
            {
              x: pickupBedFrontX - 0.05,
              y: railSide * (truck.bodyWidthM / 2 - 0.13),
            },
            truckPose,
          ),
        ],
        blueJeansHighlight,
        2,
      );
    }
    polyline(
      [
        localPointToWorld(
          { x: pickupBedRearX, y: truck.bodyWidthM / 2 - 0.12 },
          truckPose,
        ),
        localPointToWorld(
          { x: pickupBedRearX, y: -truck.bodyWidthM / 2 + 0.12 },
          truckPose,
        ),
      ],
      "#9f3d38",
      2,
    );
    polygon(
      localRectangle(
        truckPose,
        pickupCabCenterX,
        0,
        pickupCabFrontX - pickupBedFrontX,
        truck.bodyWidthM - 0.22,
      ),
      blueJeansHighlight,
      "rgba(219,232,239,.4)",
      1,
    );
    polygon(
      transformPolygon(
        [
          { x: 3.24, y: truck.bodyWidthM / 2 - 0.29 },
          { x: 2.82, y: truck.bodyWidthM / 2 - 0.22 },
          { x: 2.82, y: -truck.bodyWidthM / 2 + 0.22 },
          { x: 3.24, y: -truck.bodyWidthM / 2 + 0.29 },
        ],
        truckPose,
      ),
      pickupGlass,
      "#152933",
      1,
    );
    for (const [centerX, length] of [
      [1.34, 0.72],
      [2.16, 0.78],
    ] as const) {
      polygon(
        localRectangle(
          truckPose,
          centerX,
          0,
          length,
          truck.bodyWidthM - 0.5,
        ),
        pickupGlass,
        "#152933",
        0.9,
      );
    }
    polygon(
      localRectangle(
        truckPose,
        (3.28 + truckFrontM - 0.14) / 2,
        0,
        Math.max(0.42, truckFrontM - 3.42),
        truck.bodyWidthM - 0.2,
      ),
      blueJeans,
      "rgba(218,230,238,.38)",
      1,
    );
    polyline(
      [
        localPointToWorld(
          { x: truckFrontM - 0.16, y: truck.bodyWidthM * 0.26 },
          truckPose,
        ),
        localPointToWorld(
          { x: truckFrontM - 0.16, y: -truck.bodyWidthM * 0.26 },
          truckPose,
        ),
      ],
      pickupTrim,
      2.2,
    );
  }
  for (const side of [-1, 1]) {
    const lamp = localPointToWorld(
      {
        x: truckFrontM - 0.1,
        y: side * (truck.bodyWidthM * 0.31),
      },
      truckPose,
    );
    worldCircle(lamp, 0.07, "#f3e0a0", "#68705f", 0.8);
  }

  const axleA = localPointToWorld(
    { x: 0, y: options.config.trailer.overallWidthM / 2 + 0.04 },
    trailerPose,
  );
  const axleB = localPointToWorld(
    { x: 0, y: -options.config.trailer.overallWidthM / 2 - 0.04 },
    trailerPose,
  );
  polyline([axleA, axleB], "rgba(32,38,33,.72)", 2.25);
  worldCircle(axleA, 0.1, "#d8c6a7", "#171d19", 1);
  worldCircle(axleB, 0.1, "#d8c6a7", "#171d19", 1);

  const hitch = getHitchPoint(options.state, options.config);
  const hitchMapped = map(hitch);
  context.beginPath();
  context.arc(hitchMapped.x, hitchMapped.y, 4.2, 0, Math.PI * 2);
  context.fillStyle = "#f4e7ca";
  context.fill();
  context.strokeStyle = "#202621";
  context.lineWidth = 1.5;
  context.stroke();
  worldCircle(
    getTrailerRearCenterPoint(options.state, options.config),
    0.11,
    "#f7e7c8",
    "#5e3427",
    1.5,
  );

  if (options.recoveryActive && options.recoveryPath.length > 1) {
    polyline(options.recoveryPath, "rgba(216,105,49,.92)", 4, [8, 7]);
    if (options.recoveryCheckpoint) {
      const checkpoint = map(options.recoveryCheckpoint);
      context.beginPath();
      context.arc(checkpoint.x, checkpoint.y, 7, 0, Math.PI * 2);
      context.fillStyle = "#f4e7ca";
      context.fill();
      context.strokeStyle = "#d86931";
      context.lineWidth = 3;
      context.stroke();
    }
  }

  if (options.scenario.tutorial) {
    const setup = map(options.scenario.setupRearAxle);
    context.beginPath();
    context.arc(setup.x, setup.y, 10, 0, Math.PI * 2);
    context.fillStyle = "rgba(238,181,64,.2)";
    context.fill();
    context.strokeStyle = "#d89a22";
    context.lineWidth = 2;
    context.stroke();

    context.fillStyle = "rgba(25,34,28,.74)";
    context.font = "600 11px ui-monospace, SFMono-Regular, Menlo, monospace";
    context.fillText("OPEN PRACTICE AREA", setup.x + 14, setup.y - 9);
  }
}
