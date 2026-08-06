/**
 * Pure campsite-maneuver planning.
 *
 * The public seam is deliberately small: describe the rig, target, and
 * drivable region; receive either one verified reference maneuver or an
 * explicit failure.  The planner never falls back to a canned path.
 *
 * A maneuver is represented by two smooth steering functions:
 *
 * 1. drive the real rig forward from its starting state;
 * 2. drive an aligned rig forward out of the final campsite pose;
 * 3. require both forward integrations to meet at the same complete RigState;
 * 4. time-reverse the second integration for the actual back-in.
 *
 * This follows the stable direction of the authoritative vehicle model.  It
 * avoids reconstructing the truck from a prescribed trailer curve, whose
 * articulation dynamics are exponentially ill-conditioned in forward arc
 * length.
 */
import {
  DEFAULT_RIG_CONFIG,
  advanceRig,
  coachingCreepSpeedMps,
  computeTrailerPlacementError,
  degreesToRadians,
  distancePointToSegment,
  getArticulationAngleRad,
  getMinimumRigClearanceM,
  getRigBodyPolygons,
  getRigCollisions,
  getTrailerRearCenterPoint,
  headingVector,
  leftNormal,
  maximumSteeringWheelAngleDeg,
  moveSteeringWheelToward,
  normalizeAngle,
  pointInPolygon,
  rigSelfIntersects,
  type Obstacle,
  type Point,
  type Pose,
  type RigConfig,
  type RigState,
} from "./simulator-model";

export type CampsiteSide = "driver" | "passenger";
export type ManeuverPhase =
  | "setup"
  | "backing"
  | "pull-up"
  | "final-backing";
export type ManeuverGear = "forward" | "reverse" | "stopped";

export interface CampsiteManeuverRequest {
  readonly startState: RigState;
  readonly side: CampsiteSide;
  readonly targetTrailerPose: Pose;
  /**
   * Width of the approach road, used to scale the setup swoop to the lateral
   * space that is actually available to this rig.
   */
  readonly approachRoadWidthM: number;
  /**
   * A simple world-space polygon containing every surface the complete rig may
   * occupy.  The v1 campsite supplies the union of its road and pad.
   */
  readonly drivableArea: readonly Point[];
  readonly obstacles: readonly Obstacle[];
  readonly config?: RigConfig;
  readonly maxSteeringWheelTurnsPerSecond: number;
}

export interface ManeuverSample {
  readonly timeSeconds: number;
  readonly phase: ManeuverPhase;
  readonly gear: ManeuverGear;
  readonly state: RigState;
  readonly steeringWheelDeg: number;
  readonly trailerRearCenter: Point;
}

export interface ManeuverCertificate {
  readonly planner: "smooth-control-direct-shooting-v1";
  readonly verifiedSampleCount: number;
  /** Distance from sampled body points to the road/pad boundary. */
  readonly minimumDrivableMarginM: number;
  readonly minimumObstacleClearanceM: number;
  readonly maximumAbsArticulationRad: number;
  readonly finalPositionErrorM: number;
  readonly finalHeadingErrorRad: number;
  readonly handoffPositionMismatchM: number;
  readonly handoffHeadingMismatchRad: number;
  readonly steeringSlewLimitDegPerSecond: number;
}

/** Kept as a source-compatible name for callers written against early v1. */
export type RobustnessCertificate = ManeuverCertificate;

export interface CampsiteManeuver {
  readonly samples: readonly ManeuverSample[];
  readonly segments: readonly ManeuverSegment[];
  readonly reversalSampleIndex: number;
  readonly endState: RigState;
  readonly certificate: ManeuverCertificate;
}

export interface ManeuverSegment {
  readonly phase: ManeuverPhase;
  readonly gear: ManeuverGear;
  readonly startSampleIndex: number;
  readonly endSampleIndex: number;
}

export type CampsiteManeuverFailureReason =
  | "invalid-request"
  | "side-mismatch"
  | "unsafe-start"
  | "no-robust-path"
  | "validation-failed";

export type CampsiteManeuverResult =
  | { readonly ok: true; readonly maneuver: CampsiteManeuver }
  | {
      readonly ok: false;
      readonly reason: CampsiteManeuverFailureReason;
      readonly message: string;
    };

interface SmoothControlPlan {
  readonly setupLengthM: number;
  /** Passenger-side normalized steering controls; driver side mirrors them. */
  readonly setupControlPoints: readonly number[];
  /** Straight pull-out distance before the curved leg begins. */
  readonly pulloutStraightM: number;
  readonly pulloutLengthM: number;
  readonly pulloutControlPoints: readonly number[];
}

interface SpatialLeg {
  readonly states: readonly RigState[];
  readonly steeringWheelDeg: readonly number[];
  readonly stepDistancesM: readonly number[];
}

interface PlanEvaluation {
  readonly plan: SmoothControlPlan;
  readonly score: number;
  readonly feasible: boolean;
  readonly setup: SpatialLeg;
  readonly pullout: SpatialLeg;
  readonly handoffPositionMismatchM: number;
  readonly handoffHeadingMismatchRad: number;
  readonly minimumDrivableMarginM: number;
  readonly minimumObstacleClearanceM: number;
  readonly maximumAbsArticulationRad: number;
  readonly maximumAbsSteeringFraction: number;
  readonly setupSteeringEpisodeCount: number;
  readonly swoopAwayM: number;
  readonly swoopReturnM: number;
  readonly collisionCount: number;
  readonly selfIntersectionCount: number;
}

const SPLINE_DEGREE = 3;
const CONTROL_POINT_COUNT = 10;
const COARSE_SPATIAL_STEP_M = 0.18;
const VERIFIED_SPATIAL_STEP_M = 0.04;
const MINIMUM_DRIVABLE_MARGIN_M = 0.1;
const MINIMUM_OBSTACLE_CLEARANCE_M = 0.15;
const MAXIMUM_HANDOFF_POSITION_MISMATCH_M = 0.04;
const MAXIMUM_HANDOFF_HEADING_MISMATCH_RAD = degreesToRadians(1);
const MAXIMUM_POSITION_ERROR_M = 0.08;
const MAXIMUM_HEADING_ERROR_RAD = degreesToRadians(1);
const ARTICULATION_RESERVE_RAD = degreesToRadians(7.5);
const MAXIMUM_STEERING_FRACTION = 0.965;
const MAXIMUM_SETUP_STEERING_EPISODES = 2;
const MATERIAL_STEERING_WHEEL_ANGLE_DEG = 30;
const SAMPLE_INTERVAL_SECONDS = 0.12;
const CANONICAL_TARGET_DEPTH_M = 10.9;
const ZERO_STEERING_CONTROL_POINTS = Object.freeze(
  Array<number>(CONTROL_POINT_COUNT).fill(0),
);

function swoopTargets(
  request: CampsiteManeuverRequest,
): { awayM: number; returnM: number } {
  const config = request.config ?? DEFAULT_RIG_CONFIG;
  const widestRigSectionM = Math.max(
    config.truck.bodyWidthM,
    config.trailer.overallWidthM,
  );
  const oneSideRoadMarginM = Math.max(
    0,
    (request.approachRoadWidthM - widestRigSectionM) / 2,
  );
  const minimumTruckTurningRadiusM =
    config.truck.wheelbaseM /
    Math.tan(
      degreesToRadians(config.steering.maxRoadWheelAngleDeg),
    );
  const maneuverableLateralM = Math.max(
    0,
    oneSideRoadMarginM - minimumTruckTurningRadiusM / 3,
  );
  // Reserve one third of the minimum turning radius for the tow vehicle.
  // Use half of the remaining lateral room, with one seventh of the raw road
  // margin as the observable floor. A short-wheelbase vehicle therefore uses
  // more of the same road without asking a long-wheelbase rig to trace an
  // infeasible lateral return before the trailer has responded.
  const awayM = Math.max(
    oneSideRoadMarginM / 7,
    maneuverableLateralM / 2,
  );
  const returnM = Math.max(
    0,
    maneuverableLateralM - oneSideRoadMarginM / 3,
  );
  return { awayM, returnM };
}

/**
 * Canonical default-rig warm start, generated offline by
 * scripts/solve-campsite-maneuver.py.  These are spline coefficients, not
 * steering phases or waypoints.  Every use is re-integrated and re-verified.
 */
const CANONICAL_WARM_STARTS: readonly SmoothControlPlan[] = Object.freeze([
  {
    setupLengthM: 24.704481783783763,
    setupControlPoints: Object.freeze([
      0,
      0.2852695445662,
      0.1557340762709,
      -0.1657196824984,
      -0.190465195362,
      -0.0000005324663536796,
      -0.000000001462750253141,
      -0.0000001434880681157,
      -0.177081734384,
      -0.9600005403117,
    ]),
    pulloutStraightM: 0,
    pulloutLengthM: 15.6288298296611,
    pulloutControlPoints: Object.freeze([
      -0.2568963710878,
      -0.6409263335305,
      -0.9678601406267,
      -0.9529074264201,
      -0.9723751464538,
      -0.8145914719348,
      -0.906806110908,
      -0.6970571851197,
      0.278159992658,
      0.9600005185149,
    ]),
  },
  // Low-articulation solution normalized into default-rig coordinates.
  // scaleWarmStartForRig maps it back to each configured rig before the
  // planner re-integrates, matches, and certifies the complete maneuver.
  {
    setupLengthM: 26.804751151592367,
    setupControlPoints: Object.freeze([
      0,
      0.6725337302266864,
      -0.067955242374616,
      -0.6847400807894468,
      0.10997034871521383,
      0.25773189944368996,
      0.6123691029583072,
      0.23105631243207558,
      -0.47140270802981377,
      -0.774939603338658,
    ]),
    pulloutStraightM: 0,
    pulloutLengthM: 16.300875216060604,
    pulloutControlPoints: Object.freeze([
      -0.2431171483355536,
      -0.6119647529757168,
      -0.772232260068135,
      -0.6432284691032009,
      -0.8676543741426448,
      -0.6530838508245944,
      -0.6092477431474659,
      -0.6403791214263003,
      0.43623819823597804,
      1.013702049002917,
    ]),
  },
  // Moderate one-sign-change short-wheelbase solution. It retains the
  // challenge-safe basin while the following seed serves rigs whose shorter
  // wheelbase supports the larger turnability-scaled setup.
  {
    setupLengthM: 28.47493495414464,
    setupControlPoints: Object.freeze([
      0,
      0.33304523661175306,
      0.04845880389596715,
      -0.2619262974434769,
      0,
      0,
      0,
      0,
      0,
      -1.0563888167126223,
    ]),
    pulloutStraightM: 0,
    pulloutLengthM: 17.92918761864773,
    pulloutControlPoints: Object.freeze([
      -0.20122061588439175,
      -0.6430397426985266,
      -0.9552249128944105,
      -0.8686344857444196,
      -0.6727000371891008,
      -0.7253048319404309,
      -0.6779600432841598,
      -0.784226123690626,
      0.08806422038491914,
      1.0563888070429939,
    ]),
  },
  // One-sign-change short-wheelbase solution normalized into default-rig
  // coordinates. Its variation-diminishing spline seeds the intended single
  // away-then-toward setup instead of the oscillatory canonical basin.
  {
    setupLengthM: 28.72190760411394,
    setupControlPoints: Object.freeze([
      0,
      0.43135619258509933,
      0.18752810148699642,
      -0.2747735091528432,
      -0.2000900882002714,
      -0.000000024758607173209057,
      -0.0000000009695504548995717,
      -0.00000003930478692211055,
      -0.004900624524054765,
      -1.0563886522017623,
    ]),
    pulloutStraightM: 0,
    pulloutLengthM: 18.501704902349445,
    pulloutControlPoints: Object.freeze([
      -0.05071731299281934,
      -0.49726572767516375,
      -0.8896439984826168,
      -0.9290598759784245,
      -0.6856331340471103,
      -0.7321197744763516,
      -0.6886643190112286,
      -0.7925425090973527,
      0.044590167714000296,
      1.056388652124297,
    ]),
  },
]);

function isFiniteState(state: RigState): boolean {
  return (
    Number.isFinite(state.truckRearAxle.x) &&
    Number.isFinite(state.truckRearAxle.y) &&
    Number.isFinite(state.truckHeadingRad) &&
    Number.isFinite(state.trailerHeadingRad)
  );
}

function isFinitePose(pose: Pose): boolean {
  return (
    Number.isFinite(pose.position.x) &&
    Number.isFinite(pose.position.y) &&
    Number.isFinite(pose.headingRad)
  );
}

function polygonHasFiniteArea(points: readonly Point[]): boolean {
  if (points.length < 3) return false;
  let twiceArea = 0;
  for (let index = 0; index < points.length; index += 1) {
    const point = points[index];
    const next = points[(index + 1) % points.length];
    if (
      !Number.isFinite(point.x) ||
      !Number.isFinite(point.y)
    ) {
      return false;
    }
    twiceArea += point.x * next.y - next.x * point.y;
  }
  return Math.abs(twiceArea) > 1e-9;
}

function dot(a: Point, b: Point): number {
  return a.x * b.x + a.y * b.y;
}

function subtract(a: Point, b: Point): Point {
  return { x: a.x - b.x, y: a.y - b.y };
}

function clamp(value: number, minimum: number, maximum: number): number {
  return Math.min(maximum, Math.max(minimum, value));
}

function makeSplineKnots(controlPointCount: number): number[] {
  const knots = Array<number>(SPLINE_DEGREE + 1).fill(0);
  const internalKnotCount =
    controlPointCount - SPLINE_DEGREE - 1;
  for (let index = 1; index <= internalKnotCount; index += 1) {
    knots.push(index / (internalKnotCount + 1));
  }
  knots.push(...Array<number>(SPLINE_DEGREE + 1).fill(1));
  return knots;
}

const SPLINE_KNOTS = Object.freeze(
  makeSplineKnots(CONTROL_POINT_COUNT),
);

/** De Boor evaluation of the clamped uniform cubic steering spline. */
function evaluateSpline(
  controlPoints: readonly number[],
  progress: number,
): number {
  if (controlPoints.length !== CONTROL_POINT_COUNT) {
    throw new RangeError(
      `Expected ${CONTROL_POINT_COUNT} steering control points.`,
    );
  }
  const u = clamp(progress, 0, 1);
  if (u >= 1) return controlPoints.at(-1) ?? 0;
  let span = SPLINE_DEGREE;
  while (
    span < controlPoints.length &&
    !(SPLINE_KNOTS[span] <= u && u < SPLINE_KNOTS[span + 1])
  ) {
    span += 1;
  }
  span = Math.min(controlPoints.length - 1, span);
  const values = Array.from(
    { length: SPLINE_DEGREE + 1 },
    (_, index) =>
      controlPoints[span - SPLINE_DEGREE + index],
  );
  for (let level = 1; level <= SPLINE_DEGREE; level += 1) {
    for (
      let index = SPLINE_DEGREE;
      index >= level;
      index -= 1
    ) {
      const knotIndex = span - SPLINE_DEGREE + index;
      const denominator =
        SPLINE_KNOTS[knotIndex + SPLINE_DEGREE - level + 1] -
        SPLINE_KNOTS[knotIndex];
      const weight =
        denominator <= 1e-12
          ? 0
          : (u - SPLINE_KNOTS[knotIndex]) / denominator;
      values[index] =
        (1 - weight) * values[index - 1] +
        weight * values[index];
    }
  }
  return values[SPLINE_DEGREE];
}

function campsiteSteeringMirror(side: CampsiteSide): 1 | -1 {
  return side === "passenger" ? 1 : -1;
}

function evaluateSteeringFraction(
  controlPoints: readonly number[],
  progress: number,
  side: CampsiteSide,
): number {
  return (
    clamp(
      evaluateSpline(controlPoints, progress),
      -MAXIMUM_STEERING_FRACTION,
      MAXIMUM_STEERING_FRACTION,
    ) * campsiteSteeringMirror(side)
  );
}

function alignedTargetState(
  target: Pose,
  config: RigConfig,
): RigState {
  const forward = headingVector(target.headingRad);
  const truckToTrailerAxleM =
    config.truck.rearAxleToHitchM +
    config.trailer.hitchToAxleM;
  return {
    truckRearAxle: {
      x: target.position.x + forward.x * truckToTrailerAxleM,
      y: target.position.y + forward.y * truckToTrailerAxleM,
    },
    truckHeadingRad: normalizeAngle(target.headingRad),
    trailerHeadingRad: normalizeAngle(target.headingRad),
  };
}

function integrateSpatialLeg(
  initialState: RigState,
  lengthM: number,
  controlPoints: readonly number[],
  side: CampsiteSide,
  config: RigConfig,
  maximumSpatialStepM: number,
): SpatialLeg {
  const stepCount = Math.max(
    1,
    Math.ceil(lengthM / maximumSpatialStepM),
  );
  const stepDistanceM = lengthM / stepCount;
  const wheelLimitDeg = maximumSteeringWheelAngleDeg(config.steering);
  const states: RigState[] = [initialState];
  const steeringWheelDeg: number[] = [
    evaluateSteeringFraction(controlPoints, 0, side) *
      wheelLimitDeg,
  ];
  let state = initialState;
  for (let index = 0; index < stepCount; index += 1) {
    const progress = (index + 0.5) / stepCount;
    const wheelDeg =
      evaluateSteeringFraction(controlPoints, progress, side) *
      wheelLimitDeg;
    state = advanceRig(
      state,
      { steeringWheelDeg: wheelDeg, speedMps: 1 },
      stepDistanceM,
      config,
      Math.min(0.02, stepDistanceM),
    );
    states.push(state);
    steeringWheelDeg.push(wheelDeg);
  }
  return {
    states,
    steeringWheelDeg,
    stepDistancesM: Array<number>(stepCount).fill(stepDistanceM),
  };
}

function integratePulloutLeg(
  request: CampsiteManeuverRequest,
  plan: SmoothControlPlan,
  config: RigConfig,
  maximumSpatialStepM: number,
): SpatialLeg {
  const targetState = alignedTargetState(
    request.targetTrailerPose,
    config,
  );
  if (plan.pulloutStraightM <= 1e-9) {
    return integrateSpatialLeg(
      targetState,
      plan.pulloutLengthM,
      plan.pulloutControlPoints,
      request.side,
      config,
      maximumSpatialStepM,
    );
  }
  const straight = integrateSpatialLeg(
    targetState,
    plan.pulloutStraightM,
    ZERO_STEERING_CONTROL_POINTS,
    request.side,
    config,
    maximumSpatialStepM,
  );
  const curved = integrateSpatialLeg(
    straight.states.at(-1) ?? targetState,
    plan.pulloutLengthM,
    plan.pulloutControlPoints,
    request.side,
    config,
    maximumSpatialStepM,
  );
  return {
    states: [...straight.states, ...curved.states.slice(1)],
    steeringWheelDeg: [
      ...straight.steeringWheelDeg,
      ...curved.steeringWheelDeg.slice(1),
    ],
    stepDistancesM: [
      ...straight.stepDistancesM,
      ...curved.stepDistancesM,
    ],
  };
}

function bodyPolygons(state: RigState, config: RigConfig): readonly (readonly Point[])[] {
  const bodies = getRigBodyPolygons(state, config);
  return [
    bodies.truck,
    bodies.trailer,
    bodies.trailerWheels,
    ...bodies.trailerTongue,
  ];
}

function distanceToPolygonBoundary(
  point: Point,
  polygon: readonly Point[],
): number {
  let minimum = Number.POSITIVE_INFINITY;
  for (let index = 0; index < polygon.length; index += 1) {
    minimum = Math.min(
      minimum,
      distancePointToSegment(
        point,
        polygon[index],
        polygon[(index + 1) % polygon.length],
      ),
    );
  }
  return minimum;
}

function cross(a: Point, b: Point, c: Point): number {
  return (
    (b.x - a.x) * (c.y - a.y) -
    (b.y - a.y) * (c.x - a.x)
  );
}

function pointOnSegment(
  point: Point,
  start: Point,
  end: Point,
): boolean {
  return (
    Math.abs(cross(start, end, point)) <= 1e-9 &&
    point.x >= Math.min(start.x, end.x) - 1e-9 &&
    point.x <= Math.max(start.x, end.x) + 1e-9 &&
    point.y >= Math.min(start.y, end.y) - 1e-9 &&
    point.y <= Math.max(start.y, end.y) + 1e-9
  );
}

function segmentsIntersect(
  aStart: Point,
  aEnd: Point,
  bStart: Point,
  bEnd: Point,
): boolean {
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

function distanceBetweenSegments(
  aStart: Point,
  aEnd: Point,
  bStart: Point,
  bEnd: Point,
): number {
  if (segmentsIntersect(aStart, aEnd, bStart, bEnd)) return 0;
  return Math.min(
    distancePointToSegment(aStart, bStart, bEnd),
    distancePointToSegment(aEnd, bStart, bEnd),
    distancePointToSegment(bStart, aStart, aEnd),
    distancePointToSegment(bEnd, aStart, aEnd),
  );
}

/**
 * Exact containment margin for a polygon inside a possibly concave polygon.
 *
 * Vertex-only checks are insufficient for a concave road/pad union because a
 * body edge can leave and re-enter between two inside vertices.  A valid body
 * therefore needs every vertex inside and no body/boundary intersection; its
 * margin is the exact minimum segment-to-segment distance.
 */
function polygonContainmentMarginM(
  body: readonly Point[],
  drivableArea: readonly Point[],
): number {
  let minimum = Number.POSITIVE_INFINITY;
  let outsideDistance = Number.POSITIVE_INFINITY;
  let hasOutsideVertex = false;
  for (const point of body) {
    const distance = distanceToPolygonBoundary(point, drivableArea);
    minimum = Math.min(minimum, distance);
    if (!pointInPolygon(point, drivableArea)) {
      hasOutsideVertex = true;
      outsideDistance = Math.min(outsideDistance, distance);
    }
  }
  for (let bodyIndex = 0; bodyIndex < body.length; bodyIndex += 1) {
    const bodyStart = body[bodyIndex];
    const bodyEnd = body[(bodyIndex + 1) % body.length];
    for (
      let areaIndex = 0;
      areaIndex < drivableArea.length;
      areaIndex += 1
    ) {
      const areaStart = drivableArea[areaIndex];
      const areaEnd =
        drivableArea[(areaIndex + 1) % drivableArea.length];
      if (
        segmentsIntersect(
          bodyStart,
          bodyEnd,
          areaStart,
          areaEnd,
        )
      ) {
        return hasOutsideVertex
          ? -Math.max(outsideDistance, 1e-6)
          : 0;
      }
      minimum = Math.min(
        minimum,
        distanceBetweenSegments(
          bodyStart,
          bodyEnd,
          areaStart,
          areaEnd,
        ),
      );
    }
  }
  return hasOutsideVertex
    ? -Math.max(outsideDistance, 1e-6)
    : minimum;
}

function minimumStateDrivableMarginM(
  state: RigState,
  drivableArea: readonly Point[],
  config: RigConfig,
): number {
  let minimum = Number.POSITIVE_INFINITY;
  for (const polygon of bodyPolygons(state, config)) {
    minimum = Math.min(
      minimum,
      polygonContainmentMarginM(polygon, drivableArea),
    );
  }
  return minimum;
}

function maximumAbsSteeringFraction(
  plan: SmoothControlPlan,
): number {
  let maximum = 0;
  for (let index = 0; index <= 100; index += 1) {
    const progress = index / 100;
    maximum = Math.max(
      maximum,
      Math.abs(evaluateSpline(plan.setupControlPoints, progress)),
      Math.abs(evaluateSpline(plan.pulloutControlPoints, progress)),
    );
  }
  return maximum;
}

function materialSteeringEpisodeCount(
  steeringWheelDeg: readonly number[],
): number {
  let previousDirection = 0;
  let episodes = 0;
  for (const wheelDeg of steeringWheelDeg) {
    const direction =
      Math.abs(wheelDeg) < MATERIAL_STEERING_WHEEL_ANGLE_DEG
        ? 0
        : Math.sign(wheelDeg);
    if (direction === 0 || direction === previousDirection) continue;
    episodes += 1;
    previousDirection = direction;
  }
  return episodes;
}

function measureSetupSwoop(
  request: CampsiteManeuverRequest,
  setupStates: readonly RigState[],
  config: RigConfig,
): { awayM: number; returnM: number } {
  const siteNormal = leftNormal(request.startState.truckHeadingRad);
  const awayNormal = {
    x: -siteNormal.x * (request.side === "driver" ? 1 : -1),
    y: -siteNormal.y * (request.side === "driver" ? 1 : -1),
  };
  const startRearCenter = getTrailerRearCenterPoint(
    request.startState,
    config,
  );
  const awayCoordinates = setupStates.map((state) =>
    dot(
      subtract(
        getTrailerRearCenterPoint(state, config),
        startRearCenter,
      ),
      awayNormal,
    ),
  );
  const awayM = Math.max(...awayCoordinates);
  return {
    awayM,
    returnM: awayM - (awayCoordinates.at(-1) ?? 0),
  };
}

function makeSample(
  timeSeconds: number,
  phase: ManeuverPhase,
  gear: ManeuverGear,
  state: RigState,
  steeringWheelDeg: number,
  config: RigConfig,
): ManeuverSample {
  return {
    timeSeconds,
    phase,
    gear,
    state,
    steeringWheelDeg,
    trailerRearCenter: getTrailerRearCenterPoint(state, config),
  };
}

function scaleWarmStartForRig(
  plan: SmoothControlPlan,
  config: RigConfig,
): SmoothControlPlan {
  const defaultSpan =
    DEFAULT_RIG_CONFIG.truck.wheelbaseM +
    DEFAULT_RIG_CONFIG.truck.rearAxleToHitchM +
    DEFAULT_RIG_CONFIG.trailer.hitchToAxleM;
  const configuredSpan =
    config.truck.wheelbaseM +
    config.truck.rearAxleToHitchM +
    config.trailer.hitchToAxleM;
  const scale = clamp(configuredSpan / defaultSpan, 0.72, 1.35);
  const defaultRoadWheelLimitRad = degreesToRadians(
    DEFAULT_RIG_CONFIG.steering.maxRoadWheelAngleDeg,
  );
  const configuredRoadWheelLimitRad = degreesToRadians(
    config.steering.maxRoadWheelAngleDeg,
  );
  // Preserve dimensionless heading evolution when the path length, wheelbase,
  // and available road-wheel lock change by different proportions.
  const dimensionlessCurvatureScale =
    config.truck.wheelbaseM /
    (DEFAULT_RIG_CONFIG.truck.wheelbaseM * scale);
  const scaleControls = (
    controls: readonly number[],
  ): number[] =>
    controls.map((control) =>
      clamp(
        Math.atan(
          dimensionlessCurvatureScale *
            Math.tan(control * defaultRoadWheelLimitRad),
        ) / configuredRoadWheelLimitRad,
        -1.05,
        1.05,
      ),
    );
  return {
    setupLengthM: plan.setupLengthM * scale,
    setupControlPoints: scaleControls(plan.setupControlPoints),
    pulloutStraightM: plan.pulloutStraightM,
    pulloutLengthM: plan.pulloutLengthM * scale,
    pulloutControlPoints: scaleControls(plan.pulloutControlPoints),
  };
}

/**
 * A deeper target does not require a sharper turn: pull straight forward from
 * the target to the canonical curve, then follow the already-certified
 * pull-out. Reversing that construction appends a straight final backing leg.
 */
function addTargetDepthToWarmStart(
  request: CampsiteManeuverRequest,
  plan: SmoothControlPlan,
): SmoothControlPlan {
  const canonicalTarget = {
    x: request.targetTrailerPose.position.x,
    y:
      request.startState.truckRearAxle.y +
      (request.side === "driver" ? 1 : -1) *
        CANONICAL_TARGET_DEPTH_M,
  };
  const targetForward = headingVector(
    request.targetTrailerPose.headingRad,
  );
  const pulloutStraightM = Math.max(
    0,
    dot(
      subtract(
        canonicalTarget,
        request.targetTrailerPose.position,
      ),
      targetForward,
    ),
  );
  return { ...plan, pulloutStraightM };
}

function evaluatePlan(
  request: CampsiteManeuverRequest,
  plan: SmoothControlPlan,
  spatialStepM = COARSE_SPATIAL_STEP_M,
): PlanEvaluation {
  const config = request.config ?? DEFAULT_RIG_CONFIG;
  const setup = integrateSpatialLeg(
    request.startState,
    plan.setupLengthM,
    plan.setupControlPoints,
    request.side,
    config,
    spatialStepM,
  );
  const pullout = integratePulloutLeg(
    request,
    plan,
    config,
    spatialStepM,
  );
  const setupHandoff = setup.states.at(-1) ?? request.startState;
  const pulloutHandoff =
    pullout.states.at(-1) ?? alignedTargetState(request.targetTrailerPose, config);
  const handoffPositionMismatchM = Math.hypot(
    setupHandoff.truckRearAxle.x - pulloutHandoff.truckRearAxle.x,
    setupHandoff.truckRearAxle.y - pulloutHandoff.truckRearAxle.y,
  );
  const handoffHeadingMismatchRad = Math.max(
    Math.abs(
      normalizeAngle(
        setupHandoff.truckHeadingRad -
          pulloutHandoff.truckHeadingRad,
      ),
    ),
    Math.abs(
      normalizeAngle(
        setupHandoff.trailerHeadingRad -
          pulloutHandoff.trailerHeadingRad,
      ),
    ),
  );
  const states = [...setup.states, ...pullout.states];
  let minimumDrivableMarginM = Number.POSITIVE_INFINITY;
  let minimumObstacleClearanceM = Number.POSITIVE_INFINITY;
  let maximumAbsArticulationRad = 0;
  let collisionCount = 0;
  let selfIntersectionCount = 0;
  for (const state of states) {
    minimumDrivableMarginM = Math.min(
      minimumDrivableMarginM,
      minimumStateDrivableMarginM(
        state,
        request.drivableArea,
        config,
      ),
    );
    if (request.obstacles.length > 0) {
      minimumObstacleClearanceM = Math.min(
        minimumObstacleClearanceM,
        getMinimumRigClearanceM(
          state,
          request.obstacles,
          config,
        ),
      );
      collisionCount += getRigCollisions(
        state,
        request.obstacles,
        config,
      ).length;
    }
    if (rigSelfIntersects(state, config)) {
      selfIntersectionCount += 1;
    }
    maximumAbsArticulationRad = Math.max(
      maximumAbsArticulationRad,
      Math.abs(getArticulationAngleRad(state)),
    );
  }

  const setupSwoop = measureSetupSwoop(
    request,
    setup.states,
    config,
  );
  const swoopAwayM = setupSwoop.awayM;
  const swoopReturnM = setupSwoop.returnM;
  const maximumSteeringFraction = maximumAbsSteeringFraction(plan);
  const setupSteeringEpisodeCount = materialSteeringEpisodeCount(
    setup.steeringWheelDeg,
  );
  const requiredSwoop = swoopTargets(request);
  const articulationLimitRad =
    degreesToRadians(config.articulation.warningAngleDeg) -
    ARTICULATION_RESERVE_RAD;

  const penalties = [
    handoffPositionMismatchM / MAXIMUM_HANDOFF_POSITION_MISMATCH_M,
    handoffHeadingMismatchRad /
      MAXIMUM_HANDOFF_HEADING_MISMATCH_RAD,
    Math.max(
      0,
      MINIMUM_DRIVABLE_MARGIN_M - minimumDrivableMarginM,
    ) / 0.05,
    request.obstacles.length === 0
      ? 0
      : Math.max(
          0,
          MINIMUM_OBSTACLE_CLEARANCE_M -
            minimumObstacleClearanceM,
        ) / 0.05,
    Math.max(
      0,
      maximumAbsArticulationRad - articulationLimitRad,
    ) / degreesToRadians(2),
    Math.max(
      0,
      maximumSteeringFraction - MAXIMUM_STEERING_FRACTION,
    ) / 0.03,
    Math.max(
      0,
      setupSteeringEpisodeCount -
        MAXIMUM_SETUP_STEERING_EPISODES,
    ),
    Math.max(0, requiredSwoop.awayM - swoopAwayM) / 0.1,
    Math.max(0, requiredSwoop.returnM - swoopReturnM) / 0.1,
    collisionCount * 20,
    selfIntersectionCount * 20,
  ];
  const violationScore = penalties.reduce(
    (total, penalty) => total + penalty * penalty,
    0,
  );
  const smoothnessScore = [
    plan.setupControlPoints,
    plan.pulloutControlPoints,
  ].reduce((total, controls) => {
    let value = total;
    for (let index = 2; index < controls.length; index += 1) {
      const secondDifference =
        controls[index] -
        2 * controls[index - 1] +
        controls[index - 2];
      value += secondDifference * secondDifference;
    }
    return value;
  }, 0);
  const feasible =
    handoffPositionMismatchM <=
      MAXIMUM_HANDOFF_POSITION_MISMATCH_M &&
    handoffHeadingMismatchRad <=
      MAXIMUM_HANDOFF_HEADING_MISMATCH_RAD &&
    minimumDrivableMarginM >= MINIMUM_DRIVABLE_MARGIN_M &&
    (request.obstacles.length === 0 ||
      minimumObstacleClearanceM >=
        MINIMUM_OBSTACLE_CLEARANCE_M) &&
    maximumAbsArticulationRad <= articulationLimitRad &&
    maximumSteeringFraction <= MAXIMUM_STEERING_FRACTION &&
    setupSteeringEpisodeCount <=
      MAXIMUM_SETUP_STEERING_EPISODES &&
    swoopAwayM >= requiredSwoop.awayM &&
    swoopReturnM >= requiredSwoop.returnM &&
    collisionCount === 0 &&
    selfIntersectionCount === 0;

  return {
    plan,
    score:
      violationScore * 1_000_000 +
      plan.setupLengthM +
      plan.pulloutStraightM +
      plan.pulloutLengthM +
      smoothnessScore * 0.2,
    feasible,
    setup,
    pullout,
    handoffPositionMismatchM,
    handoffHeadingMismatchRad,
    minimumDrivableMarginM,
    minimumObstacleClearanceM,
    maximumAbsArticulationRad,
    maximumAbsSteeringFraction: maximumSteeringFraction,
    setupSteeringEpisodeCount,
    swoopAwayM,
    swoopReturnM,
    collisionCount,
    selfIntersectionCount,
  };
}

function planToParameters(plan: SmoothControlPlan): number[] {
  return [
    plan.setupLengthM,
    ...plan.setupControlPoints.slice(1),
    plan.pulloutLengthM,
    ...plan.pulloutControlPoints,
  ];
}

function parametersToPlan(
  parameters: readonly number[],
  pulloutStraightM: number,
): SmoothControlPlan {
  return {
    setupLengthM: parameters[0],
    setupControlPoints: [
      0,
      ...parameters.slice(1, CONTROL_POINT_COUNT),
    ],
    pulloutStraightM,
    pulloutLengthM: parameters[CONTROL_POINT_COUNT],
    pulloutControlPoints: parameters.slice(
      CONTROL_POINT_COUNT + 1,
      CONTROL_POINT_COUNT * 2 + 1,
    ),
  };
}

function clampParameter(index: number, value: number): number {
  if (index === 0) return clamp(value, 12, 34);
  if (index === CONTROL_POINT_COUNT) return clamp(value, 8, 27);
  return clamp(value, -1.05, 1.05);
}

function handoffResidual(
  request: CampsiteManeuverRequest,
  plan: SmoothControlPlan,
): number[] {
  const config = request.config ?? DEFAULT_RIG_CONFIG;
  const setup = integrateSpatialLeg(
    request.startState,
    plan.setupLengthM,
    plan.setupControlPoints,
    request.side,
    config,
    VERIFIED_SPATIAL_STEP_M,
  );
  const pullout = integratePulloutLeg(
    request,
    plan,
    config,
    VERIFIED_SPATIAL_STEP_M,
  );
  const a = setup.states.at(-1) ?? request.startState;
  const b =
    pullout.states.at(-1) ??
    alignedTargetState(request.targetTrailerPose, config);
  return [
    a.truckRearAxle.x - b.truckRearAxle.x,
    a.truckRearAxle.y - b.truckRearAxle.y,
    normalizeAngle(a.truckHeadingRad - b.truckHeadingRad) * 2,
    normalizeAngle(a.trailerHeadingRad - b.trailerHeadingRad) * 2,
  ];
}

function squaredNorm(values: readonly number[]): number {
  return values.reduce(
    (total, value) => total + value * value,
    0,
  );
}

function parameterFiniteDifferenceStep(index: number): number {
  return index === 0 || index === CONTROL_POINT_COUNT
    ? 0.01
    : 0.001;
}

function linearizeHandoff(
  request: CampsiteManeuverRequest,
  parameters: readonly number[],
  residual: readonly number[],
  pulloutStraightM: number,
): number[][] {
  const jacobian = Array.from(
    { length: residual.length },
    () => Array<number>(parameters.length).fill(0),
  );
  for (let column = 0; column < parameters.length; column += 1) {
    const perturbed = [...parameters];
    perturbed[column] = clampParameter(
      column,
      perturbed[column] +
        parameterFiniteDifferenceStep(column),
    );
    const actualStep =
      perturbed[column] - parameters[column];
    if (Math.abs(actualStep) < 1e-12) continue;
    const nextResidual = handoffResidual(
      request,
      parametersToPlan(perturbed, pulloutStraightM),
    );
    for (let row = 0; row < residual.length; row += 1) {
      jacobian[row][column] =
        (nextResidual[row] - residual[row]) / actualStep;
    }
  }
  return jacobian;
}

/** Gaussian elimination with partial pivoting for one small dense system. */
function solveLinearSystem(
  matrix: readonly (readonly number[])[],
  rightHandSide: readonly number[],
): number[] | null {
  const size = rightHandSide.length;
  const augmented = Array.from({ length: size }, (_, row) => [
    ...matrix[row],
    rightHandSide[row],
  ]);
  for (let column = 0; column < size; column += 1) {
    let pivot = column;
    for (let row = column + 1; row < size; row += 1) {
      if (
        Math.abs(augmented[row][column]) >
        Math.abs(augmented[pivot][column])
      ) {
        pivot = row;
      }
    }
    if (Math.abs(augmented[pivot][column]) < 1e-10) {
      return null;
    }
    [augmented[column], augmented[pivot]] = [
      augmented[pivot],
      augmented[column],
    ];
    const pivotValue = augmented[column][column];
    for (let index = column; index <= size; index += 1) {
      augmented[column][index] /= pivotValue;
    }
    for (let row = 0; row < size; row += 1) {
      if (row === column) continue;
      const factor = augmented[row][column];
      for (let index = column; index <= size; index += 1) {
        augmented[row][index] -=
          factor * augmented[column][index];
      }
    }
  }
  return augmented.map((row) => row[size]);
}

/**
 * Projects a scaled canonical warm start onto the four-dimensional handoff
 * equality.  The system is underdetermined, so the damped minimum-norm
 * Gauss–Newton step preserves the warm-start shape as much as possible.
 */
function matchHandoff(
  request: CampsiteManeuverRequest,
  initialPlan: SmoothControlPlan,
): SmoothControlPlan {
  let parameters = planToParameters(initialPlan);
  let residual = handoffResidual(
    request,
    parametersToPlan(parameters, initialPlan.pulloutStraightM),
  );
  for (let iteration = 0; iteration < 12; iteration += 1) {
    if (squaredNorm(residual) < 1e-12) break;
    const jacobian = linearizeHandoff(
      request,
      parameters,
      residual,
      initialPlan.pulloutStraightM,
    );
    const normal = Array.from(
      { length: residual.length },
      (_, row) =>
        Array.from(
          { length: residual.length },
          (_, column) => {
            let value = row === column ? 1e-4 : 0;
            for (
              let parameter = 0;
              parameter < parameters.length;
              parameter += 1
            ) {
              value +=
                jacobian[row][parameter] *
                jacobian[column][parameter];
            }
            return value;
          },
        ),
    );
    const multiplier = solveLinearSystem(normal, residual);
    if (!multiplier) break;
    const change = parameters.map((_, parameter) => {
      let value = 0;
      for (let row = 0; row < residual.length; row += 1) {
        value -= jacobian[row][parameter] * multiplier[row];
      }
      const limit =
        parameter === 0 || parameter === CONTROL_POINT_COUNT
          ? 1
          : 0.16;
      return clamp(value, -limit, limit);
    });
    let accepted = false;
    for (const fraction of [1, 0.5, 0.25]) {
      const candidate = parameters.map((value, index) =>
        clampParameter(index, value + change[index] * fraction),
      );
      const candidateResidual = handoffResidual(
        request,
        parametersToPlan(
          candidate,
          initialPlan.pulloutStraightM,
        ),
      );
      if (
        squaredNorm(candidateResidual) + 1e-10 <
        squaredNorm(residual)
      ) {
        parameters = candidate;
        residual = candidateResidual;
        accepted = true;
        break;
      }
    }
    if (!accepted) break;
  }
  return parametersToPlan(
    parameters,
    initialPlan.pulloutStraightM,
  );
}

interface HandoffChart {
  readonly parameters: readonly number[];
  readonly jacobian: readonly (readonly number[])[];
  readonly dependentIndices: readonly number[];
  readonly freeIndices: readonly number[];
  readonly dependentMatrix: readonly (readonly number[])[];
  readonly pulloutStraightM: number;
}

/**
 * Selects four well-conditioned parameter columns with pivoted Gram–Schmidt.
 * Those parameters become dependent coordinates; all remaining parameters
 * are searched while the chart predicts the dependent correction needed to
 * stay on the four-dimensional handoff-equality manifold.
 */
function selectDependentParameters(
  jacobian: readonly (readonly number[])[],
): number[] | null {
  const selected: number[] = [];
  const orthonormalBasis: number[][] = [];
  const parameterCount = jacobian[0]?.length ?? 0;
  for (let pivot = 0; pivot < 4; pivot += 1) {
    let bestIndex = -1;
    let bestVector: number[] = [];
    let bestNorm = 0;
    for (let index = 0; index < parameterCount; index += 1) {
      if (selected.includes(index)) continue;
      const vector = jacobian.map((row) => row[index]);
      for (const basis of orthonormalBasis) {
        const projection = vector.reduce(
          (total, value, row) =>
            total + value * basis[row],
          0,
        );
        for (let row = 0; row < vector.length; row += 1) {
          vector[row] -= projection * basis[row];
        }
      }
      const norm = Math.sqrt(squaredNorm(vector));
      if (norm > bestNorm) {
        bestIndex = index;
        bestVector = vector;
        bestNorm = norm;
      }
    }
    if (bestIndex < 0 || bestNorm < 1e-5) return null;
    selected.push(bestIndex);
    orthonormalBasis.push(
      bestVector.map((value) => value / bestNorm),
    );
  }
  return selected;
}

function buildHandoffChart(
  request: CampsiteManeuverRequest,
  plan: SmoothControlPlan,
): HandoffChart | null {
  const matched = matchHandoff(request, plan);
  const parameters = planToParameters(matched);
  const residual = handoffResidual(request, matched);
  const jacobian = linearizeHandoff(
    request,
    parameters,
    residual,
    matched.pulloutStraightM,
  );
  const dependentIndices = selectDependentParameters(jacobian);
  if (!dependentIndices) return null;
  const dependentSet = new Set(dependentIndices);
  const freeIndices = parameters
    .map((_, index) => index)
    .filter((index) => !dependentSet.has(index));
  const dependentMatrix = jacobian.map((row) =>
    dependentIndices.map((index) => row[index]),
  );
  if (
    !solveLinearSystem(
      dependentMatrix,
      Array<number>(4).fill(0),
    )
  ) {
    return null;
  }
  return {
    parameters,
    jacobian,
    dependentIndices,
    freeIndices,
    dependentMatrix,
    pulloutStraightM: matched.pulloutStraightM,
  };
}

function applyDependentChange(
  parameters: readonly number[],
  dependentIndices: readonly number[],
  change: readonly number[],
  fraction = 1,
): number[] {
  const next = [...parameters];
  dependentIndices.forEach((index, offset) => {
    next[index] = clampParameter(
      index,
      next[index] + change[offset] * fraction,
    );
  });
  return next;
}

/**
 * Takes one free-coordinate step in a local handoff chart, followed by at most
 * two Newton corrections using the same four-column factorization.
 */
function chartCandidate(
  request: CampsiteManeuverRequest,
  chart: HandoffChart,
  freeIndex: number,
  requestedStep: number,
): SmoothControlPlan | null {
  let parameters = [...chart.parameters];
  parameters[freeIndex] = clampParameter(
    freeIndex,
    parameters[freeIndex] + requestedStep,
  );
  const actualStep =
    parameters[freeIndex] - chart.parameters[freeIndex];
  if (Math.abs(actualStep) < 1e-10) return null;
  const tangentRightHandSide = chart.jacobian.map(
    (row) => -row[freeIndex] * actualStep,
  );
  const tangentCorrection = solveLinearSystem(
    chart.dependentMatrix,
    tangentRightHandSide,
  );
  if (!tangentCorrection) return null;
  parameters = applyDependentChange(
    parameters,
    chart.dependentIndices,
    tangentCorrection,
  );

  let residual = handoffResidual(
    request,
    parametersToPlan(parameters, chart.pulloutStraightM),
  );
  for (
    let correction = 0;
    correction < 2 && squaredNorm(residual) > 1e-10;
    correction += 1
  ) {
    const change = solveLinearSystem(
      chart.dependentMatrix,
      residual.map((value) => -value),
    );
    if (!change) return null;
    let accepted = false;
    for (const fraction of [1, 0.5, 0.25]) {
      const candidate = applyDependentChange(
        parameters,
        chart.dependentIndices,
        change,
        fraction,
      );
      const candidateResidual = handoffResidual(
        request,
        parametersToPlan(candidate, chart.pulloutStraightM),
      );
      if (
        squaredNorm(candidateResidual) + 1e-12 <
        squaredNorm(residual)
      ) {
        parameters = candidate;
        residual = candidateResidual;
        accepted = true;
        break;
      }
    }
    if (!accepted) break;
  }
  if (
    Math.hypot(residual[0], residual[1]) >
      MAXIMUM_HANDOFF_POSITION_MISMATCH_M ||
    Math.max(Math.abs(residual[2]), Math.abs(residual[3])) / 2 >
      MAXIMUM_HANDOFF_HEADING_MISMATCH_RAD
  ) {
    return null;
  }
  return parametersToPlan(parameters, chart.pulloutStraightM);
}

function evaluationViolationRank(
  request: CampsiteManeuverRequest,
  evaluation: PlanEvaluation,
): number[] {
  const config = request.config ?? DEFAULT_RIG_CONFIG;
  const requiredSwoop = swoopTargets(request);
  const articulationLimitRad =
    degreesToRadians(config.articulation.warningAngleDeg) -
    ARTICULATION_RESERVE_RAD;
  return [
    evaluation.collisionCount +
      evaluation.selfIntersectionCount,
    Math.max(
      0,
      evaluation.setupSteeringEpisodeCount -
        MAXIMUM_SETUP_STEERING_EPISODES,
    ),
    Math.max(
      0,
      MINIMUM_DRIVABLE_MARGIN_M -
        evaluation.minimumDrivableMarginM,
    ),
    Math.max(
      0,
      evaluation.maximumAbsArticulationRad -
        articulationLimitRad,
    ),
    request.obstacles.length === 0
      ? 0
      : Math.max(
          0,
          MINIMUM_OBSTACLE_CLEARANCE_M -
            evaluation.minimumObstacleClearanceM,
        ),
    Math.max(
      0,
      evaluation.maximumAbsSteeringFraction -
        MAXIMUM_STEERING_FRACTION,
    ),
    Math.max(
      0,
      requiredSwoop.awayM - evaluation.swoopAwayM,
    ) / Math.max(requiredSwoop.awayM, 1e-9),
    Math.max(
      0,
      requiredSwoop.returnM - evaluation.swoopReturnM,
    ) / Math.max(requiredSwoop.returnM, 1e-9),
    evaluation.handoffPositionMismatchM,
    evaluation.handoffHeadingMismatchRad,
    evaluation.score,
  ];
}

function evaluationIsBetter(
  request: CampsiteManeuverRequest,
  candidate: PlanEvaluation,
  incumbent: PlanEvaluation,
): boolean {
  const candidateRank = evaluationViolationRank(
    request,
    candidate,
  );
  const incumbentRank = evaluationViolationRank(
    request,
    incumbent,
  );
  for (let index = 0; index < candidateRank.length; index += 1) {
    const difference =
      candidateRank[index] - incumbentRank[index];
    if (Math.abs(difference) <= 1e-9) continue;
    return difference < 0;
  }
  return false;
}

/**
 * Bounded deterministic refinement on the handoff-equality manifold.
 *
 * One finite-difference chart is reused across a round. Each free-coordinate
 * move gets an analytic first-order dependent correction and at most two
 * endpoint-only Newton corrections. Accepted movement triggers one chart
 * rebuild for the next round; candidates never wait until the end to satisfy
 * continuity.
 */
function choosePlan(
  request: CampsiteManeuverRequest,
): PlanEvaluation | null {
  const config = request.config ?? DEFAULT_RIG_CONFIG;
  const initial = CANONICAL_WARM_STARTS.flatMap((warmStart) => {
    const targetAdjusted = addTargetDepthToWarmStart(
      request,
      warmStart,
    );
    const unscaled = matchHandoff(request, targetAdjusted);
    const scaled = matchHandoff(
      request,
      scaleWarmStartForRig(targetAdjusted, config),
    );
    return [
      evaluatePlan(request, unscaled),
      evaluatePlan(request, scaled),
    ];
  });
  let best = initial.reduce<PlanEvaluation | null>(
    (incumbent, candidate) =>
      incumbent === null ||
      evaluationIsBetter(request, candidate, incumbent)
        ? candidate
        : incumbent,
    null,
  );
  if (!best) return null;
  if (best.feasible) return best;

  best = evaluatePlan(request, best.plan, 0.08);
  let chart = buildHandoffChart(request, best.plan);
  if (!chart) return best;
  let steps = chart.parameters.map((_, index) =>
    index === 0 || index === CONTROL_POINT_COUNT ? 0.9 : 0.08,
  );
  for (let round = 0; round < 6; round += 1) {
    let acceptedInRound = false;
    for (const index of chart.freeIndices) {
      for (const direction of [-1, 1] as const) {
        const candidatePlan = chartCandidate(
          request,
          chart,
          index,
          direction * steps[index],
        );
        if (!candidatePlan) continue;
        const candidate = evaluatePlan(
          request,
          candidatePlan,
          0.08,
        );
        if (evaluationIsBetter(request, candidate, best)) {
          best = candidate;
          acceptedInRound = true;
        }
      }
    }
    if (best.feasible) return best;
    if (acceptedInRound) {
      const nextChart = buildHandoffChart(request, best.plan);
      if (!nextChart) break;
      chart = nextChart;
    }
    steps = steps.map((step) => step * 0.5);
  }
  return evaluatePlan(
    request,
    matchHandoff(request, best.plan),
    0.08,
  );
}

function appendStoppedSteering(
  samples: ManeuverSample[],
  state: RigState,
  initialWheelDeg: number,
  targetWheelDeg: number,
  initialTimeSeconds: number,
  maximumTurnsPerSecond: number,
  config: RigConfig,
): number {
  let wheelDeg = initialWheelDeg;
  let timeSeconds = initialTimeSeconds;
  while (Math.abs(wheelDeg - targetWheelDeg) > 1e-8) {
    const deltaSeconds = Math.min(
      SAMPLE_INTERVAL_SECONDS,
      Math.abs(wheelDeg - targetWheelDeg) /
        (maximumTurnsPerSecond * 360),
    );
    wheelDeg = moveSteeringWheelToward(
      wheelDeg,
      targetWheelDeg,
      deltaSeconds,
      maximumTurnsPerSecond,
    );
    timeSeconds += deltaSeconds;
    samples.push(
      makeSample(
        timeSeconds,
        "setup",
        "stopped",
        state,
        wheelDeg,
        config,
      ),
    );
  }
  return timeSeconds;
}

function buildVerifiedManeuver(
  request: CampsiteManeuverRequest,
  evaluation: PlanEvaluation,
): CampsiteManeuverResult {
  const config = request.config ?? DEFAULT_RIG_CONFIG;
  const setup = integrateSpatialLeg(
    request.startState,
    evaluation.plan.setupLengthM,
    evaluation.plan.setupControlPoints,
    request.side,
    config,
    VERIFIED_SPATIAL_STEP_M,
  );
  const pullout = integratePulloutLeg(
    request,
    evaluation.plan,
    config,
    VERIFIED_SPATIAL_STEP_M,
  );
  const setupHandoff = setup.states.at(-1) ?? request.startState;
  const pulloutHandoff =
    pullout.states.at(-1) ?? alignedTargetState(request.targetTrailerPose, config);
  const handoffPositionMismatchM = Math.hypot(
    setupHandoff.truckRearAxle.x - pulloutHandoff.truckRearAxle.x,
    setupHandoff.truckRearAxle.y - pulloutHandoff.truckRearAxle.y,
  );
  const handoffHeadingMismatchRad = Math.max(
    Math.abs(
      normalizeAngle(
        setupHandoff.truckHeadingRad -
          pulloutHandoff.truckHeadingRad,
      ),
    ),
    Math.abs(
      normalizeAngle(
        setupHandoff.trailerHeadingRad -
          pulloutHandoff.trailerHeadingRad,
      ),
    ),
  );
  if (
    handoffPositionMismatchM >
      MAXIMUM_HANDOFF_POSITION_MISMATCH_M ||
    handoffHeadingMismatchRad >
      MAXIMUM_HANDOFF_HEADING_MISMATCH_RAD
  ) {
    return {
      ok: false,
      reason: "validation-failed",
      message:
        "The smooth setup and pull-out did not meet at one continuous rig state.",
    };
  }

  const maximumTurnsPerSecond =
    request.maxSteeringWheelTurnsPerSecond;
  const maximumWheelRateDegPerSecond =
    maximumTurnsPerSecond * 360;
  const baseSpeedMps = coachingCreepSpeedMps(
    maximumTurnsPerSecond,
  );
  const samples: ManeuverSample[] = [
    makeSample(
      0,
      "setup",
      "stopped",
      request.startState,
      setup.steeringWheelDeg[0] ?? 0,
      config,
    ),
  ];
  let timeSeconds = 0;
  let previousWheelDeg = setup.steeringWheelDeg[0] ?? 0;
  for (let index = 1; index < setup.states.length; index += 1) {
    const wheelDeg =
      setup.steeringWheelDeg[index] ?? previousWheelDeg;
    const stepDistanceM =
      setup.stepDistancesM[index - 1] ?? 0;
    const deltaSeconds = Math.max(
      stepDistanceM / baseSpeedMps,
      Math.abs(wheelDeg - previousWheelDeg) /
        maximumWheelRateDegPerSecond,
    );
    timeSeconds += deltaSeconds;
    samples.push(
      makeSample(
        timeSeconds,
        "setup",
        "forward",
        setup.states[index],
        wheelDeg,
        config,
      ),
    );
    previousWheelDeg = wheelDeg;
  }

  const firstReverseWheelDeg =
    pullout.steeringWheelDeg.at(-1) ?? 0;
  timeSeconds = appendStoppedSteering(
    samples,
    setupHandoff,
    previousWheelDeg,
    firstReverseWheelDeg,
    timeSeconds,
    maximumTurnsPerSecond,
    config,
  );
  previousWheelDeg = firstReverseWheelDeg;
  const reversalSampleIndex = samples.length - 1;

  let reverseState = setupHandoff;
  const reverseStepCount = pullout.states.length - 1;
  for (let index = reverseStepCount - 1; index >= 0; index -= 1) {
    const wheelDeg =
      pullout.steeringWheelDeg[index + 1] ?? previousWheelDeg;
    const stepDistanceM = pullout.stepDistancesM[index] ?? 0;
    const deltaSeconds = Math.max(
      stepDistanceM / baseSpeedMps,
      Math.abs(wheelDeg - previousWheelDeg) /
        maximumWheelRateDegPerSecond,
    );
    const reverseSpeedMps =
      -stepDistanceM / deltaSeconds;
    reverseState = advanceRig(
      reverseState,
      { steeringWheelDeg: wheelDeg, speedMps: reverseSpeedMps },
      deltaSeconds,
      config,
      Math.min(
        deltaSeconds,
        0.02 / Math.max(1e-9, Math.abs(reverseSpeedMps)),
      ),
    );
    timeSeconds += deltaSeconds;
    samples.push(
      makeSample(
        timeSeconds,
        "backing",
        "reverse",
        reverseState,
        wheelDeg,
        config,
      ),
    );
    previousWheelDeg = wheelDeg;
  }

  let minimumDrivableMarginM = Number.POSITIVE_INFINITY;
  let minimumObstacleClearanceM = Number.POSITIVE_INFINITY;
  let maximumAbsArticulationRad = 0;
  if (
    materialSteeringEpisodeCount(setup.steeringWheelDeg) >
    MAXIMUM_SETUP_STEERING_EPISODES
  ) {
    return {
      ok: false,
      reason: "validation-failed",
      message:
        "The high-resolution replay added an extra setup steering swoop.",
    };
  }
  const requiredSwoop = swoopTargets(request);
  const verifiedSwoop = measureSetupSwoop(
    request,
    setup.states,
    config,
  );
  if (
    verifiedSwoop.awayM < requiredSwoop.awayM ||
    verifiedSwoop.returnM < requiredSwoop.returnM
  ) {
    return {
      ok: false,
      reason: "validation-failed",
      message: `The high-resolution setup did not complete the road-scaled scoop: away ${verifiedSwoop.awayM.toFixed(3)} / ${requiredSwoop.awayM.toFixed(3)} m, return ${verifiedSwoop.returnM.toFixed(3)} / ${requiredSwoop.returnM.toFixed(3)} m.`,
    };
  }
  for (const sample of samples) {
    minimumDrivableMarginM = Math.min(
      minimumDrivableMarginM,
      minimumStateDrivableMarginM(
        sample.state,
        request.drivableArea,
        config,
      ),
    );
    if (request.obstacles.length > 0) {
      minimumObstacleClearanceM = Math.min(
        minimumObstacleClearanceM,
        getMinimumRigClearanceM(
          sample.state,
          request.obstacles,
          config,
        ),
      );
      if (
        getRigCollisions(
          sample.state,
          request.obstacles,
          config,
        ).length > 0
      ) {
        return {
          ok: false,
          reason: "validation-failed",
          message:
            "The high-resolution replay contacted a campsite obstacle.",
        };
      }
    }
    if (rigSelfIntersects(sample.state, config)) {
      return {
        ok: false,
        reason: "validation-failed",
        message:
          "The high-resolution replay produced a truck/trailer self-intersection.",
      };
    }
    maximumAbsArticulationRad = Math.max(
      maximumAbsArticulationRad,
      Math.abs(getArticulationAngleRad(sample.state)),
    );
  }
  const finalError = computeTrailerPlacementError(
    reverseState,
    request.targetTrailerPose,
    config,
  );
  const articulationLimitRad =
    degreesToRadians(config.articulation.warningAngleDeg) -
    ARTICULATION_RESERVE_RAD;
  if (
    minimumDrivableMarginM < MINIMUM_DRIVABLE_MARGIN_M ||
    (request.obstacles.length > 0 &&
      minimumObstacleClearanceM <
        MINIMUM_OBSTACLE_CLEARANCE_M) ||
    maximumAbsArticulationRad > articulationLimitRad ||
    finalError.distanceM > MAXIMUM_POSITION_ERROR_M ||
    Math.abs(finalError.headingRad) > MAXIMUM_HEADING_ERROR_RAD
  ) {
    return {
      ok: false,
      reason: "validation-failed",
      message: `High-resolution certification failed: target ${finalError.distanceM.toFixed(3)} m / ${Math.abs(finalError.headingRad * 180 / Math.PI).toFixed(2)} deg, handoff ${handoffPositionMismatchM.toFixed(3)} m / ${(handoffHeadingMismatchRad * 180 / Math.PI).toFixed(2)} deg, road margin ${minimumDrivableMarginM.toFixed(3)} m, obstacle clearance ${minimumObstacleClearanceM.toFixed(3)} m, articulation ${(maximumAbsArticulationRad * 180 / Math.PI).toFixed(2)} / ${(articulationLimitRad * 180 / Math.PI).toFixed(2)} deg.`,
    };
  }

  return {
    ok: true,
    maneuver: {
      samples,
      segments: buildSegments(samples),
      reversalSampleIndex,
      endState: reverseState,
      certificate: {
        planner: "smooth-control-direct-shooting-v1",
        verifiedSampleCount: samples.length,
        minimumDrivableMarginM,
        minimumObstacleClearanceM,
        maximumAbsArticulationRad,
        finalPositionErrorM: finalError.distanceM,
        finalHeadingErrorRad: Math.abs(finalError.headingRad),
        handoffPositionMismatchM,
        handoffHeadingMismatchRad,
        steeringSlewLimitDegPerSecond:
          maximumWheelRateDegPerSecond,
      },
    },
  };
}

function buildSegments(
  samples: readonly ManeuverSample[],
): ManeuverSegment[] {
  if (samples.length === 0) return [];
  const segments: ManeuverSegment[] = [];
  let startSampleIndex = 0;
  let phase = samples[0].phase;
  let gear = samples[0].gear;
  for (let index = 1; index < samples.length; index += 1) {
    const sample = samples[index];
    if (sample.phase === phase && sample.gear === gear) continue;
    segments.push({
      phase,
      gear,
      startSampleIndex,
      endSampleIndex: index - 1,
    });
    startSampleIndex = index;
    phase = sample.phase;
    gear = sample.gear;
  }
  segments.push({
    phase,
    gear,
    startSampleIndex,
    endSampleIndex: samples.length - 1,
  });
  return segments;
}

function validateRequest(
  request: CampsiteManeuverRequest,
): CampsiteManeuverResult | null {
  const config = request.config ?? DEFAULT_RIG_CONFIG;
  if (
    !isFiniteState(request.startState) ||
    !isFinitePose(request.targetTrailerPose) ||
    !Number.isFinite(request.approachRoadWidthM) ||
    request.approachRoadWidthM <= 0 ||
    !Number.isFinite(request.maxSteeringWheelTurnsPerSecond) ||
    request.maxSteeringWheelTurnsPerSecond <= 0
  ) {
    return {
      ok: false,
      reason: "invalid-request",
      message:
        "The maneuver request contains invalid geometry or steering limits.",
    };
  }
  if (!polygonHasFiniteArea(request.drivableArea)) {
    return {
      ok: false,
      reason: "invalid-request",
      message:
        "The maneuver request must include a valid drivable-area polygon.",
    };
  }
  if (
    rigSelfIntersects(request.startState, config) ||
    getRigCollisions(
      request.startState,
      request.obstacles,
      config,
    ).length > 0 ||
    minimumStateDrivableMarginM(
      request.startState,
      request.drivableArea,
      config,
    ) < 0
  ) {
    return {
      ok: false,
      reason: "unsafe-start",
      message:
        "The rig starts outside the drivable area, in contact, or self-intersection.",
    };
  }
  const sideSign = request.side === "driver" ? 1 : -1;
  const siteNormal = leftNormal(request.startState.truckHeadingRad);
  const targetOffset = subtract(
    request.targetTrailerPose.position,
    request.startState.truckRearAxle,
  );
  const targetIsOnNamedSide =
    dot(targetOffset, siteNormal) * sideSign > 0;
  const outward = {
    x: siteNormal.x * -sideSign,
    y: siteNormal.y * -sideSign,
  };
  const targetForward = headingVector(
    request.targetTrailerPose.headingRad,
  );
  if (
    !targetIsOnNamedSide ||
    dot(targetForward, outward) < 0.85
  ) {
    return {
      ok: false,
      reason: "side-mismatch",
      message:
        "The target pose does not match the named campsite side.",
    };
  }
  return null;
}

/**
 * Plans and certifies one best-practice swoop plus reverse back-in.
 *
 * No predetermined waypoints, steering angles, or correction script appear in
 * the solve.  The only topology constraint is the real-world training
 * maneuver itself: use the road to move away from the campsite, then return
 * toward it before reversing.
 */
export function planCampsiteManeuver(
  request: CampsiteManeuverRequest,
): CampsiteManeuverResult {
  const invalid = validateRequest(request);
  if (invalid) return invalid;
  const evaluation = choosePlan(request);
  if (!evaluation) {
    return {
      ok: false,
      reason: "no-robust-path",
      message:
        "No smooth, margin-preserving swoop and back-in was found for this rig and campsite.",
    };
  }
  return buildVerifiedManeuver(request, evaluation);
}
