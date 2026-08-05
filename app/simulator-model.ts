/**
 * Pure geometry and low-speed kinematics for Backing Coach.
 *
 * Coordinate convention:
 * - metres and radians internally
 * - +x is east/right, +y is north/up
 * - headings are counter-clockwise from +x
 * - positive steering is a left turn
 * - positive speed is forward; negative speed is reverse
 * - the truck pose is anchored at the centre of its rear axle
 * - the trailer heading points from its axle toward its hitch
 */

export const INCHES_TO_METRES = 0.0254;
export const DEGREES_TO_RADIANS = Math.PI / 180;
export const RADIANS_TO_DEGREES = 180 / Math.PI;
export const DEFAULT_PHYSICS_STEP_SECONDS = 1 / 120;
export const DEFAULT_CREEP_SPEED_MPS = 0.75;
export const DEFAULT_MAX_STEERING_WHEEL_TURNS_PER_SECOND = 0.25;
export const COACHING_GUIDE_SAMPLE_INTERVAL_SECONDS = 0.12;

const GEOMETRY_EPSILON = 1e-9;

export interface Point {
  readonly x: number;
  readonly y: number;
}

export interface Pose {
  readonly position: Point;
  readonly headingRad: number;
}

export interface RigState {
  /** World position of the centre of the truck's rear axle. */
  readonly truckRearAxle: Point;
  readonly truckHeadingRad: number;
  /** Heading from the trailer axle toward the hitch. */
  readonly trailerHeadingRad: number;
}

export interface SteeringGeometry {
  /** Approximate steering-wheel rotation divided by road-wheel rotation. */
  readonly steeringRatio: number;
  readonly maxRoadWheelAngleDeg: number;
}

export interface TruckGeometry {
  readonly wheelbaseM: number;
  readonly rearAxleToHitchM: number;
  readonly rearAxleToFrontBumperM: number;
  readonly rearAxleToRearBumperM: number;
  readonly bodyWidthM: number;
}

export interface TrailerGeometry {
  readonly hitchToAxleM: number;
  readonly axleToBodyFrontM: number;
  readonly axleToBodyRearM: number;
  /** Cabin/body width, excluding the wheels and walk-on fenders. */
  readonly bodyWidthM: number;
  /** Maximum wheel/fender width. */
  readonly overallWidthM: number;
  readonly wheelEnvelopeLengthM: number;
  readonly tongueRailWidthM: number;
}

export interface ArticulationLimits {
  readonly warningAngleDeg: number;
  readonly criticalAngleDeg: number;
}

export interface RigConfig {
  readonly truck: TruckGeometry;
  readonly trailer: TrailerGeometry;
  readonly steering: SteeringGeometry;
  readonly articulation: ArticulationLimits;
}

export interface DrivingInput {
  /** Signed wheel rotation. Positive is counter-clockwise/left. */
  readonly steeringWheelDeg: number;
  /** Signed rear-axle speed. Positive is forward; negative is reverse. */
  readonly speedMps: number;
}

export interface RigBodyPolygons {
  readonly truck: readonly Point[];
  /** Main trailer cabin/body, excluding the A-frame and wheel envelope. */
  readonly trailer: readonly Point[];
  readonly trailerWheels: readonly Point[];
  /** The two narrow frame rails that form the A-frame trailer tongue. */
  readonly trailerTongue: readonly (readonly Point[])[];
}

export interface PolygonObstacle {
  readonly id: string;
  readonly kind: "polygon";
  readonly points: readonly Point[];
}

export interface CircleObstacle {
  readonly id: string;
  readonly kind: "circle";
  readonly center: Point;
  readonly radiusM: number;
}

export type Obstacle = PolygonObstacle | CircleObstacle;
export type RigComponent = "truck" | "trailer";

export interface RigCollision {
  readonly obstacleId: string;
  readonly component: RigComponent;
}

export interface TrajectorySample {
  readonly timeSeconds: number;
  readonly state: RigState;
  readonly hitch: Point;
  readonly trailerAxle: Point;
  readonly articulationAngleRad: number;
}

export interface TrajectoryOptions {
  readonly durationSeconds: number;
  readonly integrationStepSeconds?: number;
  readonly sampleIntervalSeconds?: number;
  readonly config?: RigConfig;
}

export interface PoseError {
  /** Error along the target pose's forward axis. */
  readonly longitudinalM: number;
  /** Error to the left of the target pose's forward axis. */
  readonly lateralM: number;
  readonly headingRad: number;
  readonly distanceM: number;
}

export interface TrajectoryMetrics {
  readonly maximumAbsArticulationRad: number;
  readonly truckRearAxleDistanceM: number;
  readonly trailerAxleDistanceM: number;
}

export interface CampsiteCoachingGuide {
  /** Kinematically simulated rear-center trace for the forward scoop. */
  readonly setupRearPath: readonly Point[];
  /** Truck rear-axle trace that makes the forward scoop visually explicit. */
  readonly setupTruckRearAxlePath: readonly Point[];
  readonly setupStates: readonly RigState[];
  readonly setupSteeringWheelDeg: readonly number[];
  /** Kinematically simulated rear-center trace for the reverse maneuver. */
  readonly backingRearPath: readonly Point[];
  readonly backingStates: readonly RigState[];
  readonly backingSteeringWheelDeg: readonly number[];
  readonly setupState: RigState;
  readonly endState: RigState;
  readonly maximumAbsArticulationRad: number;
}

export interface BackingCoachingGuide {
  readonly rearPath: readonly Point[];
  readonly states: readonly RigState[];
  readonly steeringWheelDeg: readonly number[];
  readonly endState: RigState;
  readonly maximumAbsArticulationRad: number;
}

export interface BackingCoachSteeringTarget {
  readonly steeringWheelDeg: number;
  readonly straightening: boolean;
}

export interface CoachingGuideOptions {
  readonly maxSteeringWheelTurnsPerSecond?: number;
  readonly initialSteeringWheelDeg?: number;
}

/** Approximate factory geometry for the user's 2017 F-150 SuperCab, 145 in WB. */
export const F150_2017_SUPERCAB_145: TruckGeometry = Object.freeze({
  wheelbaseM: 145 * INCHES_TO_METRES,
  // The receiver/coupler places the articulation point behind the 49.1 in
  // body overhang. This remains configurable because ball mounts vary.
  rearAxleToHitchM: 60 * INCHES_TO_METRES,
  rearAxleToFrontBumperM: (145 + 37.8) * INCHES_TO_METRES,
  rearAxleToRearBumperM: 49.1 * INCHES_TO_METRES,
  bodyWidthM: 79.9 * INCHES_TO_METRES,
});

/** Approximate plan-view geometry for a 2021 OGT Expedition 2.0. */
export const EXPEDITION_2_2021: TrailerGeometry = Object.freeze({
  hitchToAxleM: 120 * INCHES_TO_METRES,
  // The 166 in overall length leaves about 46 in behind the axle. The body
  // starts behind the A-frame tongue; this estimate is intentionally editable.
  axleToBodyFrontM: 90 * INCHES_TO_METRES,
  axleToBodyRearM: 46 * INCHES_TO_METRES,
  // Published overall width includes the tires and walk-on fenders. Published
  // interior width is 56 5/8 in; 66 in is a conservative plan-view cabin
  // estimate while 89 in remains the full wheel/fender envelope.
  bodyWidthM: 66 * INCHES_TO_METRES,
  overallWidthM: 89 * INCHES_TO_METRES,
  wheelEnvelopeLengthM: 38 * INCHES_TO_METRES,
  // The Expedition uses a fabricated A-frame, not a filled triangular plate.
  tongueRailWidthM: 4 * INCHES_TO_METRES,
});

export const DEFAULT_STEERING_GEOMETRY: SteeringGeometry = Object.freeze({
  steeringRatio: 17,
  maxRoadWheelAngleDeg: 32,
});

export const DEFAULT_RIG_CONFIG: RigConfig = Object.freeze({
  truck: F150_2017_SUPERCAB_145,
  trailer: EXPEDITION_2_2021,
  steering: DEFAULT_STEERING_GEOMETRY,
  articulation: Object.freeze({
    warningAngleDeg: 45,
    criticalAngleDeg: 70,
  }),
});

export function inchesToMetres(inches: number): number {
  return inches * INCHES_TO_METRES;
}

export function degreesToRadians(degrees: number): number {
  return degrees * DEGREES_TO_RADIANS;
}

export function radiansToDegrees(radians: number): number {
  return radians * RADIANS_TO_DEGREES;
}

export function clamp(value: number, minimum: number, maximum: number): number {
  return Math.min(maximum, Math.max(minimum, value));
}

/** Normalizes an angle into [-pi, pi). */
export function normalizeAngle(angleRad: number): number {
  const fullTurn = Math.PI * 2;
  return ((angleRad + Math.PI) % fullTurn + fullTurn) % fullTurn - Math.PI;
}

export function addPoints(a: Point, b: Point): Point {
  return { x: a.x + b.x, y: a.y + b.y };
}

export function subtractPoints(a: Point, b: Point): Point {
  return { x: a.x - b.x, y: a.y - b.y };
}

export function scalePoint(point: Point, scale: number): Point {
  return { x: point.x * scale, y: point.y * scale };
}

export function distanceBetweenPoints(a: Point, b: Point): number {
  return Math.hypot(a.x - b.x, a.y - b.y);
}

export function headingVector(headingRad: number): Point {
  return { x: Math.cos(headingRad), y: Math.sin(headingRad) };
}

export function leftNormal(headingRad: number): Point {
  return { x: -Math.sin(headingRad), y: Math.cos(headingRad) };
}

export function rotatePoint(point: Point, headingRad: number): Point {
  const cosine = Math.cos(headingRad);
  const sine = Math.sin(headingRad);
  return {
    x: point.x * cosine - point.y * sine,
    y: point.x * sine + point.y * cosine,
  };
}

export function localPointToWorld(point: Point, frame: Pose): Point {
  return addPoints(frame.position, rotatePoint(point, frame.headingRad));
}

export function worldPointToLocal(point: Point, frame: Pose): Point {
  return rotatePoint(subtractPoints(point, frame.position), -frame.headingRad);
}

export function localPoseToWorld(pose: Pose, frame: Pose): Pose {
  return {
    position: localPointToWorld(pose.position, frame),
    headingRad: normalizeAngle(frame.headingRad + pose.headingRad),
  };
}

export function worldPoseToLocal(pose: Pose, frame: Pose): Pose {
  return {
    position: worldPointToLocal(pose.position, frame),
    headingRad: normalizeAngle(pose.headingRad - frame.headingRad),
  };
}

export function transformPolygon(
  polygon: readonly Point[],
  frame: Pose,
): Point[] {
  return polygon.map((point) => localPointToWorld(point, frame));
}

export function createRigState(
  truckRearAxle: Point = { x: 0, y: 0 },
  truckHeadingRad = 0,
  trailerHeadingRad = truckHeadingRad,
): RigState {
  return {
    truckRearAxle: { ...truckRearAxle },
    truckHeadingRad: normalizeAngle(truckHeadingRad),
    trailerHeadingRad: normalizeAngle(trailerHeadingRad),
  };
}

export function getTruckPose(state: RigState): Pose {
  return {
    position: state.truckRearAxle,
    headingRad: state.truckHeadingRad,
  };
}

export function getHitchPoint(
  state: RigState,
  config: RigConfig = DEFAULT_RIG_CONFIG,
): Point {
  const forward = headingVector(state.truckHeadingRad);
  return subtractPoints(
    state.truckRearAxle,
    scalePoint(forward, config.truck.rearAxleToHitchM),
  );
}

export function getTrailerAxlePoint(
  state: RigState,
  config: RigConfig = DEFAULT_RIG_CONFIG,
): Point {
  const hitch = getHitchPoint(state, config);
  const trailerForward = headingVector(state.trailerHeadingRad);
  return subtractPoints(
    hitch,
    scalePoint(trailerForward, config.trailer.hitchToAxleM),
  );
}

export function getTrailerPose(
  state: RigState,
  config: RigConfig = DEFAULT_RIG_CONFIG,
): Pose {
  return {
    position: getTrailerAxlePoint(state, config),
    headingRad: state.trailerHeadingRad,
  };
}

/** Observable centre point on the trailer body's rear edge. */
export function getTrailerRearCenterPoint(
  state: RigState,
  config: RigConfig = DEFAULT_RIG_CONFIG,
): Point {
  return localPointToWorld(
    { x: -config.trailer.axleToBodyRearM, y: 0 },
    getTrailerPose(state, config),
  );
}

interface CoachingControl {
  readonly steeringFraction: number;
  readonly distanceM: number;
  readonly direction: 1 | -1;
}

function resolveMaximumSteeringWheelTurnsPerSecond(
  value: number | undefined,
): number {
  const resolved =
    value ?? DEFAULT_MAX_STEERING_WHEEL_TURNS_PER_SECOND;
  if (!Number.isFinite(resolved) || resolved <= 0) {
    throw new RangeError(
      "maxSteeringWheelTurnsPerSecond must be finite and greater than zero",
    );
  }
  return resolved;
}

export function moveSteeringWheelToward(
  currentDeg: number,
  targetDeg: number,
  deltaSeconds: number,
  maximumTurnsPerSecond: number,
): number {
  const maximumDeltaDeg =
    maximumTurnsPerSecond * 360 * deltaSeconds;
  return currentDeg < targetDeg
    ? Math.min(targetDeg, currentDeg + maximumDeltaDeg)
    : Math.max(targetDeg, currentDeg - maximumDeltaDeg);
}

export function coachingCreepSpeedMps(
  maximumTurnsPerSecond: number,
): number {
  const resolvedRate =
    resolveMaximumSteeringWheelTurnsPerSecond(
      maximumTurnsPerSecond,
    );
  return (
    DEFAULT_CREEP_SPEED_MPS *
    clamp(resolvedRate / 0.5, 0.2, 1)
  );
}

function appendCoachingControl(
  points: Point[],
  states: RigState[],
  steeringCommands: number[],
  initialState: RigState,
  initialSteeringWheelDeg: number,
  control: CoachingControl,
  sideSign: 1 | -1,
  config: RigConfig,
  maximumSteeringWheelTurnsPerSecond: number,
): {
  readonly state: RigState;
  readonly steeringWheelDeg: number;
  readonly maximumAbsArticulationRad: number;
} {
  const speedMps =
    coachingCreepSpeedMps(
      maximumSteeringWheelTurnsPerSecond,
    ) * control.direction;
  const targetSteeringWheelDeg =
    maximumSteeringWheelAngleDeg(config.steering) *
    control.steeringFraction *
    sideSign;
  const durationSeconds = control.distanceM / Math.abs(speedMps);
  const steps = Math.max(1, Math.ceil(durationSeconds / 0.16));
  const deltaSeconds = durationSeconds / steps;
  let state = initialState;
  let steeringWheelDeg = initialSteeringWheelDeg;
  let maximumAbsArticulationRad = Math.abs(
    getArticulationAngleRad(initialState),
  );

  for (let index = 0; index < steps; index += 1) {
    steeringWheelDeg = moveSteeringWheelToward(
      steeringWheelDeg,
      targetSteeringWheelDeg,
      deltaSeconds,
      maximumSteeringWheelTurnsPerSecond,
    );
    state = advanceRig(
      state,
      { steeringWheelDeg, speedMps },
      deltaSeconds,
      config,
    );
    points.push(getTrailerRearCenterPoint(state, config));
    states.push(state);
    steeringCommands.push(steeringWheelDeg);
    maximumAbsArticulationRad = Math.max(
      maximumAbsArticulationRad,
      Math.abs(getArticulationAngleRad(state)),
    );
  }
  return { state, steeringWheelDeg, maximumAbsArticulationRad };
}

/**
 * Builds the real-world coaching line used by the campsite scenario.
 *
 * The forward leg is the manufacturer-taught scoop/swoop: drive past the
 * entrance, arc away from the site, then steer back so the trailer is already
 * presented toward the opening. The reverse leg is a kinematically simulated,
 * broad arc with an early chase and straighten. It is deliberately recoverable
 * rather than distance-minimal.
 */
export function buildCampsiteCoachingGuide(
  startState: RigState,
  sideSign: 1 | -1,
  config: RigConfig = DEFAULT_RIG_CONFIG,
  options: CoachingGuideOptions = {},
): CampsiteCoachingGuide {
  const maximumSteeringWheelTurnsPerSecond =
    resolveMaximumSteeringWheelTurnsPerSecond(
      options.maxSteeringWheelTurnsPerSecond,
    );
  const geometryScale = clamp(
    config.truck.wheelbaseM / DEFAULT_RIG_CONFIG.truck.wheelbaseM,
    0.82,
    1.2,
  );
  const setupControls: readonly CoachingControl[] = [
    { steeringFraction: 0, distanceM: 16.083, direction: 1 },
    {
      steeringFraction: -0.5147,
      distanceM: 4.875 * geometryScale,
      direction: 1,
    },
    {
      steeringFraction: 0.6618,
      distanceM: 3.395 * geometryScale,
      direction: 1,
    },
  ];
  const setupRearPath: Point[] = [
    getTrailerRearCenterPoint(startState, config),
  ];
  const setupStates: RigState[] = [startState];
  const setupSteeringWheelDeg: number[] = [0];
  let state = startState;
  let steeringWheelDeg = clamp(
    options.initialSteeringWheelDeg ?? 0,
    -maximumSteeringWheelAngleDeg(config.steering),
    maximumSteeringWheelAngleDeg(config.steering),
  );
  let maximumAbsArticulationRad = Math.abs(
    getArticulationAngleRad(startState),
  );
  for (const control of setupControls) {
    const result = appendCoachingControl(
      setupRearPath,
      setupStates,
      setupSteeringWheelDeg,
      state,
      steeringWheelDeg,
      control,
      sideSign,
      config,
      maximumSteeringWheelTurnsPerSecond,
    );
    state = result.state;
    steeringWheelDeg = result.steeringWheelDeg;
    maximumAbsArticulationRad = Math.max(
      maximumAbsArticulationRad,
      result.maximumAbsArticulationRad,
    );
  }
  const setupState = state;
  const backing = buildCampsiteBackingGuide(
    setupState,
    sideSign,
    config,
    {
      maxSteeringWheelTurnsPerSecond:
        maximumSteeringWheelTurnsPerSecond,
      // The coaching maneuver pauses at the gear change, giving the driver
      // time to re-centre before reversing.
      initialSteeringWheelDeg: 0,
    },
  );
  state = backing.endState;
  maximumAbsArticulationRad = Math.max(
    maximumAbsArticulationRad,
    backing.maximumAbsArticulationRad,
  );

  return {
    setupRearPath,
    setupTruckRearAxlePath: setupStates.map((sample) => ({
      ...sample.truckRearAxle,
    })),
    setupStates,
    setupSteeringWheelDeg,
    backingRearPath: backing.rearPath,
    backingStates: backing.states,
    backingSteeringWheelDeg: backing.steeringWheelDeg,
    setupState,
    endState: state,
    maximumAbsArticulationRad,
  };
}

/** Continues the broad campsite back-in from an established scoop setup. */
export function buildCampsiteBackingGuide(
  startState: RigState,
  sideSign: 1 | -1,
  config: RigConfig = DEFAULT_RIG_CONFIG,
  options: CoachingGuideOptions = {},
): BackingCoachingGuide {
  const maximumSteeringWheelTurnsPerSecond =
    resolveMaximumSteeringWheelTurnsPerSecond(
      options.maxSteeringWheelTurnsPerSecond,
    );
  const wheelLimitDeg = maximumSteeringWheelAngleDeg(config.steering);
  let steeringWheelDeg = clamp(
    options.initialSteeringWheelDeg ?? 0,
    -wheelLimitDeg,
    wheelLimitDeg,
  );
  const rearPath: Point[] = [
    getTrailerRearCenterPoint(startState, config),
  ];
  const states: RigState[] = [startState];
  const steeringCommands: number[] = [steeringWheelDeg];
  let state = startState;
  let maximumAbsArticulationRad = Math.abs(
    getArticulationAngleRad(startState),
  );
  const speedMps = -coachingCreepSpeedMps(
    maximumSteeringWheelTurnsPerSecond,
  );
  const deltaSeconds = 0.02;
  const maximumDurationSeconds = 20 / Math.abs(speedMps);
  const initialTurnArticulationRad = getArticulationAngleRad(startState);
  const settledArticulationRad = degreesToRadians(0.5);
  let straightening = false;
  let elapsedSeconds = 0;
  let sampleCounter = 0;
  const sampleEverySteps = Math.round(
    COACHING_GUIDE_SAMPLE_INTERVAL_SECONDS / deltaSeconds,
  );

  while (elapsedSeconds < maximumDurationSeconds) {
    const steeringTarget = getBackingCoachSteeringTarget(
      state,
      sideSign,
      elapsedSeconds,
      initialTurnArticulationRad,
      config,
      speedMps,
      maximumSteeringWheelTurnsPerSecond,
    );
    straightening = steeringTarget.straightening;
    steeringWheelDeg = moveSteeringWheelToward(
      steeringWheelDeg,
      clamp(
        steeringTarget.steeringWheelDeg,
        -wheelLimitDeg,
        wheelLimitDeg,
      ),
      deltaSeconds,
      maximumSteeringWheelTurnsPerSecond,
    );

    state = advanceRig(
      state,
      { steeringWheelDeg, speedMps },
      deltaSeconds,
      config,
    );
    elapsedSeconds += deltaSeconds;
    sampleCounter += 1;
    maximumAbsArticulationRad = Math.max(
      maximumAbsArticulationRad,
      Math.abs(getArticulationAngleRad(state)),
    );
    if (sampleCounter % sampleEverySteps === 0) {
      rearPath.push(getTrailerRearCenterPoint(state, config));
      states.push(state);
      steeringCommands.push(steeringWheelDeg);
    }
    if (
      straightening &&
      Math.abs(getArticulationAngleRad(state)) <= settledArticulationRad
    ) {
      break;
    }
  }
  const finalRear = getTrailerRearCenterPoint(state, config);
  const lastRear = rearPath.at(-1);
  if (
    !lastRear ||
    Math.hypot(finalRear.x - lastRear.x, finalRear.y - lastRear.y) > 1e-6
  ) {
    rearPath.push(finalRear);
    states.push(state);
    steeringCommands.push(steeringCommands.at(-1) ?? 0);
  }
  return {
    rearPath,
    states,
    steeringWheelDeg: steeringCommands,
    endState: state,
    maximumAbsArticulationRad,
  };
}

/**
 * Live steering target for the gradual campsite back-in. Recomputing this
 * from the actual rig state makes the cue recover from small human deviations
 * instead of replaying a brittle open-loop steering schedule.
 */
export function getBackingCoachSteeringTarget(
  state: RigState,
  sideSign: 1 | -1,
  elapsedBackingSeconds: number,
  initialArticulationRad: number,
  config: RigConfig = DEFAULT_RIG_CONFIG,
  backingSpeedMps = -DEFAULT_CREEP_SPEED_MPS,
  maximumSteeringWheelTurnsPerSecond =
    DEFAULT_MAX_STEERING_WHEEL_TURNS_PER_SECOND,
): BackingCoachSteeringTarget {
  const speedMps = Math.min(-0.05, backingSpeedMps);
  const steeringRateScale = clamp(
    0.5 /
      resolveMaximumSteeringWheelTurnsPerSecond(
        maximumSteeringWheelTurnsPerSecond,
      ),
    1,
    5,
  );
  const articulationRampSeconds =
    3 * steeringRateScale;
  const desiredTurnArticulationRad =
    sideSign * degreesToRadians(32);
  const trailerTurnProgressRad =
    -sideSign * normalizeAngle(state.trailerHeadingRad);
  const straightening =
    trailerTurnProgressRad >= degreesToRadians(81);
  const articulationRad = getArticulationAngleRad(state);
  const rampFraction = clamp(
    elapsedBackingSeconds / articulationRampSeconds,
    0,
    1,
  );
  const smoothRamp =
    rampFraction * rampFraction * (3 - 2 * rampFraction);
  const desiredArticulationRad = straightening
    ? 0
    : initialArticulationRad +
      (desiredTurnArticulationRad - initialArticulationRad) *
        smoothRamp;
  const correctionGain = straightening
    ? 0.625 / Math.max(1, steeringRateScale)
    : 0.5 / Math.max(1, steeringRateScale);
  const desiredArticulationRate =
    correctionGain * (desiredArticulationRad - articulationRad);
  const truckHeadingRate =
    (desiredArticulationRate +
      (speedMps * Math.sin(articulationRad)) /
        config.trailer.hitchToAxleM) /
    (1 +
      (config.truck.rearAxleToHitchM *
        Math.cos(articulationRad)) /
        config.trailer.hitchToAxleM);
  const roadWheelAngleRad = Math.atan(
    (truckHeadingRate * config.truck.wheelbaseM) / speedMps,
  );
  return {
    steeringWheelDeg: clamp(
      radiansToDegrees(roadWheelAngleRad) *
        config.steering.steeringRatio,
      -maximumSteeringWheelAngleDeg(config.steering),
      maximumSteeringWheelAngleDeg(config.steering),
    ),
    straightening,
  };
}

/** Signed truck-minus-trailer articulation in [-pi, pi). */
export function getArticulationAngleRad(state: RigState): number {
  return normalizeAngle(state.truckHeadingRad - state.trailerHeadingRad);
}

export type JackknifeRisk = "safe" | "warning" | "critical";

export function getJackknifeRisk(
  state: RigState,
  config: RigConfig = DEFAULT_RIG_CONFIG,
): JackknifeRisk {
  const angleDeg = Math.abs(radiansToDegrees(getArticulationAngleRad(state)));
  if (angleDeg >= config.articulation.criticalAngleDeg) return "critical";
  if (angleDeg >= config.articulation.warningAngleDeg) return "warning";
  return "safe";
}

export function steeringWheelDegToRoadWheelRad(
  steeringWheelDeg: number,
  steering: SteeringGeometry = DEFAULT_STEERING_GEOMETRY,
): number {
  if (!(steering.steeringRatio > 0)) {
    throw new RangeError("steeringRatio must be greater than zero");
  }
  if (!(steering.maxRoadWheelAngleDeg > 0)) {
    throw new RangeError("maxRoadWheelAngleDeg must be greater than zero");
  }

  const roadWheelDeg = clamp(
    steeringWheelDeg / steering.steeringRatio,
    -steering.maxRoadWheelAngleDeg,
    steering.maxRoadWheelAngleDeg,
  );
  return degreesToRadians(roadWheelDeg);
}

export function roadWheelRadToSteeringWheelDeg(
  roadWheelRad: number,
  steering: SteeringGeometry = DEFAULT_STEERING_GEOMETRY,
): number {
  const roadWheelDeg = clamp(
    radiansToDegrees(roadWheelRad),
    -steering.maxRoadWheelAngleDeg,
    steering.maxRoadWheelAngleDeg,
  );
  return roadWheelDeg * steering.steeringRatio;
}

export function maximumSteeringWheelAngleDeg(
  steering: SteeringGeometry = DEFAULT_STEERING_GEOMETRY,
): number {
  return steering.steeringRatio * steering.maxRoadWheelAngleDeg;
}

interface StateVector {
  readonly x: number;
  readonly y: number;
  readonly truckHeading: number;
  readonly trailerHeading: number;
}

function derivative(
  state: StateVector,
  speedMps: number,
  roadWheelAngleRad: number,
  config: RigConfig,
): StateVector {
  const { wheelbaseM, rearAxleToHitchM } = config.truck;
  const { hitchToAxleM } = config.trailer;
  if (!(wheelbaseM > 0) || !(hitchToAxleM > 0)) {
    throw new RangeError("wheelbaseM and hitchToAxleM must be greater than zero");
  }

  const truckHeadingRate =
    (speedMps / wheelbaseM) * Math.tan(roadWheelAngleRad);
  const articulation = state.truckHeading - state.trailerHeading;

  // Hitch velocity is v*f_truck - rearOverhang*truckHeadingRate*n_truck.
  // Projecting it onto the trailer's left normal yields its angular rate.
  const trailerHeadingRate =
    (speedMps * Math.sin(articulation) -
      rearAxleToHitchM * truckHeadingRate * Math.cos(articulation)) /
    hitchToAxleM;

  return {
    x: speedMps * Math.cos(state.truckHeading),
    y: speedMps * Math.sin(state.truckHeading),
    truckHeading: truckHeadingRate,
    trailerHeading: trailerHeadingRate,
  };
}

function addScaled(
  state: StateVector,
  change: StateVector,
  scale: number,
): StateVector {
  return {
    x: state.x + change.x * scale,
    y: state.y + change.y * scale,
    truckHeading: state.truckHeading + change.truckHeading * scale,
    trailerHeading: state.trailerHeading + change.trailerHeading * scale,
  };
}

/**
 * Advances the continuous bicycle/trailer model by one exact time interval.
 * RK4 keeps curved low-speed paths stable without introducing randomness or
 * frame-rate state. Callers can use `advanceRig` for fixed-size substeps.
 */
export function stepRig(
  state: RigState,
  input: DrivingInput,
  deltaSeconds: number,
  config: RigConfig = DEFAULT_RIG_CONFIG,
): RigState {
  if (!Number.isFinite(deltaSeconds) || deltaSeconds < 0) {
    throw new RangeError("deltaSeconds must be a finite non-negative number");
  }
  if (!Number.isFinite(input.speedMps) || !Number.isFinite(input.steeringWheelDeg)) {
    throw new RangeError("driving input values must be finite");
  }
  if (deltaSeconds === 0 || input.speedMps === 0) return state;

  const roadWheelAngle = steeringWheelDegToRoadWheelRad(
    input.steeringWheelDeg,
    config.steering,
  );
  const initial: StateVector = {
    x: state.truckRearAxle.x,
    y: state.truckRearAxle.y,
    truckHeading: state.truckHeadingRad,
    trailerHeading: state.trailerHeadingRad,
  };

  const k1 = derivative(initial, input.speedMps, roadWheelAngle, config);
  const k2 = derivative(
    addScaled(initial, k1, deltaSeconds / 2),
    input.speedMps,
    roadWheelAngle,
    config,
  );
  const k3 = derivative(
    addScaled(initial, k2, deltaSeconds / 2),
    input.speedMps,
    roadWheelAngle,
    config,
  );
  const k4 = derivative(
    addScaled(initial, k3, deltaSeconds),
    input.speedMps,
    roadWheelAngle,
    config,
  );

  const sixthStep = deltaSeconds / 6;
  return {
    truckRearAxle: {
      x: initial.x + sixthStep * (k1.x + 2 * k2.x + 2 * k3.x + k4.x),
      y: initial.y + sixthStep * (k1.y + 2 * k2.y + 2 * k3.y + k4.y),
    },
    truckHeadingRad: normalizeAngle(
      initial.truckHeading +
        sixthStep *
          (k1.truckHeading +
            2 * k2.truckHeading +
            2 * k3.truckHeading +
            k4.truckHeading),
    ),
    trailerHeadingRad: normalizeAngle(
      initial.trailerHeading +
        sixthStep *
          (k1.trailerHeading +
            2 * k2.trailerHeading +
            2 * k3.trailerHeading +
            k4.trailerHeading),
    ),
  };
}

/** Advances by deterministic fixed-size substeps plus one final remainder. */
export function advanceRig(
  state: RigState,
  input: DrivingInput,
  durationSeconds: number,
  config: RigConfig = DEFAULT_RIG_CONFIG,
  fixedStepSeconds = DEFAULT_PHYSICS_STEP_SECONDS,
): RigState {
  if (!Number.isFinite(durationSeconds) || durationSeconds < 0) {
    throw new RangeError("durationSeconds must be a finite non-negative number");
  }
  if (!Number.isFinite(fixedStepSeconds) || fixedStepSeconds <= 0) {
    throw new RangeError("fixedStepSeconds must be a finite positive number");
  }

  let current = state;
  let elapsed = 0;
  while (durationSeconds - elapsed > GEOMETRY_EPSILON) {
    const delta = Math.min(fixedStepSeconds, durationSeconds - elapsed);
    current = stepRig(current, input, delta, config);
    elapsed += delta;
  }
  return current;
}

function rectanglePolygon(
  distanceForwardM: number,
  distanceRearwardM: number,
  widthM: number,
): Point[] {
  const halfWidth = widthM / 2;
  return [
    { x: distanceForwardM, y: halfWidth },
    { x: -distanceRearwardM, y: halfWidth },
    { x: -distanceRearwardM, y: -halfWidth },
    { x: distanceForwardM, y: -halfWidth },
  ];
}

function rectangleAroundSegment(
  start: Point,
  end: Point,
  widthM: number,
): Point[] {
  const delta = subtractPoints(end, start);
  const length = Math.hypot(delta.x, delta.y);
  if (!(length > GEOMETRY_EPSILON) || !(widthM > 0)) {
    throw new RangeError("segment and width must be non-zero");
  }
  const halfWidth = widthM / 2;
  const normal = {
    x: (-delta.y / length) * halfWidth,
    y: (delta.x / length) * halfWidth,
  };
  return [
    addPoints(start, normal),
    addPoints(end, normal),
    subtractPoints(end, normal),
    subtractPoints(start, normal),
  ];
}

export function getTruckBodyPolygon(
  state: RigState,
  config: RigConfig = DEFAULT_RIG_CONFIG,
): Point[] {
  const truck = config.truck;
  return transformPolygon(
    rectanglePolygon(
      truck.rearAxleToFrontBumperM,
      truck.rearAxleToRearBumperM,
      truck.bodyWidthM,
    ),
    getTruckPose(state),
  );
}

export function getTrailerBodyPolygon(
  state: RigState,
  config: RigConfig = DEFAULT_RIG_CONFIG,
): Point[] {
  const trailer = config.trailer;
  return transformPolygon(
    rectanglePolygon(
      trailer.axleToBodyFrontM,
      trailer.axleToBodyRearM,
      trailer.bodyWidthM,
    ),
    getTrailerPose(state, config),
  );
}

export function getTrailerWheelEnvelopePolygon(
  state: RigState,
  config: RigConfig = DEFAULT_RIG_CONFIG,
): Point[] {
  const trailer = config.trailer;
  return transformPolygon(
    rectanglePolygon(
      trailer.wheelEnvelopeLengthM / 2,
      trailer.wheelEnvelopeLengthM / 2,
      trailer.overallWidthM,
    ),
    getTrailerPose(state, config),
  );
}

export function getTrailerTonguePolygons(
  state: RigState,
  config: RigConfig = DEFAULT_RIG_CONFIG,
): Point[][] {
  const trailer = config.trailer;
  const attachmentHalfWidth = Math.min(
    trailer.bodyWidthM * 0.44,
    31 * INCHES_TO_METRES,
  );
  const couplerClearanceM = Math.max(
    trailer.tongueRailWidthM * 1.5,
    7 * INCHES_TO_METRES,
  );
  const railStart = {
    x: trailer.hitchToAxleM - couplerClearanceM,
    y: 0,
  };
  const frame = getTrailerPose(state, config);
  return [-1, 1].map((side) =>
    transformPolygon(
      rectangleAroundSegment(
        railStart,
        {
          x: trailer.axleToBodyFrontM + trailer.tongueRailWidthM / 2,
          y: side * attachmentHalfWidth,
        },
        trailer.tongueRailWidthM,
      ),
      frame,
    ),
  );
}

export function getRigBodyPolygons(
  state: RigState,
  config: RigConfig = DEFAULT_RIG_CONFIG,
): RigBodyPolygons {
  return {
    truck: getTruckBodyPolygon(state, config),
    trailer: getTrailerBodyPolygon(state, config),
    trailerWheels: getTrailerWheelEnvelopePolygon(state, config),
    trailerTongue: getTrailerTonguePolygons(state, config),
  };
}

function cross(a: Point, b: Point, c: Point): number {
  return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
}

function pointOnSegment(point: Point, start: Point, end: Point): boolean {
  if (Math.abs(cross(start, end, point)) > GEOMETRY_EPSILON) return false;
  return (
    point.x >= Math.min(start.x, end.x) - GEOMETRY_EPSILON &&
    point.x <= Math.max(start.x, end.x) + GEOMETRY_EPSILON &&
    point.y >= Math.min(start.y, end.y) - GEOMETRY_EPSILON &&
    point.y <= Math.max(start.y, end.y) + GEOMETRY_EPSILON
  );
}

export function segmentsIntersect(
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
    ((d1 > GEOMETRY_EPSILON && d2 < -GEOMETRY_EPSILON) ||
      (d1 < -GEOMETRY_EPSILON && d2 > GEOMETRY_EPSILON)) &&
    ((d3 > GEOMETRY_EPSILON && d4 < -GEOMETRY_EPSILON) ||
      (d3 < -GEOMETRY_EPSILON && d4 > GEOMETRY_EPSILON))
  ) {
    return true;
  }

  return (
    (Math.abs(d1) <= GEOMETRY_EPSILON && pointOnSegment(bStart, aStart, aEnd)) ||
    (Math.abs(d2) <= GEOMETRY_EPSILON && pointOnSegment(bEnd, aStart, aEnd)) ||
    (Math.abs(d3) <= GEOMETRY_EPSILON && pointOnSegment(aStart, bStart, bEnd)) ||
    (Math.abs(d4) <= GEOMETRY_EPSILON && pointOnSegment(aEnd, bStart, bEnd))
  );
}

/** Boundary points count as inside, which makes touching count as collision. */
export function pointInPolygon(
  point: Point,
  polygon: readonly Point[],
): boolean {
  if (polygon.length < 3) return false;
  let inside = false;

  for (let index = 0, previous = polygon.length - 1; index < polygon.length; previous = index++) {
    const start = polygon[previous];
    const end = polygon[index];
    if (pointOnSegment(point, start, end)) return true;

    const crossesRay =
      start.y > point.y !== end.y > point.y &&
      point.x <
        ((end.x - start.x) * (point.y - start.y)) / (end.y - start.y) +
          start.x;
    if (crossesRay) inside = !inside;
  }
  return inside;
}

function polygonEdges(
  polygon: readonly Point[],
): Array<readonly [Point, Point]> {
  if (polygon.length < 2) return [];
  return polygon.map((point, index) => [
    point,
    polygon[(index + 1) % polygon.length],
  ] as const);
}

export function polygonsIntersect(
  a: readonly Point[],
  b: readonly Point[],
): boolean {
  if (a.length < 3 || b.length < 3) return false;
  for (const [aStart, aEnd] of polygonEdges(a)) {
    for (const [bStart, bEnd] of polygonEdges(b)) {
      if (segmentsIntersect(aStart, aEnd, bStart, bEnd)) return true;
    }
  }
  return pointInPolygon(a[0], b) || pointInPolygon(b[0], a);
}

export function distancePointToSegment(
  point: Point,
  start: Point,
  end: Point,
): number {
  const delta = subtractPoints(end, start);
  const lengthSquared = delta.x * delta.x + delta.y * delta.y;
  if (lengthSquared <= GEOMETRY_EPSILON) {
    return distanceBetweenPoints(point, start);
  }
  const projection = clamp(
    ((point.x - start.x) * delta.x + (point.y - start.y) * delta.y) /
      lengthSquared,
    0,
    1,
  );
  return distanceBetweenPoints(point, {
    x: start.x + projection * delta.x,
    y: start.y + projection * delta.y,
  });
}

export function distanceBetweenPolygons(
  a: readonly Point[],
  b: readonly Point[],
): number {
  if (a.length < 3 || b.length < 3) return Number.POSITIVE_INFINITY;
  if (polygonsIntersect(a, b)) return 0;
  let minimum = Number.POSITIVE_INFINITY;
  for (const [aStart, aEnd] of polygonEdges(a)) {
    for (const [bStart, bEnd] of polygonEdges(b)) {
      minimum = Math.min(
        minimum,
        distancePointToSegment(aStart, bStart, bEnd),
        distancePointToSegment(aEnd, bStart, bEnd),
        distancePointToSegment(bStart, aStart, aEnd),
        distancePointToSegment(bEnd, aStart, aEnd),
      );
    }
  }
  return minimum;
}

export function polygonIntersectsCircle(
  polygon: readonly Point[],
  center: Point,
  radiusM: number,
): boolean {
  if (radiusM < 0) throw new RangeError("radiusM must be non-negative");
  if (pointInPolygon(center, polygon)) return true;
  return polygonEdges(polygon).some(
    ([start, end]) =>
      distancePointToSegment(center, start, end) <= radiusM + GEOMETRY_EPSILON,
  );
}

export function distancePolygonToCircle(
  polygon: readonly Point[],
  center: Point,
  radiusM: number,
): number {
  if (radiusM < 0) throw new RangeError("radiusM must be non-negative");
  if (pointInPolygon(center, polygon)) return 0;
  const edgeDistance = polygonEdges(polygon).reduce(
    (minimum, [start, end]) =>
      Math.min(minimum, distancePointToSegment(center, start, end)),
    Number.POSITIVE_INFINITY,
  );
  return Math.max(0, edgeDistance - radiusM);
}

export function polygonIntersectsObstacle(
  polygon: readonly Point[],
  obstacle: Obstacle,
): boolean {
  return obstacle.kind === "polygon"
    ? polygonsIntersect(polygon, obstacle.points)
    : polygonIntersectsCircle(polygon, obstacle.center, obstacle.radiusM);
}

export function distancePolygonToObstacle(
  polygon: readonly Point[],
  obstacle: Obstacle,
): number {
  return obstacle.kind === "polygon"
    ? distanceBetweenPolygons(polygon, obstacle.points)
    : distancePolygonToCircle(polygon, obstacle.center, obstacle.radiusM);
}

export function getRigCollisions(
  state: RigState,
  obstacles: readonly Obstacle[],
  config: RigConfig = DEFAULT_RIG_CONFIG,
): RigCollision[] {
  const polygons = getRigBodyPolygons(state, config);
  const trailerPolygons = [
    polygons.trailer,
    polygons.trailerWheels,
    ...polygons.trailerTongue,
  ];
  const collisions: RigCollision[] = [];
  for (const obstacle of obstacles) {
    if (polygonIntersectsObstacle(polygons.truck, obstacle)) {
      collisions.push({ obstacleId: obstacle.id, component: "truck" });
    }
    if (
      trailerPolygons.some((polygon) =>
        polygonIntersectsObstacle(polygon, obstacle),
      )
    ) {
      collisions.push({ obstacleId: obstacle.id, component: "trailer" });
    }
  }
  return collisions;
}

export function getMinimumRigClearanceM(
  state: RigState,
  obstacles: readonly Obstacle[],
  config: RigConfig = DEFAULT_RIG_CONFIG,
): number {
  if (obstacles.length === 0) return Number.POSITIVE_INFINITY;
  const polygons = getRigBodyPolygons(state, config);
  const trailerPolygons = [
    polygons.trailer,
    polygons.trailerWheels,
    ...polygons.trailerTongue,
  ];
  let minimum = Number.POSITIVE_INFINITY;
  for (const obstacle of obstacles) {
    minimum = Math.min(
      minimum,
      distancePolygonToObstacle(polygons.truck, obstacle),
      ...trailerPolygons.map((polygon) =>
        distancePolygonToObstacle(polygon, obstacle),
      ),
    );
  }
  return minimum;
}

/** Detects overlap between the truck and any trailer body/frame component. */
export function rigSelfIntersects(
  state: RigState,
  config: RigConfig = DEFAULT_RIG_CONFIG,
): boolean {
  const polygons = getRigBodyPolygons(state, config);
  return [
    polygons.trailer,
    polygons.trailerWheels,
    ...polygons.trailerTongue,
  ].some((polygon) => polygonsIntersect(polygons.truck, polygon));
}

export function makeTrajectorySample(
  timeSeconds: number,
  state: RigState,
  config: RigConfig = DEFAULT_RIG_CONFIG,
): TrajectorySample {
  return {
    timeSeconds,
    state,
    hitch: getHitchPoint(state, config),
    trailerAxle: getTrailerAxlePoint(state, config),
    articulationAngleRad: getArticulationAngleRad(state),
  };
}

/**
 * Predicts a path under constant current controls. Samples include t=0 and the
 * exact requested duration, making the result convenient to draw as a polyline.
 */
export function simulateFutureTrajectory(
  initialState: RigState,
  input: DrivingInput,
  options: TrajectoryOptions,
): TrajectorySample[] {
  const config = options.config ?? DEFAULT_RIG_CONFIG;
  const integrationStep =
    options.integrationStepSeconds ?? DEFAULT_PHYSICS_STEP_SECONDS;
  const sampleInterval = options.sampleIntervalSeconds ?? 0.1;
  if (!Number.isFinite(options.durationSeconds) || options.durationSeconds < 0) {
    throw new RangeError("durationSeconds must be a finite non-negative number");
  }
  if (!Number.isFinite(integrationStep) || integrationStep <= 0) {
    throw new RangeError("integrationStepSeconds must be a finite positive number");
  }
  if (!Number.isFinite(sampleInterval) || sampleInterval <= 0) {
    throw new RangeError("sampleIntervalSeconds must be a finite positive number");
  }

  const samples = [makeTrajectorySample(0, initialState, config)];
  if (options.durationSeconds === 0) return samples;

  let state = initialState;
  let time = 0;
  let nextSample = Math.min(sampleInterval, options.durationSeconds);
  while (time < options.durationSeconds - GEOMETRY_EPSILON) {
    const targetTime = Math.min(nextSample, options.durationSeconds);
    state = advanceRig(
      state,
      input,
      targetTime - time,
      config,
      integrationStep,
    );
    time = targetTime;
    samples.push(makeTrajectorySample(time, state, config));
    nextSample = Math.min(nextSample + sampleInterval, options.durationSeconds);
    if (Math.abs(time - options.durationSeconds) <= GEOMETRY_EPSILON) break;
  }
  return samples;
}

export function computePoseError(actual: Pose, target: Pose): PoseError {
  const localPosition = worldPointToLocal(actual.position, target);
  return {
    longitudinalM: localPosition.x,
    lateralM: localPosition.y,
    headingRad: normalizeAngle(actual.headingRad - target.headingRad),
    distanceM: Math.hypot(localPosition.x, localPosition.y),
  };
}

export function computeTrailerPlacementError(
  state: RigState,
  targetTrailerAxlePose: Pose,
  config: RigConfig = DEFAULT_RIG_CONFIG,
): PoseError {
  return computePoseError(getTrailerPose(state, config), targetTrailerAxlePose);
}

export function computeTrajectoryMetrics(
  samples: readonly TrajectorySample[],
): TrajectoryMetrics {
  let maximumAbsArticulationRad = 0;
  let truckRearAxleDistanceM = 0;
  let trailerAxleDistanceM = 0;

  for (let index = 0; index < samples.length; index += 1) {
    maximumAbsArticulationRad = Math.max(
      maximumAbsArticulationRad,
      Math.abs(samples[index].articulationAngleRad),
    );
    if (index > 0) {
      truckRearAxleDistanceM += distanceBetweenPoints(
        samples[index - 1].state.truckRearAxle,
        samples[index].state.truckRearAxle,
      );
      trailerAxleDistanceM += distanceBetweenPoints(
        samples[index - 1].trailerAxle,
        samples[index].trailerAxle,
      );
    }
  }

  return {
    maximumAbsArticulationRad,
    truckRearAxleDistanceM,
    trailerAxleDistanceM,
  };
}
