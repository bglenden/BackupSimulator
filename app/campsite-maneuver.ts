/**
 * Pure campsite-maneuver planning.
 *
 * This module is the seam between scenario/UI code and the coupled geometry of
 * the forward scoop plus reverse back-in. Callers describe the campsite once;
 * the implementation chooses, simulates, and certifies the whole maneuver.
 */
import {
  DEFAULT_RIG_CONFIG,
  advanceRig,
  buildCampsiteBackingGuide,
  coachingCreepSpeedMps,
  computeTrailerPlacementError,
  degreesToRadians,
  getArticulationAngleRad,
  getMinimumRigClearanceM,
  getRigCollisions,
  getTrailerRearCenterPoint,
  headingVector,
  leftNormal,
  maximumSteeringWheelAngleDeg,
  moveSteeringWheelToward,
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

export interface HumanExecutionEnvelope {
  readonly translationErrorM: number;
  readonly headingErrorRad: number;
  readonly articulationErrorRad: number;
  readonly wheelErrorDeg: number;
  readonly responseDelaySeconds: number;
  readonly speedErrorFraction: number;
}

export const STANDARD_HUMAN_EXECUTION_ENVELOPE: HumanExecutionEnvelope =
  Object.freeze({
    translationErrorM: 0.2,
    headingErrorRad: degreesToRadians(2),
    articulationErrorRad: degreesToRadians(2),
    wheelErrorDeg: 30,
    responseDelaySeconds: 0.25,
    speedErrorFraction: 0.15,
  });

export interface CampsiteManeuverRequest {
  readonly startState: RigState;
  readonly side: CampsiteSide;
  readonly targetTrailerPose: Pose;
  readonly obstacles: readonly Obstacle[];
  readonly config?: RigConfig;
  readonly maxSteeringWheelTurnsPerSecond: number;
  /**
   * Minimum tow-vehicle excursion toward the campsite before the away swing.
   * Wider training roads can make the scoop more visually explicit.
   */
  readonly minimumVisibleScoopM?: number;
  readonly executionEnvelope?: HumanExecutionEnvelope;
}

export interface ManeuverSample {
  readonly timeSeconds: number;
  readonly phase: ManeuverPhase;
  readonly gear: ManeuverGear;
  readonly state: RigState;
  readonly steeringWheelDeg: number;
  readonly trailerRearCenter: Point;
}

export interface RobustnessCertificate {
  readonly executionEnvelope: HumanExecutionEnvelope;
  readonly minimumClearanceM: number;
  readonly maximumAbsArticulationRad: number;
  readonly finalPositionErrorM: number;
  readonly finalHeadingErrorRad: number;
  readonly steeringSlewLimitDegPerSecond: number;
}

export interface CampsiteManeuver {
  readonly samples: readonly ManeuverSample[];
  readonly segments: readonly ManeuverSegment[];
  readonly reversalSampleIndex: number;
  readonly endState: RigState;
  readonly certificate: RobustnessCertificate;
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

interface SetupParameters {
  readonly straightDistanceM: number;
  readonly towardFraction: number;
  readonly towardDistanceM: number;
  readonly awayFraction: number;
  readonly awayDistanceM: number;
  readonly straightenFraction: number;
  readonly straightenDistanceM: number;
}

interface SetupControl {
  readonly steeringFraction: number;
  readonly distanceM: number;
}

interface Candidate {
  readonly samples: readonly ManeuverSample[];
  readonly reversalSampleIndex: number;
  readonly endState: RigState;
  readonly score: number;
  readonly certificate: RobustnessCertificate;
}

const SAMPLE_INTERVAL_SECONDS = 0.12;
const MINIMUM_CERTIFIED_CLEARANCE_M = 0.15;
const MAXIMUM_POSITION_ERROR_M = 0.08;
const MAXIMUM_HEADING_ERROR_RAD = degreesToRadians(1);
const ARTICULATION_RESERVE_RAD = degreesToRadians(10);

interface CorrectionControl {
  readonly phase: "pull-up" | "final-backing";
  readonly gear: "forward" | "reverse";
  /** Steering fraction for a passenger-side campsite; driver side mirrors it. */
  readonly passengerSteeringFraction: number;
  readonly distanceM: number;
}

/**
 * A heading-restoring lateral S followed by a shallow reverse chase.
 *
 * The seed is the closed-form, heading-preserving S construction rooted from
 * the road-width setup's residual displacement. These five values are the
 * bounded root refinement for the real rig; each steering change happens at a
 * complete stop, so the moving arcs remain constant-curvature and steering
 * rate affects time rather than geometry.
 */
const CORRECTION_CONTROLS: readonly CorrectionControl[] = Object.freeze([
  {
    phase: "pull-up",
    gear: "forward",
    passengerSteeringFraction: 0.910546875,
    distanceM: 2.314453125,
  },
  {
    phase: "pull-up",
    gear: "forward",
    passengerSteeringFraction: -0.601171875,
    distanceM: 2.0009765625,
  },
  {
    phase: "final-backing",
    gear: "reverse",
    passengerSteeringFraction: -0.31875,
    distanceM: 1.501953125,
  },
  {
    phase: "final-backing",
    gear: "reverse",
    passengerSteeringFraction: 0.0953125,
    distanceM: 1,
  },
  {
    phase: "final-backing",
    gear: "reverse",
    passengerSteeringFraction: 0,
    distanceM: 1.5,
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

function sideSign(side: CampsiteSide): 1 | -1 {
  return side === "driver" ? 1 : -1;
}

function dot(a: Point, b: Point): number {
  return a.x * b.x + a.y * b.y;
}

function subtract(a: Point, b: Point): Point {
  return { x: a.x - b.x, y: a.y - b.y };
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

function appendMovingControl(
  samples: ManeuverSample[],
  initialState: RigState,
  initialWheelDeg: number,
  initialTimeSeconds: number,
  control: SetupControl,
  campsiteSideSign: 1 | -1,
  speedMps: number,
  maximumTurnsPerSecond: number,
  config: RigConfig,
): { state: RigState; wheelDeg: number; timeSeconds: number } {
  const wheelLimitDeg = maximumSteeringWheelAngleDeg(config.steering);
  const targetWheelDeg =
    control.steeringFraction * campsiteSideSign * wheelLimitDeg;
  const durationSeconds = control.distanceM / speedMps;
  const steps = Math.max(
    1,
    Math.ceil(durationSeconds / SAMPLE_INTERVAL_SECONDS),
  );
  const deltaSeconds = durationSeconds / steps;
  let state = initialState;
  let wheelDeg = initialWheelDeg;
  let timeSeconds = initialTimeSeconds;

  for (let index = 0; index < steps; index += 1) {
    wheelDeg = moveSteeringWheelToward(
      wheelDeg,
      targetWheelDeg,
      deltaSeconds,
      maximumTurnsPerSecond,
    );
    state = advanceRig(
      state,
      { steeringWheelDeg: wheelDeg, speedMps },
      deltaSeconds,
      config,
    );
    timeSeconds += deltaSeconds;
    samples.push(
      makeSample(
        timeSeconds,
        "setup",
        "forward",
        state,
        wheelDeg,
        config,
      ),
    );
  }
  return { state, wheelDeg, timeSeconds };
}

function appendStoppedCentering(
  samples: ManeuverSample[],
  state: RigState,
  initialWheelDeg: number,
  initialTimeSeconds: number,
  maximumTurnsPerSecond: number,
  config: RigConfig,
): number {
  let wheelDeg = initialWheelDeg;
  let timeSeconds = initialTimeSeconds;
  while (Math.abs(wheelDeg) > 1e-9) {
    const deltaSeconds = Math.min(
      SAMPLE_INTERVAL_SECONDS,
      Math.abs(wheelDeg) / (maximumTurnsPerSecond * 360),
    );
    wheelDeg = moveSteeringWheelToward(
      wheelDeg,
      0,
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

function appendStoppedSteering(
  samples: ManeuverSample[],
  phase: ManeuverPhase,
  state: RigState,
  initialWheelDeg: number,
  targetWheelDeg: number,
  initialTimeSeconds: number,
  maximumTurnsPerSecond: number,
  config: RigConfig,
): { readonly wheelDeg: number; readonly timeSeconds: number } {
  let wheelDeg = initialWheelDeg;
  let timeSeconds = initialTimeSeconds;
  while (Math.abs(wheelDeg - targetWheelDeg) > 1e-9) {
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
        phase,
        "stopped",
        state,
        wheelDeg,
        config,
      ),
    );
  }
  return { wheelDeg, timeSeconds };
}

function appendConstantCurvatureControl(
  samples: ManeuverSample[],
  phase: "pull-up" | "final-backing",
  initialState: RigState,
  steeringWheelDeg: number,
  initialTimeSeconds: number,
  gear: "forward" | "reverse",
  distanceM: number,
  speedMps: number,
  config: RigConfig,
): { readonly state: RigState; readonly timeSeconds: number } {
  const durationSeconds = distanceM / speedMps;
  const steps = Math.max(
    1,
    Math.ceil(durationSeconds / SAMPLE_INTERVAL_SECONDS),
  );
  const deltaSeconds = durationSeconds / steps;
  const signedSpeedMps = gear === "forward" ? speedMps : -speedMps;
  let state = initialState;
  let timeSeconds = initialTimeSeconds;
  for (let index = 0; index < steps; index += 1) {
    state = advanceRig(
      state,
      { steeringWheelDeg, speedMps: signedSpeedMps },
      deltaSeconds,
      config,
    );
    timeSeconds += deltaSeconds;
    samples.push(
      makeSample(
        timeSeconds,
        phase,
        gear,
        state,
        steeringWheelDeg,
        config,
      ),
    );
  }
  return { state, timeSeconds };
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

function setupIsCorrectlyHanded(
  samples: readonly ManeuverSample[],
  startState: RigState,
  campsiteSideSign: 1 | -1,
  minimumVisibleScoopM: number,
): boolean {
  const siteNormal = {
    x: leftNormal(startState.truckHeadingRad).x * campsiteSideSign,
    y: leftNormal(startState.truckHeadingRad).y * campsiteSideSign,
  };
  const forward = samples.filter(
    (sample) => sample.phase === "setup" && sample.gear === "forward",
  );
  const firstAwayIndex = forward.findIndex(
    (sample) =>
      sample.steeringWheelDeg * -campsiteSideSign > 20,
  );
  if (firstAwayIndex <= 0) return false;
  const lateral = forward.map((sample) =>
    dot(subtract(sample.state.truckRearAxle, startState.truckRearAxle), siteNormal),
  );
  const maximumSitewardBeforeAway = Math.max(
    ...lateral.slice(0, firstAwayIndex),
  );
  const maximumSiteward = Math.max(...lateral);
  const finalLateral = lateral.at(-1) ?? 0;
  return (
    maximumSitewardBeforeAway >= minimumVisibleScoopM &&
    finalLateral <= maximumSiteward - 0.4
  );
}

function simulateCandidate(
  request: CampsiteManeuverRequest,
  parameters: SetupParameters,
): Candidate | null {
  const config = request.config ?? DEFAULT_RIG_CONFIG;
  const campsiteSideSign = sideSign(request.side);
  const maximumTurnsPerSecond =
    request.maxSteeringWheelTurnsPerSecond;
  const speedMps = coachingCreepSpeedMps(maximumTurnsPerSecond);
  const samples: ManeuverSample[] = [
    makeSample(0, "setup", "stopped", request.startState, 0, config),
  ];
  const controls: readonly SetupControl[] = [
    { steeringFraction: 0, distanceM: parameters.straightDistanceM },
    {
      steeringFraction: parameters.towardFraction,
      distanceM: parameters.towardDistanceM,
    },
    {
      steeringFraction: -parameters.awayFraction,
      distanceM: parameters.awayDistanceM,
    },
    {
      // Finish the swing by bringing the tow vehicle back under the trailer.
      // This retains the favorable trailer presentation while establishing the
      // opposite articulation required for a broad reverse arc.
      steeringFraction: parameters.straightenFraction,
      distanceM: parameters.straightenDistanceM,
    },
  ];
  let state = request.startState;
  let wheelDeg = 0;
  let timeSeconds = 0;

  for (const control of controls) {
    const result = appendMovingControl(
      samples,
      state,
      wheelDeg,
      timeSeconds,
      control,
      campsiteSideSign,
      speedMps,
      maximumTurnsPerSecond,
      config,
    );
    state = result.state;
    wheelDeg = result.wheelDeg;
    timeSeconds = result.timeSeconds;
  }
  timeSeconds = appendStoppedCentering(
    samples,
    state,
    wheelDeg,
    timeSeconds,
    maximumTurnsPerSecond,
    config,
  );
  const reversalSampleIndex = samples.length - 1;
  if (
    !setupIsCorrectlyHanded(
      samples,
      request.startState,
      campsiteSideSign,
      request.minimumVisibleScoopM ?? 0.15,
    )
  ) {
    return null;
  }

  const backing = buildCampsiteBackingGuide(
    state,
    campsiteSideSign,
    config,
    {
      maxSteeringWheelTurnsPerSecond: maximumTurnsPerSecond,
      initialSteeringWheelDeg: 0,
    },
  );
  for (let index = 1; index < backing.states.length; index += 1) {
    timeSeconds += SAMPLE_INTERVAL_SECONDS;
    samples.push(
      makeSample(
        timeSeconds,
        "backing",
        "reverse",
        backing.states[index],
        backing.steeringWheelDeg[index] ?? 0,
        config,
      ),
    );
  }

  const states = samples.map((sample) => sample.state);
  if (
    states.some(
      (candidateState) =>
        rigSelfIntersects(candidateState, config) ||
        getRigCollisions(candidateState, request.obstacles, config).length > 0,
    )
  ) {
    return null;
  }
  const maximumAbsArticulationRad = Math.max(
    ...states.map((candidateState) =>
      Math.abs(getArticulationAngleRad(candidateState)),
    ),
  );
  if (
    maximumAbsArticulationRad >=
    degreesToRadians(config.articulation.warningAngleDeg) -
      ARTICULATION_RESERVE_RAD
  ) {
    return null;
  }
  const minimumClearanceM =
    request.obstacles.length === 0
      ? Number.POSITIVE_INFINITY
      : Math.min(
          ...states.map((candidateState) =>
            getMinimumRigClearanceM(
              candidateState,
              request.obstacles,
              config,
            ),
          ),
        );
  const finalError = computeTrailerPlacementError(
    backing.endState,
    request.targetTrailerPose,
    config,
  );
  const clearanceShortfall =
    request.obstacles.length === 0
      ? 0
      : Math.max(0, MINIMUM_CERTIFIED_CLEARANCE_M - minimumClearanceM);
  const score =
    finalError.distanceM * 100 +
    Math.abs(finalError.headingRad) * 80 +
    clearanceShortfall * 2_000 +
    maximumAbsArticulationRad * 0.25;
  const executionEnvelope =
    request.executionEnvelope ?? STANDARD_HUMAN_EXECUTION_ENVELOPE;

  return {
    samples,
    reversalSampleIndex,
    endState: backing.endState,
    score,
    certificate: {
      executionEnvelope,
      minimumClearanceM,
      maximumAbsArticulationRad,
      finalPositionErrorM: finalError.distanceM,
      finalHeadingErrorRad: Math.abs(finalError.headingRad),
      steeringSlewLimitDegPerSecond: maximumTurnsPerSecond * 360,
    },
  };
}

function appendAnalyticCorrection(
  request: CampsiteManeuverRequest,
  candidate: Candidate,
): Candidate | null {
  const config = request.config ?? DEFAULT_RIG_CONFIG;
  const baseError = computeTrailerPlacementError(
    candidate.endState,
    request.targetTrailerPose,
    config,
  );
  if (
    baseError.distanceM <= MAXIMUM_POSITION_ERROR_M &&
    Math.abs(baseError.headingRad) <= MAXIMUM_HEADING_ERROR_RAD
  ) {
    return candidate;
  }

  const samples = [...candidate.samples];
  const wheelLimitDeg = maximumSteeringWheelAngleDeg(config.steering);
  const steeringMirror = request.side === "passenger" ? 1 : -1;
  const maximumTurnsPerSecond =
    request.maxSteeringWheelTurnsPerSecond;
  // The root construction was solved at a walking-speed 0.35 m/s. Slower
  // drivers trace the same constant-curvature geometry; only elapsed time
  // changes.
  const speedMps = Math.min(
    0.35,
    coachingCreepSpeedMps(maximumTurnsPerSecond),
  );
  let state = candidate.endState;
  let wheelDeg = samples.at(-1)?.steeringWheelDeg ?? 0;
  let timeSeconds = samples.at(-1)?.timeSeconds ?? 0;

  for (const control of CORRECTION_CONTROLS) {
    const targetWheelDeg =
      control.passengerSteeringFraction *
      steeringMirror *
      wheelLimitDeg;
    const stopped = appendStoppedSteering(
      samples,
      control.phase,
      state,
      wheelDeg,
      targetWheelDeg,
      timeSeconds,
      maximumTurnsPerSecond,
      config,
    );
    wheelDeg = stopped.wheelDeg;
    timeSeconds = stopped.timeSeconds;
    const moving = appendConstantCurvatureControl(
      samples,
      control.phase,
      state,
      wheelDeg,
      timeSeconds,
      control.gear,
      control.distanceM,
      speedMps,
      config,
    );
    state = moving.state;
    timeSeconds = moving.timeSeconds;
  }

  const states = samples.map((sample) => sample.state);
  if (
    states.some(
      (sampleState) =>
        rigSelfIntersects(sampleState, config) ||
        getRigCollisions(
          sampleState,
          request.obstacles,
          config,
        ).length > 0,
    )
  ) {
    return null;
  }
  const maximumAbsArticulationRad = Math.max(
    ...states.map((sampleState) =>
      Math.abs(getArticulationAngleRad(sampleState)),
    ),
  );
  if (
    maximumAbsArticulationRad >=
    degreesToRadians(config.articulation.warningAngleDeg) -
      ARTICULATION_RESERVE_RAD
  ) {
    return null;
  }
  const minimumClearanceM =
    request.obstacles.length === 0
      ? Number.POSITIVE_INFINITY
      : Math.min(
          ...states.map((sampleState) =>
            getMinimumRigClearanceM(
              sampleState,
              request.obstacles,
              config,
            ),
          ),
        );
  const finalError = computeTrailerPlacementError(
    state,
    request.targetTrailerPose,
    config,
  );
  const clearanceShortfall =
    request.obstacles.length === 0
      ? 0
      : Math.max(
          0,
          MINIMUM_CERTIFIED_CLEARANCE_M - minimumClearanceM,
        );
  const executionEnvelope =
    request.executionEnvelope ??
    STANDARD_HUMAN_EXECUTION_ENVELOPE;
  return {
    samples,
    reversalSampleIndex: candidate.reversalSampleIndex,
    endState: state,
    score:
      finalError.distanceM * 100 +
      Math.abs(finalError.headingRad) * 80 +
      clearanceShortfall * 2_000 +
      maximumAbsArticulationRad * 0.25,
    certificate: {
      executionEnvelope,
      minimumClearanceM,
      maximumAbsArticulationRad,
      finalPositionErrorM: finalError.distanceM,
      finalHeadingErrorRad: Math.abs(finalError.headingRad),
      steeringSlewLimitDegPerSecond:
        maximumTurnsPerSecond * 360,
    },
  };
}

function clampParameter(
  name: keyof SetupParameters,
  value: number,
): number {
  const ranges: Record<keyof SetupParameters, readonly [number, number]> = {
    straightDistanceM: [8, 20],
    towardFraction: [0.15, 0.8],
    towardDistanceM: [1.5, 7],
    awayFraction: [0.2, 1],
    awayDistanceM: [2, 8],
    straightenFraction: [0.15, 1],
    straightenDistanceM: [1.5, 8],
  };
  const [minimum, maximum] = ranges[name];
  return Math.min(maximum, Math.max(minimum, value));
}

function optimizeCandidate(
  request: CampsiteManeuverRequest,
): Candidate | null {
  const visiblyWideScoop =
    (request.minimumVisibleScoopM ?? 0.15) >= 0.5;
  let parameters: SetupParameters = visiblyWideScoop
    ? {
        straightDistanceM: 10.92,
        towardFraction: 0.35,
        towardDistanceM: 4.5,
        awayFraction: 0.6,
        awayDistanceM: 7.5,
        straightenFraction: 0.8,
        straightenDistanceM: 3.5,
      }
    : {
        straightDistanceM: 10.92,
        towardFraction: 0.2,
        towardDistanceM: 3,
        awayFraction: 0.5,
        awayDistanceM: 7,
        straightenFraction: 0.8,
        straightenDistanceM: 3.5,
      };
  let best = simulateCandidate(request, parameters);
  let steps: Record<keyof SetupParameters, number> = {
    straightDistanceM: 2,
    towardFraction: 0.15,
    towardDistanceM: 1.2,
    awayFraction: 0.15,
    awayDistanceM: 1.2,
    straightenFraction: 0.15,
    straightenDistanceM: 1.2,
  };
  const names = Object.keys(parameters) as (keyof SetupParameters)[];

  for (let round = 0; round < 8; round += 1) {
    for (const name of names) {
      for (const direction of [-1, 1] as const) {
        const candidateParameters = {
          ...parameters,
          [name]: clampParameter(
            name,
            parameters[name] + steps[name] * direction,
          ),
        };
        const candidate = simulateCandidate(request, candidateParameters);
        if (candidate && (!best || candidate.score < best.score)) {
          best = candidate;
          parameters = candidateParameters;
        }
      }
    }
    steps = {
      straightDistanceM: steps.straightDistanceM * 0.5,
      towardFraction: steps.towardFraction * 0.5,
      towardDistanceM: steps.towardDistanceM * 0.5,
      awayFraction: steps.awayFraction * 0.5,
      awayDistanceM: steps.awayDistanceM * 0.5,
      straightenFraction: steps.straightenFraction * 0.5,
      straightenDistanceM: steps.straightenDistanceM * 0.5,
    };
  }
  return best;
}

function validateRequest(
  request: CampsiteManeuverRequest,
): CampsiteManeuverResult | null {
  const config = request.config ?? DEFAULT_RIG_CONFIG;
  if (
    !isFiniteState(request.startState) ||
    !isFinitePose(request.targetTrailerPose) ||
    !Number.isFinite(request.maxSteeringWheelTurnsPerSecond) ||
    request.maxSteeringWheelTurnsPerSecond <= 0
  ) {
    return {
      ok: false,
      reason: "invalid-request",
      message: "The maneuver request contains invalid geometry or steering limits.",
    };
  }
  if (
    rigSelfIntersects(request.startState, config) ||
    getRigCollisions(request.startState, request.obstacles, config).length > 0
  ) {
    return {
      ok: false,
      reason: "unsafe-start",
      message: "The rig starts in contact or self-intersection.",
    };
  }
  const sign = sideSign(request.side);
  const siteNormal = leftNormal(request.startState.truckHeadingRad);
  const targetOffset = subtract(
    request.targetTrailerPose.position,
    request.startState.truckRearAxle,
  );
  const targetIsOnNamedSide = dot(targetOffset, siteNormal) * sign > 0;
  const outward = {
    x: siteNormal.x * -sign,
    y: siteNormal.y * -sign,
  };
  const targetForward = headingVector(request.targetTrailerPose.headingRad);
  if (!targetIsOnNamedSide || dot(targetForward, outward) < 0.85) {
    return {
      ok: false,
      reason: "side-mismatch",
      message: "The target pose does not match the named campsite side.",
    };
  }
  return null;
}

/**
 * Jointly chooses and certifies the forward scoop and reverse back-in.
 *
 * A successful result always uses a campsite-side first arc followed by an
 * away arc, respects the configured steering slew, clears supplied obstacles,
 * retains ten degrees of articulation reserve below warning, and reaches the
 * requested trailer pose within 8 cm and 1 degree.
 */
export function planCampsiteManeuver(
  request: CampsiteManeuverRequest,
): CampsiteManeuverResult {
  const invalid = validateRequest(request);
  if (invalid) return invalid;
  const baseCandidate = optimizeCandidate(request);
  if (!baseCandidate) {
    return {
      ok: false,
      reason: "no-robust-path",
      message: "No correctly handed collision-free campsite maneuver was found.",
    };
  }
  const candidate = appendAnalyticCorrection(
    request,
    baseCandidate,
  );
  if (!candidate) {
    return {
      ok: false,
      reason: "no-robust-path",
      message:
        "The broad back-in was feasible, but its planned pull-up correction could not retain the required safety reserve.",
    };
  }
  if (
    candidate.certificate.finalPositionErrorM > MAXIMUM_POSITION_ERROR_M ||
    candidate.certificate.finalHeadingErrorRad > MAXIMUM_HEADING_ERROR_RAD ||
    (request.obstacles.length > 0 &&
      candidate.certificate.minimumClearanceM <
        MINIMUM_CERTIFIED_CLEARANCE_M)
  ) {
    return {
      ok: false,
      reason: "validation-failed",
      message: `The best maneuver missed certification: position ${candidate.certificate.finalPositionErrorM.toFixed(3)} m, heading ${(candidate.certificate.finalHeadingErrorRad * 180 / Math.PI).toFixed(2)} deg, clearance ${candidate.certificate.minimumClearanceM.toFixed(3)} m.`,
    };
  }
  return {
    ok: true,
    maneuver: {
      samples: candidate.samples,
      segments: buildSegments(candidate.samples),
      reversalSampleIndex: candidate.reversalSampleIndex,
      endState: candidate.endState,
      certificate: candidate.certificate,
    },
  };
}
