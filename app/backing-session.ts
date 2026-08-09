import {
  DEFAULT_CREEP_SPEED_MPS,
  advanceRig,
  clamp,
  coachingCreepSpeedMps,
  computeTrailerPlacementError,
  getArticulationAngleRad,
  getMinimumRigClearanceM,
  getRigCollisions,
  getTrailerPose,
  maximumSteeringWheelAngleDeg,
  moveSteeringWheelToward,
  normalizeAngle,
  radiansToDegrees,
  rigSelfIntersects,
  type RigConfig,
  type RigState,
} from "./simulator-model";
import type {
  CampsiteManeuverResult,
  ManeuverGear,
  ManeuverPhase,
} from "./campsite-maneuver";
import { computeGuidedDemoControl } from "./guided-demo-controller";
import { trackManeuverSteering } from "./maneuver-guidance";
import { planRecovery, type RecoveryPlan } from "./recovery-planner";
import {
  FAST_GUIDE_PLAN_SPEED_HEADROOM,
  FAST_SPEED_MULTIPLIER,
  MAXIMUM_PARKED_HEADING_ERROR_DEG,
  MAXIMUM_PARKED_POSITION_ERROR_M,
  WORLD,
  trailerInsidePad,
  trailerRearTargetErrorM,
  type Scenario,
  type TrainingMode,
} from "./practice-model";

type DriveDirection = -1 | 0 | 1;
type MovingDirection = Exclude<DriveDirection, 0>;

interface BackingControlState {
  readonly wheelDeg: number;
  readonly direction: DriveDirection;
  readonly lastDirection: MovingDirection;
  readonly fastDriving: boolean;
  readonly manualFastSelected: boolean;
  readonly motionBegan: boolean;
  readonly steeringTargetDeg: number | null;
}

export type BackingSessionCommand =
  | { readonly type: "set-wheel"; readonly wheelDeg: number }
  | { readonly type: "select-manual-direction"; readonly direction: MovingDirection }
  | { readonly type: "select-manual-speed"; readonly fast: boolean }
  | { readonly type: "set-mode"; readonly mode: TrainingMode }
  | { readonly type: "mark-assisted" }
  | { readonly type: "start-demo"; readonly fast: boolean }
  | { readonly type: "stop-demo" }
  | { readonly type: "guide-recovery" }
  | { readonly type: "complete-attempt" }
  | { readonly type: "rewind"; readonly frameIndex: number }
  | { readonly type: "stop" };

interface AttemptTraceFrame {
  readonly timeSeconds: number;
  readonly state: RigState;
  readonly steeringWheelDeg: number;
  readonly direction: DriveDirection;
}

interface GuidanceSnapshot {
  readonly rawWheelTargetDeg: number;
  readonly wheelTargetDeg: number;
  readonly gear: ManeuverGear | undefined;
  readonly phase: ManeuverPhase | undefined;
  readonly sampleIndex: number;
  readonly setupReached: boolean;
}

interface RecoverySnapshot {
  readonly active: boolean;
  readonly plan: RecoveryPlan | null;
  readonly sampleIndex: number;
  readonly controlIndex: number;
  readonly failure: string | null;
}

interface TutorialSnapshot {
  readonly active: boolean;
  readonly step: number;
  readonly complete: boolean;
}

interface Incident {
  readonly type: "collision" | "jackknife";
  readonly title: string;
  readonly detail: string;
  readonly obstacleId?: string;
}

export interface BackingSessionSnapshot {
  readonly controls: BackingControlState;
  readonly rigState: RigState;
  readonly speedMps: number;
  readonly elapsedSeconds: number;
  readonly frames: readonly AttemptTraceFrame[];
  readonly maximumHitchAngleDeg: number;
  readonly minimumClearanceM: number;
  readonly collisions: number;
  readonly pullUps: number;
  readonly hasReversed: boolean;
  readonly guidance: GuidanceSnapshot;
  readonly recovery: RecoverySnapshot;
  readonly demo: { readonly active: boolean; readonly fast: boolean };
  readonly tutorial: TutorialSnapshot;
  readonly incident: Incident | null;
  readonly assisted: boolean;
  readonly attemptCompleted: boolean;
  readonly placementIsReady: boolean;
  readonly readyToFinish: boolean;
}

interface BackingSessionOptions {
  readonly scenario: Scenario;
  readonly maneuverPlan: CampsiteManeuverResult;
  readonly config: RigConfig;
  readonly mode: TrainingMode;
  readonly tutorialActive: boolean;
  readonly maximumWheelTurnsPerSecond: number;
  readonly traceSampleIntervalSeconds?: number;
  readonly traceRetentionSeconds?: number;
  readonly traceEvictionSeconds?: number;
}

type BackingSessionEvent =
  | { readonly type: "reversed" }
  | { readonly type: "pull-up" }
  | { readonly type: "contact"; readonly obstacleId?: string }
  | { readonly type: "critical-articulation" }
  | { readonly type: "tutorial-step"; readonly step: number }
  | { readonly type: "tutorial-complete" }
  | { readonly type: "recovery-complete" }
  | { readonly type: "recovery-failed"; readonly message: string }
  | { readonly type: "demo-complete" };

export interface BackingSession {
  dispatch(command: BackingSessionCommand): BackingSessionSnapshot;
  advance(deltaSeconds: number): readonly BackingSessionEvent[];
  getSnapshot(): BackingSessionSnapshot;
}

const INITIAL_CONTROLS: BackingControlState = Object.freeze({
  wheelDeg: 0,
  direction: 0,
  lastDirection: 1,
  fastDriving: false,
  manualFastSelected: false,
  motionBegan: false,
  steeringTargetDeg: null,
});
const DEFAULT_TRACE_SAMPLE_INTERVAL_SECONDS = 0.05;
const DEFAULT_TRACE_RETENTION_SECONDS = 600;
const DEFAULT_TRACE_EVICTION_SECONDS = 60;
const PULL_UP_DISTANCE_M = 0.25;
const MOTION_THRESHOLD_MPS = 0.05;
const BRAKING_ACCELERATION_MPS2 = 3.2;
const DRIVING_ACCELERATION_MPS2 = 1.25;
const STOPPED_SPEED_MPS = 0.002;
const GUIDE_STOPPED_STEERING_TOLERANCE_DEG = 7;
const GUIDE_DISTANCE_TOLERANCE_M = 0.02;
const GUIDE_CREEP_SPEED_FRACTION = 0.7;

const SETUP_TOLERANCE = {
  learn: { positionM: 0.12, truckHeadingRad: 0.018, trailerHeadingRad: 0.018 },
  practice: { positionM: 0.1, truckHeadingRad: 0.015, trailerHeadingRad: 0.015 },
  challenge: { positionM: 0.08, truckHeadingRad: 0.012, trailerHeadingRad: 0.012 },
} as const;

function traceCapacity(retentionSeconds: number, sampleIntervalSeconds: number): number {
  if (
    !Number.isFinite(retentionSeconds) ||
    retentionSeconds <= 0 ||
    !Number.isFinite(sampleIntervalSeconds) ||
    sampleIntervalSeconds <= 0
  ) {
    throw new RangeError("trace duration and sampling interval must be positive");
  }
  return Math.ceil(retentionSeconds / sampleIntervalSeconds) + 1;
}

function withMotion(
  state: BackingControlState,
  direction: DriveDirection,
  fast: boolean,
): BackingControlState {
  if (direction === 0) {
    return state.direction === 0 && !state.fastDriving
      ? state
      : { ...state, direction: 0, fastDriving: false };
  }
  if (state.direction === direction && state.fastDriving === fast && state.motionBegan) {
    return state;
  }
  return {
    ...state,
    direction,
    lastDirection: direction,
    fastDriving: fast,
    motionBegan: true,
  };
}

function moveToward(current: number, target: number, amount: number): number {
  return current < target
    ? Math.min(target, current + amount)
    : Math.max(target, current - amount);
}

function stateTrackingCost(actual: RigState, reference: RigState, config: RigConfig): number {
  const pointError = (
    actualPoint: { readonly x: number; readonly y: number },
    referencePoint: { readonly x: number; readonly y: number },
  ) => Math.hypot(actualPoint.x - referencePoint.x, actualPoint.y - referencePoint.y);
  const frontAxle = (state: RigState) => ({
    x: state.truckRearAxle.x + Math.cos(state.truckHeadingRad) * config.truck.wheelbaseM,
    y: state.truckRearAxle.y + Math.sin(state.truckHeadingRad) * config.truck.wheelbaseM,
  });
  // Compare three physically observable points in metres. This avoids tuned
  // angular weights: a heading error contributes exactly the displacement it
  // creates at the truck front axle and trailer axle for this rig.
  return (
    pointError(actual.truckRearAxle, reference.truckRearAxle) +
    pointError(frontAxle(actual), frontAxle(reference)) +
    pointError(getTrailerPose(actual, config).position, getTrailerPose(reference, config).position)
  ) / 3;
}

export function createBackingSession(options: BackingSessionOptions): BackingSession {
  const { config, scenario } = options;
  const samples = options.maneuverPlan.ok ? options.maneuverPlan.maneuver.samples : [];
  const reversalSampleIndex = options.maneuverPlan.ok
    ? options.maneuverPlan.maneuver.reversalSampleIndex
    : 0;
  const setupState = samples[reversalSampleIndex]?.state ?? scenario.startState;
  const traceSampleIntervalSeconds =
    options.traceSampleIntervalSeconds ?? DEFAULT_TRACE_SAMPLE_INTERVAL_SECONDS;
  const capacity = traceCapacity(
    options.traceRetentionSeconds ?? DEFAULT_TRACE_RETENTION_SECONDS,
    traceSampleIntervalSeconds,
  );
  const evictionCount = traceCapacity(
    options.traceEvictionSeconds ?? DEFAULT_TRACE_EVICTION_SECONDS,
    traceSampleIntervalSeconds,
  );
  const maximumWheelDeg = maximumSteeringWheelAngleDeg(config.steering);
  const cumulativeManeuverDistanceM = samples.map(() => 0);
  for (let index = reversalSampleIndex + 1; index < samples.length; index += 1) {
    const previous = samples[index - 1];
    const sample = samples[index];
    cumulativeManeuverDistanceM[index] =
      cumulativeManeuverDistanceM[index - 1] +
      Math.hypot(
        sample.state.truckRearAxle.x - previous.state.truckRearAxle.x,
        sample.state.truckRearAxle.y - previous.state.truckRearAxle.y,
      );
  }

  let controls = INITIAL_CONTROLS;
  let rigState = scenario.startState;
  let speedMps = 0;
  let elapsedSeconds = 0;
  let lastFrameTimeSeconds = 0;
  let maximumHitchAngleDeg = 0;
  let minimumClearanceM = Number.POSITIVE_INFINITY;
  let collisions = 0;
  let pullUps = 0;
  let hasReversed = false;
  let forwardEpisodeDistanceM = 0;
  let forwardEpisodeCounted = false;
  let maneuverDistanceAfterReversalM = 0;
  let guideSampleIndex = 0;
  let guideRawWheelTargetDeg = 0;
  let guideWheelTargetDeg = 0;
  let guideGear: ManeuverGear | undefined = samples[1]?.gear;
  let guidePhase: ManeuverPhase | undefined = samples[1]?.phase;
  let guideMotionSpeedMps = 0;
  let setupReached = false;
  let mode = options.mode;
  let demoActive = false;
  let demoFast = true;
  let demoPreviousMovingGear: "forward" | "reverse" | null = null;
  let demoSpeedScale = 1;
  let recoveryPlan: RecoveryPlan | null = null;
  let recoverySampleIndex = 0;
  let recoveryFailure: string | null = null;
  let incident: Incident | null = null;
  let assisted = false;
  let attemptCompleted = false;
  let tutorialStep = 0;
  let tutorialComplete = false;
  let tutorialMaximumAngleDeg = 0;
  let tutorialOrigin = { ...scenario.startState.truckRearAxle };
  let frames: readonly AttemptTraceFrame[] = [
    {
      timeSeconds: 0,
      state: scenario.startState,
      steeringWheelDeg: 0,
      direction: 0,
    },
  ];

  const currentRecoveryControlIndex = () => {
    if (!recoveryPlan || recoveryPlan.samples.length === 0) return 0;
    return Math.max(
      0,
      recoveryPlan.samples[
        Math.min(recoveryPlan.samples.length - 1, recoverySampleIndex + 1)
      ]?.controlIndex ?? 0,
    );
  };

  const placementIsReady = () => {
    if (scenario.tutorial) return false;
    const error = computeTrailerPlacementError(rigState, scenario.targetPose, config);
    return (
      trailerInsidePad(rigState, scenario, config) &&
      trailerRearTargetErrorM(rigState, scenario, config) <=
        MAXIMUM_PARKED_POSITION_ERROR_M &&
      Math.abs(radiansToDegrees(error.headingRad)) <=
        MAXIMUM_PARKED_HEADING_ERROR_DEG
    );
  };

  const deriveGuidance = (deltaSeconds: number) => {
    const recoveryControl = recoveryPlan?.controls[
      Math.min(currentRecoveryControlIndex(), Math.max(0, recoveryPlan.controls.length - 1))
    ];
    if (recoveryPlan && recoveryControl) {
      guideSampleIndex = recoverySampleIndex;
      guideRawWheelTargetDeg = recoveryControl.steeringWheelDeg;
      guideGear = recoveryControl.gear;
      guidePhase = undefined;
      guideMotionSpeedMps = recoveryControl.speedMps;
    } else if (samples.length > 0) {
      const tolerance = SETUP_TOLERANCE[scenario.difficulty];
      setupReached =
        Math.hypot(
          rigState.truckRearAxle.x - setupState.truckRearAxle.x,
          rigState.truckRearAxle.y - setupState.truckRearAxle.y,
        ) <= tolerance.positionM &&
        Math.abs(normalizeAngle(rigState.truckHeadingRad - setupState.truckHeadingRad)) <=
          tolerance.truckHeadingRad &&
        Math.abs(normalizeAngle(rigState.trailerHeadingRad - setupState.trailerHeadingRad)) <=
          tolerance.trailerHeadingRad;

      if (!hasReversed && !setupReached) {
        let closestIndex = 0;
        let closestCost = Number.POSITIVE_INFINITY;
        for (let index = 0; index <= reversalSampleIndex; index += 1) {
          const cost = stateTrackingCost(rigState, samples[index].state, config);
          if (cost < closestCost) {
            closestCost = cost;
            closestIndex = index;
          }
        }
        guideSampleIndex = closestIndex;
      } else if (!hasReversed) {
        guideSampleIndex = Math.max(0, reversalSampleIndex - 1);
      } else {
        let distanceIndex = reversalSampleIndex;
        for (let index = reversalSampleIndex + 1; index < samples.length; index += 1) {
          const sampleDistanceM = cumulativeManeuverDistanceM[index];
          if (sampleDistanceM > maneuverDistanceAfterReversalM + GUIDE_DISTANCE_TOLERANCE_M) {
            break;
          }
          const sample = samples[index];
          if (
            sample.gear === "stopped" &&
            Math.abs(controls.wheelDeg - sample.steeringWheelDeg) >
              GUIDE_STOPPED_STEERING_TOLERANCE_DEG
          ) {
            break;
          }
          distanceIndex = index;
        }
        guideSampleIndex = Math.max(guideSampleIndex, distanceIndex);
      }

      const nextIndex = Math.min(samples.length - 1, guideSampleIndex + 1);
      const sample = samples[nextIndex];
      const previous = samples[Math.max(0, nextIndex - 1)];
      const sampleDeltaSeconds = sample.timeSeconds - previous.timeSeconds;
      guideMotionSpeedMps =
        sampleDeltaSeconds > 1e-6
          ? Math.hypot(
              sample.state.truckRearAxle.x - previous.state.truckRearAxle.x,
              sample.state.truckRearAxle.y - previous.state.truckRearAxle.y,
            ) / sampleDeltaSeconds
          : 0;
      guideGear = sample.gear;
      guidePhase = sample.phase;
      guideRawWheelTargetDeg = hasReversed
        ? trackManeuverSteering(rigState, samples, guideSampleIndex, config)
        : sample.steeringWheelDeg;
      if (
        setupReached &&
        !hasReversed &&
        guideGear === "stopped" &&
        Math.abs(controls.wheelDeg - guideRawWheelTargetDeg) < 20
      ) {
        guideGear = "reverse";
      }
    } else {
      setupReached = false;
      guideSampleIndex = 0;
      guideRawWheelTargetDeg = 0;
      guideGear = undefined;
      guidePhase = undefined;
      guideMotionSpeedMps = 0;
    }

    guideWheelTargetDeg = demoActive
      ? moveToward(
          guideWheelTargetDeg,
          guideRawWheelTargetDeg,
          options.maximumWheelTurnsPerSecond * 360 * deltaSeconds,
        )
      : guideRawWheelTargetDeg;
  };

  const getSnapshot = (): BackingSessionSnapshot => {
    const ready = placementIsReady();
    return Object.freeze({
      controls,
      rigState,
      speedMps,
      elapsedSeconds,
      frames,
      maximumHitchAngleDeg,
      minimumClearanceM,
      collisions,
      pullUps,
      hasReversed,
      guidance: Object.freeze({
        rawWheelTargetDeg: guideRawWheelTargetDeg,
        wheelTargetDeg: guideWheelTargetDeg,
        gear: guideGear,
        phase: guidePhase,
        sampleIndex: guideSampleIndex,
        setupReached,
      }),
      recovery: Object.freeze({
        active: recoveryPlan !== null,
        plan: recoveryPlan,
        sampleIndex: recoverySampleIndex,
        controlIndex: currentRecoveryControlIndex(),
        failure: recoveryFailure,
      }),
      demo: Object.freeze({ active: demoActive, fast: demoFast }),
      tutorial: Object.freeze({
        active: options.tutorialActive,
        step: tutorialStep,
        complete: tutorialComplete,
      }),
      incident,
      assisted,
      attemptCompleted,
      placementIsReady: ready,
      readyToFinish: ready && controls.direction === 0,
    });
  };

  const stop = () => {
    controls = withMotion(controls, 0, false);
    speedMps = 0;
  };

  deriveGuidance(0);

  return {
    dispatch(command) {
      if (command.type === "rewind") {
        const frameIndex = clamp(
          Math.floor(command.frameIndex),
          0,
          Math.max(0, frames.length - 1),
        );
        const frame = frames[frameIndex];
        if (frame) {
          frames = frames.slice(0, frameIndex + 1);
          rigState = frame.state;
          elapsedSeconds = frame.timeSeconds;
          lastFrameTimeSeconds = frame.timeSeconds;
          hasReversed = frames.some((saved) => saved.direction === -1);
          controls = {
            ...controls,
            wheelDeg: frame.steeringWheelDeg,
            direction: 0,
            fastDriving: false,
            steeringTargetDeg: null,
          };
          speedMps = 0;
          incident = null;
          recoveryPlan = null;
          recoveryFailure = null;
          recoverySampleIndex = 0;
          demoActive = false;
          assisted = true;
        }
      } else if (command.type === "set-mode") {
        mode = command.mode;
        if (controls.motionBegan) assisted = true;
      } else if (command.type === "mark-assisted") {
        assisted = true;
      } else if (command.type === "start-demo") {
        stop();
        demoActive = true;
        demoFast = command.fast;
        demoPreviousMovingGear = null;
        demoSpeedScale = 1;
        assisted = true;
        incident = null;
      } else if (command.type === "stop-demo") {
        demoActive = false;
        demoPreviousMovingGear = null;
        controls = { ...withMotion(controls, 0, false), steeringTargetDeg: null };
        speedMps = 0;
      } else if (command.type === "guide-recovery") {
        stop();
        assisted = true;
        recoveryFailure = null;
        const targetTrailerPose = getTrailerPose(setupState, config);
        const result = planRecovery(rigState, targetTrailerPose, {
          config,
          obstacles: scenario.obstacles,
          bounds: WORLD,
          maxMilliseconds: 1_500,
          maxNodes: 30_000,
          goalTruckHeadingRad: 0,
          allowUnsafeStartEscape: true,
        });
        if (!result.ok) {
          recoveryPlan = null;
          recoveryFailure = result.message;
          incident = {
            type: incident?.type ?? "collision",
            title: "No safe recovery guide found",
            detail: `${result.message} Rewind to the last safe state or restart the attempt.`,
            obstacleId: incident?.obstacleId,
          };
        } else if (result.controls.length === 0) {
          recoveryPlan = null;
          incident = null;
        } else {
          recoveryPlan = result;
          recoverySampleIndex = 0;
          incident = null;
        }
      } else if (command.type === "complete-attempt") {
        if (!attemptCompleted) {
          attemptCompleted = true;
          stop();
          demoActive = false;
        }
      } else if (command.type === "stop") {
        stop();
      } else if (!demoActive) {
        if (command.type === "set-wheel") {
          const wheelDeg = clamp(command.wheelDeg, -maximumWheelDeg, maximumWheelDeg);
          controls = { ...controls, wheelDeg, steeringTargetDeg: null };
          if (options.tutorialActive && tutorialStep === 0 && Math.abs(wheelDeg) >= 36) {
            tutorialStep = 1;
            tutorialOrigin = { ...rigState.truckRearAxle };
          }
        } else if (command.type === "select-manual-direction") {
          controls =
            controls.direction === command.direction
              ? withMotion(controls, 0, false)
              : withMotion(controls, command.direction, controls.manualFastSelected);
        } else if (command.type === "select-manual-speed") {
          controls = {
            ...controls,
            manualFastSelected: command.fast,
            ...(controls.direction === 0
              ? {}
              : { fastDriving: command.fast }),
          };
        }
      }
      deriveGuidance(0);
      return getSnapshot();
    },

    advance(deltaSeconds) {
      const events: BackingSessionEvent[] = [];
      if (!Number.isFinite(deltaSeconds) || deltaSeconds <= 0) return events;
      deriveGuidance(deltaSeconds);

      if (demoActive) {
        const demoControl = computeGuidedDemoControl({
          currentWheelDeg: controls.wheelDeg,
          targetWheelDeg: guideWheelTargetDeg,
          rawTargetWheelDeg: guideRawWheelTargetDeg,
          gear: guideGear,
          previousMovingGear: demoPreviousMovingGear,
          fastRequested: demoFast,
        });
        demoPreviousMovingGear = demoControl.nextMovingGear;
        demoSpeedScale = demoControl.speedScale;
        controls = {
          ...withMotion(controls, demoControl.driveDirection, demoControl.fastMotion),
          steeringTargetDeg: guideWheelTargetDeg,
        };
      }

      if (controls.steeringTargetDeg !== null) {
        const wheelDeg = moveSteeringWheelToward(
          controls.wheelDeg,
          controls.steeringTargetDeg,
          deltaSeconds,
          options.maximumWheelTurnsPerSecond,
        );
        if (wheelDeg !== controls.wheelDeg) controls = { ...controls, wheelDeg };
      }

      if (incident || attemptCompleted || tutorialComplete) {
        stop();
        return events;
      }

      let baseCreepSpeedMps =
        mode === "guided" || recoveryPlan
          ? coachingCreepSpeedMps(options.maximumWheelTurnsPerSecond)
          : DEFAULT_CREEP_SPEED_MPS;
      const requestedGear =
        controls.direction > 0
          ? "forward"
          : controls.direction < 0
            ? "reverse"
            : "stopped";
      if (
        mode === "guided" &&
        !recoveryPlan &&
        guideGear === requestedGear &&
        guideMotionSpeedMps > 0
      ) {
        const requestedMultiplier = controls.fastDriving ? FAST_SPEED_MULTIPLIER : 1;
        const planSpeedHeadroom = controls.fastDriving
          ? FAST_GUIDE_PLAN_SPEED_HEADROOM
          : GUIDE_CREEP_SPEED_FRACTION;
        baseCreepSpeedMps = Math.min(
          baseCreepSpeedMps,
          (guideMotionSpeedMps * planSpeedHeadroom) / requestedMultiplier,
        );
      }
      const targetSpeedMps =
        controls.direction *
        baseCreepSpeedMps *
        (controls.fastDriving ? FAST_SPEED_MULTIPLIER : 1) *
        (demoActive ? demoSpeedScale : 1);
      const changingDirection =
        targetSpeedMps === 0 || Math.sign(targetSpeedMps) !== Math.sign(speedMps);
      const accelerationMps2 = changingDirection
        ? BRAKING_ACCELERATION_MPS2
        : DRIVING_ACCELERATION_MPS2;
      const maximumSpeedDeltaMps = accelerationMps2 * deltaSeconds;
      speedMps = controls.fastDriving
        ? targetSpeedMps
        : speedMps < targetSpeedMps
          ? Math.min(targetSpeedMps, speedMps + maximumSpeedDeltaMps)
          : Math.max(targetSpeedMps, speedMps - maximumSpeedDeltaMps);
      if (Math.abs(speedMps) <= STOPPED_SPEED_MPS) return events;

      const next = advanceRig(
        rigState,
        { steeringWheelDeg: controls.wheelDeg, speedMps },
        deltaSeconds,
        config,
      );
      const nextCollisions = getRigCollisions(next, scenario.obstacles, config);
      const articulationDeg = Math.abs(radiansToDegrees(getArticulationAngleRad(next)));
      const selfCollision = rigSelfIntersects(next, config);
      if (
        nextCollisions.length > 0 ||
        selfCollision ||
        articulationDeg >= config.articulation.criticalAngleDeg
      ) {
        stop();
        demoActive = false;
        if (nextCollisions.length > 0 || selfCollision) {
          collisions += 1;
          const obstacleId =
            nextCollisions[0]?.obstacleId ??
            (selfCollision ? "truck-and-trailer" : undefined);
          incident = {
            type: "collision",
            title: "Contact—motion paused",
            detail:
              "The rig stopped at the last safe position. Recover away from contact, rewind, or restart.",
            obstacleId,
          };
          events.push({ type: "contact", obstacleId });
        } else {
          incident = {
            type: "jackknife",
            title: "Hitch angle too sharp",
            detail:
              "The rig reached the training limit. A guided recovery can unwind it with real forward and reverse moves.",
          };
          events.push({ type: "critical-articulation" });
        }
        return events;
      }

      const distanceM = Math.hypot(
        next.truckRearAxle.x - rigState.truckRearAxle.x,
        next.truckRearAxle.y - rigState.truckRearAxle.y,
      );
      rigState = next;
      elapsedSeconds += deltaSeconds;
      maximumHitchAngleDeg = Math.max(maximumHitchAngleDeg, articulationDeg);
      minimumClearanceM = Math.min(
        minimumClearanceM,
        getMinimumRigClearanceM(next, scenario.obstacles, config),
      );
      tutorialMaximumAngleDeg = Math.max(tutorialMaximumAngleDeg, articulationDeg);

      if (speedMps < -MOTION_THRESHOLD_MPS) {
        if (!hasReversed) {
          hasReversed = true;
          maneuverDistanceAfterReversalM = 0;
          events.push({ type: "reversed" });
        } else if (!recoveryPlan) {
          maneuverDistanceAfterReversalM += distanceM;
        }
        forwardEpisodeDistanceM = 0;
        forwardEpisodeCounted = false;
      } else if (speedMps > MOTION_THRESHOLD_MPS && hasReversed) {
        if (!recoveryPlan) maneuverDistanceAfterReversalM += distanceM;
        forwardEpisodeDistanceM += distanceM;
        if (!forwardEpisodeCounted && forwardEpisodeDistanceM >= PULL_UP_DISTANCE_M) {
          forwardEpisodeCounted = true;
          pullUps += 1;
          events.push({ type: "pull-up" });
        }
      }

      if (options.tutorialActive) {
        if (
          tutorialStep === 1 &&
          controls.direction === -1 &&
          Math.hypot(
            next.truckRearAxle.x - tutorialOrigin.x,
            next.truckRearAxle.y - tutorialOrigin.y,
          ) >= 0.9
        ) {
          tutorialStep = 2;
          events.push({ type: "tutorial-step", step: 2 });
        } else if (tutorialStep === 2 && articulationDeg >= 9) {
          tutorialStep = 3;
          events.push({ type: "tutorial-step", step: 3 });
        } else if (
          tutorialStep === 3 &&
          tutorialMaximumAngleDeg >= 9 &&
          articulationDeg <= 4
        ) {
          tutorialComplete = true;
          stop();
          events.push({ type: "tutorial-complete" });
        }
      }

      if (recoveryPlan) {
        let closestIndex = recoverySampleIndex;
        let closestCost = Number.POSITIVE_INFINITY;
        for (let index = recoverySampleIndex; index < recoveryPlan.samples.length; index += 1) {
          const cost = stateTrackingCost(next, recoveryPlan.samples[index].state, config);
          if (cost < closestCost) {
            closestCost = cost;
            closestIndex = index;
          }
        }
        if (
          closestIndex > recoverySampleIndex &&
          closestCost < config.truck.bodyWidthM / 2
        ) {
          recoverySampleIndex = closestIndex;
        }
        const placement = computeTrailerPlacementError(
          next,
          recoveryPlan.targetTrailerAxlePose,
          config,
        );
        if (
          placement.distanceM <=
            recoveryPlan.goalTolerance.positionM &&
          Math.abs(placement.headingRad) <=
            recoveryPlan.goalTolerance.headingRad &&
          articulationDeg <=
            radiansToDegrees(recoveryPlan.goalTolerance.finalArticulationRad)
        ) {
          stop();
          recoveryPlan = null;
          recoverySampleIndex = 0;
          events.push({ type: "recovery-complete" });
        }
      }

      if (
        elapsedSeconds - lastFrameTimeSeconds >= traceSampleIntervalSeconds
      ) {
        frames = [
          ...frames,
          {
            timeSeconds: elapsedSeconds,
            state: next,
            steeringWheelDeg: controls.wheelDeg,
            direction: controls.direction,
          },
        ];
        if (frames.length > capacity) frames = frames.slice(evictionCount);
        lastFrameTimeSeconds = elapsedSeconds;
      }

      deriveGuidance(0);
      if (demoActive && placementIsReady()) {
        stop();
        demoActive = false;
        events.push({ type: "demo-complete" });
      }
      return events;
    },

    getSnapshot,
  };
}
