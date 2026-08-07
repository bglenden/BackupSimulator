export type GuidedDemoGear = "forward" | "reverse" | "stopped";
export type GuidedDemoMovingGear = Exclude<
  GuidedDemoGear,
  "stopped"
>;

export interface GuidedDemoControlInput {
  currentWheelDeg: number;
  targetWheelDeg: number;
  rawTargetWheelDeg: number;
  gear: GuidedDemoGear | undefined;
  previousMovingGear: GuidedDemoMovingGear | null;
  fastRequested: boolean;
}

export interface GuidedDemoControl {
  steeringDirection: -1 | 0 | 1;
  driveDirection: -1 | 0 | 1;
  fastMotion: boolean;
  speedScale: number;
  nextMovingGear: GuidedDemoMovingGear | null;
  waitingForGearTransition: boolean;
}

export interface GuidedDemoSteeringTargetInput {
  plannedWheelDeg: number;
  reactiveWheelDeg: number;
  demoActive: boolean;
}

export interface GuidedDemoSteeringTargetState {
  filteredCorrectionDeg: number;
  appliedCorrectionDeg: number;
}

export interface GuidedDemoSteeringTarget {
  targetWheelDeg: number;
  state: GuidedDemoSteeringTargetState;
}

const STEERING_DEADBAND_DEG = 1.5;
const FAST_TRACKING_ERROR_DEG = 24;
const GEAR_TRANSITION_ALIGNMENT_DEG = 2;
const FULL_SPEED_TRACKING_ERROR_DEG = 8;
const MINIMUM_SPEED_TRACKING_ERROR_DEG = 90;
const MINIMUM_MOVING_SPEED_SCALE = 0.25;
const REACTIVE_CORRECTION_LIMIT_DEG = 90;
const REACTIVE_CORRECTION_FILTER_WEIGHT = 0.3;
const REACTIVE_CORRECTION_HYSTERESIS_DEG = 15;
const REACTIVE_CORRECTION_STEP_DEG = 10;

export function computeGuidedDemoControl(
  input: GuidedDemoControlInput,
): GuidedDemoControl {
  const steeringErrorDeg =
    input.targetWheelDeg - input.currentWheelDeg;
  const targetLagDeg =
    input.rawTargetWheelDeg - input.targetWheelDeg;
  const steeringDirection =
    Math.abs(steeringErrorDeg) <= STEERING_DEADBAND_DEG
      ? 0
      : steeringErrorDeg > 0
        ? 1
        : -1;
  const requestedMovingGear =
    input.gear === "forward" || input.gear === "reverse"
      ? input.gear
      : null;
  const changingGear =
    requestedMovingGear !== null &&
    input.previousMovingGear !== null &&
    requestedMovingGear !== input.previousMovingGear;
  const transitionSetpointReached =
    Math.abs(input.rawTargetWheelDeg - input.currentWheelDeg) <=
      GEAR_TRANSITION_ALIGNMENT_DEG &&
    Math.abs(targetLagDeg) <= GEAR_TRANSITION_ALIGNMENT_DEG;
  const waitingForGearTransition =
    changingGear && !transitionSetpointReached;
  const driveDirection: -1 | 0 | 1 =
    requestedMovingGear === null || waitingForGearTransition
      ? 0
      : requestedMovingGear === "forward"
        ? 1
        : -1;
  const nextMovingGear =
    requestedMovingGear !== null && !waitingForGearTransition
      ? requestedMovingGear
      : input.previousMovingGear;
  const fastMotion =
    driveDirection !== 0 &&
    input.fastRequested &&
    Math.abs(steeringErrorDeg) <= FAST_TRACKING_ERROR_DEG &&
    Math.abs(targetLagDeg) <= FAST_TRACKING_ERROR_DEG;
  const maximumTrackingErrorDeg = Math.max(
    Math.abs(steeringErrorDeg),
    Math.abs(targetLagDeg),
  );
  const unboundedSpeedScale =
    1 -
    ((maximumTrackingErrorDeg -
      FULL_SPEED_TRACKING_ERROR_DEG) /
      (MINIMUM_SPEED_TRACKING_ERROR_DEG -
        FULL_SPEED_TRACKING_ERROR_DEG)) *
      (1 - MINIMUM_MOVING_SPEED_SCALE);
  const speedScale =
    driveDirection === 0
      ? 0
      : Math.max(
          MINIMUM_MOVING_SPEED_SCALE,
          Math.min(1, unboundedSpeedScale),
        );

  return {
    steeringDirection,
    driveDirection,
    fastMotion,
    speedScale,
    nextMovingGear,
    waitingForGearTransition,
  };
}

export function computeGuidedDemoSteeringTarget(
  input: GuidedDemoSteeringTargetInput,
  previousState: GuidedDemoSteeringTargetState,
): GuidedDemoSteeringTarget {
  if (!input.demoActive) {
    return {
      targetWheelDeg: input.reactiveWheelDeg,
      state: previousState,
    };
  }

  const requestedCorrectionDeg = Math.max(
    -REACTIVE_CORRECTION_LIMIT_DEG,
    Math.min(
      REACTIVE_CORRECTION_LIMIT_DEG,
      input.reactiveWheelDeg - input.plannedWheelDeg,
    ),
  );
  const filteredCorrectionDeg =
    previousState.filteredCorrectionDeg +
    (requestedCorrectionDeg -
      previousState.filteredCorrectionDeg) *
      REACTIVE_CORRECTION_FILTER_WEIGHT;
  const correctionDifferenceDeg =
    filteredCorrectionDeg -
    previousState.appliedCorrectionDeg;
  const appliedCorrectionDeg =
    Math.abs(correctionDifferenceDeg) <=
    REACTIVE_CORRECTION_HYSTERESIS_DEG
      ? previousState.appliedCorrectionDeg
      : previousState.appliedCorrectionDeg +
        Math.max(
          -REACTIVE_CORRECTION_STEP_DEG,
          Math.min(
            REACTIVE_CORRECTION_STEP_DEG,
            correctionDifferenceDeg,
          ),
        );

  return {
    targetWheelDeg:
      input.plannedWheelDeg + appliedCorrectionDeg,
    state: {
      filteredCorrectionDeg,
      appliedCorrectionDeg,
    },
  };
}
