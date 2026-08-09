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

const STEERING_DEADBAND_DEG = 1.5;
const FAST_TRACKING_ERROR_DEG = 24;
const GEAR_TRANSITION_ALIGNMENT_DEG = 2;
const FULL_SPEED_TRACKING_ERROR_DEG = 8;
const MINIMUM_SPEED_TRACKING_ERROR_DEG = 90;
const MINIMUM_MOVING_SPEED_SCALE = 0.25;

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
