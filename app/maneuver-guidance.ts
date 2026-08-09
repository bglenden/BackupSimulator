import {
  advanceRig,
  clamp,
  getArticulationAngleRad,
  getTrailerRearCenterPoint,
  maximumSteeringWheelAngleDeg,
  normalizeAngle,
  type RigConfig,
  type RigState,
} from "./simulator-model";
import type { ManeuverSample } from "./campsite-maneuver";

export function trackManeuverSteering(
  actualState: RigState,
  samples: readonly ManeuverSample[],
  cursorIndex: number,
  config: RigConfig,
): number {
  const nextSample = samples[cursorIndex + 1];
  if (!nextSample || nextSample.gear === "stopped") {
    return nextSample?.steeringWheelDeg ?? 0;
  }
  const direction = nextSample.gear === "forward" ? 1 : -1;
  const horizon: ManeuverSample[] = [];
  let horizonDistanceM = 0;
  const horizonLengthM = config.trailer.hitchToAxleM * 0.2;
  let previous = samples[cursorIndex];
  for (
    let index = cursorIndex + 1;
    index < samples.length && horizonDistanceM < horizonLengthM;
    index += 1
  ) {
    const sample = samples[index];
    if (sample.gear !== nextSample.gear) break;
    const distanceM = Math.hypot(
      sample.state.truckRearAxle.x -
        previous.state.truckRearAxle.x,
      sample.state.truckRearAxle.y -
        previous.state.truckRearAxle.y,
    );
    if (distanceM > 1e-6) {
      horizon.push(sample);
      horizonDistanceM += distanceM;
    }
    previous = sample;
  }
  const target = horizon.at(-1);
  if (!target) return nextSample.steeringWheelDeg;

  const wheelLimitDeg = maximumSteeringWheelAngleDeg(config.steering);
  const predict = (offsetDeg: number) => {
    let predicted = actualState;
    let referencePrevious = samples[cursorIndex];
    for (const sample of horizon) {
      const distanceM = Math.hypot(
        sample.state.truckRearAxle.x -
          referencePrevious.state.truckRearAxle.x,
        sample.state.truckRearAxle.y -
          referencePrevious.state.truckRearAxle.y,
      );
      predicted = advanceRig(
        predicted,
        {
          steeringWheelDeg: clamp(
            sample.steeringWheelDeg + offsetDeg,
            -wheelLimitDeg,
            wheelLimitDeg,
          ),
          speedMps: direction,
        },
        distanceM,
        config,
        Math.min(0.02, distanceM),
      );
      referencePrevious = sample;
    }
    return predicted;
  };
  const errorVector = (predicted: RigState) => {
    const rear = getTrailerRearCenterPoint(predicted, config);
    const dx = rear.x - target.trailerRearCenter.x;
    const dy = rear.y - target.trailerRearCenter.y;
    const heading = target.state.trailerHeadingRad;
    const lateralM = -Math.sin(heading) * dx + Math.cos(heading) * dy;
    return [
      lateralM / config.trailer.hitchToAxleM,
      normalizeAngle(
        predicted.trailerHeadingRad - target.state.trailerHeadingRad,
      ),
      normalizeAngle(
        getArticulationAngleRad(predicted) -
          getArticulationAngleRad(target.state),
      ),
    ];
  };
  const nominalError = errorVector(predict(0));
  // One degree at the road wheels is a geometry-derived finite-difference
  // probe. It measures the local sensitivity of this exact rig rather than
  // choosing among a tuned set of steering-wheel offsets.
  const probeDeg = config.steering.steeringRatio;
  const positiveError = errorVector(predict(probeDeg));
  const negativeError = errorVector(predict(-probeDeg));
  const sensitivity = positiveError.map(
    (value, index) =>
      (value - negativeError[index]) / (2 * probeDeg),
  );
  const sensitivityNorm = sensitivity.reduce(
    (sum, value) => sum + value * value,
    0,
  );
  if (sensitivityNorm <= Number.EPSILON) {
    return nextSample.steeringWheelDeg;
  }
  const correctionDeg =
    -nominalError.reduce(
      (sum, value, index) => sum + value * sensitivity[index],
      0,
    ) / sensitivityNorm;
  const correctionLimitDeg = wheelLimitDeg * 0.25;
  return clamp(
    nextSample.steeringWheelDeg +
      clamp(
        correctionDeg,
        -correctionLimitDeg,
        correctionLimitDeg,
      ),
    -wheelLimitDeg,
    wheelLimitDeg,
  );
}
