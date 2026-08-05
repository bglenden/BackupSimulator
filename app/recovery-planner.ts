/**
 * Bounded, synchronous motion planning for recovery guides and canonical ghosts.
 *
 * This is deliberately a small Hybrid-A*-style planner rather than a general
 * robotics stack. Continuous rig states are advanced through the simulator's
 * real kinematics, while a quantized trailer-pose/articulation key bounds the
 * search. Every accepted motion primitive is checked for collisions and unsafe
 * articulation at short intervals.
 *
 * The module has no Node dependencies and is safe to call from a click handler.
 * Callers should still surface a useful failure state: the time and node budgets
 * are hard limits, not promises that every physically possible route is found.
 */

import {
  DEFAULT_PHYSICS_STEP_SECONDS,
  DEFAULT_RIG_CONFIG,
  computeTrailerPlacementError,
  degreesToRadians,
  getArticulationAngleRad,
  getRigCollisions,
  getTrailerPose,
  makeTrajectorySample,
  maximumSteeringWheelAngleDeg,
  normalizeAngle,
  rigSelfIntersects,
  stepRig,
  type Obstacle,
  type Pose,
  type RigConfig,
  type RigState,
  type TrajectorySample,
} from "./simulator-model";

export type PlannerGear = "forward" | "reverse";

export interface PlannerBounds {
  readonly minX: number;
  readonly maxX: number;
  readonly minY: number;
  readonly maxY: number;
}

export interface RecoveryPlannerOptions {
  readonly config?: RigConfig;
  readonly obstacles?: readonly Obstacle[];
  /** Maximum number of continuous states admitted to the search frontier. */
  readonly maxNodes?: number;
  /** Hard synchronous wall-clock budget. Defaults to 200 ms. */
  readonly maxMilliseconds?: number;
  /** Injectable monotonic clock for deterministic tests. */
  readonly clock?: () => number;
  readonly bounds?: PlannerBounds;
  /** Automatic world-space margin when explicit bounds are not provided. */
  readonly searchMarginM?: number;
  readonly speedMps?: number;
  readonly primitiveDistanceM?: number;
  readonly collisionCheckDistanceM?: number;
  readonly steeringFractions?: readonly number[];
  readonly positionToleranceM?: number;
  readonly headingToleranceRad?: number;
  readonly finalArticulationToleranceRad?: number;
  /** Optional extra constraint, useful for a canonical setup checkpoint. */
  readonly goalTruckHeadingRad?: number;
  readonly goalTruckHeadingToleranceRad?: number;
  /**
   * Permit a touching or deeply articulated starting state to move directly
   * toward safety. A safe path is never allowed to enter either condition.
   */
  readonly allowUnsafeStartEscape?: boolean;
}

export interface PlannerPathSample extends TrajectorySample {
  readonly gear: PlannerGear | "stopped";
  readonly steeringWheelDeg: number;
  readonly controlIndex: number;
}

export interface PlannerControlStep {
  readonly gear: PlannerGear;
  readonly speedMps: number;
  readonly steeringWheelDeg: number;
  readonly durationSeconds: number;
  readonly distanceM: number;
  readonly startSampleIndex: number;
  readonly endSampleIndex: number;
}

export interface PlannerGoalTolerance {
  readonly positionM: number;
  readonly headingRad: number;
  readonly finalArticulationRad: number;
  readonly truckHeadingRad?: number;
  readonly truckHeadingToleranceRad?: number;
}

export interface PlannerStats {
  readonly expandedNodes: number;
  readonly generatedNodes: number;
  readonly elapsedMilliseconds: number;
  readonly closestTrailerDistanceM: number;
  readonly gearChanges: number;
}

export interface RecoveryPlan {
  readonly ok: true;
  readonly targetTrailerAxlePose: Pose;
  readonly goalTolerance: PlannerGoalTolerance;
  readonly controls: readonly PlannerControlStep[];
  readonly samples: readonly PlannerPathSample[];
  readonly endState: RigState;
  readonly stats: PlannerStats;
}

export type PlannerFailureReason =
  | "invalid-start"
  | "unsafe-start"
  | "node-cap"
  | "time-cap"
  | "no-path"
  | "validation-failed";

export interface PlannerFailure {
  readonly ok: false;
  readonly reason: PlannerFailureReason;
  readonly message: string;
  readonly stats: PlannerStats;
}

export type RecoveryPlanResult = RecoveryPlan | PlannerFailure;

export interface PlanValidation {
  readonly valid: boolean;
  readonly reason?: string;
  readonly controlIndex?: number;
  readonly endState: RigState;
}

export interface CanonicalGhostSuccess {
  readonly ok: true;
  readonly ghost: RecoveryPlan;
  /** Index of the sample at which the setup checkpoint was reached. */
  readonly setupSampleIndex: number;
  readonly validation: PlanValidation;
}

export interface CanonicalGhostFailure {
  readonly ok: false;
  readonly stage: "setup" | "backing" | "validation";
  readonly failure: PlannerFailure;
}

export type CanonicalGhostResult =
  | CanonicalGhostSuccess
  | CanonicalGhostFailure;

interface ResolvedOptions {
  readonly config: RigConfig;
  readonly obstacles: readonly Obstacle[];
  readonly maxNodes: number;
  readonly maxMilliseconds: number;
  readonly clock: () => number;
  readonly bounds: PlannerBounds;
  readonly speedMps: number;
  readonly primitiveDistanceM: number;
  readonly collisionCheckDistanceM: number;
  readonly steeringFractions: readonly number[];
  readonly positionToleranceM: number;
  readonly headingToleranceRad: number;
  readonly finalArticulationToleranceRad: number;
  readonly goalTruckHeadingRad?: number;
  readonly goalTruckHeadingToleranceRad: number;
  readonly allowUnsafeStartEscape: boolean;
}

interface PrimitiveControl {
  readonly gear: PlannerGear;
  readonly steeringWheelDeg: number;
  readonly durationSeconds: number;
}

interface SearchNode {
  readonly state: RigState;
  readonly gCost: number;
  readonly fCost: number;
  readonly depth: number;
  readonly parent?: SearchNode;
  readonly control?: PrimitiveControl;
  readonly lastGear?: PlannerGear;
  readonly lastSteeringWheelDeg: number;
}

interface SearchCounters {
  expandedNodes: number;
  generatedNodes: number;
  closestTrailerDistanceM: number;
}

type PrimitiveResult =
  | { readonly status: "ok"; readonly state: RigState }
  | { readonly status: "blocked" }
  | { readonly status: "time-cap" };

const DEFAULT_MAX_NODES = 18_000;
const DEFAULT_MAX_MILLISECONDS = 200;
const DEFAULT_SPEED_MPS = 0.8;
const DEFAULT_PRIMITIVE_DISTANCE_M = 0.72;
const DEFAULT_COLLISION_CHECK_DISTANCE_M = 0.12;
const DEFAULT_STEERING_FRACTIONS = Object.freeze([-1, -0.5, 0, 0.5, 1]);
const DEFAULT_POSITION_TOLERANCE_M = 0.48;
const DEFAULT_HEADING_TOLERANCE_RAD = degreesToRadians(8);
const DEFAULT_FINAL_ARTICULATION_RAD = degreesToRadians(32);
const DEFAULT_GOAL_TRUCK_HEADING_TOLERANCE_RAD = degreesToRadians(12);
// Must remain no larger than the shortest near-goal primitive (currently
// 0.3744 m), otherwise a useful straight step can alias its parent cell while
// a gratuitous steering detour escapes through an angle bin.
const POSITION_GRID_M = 0.36;
const HEADING_GRID_RAD = degreesToRadians(10);
const ARTICULATION_GRID_RAD = degreesToRadians(9);
const COST_EPSILON = 1e-8;

class MinHeap<T> {
  private readonly values: T[] = [];

  public constructor(private readonly score: (value: T) => number) {}

  public get size(): number {
    return this.values.length;
  }

  public push(value: T): void {
    const values = this.values;
    values.push(value);
    let index = values.length - 1;
    while (index > 0) {
      const parent = Math.floor((index - 1) / 2);
      if (this.score(values[parent]) <= this.score(values[index])) break;
      [values[parent], values[index]] = [values[index], values[parent]];
      index = parent;
    }
  }

  public pop(): T | undefined {
    const values = this.values;
    const first = values[0];
    const last = values.pop();
    if (values.length > 0 && last !== undefined) {
      values[0] = last;
      let index = 0;
      while (true) {
        const left = index * 2 + 1;
        const right = left + 1;
        let smallest = index;
        if (
          left < values.length &&
          this.score(values[left]) < this.score(values[smallest])
        ) {
          smallest = left;
        }
        if (
          right < values.length &&
          this.score(values[right]) < this.score(values[smallest])
        ) {
          smallest = right;
        }
        if (smallest === index) break;
        [values[index], values[smallest]] = [values[smallest], values[index]];
        index = smallest;
      }
    }
    return first;
  }
}

function isFiniteState(state: RigState): boolean {
  return (
    Number.isFinite(state.truckRearAxle.x) &&
    Number.isFinite(state.truckRearAxle.y) &&
    Number.isFinite(state.truckHeadingRad) &&
    Number.isFinite(state.trailerHeadingRad)
  );
}

function validatePositive(name: string, value: number): number {
  if (!Number.isFinite(value) || value <= 0) {
    throw new RangeError(`${name} must be a finite positive number`);
  }
  return value;
}

function automaticBounds(
  start: RigState,
  target: Pose,
  config: RigConfig,
  marginM: number,
): PlannerBounds {
  const startTrailer = getTrailerPose(start, config).position;
  const points = [start.truckRearAxle, startTrailer, target.position];
  return {
    minX: Math.min(...points.map((point) => point.x)) - marginM,
    maxX: Math.max(...points.map((point) => point.x)) + marginM,
    minY: Math.min(...points.map((point) => point.y)) - marginM,
    maxY: Math.max(...points.map((point) => point.y)) + marginM,
  };
}

function resolveOptions(
  start: RigState,
  target: Pose,
  options: RecoveryPlannerOptions,
): ResolvedOptions {
  const config = options.config ?? DEFAULT_RIG_CONFIG;
  const searchMarginM = validatePositive(
    "searchMarginM",
    options.searchMarginM ?? 14,
  );
  const bounds =
    options.bounds ?? automaticBounds(start, target, config, searchMarginM);
  if (
    !Number.isFinite(bounds.minX) ||
    !Number.isFinite(bounds.maxX) ||
    !Number.isFinite(bounds.minY) ||
    !Number.isFinite(bounds.maxY) ||
    bounds.minX >= bounds.maxX ||
    bounds.minY >= bounds.maxY
  ) {
    throw new RangeError("bounds must be finite and non-empty");
  }

  const steeringFractions =
    options.steeringFractions ?? DEFAULT_STEERING_FRACTIONS;
  if (
    steeringFractions.length === 0 ||
    steeringFractions.some(
      (fraction) => !Number.isFinite(fraction) || fraction < -1 || fraction > 1,
    )
  ) {
    throw new RangeError("steeringFractions must contain values in [-1, 1]");
  }

  return {
    config,
    obstacles: options.obstacles ?? [],
    maxNodes: Math.floor(validatePositive("maxNodes", options.maxNodes ?? DEFAULT_MAX_NODES)),
    maxMilliseconds: validatePositive(
      "maxMilliseconds",
      options.maxMilliseconds ?? DEFAULT_MAX_MILLISECONDS,
    ),
    clock: options.clock ?? Date.now,
    bounds,
    speedMps: validatePositive("speedMps", options.speedMps ?? DEFAULT_SPEED_MPS),
    primitiveDistanceM: validatePositive(
      "primitiveDistanceM",
      options.primitiveDistanceM ?? DEFAULT_PRIMITIVE_DISTANCE_M,
    ),
    collisionCheckDistanceM: validatePositive(
      "collisionCheckDistanceM",
      options.collisionCheckDistanceM ?? DEFAULT_COLLISION_CHECK_DISTANCE_M,
    ),
    steeringFractions: [...new Set(steeringFractions)],
    positionToleranceM: validatePositive(
      "positionToleranceM",
      options.positionToleranceM ?? DEFAULT_POSITION_TOLERANCE_M,
    ),
    headingToleranceRad: validatePositive(
      "headingToleranceRad",
      options.headingToleranceRad ?? DEFAULT_HEADING_TOLERANCE_RAD,
    ),
    finalArticulationToleranceRad: validatePositive(
      "finalArticulationToleranceRad",
      options.finalArticulationToleranceRad ?? DEFAULT_FINAL_ARTICULATION_RAD,
    ),
    goalTruckHeadingRad: options.goalTruckHeadingRad,
    goalTruckHeadingToleranceRad: validatePositive(
      "goalTruckHeadingToleranceRad",
      options.goalTruckHeadingToleranceRad ??
        DEFAULT_GOAL_TRUCK_HEADING_TOLERANCE_RAD,
    ),
    allowUnsafeStartEscape: options.allowUnsafeStartEscape ?? true,
  };
}

function withinBounds(
  state: RigState,
  bounds: PlannerBounds,
  config: RigConfig,
): boolean {
  const trailerAxle = getTrailerPose(state, config).position;
  return [state.truckRearAxle, trailerAxle].every(
    (point) =>
      point.x >= bounds.minX &&
      point.x <= bounds.maxX &&
      point.y >= bounds.minY &&
      point.y <= bounds.maxY,
  );
}

function hasUnsafeGeometry(state: RigState, config: RigConfig): boolean {
  const absoluteArticulation = Math.abs(getArticulationAngleRad(state));
  if (
    absoluteArticulation >=
    degreesToRadians(config.articulation.criticalAngleDeg)
  ) {
    return true;
  }
  // The two bodies cannot self-intersect while nearly aligned. Avoid building
  // both polygons on the overwhelmingly common safe, low-angle search states.
  return (
    absoluteArticulation >=
      degreesToRadians(config.articulation.warningAngleDeg) &&
    rigSelfIntersects(state, config)
  );
}

function hasObstacleCollision(
  state: RigState,
  options: ResolvedOptions,
): boolean {
  return (
    options.obstacles.length > 0 &&
    getRigCollisions(state, options.obstacles, options.config).length > 0
  );
}

function isSafeState(state: RigState, options: ResolvedOptions): boolean {
  return (
    !hasUnsafeGeometry(state, options.config) &&
    !hasObstacleCollision(state, options)
  );
}

function goalReached(
  state: RigState,
  target: Pose,
  options: ResolvedOptions,
): boolean {
  if (!isSafeState(state, options)) return false;
  const error = computeTrailerPlacementError(state, target, options.config);
  if (
    error.distanceM > options.positionToleranceM ||
    Math.abs(error.headingRad) > options.headingToleranceRad ||
    Math.abs(getArticulationAngleRad(state)) >
      options.finalArticulationToleranceRad
  ) {
    return false;
  }
  return (
    options.goalTruckHeadingRad === undefined ||
    Math.abs(
      normalizeAngle(state.truckHeadingRad - options.goalTruckHeadingRad),
    ) <= options.goalTruckHeadingToleranceRad
  );
}

function heuristicCost(
  state: RigState,
  target: Pose,
  options: ResolvedOptions,
): number {
  const error = computeTrailerPlacementError(state, target, options.config);
  const trailerScale = Math.max(2, options.config.trailer.hitchToAxleM * 0.85);
  let heuristic =
    error.distanceM + Math.abs(error.headingRad) * trailerScale * 1.35;
  if (options.goalTruckHeadingRad !== undefined) {
    heuristic +=
      Math.abs(
        normalizeAngle(state.truckHeadingRad - options.goalTruckHeadingRad),
      ) * options.config.truck.wheelbaseM * 0.65;
  }
  return heuristic;
}

function quantizedKey(
  state: RigState,
  lastGear: PlannerGear | undefined,
  config: RigConfig,
): string {
  const trailer = getTrailerPose(state, config);
  const articulation = getArticulationAngleRad(state);
  return [
    Math.round(trailer.position.x / POSITION_GRID_M),
    Math.round(trailer.position.y / POSITION_GRID_M),
    Math.round(normalizeAngle(trailer.headingRad) / HEADING_GRID_RAD),
    Math.round(articulation / ARTICULATION_GRID_RAD),
    lastGear === "forward" ? "f" : lastGear === "reverse" ? "r" : "s",
  ].join(":");
}

function primitiveDuration(
  state: RigState,
  target: Pose,
  options: ResolvedOptions,
): number {
  const distance = computeTrailerPlacementError(
    state,
    target,
    options.config,
  ).distanceM;
  const distanceM =
    distance < options.primitiveDistanceM * 2.2
      ? Math.max(0.3, options.primitiveDistanceM * 0.52)
      : options.primitiveDistanceM;
  return distanceM / options.speedMps;
}

function simulatePrimitive(
  initialState: RigState,
  control: PrimitiveControl,
  options: ResolvedOptions,
  deadline: number,
): PrimitiveResult {
  const signedSpeed =
    control.gear === "forward" ? options.speedMps : -options.speedMps;
  const distanceM = options.speedMps * control.durationSeconds;
  const substeps = Math.max(
    1,
    Math.ceil(distanceM / options.collisionCheckDistanceM),
  );
  const deltaSeconds = control.durationSeconds / substeps;
  const startsUnsafe = hasUnsafeGeometry(initialState, options.config);
  let previousArticulation = Math.abs(getArticulationAngleRad(initialState));
  let current = initialState;

  for (let index = 0; index < substeps; index += 1) {
    if (options.clock() >= deadline) return { status: "time-cap" };
    current = stepRig(
      current,
      { steeringWheelDeg: control.steeringWheelDeg, speedMps: signedSpeed },
      deltaSeconds,
      options.config,
    );
    if (!isFiniteState(current) || !withinBounds(current, options.bounds, options.config)) {
      return { status: "blocked" };
    }
    if (hasObstacleCollision(current, options)) return { status: "blocked" };

    const articulation = Math.abs(getArticulationAngleRad(current));
    if (hasUnsafeGeometry(current, options.config)) {
      if (
        !options.allowUnsafeStartEscape ||
        !startsUnsafe ||
        articulation > previousArticulation + degreesToRadians(0.05)
      ) {
        return { status: "blocked" };
      }
    } else if (startsUnsafe) {
      // Once an escape primitive reaches safe geometry it may not re-enter.
      previousArticulation = articulation;
    }
    previousArticulation = articulation;
  }

  if (
    startsUnsafe &&
    hasUnsafeGeometry(current, options.config) &&
    previousArticulation >=
      Math.abs(getArticulationAngleRad(initialState)) - degreesToRadians(0.25)
  ) {
    return { status: "blocked" };
  }
  return { status: "ok", state: current };
}

function gearOrder(lastGear: PlannerGear | undefined): readonly PlannerGear[] {
  if (lastGear === "forward") return ["forward", "reverse"];
  if (lastGear === "reverse") return ["reverse", "forward"];
  return ["reverse", "forward"];
}

function steeringOrder(fractions: readonly number[]): number[] {
  return [...fractions].sort((a, b) => Math.abs(a) - Math.abs(b));
}

function transitionCost(
  node: SearchNode,
  control: PrimitiveControl,
  state: RigState,
  options: ResolvedOptions,
): number {
  const distanceM = control.durationSeconds * options.speedMps;
  const maximumWheel = maximumSteeringWheelAngleDeg(options.config.steering);
  const gearChange =
    node.lastGear !== undefined && node.lastGear !== control.gear ? 1.15 : 0;
  const steeringChange =
    (Math.abs(control.steeringWheelDeg - node.lastSteeringWheelDeg) /
      maximumWheel) *
    0.22;
  const articulationFraction = Math.min(
    1,
    Math.abs(getArticulationAngleRad(state)) /
      degreesToRadians(options.config.articulation.criticalAngleDeg),
  );
  return (
    distanceM +
    gearChange +
    steeringChange +
    articulationFraction * articulationFraction * 0.28
  );
}

function failureMessage(reason: PlannerFailureReason): string {
  switch (reason) {
    case "invalid-start":
      return "The current rig state is not finite.";
    case "unsafe-start":
      return "The current rig state is in contact or beyond the safe articulation limit.";
    case "node-cap":
      return "No guide was found before the bounded search reached its node limit.";
    case "time-cap":
      return "No guide was found within the interactive planning time limit.";
    case "validation-failed":
      return "A candidate guide was found but failed its final safety validation.";
    case "no-path":
    default:
      return "No collision-free recovery guide was found in the available space.";
  }
}

function countGearChanges(controls: readonly PlannerControlStep[]): number {
  let changes = 0;
  for (let index = 1; index < controls.length; index += 1) {
    if (controls[index - 1].gear !== controls[index].gear) changes += 1;
  }
  return changes;
}

function makeStats(
  counters: SearchCounters,
  elapsedMilliseconds: number,
  controls: readonly PlannerControlStep[] = [],
): PlannerStats {
  return {
    expandedNodes: counters.expandedNodes,
    generatedNodes: counters.generatedNodes,
    elapsedMilliseconds: Math.max(0, elapsedMilliseconds),
    closestTrailerDistanceM: counters.closestTrailerDistanceM,
    gearChanges: countGearChanges(controls),
  };
}

function makeFailure(
  reason: PlannerFailureReason,
  counters: SearchCounters,
  startedAt: number,
  clock: () => number,
): PlannerFailure {
  return {
    ok: false,
    reason,
    message: failureMessage(reason),
    stats: makeStats(counters, clock() - startedAt),
  };
}

function controlsFromGoal(goal: SearchNode): PrimitiveControl[] {
  const controls: PrimitiveControl[] = [];
  let current: SearchNode | undefined = goal;
  while (current?.parent !== undefined && current.control !== undefined) {
    controls.push(current.control);
    current = current.parent;
  }
  controls.reverse();
  return controls;
}

function materializePath(
  initialState: RigState,
  primitiveControls: readonly PrimitiveControl[],
  options: ResolvedOptions,
): {
  readonly controls: PlannerControlStep[];
  readonly samples: PlannerPathSample[];
  readonly endState: RigState;
} {
  const samples: PlannerPathSample[] = [
    {
      ...makeTrajectorySample(0, initialState, options.config),
      gear: "stopped",
      steeringWheelDeg: 0,
      controlIndex: -1,
    },
  ];
  const controls: PlannerControlStep[] = [];
  let elapsedSeconds = 0;
  let state = initialState;

  for (const primitive of primitiveControls) {
    const signedSpeed =
      primitive.gear === "forward" ? options.speedMps : -options.speedMps;
    const distanceM = options.speedMps * primitive.durationSeconds;
    const substeps = Math.max(
      1,
      Math.ceil(distanceM / options.collisionCheckDistanceM),
    );
    const deltaSeconds = primitive.durationSeconds / substeps;
    const startSampleIndex = samples.length - 1;
    const previous = controls.at(-1);
    const canMerge =
      previous !== undefined &&
      previous.gear === primitive.gear &&
      Math.abs(previous.steeringWheelDeg - primitive.steeringWheelDeg) <
        COST_EPSILON;
    const controlIndex = canMerge ? controls.length - 1 : controls.length;

    for (let step = 0; step < substeps; step += 1) {
      state = stepRig(
        state,
        { steeringWheelDeg: primitive.steeringWheelDeg, speedMps: signedSpeed },
        deltaSeconds,
        options.config,
      );
      elapsedSeconds += deltaSeconds;
      samples.push({
        ...makeTrajectorySample(elapsedSeconds, state, options.config),
        gear: primitive.gear,
        steeringWheelDeg: primitive.steeringWheelDeg,
        controlIndex,
      });
    }

    if (canMerge && previous !== undefined) {
      controls[controls.length - 1] = {
        ...previous,
        durationSeconds: previous.durationSeconds + primitive.durationSeconds,
        distanceM: previous.distanceM + distanceM,
        endSampleIndex: samples.length - 1,
      };
    } else {
      controls.push({
        gear: primitive.gear,
        speedMps: signedSpeed,
        steeringWheelDeg: primitive.steeringWheelDeg,
        durationSeconds: primitive.durationSeconds,
        distanceM,
        startSampleIndex,
        endSampleIndex: samples.length - 1,
      });
    }
  }

  return { controls, samples, endState: state };
}

/**
 * Plans a bounded forward/reverse recovery to a target trailer-axle pose.
 * The target constrains the trailer; an optional truck-heading constraint can
 * be supplied for setup checkpoints.
 */
export function planRecovery(
  startState: RigState,
  targetTrailerAxlePose: Pose,
  plannerOptions: RecoveryPlannerOptions = {},
): RecoveryPlanResult {
  const clock = plannerOptions.clock ?? Date.now;
  const startedAt = clock();
  const counters: SearchCounters = {
    expandedNodes: 0,
    generatedNodes: 0,
    closestTrailerDistanceM: Number.POSITIVE_INFINITY,
  };
  if (
    !isFiniteState(startState) ||
    !Number.isFinite(targetTrailerAxlePose.position.x) ||
    !Number.isFinite(targetTrailerAxlePose.position.y) ||
    !Number.isFinite(targetTrailerAxlePose.headingRad)
  ) {
    return makeFailure("invalid-start", counters, startedAt, clock);
  }

  const options = resolveOptions(startState, targetTrailerAxlePose, plannerOptions);
  const deadline = startedAt + options.maxMilliseconds;
  const startsUnsafe =
    hasUnsafeGeometry(startState, options.config) ||
    hasObstacleCollision(startState, options);
  if (startsUnsafe && !options.allowUnsafeStartEscape) {
    return makeFailure("unsafe-start", counters, startedAt, clock);
  }

  const initialDistance = computeTrailerPlacementError(
    startState,
    targetTrailerAxlePose,
    options.config,
  ).distanceM;
  counters.closestTrailerDistanceM = initialDistance;
  const initial: SearchNode = {
    state: startState,
    gCost: 0,
    fCost: heuristicCost(startState, targetTrailerAxlePose, options),
    depth: 0,
    lastSteeringWheelDeg: 0,
  };
  counters.generatedNodes = 1;

  if (goalReached(startState, targetTrailerAxlePose, options)) {
    const path = materializePath(startState, [], options);
    return {
      ok: true,
      targetTrailerAxlePose,
      goalTolerance: {
        positionM: options.positionToleranceM,
        headingRad: options.headingToleranceRad,
        finalArticulationRad: options.finalArticulationToleranceRad,
        truckHeadingRad: options.goalTruckHeadingRad,
        truckHeadingToleranceRad:
          options.goalTruckHeadingRad === undefined
            ? undefined
            : options.goalTruckHeadingToleranceRad,
      },
      ...path,
      stats: makeStats(counters, options.clock() - startedAt, path.controls),
    };
  }

  const frontier = new MinHeap<SearchNode>((node) => node.fCost);
  frontier.push(initial);
  const bestCost = new Map<string, number>();
  bestCost.set(quantizedKey(startState, undefined, options.config), 0);
  const maximumSteeringWheelDeg = maximumSteeringWheelAngleDeg(
    options.config.steering,
  );
  const steeringFractions = steeringOrder(options.steeringFractions);

  while (frontier.size > 0) {
    if (options.clock() >= deadline) {
      return makeFailure("time-cap", counters, startedAt, options.clock);
    }
    const node = frontier.pop();
    if (node === undefined) break;
    counters.expandedNodes += 1;

    const durationSeconds = primitiveDuration(
      node.state,
      targetTrailerAxlePose,
      options,
    );
    for (const gear of gearOrder(node.lastGear)) {
      for (const fraction of steeringFractions) {
        if (options.clock() >= deadline) {
          return makeFailure("time-cap", counters, startedAt, options.clock);
        }
        const control: PrimitiveControl = {
          gear,
          steeringWheelDeg: maximumSteeringWheelDeg * fraction,
          durationSeconds,
        };
        const primitive = simulatePrimitive(
          node.state,
          control,
          options,
          deadline,
        );
        if (primitive.status === "time-cap") {
          return makeFailure("time-cap", counters, startedAt, options.clock);
        }
        if (primitive.status === "blocked") continue;

        const transition = transitionCost(
          node,
          control,
          primitive.state,
          options,
        );
        const gCost = node.gCost + transition;
        const reachesGoal = goalReached(
          primitive.state,
          targetTrailerAxlePose,
          options,
        );
        // Goal states must be considered before lattice de-duplication: a
        // coarse position cell can legitimately contain both a just-missed
        // state and one inside the tighter placement tolerance.
        if (reachesGoal) {
          if (counters.generatedNodes >= options.maxNodes) {
            return makeFailure("node-cap", counters, startedAt, options.clock);
          }
          const successor: SearchNode = {
            state: primitive.state,
            gCost,
            fCost: gCost,
            depth: node.depth + 1,
            parent: node,
            control,
            lastGear: gear,
            lastSteeringWheelDeg: control.steeringWheelDeg,
          };
          counters.generatedNodes += 1;
          counters.closestTrailerDistanceM = Math.min(
            counters.closestTrailerDistanceM,
            computeTrailerPlacementError(
              primitive.state,
              targetTrailerAxlePose,
              options.config,
            ).distanceM,
          );
          const path = materializePath(
            startState,
            controlsFromGoal(successor),
            options,
          );
          const candidate: RecoveryPlan = {
            ok: true,
            targetTrailerAxlePose,
            goalTolerance: {
              positionM: options.positionToleranceM,
              headingRad: options.headingToleranceRad,
              finalArticulationRad: options.finalArticulationToleranceRad,
              truckHeadingRad: options.goalTruckHeadingRad,
              truckHeadingToleranceRad:
                options.goalTruckHeadingRad === undefined
                  ? undefined
                  : options.goalTruckHeadingToleranceRad,
            },
            ...path,
            stats: makeStats(
              counters,
              options.clock() - startedAt,
              path.controls,
            ),
          };
          if (
            !validateRecoveryPlan(candidate, plannerOptions).valid
          ) {
            continue;
          }
          return candidate;
        }
        const key = quantizedKey(primitive.state, gear, options.config);
        const knownCost = bestCost.get(key);
        if (knownCost !== undefined && knownCost <= gCost + COST_EPSILON) {
          continue;
        }
        if (counters.generatedNodes >= options.maxNodes) {
          return makeFailure("node-cap", counters, startedAt, options.clock);
        }

        const trailerDistance = computeTrailerPlacementError(
          primitive.state,
          targetTrailerAxlePose,
          options.config,
        ).distanceM;
        counters.closestTrailerDistanceM = Math.min(
          counters.closestTrailerDistanceM,
          trailerDistance,
        );
        const successor: SearchNode = {
          state: primitive.state,
          gCost,
          // A modest weighted heuristic is much more useful under a click-sized
          // budget than insisting on optimality.
          fCost:
            gCost +
            heuristicCost(primitive.state, targetTrailerAxlePose, options) * 1.65,
          depth: node.depth + 1,
          parent: node,
          control,
          lastGear: gear,
          lastSteeringWheelDeg: control.steeringWheelDeg,
        };
        bestCost.set(key, gCost);
        counters.generatedNodes += 1;

        frontier.push(successor);
      }
    }
  }

  return makeFailure("no-path", counters, startedAt, options.clock);
}

/** Replays a plan at collision-check resolution and checks its final goal. */
export function validateRecoveryPlan(
  plan: RecoveryPlan,
  plannerOptions: RecoveryPlannerOptions = {},
): PlanValidation {
  const initialState = plan.samples[0]?.state;
  if (initialState === undefined || !isFiniteState(initialState)) {
    return {
      valid: false,
      reason: "The guide has no valid starting sample.",
      endState: plan.endState,
    };
  }
  const options = resolveOptions(
    initialState,
    plan.targetTrailerAxlePose,
    {
      ...plannerOptions,
      positionToleranceM: plan.goalTolerance.positionM,
      headingToleranceRad: plan.goalTolerance.headingRad,
      finalArticulationToleranceRad:
        plan.goalTolerance.finalArticulationRad,
      goalTruckHeadingRad: plan.goalTolerance.truckHeadingRad,
      goalTruckHeadingToleranceRad:
        plan.goalTolerance.truckHeadingToleranceRad,
    },
  );
  const fineValidationOptions: ResolvedOptions = {
    ...options,
    collisionCheckDistanceM: Math.min(
      options.collisionCheckDistanceM,
      options.speedMps * DEFAULT_PHYSICS_STEP_SECONDS,
    ),
  };
  let state = initialState;

  for (let index = 0; index < plan.controls.length; index += 1) {
    const control = plan.controls[index];
    if (
      !Number.isFinite(control.durationSeconds) ||
      control.durationSeconds <= 0 ||
      !Number.isFinite(control.steeringWheelDeg) ||
      control.gear !== (control.speedMps > 0 ? "forward" : "reverse")
    ) {
      return {
        valid: false,
        reason: "The guide contains an invalid control step.",
        controlIndex: index,
        endState: state,
      };
    }
    const primitive = simulatePrimitive(
      state,
      {
        gear: control.gear,
        steeringWheelDeg: control.steeringWheelDeg,
        durationSeconds: control.durationSeconds,
      },
      fineValidationOptions,
      Number.POSITIVE_INFINITY,
    );
    if (primitive.status !== "ok") {
      return {
        valid: false,
        reason: "The guide enters an obstacle or unsafe articulation.",
        controlIndex: index,
        endState: state,
      };
    }
    state = primitive.state;
  }

  if (!goalReached(state, plan.targetTrailerAxlePose, options)) {
    return {
      valid: false,
      reason: "The guide does not finish inside the requested target tolerance.",
      endState: state,
    };
  }
  return { valid: true, endState: state };
}

function shiftedSamples(
  samples: readonly PlannerPathSample[],
  timeOffset: number,
  controlOffset: number,
): PlannerPathSample[] {
  return samples.map((sample) => ({
    ...sample,
    timeSeconds: sample.timeSeconds + timeOffset,
    controlIndex:
      sample.controlIndex < 0 ? sample.controlIndex : sample.controlIndex + controlOffset,
  }));
}

/**
 * Builds a canonical ghost in two bounded legs: start to an explicit aligned
 * setup state, then setup to the campsite's trailer target. The returned path
 * is revalidated as one continuous, non-teleporting guide.
 */
export function buildCanonicalGhost(
  startState: RigState,
  setupState: RigState,
  targetTrailerAxlePose: Pose,
  plannerOptions: RecoveryPlannerOptions = {},
): CanonicalGhostResult {
  const config = plannerOptions.config ?? DEFAULT_RIG_CONFIG;
  const totalNodes = Math.max(2, plannerOptions.maxNodes ?? DEFAULT_MAX_NODES);
  const totalMilliseconds = Math.max(
    2,
    plannerOptions.maxMilliseconds ?? DEFAULT_MAX_MILLISECONDS,
  );
  const setupTarget = getTrailerPose(setupState, config);
  const setupResult = planRecovery(startState, setupTarget, {
    ...plannerOptions,
    maxNodes: Math.max(1, Math.floor(totalNodes * 0.4)),
    maxMilliseconds: Math.max(1, totalMilliseconds * 0.4),
    goalTruckHeadingRad: setupState.truckHeadingRad,
    goalTruckHeadingToleranceRad:
      plannerOptions.goalTruckHeadingToleranceRad ??
      DEFAULT_GOAL_TRUCK_HEADING_TOLERANCE_RAD,
  });
  if (!setupResult.ok) {
    return { ok: false, stage: "setup", failure: setupResult };
  }

  const backingResult = planRecovery(
    setupResult.endState,
    targetTrailerAxlePose,
    {
      ...plannerOptions,
      maxNodes: Math.max(1, totalNodes - Math.floor(totalNodes * 0.4)),
      maxMilliseconds: Math.max(1, totalMilliseconds * 0.6),
    },
  );
  if (!backingResult.ok) {
    return { ok: false, stage: "backing", failure: backingResult };
  }

  const setupSampleIndex = setupResult.samples.length - 1;
  const secondSamples = shiftedSamples(
    backingResult.samples.slice(1),
    setupResult.samples.at(-1)?.timeSeconds ?? 0,
    setupResult.controls.length,
  );
  const controls: PlannerControlStep[] = [
    ...setupResult.controls,
    ...backingResult.controls.map((control) => ({
      ...control,
      startSampleIndex: control.startSampleIndex + setupSampleIndex,
      endSampleIndex: control.endSampleIndex + setupSampleIndex,
    })),
  ];
  const samples = [...setupResult.samples, ...secondSamples];
  const counters: SearchCounters = {
    expandedNodes:
      setupResult.stats.expandedNodes + backingResult.stats.expandedNodes,
    generatedNodes:
      setupResult.stats.generatedNodes + backingResult.stats.generatedNodes,
    closestTrailerDistanceM: backingResult.stats.closestTrailerDistanceM,
  };
  const ghost: RecoveryPlan = {
    ok: true,
    targetTrailerAxlePose,
    goalTolerance: backingResult.goalTolerance,
    controls,
    samples,
    endState: backingResult.endState,
    stats: makeStats(
      counters,
      setupResult.stats.elapsedMilliseconds +
        backingResult.stats.elapsedMilliseconds,
      controls,
    ),
  };
  const validation = validateRecoveryPlan(ghost, plannerOptions);
  if (!validation.valid) {
    const failure: PlannerFailure = {
      ok: false,
      reason: "validation-failed",
      message: validation.reason ?? failureMessage("validation-failed"),
      stats: ghost.stats,
    };
    return { ok: false, stage: "validation", failure };
  }
  return { ok: true, ghost, setupSampleIndex, validation };
}
