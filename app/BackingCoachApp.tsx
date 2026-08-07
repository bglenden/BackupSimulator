"use client";

/* High-frequency simulation state intentionally lives in refs; React state is
 * published at a lower cadence for rendering and accessibility. */
/* eslint-disable react-hooks/refs, react-hooks/set-state-in-effect */

import {
  useCallback,
  useEffect,
  useLayoutEffect,
  useMemo,
  useRef,
  useState,
} from "react";
import {
  COACHING_GUIDE_SAMPLE_INTERVAL_SECONDS,
  DEFAULT_CREEP_SPEED_MPS,
  DEFAULT_MAX_STEERING_WHEEL_TURNS_PER_SECOND,
  DEFAULT_RIG_CONFIG,
  advanceRig,
  buildCampsiteBackingGuide,
  clamp,
  coachingCreepSpeedMps,
  computeTrailerPlacementError,
  createRigState,
  degreesToRadians,
  getArticulationAngleRad,
  getHitchPoint,
  getMinimumRigClearanceM,
  getRigBodyPolygons,
  getRigCollisions,
  getTrailerAxlePoint,
  getTrailerPose,
  getTrailerRearCenterPoint,
  inchesToMetres,
  localPointToWorld,
  maximumSteeringWheelAngleDeg,
  normalizeAngle,
  radiansToDegrees,
  rigSelfIntersects,
  simulateFutureTrajectory,
  steeringWheelDegToRoadWheelRad,
  transformPolygon,
} from "./simulator-model";
import { planRecovery } from "./recovery-planner";
import type { RecoveryPlan } from "./recovery-planner";
import {
  planCampsiteManeuver,
  type ManeuverGear,
  type ManeuverSample,
} from "./campsite-maneuver";
import {
  projectBoundsForView,
  projectPointForView,
} from "./simulator-view";
import type {
  Obstacle,
  Point,
  Pose,
  RigConfig,
  RigState,
} from "./simulator-model";
import {
  computeGuidedDemoControl,
  computeGuidedDemoSteeringTarget,
} from "./guided-demo-controller";

type Difficulty = "learn" | "practice" | "challenge";
type TrainingMode = "guided" | "unassisted";
type BackingSide = "driver" | "passenger";
type RigSelection = "gx550" | "f150" | "custom";
type Panel = "welcome" | "rig" | "history" | "results" | "tutorialDone";

interface Rect {
  x: number;
  y: number;
  width: number;
  height: number;
}

interface Scenario {
  difficulty: Difficulty;
  side: BackingSide;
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

interface GhostPath {
  setup: Point[];
  setupStates: readonly RigState[];
  setupSteeringWheelDeg: readonly number[];
  backing: Point[];
  backingStates: readonly RigState[];
  backingSteeringWheelDeg: readonly number[];
  setupState: RigState;
  maneuverSamples: readonly ManeuverSample[];
  reversalSampleIndex: number;
  plannerFailure?: string;
}

interface AttemptFrame {
  timeSeconds: number;
  state: RigState;
  steeringWheelDeg: number;
  direction: -1 | 0 | 1;
}

interface AttemptSummary {
  id: string;
  createdAt: string;
  difficulty: Difficulty;
  side: BackingSide;
  mode: TrainingMode;
  rigName: string;
  success: boolean;
  assisted: boolean;
  score: number;
  alignmentDeg: number;
  positionErrorM: number;
  minimumClearanceM: number | null;
  maximumHitchAngleDeg: number;
  pullUps: number;
  collisions: number;
  elapsedSeconds: number;
}

interface Incident {
  type: "collision" | "jackknife";
  title: string;
  detail: string;
  obstacleId?: string;
}

interface RigForm {
  name: string;
  wheelbaseIn: number;
  truckLengthIn: number;
  rearOverhangIn: number;
  rearAxleToHitchIn: number;
  truckWidthIn: number;
  trailerHitchToAxleIn: number;
  trailerLengthIn: number;
  trailerBodyFrontIn: number;
  trailerBodyWidthIn: number;
  trailerWidthIn: number;
  steeringRatio: number;
  roadWheelLockDeg: number;
}

interface SavedSettings {
  settingsVersion: number;
  difficulty: Difficulty;
  side: BackingSide;
  mode: TrainingMode;
  ghostOn: boolean;
  predictionOn: boolean;
  cuesOn: boolean;
  soundOn: boolean;
  maxSteeringWheelTurnsPerSecond: number;
  rigSelection: RigSelection;
  customRig: RigForm;
}

const SETTINGS_KEY = "backing-coach-settings-v1";
const SETTINGS_VERSION = 3;
const HISTORY_KEY = "backing-coach-history-v1";
const WELCOME_KEY = "backing-coach-welcome-v1";
const WORLD = { minX: 0, maxX: 44, minY: -2.5, maxY: 30.5 };
const SIMULATOR_CAMERA = { ...WORLD, minX: 2 };
const TARGET_REAR_CLEARANCE_M = 0.75;
const MAXIMUM_PARKED_POSITION_ERROR_M = 0.25;
const MAXIMUM_PARKED_HEADING_ERROR_DEG = 8;
const SIMULATOR_VIEW = "backing" as const;
const MAX_HISTORY = 20;
const FAST_SPEED_MULTIPLIER = 2.8;
const FAST_GUIDE_PLAN_SPEED_HEADROOM = 1.8;
const GUIDED_DEMO_STEERING_DEADBAND_DEG = 1.5;

const DEFAULT_RIG_FORM: RigForm = {
  name: "My custom rig",
  wheelbaseIn: 145,
  truckLengthIn: 231.9,
  rearOverhangIn: 49.1,
  rearAxleToHitchIn: 60,
  truckWidthIn: 79.9,
  trailerHitchToAxleIn: 120,
  trailerLengthIn: 166,
  trailerBodyFrontIn: 90,
  trailerBodyWidthIn: 66,
  trailerWidthIn: 89,
  steeringRatio: 17,
  roadWheelLockDeg: 32,
};

const RIG_PRESET_FORMS: Record<Exclude<RigSelection, "custom">, RigForm> = {
  gx550: {
    ...DEFAULT_RIG_FORM,
    name: "2026 Lexus GX 550 + 2021 Expedition 2.0",
    wheelbaseIn: 112.2,
    truckLengthIn: 197.05,
    rearOverhangIn: 47.05,
    rearAxleToHitchIn: 51.7,
    truckWidthIn: 77.95,
    steeringRatio: 17.65,
    roadWheelLockDeg: 32.63,
  },
  f150: {
    ...DEFAULT_RIG_FORM,
    name: "2017 F-150 + 2021 Expedition 2.0",
  },
};

const DIFFICULTY_LABELS: Record<Difficulty, string> = {
  learn: "Learn",
  practice: "Practice",
  challenge: "Challenge",
};

const SIDE_LABELS: Record<BackingSide, string> = {
  driver: "Driver side",
  passenger: "Passenger side",
};

function finiteNumber(
  value: unknown,
  fallback: number,
  minimum: number,
  maximum: number,
): number {
  return typeof value === "number" && Number.isFinite(value)
    ? clamp(value, minimum, maximum)
    : fallback;
}

function sanitizeRigForm(value: Partial<RigForm> | null | undefined): RigForm {
  const wheelbaseIn = finiteNumber(
    value?.wheelbaseIn,
    DEFAULT_RIG_FORM.wheelbaseIn,
    60,
    240,
  );
  const rearOverhangIn = finiteNumber(
    value?.rearOverhangIn,
    DEFAULT_RIG_FORM.rearOverhangIn,
    12,
    120,
  );
  const trailerHitchToAxleIn = finiteNumber(
    value?.trailerHitchToAxleIn,
    DEFAULT_RIG_FORM.trailerHitchToAxleIn,
    36,
    240,
  );
  return {
    name:
      typeof value?.name === "string" && value.name.trim()
        ? value.name.trim().slice(0, 48)
        : DEFAULT_RIG_FORM.name,
    wheelbaseIn,
    truckLengthIn: Math.max(
      wheelbaseIn + rearOverhangIn,
      finiteNumber(
        value?.truckLengthIn,
        DEFAULT_RIG_FORM.truckLengthIn,
        120,
        360,
      ),
    ),
    rearOverhangIn,
    rearAxleToHitchIn: finiteNumber(
      value?.rearAxleToHitchIn,
      DEFAULT_RIG_FORM.rearAxleToHitchIn,
      12,
      120,
    ),
    truckWidthIn: finiteNumber(
      value?.truckWidthIn,
      DEFAULT_RIG_FORM.truckWidthIn,
      48,
      120,
    ),
    trailerHitchToAxleIn,
    trailerLengthIn: Math.max(
      trailerHitchToAxleIn + 12,
      finiteNumber(
        value?.trailerLengthIn,
        DEFAULT_RIG_FORM.trailerLengthIn,
        60,
        300,
      ),
    ),
    trailerBodyFrontIn: finiteNumber(
      value?.trailerBodyFrontIn,
      DEFAULT_RIG_FORM.trailerBodyFrontIn,
      12,
      Math.max(12, trailerHitchToAxleIn - 4),
    ),
    trailerBodyWidthIn: finiteNumber(
      value?.trailerBodyWidthIn,
      DEFAULT_RIG_FORM.trailerBodyWidthIn,
      48,
      96,
    ),
    trailerWidthIn: finiteNumber(
      value?.trailerWidthIn,
      DEFAULT_RIG_FORM.trailerWidthIn,
      48,
      120,
    ),
    steeringRatio: finiteNumber(
      value?.steeringRatio,
      DEFAULT_RIG_FORM.steeringRatio,
      8,
      30,
    ),
    roadWheelLockDeg: finiteNumber(
      value?.roadWheelLockDeg,
      DEFAULT_RIG_FORM.roadWheelLockDeg,
      15,
      45,
    ),
  };
}

function sanitizeSettings(value: unknown): SavedSettings | null {
  if (!value || typeof value !== "object") return null;
  const candidate = value as Partial<SavedSettings> & {
    useCustomRig?: boolean;
  };
  const rigSelection: RigSelection = ["gx550", "f150", "custom"].includes(
    candidate.rigSelection ?? "",
  )
    ? (candidate.rigSelection as RigSelection)
    : candidate.useCustomRig
      ? "custom"
      : "gx550";
  return {
    settingsVersion: SETTINGS_VERSION,
    difficulty: ["learn", "practice", "challenge"].includes(
      candidate.difficulty ?? "",
    )
      ? (candidate.difficulty as Difficulty)
      : "learn",
    side: ["driver", "passenger"].includes(candidate.side ?? "")
      ? (candidate.side as BackingSide)
      : "driver",
    mode: ["guided", "unassisted"].includes(candidate.mode ?? "")
      ? (candidate.mode as TrainingMode)
      : "guided",
    ghostOn:
      typeof candidate.ghostOn === "boolean" ? candidate.ghostOn : true,
    predictionOn:
      typeof candidate.predictionOn === "boolean"
        ? candidate.predictionOn
        : true,
    cuesOn: typeof candidate.cuesOn === "boolean" ? candidate.cuesOn : true,
    soundOn:
      typeof candidate.soundOn === "boolean" ? candidate.soundOn : false,
    maxSteeringWheelTurnsPerSecond:
      candidate.settingsVersion !== SETTINGS_VERSION &&
      candidate.maxSteeringWheelTurnsPerSecond === 0.5
        ? DEFAULT_MAX_STEERING_WHEEL_TURNS_PER_SECOND
        : finiteNumber(
            candidate.maxSteeringWheelTurnsPerSecond,
            DEFAULT_MAX_STEERING_WHEEL_TURNS_PER_SECOND,
            0.1,
            2,
          ),
    rigSelection,
    customRig: sanitizeRigForm(candidate.customRig),
  };
}

function sanitizeHistory(value: unknown): AttemptSummary[] {
  if (!Array.isArray(value)) return [];
  return value
    .filter(
      (item): item is AttemptSummary =>
        Boolean(
          item &&
            typeof item === "object" &&
            typeof item.id === "string" &&
            typeof item.createdAt === "string" &&
            typeof item.score === "number" &&
            typeof item.alignmentDeg === "number" &&
            typeof item.pullUps === "number",
        ),
    )
    .slice(0, MAX_HISTORY);
}

function formatInches(metres: number | null): string {
  if (metres === null || !Number.isFinite(metres)) return "—";
  const totalInches = Math.max(0, Math.round(metres / 0.0254));
  const feet = Math.floor(totalInches / 12);
  const inches = totalInches % 12;
  return feet > 0 ? `${feet}′ ${inches}″` : `${inches}″`;
}

function formatTime(seconds: number): string {
  const whole = Math.max(0, Math.round(seconds));
  return `${Math.floor(whole / 60)}:${String(whole % 60).padStart(2, "0")}`;
}

function safeParse<T>(value: string | null, fallback: T): T {
  if (!value) return fallback;
  try {
    return JSON.parse(value) as T;
  } catch {
    return fallback;
  }
}

function makeRigConfig(
  selection: RigSelection,
  customForm: RigForm,
): RigConfig {
  const form =
    selection === "custom"
      ? sanitizeRigForm(customForm)
      : RIG_PRESET_FORMS[selection];
  const frontDistanceIn = Math.max(
    form.wheelbaseIn,
    form.truckLengthIn - form.rearOverhangIn,
  );
  const trailerRearIn = Math.max(
    12,
    form.trailerLengthIn - form.trailerHitchToAxleIn,
  );
  return {
    truck: {
      wheelbaseM: inchesToMetres(form.wheelbaseIn),
      rearAxleToHitchM: inchesToMetres(form.rearAxleToHitchIn),
      rearAxleToFrontBumperM: inchesToMetres(frontDistanceIn),
      rearAxleToRearBumperM: inchesToMetres(form.rearOverhangIn),
      bodyWidthM: inchesToMetres(form.truckWidthIn),
    },
    trailer: {
      hitchToAxleM: inchesToMetres(form.trailerHitchToAxleIn),
      axleToBodyFrontM: inchesToMetres(
        Math.min(form.trailerBodyFrontIn, form.trailerHitchToAxleIn - 4),
      ),
      axleToBodyRearM: inchesToMetres(trailerRearIn),
      bodyWidthM: inchesToMetres(
        Math.min(form.trailerBodyWidthIn, form.trailerWidthIn),
      ),
      overallWidthM: inchesToMetres(form.trailerWidthIn),
      wheelEnvelopeLengthM: inchesToMetres(38),
      tongueRailWidthM: inchesToMetres(4),
    },
    steering: {
      steeringRatio: form.steeringRatio,
      maxRoadWheelAngleDeg: form.roadWheelLockDeg,
    },
    articulation: DEFAULT_RIG_CONFIG.articulation,
  };
}

function makeScenario(
  difficulty: Difficulty,
  side: BackingSide,
  tutorial: boolean,
  config: RigConfig,
): Scenario {
  const sideSign: 1 | -1 = side === "driver" ? 1 : -1;
  const roadCenterY = 14;
  const geometry = {
    learn: { road: 7.4, padWidth: 5.3, padLength: 12.5, treeRadius: 0.34 },
    practice: { road: 7.4, padWidth: 4.4, padLength: 12.5, treeRadius: 0.46 },
    challenge: { road: 7.4, padWidth: 3.72, padLength: 12.5, treeRadius: 0.56 },
  }[difficulty];
  const padCenterX = 23.5;
  const entranceY = roadCenterY + sideSign * (geometry.road / 2);
  const farY = entranceY + sideSign * geometry.padLength;
  const pad: Rect = {
    x: padCenterX - geometry.padWidth / 2,
    y: Math.min(entranceY, farY),
    width: geometry.padWidth,
    height: Math.abs(farY - entranceY),
  };
  const targetY =
    farY -
    sideSign *
      (TARGET_REAR_CLEARANCE_M + config.trailer.axleToBodyRearM);
  const targetPose: Pose = {
    position: { x: padCenterX, y: targetY },
    headingRad: -sideSign * Math.PI * 0.5,
  };
  const roadMinimumY = roadCenterY - geometry.road / 2;
  const roadMaximumY = roadCenterY + geometry.road / 2;
  const padMinimumX = pad.x;
  const padMaximumX = pad.x + pad.width;
  const drivableArea: readonly Point[] =
    sideSign === -1
      ? [
          { x: WORLD.minX, y: roadMinimumY },
          { x: padMinimumX, y: roadMinimumY },
          { x: padMinimumX, y: pad.y },
          { x: padMaximumX, y: pad.y },
          { x: padMaximumX, y: roadMinimumY },
          { x: WORLD.maxX, y: roadMinimumY },
          { x: WORLD.maxX, y: roadMaximumY },
          { x: WORLD.minX, y: roadMaximumY },
        ]
      : [
          { x: WORLD.minX, y: roadMinimumY },
          { x: WORLD.maxX, y: roadMinimumY },
          { x: WORLD.maxX, y: roadMaximumY },
          { x: padMaximumX, y: roadMaximumY },
          { x: padMaximumX, y: pad.y + pad.height },
          { x: padMinimumX, y: pad.y + pad.height },
          { x: padMinimumX, y: roadMaximumY },
          { x: WORLD.minX, y: roadMaximumY },
        ];
  const obstacles: Obstacle[] = tutorial
    ? []
    : [
        {
          id: "entry-tree-west",
          kind: "circle",
          center: {
            x:
              pad.x -
              (difficulty === "challenge"
                ? 1
                : difficulty === "practice"
                  ? 0.7
                  : 0.62),
            y: entranceY + sideSign * 0.85,
          },
          radiusM: geometry.treeRadius,
        },
        {
          id: "entry-tree-east",
          kind: "circle",
          center: {
            x:
              pad.x +
              pad.width +
              (difficulty === "challenge"
                ? 1
                : difficulty === "practice"
                  ? 0.7
                  : 0.62),
            y: entranceY + sideSign * 0.85,
          },
          radiusM: geometry.treeRadius,
        },
        {
          id: "utility-post",
          kind: "circle",
          center: {
            x: pad.x + pad.width + 0.48,
            y: farY - sideSign * 1.15,
          },
          radiusM: difficulty === "learn" ? 0.2 : 0.29,
        },
      ];

  return {
    difficulty,
    side,
    sideSign,
    roadCenterY,
    roadWidthM: tutorial ? 11 : geometry.road,
    pad,
    targetPose,
    drivableArea,
    setupRearAxle: { x: 31, y: roadCenterY },
    startState: createRigState(
      { x: tutorial ? 15 : 10, y: roadCenterY },
      0,
      0,
    ),
    obstacles,
    tutorial,
  };
}

function makeGhostPath(
  scenario: Scenario,
  config: RigConfig,
  maxSteeringWheelTurnsPerSecond: number,
  replannedFrom?: RigState | null,
): GhostPath {
  if (replannedFrom) {
    const backingGuide = buildCampsiteBackingGuide(
      replannedFrom,
      scenario.sideSign,
      config,
      { maxSteeringWheelTurnsPerSecond },
    );
    return {
      setup: [],
      setupStates: [replannedFrom],
      setupSteeringWheelDeg: [0],
      backing: [...backingGuide.rearPath],
      backingStates: backingGuide.states,
      backingSteeringWheelDeg:
        backingGuide.steeringWheelDeg,
      setupState: replannedFrom,
      maneuverSamples: [],
      reversalSampleIndex: 0,
    };
  }
  {
    const planned = planCampsiteManeuver({
      startState: scenario.startState,
      side: scenario.side,
      targetTrailerPose: scenario.targetPose,
      approachRoadWidthM: scenario.roadWidthM,
      drivableArea: scenario.drivableArea,
      obstacles: scenario.obstacles,
      config,
      maxSteeringWheelTurnsPerSecond,
    });
    if (planned.ok) {
      const { maneuver } = planned;
      const setupSamples = maneuver.samples.slice(
        0,
        maneuver.reversalSampleIndex + 1,
      );
      const maneuverSamples = maneuver.samples.slice(
        maneuver.reversalSampleIndex,
      );
      return {
        setup: setupSamples.map((sample) => sample.trailerRearCenter),
        setupStates: setupSamples.map((sample) => sample.state),
        setupSteeringWheelDeg: setupSamples.map(
          (sample) => sample.steeringWheelDeg,
        ),
        backing: maneuverSamples.map(
          (sample) => sample.trailerRearCenter,
        ),
        backingStates: maneuverSamples.map((sample) => sample.state),
        backingSteeringWheelDeg: maneuverSamples.map(
          (sample) => sample.steeringWheelDeg,
        ),
        setupState:
          maneuver.samples[maneuver.reversalSampleIndex].state,
        maneuverSamples: maneuver.samples,
        reversalSampleIndex: maneuver.reversalSampleIndex,
      };
    }
    return {
      setup: [],
      setupStates: [scenario.startState],
      setupSteeringWheelDeg: [0],
      backing: [],
      backingStates: [],
      backingSteeringWheelDeg: [],
      setupState: scenario.startState,
      maneuverSamples: [],
      reversalSampleIndex: 0,
      plannerFailure: planned.message,
    };
  }
}

function trailerInsidePad(
  state: RigState,
  scenario: Scenario,
  config: RigConfig,
): boolean {
  const bodies = getRigBodyPolygons(state, config);
  const tolerance = 0.06;
  return [
    bodies.trailer,
    bodies.trailerWheels,
    ...bodies.trailerTongue,
  ].every((polygon) =>
    polygon.every(
      (point) =>
        point.x >= scenario.pad.x - tolerance &&
        point.x <= scenario.pad.x + scenario.pad.width + tolerance &&
        point.y >= scenario.pad.y - tolerance &&
        point.y <= scenario.pad.y + scenario.pad.height + tolerance,
    ),
  );
}

function trailerRearTargetErrorM(
  state: RigState,
  scenario: Scenario,
  config: RigConfig,
): number {
  const actualRear = getTrailerRearCenterPoint(state, config);
  const targetRear = localPointToWorld(
    { x: -config.trailer.axleToBodyRearM, y: 0 },
    scenario.targetPose,
  );
  return Math.hypot(
    actualRear.x - targetRear.x,
    actualRear.y - targetRear.y,
  );
}

function trailerRearClearanceM(
  state: RigState,
  scenario: Scenario,
  config: RigConfig,
): number {
  const trailerRear = getTrailerRearCenterPoint(state, config);
  const padFarY =
    scenario.sideSign === 1
      ? scenario.pad.y + scenario.pad.height
      : scenario.pad.y;
  return scenario.sideSign * (padFarY - trailerRear.y);
}

function scoreAttempt(
  state: RigState,
  scenario: Scenario,
  config: RigConfig,
  metrics: {
    minimumClearanceM: number;
    maximumHitchAngleDeg: number;
    pullUps: number;
    collisions: number;
  },
): {
  success: boolean;
  score: number;
  alignmentDeg: number;
  positionErrorM: number;
} {
  const error = computeTrailerPlacementError(state, scenario.targetPose, config);
  const rearTargetErrorM = trailerRearTargetErrorM(state, scenario, config);
  const alignmentDeg = Math.abs(radiansToDegrees(error.headingRad));
  const inside = trailerInsidePad(state, scenario, config);
  const success =
    inside &&
    rearTargetErrorM <= MAXIMUM_PARKED_POSITION_ERROR_M &&
    alignmentDeg <= MAXIMUM_PARKED_HEADING_ERROR_DEG;
  const clearancePenalty =
    Number.isFinite(metrics.minimumClearanceM) &&
    metrics.minimumClearanceM < 0.45
      ? (0.45 - metrics.minimumClearanceM) * 22
      : 0;
  const raw =
    100 -
    alignmentDeg * 1.5 -
    rearTargetErrorM * 11 -
    metrics.pullUps * 2 -
    metrics.collisions * 14 -
    Math.max(0, metrics.maximumHitchAngleDeg - 30) * 0.45 -
    clearancePenalty;
  return {
    success,
    score: Math.round(clamp(success ? raw : Math.min(raw, 69), 0, 100)),
    alignmentDeg,
    positionErrorM: rearTargetErrorM,
  };
}

function correctedManeuverSteeringTarget(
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
  let previous = samples[cursorIndex];
  for (
    let index = cursorIndex + 1;
    index < samples.length && horizonDistanceM < 0.7;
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
  let bestOffsetDeg = 0;
  let bestScore = Number.POSITIVE_INFINITY;
  for (const offsetDeg of [-90, -60, -30, 0, 30, 60, 90]) {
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
    const predictedRear = getTrailerRearCenterPoint(
      predicted,
      config,
    );
    const targetRear = target.trailerRearCenter;
    const rearErrorM = Math.hypot(
      predictedRear.x - targetRear.x,
      predictedRear.y - targetRear.y,
    );
    const truckPositionErrorM = Math.hypot(
      predicted.truckRearAxle.x - target.state.truckRearAxle.x,
      predicted.truckRearAxle.y - target.state.truckRearAxle.y,
    );
    const truckHeadingErrorRad = Math.abs(
      normalizeAngle(
        predicted.truckHeadingRad -
          target.state.truckHeadingRad,
      ),
    );
    const trailerHeadingErrorRad = Math.abs(
      normalizeAngle(
        predicted.trailerHeadingRad -
          target.state.trailerHeadingRad,
      ),
    );
    const articulationReserveExceededRad = Math.max(
      0,
      Math.abs(getArticulationAngleRad(predicted)) -
        degreesToRadians(
          config.articulation.warningAngleDeg - 7.5,
        ),
    );
    const score =
      rearErrorM * 4 +
      truckPositionErrorM * 0.35 +
      truckHeadingErrorRad * 0.8 +
      trailerHeadingErrorRad * 2.4 +
      articulationReserveExceededRad * 20;
    if (score < bestScore) {
      bestScore = score;
      bestOffsetDeg = offsetDeg;
    }
  }
  return clamp(
    nextSample.steeringWheelDeg + bestOffsetDeg,
    -wheelLimitDeg,
    wheelLimitDeg,
  );
}

interface DrawOptions {
  state: RigState;
  scenario: Scenario;
  config: RigConfig;
  vehicleStyle: "pickup" | "suv";
  steeringWheelDeg: number;
  direction: -1 | 0 | 1;
  lastDirection: -1 | 1;
  hasReversed: boolean;
  driveSpeedMps: number;
  ghostOn: boolean;
  predictionOn: boolean;
  ghost: GhostPath;
  replannedGhost: GhostPath | null;
  actualFrames: AttemptFrame[];
  replayIndex: number | null;
  incidentObstacleId?: string;
  recoveryActive: boolean;
  recoveryPath: readonly Point[];
  recoveryCheckpoint?: Point;
}

function drawSimulator(canvas: HTMLCanvasElement, options: DrawOptions): void {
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
    polyline(options.ghost.setup, "rgba(39,112,122,.52)", 4, [10, 8]);
    if (options.replannedGhost) {
      polyline(
        options.replannedGhost.backing,
        "rgba(39,112,122,.92)",
        5,
        [11, 7],
      );
    } else {
      polyline(
        options.ghost.backing,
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
  const actualStride = Math.max(2, Math.ceil(frameLimit / 800));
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

function Modal({
  title,
  eyebrow,
  children,
  onClose,
  wide = false,
}: {
  title: string;
  eyebrow?: string;
  children: React.ReactNode;
  onClose?: () => void;
  wide?: boolean;
}) {
  return (
    <div className="modal-backdrop" role="presentation">
      <section
        className={`modal-card${wide ? " modal-card-wide" : ""}`}
        role="dialog"
        aria-modal="true"
        aria-label={title}
      >
        <div className="modal-heading">
          <div>
            {eyebrow ? <p className="eyebrow">{eyebrow}</p> : null}
            <h2>{title}</h2>
          </div>
          {onClose ? (
            <button
              className="icon-button"
              type="button"
              onClick={onClose}
              aria-label="Close dialog"
            >
              ×
            </button>
          ) : null}
        </div>
        {children}
      </section>
    </div>
  );
}

export function BackingCoachApp() {
  const [difficulty, setDifficulty] = useState<Difficulty>("learn");
  const [side, setSide] = useState<BackingSide>("driver");
  const [mode, setMode] = useState<TrainingMode>("guided");
  const [ghostOn, setGhostOn] = useState(true);
  const [predictionOn, setPredictionOn] = useState(true);
  const [cuesOn, setCuesOn] = useState(true);
  const [soundOn, setSoundOn] = useState(false);
  const [
    maxSteeringWheelTurnsPerSecond,
    setMaxSteeringWheelTurnsPerSecond,
  ] = useState(DEFAULT_MAX_STEERING_WHEEL_TURNS_PER_SECOND);
  const [
    maxSteeringWheelTurnsPerSecondDraft,
    setMaxSteeringWheelTurnsPerSecondDraft,
  ] = useState(DEFAULT_MAX_STEERING_WHEEL_TURNS_PER_SECOND);
  const [rigSelection, setRigSelection] =
    useState<RigSelection>("gx550");
  const [rigSelectionDraft, setRigSelectionDraft] =
    useState<RigSelection>("gx550");
  const [customRig, setCustomRig] = useState<RigForm>(DEFAULT_RIG_FORM);
  const [rigDraft, setRigDraft] = useState<RigForm>(DEFAULT_RIG_FORM);
  const [history, setHistory] = useState<AttemptSummary[]>([]);
  const [historyLoaded, setHistoryLoaded] = useState(false);
  const [settingsLoaded, setSettingsLoaded] = useState(false);
  const [activePanel, setActivePanel] = useState<Panel | null>(null);
  const [controlsExpanded, setControlsExpanded] = useState(false);
  const [tutorialActive, setTutorialActive] = useState(false);
  const [tutorialStep, setTutorialStep] = useState(0);
  const [wheelDeg, setWheelDeg] = useState(0);
  const [direction, setDirection] = useState<-1 | 0 | 1>(0);
  const [fastDriving, setFastDriving] = useState(false);
  const [manualFastSelected, setManualFastSelected] = useState(false);
  const [lastDirection, setLastDirection] = useState<-1 | 1>(1);
  const [hasReversed, setHasReversed] = useState(false);
  const [rigState, setRigState] = useState<RigState>(() =>
    createRigState({ x: 10, y: 14 }, 0, 0),
  );
  const [elapsedSeconds, setElapsedSeconds] = useState(0);
  const [pullUps, setPullUps] = useState(0);
  const [collisions, setCollisions] = useState(0);
  const [assisted, setAssisted] = useState(false);
  const [incident, setIncident] = useState<Incident | null>(null);
  const [recoveryActive, setRecoveryActive] = useState(false);
  const [recoveryPlan, setRecoveryPlan] = useState<RecoveryPlan | null>(null);
  const [recoverySampleIndex, setRecoverySampleIndex] = useState(0);
  const [replannedFrom, setReplannedFrom] = useState<RigState | null>(null);
  const [result, setResult] = useState<AttemptSummary | null>(null);
  const [attemptCompleted, setAttemptCompleted] = useState(false);
  const [replaying, setReplaying] = useState(false);
  const [replayPlaying, setReplayPlaying] = useState(false);
  const [replayIndex, setReplayIndex] = useState(0);
  const [guidedDemoActive, setGuidedDemoActive] = useState(false);
  const [guidedDemoFast, setGuidedDemoFast] = useState(true);
  const [announcement, setAnnouncement] = useState(
    "Backing Coach is ready.",
  );
  const [visualTick, setVisualTick] = useState(0);

  const canvasRef = useRef<HTMLCanvasElement>(null);
  const wheelSpiralRef = useRef<HTMLCanvasElement>(null);
  const wheelDegRef = useRef(0);
  const rigStateRef = useRef(rigState);
  const directionRef = useRef<-1 | 0 | 1>(0);
  const lastDirectionRef = useRef<-1 | 1>(1);
  const speedRef = useRef(0);
  const fastDrivingRef = useRef(false);
  const manualFastSelectedRef = useRef(false);
  const elapsedRef = useRef(0);
  const framesRef = useRef<AttemptFrame[]>([]);
  const lastFrameTimeRef = useRef(0);
  const maximumHitchAngleRef = useRef(0);
  const minimumClearanceRef = useRef(Number.POSITIVE_INFINITY);
  const collisionsRef = useRef(0);
  const pullUpsRef = useRef(0);
  const hasReversedRef = useRef(false);
  const forwardEpisodeDistanceRef = useRef(0);
  const forwardEpisodeCountedRef = useRef(false);
  const motionBeganRef = useRef(false);
  const recoveryRef = useRef(false);
  const recoveryPlanRef = useRef<RecoveryPlan | null>(null);
  const recoverySampleIndexRef = useRef(0);
  const backingGuideSampleIndexRef = useRef(0);
  const backingElapsedSecondsRef = useRef(0);
  const maneuverDistanceAfterReversalMRef = useRef(0);
  const maneuverGuideSampleIndexRef = useRef(0);
  const maneuverGuideMotionRef = useRef<{
    gear: ManeuverGear;
    speedMps: number;
  } | null>(null);
  const steeringWheelHitboxRef = useRef<HTMLDivElement>(null);
  const steeringKeyDirectionRef = useRef<-1 | 0 | 1>(0);
  const guidedDemoActiveRef = useRef(false);
  const guidedDemoHeldSteeringCodeRef = useRef<
    "ArrowLeft" | "ArrowRight" | null
  >(null);
  const guidedDemoDriveDirectionRef = useRef<-1 | 0 | 1>(0);
  const guidedDemoDriveFastRef = useRef(false);
  const guidedDemoSpeedScaleRef = useRef(1);
  const guidedDemoPreviousMovingGearRef = useRef<
    "forward" | "reverse" | null
  >(null);
  const guidedDemoSteeringTargetStateRef = useRef({
    filteredCorrectionDeg: 0,
    appliedCorrectionDeg: 0,
  });
  const guidedDemoControlStepRef = useRef<() => void>(() => undefined);
  const guidedDemoReleaseSteeringRef = useRef<() => void>(
    () => undefined,
  );
  const guidedDemoGuidanceRef = useRef<{
    targetWheelDeg: number;
    gear: ManeuverGear | undefined;
    placementIsReady: boolean;
    readyToFinish: boolean;
    incident: boolean;
    attemptCompleted: boolean;
  }>({
    targetWheelDeg: 0,
    gear: "stopped",
    placementIsReady: false,
    readyToFinish: false,
    incident: false,
    attemptCompleted: false,
  });
  const rawGuideWheelTargetDegRef = useRef(0);
  const smoothGuideWheelTargetDegRef = useRef(0);
  const attemptCompletedRef = useRef(false);
  const blockedRef = useRef(false);
  const audioContextRef = useRef<AudioContext | null>(null);
  const soundOnRef = useRef(false);
  const tutorialMaxAngleRef = useRef(0);
  const tutorialOriginRef = useRef<Point>({ x: 15, y: 14 });
  const dragRef = useRef<{
    lastAngle: number;
    pointerId: number;
  } | null>(null);

  const rigConfig = useMemo(
    () => makeRigConfig(rigSelection, customRig),
    [customRig, rigSelection],
  );
  useEffect(() => {
    const canvas = wheelSpiralRef.current;
    const context = canvas?.getContext("2d");
    if (!canvas || !context) return;

    const centre = canvas.width / 2;
    const fullSpiralAngle = Math.PI * 3;
    const innerRadius = canvas.width * 0.356;
    const outerRadius = canvas.width * 0.466;
    const maximumWheelDeg = maximumSteeringWheelAngleDeg(
      rigConfig.steering,
    );
    const progress = clamp(
      Math.abs(wheelDeg) / maximumWheelDeg,
      0,
      1,
    );
    const direction = wheelDeg < 0 ? 1 : -1;
    const startAngle = -Math.PI / 2;
    const pointAt = (fraction: number) => {
      const angle =
        startAngle + direction * fullSpiralAngle * fraction;
      const radius =
        innerRadius + (outerRadius - innerRadius) * fraction;
      return {
        x: centre + Math.cos(angle) * radius,
        y: centre + Math.sin(angle) * radius,
      };
    };
    const traceSpiral = (
      startFraction: number,
      endFraction: number,
    ) => {
      const span = endFraction - startFraction;
      const steps = Math.max(2, Math.ceil(120 * span));
      context.beginPath();
      for (let step = 0; step <= steps; step += 1) {
        const point = pointAt(
          startFraction + (step / steps) * span,
        );
        if (step === 0) context.moveTo(point.x, point.y);
        else context.lineTo(point.x, point.y);
      }
    };

    context.clearRect(0, 0, canvas.width, canvas.height);
    context.lineCap = "round";
    context.lineJoin = "round";

    traceSpiral(0, 1);
    context.lineWidth = 4;
    context.strokeStyle = "rgba(39, 52, 45, 0.24)";
    context.stroke();

    if (progress > 0.002) {
      const oneTurnFraction = 2 / 3;
      const firstTurnEnd = Math.min(progress, oneTurnFraction);
      const firstTurnColor =
        wheelDeg < 0 ? "#77b5bd" : "#e6a04b";
      const secondTurnColor =
        wheelDeg < 0 ? "#2d7f89" : "#c95f1e";
      context.shadowColor =
        wheelDeg < 0
          ? "rgba(81, 156, 167, 0.38)"
          : "rgba(226, 137, 39, 0.38)";
      context.shadowBlur = 5;

      traceSpiral(0, firstTurnEnd);
      context.lineWidth = 5;
      context.strokeStyle = firstTurnColor;
      context.stroke();

      if (progress > oneTurnFraction) {
        traceSpiral(oneTurnFraction, progress);
        context.strokeStyle = secondTurnColor;
        context.stroke();
      }
      context.shadowBlur = 0;
    }

    if (progress > 0.002) {
      const endPoint = pointAt(progress);
      context.beginPath();
      context.arc(endPoint.x, endPoint.y, 6, 0, Math.PI * 2);
      context.fillStyle =
        progress > 2 / 3
          ? wheelDeg < 0
            ? "#2d7f89"
            : "#c95f1e"
          : wheelDeg < 0
            ? "#4e919a"
            : "#cc7421";
      context.fill();
      context.lineWidth = 3;
      context.strokeStyle = "#fffdf7";
      context.stroke();
    }
  }, [rigConfig.steering, wheelDeg]);
  const rigName =
    rigSelection === "custom"
      ? customRig.name || "Custom rig"
      : RIG_PRESET_FORMS[rigSelection].name;
  const scenario = useMemo(
    () => makeScenario(difficulty, side, tutorialActive, rigConfig),
    [difficulty, rigConfig, side, tutorialActive],
  );
  const ghostPath = useMemo(
    () =>
      makeGhostPath(
        scenario,
        rigConfig,
        maxSteeringWheelTurnsPerSecond,
      ),
    [maxSteeringWheelTurnsPerSecond, rigConfig, scenario],
  );
  const replannedGhost = useMemo(
    () =>
      replannedFrom
        ? makeGhostPath(
            scenario,
            rigConfig,
            maxSteeringWheelTurnsPerSecond,
            replannedFrom,
          )
        : null,
    [
      maxSteeringWheelTurnsPerSecond,
      replannedFrom,
      rigConfig,
      scenario,
    ],
  );

  const applyDriveMotion = useCallback(
    (nextDirection: -1 | 0 | 1, useFastMotion: boolean) => {
      directionRef.current = nextDirection;
      setDirection(nextDirection);
      if (nextDirection === 0) {
        speedRef.current = 0;
        fastDrivingRef.current = false;
        setFastDriving(false);
        return;
      }
      fastDrivingRef.current = useFastMotion;
      setFastDriving(useFastMotion);
      lastDirectionRef.current = nextDirection;
      setLastDirection(nextDirection);
      motionBeganRef.current = true;
    },
    [],
  );

  const stopMotion = useCallback(() => {
    applyDriveMotion(0, false);
  }, [applyDriveMotion]);

  const selectManualDirection = useCallback(
    (nextDirection: -1 | 1) => {
      if (blockedRef.current || guidedDemoActiveRef.current) return;
      if (directionRef.current === nextDirection) {
        stopMotion();
        setAnnouncement("Motion stopped.");
        return;
      }
      applyDriveMotion(
        nextDirection,
        manualFastSelectedRef.current,
      );
      setAnnouncement(
        `${nextDirection === 1 ? "Forward" : "Reverse"} ${manualFastSelectedRef.current ? "fast" : "creep"} selected. Tap Stop to halt the rig.`,
      );
    },
    [applyDriveMotion, stopMotion],
  );

  const selectManualSpeed = useCallback(
    (useFastMotion: boolean) => {
      manualFastSelectedRef.current = useFastMotion;
      setManualFastSelected(useFastMotion);
      if (
        directionRef.current !== 0 &&
        !guidedDemoActiveRef.current &&
        !blockedRef.current
      ) {
        applyDriveMotion(directionRef.current, useFastMotion);
      }
      setAnnouncement(
        `${useFastMotion ? "Fast" : "Creep"} speed selected.`,
      );
    },
    [applyDriveMotion],
  );

  useEffect(() => {
    soundOnRef.current = soundOn;
  }, [soundOn]);

  useEffect(() => {
    recoveryRef.current = recoveryActive;
  }, [recoveryActive]);

  useEffect(() => {
    const blocked = Boolean(
      activePanel || incident || replaying || attemptCompleted,
    );
    blockedRef.current = blocked;
    if (blocked) stopMotion();
  }, [activePanel, attemptCompleted, incident, replaying, stopMotion]);

  const playTone = useCallback(
    (frequency: number, duration = 0.12, delay = 0) => {
      if (!soundOnRef.current) return;
      try {
        const AudioContextClass =
          window.AudioContext ||
          (
            window as typeof window & {
              webkitAudioContext?: typeof AudioContext;
            }
          ).webkitAudioContext;
        if (!AudioContextClass) return;
        const context =
          audioContextRef.current ?? new AudioContextClass();
        audioContextRef.current = context;
        void context.resume();
        const oscillator = context.createOscillator();
        const gain = context.createGain();
        const start = context.currentTime + delay;
        oscillator.type = "sine";
        oscillator.frequency.value = frequency;
        gain.gain.setValueAtTime(0.0001, start);
        gain.gain.exponentialRampToValueAtTime(0.08, start + 0.018);
        gain.gain.exponentialRampToValueAtTime(
          0.0001,
          start + duration,
        );
        oscillator.connect(gain);
        gain.connect(context.destination);
        oscillator.start(start);
        oscillator.stop(start + duration + 0.02);
      } catch {
        // Sound is optional; visual feedback remains authoritative.
      }
    },
    [],
  );

  const restartAttempt = useCallback(() => {
    stopMotion();
    const initial = scenario.startState;
    rigStateRef.current = initial;
    setRigState(initial);
    wheelDegRef.current = 0;
    setWheelDeg(0);
    rawGuideWheelTargetDegRef.current = 0;
    smoothGuideWheelTargetDegRef.current = 0;
    steeringKeyDirectionRef.current = 0;
    guidedDemoHeldSteeringCodeRef.current = null;
    guidedDemoDriveDirectionRef.current = 0;
    guidedDemoSpeedScaleRef.current = 1;
    guidedDemoPreviousMovingGearRef.current = null;
    guidedDemoSteeringTargetStateRef.current = {
      filteredCorrectionDeg: 0,
      appliedCorrectionDeg: 0,
    };
    lastDirectionRef.current = 1;
    setLastDirection(1);
    elapsedRef.current = 0;
    setElapsedSeconds(0);
    framesRef.current = [
      {
        timeSeconds: 0,
        state: initial,
        steeringWheelDeg: 0,
        direction: 0,
      },
    ];
    lastFrameTimeRef.current = 0;
    maximumHitchAngleRef.current = 0;
    minimumClearanceRef.current = Number.POSITIVE_INFINITY;
    collisionsRef.current = 0;
    pullUpsRef.current = 0;
    hasReversedRef.current = false;
    setHasReversed(false);
    forwardEpisodeDistanceRef.current = 0;
    forwardEpisodeCountedRef.current = false;
    motionBeganRef.current = false;
    tutorialMaxAngleRef.current = 0;
    tutorialOriginRef.current = { ...initial.truckRearAxle };
    setPullUps(0);
    setCollisions(0);
    setAssisted(false);
    setIncident(null);
    setRecoveryActive(false);
    recoveryPlanRef.current = null;
    setRecoveryPlan(null);
    recoverySampleIndexRef.current = 0;
    setRecoverySampleIndex(0);
    backingGuideSampleIndexRef.current = 0;
    backingElapsedSecondsRef.current = 0;
    maneuverDistanceAfterReversalMRef.current = 0;
    maneuverGuideSampleIndexRef.current = 0;
    maneuverGuideMotionRef.current = null;
    setReplannedFrom(null);
    setResult(null);
    attemptCompletedRef.current = false;
    setAttemptCompleted(false);
    setReplaying(false);
    setReplayPlaying(false);
    setReplayIndex(0);
    if (tutorialActive) setTutorialStep(0);
    setAnnouncement(
      tutorialActive
        ? "Tutorial started in the open practice area."
        : "New campsite attempt started.",
    );
  }, [scenario.startState, stopMotion, tutorialActive]);

  useEffect(() => {
    let saved: SavedSettings | null = null;
    let savedHistory: AttemptSummary[] = [];
    let welcomeSeen = false;
    try {
      saved = sanitizeSettings(
        safeParse<unknown>(
          window.localStorage.getItem(SETTINGS_KEY),
          null,
        ),
      );
      savedHistory = sanitizeHistory(
        safeParse<unknown>(
          window.localStorage.getItem(HISTORY_KEY),
          [],
        ),
      );
      welcomeSeen = Boolean(window.localStorage.getItem(WELCOME_KEY));
    } catch {
      setAnnouncement(
        "Browser storage is unavailable; this session will still work.",
      );
    }
    if (saved) {
      setDifficulty(saved.difficulty);
      setSide(saved.side);
      setMode(saved.mode);
      setGhostOn(saved.ghostOn);
      setPredictionOn(saved.predictionOn);
      setCuesOn(saved.cuesOn);
      setSoundOn(saved.soundOn);
      setMaxSteeringWheelTurnsPerSecond(
        saved.maxSteeringWheelTurnsPerSecond,
      );
      setMaxSteeringWheelTurnsPerSecondDraft(
        saved.maxSteeringWheelTurnsPerSecond,
      );
      setRigSelection(saved.rigSelection);
      setCustomRig(saved.customRig);
      setRigDraft(saved.customRig);
    }
    setHistory(savedHistory);
    setHistoryLoaded(true);
    setSettingsLoaded(true);
    if (!welcomeSeen) {
      setActivePanel("welcome");
    }
  }, []);

  useEffect(() => {
    if (!settingsLoaded) return;
    const settings: SavedSettings = {
      settingsVersion: SETTINGS_VERSION,
      difficulty,
      side,
      mode,
      ghostOn,
      predictionOn,
      cuesOn,
      soundOn,
      maxSteeringWheelTurnsPerSecond,
      rigSelection,
      customRig,
    };
    try {
      window.localStorage.setItem(SETTINGS_KEY, JSON.stringify(settings));
    } catch {
      // A private browser can reject storage; the simulator still works.
    }
  }, [
    cuesOn,
    customRig,
    difficulty,
    ghostOn,
    mode,
    maxSteeringWheelTurnsPerSecond,
    predictionOn,
    settingsLoaded,
    side,
    soundOn,
    rigSelection,
  ]);

  useEffect(() => {
    if (!historyLoaded) return;
    try {
      window.localStorage.setItem(
        HISTORY_KEY,
        JSON.stringify(history.slice(0, MAX_HISTORY)),
      );
    } catch {
      setAnnouncement(
        "Practice history could not be saved in this browser.",
      );
    }
  }, [history, historyLoaded]);

  useEffect(() => {
    restartAttempt();
  }, [difficulty, side, rigConfig, tutorialActive, restartAttempt]);

  useEffect(() => {
    const onVisibility = () => {
      if (document.hidden) stopMotion();
    };
    window.addEventListener("blur", stopMotion);
    document.addEventListener("visibilitychange", onVisibility);
    return () => {
      window.removeEventListener("blur", stopMotion);
      document.removeEventListener("visibilitychange", onVisibility);
    };
  }, [stopMotion]);

  useEffect(() => {
    let animationFrame = 0;
    let lastTime = performance.now();
    let lastUiUpdate = lastTime;
    let simulatorDirty = false;
    const moveToward = (current: number, target: number, amount: number) =>
      current < target
        ? Math.min(target, current + amount)
        : Math.max(target, current - amount);

    const tick = (now: number) => {
      const deltaSeconds = Math.min(0.08, Math.max(0, (now - lastTime) / 1000));
      lastTime = now;

      const nextGuideWheelTargetDeg =
        guidedDemoActiveRef.current
          ? moveToward(
              smoothGuideWheelTargetDegRef.current,
              rawGuideWheelTargetDegRef.current,
              maxSteeringWheelTurnsPerSecond *
                360 *
                deltaSeconds,
            )
          : rawGuideWheelTargetDegRef.current;
      if (
        Math.abs(
          nextGuideWheelTargetDeg -
            smoothGuideWheelTargetDegRef.current,
        ) > 1e-6
      ) {
        smoothGuideWheelTargetDegRef.current =
          nextGuideWheelTargetDeg;
        guidedDemoGuidanceRef.current.targetWheelDeg =
          nextGuideWheelTargetDeg;
        simulatorDirty = true;
      }

      guidedDemoControlStepRef.current();

      if (!blockedRef.current) {
        const steeringKeyDirection =
          steeringKeyDirectionRef.current;
        if (steeringKeyDirection !== 0) {
          const maximumWheelDeg =
            maximumSteeringWheelAngleDeg(rigConfig.steering);
          const maximumStepDeg =
            maxSteeringWheelTurnsPerSecond * 360 * deltaSeconds;
          let steeringStepDeg = maximumStepDeg;
          if (guidedDemoActiveRef.current) {
            const targetWheelDeg = clamp(
              guidedDemoGuidanceRef.current.targetWheelDeg,
              -maximumWheelDeg,
              maximumWheelDeg,
            );
            const targetErrorDeg =
              targetWheelDeg - wheelDegRef.current;
            const targetDirection = Math.sign(targetErrorDeg);
            if (targetDirection !== steeringKeyDirection) {
              steeringStepDeg = 0;
              guidedDemoReleaseSteeringRef.current();
            } else {
              const availableTravelDeg = Math.max(
                0,
                Math.abs(targetErrorDeg) -
                  GUIDED_DEMO_STEERING_DEADBAND_DEG,
              );
              steeringStepDeg = Math.min(
                steeringStepDeg,
                availableTravelDeg,
              );
              if (availableTravelDeg <= maximumStepDeg) {
                // A sparse animation frame can span the instant when the
                // demo releases steering. Send that release through the
                // steering control at the crossing instead of snapping the
                // wheel to the guide target or overshooting it.
                guidedDemoReleaseSteeringRef.current();
              }
            }
          }
          const nextWheelDeg = clamp(
            wheelDegRef.current +
              steeringKeyDirection * steeringStepDeg,
            -maximumWheelDeg,
            maximumWheelDeg,
          );
          if (nextWheelDeg !== wheelDegRef.current) {
            wheelDegRef.current = nextWheelDeg;
            setWheelDeg(nextWheelDeg);
          }
        }

        // A sparse frame may contain the instant when the wheel catches the
        // guide marker. Re-run the same UI controller after steering so it
        // can select motion in this frame only if the final wheel
        // position is inside the normal motion tolerance.
        guidedDemoControlStepRef.current();

        let baseCreepSpeedMps =
          mode === "guided" || recoveryRef.current
            ? coachingCreepSpeedMps(
                maxSteeringWheelTurnsPerSecond,
              )
            : DEFAULT_CREEP_SPEED_MPS;
        const guideMotion = maneuverGuideMotionRef.current;
        const requestedGuideGear =
          directionRef.current > 0
            ? "forward"
            : directionRef.current < 0
              ? "reverse"
              : "stopped";
        if (
          mode === "guided" &&
          !recoveryRef.current &&
          guideMotion &&
          guideMotion.gear === requestedGuideGear &&
          guideMotion.speedMps > 0
        ) {
          // The certified path slows whenever steering slew, rather than
          // distance, is the limiting constraint. Cap live creep to that
          // sample speed, with 30% human-response headroom, so a person
          // following the wheel marker cannot outrun the geometry.
          const requestedMultiplier = fastDrivingRef.current
            ? FAST_SPEED_MULTIPLIER
            : 1;
          const planSpeedHeadroom = fastDrivingRef.current
            ? FAST_GUIDE_PLAN_SPEED_HEADROOM
            : 0.7;
          baseCreepSpeedMps = Math.min(
            baseCreepSpeedMps,
            (guideMotion.speedMps * planSpeedHeadroom) /
              requestedMultiplier,
          );
        }
        const targetSpeed =
          directionRef.current *
          baseCreepSpeedMps *
          (fastDrivingRef.current ? FAST_SPEED_MULTIPLIER : 1) *
          (guidedDemoActiveRef.current
            ? guidedDemoSpeedScaleRef.current
            : 1);
        const rate =
          targetSpeed === 0 || Math.sign(targetSpeed) !== Math.sign(speedRef.current)
            ? 3.2
            : 1.25;
        speedRef.current = fastDrivingRef.current
          ? targetSpeed
          : moveToward(
              speedRef.current,
              targetSpeed,
              rate * deltaSeconds,
            );

        if (Math.abs(speedRef.current) > 0.002) {
          const previous = rigStateRef.current;
          const next = advanceRig(
            previous,
            {
              steeringWheelDeg: wheelDegRef.current,
              speedMps: speedRef.current,
            },
            deltaSeconds,
            rigConfig,
          );
          const nextCollisions = getRigCollisions(
            next,
            scenario.obstacles,
            rigConfig,
          );
          const articulationDeg = Math.abs(
            radiansToDegrees(getArticulationAngleRad(next)),
          );
          const selfCollision = rigSelfIntersects(next, rigConfig);
          const critical =
            articulationDeg >= rigConfig.articulation.criticalAngleDeg;

          if (nextCollisions.length > 0 || selfCollision || critical) {
            stopMotion();
            if (nextCollisions.length > 0 || selfCollision) {
              collisionsRef.current += 1;
              setCollisions(collisionsRef.current);
              const obstacleId =
                nextCollisions[0]?.obstacleId ??
                (selfCollision ? "truck-and-trailer" : undefined);
              setIncident({
                type: "collision",
                title: "Contact—motion paused",
                detail:
                  "The rig stopped at the last safe position. Recover away from contact, rewind, or restart.",
                obstacleId,
              });
              setAnnouncement("Contact detected. Motion paused.");
              playTone(170, 0.18);
            } else {
              setIncident({
                type: "jackknife",
                title: "Hitch angle too sharp",
                detail:
                  "The rig reached the training limit. A guided recovery can unwind it with real forward and reverse moves.",
              });
              setAnnouncement("Jackknife limit reached. Motion paused.");
              playTone(220, 0.15);
            }
          } else {
            rigStateRef.current = next;
            simulatorDirty = true;
            elapsedRef.current += deltaSeconds;
            maximumHitchAngleRef.current = Math.max(
              maximumHitchAngleRef.current,
              articulationDeg,
            );
            tutorialMaxAngleRef.current = Math.max(
              tutorialMaxAngleRef.current,
              articulationDeg,
            );
            const clearance = getMinimumRigClearanceM(
              next,
              scenario.obstacles,
              rigConfig,
            );
            minimumClearanceRef.current = Math.min(
              minimumClearanceRef.current,
              clearance,
            );

            if (speedRef.current < -0.05) {
              if (!hasReversedRef.current) {
                hasReversedRef.current = true;
                setHasReversed(true);
                if (!tutorialActive && !recoveryRef.current) {
                  backingGuideSampleIndexRef.current = 0;
                  backingElapsedSecondsRef.current = 0;
                  maneuverDistanceAfterReversalMRef.current = 0;
                }
              }
              if (!tutorialActive && !recoveryRef.current) {
                backingElapsedSecondsRef.current += deltaSeconds;
                maneuverDistanceAfterReversalMRef.current +=
                  Math.abs(speedRef.current) * deltaSeconds;
              }
              forwardEpisodeDistanceRef.current = 0;
              forwardEpisodeCountedRef.current = false;
            } else if (speedRef.current > 0.05 && hasReversedRef.current) {
              if (!tutorialActive && !recoveryRef.current) {
                maneuverDistanceAfterReversalMRef.current +=
                  speedRef.current * deltaSeconds;
              }
              forwardEpisodeDistanceRef.current +=
                speedRef.current * deltaSeconds;
              if (
                !forwardEpisodeCountedRef.current &&
                forwardEpisodeDistanceRef.current >= 0.25
              ) {
                forwardEpisodeCountedRef.current = true;
                pullUpsRef.current += 1;
                setPullUps(pullUpsRef.current);
              }
            }

            if (
              elapsedRef.current - lastFrameTimeRef.current >= 0.05
            ) {
              framesRef.current.push({
                timeSeconds: elapsedRef.current,
                state: next,
                steeringWheelDeg: wheelDegRef.current,
                direction: directionRef.current,
              });
              if (framesRef.current.length > 12000) {
                framesRef.current.splice(0, 1000);
              }
              lastFrameTimeRef.current = elapsedRef.current;
            }

            if (tutorialActive) {
              if (
                tutorialStep === 1 &&
                directionRef.current === -1 &&
                Math.hypot(
                  next.truckRearAxle.x - tutorialOriginRef.current.x,
                  next.truckRearAxle.y - tutorialOriginRef.current.y,
                ) >= 0.9
              ) {
                setTutorialStep(2);
                setAnnouncement(
                  "Straight backing complete. Now create trailer angle.",
                );
              } else if (
                tutorialStep === 2 &&
                articulationDeg >= 9
              ) {
                setTutorialStep(3);
                setAnnouncement(
                  "Trailer angle created. Re-grip at the top and chase it.",
                );
              } else if (
                tutorialStep === 3 &&
                tutorialMaxAngleRef.current >= 9 &&
                articulationDeg <= 4
              ) {
                stopMotion();
                setActivePanel("tutorialDone");
                setAnnouncement("Fundamentals tutorial complete.");
                playTone(520, 0.1);
                playTone(720, 0.14, 0.1);
              }
            }

            const activeRecoveryPlan = recoveryPlanRef.current;
            if (recoveryRef.current && activeRecoveryPlan) {
              const samples = activeRecoveryPlan.samples;
              const currentIndex = recoverySampleIndexRef.current;
              let closestIndex = currentIndex;
              let closestCost = Number.POSITIVE_INFINITY;
              const searchEnd = Math.min(samples.length - 1, currentIndex + 48);
              for (let index = currentIndex; index <= searchEnd; index += 1) {
                const sampleState = samples[index].state;
                const distance = Math.hypot(
                  sampleState.truckRearAxle.x - next.truckRearAxle.x,
                  sampleState.truckRearAxle.y - next.truckRearAxle.y,
                );
                const truckHeading = Math.abs(
                  normalizeAngle(
                    sampleState.truckHeadingRad - next.truckHeadingRad,
                  ),
                );
                const trailerHeading = Math.abs(
                  normalizeAngle(
                    sampleState.trailerHeadingRad - next.trailerHeadingRad,
                  ),
                );
                const cost =
                  distance + truckHeading * 0.7 + trailerHeading * 0.55;
                if (cost < closestCost) {
                  closestCost = cost;
                  closestIndex = index;
                }
              }
              if (
                closestIndex > currentIndex &&
                closestCost < 1.25
              ) {
                recoverySampleIndexRef.current = closestIndex;
                setRecoverySampleIndex(closestIndex);
              }

              const placement = computeTrailerPlacementError(
                next,
                activeRecoveryPlan.targetTrailerAxlePose,
                rigConfig,
              );
              const recoveryComplete =
                placement.distanceM <=
                  activeRecoveryPlan.goalTolerance.positionM * 1.35 &&
                Math.abs(placement.headingRad) <=
                  activeRecoveryPlan.goalTolerance.headingRad * 1.35 &&
                articulationDeg <=
                  radiansToDegrees(
                    activeRecoveryPlan.goalTolerance.finalArticulationRad,
                  );
              if (recoveryComplete) {
                stopMotion();
                recoveryRef.current = false;
                setRecoveryActive(false);
                recoveryPlanRef.current = null;
                setRecoveryPlan(null);
                backingGuideSampleIndexRef.current = 0;
                backingElapsedSecondsRef.current = 0;
                setReplannedFrom(null);
                setAnnouncement(
                  "Reset established. A new backing guide now begins here.",
                );
              }
            }
          }
        }
      } else {
        speedRef.current = 0;
      }

      if (simulatorDirty && now - lastUiUpdate >= 40) {
        setRigState(rigStateRef.current);
        setElapsedSeconds(elapsedRef.current);
        setVisualTick((value) => value + 1);
        lastUiUpdate = now;
        simulatorDirty = false;
      }
      animationFrame = window.requestAnimationFrame(tick);
    };
    animationFrame = window.requestAnimationFrame(tick);
    return () => window.cancelAnimationFrame(animationFrame);
  }, [
    playTone,
    rigConfig,
    maxSteeringWheelTurnsPerSecond,
    mode,
    scenario,
    stopMotion,
    tutorialActive,
    tutorialStep,
  ]);

  useEffect(() => {
    if (!replaying || !replayPlaying) return;
    const timer = window.setInterval(() => {
      setReplayIndex((current) => {
        if (current >= framesRef.current.length - 1) {
          setReplayPlaying(false);
          return current;
        }
        return Math.min(framesRef.current.length - 1, current + 2);
      });
    }, 100);
    return () => window.clearInterval(timer);
  }, [replayPlaying, replaying]);

  const displayedFrame =
    replaying && framesRef.current.length > 0
      ? framesRef.current[
          Math.min(replayIndex, framesRef.current.length - 1)
        ]
      : null;
  const displayedState = displayedFrame?.state ?? rigState;
  const displayedWheel = displayedFrame?.steeringWheelDeg ?? wheelDeg;
  const driveSpeedMps =
    (mode === "guided" || recoveryActive
      ? coachingCreepSpeedMps(
          maxSteeringWheelTurnsPerSecond,
        )
      : DEFAULT_CREEP_SPEED_MPS) *
    (fastDriving ? FAST_SPEED_MULTIPLIER : 1);
  const recoveryControlIndex = recoveryPlan
    ? Math.max(
        0,
        recoveryPlan.samples[
          Math.min(
            recoveryPlan.samples.length - 1,
            recoverySampleIndex + 1,
          )
        ]?.controlIndex ?? 0,
      )
    : 0;
  const recoveryControl =
    recoveryPlan?.controls[
      Math.min(recoveryControlIndex, recoveryPlan.controls.length - 1)
    ];
  const recoveryPath = useMemo(
    () =>
      recoveryPlan
        ? recoveryPlan.samples
            .slice(recoverySampleIndex)
            .map((sample) =>
              getTrailerRearCenterPoint(sample.state, rigConfig),
            )
        : [],
    [recoveryPlan, recoverySampleIndex, rigConfig],
  );
  const recoveryCheckpoint = useMemo(
    () =>
      recoveryControl
        ? (() => {
            const state =
              recoveryPlan?.samples[recoveryControl.endSampleIndex]?.state;
            return state
              ? getTrailerRearCenterPoint(state, rigConfig)
              : undefined;
          })()
        : undefined,
    [recoveryControl, recoveryPlan, rigConfig],
  );

  useLayoutEffect(() => {
    const canvas = canvasRef.current;
    if (!canvas) return;
    drawSimulator(canvas, {
      state: displayedState,
      scenario,
      config: rigConfig,
      vehicleStyle: rigSelection === "gx550" ? "suv" : "pickup",
      steeringWheelDeg: displayedWheel,
      direction,
      lastDirection,
      hasReversed,
      driveSpeedMps,
      ghostOn,
      predictionOn: predictionOn && !replaying,
      ghost: ghostPath,
      replannedGhost,
      actualFrames: framesRef.current,
      replayIndex: replaying ? replayIndex : null,
      incidentObstacleId: incident?.obstacleId,
      recoveryActive,
      recoveryPath,
      recoveryCheckpoint,
    });
  }, [
    direction,
    displayedState,
    displayedWheel,
    driveSpeedMps,
    ghostOn,
    ghostPath,
    hasReversed,
    incident?.obstacleId,
    lastDirection,
    predictionOn,
    recoveryActive,
    recoveryCheckpoint,
    recoveryPath,
    replayIndex,
    replaying,
    replannedGhost,
    rigConfig,
    rigSelection,
    scenario,
    visualTick,
  ]);

  useEffect(() => {
    const canvas = canvasRef.current;
    if (!canvas) return;
    const redrawAtCurrentSize = () => {
      const rect = canvas.getBoundingClientRect();
      const dpr = Math.min(window.devicePixelRatio || 1, 2);
      const pixelWidth = Math.max(1, Math.round(rect.width * dpr));
      const pixelHeight = Math.max(1, Math.round(rect.height * dpr));
      if (
        canvas.width !== pixelWidth ||
        canvas.height !== pixelHeight
      ) {
        // Clear the previous-size bitmap immediately. Otherwise the browser
        // stretches it for one frame, which can make the campsite appear to
        // flash on the opposite side while a responsive layout settles.
        canvas.width = pixelWidth;
        canvas.height = pixelHeight;
      }
      setVisualTick((value) => value + 1);
    };
    const observer = new ResizeObserver(redrawAtCurrentSize);
    observer.observe(canvas);
    window.addEventListener("resize", redrawAtCurrentSize);
    return () => {
      observer.disconnect();
      window.removeEventListener("resize", redrawAtCurrentSize);
    };
  }, []);

  const setWheel = useCallback(
    (next: number) => {
      const maximum = maximumSteeringWheelAngleDeg(rigConfig.steering);
      const clamped = clamp(next, -maximum, maximum);
      wheelDegRef.current = clamped;
      setWheelDeg(clamped);
      if (tutorialActive && tutorialStep === 0 && Math.abs(clamped) >= 36) {
        setTutorialStep(1);
        tutorialOriginRef.current = {
          ...rigStateRef.current.truckRearAxle,
        };
        setAnnouncement(
          "Good grip. Center the wheel, then tap Reverse to back straight.",
        );
      }
    },
    [rigConfig.steering, tutorialActive, tutorialStep],
  );

  const onWheelPointerDown = (event: React.PointerEvent<HTMLDivElement>) => {
    if (guidedDemoActiveRef.current || blockedRef.current) return;
    const rect = event.currentTarget.getBoundingClientRect();
    const x = event.clientX - (rect.left + rect.width / 2);
    const y = rect.top + rect.height / 2 - event.clientY;
    const radius = Math.hypot(x, y);
    if (radius < rect.width * 0.19) return;
    const angle = Math.atan2(y, x);
    dragRef.current = {
      lastAngle: angle,
      pointerId: event.pointerId,
    };
    event.currentTarget.setPointerCapture(event.pointerId);
  };

  const onWheelPointerMove = (event: React.PointerEvent<HTMLDivElement>) => {
    const drag = dragRef.current;
    if (!drag || drag.pointerId !== event.pointerId) return;
    const rect = event.currentTarget.getBoundingClientRect();
    const x = event.clientX - (rect.left + rect.width / 2);
    const y = rect.top + rect.height / 2 - event.clientY;
    if (Math.hypot(x, y) < rect.width * 0.19) return;
    const angle = Math.atan2(y, x);
    let delta = angle - drag.lastAngle;
    if (delta > Math.PI) delta -= Math.PI * 2;
    if (delta < -Math.PI) delta += Math.PI * 2;
    const deltaDeg = radiansToDegrees(delta);
    drag.lastAngle = angle;
    setWheel(wheelDegRef.current + deltaDeg);
  };

  const releaseWheel = (event: React.PointerEvent<HTMLDivElement>) => {
    if (dragRef.current?.pointerId === event.pointerId) {
      dragRef.current = null;
      try {
        event.currentTarget.releasePointerCapture(event.pointerId);
      } catch {
        // Pointer capture may already have been released by the browser.
      }
    }
  };

  const toggleAid = (
    setter: React.Dispatch<React.SetStateAction<boolean>>,
    current: boolean,
  ) => {
    if (!current && motionBeganRef.current) setAssisted(true);
    setter(!current);
  };

  const changeMode = (next: TrainingMode) => {
    if (next === mode) return;
    if (motionBeganRef.current) setAssisted(true);
    setMode(next);
    if (next === "unassisted") {
      setGhostOn(false);
      setPredictionOn(false);
      setCuesOn(false);
    } else {
      setGhostOn(true);
      setPredictionOn(true);
      setCuesOn(true);
    }
  };

  const guideRecovery = () => {
    stopMotion();
    const resetState = ghostPath.setupState;
    const targetTrailerPose = getTrailerPose(resetState, rigConfig);
    const plan = planRecovery(
      rigStateRef.current,
      targetTrailerPose,
      {
        config: rigConfig,
        obstacles: scenario.obstacles,
        bounds: {
          minX: WORLD.minX,
          maxX: WORLD.maxX,
          minY: WORLD.minY,
          maxY: WORLD.maxY,
        },
        maxMilliseconds: 1_500,
        maxNodes: 30_000,
        goalTruckHeadingRad: 0,
        allowUnsafeStartEscape: true,
      },
    );
    if (!plan.ok) {
      setIncident((current) => ({
        type: current?.type ?? "collision",
        title: "No safe recovery guide found",
        detail: `${plan.message} Rewind to the last safe state or restart the attempt.`,
        obstacleId: current?.obstacleId,
      }));
      setAnnouncement("No safe recovery guide was found. Rewind or restart.");
      return;
    }
    if (plan.controls.length === 0) {
      setIncident(null);
      backingGuideSampleIndexRef.current = 0;
      backingElapsedSecondsRef.current = 0;
      setReplannedFrom(null);
      setAssisted(true);
      setAnnouncement(
        "The rig is already reset. A new backing guide begins here.",
      );
      return;
    }
    recoveryPlanRef.current = plan;
    setRecoveryPlan(plan);
    recoverySampleIndexRef.current = 0;
    setRecoverySampleIndex(0);
    recoveryRef.current = true;
    setAssisted(true);
    setRecoveryActive(true);
    setCuesOn(true);
    setGhostOn(true);
    setIncident(null);
    setAnnouncement(
      `Recovery guide active with ${plan.controls.length} real driving steps.`,
    );
  };

  const rewindAttempt = () => {
    stopMotion();
    const targetTime = Math.max(0, elapsedRef.current - 3);
    let index = framesRef.current.findLastIndex(
      (frame) =>
        frame.timeSeconds <= targetTime &&
        Math.abs(
          radiansToDegrees(getArticulationAngleRad(frame.state)),
        ) <
          rigConfig.articulation.criticalAngleDeg - 4,
    );
    if (index < 0) index = 0;
    const frame = framesRef.current[index];
    if (!frame) return;
    framesRef.current = framesRef.current.slice(0, index + 1);
    const hadReversed = framesRef.current.some(
      (savedFrame) => savedFrame.direction === -1,
    );
    hasReversedRef.current = hadReversed;
    setHasReversed(hadReversed);
    backingGuideSampleIndexRef.current = hadReversed
      ? Math.max(0, backingGuideSampleIndexRef.current - 40)
      : 0;
    backingElapsedSecondsRef.current = hadReversed
      ? Math.max(0, backingElapsedSecondsRef.current - 3)
      : 0;
    rigStateRef.current = frame.state;
    setRigState(frame.state);
    wheelDegRef.current = frame.steeringWheelDeg;
    setWheelDeg(frame.steeringWheelDeg);
    elapsedRef.current = frame.timeSeconds;
    setElapsedSeconds(frame.timeSeconds);
    setIncident(null);
    recoveryRef.current = false;
    setRecoveryActive(false);
    recoveryPlanRef.current = null;
    setRecoveryPlan(null);
    recoverySampleIndexRef.current = 0;
    setRecoverySampleIndex(0);
    setAssisted(true);
    setAnnouncement("Rewound to a safe position. This run is now Assisted.");
  };

  const finishAttempt = () => {
    if (attemptCompletedRef.current) return;
    attemptCompletedRef.current = true;
    setAttemptCompleted(true);
    stopMotion();
    const scored = scoreAttempt(
      rigStateRef.current,
      scenario,
      rigConfig,
      {
        minimumClearanceM: minimumClearanceRef.current,
        maximumHitchAngleDeg: maximumHitchAngleRef.current,
        pullUps: pullUpsRef.current,
        collisions: collisionsRef.current,
      },
    );
    const summary: AttemptSummary = {
      id: `${Date.now()}-${Math.round(Math.random() * 100000)}`,
      createdAt: new Date().toISOString(),
      difficulty,
      side,
      mode,
      rigName,
      success: scored.success,
      assisted,
      score: scored.score,
      alignmentDeg: scored.alignmentDeg,
      positionErrorM: scored.positionErrorM,
      minimumClearanceM: Number.isFinite(minimumClearanceRef.current)
        ? minimumClearanceRef.current
        : null,
      maximumHitchAngleDeg: maximumHitchAngleRef.current,
      pullUps: pullUpsRef.current,
      collisions: collisionsRef.current,
      elapsedSeconds: elapsedRef.current,
    };
    setResult(summary);
    setHistory((current) => [summary, ...current].slice(0, MAX_HISTORY));
    setActivePanel("results");
    setAnnouncement(
      summary.success
        ? `Attempt complete with a score of ${summary.score}.`
        : "Attempt reviewed. The trailer is not yet fully placed.",
    );
    if (summary.success) {
      playTone(540, 0.1);
      playTone(760, 0.16, 0.11);
    }
  };

  const hitchAngleDeg = Math.abs(
    radiansToDegrees(getArticulationAngleRad(displayedState)),
  );
  const roadWheelDeg = displayedWheel / rigConfig.steering.steeringRatio;
  const currentClearance = getMinimumRigClearanceM(
    displayedState,
    scenario.obstacles,
    rigConfig,
  );
  const steeringWheelLimit = Math.round(
    maximumSteeringWheelAngleDeg(rigConfig.steering),
  );
  const steeringWheelMinimum = steeringWheelLimit * -1;
  const steeringWheelLimitTurns = steeringWheelLimit / 360;
  const steeringWheelTurns = Math.abs(wheelDeg / 360);
  const risk =
    hitchAngleDeg >= rigConfig.articulation.criticalAngleDeg
      ? "Critical"
      : hitchAngleDeg >= rigConfig.articulation.warningAngleDeg
        ? "Caution"
        : "Safe";
  const setupPositionToleranceM = {
    learn: 0.12,
    practice: 0.1,
    challenge: 0.08,
  }[difficulty];
  const setupTruckHeadingToleranceRad = {
    learn: 0.018,
    practice: 0.015,
    challenge: 0.012,
  }[difficulty];
  const setupTrailerHeadingToleranceRad = {
    learn: 0.018,
    practice: 0.015,
    challenge: 0.012,
  }[difficulty];
  const setupReached =
    Math.hypot(
      displayedState.truckRearAxle.x - ghostPath.setupState.truckRearAxle.x,
      displayedState.truckRearAxle.y - ghostPath.setupState.truckRearAxle.y,
    ) <= setupPositionToleranceM &&
    Math.abs(
      normalizeAngle(
        displayedState.truckHeadingRad -
          ghostPath.setupState.truckHeadingRad,
      ),
    ) <= setupTruckHeadingToleranceRad &&
    Math.abs(
      normalizeAngle(
        displayedState.trailerHeadingRad -
          ghostPath.setupState.trailerHeadingRad,
      ),
    ) <= setupTrailerHeadingToleranceRad;
  const activeBackingGuide = replannedGhost ?? ghostPath;
  const backingGuideSampleProgress =
    hasReversed && activeBackingGuide.backingStates.length > 0
      ? Math.min(
          activeBackingGuide.backingStates.length - 1,
          backingElapsedSecondsRef.current /
            COACHING_GUIDE_SAMPLE_INTERVAL_SECONDS,
        )
      : 0;
  const backingGuideSampleIndex =
    Math.floor(backingGuideSampleProgress);
  backingGuideSampleIndexRef.current = backingGuideSampleIndex;
  const backingGuideProgress =
    activeBackingGuide.backingStates.length <= 1
      ? 0
      : backingGuideSampleProgress /
        (activeBackingGuide.backingStates.length - 1);
  let setupGuideSampleIndex = 0;
  if (!hasReversed && ghostPath.setupStates.length > 0) {
    let closestSetupCost = Number.POSITIVE_INFINITY;
    for (
      let index = 0;
      index < ghostPath.setupStates.length;
      index += 1
    ) {
      const sample = ghostPath.setupStates[index];
      const positionError = Math.hypot(
        sample.truckRearAxle.x - displayedState.truckRearAxle.x,
        sample.truckRearAxle.y - displayedState.truckRearAxle.y,
      );
      const truckHeadingError = Math.abs(
        normalizeAngle(
          sample.truckHeadingRad - displayedState.truckHeadingRad,
        ),
      );
      const trailerHeadingError = Math.abs(
        normalizeAngle(
          sample.trailerHeadingRad - displayedState.trailerHeadingRad,
        ),
      );
      const cost =
        positionError +
        truckHeadingError * 0.8 +
        trailerHeadingError * 0.65;
      if (cost < closestSetupCost) {
        closestSetupCost = cost;
        setupGuideSampleIndex = index;
      }
    }
  }
  const backingGuideWheelDeg =
    activeBackingGuide.backingSteeringWheelDeg[
      Math.min(
        backingGuideSampleIndex + 1,
        activeBackingGuide.backingSteeringWheelDeg.length - 1,
      )
    ] ?? 0;
  const setupGuideWheelDeg =
    ghostPath.setupSteeringWheelDeg[
      Math.min(
        setupGuideSampleIndex + 1,
        ghostPath.setupSteeringWheelDeg.length - 1,
      )
    ] ?? 0;
  let maneuverGuideSample: ManeuverSample | undefined;
  let maneuverGuideSampleIndex = -1;
  if (ghostPath.maneuverSamples.length > 0) {
    let setupTransitionStartIndex = ghostPath.reversalSampleIndex;
    while (
      setupTransitionStartIndex > 0 &&
      ghostPath.maneuverSamples[setupTransitionStartIndex - 1]?.gear ===
        "stopped"
    ) {
      setupTransitionStartIndex -= 1;
    }
    if (hasReversed) {
      let distanceCursor = ghostPath.reversalSampleIndex;
      let referenceDistanceM = 0;
      const actualDistanceM =
        maneuverDistanceAfterReversalMRef.current;
      for (
        let index = ghostPath.reversalSampleIndex + 1;
        index < ghostPath.maneuverSamples.length;
        index += 1
      ) {
        const previous = ghostPath.maneuverSamples[index - 1];
        const sample = ghostPath.maneuverSamples[index];
        const segmentDistanceM = Math.hypot(
          sample.state.truckRearAxle.x -
            previous.state.truckRearAxle.x,
          sample.state.truckRearAxle.y -
            previous.state.truckRearAxle.y,
        );
        if (segmentDistanceM <= 1e-6) {
          if (
            sample.gear === "stopped" &&
            Math.abs(
              displayedWheel - sample.steeringWheelDeg,
            ) <= 7
          ) {
            distanceCursor = index;
            continue;
          }
          break;
        }
        if (
          referenceDistanceM + segmentDistanceM >
          actualDistanceM + 0.02
        ) {
          break;
        }
        referenceDistanceM += segmentDistanceM;
        distanceCursor = index;
      }
      maneuverGuideSampleIndexRef.current = distanceCursor;
    } else if (setupReached) {
      // The stopped samples between the setup handoff and reversal describe
      // how long a driver needs to turn the wheel at the configured maximum
      // rate. They are not different geometric targets: the rig pose is
      // unchanged throughout the transition. Show the final reversal
      // setpoint while stopped instead of making the marker walk through
      // those implementation samples as the driver follows it.
      maneuverGuideSampleIndexRef.current = Math.max(
        maneuverGuideSampleIndexRef.current,
        Math.max(0, setupTransitionStartIndex - 1),
        Math.max(0, ghostPath.reversalSampleIndex - 1),
      );
    } else {
      const minimumIndex = maneuverGuideSampleIndexRef.current;
      const maximumIndex = Math.min(
        ghostPath.maneuverSamples.length - 1,
        minimumIndex + 180,
      );
      let closestIndex = minimumIndex;
      let closestCost = Number.POSITIVE_INFINITY;
      for (let index = minimumIndex; index <= maximumIndex; index += 1) {
        const sample = ghostPath.maneuverSamples[index];
        const positionError = Math.hypot(
          sample.state.truckRearAxle.x - displayedState.truckRearAxle.x,
          sample.state.truckRearAxle.y - displayedState.truckRearAxle.y,
        );
        const truckHeadingError = Math.abs(
          normalizeAngle(
            sample.state.truckHeadingRad -
              displayedState.truckHeadingRad,
          ),
        );
        const trailerHeadingError = Math.abs(
          normalizeAngle(
            sample.state.trailerHeadingRad -
              displayedState.trailerHeadingRad,
          ),
        );
        const gearMismatch =
          direction !== 0 &&
          sample.gear !== "stopped" &&
          (direction > 0
            ? sample.gear !== "forward"
            : sample.gear !== "reverse")
            ? 1.5
            : 0;
        const cost =
          positionError +
          truckHeadingError * 0.8 +
          trailerHeadingError * 0.65 +
          gearMismatch;
        if (
          cost < closestCost - 1e-6 ||
          (Math.abs(cost - closestCost) <= 1e-6 &&
            index > closestIndex)
        ) {
          closestCost = cost;
          closestIndex = index;
        }
      }
      if (closestCost < 1.4 || closestIndex === minimumIndex) {
        maneuverGuideSampleIndexRef.current = closestIndex;
      }
    }
    maneuverGuideSampleIndex = Math.min(
      ghostPath.maneuverSamples.length - 1,
      maneuverGuideSampleIndexRef.current + 1,
    );
    maneuverGuideSample =
      ghostPath.maneuverSamples[maneuverGuideSampleIndex];
    const previousManeuverSample =
      ghostPath.maneuverSamples[
        Math.max(0, maneuverGuideSampleIndex - 1)
      ];
    const guideDeltaSeconds =
      maneuverGuideSample.timeSeconds -
      previousManeuverSample.timeSeconds;
    maneuverGuideMotionRef.current = {
      gear: maneuverGuideSample.gear,
      speedMps:
        guideDeltaSeconds > 1e-6
          ? Math.hypot(
              maneuverGuideSample.state.truckRearAxle.x -
                previousManeuverSample.state.truckRearAxle.x,
              maneuverGuideSample.state.truckRearAxle.y -
                previousManeuverSample.state.truckRearAxle.y,
            ) / guideDeltaSeconds
          : 0,
    };
  } else {
    maneuverGuideMotionRef.current = null;
  }
  const maneuverGuideSteeringTarget = maneuverGuideSample
    ? computeGuidedDemoSteeringTarget(
        {
          plannedWheelDeg:
            maneuverGuideSample.steeringWheelDeg,
          reactiveWheelDeg: hasReversed
            ? correctedManeuverSteeringTarget(
                displayedState,
                ghostPath.maneuverSamples,
                maneuverGuideSampleIndexRef.current,
                rigConfig,
              )
            : maneuverGuideSample.steeringWheelDeg,
          demoActive: guidedDemoActive,
        },
        guidedDemoSteeringTargetStateRef.current,
      )
    : undefined;
  if (guidedDemoActive && maneuverGuideSteeringTarget) {
    guidedDemoSteeringTargetStateRef.current =
      maneuverGuideSteeringTarget.state;
  }
  const maneuverGuideWheelTargetDeg =
    maneuverGuideSteeringTarget?.targetWheelDeg;
  const rawGuideWheelTargetDeg = recoveryActive
    ? (recoveryControl?.steeringWheelDeg ?? 0)
    : maneuverGuideWheelTargetDeg !== undefined
      ? maneuverGuideWheelTargetDeg
    : hasReversed
      ? backingGuideWheelDeg
      : setupReached
        ? (ghostPath.backingSteeringWheelDeg[0] ?? 0)
        : setupGuideWheelDeg;
  useLayoutEffect(() => {
    rawGuideWheelTargetDegRef.current = rawGuideWheelTargetDeg;
  }, [rawGuideWheelTargetDeg]);
  const guideWheelTargetDeg = guidedDemoActive
    ? smoothGuideWheelTargetDegRef.current
    : rawGuideWheelTargetDeg;
  const guideGear = recoveryActive
    ? recoveryControl?.gear
    : setupReached &&
        !hasReversed &&
        maneuverGuideSample?.gear === "stopped" &&
        Math.abs(displayedWheel - guideWheelTargetDeg) < 20
      ? "reverse"
    : maneuverGuideSample?.gear === "stopped"
      ? "stopped"
      : maneuverGuideSample?.gear;
  const guideWheelMarkerVisible =
    !replaying &&
    !attemptCompleted &&
    !tutorialActive &&
    (mode === "guided" || recoveryActive);
  const guideTargetProgress = clamp(
    Math.abs(guideWheelTargetDeg) / steeringWheelLimit,
    0,
    1,
  );
  const guideTargetDirection = guideWheelTargetDeg < 0 ? 1 : -1;
  const guideTargetAngle =
    -Math.PI / 2 +
    guideTargetDirection * Math.PI * 3 * guideTargetProgress;
  const guideTargetRadius =
    0.356 + (0.466 - 0.356) * guideTargetProgress;
  const guideMarkerStyle = {
    left: `${50 + Math.cos(guideTargetAngle) * guideTargetRadius * 100}%`,
    top: `${50 + Math.sin(guideTargetAngle) * guideTargetRadius * 100}%`,
  };
  const guideTargetTurns = Math.abs(guideWheelTargetDeg / 360);
  const guideTargetLabel =
    guideTargetTurns < 0.06
      ? "centred"
      : `${guideTargetTurns.toFixed(2)}× ${guideWheelTargetDeg > 0 ? "left" : "right"}`;
  const placementError = computeTrailerPlacementError(
    displayedState,
    scenario.targetPose,
    rigConfig,
  );
  const rearTargetErrorM = trailerRearTargetErrorM(
    displayedState,
    scenario,
    rigConfig,
  );
  const rearClearanceM = trailerRearClearanceM(
    displayedState,
    scenario,
    rigConfig,
  );
  const fullTrailerInsidePad = trailerInsidePad(
    displayedState,
    scenario,
    rigConfig,
  );
  const placementIsReady =
    !scenario.tutorial &&
    fullTrailerInsidePad &&
    rearTargetErrorM <= MAXIMUM_PARKED_POSITION_ERROR_M &&
    Math.abs(radiansToDegrees(placementError.headingRad)) <=
      MAXIMUM_PARKED_HEADING_ERROR_DEG;
  const readyToFinish = placementIsReady && direction === 0;

  const phase = tutorialActive
    ? `Tutorial ${tutorialStep + 1} of 4`
    : recoveryActive
      ? "Guided recovery"
      : ghostPath.plannerFailure
        ? "Guidance unavailable"
      : !hasReversed
        ? setupReached
          ? "Setup ready"
          : "Set up the rig"
        : readyToFinish
          ? "Placement ready"
          : placementIsReady
            ? "Stop here"
            : maneuverGuideSample?.phase === "pull-up"
              ? "Planned pull-forward"
              : maneuverGuideSample?.phase === "final-backing"
                ? "Final back-in"
            : Math.abs(getArticulationAngleRad(displayedState)) >
                degreesToRadians(20)
              ? "Chase the trailer"
              : "Build the angle";

  const cue = (() => {
    if (!cuesOn && !tutorialActive) {
      return "Coaching cues are off. Use the trailer path and hitch angle as your references.";
    }
    if (tutorialActive) {
      return [
        "Grab the wheel at the bottom or top and trace a circle. Keep holding for multiple turns.",
        "Center the wheel, then tap Reverse. Tap Stop to halt the rig.",
        "Grip the bottom, turn the wheel, and tap Reverse to create trailer angle.",
        "Grip the top and chase the trailer until the hitch angle returns near zero.",
      ][tutorialStep] ?? "Tutorial complete.";
    }
    if (ghostPath.plannerFailure) {
      return `${ghostPath.plannerFailure} Free driving and guided recovery remain available; adjust the rig or campsite geometry to regenerate coaching.`;
    }
    if (recoveryActive) {
      if (!recoveryControl || !recoveryPlan) {
        return "Hold still while the recovery guide establishes the next safe move.";
      }
      const wheelTurns = Math.abs(
        recoveryControl.steeringWheelDeg / 360,
      );
      const wheelInstruction =
        wheelTurns < 0.06
          ? "centre the wheel"
          : `turn the wheel ${recoveryControl.steeringWheelDeg > 0 ? "left" : "right"} to ${wheelTurns.toFixed(1)} turns`;
      return `Step ${recoveryControlIndex + 1} of ${recoveryPlan.controls.length}: ${wheelInstruction}, then tap ${recoveryControl.gear === "forward" ? "Forward" : "Reverse"}. Tap Stop when the next step appears.`;
    }
    if (readyToFinish) {
      return "The entire trailer is on the pad and its rear is at the target. Finish the attempt.";
    }
    if (placementIsReady) {
      return "The entire trailer is on the pad and its rear is at the target. Tap Stop here.";
    }
    if (hasReversed && maneuverGuideSample) {
      const targetTurns = Math.abs(guideWheelTargetDeg / 360);
      const wheelInstruction =
        targetTurns < 0.06
          ? "centre the wheel"
          : `turn the wheel ${guideWheelTargetDeg > 0 ? "left" : "right"} to ${targetTurns.toFixed(2)} turns`;
      if (guideGear === "stopped") {
        return `Stop and ${wheelInstruction}. Keep the rig still until the guide marker settles.`;
      }
      if (guideGear === "forward") {
        return `${wheelInstruction}, then tap Forward for the planned pull-forward. Tap Stop when the coach asks for the next steering position.`;
      }
      return `${wheelInstruction}, then tap Reverse and keep the trailer rear in the coach corridor.`;
    }
    if (!hasReversed) {
      if (setupReached) {
        const targetTurns = Math.abs(guideWheelTargetDeg / 360);
        if (
          guideGear === "stopped" &&
          Math.abs(displayedWheel - guideWheelTargetDeg) >= 20
        ) {
          return `Setup looks good. Stop and turn the wheel ${guideWheelTargetDeg > 0 ? "left" : "right"} to ${targetTurns.toFixed(2)} turns before reversing.`;
        }
        return "Setup looks good. Tap Reverse to begin the planned back-in.";
      }
      if (Math.abs(setupGuideWheelDeg) < 20) {
        return "Go slowly past the entrance with the wheel centred. The dashed line follows the trailer rear.";
      }
      if (
        Math.sign(setupGuideWheelDeg) === -scenario.sideSign
      ) {
        return `Begin the scoop with a modest turn away from the ${scenario.side} side campsite.`;
      }
      return `Steer gently back toward the ${scenario.side} side campsite so the truck is nearly straight and the trailer favors the entrance.`;
    }
    const targetTurns = Math.abs(backingGuideWheelDeg / 360);
    const targetDirection =
      backingGuideWheelDeg > 0
        ? "left"
        : backingGuideWheelDeg < 0
          ? "right"
          : "centre";
    const wheelDifference = Math.abs(
      displayedWheel - backingGuideWheelDeg,
    );
    const grip = backingGuideProgress < 0.22 ? "bottom" : "top";
    if (wheelDifference > 42) {
      return targetTurns < 0.06
        ? `Re-grip at the ${grip} and centre the wheel. Keep creeping and watch the trailer rear.`
        : `Re-grip at the ${grip} and aim for ${targetTurns.toFixed(2)} turns ${targetDirection}. Keep the trailer rear on the coach path.`;
    }
    if (
      Math.abs(getArticulationAngleRad(displayedState)) >
      degreesToRadians(20)
    ) {
      return `Hold near ${targetTurns.toFixed(2)} turns ${targetDirection} and keep chasing. Pull forward if the rear leaves the corridor.`;
    }
    return `Hold near ${targetTurns.toFixed(2)} turns ${targetDirection} and creep slowly. Correct early, before the path tightens.`;
  })();

  const dispatchGuidedDemoKey = useCallback(
    (
      target: Window | HTMLElement,
      type: "keydown" | "keyup",
      code: "ArrowLeft" | "ArrowRight",
    ) => {
      target.dispatchEvent(
        new KeyboardEvent(type, {
          key: code,
          code,
          bubbles: true,
          cancelable: true,
        }),
      );
    },
    [],
  );

  const setGuidedDemoDriveDirection = useCallback(
    (
      nextDirection: -1 | 0 | 1,
      useFastMotion = guidedDemoFast,
    ) => {
      const currentDirection =
        guidedDemoDriveDirectionRef.current;
      if (
        currentDirection === nextDirection &&
        guidedDemoDriveFastRef.current ===
          (nextDirection !== 0 && useFastMotion)
      ) {
        return;
      }
      guidedDemoDriveDirectionRef.current = nextDirection;
      guidedDemoDriveFastRef.current =
        nextDirection !== 0 && useFastMotion;
      applyDriveMotion(nextDirection, useFastMotion);
    },
    [applyDriveMotion, guidedDemoFast],
  );

  const setGuidedDemoSteeringCode = useCallback(
    (nextCode: "ArrowLeft" | "ArrowRight" | null) => {
      const currentCode =
        guidedDemoHeldSteeringCodeRef.current;
      if (currentCode === nextCode) return;
      const steeringControl = steeringWheelHitboxRef.current;
      if (!steeringControl) return;
      if (currentCode) {
        dispatchGuidedDemoKey(
          steeringControl,
          "keyup",
          currentCode,
        );
      }
      guidedDemoHeldSteeringCodeRef.current = nextCode;
      if (nextCode) {
        dispatchGuidedDemoKey(
          steeringControl,
          "keydown",
          nextCode,
        );
      }
    },
    [dispatchGuidedDemoKey],
  );

  const stopGuidedDemo = useCallback(
    (message?: string) => {
      guidedDemoActiveRef.current = false;
      setGuidedDemoSteeringCode(null);
      setGuidedDemoDriveDirection(0);
      setGuidedDemoActive(false);
      if (message) setAnnouncement(message);
    },
    [setGuidedDemoDriveDirection, setGuidedDemoSteeringCode],
  );

  const startGuidedDemo = useCallback(() => {
    stopGuidedDemo();
    setMode("guided");
    setGhostOn(true);
    setPredictionOn(true);
    setCuesOn(true);
    setTutorialActive(false);
    setActivePanel(null);
    restartAttempt();
    setAssisted(true);
    guidedDemoActiveRef.current = true;
    setGuidedDemoActive(true);
    setAnnouncement(
      `Guided demo started at ${guidedDemoFast ? "fast" : "creep"} speed. It is following the live wheel marker and motion cues.`,
    );
  }, [guidedDemoFast, restartAttempt, stopGuidedDemo]);

  useEffect(() => {
    guidedDemoActiveRef.current = guidedDemoActive;
  }, [guidedDemoActive]);

  useLayoutEffect(() => {
    guidedDemoGuidanceRef.current = {
      targetWheelDeg: guideWheelTargetDeg,
      gear: guideGear,
      placementIsReady,
      readyToFinish,
      incident: Boolean(incident),
      attemptCompleted,
    };
  }, [
    attemptCompleted,
    guideGear,
    guideWheelTargetDeg,
    incident,
    placementIsReady,
    readyToFinish,
  ]);

  const runGuidedDemoControlStep = useCallback(() => {
    if (!guidedDemoActiveRef.current) return;
    const guidance = guidedDemoGuidanceRef.current;
    if (guidance.incident) {
      stopGuidedDemo(
        "Guided demo stopped because the rig reached an incident.",
      );
      return;
    }
    if (guidance.attemptCompleted) {
      stopGuidedDemo();
      return;
    }
    if (guidance.placementIsReady || guidance.readyToFinish) {
      stopGuidedDemo(
        "Guided demo complete. The live steering and motion cues placed the trailer without bypassing the simulator.",
      );
      return;
    }

    const control = computeGuidedDemoControl({
      currentWheelDeg: wheelDegRef.current,
      targetWheelDeg: guidance.targetWheelDeg,
      rawTargetWheelDeg: rawGuideWheelTargetDegRef.current,
      gear: guidance.gear,
      previousMovingGear:
        guidedDemoPreviousMovingGearRef.current,
      fastRequested: guidedDemoFast,
    });
    guidedDemoSpeedScaleRef.current = control.speedScale;
    guidedDemoPreviousMovingGearRef.current =
      control.nextMovingGear;
    const nextSteeringCode =
      control.steeringDirection === 0
        ? null
        : control.steeringDirection > 0
          ? "ArrowLeft"
          : "ArrowRight";
    setGuidedDemoSteeringCode(nextSteeringCode);
    setGuidedDemoDriveDirection(
      control.driveDirection,
      control.fastMotion,
    );
  }, [
    guidedDemoFast,
    setGuidedDemoDriveDirection,
    setGuidedDemoSteeringCode,
    stopGuidedDemo,
  ]);

  useLayoutEffect(() => {
    if (!guidedDemoActive) {
      guidedDemoControlStepRef.current = () => undefined;
      guidedDemoReleaseSteeringRef.current = () => undefined;
      return;
    }
    guidedDemoControlStepRef.current = runGuidedDemoControlStep;
    guidedDemoReleaseSteeringRef.current = () => {
      setGuidedDemoSteeringCode(null);
    };
    runGuidedDemoControlStep();
    return () => {
      guidedDemoControlStepRef.current = () => undefined;
      guidedDemoReleaseSteeringRef.current = () => undefined;
      setGuidedDemoSteeringCode(null);
      setGuidedDemoDriveDirection(0);
    };
  }, [
    guidedDemoActive,
    runGuidedDemoControlStep,
    setGuidedDemoDriveDirection,
    setGuidedDemoSteeringCode,
  ]);

  const bestForCurrent = history
    .filter(
      (item) =>
        item.success &&
        !item.assisted &&
        item.collisions === 0 &&
        item.difficulty === difficulty &&
        item.side === side &&
        item.mode === mode &&
        item.rigName === rigName,
    )
    .sort((a, b) => b.score - a.score)[0];

  const openRigPanel = () => {
    stopMotion();
    setRigDraft(customRig);
    setRigSelectionDraft(rigSelection);
    setMaxSteeringWheelTurnsPerSecondDraft(
      maxSteeringWheelTurnsPerSecond,
    );
    setActivePanel("rig");
  };
  const rigDraftForDisplay =
    rigSelectionDraft === "custom"
      ? rigDraft
      : RIG_PRESET_FORMS[rigSelectionDraft];

  const rememberWelcome = () => {
    try {
      window.localStorage.setItem(WELCOME_KEY, "seen");
    } catch {
      // The welcome can still be dismissed when storage is unavailable.
    }
  };

  return (
    <main
      className="app-shell"
      data-ready={settingsLoaded && historyLoaded ? "true" : "false"}
      data-guided-demo-active={guidedDemoActive ? "true" : "false"}
      data-guide-gear={guideGear ?? "none"}
      data-drive-direction={
        direction === 1
          ? "forward"
          : direction === -1
            ? "reverse"
            : "stopped"
      }
      data-drive-speed={fastDriving ? "fast" : "creep"}
      data-placement-error-m={rearTargetErrorM.toFixed(3)}
      data-rear-clearance-m={rearClearanceM.toFixed(3)}
      data-trailer-envelope-inside-pad={
        fullTrailerInsidePad ? "true" : "false"
      }
    >
      <header className="app-header">
        <div className="topbar">
          <div className="brand-lockup">
            <div className="brand-mark" aria-hidden="true">
              BC
            </div>
            <div>
              <p className="brand-name">Backing Coach</p>
              <p className="brand-subtitle">
                Practice the geometry before you reach the campsite.
              </p>
            </div>
          </div>
          <nav className="top-actions" aria-label="Application">
            <button
              className="quiet-button"
              type="button"
              onClick={() => {
                stopGuidedDemo();
                stopMotion();
                setTutorialActive(true);
                setTutorialStep(0);
                setActivePanel(null);
              }}
            >
              Tutorial
            </button>
            <button
              className="quiet-button"
              type="button"
              onClick={() => {
                stopGuidedDemo();
                stopMotion();
                setActivePanel("history");
              }}
            >
              History
            </button>
            <button
              className="quiet-button"
              type="button"
              onClick={() => {
                stopGuidedDemo();
                openRigPanel();
              }}
            >
              Rig setup
            </button>
            <button
              className="primary-button compact"
              type="button"
              onClick={() => {
                stopGuidedDemo();
                restartAttempt();
              }}
            >
              New attempt
            </button>
          </nav>
        </div>

        <section className="setup-ribbon" aria-label="Practice setup">
        <label className="ribbon-select ribbon-select-mode">
          <span>Mode</span>
          <select
            aria-label="Training mode"
            value={mode}
            disabled={guidedDemoActive}
            onChange={(event) =>
              changeMode(event.target.value as TrainingMode)
            }
          >
            <option value="guided">Guided</option>
            <option value="unassisted">Unassisted</option>
          </select>
        </label>
        <label className="ribbon-select ribbon-select-difficulty">
          <span>Level</span>
          <select
            aria-label="Difficulty"
            value={difficulty}
            disabled={guidedDemoActive}
            onChange={(event) =>
              setDifficulty(event.target.value as Difficulty)
            }
          >
            {(["learn", "practice", "challenge"] as const).map(
              (item) => (
                <option value={item} key={item}>
                  {DIFFICULTY_LABELS[item]}
                </option>
              ),
            )}
          </select>
        </label>
        <label className="ribbon-select ribbon-select-side">
          <span>Site</span>
          <select
            aria-label="Campsite side"
            value={side}
            disabled={guidedDemoActive}
            onChange={(event) =>
              setSide(event.target.value as BackingSide)
            }
          >
            <option value="passenger">Passenger side</option>
            <option value="driver">Driver side</option>
          </select>
        </label>
        <div className="ribbon-spacer" />
        <p className="rig-chip" title={rigName}>
          <span aria-hidden="true">●</span> {rigName}
        </p>
        <div className="ribbon-actions">
          <label className="ribbon-select ribbon-select-speed">
            <span>Speed</span>
            <select
              aria-label="Guided demo speed"
              value={guidedDemoFast ? "fast" : "creep"}
              disabled={guidedDemoActive}
              onChange={(event) =>
                setGuidedDemoFast(event.target.value === "fast")
              }
            >
              <option value="creep">Creep</option>
              <option value="fast">Fast</option>
            </select>
          </label>
          <button
            className={`demo-toggle${guidedDemoActive ? " active" : ""}`}
            type="button"
            aria-pressed={guidedDemoActive}
            aria-label={
              guidedDemoActive
                ? "Stop guided demo"
                : "Watch guided demo"
            }
            disabled={tutorialActive || replaying || attemptCompleted}
            onClick={() =>
              guidedDemoActive
                ? stopGuidedDemo(
                    "Guided demo stopped. Manual control is ready.",
                  )
                : startGuidedDemo()
            }
          >
            <span className="wide-copy">
              {guidedDemoActive
                ? "Stop guided demo"
                : "Watch guided demo"}
            </span>
            <span className="compact-copy" aria-hidden="true">
              {guidedDemoActive ? "Stop demo" : "Demo"}
            </span>
          </button>
          <button
            className="details-toggle"
            type="button"
            aria-label={
              controlsExpanded ? "Hide details" : "Show details"
            }
            aria-expanded={controlsExpanded}
            aria-controls="driving-controls"
            onClick={() => setControlsExpanded((value) => !value)}
          >
            <span className="wide-copy">
              {controlsExpanded ? "Hide details" : "Show details"}
            </span>
            <span className="compact-copy" aria-hidden="true">
              Details
            </span>
            <span className="details-chevron" aria-hidden="true">
              ⌄
            </span>
          </button>
          <button
            className="text-button"
            type="button"
            disabled={tutorialActive || replaying || attemptCompleted}
            onClick={finishAttempt}
          >
            <span className="wide-copy">End & review</span>
            <span className="compact-copy" aria-hidden="true">
              Review
            </span>
          </button>
        </div>
        </section>
      </header>

      <section
        className={`workspace ${controlsExpanded ? "controls-expanded" : "controls-collapsed"}`}
      >
        <div className="simulator-card">
          <div className="simulator-status">
            <div>
              <p className="eyebrow">{phase}</p>
              <p className="status-copy">{cue}</p>
            </div>
            <div className="run-readouts" aria-label="Attempt status">
              <span>{formatTime(elapsedSeconds)}</span>
              <span>{pullUps} pull-up{pullUps === 1 ? "" : "s"}</span>
              {collisions > 0 ? (
                <span>{collisions} contact{collisions === 1 ? "" : "s"}</span>
              ) : null}
              {assisted ? <span className="assisted-badge">Assisted</span> : null}
              {guidedDemoActive ? (
                <span className="demo-badge">
                  Live demo · {guidedDemoFast ? "fast" : "creep"}
                </span>
              ) : null}
            </div>
          </div>

          <div className="canvas-wrap">
            <canvas
              ref={canvasRef}
              className="world-canvas"
              data-vehicle-style={rigSelection === "gx550" ? "suv" : "pickup"}
              role="img"
              aria-label={`Top-down ${SIDE_LABELS[side].toLowerCase()} campsite. Road is vertical and initial backing travels down the screen. Coach and prediction paths continuously track the trailer rear center. Hitch angle ${hitchAngleDeg.toFixed(0)} degrees, ${risk.toLowerCase()} risk.`}
            />
            <section
              className={`driving-wheel-overlay wheel-overlay-${side === "driver" ? "right" : "left"}`}
              aria-label="Steering control"
            >
              <div className="card-heading-row">
                <div>
                  <p className="eyebrow">Direct steering</p>
                  <h2>Grab the wheel</h2>
                </div>
              </div>
              <div
                ref={steeringWheelHitboxRef}
                className="steering-wheel-hitbox"
                role="slider"
                tabIndex={guidedDemoActive ? -1 : 0}
                aria-label="Steering wheel"
                aria-disabled={guidedDemoActive}
                aria-valuemin={steeringWheelMinimum}
                aria-valuemax={steeringWheelLimit}
                aria-valuenow={Math.round(wheelDeg)}
                aria-valuetext={`${wheelDeg > 0 ? "left" : wheelDeg < 0 ? "right" : "centred"}, ${steeringWheelTurns.toFixed(1)} of ${steeringWheelLimitTurns.toFixed(1)} turns${guideWheelMarkerVisible ? `; guide target ${guideTargetLabel}` : ""}`}
                data-guide-visible={guideWheelMarkerVisible}
                data-guide-target-deg={Math.round(guideWheelTargetDeg)}
                data-guide-gear={guideGear ?? "stopped"}
                data-guide-phase={maneuverGuideSample?.phase ?? "setup"}
                onPointerDown={onWheelPointerDown}
                onPointerMove={onWheelPointerMove}
                onPointerUp={releaseWheel}
                onPointerCancel={releaseWheel}
                onLostPointerCapture={() => {
                  dragRef.current = null;
                }}
                onKeyDown={(event) => {
                  if (
                    guidedDemoActiveRef.current &&
                    event.nativeEvent.isTrusted
                  ) {
                    return;
                  }
                  if (event.key === "ArrowLeft") {
                    event.preventDefault();
                    if (
                      !event.nativeEvent.isTrusted &&
                      guidedDemoActiveRef.current
                    ) {
                      steeringKeyDirectionRef.current = 1;
                    } else {
                      setWheel(wheelDegRef.current + 12);
                    }
                  } else if (event.key === "ArrowRight") {
                    event.preventDefault();
                    if (
                      !event.nativeEvent.isTrusted &&
                      guidedDemoActiveRef.current
                    ) {
                      steeringKeyDirectionRef.current = -1;
                    } else {
                      setWheel(wheelDegRef.current - 12);
                    }
                  } else if (event.key === "Home") {
                    event.preventDefault();
                    setWheel(0);
                  }
                }}
                onKeyUp={(event) => {
                  if (
                    !event.nativeEvent.isTrusted &&
                    guidedDemoHeldSteeringCodeRef.current ===
                      event.key
                  ) {
                    event.preventDefault();
                    steeringKeyDirectionRef.current = 0;
                  }
                }}
                onBlur={() => {
                  if (!guidedDemoActiveRef.current) {
                    steeringKeyDirectionRef.current = 0;
                  }
                }}
              >
                <canvas
                  ref={wheelSpiralRef}
                  className="wheel-wrap-spiral"
                  width={160}
                  height={160}
                  data-turns={steeringWheelTurns.toFixed(1)}
                  data-direction={
                    wheelDeg > 0
                      ? "left"
                      : wheelDeg < 0
                        ? "right"
                        : "centred"
                  }
                  data-wrap={
                    steeringWheelTurns >= 1 ? "second" : "first"
                  }
                  aria-hidden="true"
                />
                {guideWheelMarkerVisible ? (
                  <span
                    className="wheel-guide-marker"
                    style={guideMarkerStyle}
                    aria-hidden="true"
                  />
                ) : null}
                <div
                  className="steering-wheel"
                  style={{ transform: `rotate(${-wheelDeg}deg)` }}
                >
                  <span className="wheel-hub" />
                  <span className="wheel-spoke spoke-one" />
                  <span className="wheel-spoke spoke-two" />
                  <span className="wheel-spoke spoke-three" />
                  <span className="wheel-top-mark" />
                </div>
                <span
                  className={`wheel-turn-counter${wheelDeg > 0 ? " left" : wheelDeg < 0 ? " right" : ""}`}
                  aria-hidden="true"
                >
                  {wheelDeg > 0 ? "↺" : wheelDeg < 0 ? "↻" : "•"}{" "}
                  {steeringWheelTurns.toFixed(1)}×
                </span>
              </div>
              <button
                className="wheel-centre-button"
                type="button"
                disabled={guidedDemoActive}
                onClick={() => setWheel(0)}
                aria-label="Centre steering wheel"
                title="Centre steering wheel"
              >
                C
              </button>
              {guideWheelMarkerVisible ? (
                <p className="wheel-guide-readout">
                  <i aria-hidden="true" />
                  Guide wheel <strong>{guideTargetLabel}</strong>
                </p>
              ) : null}
              <div
                className="road-wheel-indicator"
                role="img"
                aria-label={`Road wheels ${Math.abs(roadWheelDeg).toFixed(1)} degrees ${roadWheelDeg > 0 ? "left" : roadWheelDeg < 0 ? "right" : "straight"}`}
                data-angle-deg={roadWheelDeg.toFixed(1)}
                data-direction={
                  roadWheelDeg > 0
                    ? "left"
                    : roadWheelDeg < 0
                      ? "right"
                      : "straight"
                }
              >
                <span className="road-wheel-axle" aria-hidden="true">
                  <i
                    className="road-wheel-tire"
                    style={{ transform: `rotate(${-roadWheelDeg}deg)` }}
                  />
                  <i
                    className="road-wheel-tire"
                    style={{ transform: `rotate(${-roadWheelDeg}deg)` }}
                  />
                </span>
                <span>
                  Road wheels{" "}
                  <strong>
                    {Math.abs(roadWheelDeg).toFixed(1)}°{" "}
                    {roadWheelDeg > 0
                      ? "left"
                      : roadWheelDeg < 0
                        ? "right"
                        : "straight"}
                  </strong>
                </span>
              </div>
              <div
                className="touch-drive-controls"
                aria-label="Drive controls"
              >
                <div
                  className="drive-direction-buttons"
                  role="group"
                  aria-label="Drive direction"
                >
                  <button
                    type="button"
                    aria-label="Drive forward"
                    aria-pressed={direction === 1}
                    disabled={
                      guidedDemoActive ||
                      Boolean(activePanel) ||
                      Boolean(incident) ||
                      replaying ||
                      attemptCompleted
                    }
                    onClick={() => selectManualDirection(1)}
                  >
                    <span aria-hidden="true">↑</span>
                    Forward
                  </button>
                  <button
                    className="drive-stop"
                    type="button"
                    aria-label="Stop driving"
                    aria-pressed={direction === 0}
                    disabled={
                      guidedDemoActive ||
                      Boolean(activePanel) ||
                      replaying ||
                      attemptCompleted
                    }
                    onClick={() => {
                      stopMotion();
                      setAnnouncement("Motion stopped.");
                    }}
                  >
                    Stop
                  </button>
                  <button
                    type="button"
                    aria-label="Drive reverse"
                    aria-pressed={direction === -1}
                    disabled={
                      guidedDemoActive ||
                      Boolean(activePanel) ||
                      Boolean(incident) ||
                      replaying ||
                      attemptCompleted
                    }
                    onClick={() => selectManualDirection(-1)}
                  >
                    <span aria-hidden="true">↓</span>
                    Reverse
                  </button>
                </div>
                <div
                  className="drive-speed-buttons"
                  role="group"
                  aria-label="Drive speed"
                >
                  <button
                    type="button"
                    aria-label="Creep speed"
                    aria-pressed={
                      guidedDemoActive
                        ? !guidedDemoFast
                        : !manualFastSelected
                    }
                    disabled={
                      guidedDemoActive ||
                      Boolean(activePanel) ||
                      replaying ||
                      attemptCompleted
                    }
                    onClick={() => selectManualSpeed(false)}
                  >
                    Creep
                  </button>
                  <button
                    type="button"
                    aria-label="Fast speed"
                    aria-pressed={
                      guidedDemoActive
                        ? guidedDemoFast
                        : manualFastSelected
                    }
                    disabled={
                      guidedDemoActive ||
                      Boolean(activePanel) ||
                      replaying ||
                      attemptCompleted
                    }
                    onClick={() => selectManualSpeed(true)}
                  >
                    Fast
                  </button>
                </div>
              </div>
            </section>
            <div className="canvas-legend" aria-hidden="true">
              <span><i className="legend-line ghost" /> Coach rear</span>
              {recoveryActive ? (
                <span><i className="legend-line recovery" /> Recovery route</span>
              ) : (
                <span><i className="legend-line prediction" /> Rear prediction</span>
              )}
              {hasReversed ? (
                <span><i className="legend-line actual" /> Your rear path</span>
              ) : null}
            </div>
            {readyToFinish && !replaying && !attemptCompleted ? (
              <button
                className="finish-floating"
                type="button"
                onClick={finishAttempt}
              >
                Trailer aligned · Finish attempt
              </button>
            ) : null}
            {replaying ? (
              <div className="replay-dock">
                <button
                  type="button"
                  className="icon-button dark"
                  onClick={() => setReplayPlaying((value) => !value)}
                  aria-label={replayPlaying ? "Pause replay" : "Play replay"}
                >
                  {replayPlaying ? "Ⅱ" : "▶"}
                </button>
                <input
                  type="range"
                  min="0"
                  max={Math.max(0, framesRef.current.length - 1)}
                  value={replayIndex}
                  onChange={(event) =>
                    setReplayIndex(Number(event.target.value))
                  }
                  aria-label="Replay position"
                />
                <button
                  type="button"
                  className="quiet-button dark"
                  onClick={() => {
                    setReplaying(false);
                    setReplayPlaying(false);
                    setActivePanel("results");
                  }}
                >
                  Scorecard
                </button>
              </div>
            ) : null}
          </div>

          {incident ? (
            <div className="incident-banner" role="alert">
              <div>
                <p className="eyebrow">
                  {incident.type === "collision" ? "Contact" : "Hitch angle"}
                </p>
                <h3>{incident.title}</h3>
                <p>{incident.detail}</p>
              </div>
              <div className="incident-actions">
                <button
                  className="primary-button"
                  type="button"
                  onClick={guideRecovery}
                >
                  Guide a recovery
                </button>
                <button
                  className="secondary-button"
                  type="button"
                  onClick={rewindAttempt}
                >
                  Rewind
                </button>
                <button
                  className="quiet-button"
                  type="button"
                  onClick={restartAttempt}
                >
                  Restart
                </button>
              </div>
            </div>
          ) : null}
        </div>

        <aside
          className="control-rail"
          id="driving-controls"
          aria-label="Driving controls"
          hidden={!controlsExpanded}
        >
          <section className="telemetry-grid" aria-label="Live telemetry">
            <div className="telemetry-card">
              <p>Road wheels</p>
              <strong>{Math.abs(roadWheelDeg).toFixed(1)}°</strong>
              <span>{roadWheelDeg > 0 ? "left" : roadWheelDeg < 0 ? "right" : "straight"}</span>
            </div>
            <div className={`telemetry-card risk-${risk.toLowerCase()}`}>
              <p>Hitch angle</p>
              <strong>{hitchAngleDeg.toFixed(1)}°</strong>
              <span>{risk}</span>
            </div>
            <div className="telemetry-card">
              <p>Clearance</p>
              <strong>{formatInches(currentClearance)}</strong>
              <span>nearest obstacle</span>
            </div>
            <div className="telemetry-card">
              <p>Motion</p>
              <strong>{direction === 1 ? "↑" : direction === -1 ? "↓" : "—"}</strong>
              <span>{direction === 1 ? `forward · ${fastDriving ? "fast" : "creep"}` : direction === -1 ? `reverse · ${fastDriving ? "fast" : "creep"}` : "stopped"}</span>
            </div>
          </section>

          <section className="control-card aid-card">
            <div className="card-heading-row">
              <div>
                <p className="eyebrow">Training aids</p>
                <h2>See what matters</h2>
              </div>
            </div>
            <label className="toggle-row">
              <span>
                <strong>Coach path</strong>
                <small>Gradual scoop + rear-center back-in</small>
              </span>
              <input
                type="checkbox"
                checked={ghostOn}
                onChange={() => toggleAid(setGhostOn, ghostOn)}
              />
            </label>
            <label className="toggle-row">
              <span>
                <strong>Live prediction</strong>
                <small>Rear center if you hold this angle</small>
              </span>
              <input
                type="checkbox"
                checked={predictionOn}
                onChange={() => toggleAid(setPredictionOn, predictionOn)}
              />
            </label>
            <label className="toggle-row">
              <span>
                <strong>Hand cues</strong>
                <small>Bottom to turn, top to chase</small>
              </span>
              <input
                type="checkbox"
                checked={cuesOn}
                onChange={() => toggleAid(setCuesOn, cuesOn)}
              />
            </label>
            <label className="toggle-row">
              <span>
                <strong>Functional sound</strong>
                <small>Contact and completion only</small>
              </span>
              <input
                type="checkbox"
                checked={soundOn}
                onChange={() => setSoundOn((value) => !value)}
              />
            </label>
          </section>

          <section className="recovery-actions">
            <button
              className="secondary-button"
              type="button"
              onClick={guideRecovery}
              disabled={tutorialActive || replaying}
            >
              Guide a recovery
            </button>
            <button
              className="secondary-button"
              type="button"
              onClick={rewindAttempt}
              disabled={replaying}
            >
              Rewind 3 sec
            </button>
          </section>

          <p className="best-line">
            {bestForCurrent
              ? `Clean personal best · ${bestForCurrent.score}/100`
              : "Complete a clean run to set a personal best."}
          </p>
        </aside>
      </section>

      <div className="sr-only" aria-live="polite">
        {announcement}
      </div>

      {activePanel === "welcome" ? (
        <Modal title="Learn the movement before the campsite" eyebrow="Welcome to Backing Coach">
          <p className="modal-lede">
            The default rig is ready: a 2026 Lexus GX 550 and 2021 Expedition
            2.0. The F-150 preset remains available in Rig setup. Start with
            four fundamentals, or go directly to the guided campsite.
          </p>
          <div className="welcome-rig">
            <span>112.2″ truck wheelbase</span>
            <span>120″ hitch to trailer axle</span>
            <span>17.65:1 steering estimate</span>
          </div>
          <div className="modal-actions">
            <button
              className="primary-button"
              type="button"
              onClick={() => {
                rememberWelcome();
                setTutorialActive(true);
                setTutorialStep(0);
                setActivePanel(null);
              }}
            >
              Start 2-minute tutorial
            </button>
            <button
              className="secondary-button"
              type="button"
              onClick={() => {
                rememberWelcome();
                setTutorialActive(false);
                setActivePanel(null);
              }}
            >
              Start guided campsite
            </button>
          </div>
        </Modal>
      ) : null}

      {activePanel === "tutorialDone" ? (
        <Modal title="You have the fundamentals" eyebrow="Tutorial complete">
          <p className="modal-lede">
            You grabbed and re-gripped the wheel, backed straight, created
            trailer angle, and chased the trailer to straighten the rig.
          </p>
          <div className="tutorial-summary">
            <span>✓ Direct wheel control</span>
            <span>✓ Bottom-hand turn</span>
            <span>✓ Top-hand chase</span>
          </div>
          <div className="modal-actions">
            <button
              className="primary-button"
              type="button"
              onClick={() => {
                setTutorialActive(false);
                setActivePanel(null);
              }}
            >
              Start the campsite
            </button>
          </div>
        </Modal>
      ) : null}

      {activePanel === "rig" ? (
        <Modal
          title="Rig setup"
          eyebrow="Physics calibration"
          onClose={() => setActivePanel(null)}
          wide
        >
          <div className="rig-choice">
            {(["gx550", "f150"] as const).map((preset) => (
              <button
                key={preset}
                type="button"
                className={rigSelectionDraft === preset ? "selected" : ""}
                onClick={() => setRigSelectionDraft(preset)}
              >
                <strong>
                  {preset === "gx550" ? "GX 550 preset" : "F-150 preset"}
                </strong>
                <span>{RIG_PRESET_FORMS[preset].name}</span>
              </button>
            ))}
            <button
              type="button"
              className={rigSelectionDraft === "custom" ? "selected" : ""}
              onClick={() => setRigSelectionDraft("custom")}
            >
              <strong>Custom rig</strong>
              <span>One locally saved profile</span>
            </button>
          </div>
          <div className="form-grid">
            <label className="wide-field">
              Maximum guided steering rate
              <span className="input-with-unit">
                <input
                  type="number"
                  min="0.1"
                  max="2"
                  step="0.05"
                  value={maxSteeringWheelTurnsPerSecondDraft}
                  onChange={(event) =>
                    setMaxSteeringWheelTurnsPerSecondDraft(
                      Number(event.target.value),
                    )
                  }
                />
                <i>turns/s</i>
              </span>
            </label>
            <label className="wide-field">
              Rig profile name
              <input
                value={rigDraftForDisplay.name}
                onChange={(event) =>
                  setRigDraft((current) => ({
                    ...current,
                    name: event.target.value,
                  }))
                }
                disabled={rigSelectionDraft !== "custom"}
              />
            </label>
            {[
              ["wheelbaseIn", "Truck wheelbase", "in"],
              ["truckLengthIn", "Truck overall length", "in"],
              ["rearOverhangIn", "Rear axle to bumper", "in"],
              ["rearAxleToHitchIn", "Rear axle to hitch ball", "in"],
              ["truckWidthIn", "Truck body width", "in"],
              ["trailerHitchToAxleIn", "Trailer hitch to axle", "in"],
              ["trailerLengthIn", "Trailer overall length", "in"],
              ["trailerBodyFrontIn", "Axle to body front", "in"],
              ["trailerBodyWidthIn", "Trailer body width", "in"],
              ["trailerWidthIn", "Trailer overall width", "in"],
              ["steeringRatio", "Steering ratio", ":1"],
              ["roadWheelLockDeg", "Road-wheel lock", "°"],
            ].map(([key, label, unit]) => (
              <label key={key}>
                {label}
                <span className="input-with-unit">
                  <input
                    type="number"
                    min="1"
                    step="0.1"
                    value={
                      rigDraftForDisplay[key as keyof RigForm] as number
                    }
                    onChange={(event) =>
                      setRigDraft((current) => ({
                        ...current,
                        [key]: Number(event.target.value),
                      }))
                    }
                    disabled={rigSelectionDraft !== "custom"}
                  />
                  <i>{unit}</i>
                </span>
              </label>
            ))}
          </div>
          <p className="form-note">
            The coach path assumes the wheel can turn no faster than this rate;
            0.25 turns/s is the default. The preset uses metres and radians
            internally. Applying changes restarts the current attempt.
          </p>
          <div className="modal-actions">
            <button
              className="primary-button"
              type="button"
              onClick={() => {
                const appliedRate = finiteNumber(
                  maxSteeringWheelTurnsPerSecondDraft,
                  DEFAULT_MAX_STEERING_WHEEL_TURNS_PER_SECOND,
                  0.1,
                  2,
                );
                const appliedRig = rigSelectionDraft === "custom"
                  ? sanitizeRigForm(rigDraft)
                  : customRig;
                setMaxSteeringWheelTurnsPerSecond(appliedRate);
                setRigSelection(rigSelectionDraft);
                if (rigSelectionDraft === "custom") {
                  setRigDraft(appliedRig);
                  setCustomRig(appliedRig);
                }
                try {
                  window.localStorage.setItem(
                    SETTINGS_KEY,
                    JSON.stringify({
                      settingsVersion: SETTINGS_VERSION,
                      difficulty,
                      side,
                      mode,
                      ghostOn,
                      predictionOn,
                      cuesOn,
                      soundOn,
                      maxSteeringWheelTurnsPerSecond: appliedRate,
                      rigSelection: rigSelectionDraft,
                      customRig: appliedRig,
                    } satisfies SavedSettings),
                  );
                } catch {
                  // A private browser can reject storage; the simulator still works.
                }
                setActivePanel(null);
              }}
            >
              Apply rig
            </button>
            <button
              className="quiet-button"
              type="button"
              onClick={() => setRigDraft(DEFAULT_RIG_FORM)}
              disabled={rigSelectionDraft !== "custom"}
            >
              Restore custom defaults
            </button>
          </div>
        </Modal>
      ) : null}

      {activePanel === "history" ? (
        <Modal
          title="Practice history"
          eyebrow="Saved in this browser"
          onClose={() => setActivePanel(null)}
          wide
        >
          {history.length === 0 ? (
            <div className="empty-state">
              <strong>No attempts yet</strong>
              <p>Your scorecards will appear here after you review a run.</p>
            </div>
          ) : (
            <div className="history-list">
              {history.map((item) => (
                <article className="history-row" key={item.id}>
                  <div className={`history-score${item.success ? " success" : ""}`}>
                    {item.score}
                  </div>
                  <div className="history-main">
                    <div>
                      <strong>
                        {DIFFICULTY_LABELS[item.difficulty]} · {SIDE_LABELS[item.side]}
                      </strong>
                      {item.assisted ? <span className="assisted-badge">Assisted</span> : null}
                    </div>
                    <p>
                      {new Date(item.createdAt).toLocaleDateString()} · {item.mode} · {item.rigName}
                    </p>
                  </div>
                  <div className="history-metrics">
                    <span>{item.alignmentDeg.toFixed(1)}° alignment</span>
                    <span>{item.pullUps} pull-ups</span>
                  </div>
                </article>
              ))}
            </div>
          )}
          <div className="modal-actions">
            <button
              className="quiet-button danger-text"
              type="button"
              disabled={history.length === 0}
              onClick={() => setHistory([])}
            >
              Clear history
            </button>
          </div>
        </Modal>
      ) : null}

      {activePanel === "results" && result ? (
        <Modal
          title={result.success ? "Trailer placed" : "Attempt reviewed"}
          eyebrow={result.success ? "Run complete" : "Keep practising"}
          onClose={() => setActivePanel(null)}
          wide
        >
          <div className="result-hero">
            <div className={`result-score${result.success ? " success" : ""}`}>
              <strong>{result.score}</strong>
              <span>out of 100</span>
            </div>
            <div>
              <h3>
                {result.success
                  ? result.collisions > 0
                    ? "A complete placement after recovery."
                    : "A safe, complete placement."
                  : "The trailer is not fully inside the target yet."}
              </h3>
              <p>
                {result.assisted || result.collisions > 0
                  ? "This run remains in history but is excluded from clean personal bests."
                  : "This clean run is eligible for personal-best comparison."}
              </p>
            </div>
          </div>
          <div className="scorecard-grid">
            <div><span>Alignment</span><strong>{result.alignmentDeg.toFixed(1)}°</strong></div>
            <div><span>Target offset</span><strong>{formatInches(result.positionErrorM)}</strong></div>
            <div><span>Closest clearance</span><strong>{formatInches(result.minimumClearanceM)}</strong></div>
            <div><span>Maximum hitch angle</span><strong>{result.maximumHitchAngleDeg.toFixed(1)}°</strong></div>
            <div><span>Pull-ups</span><strong>{result.pullUps}</strong></div>
            <div><span>Contacts</span><strong>{result.collisions}</strong></div>
            <div><span>Elapsed time</span><strong>{formatTime(result.elapsedSeconds)}</strong></div>
          </div>
          <p className="time-note">Time is shown for context and never affects the score.</p>
          <div className="modal-actions">
            <button
              className="primary-button"
              type="button"
              onClick={() => {
                setActivePanel(null);
                setReplaying(true);
                setReplayIndex(0);
                setReplayPlaying(true);
              }}
            >
              Replay attempt
            </button>
            <button
              className="secondary-button"
              type="button"
              onClick={() => {
                setActivePanel(null);
                restartAttempt();
              }}
            >
              Try again
            </button>
          </div>
        </Modal>
      ) : null}
    </main>
  );
}
