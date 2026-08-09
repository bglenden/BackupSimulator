import {
  DEFAULT_MAX_STEERING_WHEEL_TURNS_PER_SECOND,
  DEFAULT_RIG_CONFIG,
  clamp,
  computeTrailerPlacementError,
  createRigState,
  getRigBodyPolygons,
  getTrailerRearCenterPoint,
  inchesToMetres,
  localPointToWorld,
  radiansToDegrees,
  type Obstacle,
  type Point,
  type Pose,
  type RigConfig,
  type RigState,
} from "./simulator-model";
import {
  planCampsiteManeuver,
  type CampsiteManeuverResult,
} from "./campsite-maneuver";

export type Difficulty = "learn" | "practice" | "challenge";
export type TrainingMode = "guided" | "unassisted";
export type BackingSide = "driver" | "passenger";
export type RigSelection = "gx550" | "f150" | "custom";
export type Panel = "welcome" | "rig" | "history" | "results" | "tutorialDone";

export interface Rect {
  x: number;
  y: number;
  width: number;
  height: number;
}

export interface Scenario {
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

export interface AttemptSummary {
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

export interface Incident {
  type: "collision" | "jackknife";
  title: string;
  detail: string;
  obstacleId?: string;
}

export interface RigForm {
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

export interface SavedSettings {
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

export const SETTINGS_KEY = "backing-coach-settings-v1";
export const SETTINGS_VERSION = 3;
export const HISTORY_KEY = "backing-coach-history-v1";
export const WELCOME_KEY = "backing-coach-welcome-v1";
export const WORLD = { minX: 0, maxX: 44, minY: -2.5, maxY: 30.5 };
const TARGET_REAR_CLEARANCE_M = 0.75;
export const MAXIMUM_PARKED_POSITION_ERROR_M = 0.25;
export const MAXIMUM_PARKED_HEADING_ERROR_DEG = 8;
export const MAX_HISTORY = 20;
export const FAST_SPEED_MULTIPLIER = 2.8;
export const FAST_GUIDE_PLAN_SPEED_HEADROOM = 1.8;

export const DEFAULT_RIG_FORM: RigForm = {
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

export const RIG_PRESET_FORMS: Record<Exclude<RigSelection, "custom">, RigForm> = {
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

export const DIFFICULTY_LABELS: Record<Difficulty, string> = {
  learn: "Learn",
  practice: "Practice",
  challenge: "Challenge",
};

export const SIDE_LABELS: Record<BackingSide, string> = {
  driver: "Driver side",
  passenger: "Passenger side",
};

export function finiteNumber(
  value: unknown,
  fallback: number,
  minimum: number,
  maximum: number,
): number {
  return typeof value === "number" && Number.isFinite(value)
    ? clamp(value, minimum, maximum)
    : fallback;
}

export function sanitizeRigForm(value: Partial<RigForm> | null | undefined): RigForm {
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

export function sanitizeSettings(value: unknown): SavedSettings | null {
  if (!value || typeof value !== "object") return null;
  const candidate = value as Partial<SavedSettings>;
  if (candidate.settingsVersion !== SETTINGS_VERSION) return null;
  const rigSelection: RigSelection = ["gx550", "f150", "custom"].includes(
    candidate.rigSelection ?? "",
  )
    ? (candidate.rigSelection as RigSelection)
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
      finiteNumber(
        candidate.maxSteeringWheelTurnsPerSecond,
        DEFAULT_MAX_STEERING_WHEEL_TURNS_PER_SECOND,
        0.1,
        2,
      ),
    rigSelection,
    customRig: sanitizeRigForm(candidate.customRig),
  };
}

export function sanitizeHistory(value: unknown): AttemptSummary[] {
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

export function formatInches(metres: number | null): string {
  if (metres === null || !Number.isFinite(metres)) return "—";
  const totalInches = Math.max(0, Math.round(metres / 0.0254));
  const feet = Math.floor(totalInches / 12);
  const inches = totalInches % 12;
  return feet > 0 ? `${feet}′ ${inches}″` : `${inches}″`;
}

export function formatTime(seconds: number): string {
  const whole = Math.max(0, Math.round(seconds));
  return `${Math.floor(whole / 60)}:${String(whole % 60).padStart(2, "0")}`;
}

export function safeParse<T>(value: string | null, fallback: T): T {
  if (!value) return fallback;
  try {
    return JSON.parse(value) as T;
  } catch {
    return fallback;
  }
}

export function makeRigConfig(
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

export function makeScenario(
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

export function makeManeuverPlan(
  scenario: Scenario,
  config: RigConfig,
  maxSteeringWheelTurnsPerSecond: number,
): CampsiteManeuverResult {
  return planCampsiteManeuver({
    startState: scenario.startState,
    side: scenario.side,
    targetTrailerPose: scenario.targetPose,
    approachRoadWidthM: scenario.roadWidthM,
    drivableArea: scenario.drivableArea,
    obstacles: scenario.obstacles,
    config,
    maxSteeringWheelTurnsPerSecond,
  });
}

export function trailerInsidePad(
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

export function trailerRearTargetErrorM(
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

export function trailerRearClearanceM(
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

export function scoreAttempt(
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
