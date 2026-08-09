"use client";

/* The session owns high-frequency simulation state; React publishes immutable
 * snapshots at a lower cadence for rendering and accessibility. */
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
  DEFAULT_CREEP_SPEED_MPS,
  DEFAULT_MAX_STEERING_WHEEL_TURNS_PER_SECOND,
  clamp,
  coachingCreepSpeedMps,
  degreesToRadians,
  getArticulationAngleRad,
  getMinimumRigClearanceM,
  getTrailerRearCenterPoint,
  maximumSteeringWheelAngleDeg,
  radiansToDegrees,
} from "./simulator-model";
import {
  createBackingSession,
  type BackingSession,
  type BackingSessionCommand,
} from "./backing-session";
import { renderSimulator } from "./simulator-canvas";
import { PracticeSetupRibbon, SteeringControl } from "./backing-coach-controls";
import {
  DEFAULT_RIG_FORM,
  DIFFICULTY_LABELS,
  FAST_SPEED_MULTIPLIER,
  HISTORY_KEY,
  MAX_HISTORY,
  RIG_PRESET_FORMS,
  SETTINGS_KEY,
  SETTINGS_VERSION,
  SIDE_LABELS,
  WELCOME_KEY,
  finiteNumber,
  formatInches,
  formatTime,
  makeManeuverPlan,
  makeRigConfig,
  makeScenario,
  safeParse,
  sanitizeHistory,
  sanitizeRigForm,
  sanitizeSettings,
  scoreAttempt,
  trailerInsidePad,
  trailerRearClearanceM,
  trailerRearTargetErrorM,
  type AttemptSummary,
  type BackingSide,
  type Difficulty,
  type Panel,
  type RigForm,
  type RigSelection,
  type SavedSettings,
  type TrainingMode,
} from "./practice-model";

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
  const [result, setResult] = useState<AttemptSummary | null>(null);
  const [replaying, setReplaying] = useState(false);
  const [replayPlaying, setReplayPlaying] = useState(false);
  const [replayIndex, setReplayIndex] = useState(0);
  const [guidedDemoFast, setGuidedDemoFast] = useState(true);
  const [announcement, setAnnouncement] = useState(
    "Backing Coach is ready.",
  );
  const [visualTick, setVisualTick] = useState(0);

  const canvasRef = useRef<HTMLCanvasElement>(null);
  const audioContextRef = useRef<AudioContext | null>(null);
  const soundOnRef = useRef(false);
  const dragRef = useRef<{
    lastAngle: number;
    pointerId: number;
  } | null>(null);

  const rigConfig = useMemo(
    () => makeRigConfig(rigSelection, customRig),
    [customRig, rigSelection],
  );
  const rigName =
    rigSelection === "custom"
      ? customRig.name || "Custom rig"
      : RIG_PRESET_FORMS[rigSelection].name;
  const scenario = useMemo(
    () => makeScenario(difficulty, side, tutorialActive, rigConfig),
    [difficulty, rigConfig, side, tutorialActive],
  );
  const maneuverPlan = useMemo(
    () =>
      makeManeuverPlan(
        scenario,
        rigConfig,
        maxSteeringWheelTurnsPerSecond,
      ),
    [maxSteeringWheelTurnsPerSecond, rigConfig, scenario],
  );
  const sessionRef = useRef<BackingSession | null>(null);
  if (!sessionRef.current) {
    sessionRef.current = createBackingSession({
      scenario,
      maneuverPlan,
      config: rigConfig,
      mode,
      tutorialActive,
      maximumWheelTurnsPerSecond:
        maxSteeringWheelTurnsPerSecond,
    });
  }
  const [sessionSnapshot, setSessionSnapshot] = useState(() =>
    sessionRef.current!.getSnapshot(),
  );
  const publishSession = useCallback(() => {
    setSessionSnapshot(sessionRef.current!.getSnapshot());
  }, []);
  const {
    controls: {
      wheelDeg,
      direction,
      fastDriving,
      manualFastSelected,
      lastDirection,
    },
    rigState,
    elapsedSeconds,
    pullUps,
    collisions,
    hasReversed,
    guidance,
    recovery,
    demo,
    tutorial,
    incident,
    assisted,
    attemptCompleted,
    placementIsReady,
    readyToFinish,
  } = sessionSnapshot;
  const { active: recoveryActive, plan: recoveryPlan, sampleIndex: recoverySampleIndex } =
    recovery;
  const { active: guidedDemoActive } = demo;
  const { step: tutorialStep } = tutorial;
  const dispatchBackingControl = useCallback(
    (command: BackingSessionCommand) => {
      sessionRef.current!.dispatch(command);
      publishSession();
    },
    [publishSession],
  );
  const stopMotion = useCallback(() => {
    dispatchBackingControl({ type: "stop" });
  }, [dispatchBackingControl]);

  const selectManualDirection = useCallback(
    (nextDirection: -1 | 1) => {
      const snapshot = sessionRef.current!.getSnapshot();
      if (
        activePanel ||
        snapshot.incident ||
        replaying ||
        snapshot.attemptCompleted ||
        snapshot.demo.active
      ) return;
      if (
        sessionRef.current!.getSnapshot().controls.direction ===
        nextDirection
      ) {
        stopMotion();
        setAnnouncement("Motion stopped.");
        return;
      }
      dispatchBackingControl({
        type: "select-manual-direction",
        direction: nextDirection,
      });
      setAnnouncement(
        `${nextDirection === 1 ? "Forward" : "Reverse"} ${sessionRef.current!.getSnapshot().controls.manualFastSelected ? "fast" : "creep"} selected. Tap Stop to halt the rig.`,
      );
    },
    [activePanel, dispatchBackingControl, replaying, stopMotion],
  );

  const selectManualSpeed = useCallback(
    (useFastMotion: boolean) => {
      dispatchBackingControl({
        type: "select-manual-speed",
        fast: useFastMotion,
      });
      setAnnouncement(
        `${useFastMotion ? "Fast" : "Creep"} speed selected.`,
      );
    },
    [dispatchBackingControl],
  );

  useEffect(() => {
    soundOnRef.current = soundOn;
  }, [soundOn]);

  useEffect(() => {
    if (activePanel || incident || replaying || attemptCompleted) stopMotion();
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
    sessionRef.current = createBackingSession({
      scenario,
      maneuverPlan,
      config: rigConfig,
      mode,
      tutorialActive,
      maximumWheelTurnsPerSecond:
        maxSteeringWheelTurnsPerSecond,
    });
    publishSession();
    setResult(null);
    setReplaying(false);
    setReplayPlaying(false);
    setReplayIndex(0);
    setAnnouncement(
      tutorialActive
        ? "Tutorial started in the open practice area."
        : "New campsite attempt started.",
    );
  }, [
    maxSteeringWheelTurnsPerSecond,
    maneuverPlan,
    mode,
    publishSession,
    rigConfig,
    scenario,
    stopMotion,
    tutorialActive,
  ]);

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

    const tick = (now: number) => {
      const deltaSeconds = Math.min(0.08, Math.max(0, (now - lastTime) / 1000));
      lastTime = now;
      const before = sessionRef.current!.getSnapshot();
      const events = sessionRef.current!.advance(deltaSeconds);
      const nextSnapshot = sessionRef.current!.getSnapshot();
      if (
        nextSnapshot.controls !== before.controls ||
        nextSnapshot.rigState !== before.rigState ||
        nextSnapshot.elapsedSeconds !== before.elapsedSeconds ||
        nextSnapshot.guidance !== before.guidance ||
        nextSnapshot.demo.active !== before.demo.active
      ) {
        simulatorDirty = true;
      }

      for (const event of events) {
        if (event.type === "contact") {
          setAnnouncement("Contact detected. Motion paused.");
          playTone(170, 0.18);
        } else if (event.type === "critical-articulation") {
          setAnnouncement("Jackknife limit reached. Motion paused.");
          playTone(220, 0.15);
        } else if (event.type === "tutorial-step") {
          setAnnouncement(
            event.step === 2
              ? "Straight backing complete. Now create trailer angle."
              : "Trailer angle created. Re-grip at the top and chase it.",
          );
        } else if (event.type === "tutorial-complete") {
          setActivePanel("tutorialDone");
          setAnnouncement("Fundamentals tutorial complete.");
          playTone(520, 0.1);
          playTone(720, 0.14, 0.1);
        } else if (event.type === "recovery-complete") {
          setAnnouncement("Reset established. A new backing guide now begins here.");
        } else if (event.type === "demo-complete") {
          setAnnouncement(
            "Guided demo complete. The live controls placed the trailer without bypassing the simulator.",
          );
        }
      }

      if (simulatorDirty && now - lastUiUpdate >= 40) {
        publishSession();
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
    publishSession,
  ]);

  useEffect(() => {
    if (!replaying || !replayPlaying) return;
    const timer = window.setInterval(() => {
      setReplayIndex((current) => {
        if (current >= sessionSnapshot.frames.length - 1) {
          setReplayPlaying(false);
          return current;
        }
        return Math.min(sessionSnapshot.frames.length - 1, current + 2);
      });
    }, 100);
    return () => window.clearInterval(timer);
  }, [replayPlaying, replaying, sessionSnapshot.frames.length]);

  const displayedFrame =
    replaying && sessionSnapshot.frames.length > 0
      ? sessionSnapshot.frames[
          Math.min(replayIndex, sessionSnapshot.frames.length - 1)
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
    renderSimulator(canvas, {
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
      maneuverPlan,
      actualFrames: [...sessionSnapshot.frames],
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
    hasReversed,
    incident?.obstacleId,
    lastDirection,
    maneuverPlan,
    predictionOn,
    recoveryActive,
    recoveryCheckpoint,
    recoveryPath,
    replayIndex,
    replaying,
    rigConfig,
    rigSelection,
    scenario,
    sessionSnapshot.frames,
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
      dispatchBackingControl({ type: "set-wheel", wheelDeg: clamped });
      const nextTutorial = sessionRef.current!.getSnapshot().tutorial;
      if (nextTutorial.active && nextTutorial.step === 1 && tutorialStep === 0) {
        setAnnouncement(
          "Good grip. Center the wheel, then tap Reverse to back straight.",
        );
      }
    },
    [dispatchBackingControl, rigConfig.steering, tutorialStep],
  );

  const onWheelPointerDown = (event: React.PointerEvent<HTMLDivElement>) => {
    const snapshot = sessionRef.current!.getSnapshot();
    if (
      snapshot.demo.active ||
      snapshot.incident ||
      snapshot.attemptCompleted ||
      activePanel ||
      replaying
    ) return;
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
    setWheel(
      sessionRef.current!.getSnapshot().controls.wheelDeg + deltaDeg,
    );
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
    if (!current && sessionRef.current!.getSnapshot().controls.motionBegan) {
      dispatchBackingControl({ type: "mark-assisted" });
    }
    setter(!current);
  };

  const changeMode = (next: TrainingMode) => {
    if (next === mode) return;
    if (sessionRef.current!.getSnapshot().controls.motionBegan) {
      dispatchBackingControl({ type: "mark-assisted" });
    }
    setMode(next);
    dispatchBackingControl({ type: "set-mode", mode: next });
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
    dispatchBackingControl({ type: "guide-recovery" });
    const nextRecovery = sessionRef.current!.getSnapshot().recovery;
    if (nextRecovery.failure) {
      setAnnouncement("No safe recovery guide was found. Rewind or restart.");
      return;
    }
    if (!nextRecovery.plan) {
      setAnnouncement(
        "The rig is already reset. A new backing guide begins here.",
      );
      return;
    }
    setCuesOn(true);
    setGhostOn(true);
    setAnnouncement(
      `Recovery guide active with ${nextRecovery.plan.controls.length} real driving steps.`,
    );
  };

  const rewindAttempt = () => {
    stopMotion();
    const snapshot = sessionRef.current!.getSnapshot();
    const targetTime = Math.max(0, snapshot.elapsedSeconds - 3);
    let index = snapshot.frames.findLastIndex(
      (frame) =>
        frame.timeSeconds <= targetTime &&
        Math.abs(
          radiansToDegrees(getArticulationAngleRad(frame.state)),
        ) <
          rigConfig.articulation.criticalAngleDeg - 4,
    );
    if (index < 0) index = 0;
    dispatchBackingControl({ type: "rewind", frameIndex: index });
    setAnnouncement("Rewound to a safe position. This run is now Assisted.");
  };

  const finishAttempt = () => {
    if (sessionRef.current!.getSnapshot().attemptCompleted) return;
    stopMotion();
    const snapshot = sessionRef.current!.getSnapshot();
    const scored = scoreAttempt(
      snapshot.rigState,
      scenario,
      rigConfig,
      {
        minimumClearanceM: snapshot.minimumClearanceM,
        maximumHitchAngleDeg: snapshot.maximumHitchAngleDeg,
        pullUps: snapshot.pullUps,
        collisions: snapshot.collisions,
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
      assisted: snapshot.assisted,
      score: scored.score,
      alignmentDeg: scored.alignmentDeg,
      positionErrorM: scored.positionErrorM,
      minimumClearanceM: Number.isFinite(snapshot.minimumClearanceM)
        ? snapshot.minimumClearanceM
        : null,
      maximumHitchAngleDeg: snapshot.maximumHitchAngleDeg,
      pullUps: snapshot.pullUps,
      collisions: snapshot.collisions,
      elapsedSeconds: snapshot.elapsedSeconds,
    };
    dispatchBackingControl({ type: "complete-attempt" });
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
  const setupReached = guidance.setupReached;
  const guideWheelTargetDeg = guidance.wheelTargetDeg;
  const guideGear = guidance.gear;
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

  const phase = tutorialActive
    ? `Tutorial ${tutorialStep + 1} of 4`
    : recoveryActive
      ? "Guided recovery"
      : !maneuverPlan.ok
        ? "Guidance unavailable"
      : !hasReversed
        ? setupReached
          ? "Setup ready"
          : "Set up the rig"
        : readyToFinish
          ? "Placement ready"
          : placementIsReady
            ? "Stop here"
            : guidance.phase === "pull-up"
              ? "Planned pull-forward"
              : guidance.phase === "final-backing"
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
    if (!maneuverPlan.ok) {
      return `${maneuverPlan.message} Free driving and guided recovery remain available; adjust the rig or campsite geometry to regenerate coaching.`;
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
    if (hasReversed && guidance.phase) {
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
      if (Math.abs(guidance.rawWheelTargetDeg) < 20) {
        return "Go slowly past the entrance with the wheel centred. The dashed line follows the trailer rear.";
      }
      if (
        Math.sign(guidance.rawWheelTargetDeg) === -scenario.sideSign
      ) {
        return `Begin the scoop with a modest turn away from the ${scenario.side} side campsite.`;
      }
      return `Steer gently back toward the ${scenario.side} side campsite so the truck is nearly straight and the trailer favors the entrance.`;
    }
    return "Follow the current maneuver sample and keep the trailer rear inside the coach corridor.";
  })();

  const stopGuidedDemo = useCallback(
    (message?: string) => {
      dispatchBackingControl({ type: "stop-demo" });
      if (message) setAnnouncement(message);
    },
    [dispatchBackingControl],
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
    sessionRef.current!.dispatch({ type: "start-demo", fast: guidedDemoFast });
    publishSession();
    setAnnouncement(
      `Guided demo started at ${guidedDemoFast ? "fast" : "creep"} speed. It is following the live wheel marker and motion cues.`,
    );
  }, [guidedDemoFast, publishSession, restartAttempt, stopGuidedDemo]);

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

        <PracticeSetupRibbon
          mode={mode}
          difficulty={difficulty}
          side={side}
          rigName={rigName}
          demoActive={guidedDemoActive}
          demoFast={guidedDemoFast}
          tutorialActive={tutorialActive}
          replaying={replaying}
          attemptCompleted={attemptCompleted}
          controlsExpanded={controlsExpanded}
          onModeChange={changeMode}
          onDifficultyChange={setDifficulty}
          onSideChange={setSide}
          onDemoSpeedChange={setGuidedDemoFast}
          onToggleDemo={() =>
            guidedDemoActive
              ? stopGuidedDemo("Guided demo stopped. Manual control is ready.")
              : startGuidedDemo()
          }
          onToggleDetails={() => setControlsExpanded((value) => !value)}
          onReview={finishAttempt}
        />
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
            <SteeringControl
              side={side}
              wheelDeg={wheelDeg}
              wheelTurns={steeringWheelTurns}
              wheelLimitTurns={steeringWheelLimitTurns}
              wheelMinimumDeg={steeringWheelMinimum}
              wheelMaximumDeg={steeringWheelLimit}
              roadWheelDeg={roadWheelDeg}
              direction={direction}
              manualFastSelected={manualFastSelected}
              demoActive={guidedDemoActive}
              demoFast={guidedDemoFast}
              blocked={Boolean(activePanel || incident || replaying || attemptCompleted)}
              guideVisible={guideWheelMarkerVisible}
              guideTargetDeg={guideWheelTargetDeg}
              guideTargetLabel={guideTargetLabel}
              guideGear={guideGear ?? "stopped"}
              guidePhase={guidance.phase ?? "setup"}
              guideMarkerStyle={guideMarkerStyle}
              onPointerDown={onWheelPointerDown}
              onPointerMove={onWheelPointerMove}
              onPointerUp={releaseWheel}
              onPointerCancel={releaseWheel}
              onLostPointerCapture={() => { dragRef.current = null; }}
              onCentre={() => setWheel(0)}
              onDirection={selectManualDirection}
              onStop={() => {
                stopMotion();
                setAnnouncement("Motion stopped.");
              }}
              onSpeed={selectManualSpeed}
            />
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
                  max={Math.max(0, sessionSnapshot.frames.length - 1)}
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
