import { useEffect, useRef, type PointerEventHandler } from "react";
import { DIFFICULTY_LABELS, type BackingSide, type Difficulty, type TrainingMode } from "./practice-model";

interface PracticeSetupRibbonProps {
  mode: TrainingMode;
  difficulty: Difficulty;
  side: BackingSide;
  rigName: string;
  demoActive: boolean;
  demoFast: boolean;
  tutorialActive: boolean;
  replaying: boolean;
  attemptCompleted: boolean;
  controlsExpanded: boolean;
  onModeChange(mode: TrainingMode): void;
  onDifficultyChange(difficulty: Difficulty): void;
  onSideChange(side: BackingSide): void;
  onDemoSpeedChange(fast: boolean): void;
  onToggleDemo(): void;
  onToggleDetails(): void;
  onReview(): void;
}

export function PracticeSetupRibbon(props: PracticeSetupRibbonProps) {
  const demoBlocked = props.tutorialActive || props.replaying || props.attemptCompleted;
  return (
    <section className="setup-ribbon" aria-label="Practice setup">
      <label className="ribbon-select ribbon-select-mode">
        <span>Mode</span>
        <select
          aria-label="Training mode"
          value={props.mode}
          disabled={props.demoActive}
          onChange={(event) => props.onModeChange(event.target.value as TrainingMode)}
        >
          <option value="guided">Guided</option>
          <option value="unassisted">Unassisted</option>
        </select>
      </label>
      <label className="ribbon-select ribbon-select-difficulty">
        <span>Level</span>
        <select
          aria-label="Difficulty"
          value={props.difficulty}
          disabled={props.demoActive}
          onChange={(event) => props.onDifficultyChange(event.target.value as Difficulty)}
        >
          {(["learn", "practice", "challenge"] as const).map((item) => (
            <option value={item} key={item}>{DIFFICULTY_LABELS[item]}</option>
          ))}
        </select>
      </label>
      <label className="ribbon-select ribbon-select-side">
        <span>Site</span>
        <select
          aria-label="Campsite side"
          value={props.side}
          disabled={props.demoActive}
          onChange={(event) => props.onSideChange(event.target.value as BackingSide)}
        >
          <option value="passenger">Passenger side</option>
          <option value="driver">Driver side</option>
        </select>
      </label>
      <div className="ribbon-spacer" />
      <p className="rig-chip" title={props.rigName}>
        <span aria-hidden="true">●</span> {props.rigName}
      </p>
      <div className="ribbon-actions">
        <label className="ribbon-select ribbon-select-speed">
          <span>Speed</span>
          <select
            aria-label="Guided demo speed"
            value={props.demoFast ? "fast" : "creep"}
            disabled={props.demoActive}
            onChange={(event) => props.onDemoSpeedChange(event.target.value === "fast")}
          >
            <option value="creep">Creep</option>
            <option value="fast">Fast</option>
          </select>
        </label>
        <button
          className={`demo-toggle${props.demoActive ? " active" : ""}`}
          type="button"
          aria-pressed={props.demoActive}
          aria-label={props.demoActive ? "Stop guided demo" : "Watch guided demo"}
          disabled={demoBlocked}
          onClick={props.onToggleDemo}
        >
          <span className="wide-copy">{props.demoActive ? "Stop guided demo" : "Watch guided demo"}</span>
          <span className="compact-copy" aria-hidden="true">{props.demoActive ? "Stop demo" : "Demo"}</span>
        </button>
        <button
          className="details-toggle"
          type="button"
          aria-label={props.controlsExpanded ? "Hide details" : "Show details"}
          aria-expanded={props.controlsExpanded}
          aria-controls="driving-controls"
          onClick={props.onToggleDetails}
        >
          <span className="wide-copy">{props.controlsExpanded ? "Hide details" : "Show details"}</span>
          <span className="compact-copy" aria-hidden="true">Details</span>
          <span className="details-chevron" aria-hidden="true">⌄</span>
        </button>
        <button className="text-button" type="button" disabled={demoBlocked} onClick={props.onReview}>
          <span className="wide-copy">End & review</span>
          <span className="compact-copy" aria-hidden="true">Review</span>
        </button>
      </div>
    </section>
  );
}

interface SteeringControlProps {
  side: BackingSide;
  wheelDeg: number;
  wheelTurns: number;
  wheelLimitTurns: number;
  wheelMinimumDeg: number;
  wheelMaximumDeg: number;
  roadWheelDeg: number;
  direction: -1 | 0 | 1;
  manualFastSelected: boolean;
  demoActive: boolean;
  demoFast: boolean;
  blocked: boolean;
  guideVisible: boolean;
  guideTargetDeg: number;
  guideTargetLabel: string;
  guideGear: string;
  guidePhase: string;
  guideMarkerStyle: { readonly left: string; readonly top: string };
  onPointerDown: PointerEventHandler<HTMLDivElement>;
  onPointerMove: PointerEventHandler<HTMLDivElement>;
  onPointerUp: PointerEventHandler<HTMLDivElement>;
  onPointerCancel: PointerEventHandler<HTMLDivElement>;
  onLostPointerCapture(): void;
  onCentre(): void;
  onDirection(direction: -1 | 1): void;
  onStop(): void;
  onSpeed(fast: boolean): void;
}

export function SteeringControl(props: SteeringControlProps) {
  const spiralRef = useRef<HTMLCanvasElement>(null);
  const wheelDirection =
    props.wheelDeg > 0 ? "left" : props.wheelDeg < 0 ? "right" : "centred";
  const roadDirection =
    props.roadWheelDeg > 0 ? "left" : props.roadWheelDeg < 0 ? "right" : "straight";
  useEffect(() => {
    const canvas = spiralRef.current;
    const context = canvas?.getContext("2d");
    if (!canvas || !context) return;
    const centre = canvas.width / 2;
    const fullSpiralAngle = Math.PI * 3;
    const innerRadius = canvas.width * 0.356;
    const outerRadius = canvas.width * 0.466;
    const progress = Math.min(1, Math.abs(props.wheelDeg) / props.wheelMaximumDeg);
    const direction = props.wheelDeg < 0 ? 1 : -1;
    const pointAt = (fraction: number) => {
      const angle = -Math.PI / 2 + direction * fullSpiralAngle * fraction;
      const radius = innerRadius + (outerRadius - innerRadius) * fraction;
      return { x: centre + Math.cos(angle) * radius, y: centre + Math.sin(angle) * radius };
    };
    const trace = (start: number, end: number) => {
      const steps = Math.max(2, Math.ceil(120 * (end - start)));
      context.beginPath();
      for (let step = 0; step <= steps; step += 1) {
        const point = pointAt(start + (step / steps) * (end - start));
        if (step === 0) context.moveTo(point.x, point.y);
        else context.lineTo(point.x, point.y);
      }
    };
    context.clearRect(0, 0, canvas.width, canvas.height);
    context.lineCap = "round";
    context.lineJoin = "round";
    trace(0, 1);
    context.lineWidth = 4;
    context.strokeStyle = "rgba(39, 52, 45, 0.24)";
    context.stroke();
    if (progress <= 0.002) return;
    const turnBoundary = 2 / 3;
    context.shadowColor = props.wheelDeg < 0 ? "rgba(81, 156, 167, 0.38)" : "rgba(226, 137, 39, 0.38)";
    context.shadowBlur = 5;
    trace(0, Math.min(progress, turnBoundary));
    context.lineWidth = 5;
    context.strokeStyle = props.wheelDeg < 0 ? "#77b5bd" : "#e6a04b";
    context.stroke();
    if (progress > turnBoundary) {
      trace(turnBoundary, progress);
      context.strokeStyle = props.wheelDeg < 0 ? "#2d7f89" : "#c95f1e";
      context.stroke();
    }
    context.shadowBlur = 0;
    const endPoint = pointAt(progress);
    context.beginPath();
    context.arc(endPoint.x, endPoint.y, 6, 0, Math.PI * 2);
    context.fillStyle =
      progress > turnBoundary
        ? props.wheelDeg < 0 ? "#2d7f89" : "#c95f1e"
        : props.wheelDeg < 0 ? "#4e919a" : "#cc7421";
    context.fill();
    context.lineWidth = 3;
    context.strokeStyle = "#fffdf7";
    context.stroke();
  }, [props.wheelDeg, props.wheelMaximumDeg]);
  return (
    <section
      className={`driving-wheel-overlay wheel-overlay-${props.side === "driver" ? "right" : "left"}`}
      aria-label="Steering control"
    >
      <div className="card-heading-row">
        <div><p className="eyebrow">Direct steering</p><h2>Grab the wheel</h2></div>
      </div>
      <div
        className="steering-wheel-hitbox"
        role="slider"
        tabIndex={-1}
        aria-label="Steering wheel"
        aria-disabled={props.demoActive}
        aria-valuemin={props.wheelMinimumDeg}
        aria-valuemax={props.wheelMaximumDeg}
        aria-valuenow={Math.round(props.wheelDeg)}
        aria-valuetext={`${wheelDirection}, ${props.wheelTurns.toFixed(1)} of ${props.wheelLimitTurns.toFixed(1)} turns${props.guideVisible ? `; guide target ${props.guideTargetLabel}` : ""}`}
        data-guide-visible={props.guideVisible}
        data-guide-target-deg={Math.round(props.guideTargetDeg)}
        data-guide-gear={props.guideGear}
        data-guide-phase={props.guidePhase}
        onPointerDown={props.onPointerDown}
        onPointerMove={props.onPointerMove}
        onPointerUp={props.onPointerUp}
        onPointerCancel={props.onPointerCancel}
        onLostPointerCapture={props.onLostPointerCapture}
      >
        <canvas
          ref={spiralRef}
          className="wheel-wrap-spiral"
          width={160}
          height={160}
          data-turns={props.wheelTurns.toFixed(1)}
          data-direction={wheelDirection}
          data-wrap={props.wheelTurns >= 1 ? "second" : "first"}
          aria-hidden="true"
        />
        {props.guideVisible ? (
          <span className="wheel-guide-marker" style={props.guideMarkerStyle} aria-hidden="true" />
        ) : null}
        <div className="steering-wheel" style={{ transform: `rotate(${-props.wheelDeg}deg)` }}>
          <span className="wheel-hub" />
          <span className="wheel-spoke spoke-one" />
          <span className="wheel-spoke spoke-two" />
          <span className="wheel-spoke spoke-three" />
          <span className="wheel-top-mark" />
        </div>
        <span className={`wheel-turn-counter${props.wheelDeg > 0 ? " left" : props.wheelDeg < 0 ? " right" : ""}`} aria-hidden="true">
          {props.wheelDeg > 0 ? "↺" : props.wheelDeg < 0 ? "↻" : "•"} {props.wheelTurns.toFixed(1)}×
        </span>
      </div>
      <button className="wheel-centre-button" type="button" disabled={props.demoActive} onClick={props.onCentre} aria-label="Centre steering wheel" title="Centre steering wheel">C</button>
      {props.guideVisible ? (
        <p className="wheel-guide-readout"><i aria-hidden="true" />Guide wheel <strong>{props.guideTargetLabel}</strong></p>
      ) : null}
      <div
        className="road-wheel-indicator"
        role="img"
        aria-label={`Road wheels ${Math.abs(props.roadWheelDeg).toFixed(1)} degrees ${roadDirection}`}
        data-angle-deg={props.roadWheelDeg.toFixed(1)}
        data-direction={roadDirection}
      >
        <span className="road-wheel-axle" aria-hidden="true">
          <i className="road-wheel-tire" style={{ transform: `rotate(${-props.roadWheelDeg}deg)` }} />
          <i className="road-wheel-tire" style={{ transform: `rotate(${-props.roadWheelDeg}deg)` }} />
        </span>
        <span>Road wheels <strong>{Math.abs(props.roadWheelDeg).toFixed(1)}° {roadDirection}</strong></span>
      </div>
      <div className="touch-drive-controls" aria-label="Drive controls">
        <div className="drive-direction-buttons" role="group" aria-label="Drive direction">
          <button type="button" aria-label="Drive forward" aria-pressed={props.direction === 1} disabled={props.demoActive || props.blocked} onClick={() => props.onDirection(1)}><span aria-hidden="true">↑</span>Forward</button>
          <button className="drive-stop" type="button" aria-label="Stop driving" aria-pressed={props.direction === 0} disabled={props.demoActive || props.blocked} onClick={props.onStop}>Stop</button>
          <button type="button" aria-label="Drive reverse" aria-pressed={props.direction === -1} disabled={props.demoActive || props.blocked} onClick={() => props.onDirection(-1)}><span aria-hidden="true">↓</span>Reverse</button>
        </div>
        <div className="drive-speed-buttons" role="group" aria-label="Drive speed">
          <button type="button" aria-label="Creep speed" aria-pressed={props.demoActive ? !props.demoFast : !props.manualFastSelected} disabled={props.demoActive || props.blocked} onClick={() => props.onSpeed(false)}>Creep</button>
          <button type="button" aria-label="Fast speed" aria-pressed={props.demoActive ? props.demoFast : props.manualFastSelected} disabled={props.demoActive || props.blocked} onClick={() => props.onSpeed(true)}>Fast</button>
        </div>
      </div>
    </section>
  );
}
