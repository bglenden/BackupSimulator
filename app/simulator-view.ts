import type { Point } from "./simulator-model";

export type SimulatorView = "world" | "backing";

export interface WorldBounds {
  readonly minX: number;
  readonly maxX: number;
  readonly minY: number;
  readonly maxY: number;
}

/**
 * Projects stable world coordinates into a camera-oriented top-down plane.
 *
 * The backing view keeps forward (+world x) toward the top of the screen,
 * reverse toward the bottom, and the driver's left (+world y) on screen-left.
 * Screen y inversion remains the renderer's responsibility.
 */
export function projectPointForView(
  point: Point,
  view: SimulatorView,
): Point {
  return view === "backing"
    ? { x: point.y === 0 ? 0 : -point.y, y: point.x }
    : { ...point };
}

export function projectBoundsForView(
  bounds: WorldBounds,
  view: SimulatorView,
): WorldBounds {
  const corners = [
    { x: bounds.minX, y: bounds.minY },
    { x: bounds.minX, y: bounds.maxY },
    { x: bounds.maxX, y: bounds.minY },
    { x: bounds.maxX, y: bounds.maxY },
  ].map((point) => projectPointForView(point, view));

  return {
    minX: Math.min(...corners.map((point) => point.x)),
    maxX: Math.max(...corners.map((point) => point.x)),
    minY: Math.min(...corners.map((point) => point.y)),
    maxY: Math.max(...corners.map((point) => point.y)),
  };
}
