#!/usr/bin/env python3
"""Offline warm-start generator for Backing Coach.

The browser planner uses the same low-dimensional control representation and
the same forward kinematics.  This script uses SciPy only to generate and audit
the canonical default-rig warm starts; SciPy is not a runtime dependency.
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
from math import atan2, cos, pi, sin, tan

import numpy as np
from scipy.interpolate import BSpline
from scipy.optimize import least_squares


WHEELBASE_M = 145 * 0.0254
HITCH_OFFSET_M = 60 * 0.0254
TRAILER_HITCH_TO_AXLE_M = 120 * 0.0254
TRAILER_AXLE_TO_BODY_REAR_M = 46 * 0.0254
TARGET_REAR_CLEARANCE_M = 1.6
MAX_ROAD_WHEEL_RAD = 32 * pi / 180
ARTICULATION_LIMIT_RAD = 37 * pi / 180
CONTROL_DEGREE = 3
CONTROL_COUNT = 10
CONTROL_KNOTS = np.concatenate(
    [
        np.zeros(CONTROL_DEGREE + 1),
        np.linspace(0, 1, CONTROL_COUNT - CONTROL_DEGREE + 1)[1:-1],
        np.ones(CONTROL_DEGREE + 1),
    ]
)
OPTIMIZATION_STEPS = 72
AUDIT_STEPS = 240


@dataclass(frozen=True)
class Geometry:
    road_width_m: float
    pad_width_m: float
    tree_radius_m: float


GEOMETRIES = {
    "learn": Geometry(7.4, 5.3, 0.34),
    "practice": Geometry(7.4, 4.4, 0.46),
    "challenge": Geometry(7.4, 3.72, 0.56),
}


def normalize_angle(value: float) -> float:
    return (value + pi) % (2 * pi) - pi


def control_value(control_points: np.ndarray, u: float) -> float:
    return float(BSpline(CONTROL_KNOTS, control_points, CONTROL_DEGREE)(u))


def derivative(state: np.ndarray, steering_fraction: float) -> np.ndarray:
    x, y, truck_heading, trailer_heading = state
    road_wheel = steering_fraction * MAX_ROAD_WHEEL_RAD
    truck_curvature = tan(road_wheel) / WHEELBASE_M
    articulation = truck_heading - trailer_heading
    return np.array(
        [
            cos(truck_heading),
            sin(truck_heading),
            truck_curvature,
            (
                sin(articulation)
                - HITCH_OFFSET_M * truck_curvature * cos(articulation)
            )
            / TRAILER_HITCH_TO_AXLE_M,
        ]
    )


def integrate(
    initial_state: np.ndarray,
    length_m: float,
    control_points: np.ndarray,
    steps: int,
) -> tuple[np.ndarray, np.ndarray]:
    states = [initial_state.copy()]
    controls = [control_value(control_points, 0)]
    state = initial_state.copy()
    step_m = length_m / steps
    for index in range(steps):
        u0 = index / steps
        um = (index + 0.5) / steps
        u1 = (index + 1) / steps
        k1 = derivative(state, control_value(control_points, u0))
        k2 = derivative(
            state + 0.5 * step_m * k1,
            control_value(control_points, um),
        )
        k3 = derivative(
            state + 0.5 * step_m * k2,
            control_value(control_points, um),
        )
        k4 = derivative(
            state + step_m * k3,
            control_value(control_points, u1),
        )
        state = state + step_m * (k1 + 2 * k2 + 2 * k3 + k4) / 6
        state[2] = normalize_angle(state[2])
        state[3] = normalize_angle(state[3])
        states.append(state.copy())
        controls.append(control_value(control_points, u1))
    return np.asarray(states), np.asarray(controls)


def transform(local_points: np.ndarray, position: np.ndarray, heading: float) -> np.ndarray:
    rotation = np.array(
        [[cos(heading), -sin(heading)], [sin(heading), cos(heading)]]
    )
    return local_points @ rotation.T + position


def rectangle(forward: float, rearward: float, width: float) -> np.ndarray:
    half_width = width / 2
    return np.array(
        [
            [forward, half_width],
            [-rearward, half_width],
            [-rearward, -half_width],
            [forward, -half_width],
        ]
    )


def segment_rectangle(start: np.ndarray, end: np.ndarray, width: float) -> np.ndarray:
    delta = end - start
    direction = delta / np.linalg.norm(delta)
    normal = np.array([-direction[1], direction[0]]) * width / 2
    return np.array([start + normal, end + normal, end - normal, start - normal])


def body_polygons(state: np.ndarray) -> list[np.ndarray]:
    truck_position = state[:2]
    truck_heading = state[2]
    trailer_heading = state[3]
    truck_forward = np.array([cos(truck_heading), sin(truck_heading)])
    trailer_forward = np.array([cos(trailer_heading), sin(trailer_heading)])
    hitch = truck_position - HITCH_OFFSET_M * truck_forward
    trailer_axle = hitch - TRAILER_HITCH_TO_AXLE_M * trailer_forward

    truck = transform(
        rectangle((145 + 37.8) * 0.0254, 49.1 * 0.0254, 79.9 * 0.0254),
        truck_position,
        truck_heading,
    )
    trailer = transform(
        rectangle(90 * 0.0254, 46 * 0.0254, 66 * 0.0254),
        trailer_axle,
        trailer_heading,
    )
    wheels = transform(
        rectangle(19 * 0.0254, 19 * 0.0254, 89 * 0.0254),
        trailer_axle,
        trailer_heading,
    )
    attachment_half_width = min(66 * 0.0254 * 0.44, 31 * 0.0254)
    rail_start = np.array(
        [
            TRAILER_HITCH_TO_AXLE_M - max(4 * 0.0254 * 1.5, 7 * 0.0254),
            0,
        ]
    )
    rail_end_x = 90 * 0.0254 + 4 * 0.0254 / 2
    tongues = [
        transform(
            segment_rectangle(
                rail_start,
                np.array([rail_end_x, side * attachment_half_width]),
                4 * 0.0254,
            ),
            trailer_axle,
            trailer_heading,
        )
        for side in (-1, 1)
    ]
    return [truck, trailer, wheels, *tongues]


def trailer_rear_center(state: np.ndarray) -> np.ndarray:
    truck_forward = np.array([cos(state[2]), sin(state[2])])
    trailer_forward = np.array([cos(state[3]), sin(state[3])])
    hitch = state[:2] - HITCH_OFFSET_M * truck_forward
    trailer_axle = hitch - TRAILER_HITCH_TO_AXLE_M * trailer_forward
    return trailer_axle - 46 * 0.0254 * trailer_forward


def edge_samples(polygon: np.ndarray) -> np.ndarray:
    return np.vstack([polygon, (polygon + np.roll(polygon, -1, axis=0)) / 2])


def make_drivable_area(geometry: Geometry) -> np.ndarray:
    road_minimum_y = 14 - geometry.road_width_m / 2
    road_maximum_y = 14 + geometry.road_width_m / 2
    pad_minimum_x = 23.5 - geometry.pad_width_m / 2
    pad_maximum_x = 23.5 + geometry.pad_width_m / 2
    pad_far_y = road_minimum_y - 12.5
    return np.asarray(
        [
            (0, road_minimum_y),
            (pad_minimum_x, road_minimum_y),
            (pad_minimum_x, pad_far_y),
            (pad_maximum_x, pad_far_y),
            (pad_maximum_x, road_minimum_y),
            (44, road_minimum_y),
            (44, road_maximum_y),
            (0, road_maximum_y),
        ],
        dtype=float,
    )


def signed_boundary_distance(point: np.ndarray, drivable: np.ndarray) -> float:
    starts = drivable
    ends = np.roll(drivable, -1, axis=0)
    edges = ends - starts
    lengths_squared = np.sum(edges * edges, axis=1)
    projections = np.clip(
        np.sum((point - starts) * edges, axis=1) / lengths_squared,
        0,
        1,
    )
    closest = starts + projections[:, None] * edges
    distance = float(np.min(np.linalg.norm(point - closest, axis=1)))

    x, y = point
    inside = False
    previous = len(drivable) - 1
    for index in range(len(drivable)):
        x0, y0 = drivable[previous]
        x1, y1 = drivable[index]
        if (y0 > y) != (y1 > y) and x < (x1 - x0) * (y - y0) / (y1 - y0) + x0:
            inside = not inside
        previous = index
    return distance if inside else -distance


def unpack(parameters: np.ndarray) -> tuple[float, np.ndarray, float, np.ndarray]:
    setup_length = float(np.exp(parameters[0]))
    setup_control = np.concatenate([[0.0], parameters[1:CONTROL_COUNT]])
    pullout_length = float(np.exp(parameters[CONTROL_COUNT]))
    pullout_control = parameters[CONTROL_COUNT + 1 : CONTROL_COUNT * 2 + 1]
    return setup_length, setup_control, pullout_length, pullout_control


def make_seed() -> np.ndarray:
    u = np.linspace(0, 1, 101)
    setup_source = (
        -0.6462577423 * u
        + 0.5300718456 * np.sin(pi * u)
        - 0.3770279092 * np.sin(2 * pi * u)
        + 0.2703939128 * np.sin(3 * pi * u)
    )
    pullout_source = (
        -0.4366347603 * (1 - u)
        + 0.4330219097 * u
        - 0.833185059 * np.sin(pi * u)
        - 0.1201594655 * np.sin(2 * pi * u)
        - 0.0334542876 * np.sin(3 * pi * u)
    )
    basis = np.column_stack(
        [
            BSpline(
                CONTROL_KNOTS,
                np.eye(CONTROL_COUNT)[index],
                CONTROL_DEGREE,
            )(u)
            for index in range(CONTROL_COUNT)
        ]
    )
    setup_coefficients = np.linalg.lstsq(
        basis[:, 1:],
        setup_source,
        rcond=None,
    )[0]
    pullout_coefficients = np.linalg.lstsq(
        basis,
        pullout_source,
        rcond=None,
    )[0]
    return np.concatenate(
        [
            [np.log(24.3529937303)],
            setup_coefficients,
            [np.log(15.0749831887)],
            pullout_coefficients,
        ]
    )


def solve(difficulty: str, seed: np.ndarray) -> np.ndarray:
    geometry = GEOMETRIES[difficulty]
    drivable = make_drivable_area(geometry)
    start = np.array([10.0, 14.0, 0.0, 0.0])
    target_trailer_axle_y = (
        14
        - geometry.road_width_m / 2
        - 12.5
        + TARGET_REAR_CLEARANCE_M
        + TRAILER_AXLE_TO_BODY_REAR_M
    )
    target = np.array(
        [
            23.5,
            target_trailer_axle_y + HITCH_OFFSET_M + TRAILER_HITCH_TO_AXLE_M,
            pi / 2,
            pi / 2,
        ]
    )
    margin_m = {
        "learn": 0.18,
        "practice": 0.1,
        "challenge": 0.06,
    }[difficulty]

    def residual(parameters: np.ndarray) -> np.ndarray:
        setup_length, setup_control, pullout_length, pullout_control = unpack(parameters)
        setup, setup_steering = integrate(
            start, setup_length, setup_control, OPTIMIZATION_STEPS
        )
        pullout, pullout_steering = integrate(
            target, pullout_length, pullout_control, OPTIMIZATION_STEPS
        )
        values: list[float] = [
            (setup[-1, 0] - pullout[-1, 0]) / 0.035,
            (setup[-1, 1] - pullout[-1, 1]) / 0.035,
            normalize_angle(setup[-1, 2] - pullout[-1, 2]) / (0.7 * pi / 180),
            normalize_angle(setup[-1, 3] - pullout[-1, 3]) / (0.7 * pi / 180),
        ]
        # The v1 scenario deliberately solves the manufacturer-taught swoop
        # topology: move away from the passenger-side pad, then return toward
        # it before reversing.  The magnitude scales with usable road width;
        # the optimizer remains free to choose the detailed curve.
        usable_half_width = (
            geometry.road_width_m - 79.9 * 0.0254
        ) / 2
        required_away_m = max(0.35, usable_half_width * 0.22)
        setup_rear_y = np.asarray(
            [
                trailer_rear_center(state)[1]
                for state in setup[: int(len(setup) * 0.9)]
            ]
        )
        away_peak_y = float(np.max(setup_rear_y))
        final_rear_y = float(trailer_rear_center(setup[-1])[1])
        values.append(max(0.0, 14 + required_away_m - away_peak_y) / 0.05)
        values.append(max(0.0, 0.3 - (away_peak_y - final_rear_y)) / 0.05)
        for states, controls in (
            (setup, setup_steering),
            (pullout, pullout_steering),
        ):
            for state in states[::2]:
                articulation = abs(normalize_angle(state[2] - state[3]))
                values.append(max(0.0, articulation - ARTICULATION_LIMIT_RAD) / 0.02)
                for body in body_polygons(state):
                    for point in edge_samples(body):
                        signed = signed_boundary_distance(point, drivable)
                        values.append(max(0.0, margin_m - signed) / 0.05)
            values.extend(
                (np.maximum(0.0, np.abs(controls) - 0.96) / 0.03).tolist()
            )

        # Lexicographic constraints above dominate these small human-friendly
        # tie-breakers: short, smooth, low-articulation paths with reserve.
        values.extend((0.025 * setup_control).tolist())
        values.extend((0.025 * pullout_control).tolist())
        values.append(0.006 * (setup_length + pullout_length))
        for controls in (setup_control, pullout_control):
            values.extend((0.018 * np.diff(controls, n=2)).tolist())
        return np.asarray(values)

    # The observable rear-center swoop constraint expresses the training
    # preference. Steering coefficients themselves remain unconstrained in
    # sign so the solver discovers the detailed shape.
    setup_lower = [-1.05] * (CONTROL_COUNT - 1)
    setup_upper = [1.05] * (CONTROL_COUNT - 1)
    pullout_lower = [-1.05] * CONTROL_COUNT
    pullout_upper = [1.05] * CONTROL_COUNT
    lower = np.array(
        [
            np.log(12),
            *setup_lower,
            np.log(9),
            *pullout_lower,
        ]
    )
    upper = np.array(
        [
            np.log(32),
            *setup_upper,
            np.log(25),
            *pullout_upper,
        ]
    )
    padding = np.minimum(1e-6, (upper - lower) * 0.1)
    result = least_squares(
        residual,
        np.clip(seed, lower + padding, upper - padding),
        bounds=(lower, upper),
        max_nfev=350,
        xtol=1e-11,
        ftol=1e-11,
        gtol=1e-11,
        verbose=0,
    )
    print(
        difficulty,
        "success",
        result.success,
        "cost",
        result.cost,
        "optimality",
        result.optimality,
        "evaluations",
        result.nfev,
    )
    return result.x


def audit(difficulty: str, parameters: np.ndarray) -> None:
    geometry = GEOMETRIES[difficulty]
    drivable = make_drivable_area(geometry)
    start = np.array([10.0, 14.0, 0.0, 0.0])
    target_trailer_axle_y = (
        14
        - geometry.road_width_m / 2
        - 12.5
        + TARGET_REAR_CLEARANCE_M
        + TRAILER_AXLE_TO_BODY_REAR_M
    )
    target = np.array(
        [
            23.5,
            target_trailer_axle_y + HITCH_OFFSET_M + TRAILER_HITCH_TO_AXLE_M,
            pi / 2,
            pi / 2,
        ]
    )
    setup_length, setup_control, pullout_length, pullout_control = unpack(parameters)
    setup, setup_steering = integrate(start, setup_length, setup_control, AUDIT_STEPS)
    pullout, pullout_steering = integrate(
        target, pullout_length, pullout_control, AUDIT_STEPS
    )
    minimum_margin = float("inf")
    minimum_margin_detail = None
    maximum_articulation = 0.0
    for leg_name, states in (("setup", setup), ("pullout", pullout)):
        for state_index, state in enumerate(states):
            maximum_articulation = max(
                maximum_articulation,
                abs(normalize_angle(state[2] - state[3])),
            )
            for body_index, body in enumerate(body_polygons(state)):
                for point in edge_samples(body):
                    signed = signed_boundary_distance(point, drivable)
                    if signed < minimum_margin:
                        minimum_margin = signed
                        minimum_margin_detail = (
                            leg_name,
                            state_index,
                            body_index,
                            point.copy(),
                            state.copy(),
                        )
    mismatch = np.array(
        [
            setup[-1, 0] - pullout[-1, 0],
            setup[-1, 1] - pullout[-1, 1],
            normalize_angle(setup[-1, 2] - pullout[-1, 2]),
            normalize_angle(setup[-1, 3] - pullout[-1, 3]),
        ]
    )
    print("parameters", np.array2string(parameters, precision=12, separator=", "))
    print("setup", setup_length, np.array2string(setup_control, precision=12, separator=", "))
    print("pullout", pullout_length, np.array2string(pullout_control, precision=12, separator=", "))
    print("handoff setup", np.array2string(setup[-1], precision=12, separator=", "))
    print("handoff pullout", np.array2string(pullout[-1], precision=12, separator=", "))
    print("mismatch", np.array2string(mismatch, precision=12, separator=", "))
    print("minimum margin m", minimum_margin)
    print("minimum margin detail", minimum_margin_detail)
    print("maximum articulation deg", maximum_articulation * 180 / pi)
    print("maximum steering fractions", np.max(np.abs(setup_steering)), np.max(np.abs(pullout_steering)))


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--difficulty",
        choices=(*GEOMETRIES.keys(), "all"),
        default="learn",
    )
    args = parser.parse_args()
    current = np.array(
        [
            np.log(24.704481783783763),
            0.2852695445662,
            0.1557340762709,
            -0.1657196824984,
            -0.190465195362,
            -0.0000005324663536796,
            -0.000000001462750253141,
            -0.0000001434880681157,
            -0.177081734384,
            -0.9600005403117,
            np.log(15.6288298296611),
            -0.2568963710878,
            -0.6409263335305,
            -0.9678601406267,
            -0.9529074264201,
            -0.9723751464538,
            -0.8145914719348,
            -0.906806110908,
            -0.6970571851197,
            0.278159992658,
            0.9600005185149,
        ]
    )
    names = (
        tuple(GEOMETRIES)
        if args.difficulty == "all"
        else (args.difficulty,)
    )
    for name in names:
        current = solve(name, current)
        audit(name, current)


if __name__ == "__main__":
    main()
