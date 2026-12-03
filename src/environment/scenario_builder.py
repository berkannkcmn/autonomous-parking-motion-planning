"""Parametric parking scenarios (same geometry as the YAML files, any gap / aisle size).

The six YAML scenarios in ``simulation/scenarios`` were generated with exactly this
geometry; ``tests/test_scenario_builder.py`` checks that they stay consistent.

Used for geometry sweeps in the failure analysis and for random-start experiments.
"""

from __future__ import annotations

import math

import numpy as np

from src.common.types import State
from src.common.utils import wrap_angle
from src.environment.parking_env import ParkingEnv, ParkingSpot
from src.vehicle.footprint import rectangle
from src.vehicle.params import DEFAULT_PARAMS, VehicleParams


def parallel_scenario(
    gap_ratio: float,
    params: VehicleParams = DEFAULT_PARAMS,
    lane_y: float = 1.25,
    slot_start_x: float = 12.0,
    start_offset_x: float = 1.0,
    start_y: float = 4.25,
    road_width: float = 9.0,
    name: str | None = None,
) -> ParkingEnv:
    """Parallel slot of length ``gap_ratio * vehicle length`` between two parked cars.

    The curb is the lower workspace bound (y = 0). The goal is the vehicle centred in the
    slot; the start is in the driving lane next to the front car (rear axle
    ``start_offset_x`` m past the slot end).
    """
    length = params.length
    slot = gap_ratio * length
    xc = slot_start_x + slot / 2.0
    car_xs = [
        slot_start_x - length / 2.0 - 5.5,
        slot_start_x - length / 2.0,
        slot_start_x + slot + length / 2.0,
        slot_start_x + slot + length / 2.0 + 5.5,
    ]
    x_max = max(32.0, car_xs[-1] + length / 2.0 + 2.0)
    obstacles = [rectangle(x, lane_y, 0.0, length, params.width) for x in car_xs]
    return ParkingEnv(
        bounds=(0.0, 0.0, x_max, road_width),
        obstacles=obstacles,
        start=(slot_start_x + slot + start_offset_x, start_y, 0.0),
        goal=(xc - params.center_offset, lane_y, 0.0),
        spot=ParkingSpot(center=(xc, lane_y), yaw=0.0, length=slot, width=2.5),
        name=name or f"parallel_gap{gap_ratio:.3f}",
        scenario_type="parallel",
        difficulty="custom",
        params=params,
    )


def perpendicular_scenario(
    stall_ratio: float,
    aisle_width: float,
    params: VehicleParams = DEFAULT_PARAMS,
    stall_depth: float = 5.0,
    slot_start_x: float = 13.0,
    start_x: float = 4.0,
    name: str | None = None,
) -> ParkingEnv:
    """Reverse-in perpendicular stall of width ``stall_ratio * vehicle width``.

    Two occupied stalls on each side, back wall at y = 0, opposite wall at
    y = stall_depth + aisle_width. Start in the middle of the aisle, heading +x.
    """
    width = params.width
    stall = stall_ratio * width
    xc = slot_start_x + stall / 2.0
    cy = 0.25 + params.length / 2.0
    car_xs = [xc - 2 * stall, xc - stall, xc + stall, xc + 2 * stall]
    obstacles = [rectangle(x, cy, math.pi / 2, params.length, width) for x in car_xs]
    y_max = stall_depth + aisle_width
    return ParkingEnv(
        bounds=(0.0, 0.0, 30.0, y_max),
        obstacles=obstacles,
        start=(start_x, stall_depth + aisle_width / 2.0, 0.0),
        goal=(xc, cy - params.center_offset, math.pi / 2),
        spot=ParkingSpot(center=(xc, cy), yaw=math.pi / 2, length=stall_depth, width=stall),
        name=name or f"perpendicular_stall{stall_ratio:.3f}_aisle{aisle_width:.2f}",
        scenario_type="perpendicular",
        difficulty="custom",
        params=params,
    )


def min_parallel_slot_single_arc(params: VehicleParams = DEFAULT_PARAMS) -> float:
    """Approximate minimum slot length [m] to enter a parallel slot with ONE final reverse arc.

    Classic geometric bound: in the last reverse arc (minimum radius R about a centre on
    the road side), the curb-side front corner moves on radius
    R_of = sqrt((R + w/2)^2 + (L_wb + front_overhang)^2) and must clear the road-side
    rear corner of the car in front, which is (R - w/2) from the centre laterally:

        L_min = rear_overhang + sqrt(R_of^2 - (R - w/2)^2)

    Assumes parked cars of the same width aligned with the slot. Shorter slots need
    additional back-and-forth corrections (more gear changes).
    """
    r = params.min_turn_radius
    half_w = params.width / 2.0
    r_of = math.hypot(r + half_w, params.wheelbase + params.front_overhang)
    return params.rear_overhang + math.sqrt(r_of**2 - (r - half_w) ** 2)


def random_start(
    env: ParkingEnv,
    rng: np.random.Generator,
    dx: float = 3.0,
    dy: float = 0.5,
    dyaw: float = math.radians(15.0),
    max_tries: int = 1000,
) -> State:
    """Random collision-free start pose around ``env.start`` (in the driving lane).

    Uniform in [x +- dx] x [y +- dy] x [yaw +- dyaw]; poses colliding with the (inflated)
    footprint are rejected. Used for the random-start experiment matrix (README 8.2).
    """
    x0, y0, yaw0 = env.start
    for _ in range(max_tries):
        s = (
            float(x0 + rng.uniform(-dx, dx)),
            float(y0 + rng.uniform(-dy, dy)),
            float(wrap_angle(yaw0 + rng.uniform(-dyaw, dyaw))),
        )
        if not env.is_collision(s):
            return s
    raise RuntimeError(f"no collision-free start found around {env.start} in {max_tries} tries")
