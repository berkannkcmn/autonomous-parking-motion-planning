"""Kinematic bicycle model referenced at the rear axle.

    x_dot   = v * cos(yaw)
    y_dot   = v * sin(yaw)
    yaw_dot = v / L * tan(steer)

The step is integrated exactly for constant (v, steer) over dt (straight line or
circular arc), so it has no discretisation error for piecewise-constant inputs.
"""

from __future__ import annotations

import math

from src.common.types import State
from src.common.utils import wrap_angle
from src.vehicle.params import DEFAULT_PARAMS, VehicleParams


def clip_steer(steer: float, params: VehicleParams = DEFAULT_PARAMS) -> float:
    return max(-params.max_steer, min(params.max_steer, steer))


def step(
    state: State,
    v: float,
    steer: float,
    dt: float,
    params: VehicleParams = DEFAULT_PARAMS,
) -> State:
    """Advance the vehicle by ``dt`` seconds with constant speed ``v`` and steering ``steer``.

    ``v < 0`` means reverse driving. ``steer`` is clipped to ``params.max_steer``.
    Speed is NOT clipped here; limiting speed is the controller's responsibility.
    """
    x, y, yaw = state
    steer = clip_steer(steer, params)
    ds = v * dt
    curvature = math.tan(steer) / params.wheelbase

    if abs(curvature) < 1e-9:
        return (x + ds * math.cos(yaw), y + ds * math.sin(yaw), wrap_angle(yaw))

    dyaw = ds * curvature
    new_yaw = yaw + dyaw
    x_new = x + (math.sin(new_yaw) - math.sin(yaw)) / curvature
    y_new = y - (math.cos(new_yaw) - math.cos(yaw)) / curvature
    return (x_new, y_new, wrap_angle(new_yaw))
