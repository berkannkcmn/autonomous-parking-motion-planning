"""Vehicle footprint as a shapely polygon."""

from __future__ import annotations

import math

from shapely.geometry import Polygon

from src.common.types import State
from src.vehicle.params import DEFAULT_PARAMS, VehicleParams


def rectangle(cx: float, cy: float, yaw: float, length: float, width: float) -> Polygon:
    """Oriented rectangle centred at (cx, cy); ``length`` is measured along ``yaw``."""
    c, s = math.cos(yaw), math.sin(yaw)
    hl, hw = length / 2.0, width / 2.0
    corners = [(hl, hw), (-hl, hw), (-hl, -hw), (hl, -hw)]
    return Polygon([(cx + c * px - s * py, cy + s * px + c * py) for px, py in corners])


def vehicle_polygon(
    state: State, params: VehicleParams = DEFAULT_PARAMS, margin: float = 0.0
) -> Polygon:
    """Footprint of the vehicle whose REAR AXLE is at ``state``, inflated by ``margin`` [m]."""
    x, y, yaw = state
    cx = x + params.center_offset * math.cos(yaw)
    cy = y + params.center_offset * math.sin(yaw)
    return rectangle(cx, cy, yaw, params.length + 2 * margin, params.width + 2 * margin)
