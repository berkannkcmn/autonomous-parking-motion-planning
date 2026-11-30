"""Single source of truth for vehicle parameters.

All modules must read vehicle dimensions/limits from here (``DEFAULT_PARAMS``)
instead of hard-coding numbers.
"""

from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class VehicleParams:
    wheelbase: float = 2.7  # L [m]
    length: float = 4.5  # [m]
    width: float = 1.8  # [m]
    rear_overhang: float = 0.9  # rear axle -> rear bumper [m]
    max_steer: float = math.radians(35.0)  # [rad]
    max_steer_rate: float = math.radians(40.0)  # [rad/s]
    max_speed: float = 1.5  # parking speed limit [m/s]
    max_accel: float = 1.0  # [m/s^2]

    @property
    def front_overhang(self) -> float:
        """Front axle -> front bumper [m]."""
        return self.length - self.wheelbase - self.rear_overhang

    @property
    def rear_to_front(self) -> float:
        """Rear axle -> front bumper [m]."""
        return self.length - self.rear_overhang

    @property
    def center_offset(self) -> float:
        """Distance from the rear axle to the geometric centre of the body [m]."""
        return self.length / 2.0 - self.rear_overhang

    @property
    def min_turn_radius(self) -> float:
        """Minimum turning radius of the rear axle centre [m]."""
        return self.wheelbase / math.tan(self.max_steer)

    @property
    def max_curvature(self) -> float:
        return 1.0 / self.min_turn_radius


DEFAULT_PARAMS = VehicleParams()
