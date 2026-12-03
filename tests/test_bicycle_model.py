import math

import pytest

from src.vehicle.bicycle_model import step
from src.vehicle.params import DEFAULT_PARAMS


def test_straight_forward():
    x, y, yaw = step((0.0, 0.0, 0.0), v=1.0, steer=0.0, dt=2.0)
    assert (x, y, yaw) == pytest.approx((2.0, 0.0, 0.0))


def test_straight_reverse_along_heading():
    x, y, yaw = step((1.0, 1.0, math.pi / 2), v=-1.0, steer=0.0, dt=1.0)
    assert (x, y) == pytest.approx((1.0, 0.0), abs=1e-9)
    assert yaw == pytest.approx(math.pi / 2)


def test_left_turn_increases_yaw_forward_and_decreases_in_reverse():
    _, _, yaw_fwd = step((0.0, 0.0, 0.0), v=1.0, steer=0.3, dt=0.5)
    _, _, yaw_rev = step((0.0, 0.0, 0.0), v=-1.0, steer=0.3, dt=0.5)
    assert yaw_fwd > 0.0
    assert yaw_rev < 0.0


def test_full_circle_at_max_steer_returns_to_start():
    r = DEFAULT_PARAMS.min_turn_radius
    state = (0.0, 0.0, 0.0)
    n = 1000
    dt = 2 * math.pi * r / n  # v = 1 m/s
    max_dist_from_center = 0.0
    for _ in range(n):
        state = step(state, 1.0, DEFAULT_PARAMS.max_steer, dt)
        # turning centre for a left turn from (0,0,0) is (0, r)
        max_dist_from_center = max(max_dist_from_center, math.hypot(state[0], state[1] - r))
    assert state[0] == pytest.approx(0.0, abs=1e-6)
    assert state[1] == pytest.approx(0.0, abs=1e-6)
    assert max_dist_from_center == pytest.approx(r, abs=1e-6)


def test_steering_is_clipped():
    a = step((0.0, 0.0, 0.0), 1.0, DEFAULT_PARAMS.max_steer, 0.5)
    b = step((0.0, 0.0, 0.0), 1.0, math.radians(80.0), 0.5)
    assert a == pytest.approx(b)


def test_min_turn_radius_value():
    assert DEFAULT_PARAMS.min_turn_radius == pytest.approx(2.7 / math.tan(math.radians(35)))
    assert DEFAULT_PARAMS.min_turn_radius == pytest.approx(3.856, abs=1e-3)
