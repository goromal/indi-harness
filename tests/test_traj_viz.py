"""Pure parts of the trajectory visualization (no rclpy)."""
import math

import numpy as np
import pytest

from indi_harness.offboard.traj_server import TrajServer
from indi_harness.offboard.traj_viz import (
    ned_to_enu, reference_path_enu, tracking_error, yaw_enu, yaw_quaternion)
from indi_harness.sitl.baseline import BATTERY

CASES = {c.name: c for c in BATTERY}


def test_ned_to_enu_swaps_horizontal_and_flips_vertical():
    assert ned_to_enu([1.0, 2.0, -3.0]) == (2.0, 1.0, 3.0)


@pytest.mark.parametrize("psi_ned, expected", [
    (0.0, math.pi / 2),            # north
    (math.pi / 2, 0.0),            # east
    (math.pi, -math.pi / 2),       # south
    (-math.pi / 2, math.pi),       # west
])
def test_heading_maps_to_enu_yaw(psi_ned, expected):
    assert math.isclose(math.remainder(yaw_enu(psi_ned) - expected, 2 * math.pi), 0.0,
                        abs_tol=1e-12)


def test_yaw_quaternion_is_a_unit_rotation_about_z():
    x, y, z, w = yaw_quaternion(math.pi / 2)
    assert (x, y) == (0.0, 0.0)
    assert math.isclose(z * z + w * w, 1.0)
    assert math.isclose(z, math.sqrt(0.5))


def test_reference_path_starts_at_the_origin_and_stays_level():
    s = TrajServer(CASES["lemniscate_slow"])
    s.set_origin(np.array([1.0, 2.0, -10.0]))
    path = reference_path_enu(s, samples=50)
    assert len(path) == 50
    assert np.allclose(path[0], (2.0, 1.0, 10.0))
    assert all(abs(p[2] - 10.0) < 1e-6 for p in path)


def test_tracking_error_is_the_distance():
    assert tracking_error([0, 0, -10], [3, 4, -10]) == pytest.approx(5.0)
