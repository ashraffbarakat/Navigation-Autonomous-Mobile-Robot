"""Map coordinate regression tests."""

import math

from nav_msgs.msg import MapMetaData
from navigation_dashboard.dashboard import grid_transform
import pytest


def test_rotated_grid():
    """Exercise translation, scale and nonzero origin yaw."""
    info = MapMetaData()
    info.resolution = 0.5
    info.origin.position.x = -3.0
    info.origin.position.y = 4.0
    info.origin.orientation.w = info.origin.orientation.z = math.sqrt(0.5)
    assert grid_transform(info).map(2.0, 4.0) == pytest.approx((-5.0, 5.0))
