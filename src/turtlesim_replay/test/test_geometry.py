"""Regression tests for replay geometry."""

import math

import pytest

from turtlesim_replay.turtlesim_player import path_error, wrap


def test_corner():
    """Use finite segments, including a stationary pair of samples."""
    path = [(0, 0), (0, 0), (1, 0), (1, 2)]
    assert path_error((.5, .2), path) == pytest.approx(.2)
    assert path_error((1, 3), path) == 1
    assert wrap(2 * math.pi + .1) == pytest.approx(.1)
