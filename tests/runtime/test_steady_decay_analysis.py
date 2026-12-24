"""Unit tests for steady-speed and terminal-decay evidence reduction."""

import math

import numpy as np
from pidpendulum.steady_decay_analysis import terminal_travel


def test_terminal_travel_stops_without_reversing():
    """Coulomb loss must clamp position after zero speed, never reverse it."""
    times = np.linspace(0.0, 20.0, 401)
    travel = terminal_travel(10.0, times, 0.5, 4.0)
    assert np.all(np.diff(travel) >= -1.0e-12)
    assert math.isclose(travel[-1], travel[-2], abs_tol=1.0e-12)


def test_terminal_travel_starts_with_requested_velocity():
    """The analytical curve's initial derivative must preserve transition speed."""
    dt_s = 1.0e-6
    travel = terminal_travel(7.5, np.array([0.0, dt_s]), 2.0, 3.0)
    assert math.isclose((travel[1] - travel[0]) / dt_s, 7.5, rel_tol=1.0e-5)


def test_terminal_travel_rejects_nonphysical_parameters():
    """Nonpositive loss or speed cannot define the fitted stopping model."""
    for values in ((0.0, 1.0, 1.0), (1.0, 0.0, 1.0), (1.0, 1.0, 0.0)):
        try:
            terminal_travel(values[0], np.array([0.0]), values[1], values[2])
        except ValueError:
            continue
        raise AssertionError("nonphysical terminal parameters were accepted")
