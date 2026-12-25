"""Unit tests for steady-speed and terminal-decay evidence reduction."""

import math

import numpy as np
from pidpendulum.steady_decay_analysis import (
    TerminalParameters,
    TerminalTrace,
    TrialSummary,
    terminal_trajectory_rmse,
    terminal_travel,
)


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


def test_terminal_holdout_metric_uses_fixed_parameters():
    """Holdout scoring must reproduce an exact trajectory without refitting it."""
    times = np.linspace(0.0, 2.0, 41)
    parameters = TerminalParameters(0.7, 5.0, 0.0)
    trace = TerminalTrace(
        initial_speed_rad_s=8.0,
        time_s=times,
        travel_rad=terminal_travel(8.0, times, 0.7, 5.0),
    )
    trial = TrialSummary(
        index=49,
        block=3,
        duty=0.3,
        terminal_mode="coast",
        direction=1,
        mean_battery_v=7.8,
        steady_speed_rad_s=8.0,
        prior_speed_rad_s=8.0,
        stopping_travel_rad=float(trace.travel_rad[-1]),
        time_to_95_percent_s=1.0,
        residual_speed_rad_s=0.0,
        trace=trace,
    )
    assert terminal_trajectory_rmse((trial,), "coast", 1, parameters) < 1.0e-12
