"""Fit passive coupled capture dynamics with an explicit held-out run.

Only COAST windows are used in this first identification slice, removing motor
forcing from the ambiguity. Seven positive scale factors adjust effective arm
inertia, pendulum pivot inertia, pendulum Coulomb loss, and direction-separated
arm coast decay and Coulomb loss. Parameters are optimized in log space and
bounded to avoid turning an effective fit into an unconstrained numerical curve
fit.
"""

from __future__ import annotations

import argparse
import dataclasses
import json
import math
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares

from pidpendulum.capture_model_validation import (
    CONTROL_PERIOD_S,
    _error,
    _plant_parameters,
    _state,
    load_telemetry,
    predict_window,
)
from pidpendulum.simulator.motor import EffectiveDriveParameters

HORIZON_S = 0.10
HORIZON_TICKS = round(HORIZON_S / CONTROL_PERIOD_S)
STRIDE_TICKS = 50  # 250 ms limits correlation and keeps optimization practical.
RESIDUAL_SCALES = np.array([0.10, 0.10, 1.0, 1.0])
PARAMETER_NAMES = (
    "arm_inertia_scale",
    "pendulum_inertia_scale",
    "pendulum_coulomb_scale",
    "positive_coast_decay_scale",
    "negative_coast_decay_scale",
    "positive_coast_coulomb_scale",
    "negative_coast_coulomb_scale",
)


def coast_windows(paths):
    """Collect energized 100 ms windows that remain entirely in CAPTURE/COAST."""
    windows = []
    for path in paths:
        records = load_telemetry(path)
        for start in range(0, len(records) - HORIZON_TICKS, STRIDE_TICKS):
            selected = records[start : start + HORIZON_TICKS + 1]
            if all(
                int(record["controller_phase"]) == 4
                and float(record["battery_v"]) > 0.0
                for record in selected
            ):
                windows.append((records, start))
    if not windows:
        raise ValueError("no energized contiguous COAST windows")
    return windows


def scaled_parameters(log_scales, profile_path):
    """Map bounded optimizer coordinates into maintained model dataclasses."""
    scales = np.exp(np.asarray(log_scales, dtype=float))
    mechanical = _plant_parameters(profile_path)
    effective = EffectiveDriveParameters()
    mechanical = dataclasses.replace(
        mechanical,
        arm_inertia_kg_m2=mechanical.arm_inertia_kg_m2 * scales[0],
        pendulum_pivot_inertia_kg_m2=(
            mechanical.pendulum_pivot_inertia_kg_m2 * scales[1]
        ),
        pendulum_coulomb_friction_n_m=(
            mechanical.pendulum_coulomb_friction_n_m * scales[2]
        ),
    )
    effective = dataclasses.replace(
        effective,
        positive_coast_decay_per_s=(effective.positive_coast_decay_per_s * scales[3]),
        negative_coast_decay_per_s=(effective.negative_coast_decay_per_s * scales[4]),
        positive_coast_coulomb_rad_s2=(
            effective.positive_coast_coulomb_rad_s2 * scales[5]
        ),
        negative_coast_coulomb_rad_s2=(
            effective.negative_coast_coulomb_rad_s2 * scales[6]
        ),
    )
    return scales, mechanical, effective


def residuals(log_scales, windows, profile_path):
    """Return normalized terminal-state errors for deterministic least squares."""
    _scales, mechanical, effective = scaled_parameters(log_scales, profile_path)
    values = []
    for records, start in windows:
        predicted = predict_window(
            records,
            start,
            HORIZON_TICKS,
            profile_path,
            mechanical_parameters=mechanical,
            effective_parameters=effective,
        )
        measured = _state(records[start + HORIZON_TICKS])
        values.extend(np.asarray(_error(predicted, measured)) / RESIDUAL_SCALES)
    return np.asarray(values)


def score(log_scales, windows, profile_path):
    """Return unnormalized four-state RMSE for one fixed parameter vector."""
    matrix = residuals(log_scales, windows, profile_path).reshape(-1, 4)
    return dict(
        zip(
            (
                "arm_position_rad",
                "pendulum_position_rad",
                "arm_velocity_rad_s",
                "pendulum_velocity_rad_s",
            ),
            np.sqrt(np.mean((matrix * RESIDUAL_SCALES) ** 2, axis=0)),
            strict=True,
        )
    )


def fit_coast_model(development_paths, holdout_paths, profile_path):
    """Fit development windows and report unchanged versus fitted holdout error."""
    development = coast_windows(development_paths)
    holdout = coast_windows(holdout_paths)
    baseline = np.zeros(len(PARAMETER_NAMES))
    bound = math.log(4.0)
    fitted = least_squares(
        residuals,
        baseline,
        bounds=(-bound, bound),
        args=(development, profile_path),
        max_nfev=80,
        verbose=0,
    )
    scales, _mechanical, _effective = scaled_parameters(fitted.x, profile_path)
    return {
        "analysis": "capture-coast-model-fit-v1",
        "horizon_s": HORIZON_S,
        "development_logs": [str(path) for path in development_paths],
        "holdout_logs": [str(path) for path in holdout_paths],
        "development_windows": len(development),
        "holdout_windows": len(holdout),
        "parameter_scales": dict(zip(PARAMETER_NAMES, scales, strict=True)),
        "baseline": {
            "development_rmse": score(baseline, development, profile_path),
            "holdout_rmse": score(baseline, holdout, profile_path),
        },
        "fitted": {
            "development_rmse": score(fitted.x, development, profile_path),
            "holdout_rmse": score(fitted.x, holdout, profile_path),
            "optimizer_cost": fitted.cost,
            "optimizer_evaluations": fitted.nfev,
            "optimizer_success": fitted.success,
        },
    }


def main(argv=None):
    """Fit named development logs while preserving explicit holdout identity."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("development", nargs="+", type=Path)
    parser.add_argument("--holdout", nargs="+", required=True, type=Path)
    parser.add_argument(
        "--plant-profile", default="config/plant/restrained_decay_v1.yaml"
    )
    arguments = parser.parse_args(argv)
    report = fit_coast_model(
        arguments.development, arguments.holdout, arguments.plant_profile
    )
    print(json.dumps(report, indent=2, sort_keys=True))


if __name__ == "__main__":
    main()
