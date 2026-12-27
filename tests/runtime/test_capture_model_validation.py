"""Focused tests for short-horizon powered-model validation."""

import json
import math

from pidpendulum.capture_model_fit import PARAMETER_NAMES, scaled_parameters
from pidpendulum.capture_model_validation import analyze_logs


def test_validation_rejects_missing_telemetry(tmp_path):
    """Do not publish an apparently valid empty model report."""
    path = tmp_path / "empty.jsonl"
    path.write_text(json.dumps({"type": "metadata"}) + "\n")
    try:
        analyze_logs([path])
    except ValueError as error:
        assert "no telemetry" in str(error)
    else:
        raise AssertionError("empty capture was accepted")


def test_angle_errors_remain_bounded_across_wrap(tmp_path):
    """A short real-model window must produce finite wrapped error metrics."""
    path = tmp_path / "coast.jsonl"
    rows = []
    for index in range(121):
        rows.append(
            {
                "type": "telemetry",
                "controller_phase": 4,
                "arm_position_rad": 0.0,
                "pendulum_position_rad": math.pi + 0.01 * index,
                "arm_velocity_rad_s": 0.0,
                "pendulum_velocity_rad_s": 2.0,
                "applied_bridge": 1,
                "applied_duty": 0.0,
                "battery_v": 7.4,
            }
        )
    path.write_text("".join(json.dumps(row) + "\n" for row in rows))
    report = analyze_logs([path])
    coast = report["phases"]["COAST"]["0.05"]
    assert coast["windows"] > 0
    assert all(math.isfinite(value) for value in coast["rmse"].values())


def test_coast_fit_identity_scales_preserve_maintained_parameters():
    """Keep optimizer coordinates explicit and physically positive."""
    scales, mechanical, effective = scaled_parameters(
        [0.0] * len(PARAMETER_NAMES), "config/plant/restrained_decay_v1.yaml"
    )
    assert all(scale == 1.0 for scale in scales)
    assert mechanical.arm_inertia_kg_m2 > 0.0
    assert effective.positive_coast_coulomb_rad_s2 > 0.0


def test_coast_fit_scales_positive_and_negative_losses_independently():
    """Do not force direction-specific gearbox losses through one scale."""
    log_scales = [0.0] * len(PARAMETER_NAMES)
    log_scales[3] = math.log(2.0)
    log_scales[4] = math.log(3.0)
    log_scales[5] = math.log(0.5)
    log_scales[6] = math.log(0.25)
    _, _, effective = scaled_parameters(
        log_scales, "config/plant/restrained_decay_v1.yaml"
    )
    assert math.isclose(effective.positive_coast_decay_per_s, 2.0 * 0.38133890)
    assert math.isclose(effective.negative_coast_decay_per_s, 3.0 * 0.67698399)
    assert math.isclose(effective.positive_coast_coulomb_rad_s2, 0.5 * 8.5137948)
    assert math.isclose(effective.negative_coast_coulomb_rad_s2, 0.25 * 5.3180771)
