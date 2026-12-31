"""Protect the hardware-free S006 A00 calibration preparation workflow.

The tests use synthetic counts only.  They prove deterministic planning and
failure behavior; they are not evidence about the physical pendulum or permission
to operate it.
"""

from __future__ import annotations

import copy
from pathlib import Path

import pytest
from pidpendulum.s006_calibration import (
    blocked_profiles,
    derive_adc_scale,
    derive_encoder_scale,
    repeated_scalar,
    require_dual_entry,
    trial_plan,
    validate_complete_pair,
)
from pidpendulum.s006_contracts import (
    PLAN_PATH,
    ContractError,
    load_mapping,
    validate_calibration_profile,
    validate_physical_profile,
)


def test_trial_plan_includes_every_repetition_and_grants_no_hardware_authority():
    """Prevent an incomplete order or a generated plan from becoming permission."""
    result = trial_plan(load_mapping(PLAN_PATH))
    assert result["hardware_execution_authorized"] is False
    assert result["powered_motor_reference_requires_separate_authorization"] is True
    assert len(result["orders"]["encoder_directions"]) == 6
    assert len(result["orders"]["adc_direction_angle_pairs"]) == 24
    assert (
        len(
            {
                trial["trial_id"]
                for trial in result["orders"]["adc_direction_angle_pairs"]
            }
        )
        == 24
    )


def test_dual_entry_requires_exact_semantic_equality_without_repair():
    """Keep a transcription mismatch visible instead of choosing either entry."""
    primary = {"counts": [1, 2, 3], "operator_note": "reference"}
    require_dual_entry(primary, copy.deepcopy(primary))
    verification = copy.deepcopy(primary)
    verification["counts"][1] = 20
    with pytest.raises(ContractError, match="dual-entry observations differ"):
        require_dual_entry(primary, verification)


def test_repeated_scalar_uses_median_and_maximum_residual():
    """Freeze the simple repeatability estimator and reject too little evidence."""
    estimate, uncertainty = repeated_scalar([10.0, 12.0, 11.0])
    assert estimate == 11.0
    assert uncertainty == 1.0
    with pytest.raises(ContractError, match="at least 3"):
        repeated_scalar([10.0, 11.0])
    with pytest.raises(ContractError, match="finite"):
        repeated_scalar([10.0, float("nan"), 11.0])


def test_encoder_derivation_requires_three_consistent_trials_each_direction():
    """Protect encoder scale and polarity from one-direction or sign-conflict data."""
    trials = []
    for direction, sign in (("negative", -1), ("positive", 1)):
        for repetition, delta in enumerate((10790, 10800, 10810), start=1):
            trials.append(
                {
                    "trial_id": f"encoder-{direction}-r{repetition:02d}",
                    "direction": direction,
                    "revolutions": 10,
                    "start_count": 0,
                    "end_count": sign * delta,
                }
            )
    scale, sign, residual = derive_encoder_scale(trials)
    assert scale == pytest.approx(1080.0)
    assert sign == 1
    assert residual == pytest.approx(1.0)
    trials[-1]["end_count"] *= -1
    with pytest.raises(ContractError, match="consistent"):
        derive_encoder_scale(trials)


def test_adc_derivation_handles_wrap_without_interpolating_a_dead_zone():
    """Treat modulo wrap as geometry while leaving dead-zone evidence untouched."""
    references = {
        0: [98, 100, 102],
        90: [1122, 1124, 1126],
        180: [2146, 2148, 2150],
        270: [3170, 3172, 3174],
    }
    scale, sign, residual = derive_adc_scale(references)
    assert scale == pytest.approx(1024 / (3.141592653589793 / 2))
    assert sign == 1
    assert residual >= 2.0
    inconsistent = copy.deepcopy(references)
    inconsistent[180] = [900, 902, 904]
    with pytest.raises(ContractError, match="inconsistent direction"):
        derive_adc_scale(inconsistent)


def test_blocked_profiles_are_schema_valid_explicit_negative_evidence():
    """Allow preflight artifacts without inventing required A00 measurements."""
    plan = load_mapping(PLAN_PATH)
    calibration, physical = blocked_profiles(
        plan,
        hardware_unit_id="blue-unit-01",
        calibration_instance_id="calibration-instance-01",
    )
    validate_calibration_profile(calibration, plan)
    validate_physical_profile(physical, plan)
    assert calibration["status"] == "blocked"
    assert physical["status"] == "blocked"
    assert all(
        measurement["status"] == "unavailable"
        for channel in calibration["channels"].values()
        for measurement in channel["measurements"].values()
    )
    assert all(
        entry["completion_status"] == "not-collected"
        for order in calibration["randomization_evidence"]["completed_orders"].values()
        for entry in order
    )
    with pytest.raises(ContractError, match="A10 remains blocked"):
        validate_complete_pair(calibration, physical, plan)


def test_no_owned_configuration_contains_a_personal_absolute_path():
    """Keep future profile handoffs portable and free of workstation identity."""
    source = Path("python/pidpendulum/s006_calibration.py").read_text(encoding="utf-8")
    assert "/Users/" not in source
