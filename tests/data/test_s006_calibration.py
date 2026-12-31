"""Protect the hardware-free S006 A00 calibration preparation workflow.

The tests use synthetic counts only.  They prove deterministic planning and
failure behavior; they are not evidence about the physical pendulum or permission
to operate it.
"""

from __future__ import annotations

import copy
from pathlib import Path

import pytest
import yaml
from pidpendulum.s006_calibration import (
    blocked_profiles,
    derive_adc_scale,
    derive_encoder_scale,
    finalize_observations,
    finalize_to_disk,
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


def _complete_observations() -> dict:
    """Create synthetic, fully repeated A00 evidence with no physical-data claim."""
    plan = load_mapping(PLAN_PATH)
    orders = trial_plan(plan)["orders"]
    encoder_trials = []
    for trial in orders["encoder_directions"]:
        sign = 1 if trial["direction"] == "positive" else -1
        encoder_trials.append(
            {
                **trial,
                "revolutions": 10,
                "start_count": 0,
                "end_count": sign * (10800 + trial["repetition"] - 2),
            }
        )
    adc_trials = []
    for trial in orders["adc_direction_angle_pairs"]:
        base = (100 + (trial["angle_deg"] // 90) * 1024) % 4096
        adc_trials.append({**trial, "raw_count": base + trial["repetition"] - 2})
    physical = {
        name: [1.0, 1.01, 0.99]
        for name in plan["a00"]["required_physical_parameter_fields"]
    }
    physical["gravity_m_s2"] = [9.80665, 9.80665, 9.80665]
    physical["pendulum_coordinate_sign"] = [1, 1, 1]
    return {
        "schema_version": 1,
        "bundle_id": "calibration-profile-v1-test",
        "hardware_unit_id": "blue-unit-01",
        "calibration_instance_id": "calibration-instance-01",
        "captured_at_utc": "2030-01-01T00:00:00Z",
        "repository_commit": "0" * 40,
        "tool_sha256": "1" * 64,
        "encoder_trials": encoder_trials,
        "encoder_zero_reference_counts": [0, 0, 0],
        "adc_trials": adc_trials,
        "dead_zone_intervals": [[3950, 4095], [0, 20]],
        "physical_parameter_repetitions": physical,
    }


def test_complete_ingestion_regenerates_identical_valid_profiles():
    """Prove one retained document deterministically regenerates both profiles."""
    plan = load_mapping(PLAN_PATH)
    observations = _complete_observations()
    first = finalize_observations(observations, copy.deepcopy(observations), plan)
    second = finalize_observations(observations, copy.deepcopy(observations), plan)
    assert first == second
    calibration, physical = first
    assert calibration["status"] == "complete"
    assert physical["status"] == "complete"
    assert calibration["channels"]["pendulum_adc"]["measurements"][
        "dead_zone_intervals"
    ]["value"] == [[3950, 4095], [0, 20]]
    validate_complete_pair(calibration, physical, plan)


def test_complete_ingestion_rejects_mismatch_missing_trials_and_fields():
    """Block A10 when dual entry, trial completeness, or physical fields differ."""
    plan = load_mapping(PLAN_PATH)
    primary = _complete_observations()
    mismatch = copy.deepcopy(primary)
    mismatch["encoder_zero_reference_counts"][0] = 1
    with pytest.raises(ContractError, match="dual-entry"):
        finalize_observations(primary, mismatch, plan)
    missing_trial = copy.deepcopy(primary)
    missing_trial["adc_trials"].pop()
    with pytest.raises(ContractError, match="trial IDs/order"):
        finalize_observations(missing_trial, copy.deepcopy(missing_trial), plan)
    missing_field = copy.deepcopy(primary)
    del missing_field["physical_parameter_repetitions"]["resistance_ohm"]
    with pytest.raises(ContractError, match="physical parameter fields"):
        finalize_observations(missing_field, copy.deepcopy(missing_field), plan)


@pytest.mark.parametrize(
    ("field", "value", "message"),
    [
        ("bundle_id", "person@example.com", "anonymous portable identity"),
        ("bundle_id", "../../other", "anonymous portable identity"),
        ("hardware_unit_id", "Operator Name", "anonymous portable identity"),
        ("calibration_instance_id", "/Users/person", "anonymous portable identity"),
        ("repository_commit", "not-a-commit", "40-character SHA-1"),
        ("tool_sha256", "f" * 63, "SHA-256"),
        ("captured_at_utc", "2030-01-01 00:00 local", "UTC with Z suffix"),
        ("captured_at_utc", "not-a-dateZ", "timestamp is malformed"),
    ],
)
def test_complete_ingestion_rejects_pii_paths_and_malformed_metadata(
    field: str, value: str, message: str
):
    """Keep retained identities portable, anonymous, hash-bound, and UTC-dated."""
    plan = load_mapping(PLAN_PATH)
    observations = _complete_observations()
    observations[field] = value
    with pytest.raises(ContractError, match=message):
        finalize_observations(observations, copy.deepcopy(observations), plan)


def test_complete_ingestion_rejects_missing_or_malformed_dead_zone():
    """Ensure finalization never treats an absent dead zone as continuous sensing."""
    plan = load_mapping(PLAN_PATH)
    observations = _complete_observations()
    observations["dead_zone_intervals"] = []
    with pytest.raises(ContractError, match="dead-zone evidence"):
        finalize_observations(observations, copy.deepcopy(observations), plan)
    observations["dead_zone_intervals"] = [[100, 90]]
    with pytest.raises(ContractError, match="interval is invalid"):
        finalize_observations(observations, copy.deepcopy(observations), plan)


def test_finalize_to_disk_retains_dual_entries_and_refuses_overwrite(tmp_path: Path):
    """Protect raw bytes and profiles from accidental replacement on a repeated command."""
    observations = _complete_observations()
    primary = tmp_path / "input-primary.yaml"
    verification = tmp_path / "input-verification.yaml"
    text = yaml.safe_dump(observations, sort_keys=False)
    primary.write_text(text, encoding="utf-8")
    verification.write_text(text, encoding="utf-8")
    bundle = tmp_path / "bundle"
    calibration = tmp_path / "calibration.yaml"
    physical = tmp_path / "physical.yaml"
    manifest = finalize_to_disk(
        primary,
        verification,
        bundle,
        calibration,
        physical,
        load_mapping(PLAN_PATH),
    )
    assert manifest["evidence_class"] == "PhysicalRaw"
    assert (bundle / "observations-primary.yaml").read_bytes() == primary.read_bytes()
    assert calibration.is_file() and physical.is_file()
    with pytest.raises(ContractError, match="refusing to overwrite"):
        finalize_to_disk(
            primary,
            verification,
            bundle,
            calibration,
            physical,
            load_mapping(PLAN_PATH),
        )
