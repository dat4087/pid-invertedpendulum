"""Deterministic replay and no-authority checks for hybrid shadow logs."""

import json

import pytest
from pidpendulum.contracts import BridgeMode, EstimatedState, Validity
from pidpendulum.hybrid_shadow_replay import replay_hybrid_shadow
from pidpendulum.native_controller import NativeSwingUpBalanceController


def _write_shadow_log(path, applied_bridge=BridgeMode.STANDBY):
    """Create a minimal armed log using the exact native producer profile."""
    controller = NativeSwingUpBalanceController.nominal_shadow()
    records = [
        {
            "type": "metadata",
            "recipe_id": "native-hybrid-sensor-shadow-v1",
        }
    ]
    complete = (
        Validity.ARM_POSITION
        | Validity.PENDULUM_POSITION
        | Validity.ARM_VELOCITY
        | Validity.PENDULUM_VELOCITY
    )
    for tick in range(1, 5):
        state = EstimatedState(
            validity=complete,
            sequence=tick,
            timestamp_ns=tick * 5_000_000,
            arm_position_rad=0.01 * tick,
            pendulum_position_rad=0.02 * tick,
            arm_velocity_rad_s=0.1,
            pendulum_velocity_rad_s=0.2,
        )
        action = controller.step(state, 0.005)
        records.append(
            {
                "type": "telemetry",
                "runtime_state": 2,
                "faults": 0,
                "state_validity": int(state.validity),
                "raw_sequence": state.sequence,
                "sample_time_ns": state.timestamp_ns,
                "arm_position_rad": state.arm_position_rad,
                "pendulum_position_rad": state.pendulum_position_rad,
                "arm_velocity_rad_s": state.arm_velocity_rad_s,
                "pendulum_velocity_rad_s": state.pendulum_velocity_rad_s,
                "requested_bridge": int(action.bridge_mode),
                "requested_duty": action.duty,
                "applied_bridge": int(applied_bridge),
                "applied_duty": 0.0,
                "controller_phase": int(controller.mode),
            }
        )
    path.write_text("".join(f"{json.dumps(record)}\n" for record in records))


def test_shadow_replay_matches_native_requests_modes_and_standby(tmp_path):
    """Accept exact native replay only when every applied action is STANDBY."""
    path = tmp_path / "shadow.jsonl"
    _write_shadow_log(path)
    summary = replay_hybrid_shadow(path)
    assert summary.armed_samples == 4
    assert summary.armed_segments == 1
    assert summary.maximum_requested_duty_error == 0.0
    assert summary.applied_authority_violations == 0


def test_shadow_replay_rejects_any_backend_authority(tmp_path):
    """Treat even zero-duty DRIVE as an applied-authority invariant violation."""
    path = tmp_path / "unsafe-shadow.jsonl"
    _write_shadow_log(path, applied_bridge=BridgeMode.DRIVE)
    with pytest.raises(ValueError, match="applied_authority_violations=4"):
        replay_hybrid_shadow(path)
