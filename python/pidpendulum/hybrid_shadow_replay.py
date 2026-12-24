"""Replay Blue hybrid-shadow telemetry through the identical native profile.

The hardware shadow daemon evaluates the production-candidate native controller
from live estimator states, records its requested action and mode, and then uses
an independent final limiter plus a sensor-only backend to force STANDBY. This
module verifies both halves: deterministic controller replay and the invariant
that no applied motor authority appears in the log.
"""

from __future__ import annotations

import argparse
import dataclasses
import json
import math
import pathlib

from pidpendulum.contracts import BridgeMode, EstimatedState, Fault, Validity
from pidpendulum.native_controller import NativeSwingUpBalanceController

_SHADOW_RECIPE_ID = "native-hybrid-sensor-shadow-v1"
_ARMED_MANUAL_RUNTIME_STATE = 2


@dataclasses.dataclass(frozen=True)
class HybridShadowReplaySummary:
    """Determinism and no-authority metrics from one complete shadow log."""

    armed_samples: int
    armed_segments: int
    maximum_requested_duty_error: float
    requested_action_mismatches: int
    mode_mismatches: int
    applied_authority_violations: int


def _estimated_state(record):
    """Reconstruct the controller input fields emitted by native JSON logging."""
    return EstimatedState(
        validity=Validity(record["state_validity"]),
        faults=Fault(record["faults"]),
        sequence=record["raw_sequence"],
        timestamp_ns=record["sample_time_ns"],
        arm_position_rad=record["arm_position_rad"],
        pendulum_position_rad=record["pendulum_position_rad"],
        arm_velocity_rad_s=record["arm_velocity_rad_s"],
        pendulum_velocity_rad_s=record["pendulum_velocity_rad_s"],
    )


def replay_hybrid_shadow(path):
    """Verify native replay, mode telemetry, and applied STANDBY invariants."""
    records = [json.loads(line) for line in pathlib.Path(path).read_text().splitlines()]
    if not records or records[0].get("type") != "metadata":
        raise ValueError("hybrid shadow log must begin with metadata")
    if records[0].get("recipe_id") != _SHADOW_RECIPE_ID:
        raise ValueError("log is not the native hybrid sensor-shadow profile")

    controller = NativeSwingUpBalanceController.nominal_shadow()
    armed_samples = 0
    armed_segments = 0
    maximum_error = 0.0
    action_mismatches = 0
    mode_mismatches = 0
    authority_violations = 0
    previously_armed = False

    for record in records[1:]:
        if record.get("type") != "telemetry":
            continue
        armed = record["runtime_state"] == _ARMED_MANUAL_RUNTIME_STATE
        if not armed:
            previously_armed = False
            continue
        if not previously_armed:
            controller.reset()
            armed_segments += 1
        previously_armed = True
        armed_samples += 1

        action = controller.step(_estimated_state(record), 0.005)
        requested_mode = BridgeMode(record["requested_bridge"])
        requested_duty = record["requested_duty"]
        duty_error = abs(action.duty - requested_duty)
        maximum_error = max(maximum_error, duty_error)
        if action.bridge_mode is not requested_mode or duty_error > 1e-12:
            action_mismatches += 1
        if int(controller.mode) != record["controller_phase"]:
            mode_mismatches += 1
        if record["applied_bridge"] != int(BridgeMode.STANDBY) or not math.isclose(
            record["applied_duty"], 0.0, abs_tol=0.0
        ):
            authority_violations += 1

    if armed_samples == 0:
        raise ValueError("hybrid shadow log contains no armed controller samples")
    summary = HybridShadowReplaySummary(
        armed_samples=armed_samples,
        armed_segments=armed_segments,
        maximum_requested_duty_error=maximum_error,
        requested_action_mismatches=action_mismatches,
        mode_mismatches=mode_mismatches,
        applied_authority_violations=authority_violations,
    )
    if action_mismatches or mode_mismatches or authority_violations:
        raise ValueError(f"hybrid shadow replay mismatch: {summary}")
    return summary


def main(argv=None):
    """Run deterministic shadow-log validation from the command line."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", type=pathlib.Path)
    args = parser.parse_args(argv)
    summary = replay_hybrid_shadow(args.log)
    print(
        "OK"
        f" armed_samples={summary.armed_samples}"
        f" armed_segments={summary.armed_segments}"
        f" max_duty_error={summary.maximum_requested_duty_error:.3g}"
        " applied_authority_violations=0"
    )


if __name__ == "__main__":  # pragma: no cover - exercised through Pixi task
    main()
