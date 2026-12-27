#!/usr/bin/env python3
"""Generate the deterministic S001 scalar-rollout conformance fixture."""

from __future__ import annotations

import argparse
import dataclasses
import json
import math
import sys
from pathlib import Path

# This file is also a documented command-line entry point.  Add the repository's
# source tree explicitly so direct execution works from a clean checkout without
# requiring an editable install or a caller-specific PYTHONPATH setting.
REPOSITORY_ROOT = Path(__file__).resolve().parents[1]
PYTHON_SOURCE_ROOT = REPOSITORY_ROOT / "python"
if str(PYTHON_SOURCE_ROOT) not in sys.path:
    sys.path.insert(0, str(PYTHON_SOURCE_ROOT))

from pidpendulum.rollout.reference import (
    REFERENCE_CLASS,
    STATE_ORDER,
    RolloutValidationError,
    rank_candidates,
    run_reference_rollout,
    validate_scenario,
)
from pidpendulum.simulator.mechanics import MechanicalParameters
from pidpendulum.simulator.motor import MotorParameters


def _action(mode: str, duty: float = 0.0, voltage: float = 7.4) -> dict:
    """Build one explicit requested boundary action for a generator scenario."""
    return {"bridge_mode": mode, "duty": duty, "battery_voltage_v": voltage}


def _scenario(
    identity: str,
    initial_state: list[float],
    actions: list[dict],
    *,
    plant_updates: dict | None = None,
    integration_step_s: float = 0.00025,
    control_period_s: float = 0.005,
    slew_rate_per_s: float = 1000.0,
    capture_updates: dict | None = None,
) -> dict:
    """Construct a complete self-contained scalar scenario with named variations."""
    plant = dataclasses.asdict(MechanicalParameters())
    plant.update(plant_updates or {})
    capture = {
        "angle_rad": math.radians(15.0),
        "pendulum_rate_rad_s": 3.5,
        "arm_rate_rad_s": 2.0,
        "dwell": 3,
    }
    capture.update(capture_updates or {})
    return {
        "scenario_id": identity,
        "state_order": list(STATE_ORDER),
        "initial_state": initial_state,
        "plant_parameters": plant,
        "motor_parameters": dataclasses.asdict(MotorParameters()),
        "integration_step_s": integration_step_s,
        "control_period_s": control_period_s,
        "actions": actions,
        "slew_rate_per_s": slew_rate_per_s,
        "capture": capture,
        "objective": {
            "arm_position": 0.1,
            "pendulum_position": 4.0,
            "arm_velocity": 0.2,
            "pendulum_velocity": 0.5,
            "control_effort": 0.01,
        },
    }


def scenarios() -> list[dict]:
    """Return named coverage for modes, signs, boundaries, variation, and drift."""
    zero = [0.0, 0.0, 0.0, 0.0]
    return [
        _scenario("downward-rest-coast", zero, [_action("coast")] * 4),
        _scenario("downward-rest-standby", zero, [_action("standby")] * 2),
        _scenario(
            "upright-rest-coast", [0.0, math.pi, 0.0, 0.0], [_action("coast")] * 3
        ),
        _scenario("positive-drive", zero, [_action("drive", 0.2)] * 4),
        _scenario("negative-drive", zero, [_action("drive", -0.2)] * 4),
        _scenario(
            "positive-motion-brake", [0.0, 0.2, 2.0, 0.5], [_action("brake")] * 4
        ),
        _scenario(
            "negative-motion-coast", [0.0, -0.2, -2.0, -0.5], [_action("coast")] * 4
        ),
        _scenario(
            "slew-reversal",
            zero,
            [_action("drive", 1.0), _action("drive", -1.0), _action("drive", 1.0)],
            slew_rate_per_s=20.0,
        ),
        _scenario(
            "varying-voltage-drive",
            zero,
            [_action("drive", 0.2, voltage) for voltage in (6.5, 7.0, 7.4, 6.8)],
        ),
        _scenario(
            "varied-arm-inertia",
            zero,
            [_action("drive", 0.2)] * 4,
            plant_updates={
                "arm_inertia_kg_m2": MechanicalParameters().arm_inertia_kg_m2 * 1.1
            },
        ),
        _scenario(
            "positive-wrap-crossing",
            [0.0, 2.0 * math.pi - 0.001, 0.0, 1.0],
            [_action("coast")] * 2,
        ),
        _scenario(
            "negative-wrap-crossing",
            [0.0, -2.0 * math.pi + 0.001, 0.0, -1.0],
            [_action("coast")] * 2,
        ),
        _scenario(
            "capture-inclusive-equality",
            [0.0, math.pi, 0.5, -1.0],
            [_action("coast")],
            capture_updates={
                "angle_rad": 0.1,
                "pendulum_rate_rad_s": 1.0,
                "arm_rate_rad_s": 0.5,
                "dwell": 1,
            },
        ),
        _scenario(
            "capture-dwell-reset",
            [0.0, math.pi, 0.0, 1.0],
            [_action("coast")] * 3,
            capture_updates={
                "angle_rad": 0.001,
                "pendulum_rate_rad_s": 1.0,
                "arm_rate_rad_s": 0.5,
                "dwell": 3,
            },
        ),
        _scenario(
            "reversal-sequence",
            [0.1, 0.4, 0.5, -0.25],
            [_action("drive", 0.25)] * 3 + [_action("drive", -0.25)] * 3,
        ),
        _scenario(
            "accumulating-drift",
            [0.1, 0.2, 0.3, -0.4],
            [_action("coast")] * 200,
        ),
    ]


def invalid_cases() -> list[dict]:
    """Return rejected shape, timing, parameter, range, NaN, and infinity cases."""
    base = _scenario("invalid-base", [0.0, 0.0, 0.0, 0.0], [_action("coast")])
    cases = []
    mutations = {
        "wrong-state-shape": lambda item: item.update(initial_state=[0.0, 0.0]),
        "fractional-timing": lambda item: item.update(control_period_s=0.0051),
        "negative-parameter": lambda item: item["plant_parameters"].update(
            pendulum_mass_kg=-1.0
        ),
        "duty-out-of-range": lambda item: item["actions"][0].update(duty=2.0),
        "nan-state": lambda item: item.update(initial_state=[0.0, math.nan, 0.0, 0.0]),
        "infinite-voltage": lambda item: item["actions"][0].update(
            battery_voltage_v=math.inf
        ),
    }
    for identity, mutate in mutations.items():
        candidate = json.loads(json.dumps(base))
        mutate(candidate)
        try:
            validate_scenario(candidate)
        except RolloutValidationError as error:
            cases.append({"case_id": identity, "error": str(error)})
        else:
            raise AssertionError(f"invalid fixture unexpectedly passed: {identity}")
    return cases


def generate_fixture() -> dict:
    """Run every scenario and return the complete stable fixture document."""
    scenario_values = scenarios()
    return {
        "fixture_schema_version": 1,
        "reference_class": REFERENCE_CLASS,
        "state_order": list(STATE_ORDER),
        "shapes": {
            "scalar_input_state": [4],
            "batch_input_states": ["batch", 4],
            "scalar_rollout_states": ["time", 4],
            "batch_rollout_states": ["batch", "time", 4],
        },
        "tolerances": {
            "short_horizon_max_boundaries": 20,
            "state_absolute_short": 5e-11,
            "state_absolute_long": 5e-10,
            "diagnostic_absolute": 5e-12,
            "relative": 5e-12,
            "objective_absolute": 5e-10,
            "decisions": "exact",
        },
        "scenarios": [
            {"input": scenario, "expected": run_reference_rollout(scenario)}
            for scenario in scenario_values
        ],
        "invalid_cases": invalid_cases(),
        "tie_break_example": {
            "candidates": [["candidate-b", 1.0], ["candidate-a", 1.0 + 1e-10]],
            "cost_tolerance": 1e-9,
            "expected_order": rank_candidates(
                [("candidate-b", 1.0), ("candidate-a", 1.0 + 1e-10)], 1e-9
            ),
        },
    }


def main(argv: list[str] | None = None) -> int:
    """Generate the reference JSON using canonical formatting and a final newline."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--output",
        type=Path,
        default=Path("tests/fixtures/rollout/scalar_binary64_v1.json"),
    )
    arguments = parser.parse_args(argv)
    fixture = generate_fixture()
    arguments.output.parent.mkdir(parents=True, exist_ok=True)
    arguments.output.write_text(
        json.dumps(fixture, indent=2, sort_keys=True, allow_nan=False) + "\n"
    )
    print(f"generated {arguments.output} scenarios={len(fixture['scenarios'])}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
