"""Scalar binary64 rollout semantics frozen by S001.WS03.

This module is an orchestration layer over the maintained nonlinear plant and motor.
It defines validation, boundary timing, duty slew, periodic-error scoring, capture
dwell, and deterministic candidate ordering without changing the plant equations.
"""

from __future__ import annotations

import dataclasses
import math
from typing import Any

from pidpendulum.contracts import Action, BridgeMode
from pidpendulum.simulator.backend import SimBackend
from pidpendulum.simulator.mechanics import (
    MechanicalParameters,
    PlantState,
    ReducedFurutaPlant,
)
from pidpendulum.simulator.motor import MotorParameters, QuasiStaticMotor

STATE_ORDER = (
    "arm_position_rad",
    "pendulum_position_rad",
    "arm_velocity_rad_s",
    "pendulum_velocity_rad_s",
)
BRIDGE_MODES = {mode.name.lower(): mode for mode in BridgeMode}
REFERENCE_CLASS = "scalar-python-binary64-v1"


class RolloutValidationError(ValueError):
    """Typed rejection of malformed, ambiguous, or nonfinite rollout input."""


def periodic_error(angle_rad: float, target_rad: float) -> float:
    """Return the signed shortest angular error in the half-open interval [-pi, pi)."""
    return (angle_rad - target_rad + math.pi) % (2.0 * math.pi) - math.pi


def _finite_number(value: Any, name: str) -> float:
    """Convert one scalar to float and reject booleans, non-numbers, and nonfinite values."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise RolloutValidationError(f"{name} must be numeric")
    converted = float(value)
    if not math.isfinite(converted):
        raise RolloutValidationError(f"{name} must be finite")
    return converted


def _state_from_values(values: Any) -> PlantState:
    """Decode exactly four finite values in canonical state order."""
    if not isinstance(values, list) or len(values) != len(STATE_ORDER):
        raise RolloutValidationError("initial_state must have four canonical values")
    return PlantState(
        *(_finite_number(value, name) for value, name in zip(values, STATE_ORDER))
    )


def _parameters(data: dict[str, Any], cls: type, label: str):
    """Construct a frozen parameter dataclass with explicit fields and typed errors."""
    if not isinstance(data, dict):
        raise RolloutValidationError(f"{label} parameters must be a mapping")
    allowed = {field.name for field in dataclasses.fields(cls)}
    unknown = set(data) - allowed
    if unknown:
        raise RolloutValidationError(f"unknown {label} parameters: {sorted(unknown)}")
    try:
        result = cls(
            **{name: _finite_number(value, name) for name, value in data.items()}
        )
        result.validate()
    except (TypeError, ValueError) as error:
        raise RolloutValidationError(f"invalid {label} parameters") from error
    return result


def validate_scenario(scenario: dict[str, Any]) -> None:
    """Reject inputs whose shapes, units, timing, actions, or scoring are ambiguous."""
    required = {
        "scenario_id",
        "state_order",
        "initial_state",
        "plant_parameters",
        "motor_parameters",
        "integration_step_s",
        "control_period_s",
        "actions",
        "slew_rate_per_s",
        "capture",
        "objective",
    }
    if not isinstance(scenario, dict) or set(scenario) != required:
        raise RolloutValidationError("scenario fields do not match reference contract")
    if scenario["state_order"] != list(STATE_ORDER):
        raise RolloutValidationError("state_order is not canonical")
    if not isinstance(scenario["scenario_id"], str) or not scenario["scenario_id"]:
        raise RolloutValidationError("scenario_id must be nonempty")
    _state_from_values(scenario["initial_state"])
    _parameters(scenario["plant_parameters"], MechanicalParameters, "plant")
    _parameters(scenario["motor_parameters"], MotorParameters, "motor")
    integration_step = _finite_number(
        scenario["integration_step_s"], "integration_step_s"
    )
    control_period = _finite_number(scenario["control_period_s"], "control_period_s")
    if integration_step <= 0.0 or control_period <= 0.0:
        raise RolloutValidationError("timing must be positive")
    ratio = control_period / integration_step
    if not math.isclose(ratio, round(ratio), abs_tol=1e-12) or round(ratio) < 1:
        raise RolloutValidationError("control period must be an exact step multiple")
    slew = _finite_number(scenario["slew_rate_per_s"], "slew_rate_per_s")
    if slew <= 0.0:
        raise RolloutValidationError("slew rate must be positive")
    actions = scenario["actions"]
    if not isinstance(actions, list) or not actions:
        raise RolloutValidationError("actions must be a nonempty list")
    for index, command in enumerate(actions):
        if not isinstance(command, dict) or set(command) != {
            "bridge_mode",
            "duty",
            "battery_voltage_v",
        }:
            raise RolloutValidationError(f"action {index} fields are invalid")
        if command["bridge_mode"] not in BRIDGE_MODES:
            raise RolloutValidationError(f"action {index} bridge mode is invalid")
        duty = _finite_number(command["duty"], f"action {index} duty")
        voltage = _finite_number(
            command["battery_voltage_v"], f"action {index} voltage"
        )
        if not -1.0 <= duty <= 1.0 or voltage <= 0.0:
            raise RolloutValidationError(f"action {index} duty/voltage is invalid")
        if command["bridge_mode"] != "drive" and duty != 0.0:
            raise RolloutValidationError("non-drive action must have zero duty")
    capture = scenario["capture"]
    capture_fields = {"angle_rad", "pendulum_rate_rad_s", "arm_rate_rad_s", "dwell"}
    if not isinstance(capture, dict) or set(capture) != capture_fields:
        raise RolloutValidationError("capture fields are invalid")
    if not isinstance(capture["dwell"], int) or capture["dwell"] < 1:
        raise RolloutValidationError("capture dwell must be a positive integer")
    for name in capture_fields - {"dwell"}:
        if _finite_number(capture[name], name) <= 0.0:
            raise RolloutValidationError("capture limits must be positive")
    objective = scenario["objective"]
    required_terms = {
        "arm_position",
        "pendulum_position",
        "arm_velocity",
        "pendulum_velocity",
        "control_effort",
    }
    if not isinstance(objective, dict) or set(objective) != required_terms:
        raise RolloutValidationError("objective terms are invalid")
    for name, value in objective.items():
        if _finite_number(value, name) < 0.0:
            raise RolloutValidationError("objective weights must be nonnegative")


def _inside_capture(state: PlantState, limits: dict[str, Any]) -> bool:
    """Apply inclusive upright angle/rate capture boundaries."""
    return bool(
        abs(periodic_error(state.pendulum_position_rad, math.pi)) <= limits["angle_rad"]
        and abs(state.pendulum_velocity_rad_s) <= limits["pendulum_rate_rad_s"]
        and abs(state.arm_velocity_rad_s) <= limits["arm_rate_rad_s"]
    )


def _objective_terms(
    state: PlantState, applied_duties: list[float], weights: dict[str, float]
) -> dict[str, float]:
    """Return named terminal quadratic terms without cancellation."""
    values = {
        "arm_position": weights["arm_position"] * state.arm_position_rad**2,
        "pendulum_position": weights["pendulum_position"]
        * periodic_error(state.pendulum_position_rad, math.pi) ** 2,
        "arm_velocity": weights["arm_velocity"] * state.arm_velocity_rad_s**2,
        "pendulum_velocity": weights["pendulum_velocity"]
        * state.pendulum_velocity_rad_s**2,
        "control_effort": weights["control_effort"]
        * sum(duty * duty for duty in applied_duties),
    }
    values["total"] = sum(values.values())
    return values


def run_reference_rollout(scenario: dict[str, Any]) -> dict[str, Any]:
    """Execute one validated scalar rollout and return JSON-compatible output.

    Returned states include time zero and every post-interval boundary. Commands are
    slew-limited at boundaries, zero-order held through all RK4 stages, and evaluated
    with that interval's battery voltage. Capture dwell examines every stored state,
    resets on the first outside state, and latches once the inclusive dwell count is
    reached.
    """
    validate_scenario(scenario)
    plant_parameters = _parameters(
        scenario["plant_parameters"], MechanicalParameters, "plant"
    )
    motor_parameters = _parameters(
        scenario["motor_parameters"], MotorParameters, "motor"
    )
    plant = ReducedFurutaPlant(
        parameters=plant_parameters,
        initial_state=_state_from_values(scenario["initial_state"]),
    )
    backend = SimBackend(
        plant=plant,
        motor=QuasiStaticMotor(motor_parameters),
        integration_step_s=scenario["integration_step_s"],
    )
    states = [list(dataclasses.astuple(plant.state))]
    applied_actions = []
    diagnostics = []
    previous_duty = 0.0
    dwell_count = 1 if _inside_capture(plant.state, scenario["capture"]) else 0
    captured = dwell_count >= scenario["capture"]["dwell"]
    capture_boundary = 0 if captured else None
    max_delta = scenario["slew_rate_per_s"] * scenario["control_period_s"]

    for boundary, command in enumerate(scenario["actions"], 1):
        mode = BRIDGE_MODES[command["bridge_mode"]]
        requested_duty = command["duty"]
        if mode == BridgeMode.DRIVE:
            applied_duty = min(
                previous_duty + max_delta,
                max(previous_duty - max_delta, requested_duty),
            )
        else:
            applied_duty = 0.0
        previous_duty = applied_duty
        parameters = dataclasses.replace(
            motor_parameters, bus_voltage_v=command["battery_voltage_v"]
        )
        backend.motor = QuasiStaticMotor(parameters)
        action = Action(bridge_mode=mode, duty=applied_duty)
        backend.apply(action)
        interval_start = backend.last_motor_result
        backend.advance(scenario["control_period_s"])
        interval_end = backend.last_motor_result
        state = backend.plant.state
        states.append(list(dataclasses.astuple(state)))
        applied_actions.append(
            {
                "bridge_mode": command["bridge_mode"],
                "requested_duty": requested_duty,
                "applied_duty": applied_duty,
                "battery_voltage_v": command["battery_voltage_v"],
            }
        )
        diagnostics.append(
            {
                "start_voltage_v": interval_start.armature_voltage_v,
                "start_current_a": interval_start.current_a,
                "start_torque_n_m": interval_start.arm_torque_n_m,
                "end_voltage_v": interval_end.armature_voltage_v,
                "end_current_a": interval_end.current_a,
                "end_torque_n_m": interval_end.arm_torque_n_m,
            }
        )
        if _inside_capture(state, scenario["capture"]):
            dwell_count += 1
        else:
            dwell_count = 0
        if not captured and dwell_count >= scenario["capture"]["dwell"]:
            captured = True
            capture_boundary = boundary

    terminal = backend.plant.state
    return {
        "scenario_id": scenario["scenario_id"],
        "reference_class": REFERENCE_CLASS,
        "state_order": list(STATE_ORDER),
        "state_shape": [len(states), len(STATE_ORDER)],
        "action_shape": [len(applied_actions), 4],
        "control_period_s": scenario["control_period_s"],
        "integration_step_s": scenario["integration_step_s"],
        "states": states,
        "applied_actions": applied_actions,
        "motor_diagnostics": diagnostics,
        "capture": {
            "captured": captured,
            "first_boundary": capture_boundary,
            "terminal_dwell_count": dwell_count,
        },
        "objective": _objective_terms(
            terminal,
            [action["applied_duty"] for action in applied_actions],
            scenario["objective"],
        ),
        "terminal_classification": "captured" if captured else "not_captured",
    }


def rank_candidates(
    candidates: list[tuple[str, float]], cost_tolerance: float
) -> list[str]:
    """Rank costs with lexical tie-breaking inside a finite nonnegative tolerance."""
    tolerance = _finite_number(cost_tolerance, "cost_tolerance")
    if tolerance < 0.0:
        raise RolloutValidationError("cost tolerance must be nonnegative")
    if not candidates or len({identity for identity, _ in candidates}) != len(
        candidates
    ):
        raise RolloutValidationError("candidate identities must be nonempty and unique")
    remaining = [
        (identity, _finite_number(cost, f"cost {identity}"))
        for identity, cost in candidates
    ]
    result = []
    while remaining:
        minimum = min(cost for _, cost in remaining)
        tied = sorted(
            identity for identity, cost in remaining if cost <= minimum + tolerance
        )
        selected = tied[0]
        result.append(selected)
        remaining = [item for item in remaining if item[0] != selected]
    return result


def _compare_values(
    actual: Any, expected: Any, *, absolute_tolerance: float, relative_tolerance: float
) -> None:
    """Recursively compare JSON values while keeping decisions and shapes exact."""
    if isinstance(expected, bool) or expected is None or isinstance(expected, str):
        if actual != expected:
            raise AssertionError(f"exact value differs: {actual!r} != {expected!r}")
        return
    if isinstance(expected, (int, float)) and not isinstance(expected, bool):
        if not isinstance(actual, (int, float)) or not math.isclose(
            float(actual),
            float(expected),
            abs_tol=absolute_tolerance,
            rel_tol=relative_tolerance,
        ):
            raise AssertionError(f"numeric value differs: {actual!r} != {expected!r}")
        return
    if isinstance(expected, list):
        if not isinstance(actual, list) or len(actual) != len(expected):
            raise AssertionError("list shape differs")
        for actual_item, expected_item in zip(actual, expected, strict=True):
            _compare_values(
                actual_item,
                expected_item,
                absolute_tolerance=absolute_tolerance,
                relative_tolerance=relative_tolerance,
            )
        return
    if isinstance(expected, dict):
        if not isinstance(actual, dict) or set(actual) != set(expected):
            raise AssertionError("mapping fields differ")
        for key in expected:
            _compare_values(
                actual[key],
                expected[key],
                absolute_tolerance=absolute_tolerance,
                relative_tolerance=relative_tolerance,
            )
        return
    raise TypeError(f"unsupported fixture value {type(expected).__name__}")


def verify_fixture_document(fixture: dict[str, Any]) -> None:
    """Replay and compare every scenario plus frozen shape and tie semantics."""
    if fixture.get("fixture_schema_version") != 1:
        raise AssertionError("fixture schema version differs")
    if fixture.get("reference_class") != REFERENCE_CLASS:
        raise AssertionError("reference class differs")
    if fixture.get("state_order") != list(STATE_ORDER):
        raise AssertionError("fixture state order differs")
    expected_shapes = {
        "scalar_input_state": [4],
        "batch_input_states": ["batch", 4],
        "scalar_rollout_states": ["time", 4],
        "batch_rollout_states": ["batch", "time", 4],
    }
    if fixture.get("shapes") != expected_shapes:
        raise AssertionError("fixture shape contract differs")
    tolerances = fixture["tolerances"]
    for case in fixture["scenarios"]:
        actual = run_reference_rollout(case["input"])
        boundary_count = len(case["input"]["actions"])
        state_tolerance = (
            tolerances["state_absolute_short"]
            if boundary_count <= tolerances["short_horizon_max_boundaries"]
            else tolerances["state_absolute_long"]
        )
        # A single conservative tolerance applies recursively; decisions remain
        # exact because booleans/strings/None never take the numeric path.
        _compare_values(
            actual,
            case["expected"],
            absolute_tolerance=max(
                state_tolerance,
                tolerances["diagnostic_absolute"],
                tolerances["objective_absolute"],
            ),
            relative_tolerance=tolerances["relative"],
        )
    tie = fixture["tie_break_example"]
    actual_order = rank_candidates(
        [(identity, cost) for identity, cost in tie["candidates"]],
        tie["cost_tolerance"],
    )
    if actual_order != tie["expected_order"]:
        raise AssertionError("candidate tie order differs")
