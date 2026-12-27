"""Validate short-horizon capture dynamics against powered Blue telemetry.

The capture optimizer needs local prediction accuracy, not agreement over an
entire chaotic swing-up.  This module repeatedly resets the maintained Furuta
plant from a measured state, replays the exact subsequent bridge commands, and
compares predicted and measured state after several MPC-relevant horizons.
COAST and SWING_UP are reported separately because passive coupling and driven
arm response exercise different uncertain parameters.
"""

from __future__ import annotations

import argparse
import dataclasses
import json
import math
from pathlib import Path

import numpy as np

from pidpendulum.contracts import Action, BridgeMode
from pidpendulum.simulator.balance_design import load_balance_plant_profile
from pidpendulum.simulator.mechanics import PlantState, ReducedFurutaPlant
from pidpendulum.simulator.motor import (
    CharacterizedMotor,
    EffectiveDriveParameters,
    MotorParameters,
)

CONTROL_PERIOD_S = 0.005
INTEGRATION_STEP_S = 0.00025
HORIZONS_S = (0.05, 0.10, 0.20, 0.30, 0.50)
PHASE_NAMES = {3: "SWING_UP", 4: "COAST"}


def load_telemetry(path):
    """Load complete powered telemetry records in release order."""
    records = []
    with Path(path).open(encoding="utf-8") as stream:
        for line in stream:
            record = json.loads(line)
            if record.get("type") == "telemetry":
                records.append(record)
    if not records:
        raise ValueError(f"{path} has no telemetry")
    return records


def _state(record):
    """Decode the four measured/estimated state channels used by control."""
    return PlantState(
        arm_position_rad=float(record["arm_position_rad"]),
        pendulum_position_rad=float(record["pendulum_position_rad"]),
        arm_velocity_rad_s=float(record["arm_velocity_rad_s"]),
        pendulum_velocity_rad_s=float(record["pendulum_velocity_rad_s"]),
    )


def _angle_error(first, second):
    """Return shortest signed error for a nominally periodic coordinate."""
    return math.atan2(math.sin(first - second), math.cos(first - second))


def _plant_parameters(profile_path):
    """Return the same effective-drive mechanical profile used by simulation."""
    parameters, _profile_id = load_balance_plant_profile(profile_path)
    # CharacterizedMotor already contains the identified effective arm losses;
    # retaining mechanical arm viscous loss would count them twice.
    return dataclasses.replace(parameters, arm_viscous_friction_n_m_s=0.0)


def predict_window(
    records,
    start_index,
    ticks,
    profile_path,
    mechanical_parameters=None,
    effective_parameters=None,
):
    """Replay logged zero-order-held actions from one measured initial state."""
    plant = ReducedFurutaPlant(
        parameters=mechanical_parameters or _plant_parameters(profile_path),
        initial_state=_state(records[start_index]),
    )
    substeps = round(CONTROL_PERIOD_S / INTEGRATION_STEP_S)
    for record in records[start_index : start_index + ticks]:
        action = Action(
            bridge_mode=BridgeMode(int(record["applied_bridge"])),
            duty=float(record["applied_duty"]),
        )
        motor = CharacterizedMotor(
            effective_parameters or EffectiveDriveParameters(),
            dataclasses.replace(
                MotorParameters(), bus_voltage_v=float(record["battery_v"])
            ),
        )
        for _ in range(substeps):
            plant.step_rk4(
                INTEGRATION_STEP_S,
                lambda velocity, selected=motor, command=action: (
                    selected.evaluate(command, velocity).arm_torque_n_m
                ),
            )
    return plant.state


def _error(predicted, measured):
    """Return one four-state prediction error with wrapped positions."""
    return (
        _angle_error(predicted.arm_position_rad, measured.arm_position_rad),
        _angle_error(predicted.pendulum_position_rad, measured.pendulum_position_rad),
        predicted.arm_velocity_rad_s - measured.arm_velocity_rad_s,
        predicted.pendulum_velocity_rad_s - measured.pendulum_velocity_rad_s,
    )


def analyze_logs(paths, profile_path="config/plant/restrained_decay_v1.yaml"):
    """Return horizon RMSE for contiguous SWING_UP and COAST windows."""
    accumulated = {
        phase: {horizon: [] for horizon in HORIZONS_S} for phase in PHASE_NAMES
    }
    for path in paths:
        records = load_telemetry(path)
        for start in range(0, len(records), 20):
            phase = int(records[start]["controller_phase"])
            if phase not in PHASE_NAMES or float(records[start]["battery_v"]) <= 0.0:
                continue
            for horizon in HORIZONS_S:
                ticks = round(horizon / CONTROL_PERIOD_S)
                target = start + ticks
                if target >= len(records):
                    continue
                window = records[start : target + 1]
                if any(
                    int(record["controller_phase"]) != phase
                    or float(record["battery_v"]) <= 0.0
                    for record in window
                ):
                    continue
                predicted = predict_window(records, start, ticks, profile_path)
                accumulated[phase][horizon].append(
                    _error(predicted, _state(records[target]))
                )

    signals = (
        "arm_position_rad",
        "pendulum_position_rad",
        "arm_velocity_rad_s",
        "pendulum_velocity_rad_s",
    )
    result = {}
    for phase, by_horizon in accumulated.items():
        phase_result = {}
        for horizon, errors in by_horizon.items():
            array = np.asarray(errors, dtype=float)
            phase_result[f"{horizon:.2f}"] = {
                "windows": len(errors),
                "rmse": (
                    dict(zip(signals, np.sqrt(np.mean(array**2, axis=0)), strict=True))
                    if errors
                    else None
                ),
            }
        result[PHASE_NAMES[phase]] = phase_result
    return {
        "analysis": "capture-short-horizon-model-validation-v1",
        "plant_profile": profile_path,
        "logs": [str(path) for path in paths],
        "stride_s": 0.1,
        "phases": result,
    }


def main(argv=None):
    """Run model validation and print stable machine-readable JSON."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("logs", nargs="+", type=Path)
    parser.add_argument(
        "--plant-profile", default="config/plant/restrained_decay_v1.yaml"
    )
    arguments = parser.parse_args(argv)
    print(
        json.dumps(
            analyze_logs(arguments.logs, arguments.plant_profile),
            indent=2,
            sort_keys=True,
        )
    )


if __name__ == "__main__":
    main()
