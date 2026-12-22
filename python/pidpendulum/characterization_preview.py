"""Simulate and report a candidate native motor-characterization recipe."""

import argparse
import json
import pathlib

import yaml

from pidpendulum.bundle_report import write_bundle_report
from pidpendulum.simulator.backend import SimBackend
from pidpendulum.simulator.controllers import BoundedDriveController
from pidpendulum.simulator.logging import write_bundle
from pidpendulum.simulator.mechanics import MechanicalParameters, ReducedFurutaPlant
from pidpendulum.simulator.motor import MotorParameters, QuasiStaticMotor
from pidpendulum.simulator.runner import SimulationConfig, run_simulation


def preview_characterization_recipe(recipe_path, plant_path, output_directory):
    """Run one 200 Hz candidate pulse and emit a common bundle plus report.

    This is a model-risk preview, not hardware authorization. The simple
    controller matches duty and tick duration; the candidate's 4 duty/s slew
    limit permits its complete 0.02 command in one 5 ms release, so no separate
    simulated limiter changes this particular waveform.
    """
    with recipe_path.open() as stream:
        recipe = yaml.safe_load(stream)
    with plant_path.open() as stream:
        plant_profile = yaml.safe_load(stream)
    control_period_s = 0.005
    active_ticks_exact = recipe["duration_ms"] / (control_period_s * 1000.0)
    if active_ticks_exact != int(active_ticks_exact):
        raise ValueError("recipe duration must contain complete 200 Hz intervals")
    if abs(recipe["duty"]) > recipe["maximum_duty"]:
        raise ValueError("recipe duty exceeds its independent maximum")
    if abs(recipe["duty"]) > recipe["maximum_duty_slew_per_s"] * control_period_s:
        raise ValueError("candidate preview requires a multi-tick slew model")

    output_directory.mkdir(parents=True, exist_ok=False)
    backend = SimBackend(
        plant=ReducedFurutaPlant(
            parameters=MechanicalParameters(**plant_profile["parameters"])
        ),
        # Preview the highest recipe-admitted bus voltage so the initial-current
        # estimate is conservative within this declared voltage window.
        motor=QuasiStaticMotor(
            MotorParameters(bus_voltage_v=recipe["maximum_battery_voltage_v"])
        ),
        integration_step_s=0.00025,
    )
    result = run_simulation(
        backend,
        BoundedDriveController(
            duty=recipe["duty"], active_ticks=int(active_ticks_exact)
        ),
        config=SimulationConfig(
            duration_s=0.5,
            control_period_s=control_period_s,
            maximum_modeled_motor_current_a=0.25,
        ),
    )
    bundle_directory = output_directory / "bundle"
    manifest = write_bundle(
        bundle_directory,
        result,
        backend,
        extra_configuration={
            "motor_characterization_recipe": recipe,
            "plant_profile_id": plant_profile["profile_id"],
        },
    )
    report = write_bundle_report(bundle_directory, output_directory / "report")
    preview = {
        "preview_schema_version": 1,
        "recipe_id": recipe["recipe_id"],
        "modeled_peak_abs_current_a": max(
            abs(record.motor_current_a) for record in result.records
        ),
        "modeled_peak_abs_arm_velocity_rad_s": max(
            abs(record.true_state.arm_velocity_rad_s) for record in result.records
        ),
        "modeled_peak_abs_arm_position_rad": max(
            abs(record.true_state.arm_position_rad) for record in result.records
        ),
        "drive_sample_count": report["drive_sample_count"],
        "records_sha256": manifest["records_sha256"],
        "hardware_authorized": False,
    }
    (output_directory / "preview.json").write_text(
        json.dumps(preview, indent=2, sort_keys=True) + "\n"
    )
    return preview


def main(argv=None):
    """Parse candidate paths and report conservative modeled peak values."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--recipe", type=pathlib.Path, required=True)
    parser.add_argument(
        "--plant",
        type=pathlib.Path,
        default=pathlib.Path("config/plant/initial_estimate.yaml"),
    )
    parser.add_argument("--output", type=pathlib.Path, required=True)
    arguments = parser.parse_args(argv)
    preview = preview_characterization_recipe(
        arguments.recipe, arguments.plant, arguments.output
    )
    print(
        "OK recipe={} peak_current_a={:.6g} hardware_authorized=0".format(
            preview["recipe_id"], preview["modeled_peak_abs_current_a"]
        )
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
