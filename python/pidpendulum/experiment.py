"""Common experiment entry point; Phase 2 currently implements sim only.

An experiment composes backend, scenario, controller, and safety profiles by
name. Scenarios own initial state, duration, and random seed. Experiment-local
simulation settings own numerical rates only. This separation is retained for
future ``blue`` and ``replay`` adapters.
"""

import argparse
import pathlib

import yaml

from pidpendulum.contracts import capabilities_from_names
from pidpendulum.simulator.backend import SimBackend
from pidpendulum.simulator.controllers import BoundedDriveController, DisabledController
from pidpendulum.simulator.logging import write_bundle
from pidpendulum.simulator.mechanics import (
    MechanicalParameters,
    PlantState,
    ReducedFurutaPlant,
)
from pidpendulum.simulator.runner import SimulationConfig, run_simulation


def _load_yaml(path):
    """Load one trusted, schema-tested repository configuration file."""
    with path.open() as stream:
        return yaml.safe_load(stream)


def run_sim_experiment(config_path, output_directory):
    """Resolve profiles, enforce admission/limits, run, and write one bundle."""
    experiment = _load_yaml(config_path)
    if experiment["backend"] != "sim":
        raise ValueError("Phase 2 experiment command supports backend 'sim' only")
    simulation = experiment.get("simulation", {})
    config_root = config_path.parent.parent
    scenario = _load_yaml(config_root / "scenarios" / f"{experiment['scenario']}.yaml")
    backend_profile = _load_yaml(
        config_root / "backend" / f"{experiment['backend']}.yaml"
    )
    controller_profile = _load_yaml(
        config_root / "controller" / f"{experiment['controller']}.yaml"
    )
    plant_profile = _load_yaml(config_root / "plant" / f"{experiment['plant']}.yaml")
    safety_profile = _load_yaml(config_root / "safety" / f"{experiment['safety']}.yaml")
    # Reject duplicated values that could make two users believe different
    # sources were authoritative. Scenario owns these three run semantics.
    for field in ("duration_s", "seed", "initial_state"):
        if field in simulation and simulation[field] != scenario[field]:
            raise ValueError(f"simulation.{field} conflicts with scenario.{field}")
    initial = PlantState(**scenario.get("initial_state", {}))
    plant = ReducedFurutaPlant(
        parameters=MechanicalParameters(**plant_profile["parameters"]),
        initial_state=initial,
    )
    backend = SimBackend(
        plant=plant,
        integration_step_s=simulation.get("integration_step_s", 0.00025),
    )
    # Check both declarative profile data and the constructed implementation.
    # This catches stale configuration as well as an incapable backend object.
    required = capabilities_from_names(experiment["required_capabilities"])
    declared = capabilities_from_names(backend_profile["capabilities"])
    if declared & required != required:
        missing = required & ~declared
        raise ValueError(f"backend profile lacks required capabilities: {missing!r}")
    if backend.capabilities & required != required:
        missing = required & ~backend.capabilities
        raise ValueError(f"backend lacks required capabilities: {missing!r}")
    controller_name = experiment["controller"]
    if controller_name == "disabled":
        controller = DisabledController()
    elif controller_name == "bounded_test":
        parameters = controller_profile["parameters"]
        duty = parameters["duty"]
        # The most restrictive applicable limit wins. An experiment may reduce
        # authority granted by a safety profile but can never increase it.
        maximum_duty = min(
            experiment.get("limits", {}).get("maximum_duty", 1.0),
            safety_profile["maximum_duty"],
        )
        if abs(duty) > maximum_duty:
            raise ValueError("controller duty exceeds experiment maximum_duty")
        controller = BoundedDriveController(
            duty=duty,
            active_ticks=parameters["active_ticks"],
        )
    else:
        raise ValueError(f"unknown simulation controller: {controller_name}")
    config = SimulationConfig(
        duration_s=scenario["duration_s"],
        control_period_s=simulation.get("control_period_s", 0.005),
        seed=scenario["seed"],
        visualization_period_s=simulation.get("visualization_period_s", 0.02),
        maximum_modeled_motor_current_a=safety_profile["limits"][
            "maximum_modeled_motor_current_a"
        ],
    )
    result = run_simulation(backend, controller=controller, config=config)
    manifest = write_bundle(output_directory, result, backend)
    return result, manifest


def main(argv=None):
    """Parse the stable command-line boundary and report the record hash."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--backend", choices=("sim",), required=True)
    parser.add_argument("--config", type=pathlib.Path, required=True)
    parser.add_argument("--output", type=pathlib.Path, required=True)
    arguments = parser.parse_args(argv)
    result, manifest = run_sim_experiment(arguments.config, arguments.output)
    print(
        "OK backend={} records={} sha256={}".format(
            arguments.backend,
            len(result.records),
            manifest["records_sha256"],
        )
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
