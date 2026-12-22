"""End-to-end determinism, logging, replay, and CLI tests."""

import json
import pathlib
import shutil

import pytest
import yaml
from pidpendulum.experiment import main, run_sim_experiment
from pidpendulum.simulator.backend import SimBackend
from pidpendulum.simulator.controllers import BoundedDriveController
from pidpendulum.simulator.logging import write_bundle
from pidpendulum.simulator.replay import replay_records
from pidpendulum.simulator.runner import SimulationConfig, run_simulation
from pidpendulum.simulator.visualization import visualization_records


def _run():
    """Create the same short bounded-drive fixture for bundle/replay tests."""
    backend = SimBackend(integration_step_s=0.00025)
    result = run_simulation(
        backend,
        BoundedDriveController(duty=0.05, active_ticks=4),
        config=SimulationConfig(duration_s=0.05, seed=42),
    )
    return backend, result


def test_identical_configuration_is_bitwise_deterministic(tmp_path):
    """Require byte-identical records and stable visualization scheduling."""
    first_backend, first = _run()
    second_backend, second = _run()
    first_manifest = write_bundle(tmp_path / "first", first, first_backend)
    second_manifest = write_bundle(tmp_path / "second", second, second_backend)
    assert first_manifest["records_sha256"] == second_manifest["records_sha256"]
    assert (tmp_path / "first/records.jsonl").read_bytes() == (
        tmp_path / "second/records.jsonl"
    ).read_bytes()
    assert [record.tick for record in visualization_records(first)] == [0, 4, 8]


def test_current_threshold_is_diagnostic_and_does_not_clip_motor_model():
    """Flag excessive modeled current while preserving its physical value."""
    backend = SimBackend(integration_step_s=0.00025)
    result = run_simulation(
        backend,
        BoundedDriveController(duty=1.0, active_ticks=1),
        config=SimulationConfig(duration_s=0.005, maximum_modeled_motor_current_a=0.1),
    )
    record = result.records[0]
    assert record.motor_current_limit_exceeded
    assert record.motor_current_a > 0.1
    assert record.motor_voltage_v == backend.motor.parameters.bus_voltage_v


def test_replay_recovers_raw_samples_and_applied_actions(tmp_path):
    """Prove canonical encoding loses no shared-boundary information."""
    backend, result = _run()
    write_bundle(tmp_path / "run", result, backend)
    replayed = tuple(replay_records(tmp_path / "run/records.jsonl"))
    assert len(replayed) == len(result.records)
    for (raw, action), original in zip(replayed, result.records):
        assert raw == original.raw_sample
        assert action == original.applied_action


def test_experiment_cli_writes_versioned_bundle(tmp_path):
    """Exercise the public Pixi-facing entry point and manifest contract."""
    repository = pathlib.Path(__file__).parents[2]
    output = tmp_path / "cli-run"
    assert (
        main(
            [
                "--backend",
                "sim",
                "--config",
                str(repository / "config/experiments/sim_smoke.yaml"),
                "--output",
                str(output),
            ]
        )
        == 0
    )
    manifest = json.loads((output / "manifest.json").read_text())
    assert manifest["bundle_schema_version"] == 1
    assert manifest["backend"] == "sim"
    assert manifest["contract_schema_version"] == 2
    assert manifest["record_count"] == 40
    mechanics = manifest["configuration"]["mechanics"]
    # This proves the CLI resolves the committed measured/estimated plant
    # profile instead of silently falling back to dataclass defaults.
    assert mechanics["pendulum_mass_kg"] == 0.154
    assert mechanics["arm_radius_m"] == 0.156
    # Geometry/clearance length remains distinct from the COM radius consumed
    # by the reduced equations and from the independently fitted pivot inertia.
    assert mechanics["pendulum_length_m"] == 0.135
    assert mechanics["pendulum_com_m"] == 0.065
    assert mechanics["pendulum_pivot_inertia_kg_m2"] == 0.00106


def _copy_config_tree(tmp_path):
    """Isolate mutations used to prove fail-closed configuration handling."""
    repository = pathlib.Path(__file__).parents[2]
    destination = tmp_path / "config"
    shutil.copytree(repository / "config", destination)
    return destination


def test_experiment_rejects_missing_backend_capability(tmp_path):
    """A profile cannot admit an experiment requiring an undeclared facility."""
    config_root = _copy_config_tree(tmp_path)
    experiment_path = config_root / "experiments/sim_smoke.yaml"
    experiment = yaml.safe_load(experiment_path.read_text())
    experiment["required_capabilities"].append("diagnostic_led")
    experiment_path.write_text(yaml.safe_dump(experiment))
    with pytest.raises(ValueError, match="profile lacks required capabilities"):
        run_sim_experiment(experiment_path, tmp_path / "output")


def test_experiment_rejects_controller_above_safety_limit(tmp_path):
    """Controller configuration cannot raise authority beyond the safety profile."""
    config_root = _copy_config_tree(tmp_path)
    controller_path = config_root / "controller/bounded_test.yaml"
    controller = yaml.safe_load(controller_path.read_text())
    controller["parameters"]["duty"] = 0.06
    controller_path.write_text(yaml.safe_dump(controller))
    with pytest.raises(ValueError, match="exceeds experiment maximum_duty"):
        run_sim_experiment(
            config_root / "experiments/sim_smoke.yaml", tmp_path / "output"
        )
