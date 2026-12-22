"""Backend-independent experiment bundle reporting tests."""

import json

from pidpendulum.bundle_report import write_bundle_report
from pidpendulum.simulator.backend import SimBackend
from pidpendulum.simulator.controllers import BoundedDriveController
from pidpendulum.simulator.logging import write_bundle
from pidpendulum.simulator.runner import SimulationConfig, run_simulation


def test_report_validates_and_plots_common_simulation_bundle(tmp_path):
    """Protect the shared report path using a deterministic actuation event."""
    backend = SimBackend(integration_step_s=0.00025)
    result = run_simulation(
        backend,
        BoundedDriveController(duty=0.05, active_ticks=2),
        config=SimulationConfig(duration_s=0.025, seed=1),
    )
    bundle = tmp_path / "bundle"
    write_bundle(bundle, result, backend)
    output = tmp_path / "report"
    summary = write_bundle_report(bundle, output)
    assert summary["backend"] == "sim"
    assert summary["record_count"] == len(result.records)
    assert summary["drive_sample_count"] == 2
    assert summary["maximum_abs_applied_duty"] == 0.05
    assert (output / "overview.png").stat().st_size > 0
    assert (output / "event.png").stat().st_size > 0
    assert json.loads((output / "summary.json").read_text()) == summary
