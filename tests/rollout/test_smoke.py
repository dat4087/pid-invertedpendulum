"""Verify the S001 scenario-to-rollout-to-run-record interoperability path."""

from __future__ import annotations

import hashlib
import json
from pathlib import Path

import jsonschema
import pytest
import yaml
from pidpendulum.rollout import smoke
from pidpendulum.rollout.reference import RolloutValidationError

ROOT = Path(__file__).parents[2]
CONFIG = ROOT / "config" / "experiments" / "model_learning_smoke.yaml"


def _workspace(tmp_path: Path) -> tuple[Path, Path]:
    """Copy only declared metadata inputs into a results-free repository fixture."""
    root = tmp_path / "repo"
    paths = [
        CONFIG.relative_to(ROOT),
        Path("config/datasets/existing_results.yaml"),
        Path("config/datasets/source_inventory.yaml"),
        Path("config/schemas/dataset_manifest.schema.json"),
        Path("config/schemas/experiment_run.schema.json"),
        Path("docs/contracts/ROLLOUT_BACKEND_CONTRACT.md"),
        Path("python/pidpendulum/rollout/reference.py"),
        Path("tests/fixtures/rollout/scalar_binary64_v1.json"),
        Path("pixi.lock"),
    ]
    for relative in paths:
        target = root / relative
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_bytes((ROOT / relative).read_bytes())
    return root, root / CONFIG.relative_to(ROOT)


def _config(path: Path) -> dict:
    """Load a mutable smoke configuration for one negative case."""
    return yaml.safe_load(path.read_text())


def _rebind_frozen_input(config_path: Path, relative: str, target: Path) -> None:
    """Update a disposable config hash so a semantic negative reaches validation."""
    config = _config(config_path)
    config["frozen_inputs"][relative] = hashlib.sha256(target.read_bytes()).hexdigest()
    config_path.write_text(yaml.safe_dump(config, sort_keys=False))


def test_smoke_runs_without_results_and_is_deterministic(tmp_path, monkeypatch):
    """Prove metadata-only execution and equality of declared deterministic fields."""
    root, config = _workspace(tmp_path)
    monkeypatch.setattr(smoke, "_git_identity", lambda _root: ("fixture", None))
    first = smoke.execute_smoke(config, root / "build/first", root)
    second = smoke.execute_smoke(config, root / "build/second", root)

    assert not (root / "results").exists()
    assert smoke.deterministic_projection(first) == smoke.deterministic_projection(
        second
    )
    assert "execution.started_at" in first["field_classes"]["observational"]


@pytest.mark.parametrize(
    ("field", "value", "message"),
    [
        ("dataset_manifest", "config/datasets/missing.yaml", "missing"),
        ("scenario_id", "missing-scenario", "resolve exactly once"),
        ("backend", "alternate-simulator", "was substituted"),
    ],
)
def test_smoke_rejects_missing_or_substituted_input(tmp_path, field, value, message):
    """Reject absent manifests and undeclared implementation/scenario substitution."""
    root, config_path = _workspace(tmp_path)
    config = _config(config_path)
    config[field] = value
    config_path.write_text(yaml.safe_dump(config, sort_keys=False))

    with pytest.raises(smoke.SmokeValidationError, match=message):
        smoke.execute_smoke(config_path, root / "build/out", root)
    assert not (root / "build/out/run-record.yaml").exists()


def test_smoke_rejects_changed_manifest_hash(tmp_path):
    """Reject source substitution through the inventory-binding contract."""
    root, config = _workspace(tmp_path)
    manifest_path = root / "config/datasets/existing_results.yaml"
    manifest = yaml.safe_load(manifest_path.read_text())
    manifest["sources"][0]["sha256"] = "0" * 64
    manifest_path.write_text(yaml.safe_dump(manifest, sort_keys=False))

    with pytest.raises(ValueError, match="hash differs"):
        smoke.execute_smoke(config, root / "build/out", root)


def test_smoke_rejects_invalid_units_and_numerics(tmp_path):
    """Reject ambiguous manifest units and nonfinite scenario values."""
    root, config = _workspace(tmp_path)
    manifest_path = root / "config/datasets/existing_results.yaml"
    manifest = yaml.safe_load(manifest_path.read_text())
    manifest["coordinates"]["units"] = "unknown"
    manifest_path.write_text(yaml.safe_dump(manifest, sort_keys=False))
    _rebind_frozen_input(config, "config/datasets/existing_results.yaml", manifest_path)
    with pytest.raises(jsonschema.ValidationError):
        smoke.execute_smoke(config, root / "build/units", root)

    root, config = _workspace(tmp_path / "numeric")
    fixture_path = root / "tests/fixtures/rollout/scalar_binary64_v1.json"
    fixture = json.loads(fixture_path.read_text())
    fixture["scenarios"][0]["input"]["initial_state"][0] = float("nan")
    fixture_path.write_text(json.dumps(fixture))
    _rebind_frozen_input(
        config, "tests/fixtures/rollout/scalar_binary64_v1.json", fixture_path
    )
    with pytest.raises(RolloutValidationError):
        smoke.execute_smoke(config, root / "build/numeric", root)


def test_smoke_rejects_simulator_failure_without_success_record(tmp_path, monkeypatch):
    """Propagate simulator failure without manufacturing favorable evidence."""
    root, config = _workspace(tmp_path)

    def fail(_scenario):
        """Inject a simulator exception after all input validation succeeds."""
        raise RuntimeError("injected simulator failure")

    monkeypatch.setattr(smoke, "run_reference_rollout", fail)
    with pytest.raises(RuntimeError, match="injected"):
        smoke.execute_smoke(config, root / "build/out", root)
    assert not (root / "build/out/run-record.yaml").exists()


def test_smoke_rejects_substituted_frozen_fixture(tmp_path):
    """Reject a changed frozen fixture before trusting its self-declared tolerances."""
    root, config = _workspace(tmp_path)
    fixture_path = root / "tests/fixtures/rollout/scalar_binary64_v1.json"
    fixture = json.loads(fixture_path.read_text())
    fixture["scenarios"][3]["expected"]["terminal_classification"] = "captured"
    fixture_path.write_text(json.dumps(fixture))

    with pytest.raises(smoke.SmokeValidationError, match="frozen input hash differs"):
        smoke.execute_smoke(config, root / "build/out", root)


def test_smoke_rejects_wrong_reference_with_loosened_tolerances(tmp_path):
    """A fixture cannot conceal a wrong nonselected result by relaxing itself."""
    root, config = _workspace(tmp_path)
    fixture_path = root / "tests/fixtures/rollout/scalar_binary64_v1.json"
    fixture = json.loads(fixture_path.read_text())
    for name in fixture["tolerances"]:
        if name not in {"short_horizon_max_boundaries", "decisions"}:
            fixture["tolerances"][name] = 1.0
    fixture["scenarios"][0]["expected"]["states"][1][0] += 0.5
    fixture_path.write_text(json.dumps(fixture))

    with pytest.raises(smoke.SmokeValidationError, match="frozen input hash differs"):
        smoke.execute_smoke(config, root / "build/out", root)


def test_run_record_reports_frozen_input_identities(tmp_path, monkeypatch):
    """Keep every consumed WS04 identity inside deterministic run evidence."""
    root, config = _workspace(tmp_path)
    monkeypatch.setattr(smoke, "_git_identity", lambda _root: ("fixture", None))
    record = smoke.execute_smoke(config, root / "build/out", root)
    identity_result = next(
        result
        for result in record["acceptance_results"]
        if result["name"] == "frozen-input-identities"
    )
    assert identity_result["values"] == _config(config)["frozen_inputs"]
    assert "acceptance_results" in record["field_classes"]["deterministic"]


def test_smoke_validates_output_schema_before_writing_record(tmp_path, monkeypatch):
    """A run-schema failure must occur before the success record is published."""
    root, config = _workspace(tmp_path)

    def reject(_record, _schema):
        """Inject run-schema rejection before the record publication step."""
        raise ValueError("injected output-schema failure")

    monkeypatch.setattr(smoke, "validate_run_record", reject)
    with pytest.raises(ValueError, match="output-schema"):
        smoke.execute_smoke(config, root / "build/out", root)
    assert not (root / "build/out/run-record.yaml").exists()
