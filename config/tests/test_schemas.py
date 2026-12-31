"""Validate committed configuration examples and schema-version rejection."""

import json
import pathlib

import jsonschema
import pytest
import yaml

CONFIG_ROOT = pathlib.Path(__file__).parents[1]

CONFIG_KINDS = (
    "analysis",
    "reversal",
    "swingup",
    "hybrid",
    "hybrid_tuning",
    "hybrid_robustness",
    "plant",
    "calibration",
    "controller",
    "backend",
    "safety",
    "scenarios",
    "experiments",
    "runtime",
    "motor_characterization",
    "motor_system_id",
    "detached_arm_model",
    "attached_pendulum_arm_model",
    "arm_excitation",
    "arm_excitation_robustness",
)
EXAMPLES = tuple(
    (kind, path.name)
    for kind in CONFIG_KINDS
    for path in sorted((CONFIG_ROOT / kind).glob("*.yaml"))
)


def load_schema(kind, filename=None):
    """Load the schema corresponding to one configuration kind and version."""
    # ``rstrip`` handles the historical plural directories, while analysis is
    # already singular and would otherwise be incorrectly reduced to analysi.
    # Most directory names are already exact schema stems. Preserve words such
    # as ``analysis`` and ``robustness`` whose trailing s is not a plural, and
    # singularize only the two historical plural directory names.
    schema_name = {
        "experiments": "experiment",
        "scenarios": "scenario",
    }.get(kind, kind)
    if kind == "detached_arm_model" and filename == "identified_v2.yaml":
        schema_name = "detached_arm_model_v2"
    if kind == "experiments" and filename == "s002_data_gap_matrix.yaml":
        schema_name = "s002_data_gap_matrix"
    # S006 freezes a multi-stage acquisition contract rather than one legacy
    # single-run experiment. Route only its exact filename to the dedicated
    # schema so unrelated experiment documents retain the existing contract.
    if kind == "experiments" and filename == "s006_a00_a10.yaml":
        schema_name = "s006_acquisition_plan"
    with (CONFIG_ROOT / "schemas" / f"{schema_name}.schema.json").open() as stream:
        return json.load(stream)


@pytest.mark.parametrize("kind,filename", EXAMPLES)
def test_committed_example_matches_schema(kind, filename):
    """Ensure every maintained example remains valid input to its declared API."""
    with (CONFIG_ROOT / kind / filename).open() as stream:
        instance = yaml.safe_load(stream)
    jsonschema.Draft202012Validator(load_schema(kind, filename)).validate(instance)


@pytest.mark.parametrize("kind,filename", EXAMPLES)
def test_unknown_schema_version_is_rejected(kind, filename):
    """Prevent readers from silently accepting configuration semantics they lack."""
    with (CONFIG_ROOT / kind / filename).open() as stream:
        instance = yaml.safe_load(stream)
    instance["schema_version"] = 999
    with pytest.raises(jsonschema.ValidationError):
        jsonschema.Draft202012Validator(load_schema(kind, filename)).validate(instance)
