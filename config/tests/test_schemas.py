"""Validate committed configuration examples and schema-version rejection."""

import json
import pathlib

import jsonschema
import pytest
import yaml

CONFIG_ROOT = pathlib.Path(__file__).parents[1]

EXAMPLES = {
    "plant": "initial_estimate.yaml",
    "calibration": "uncharacterized.yaml",
    "controller": "disabled.yaml",
    "backend": "dry_run.yaml",
    "safety": "hello.yaml",
    "scenarios": "idle.yaml",
    "experiments": "control_loop_hello.yaml",
}


def load_schema(kind):
    schema_name = kind.rstrip("s")
    with (CONFIG_ROOT / "schemas" / f"{schema_name}.schema.json").open() as stream:
        return json.load(stream)


@pytest.mark.parametrize("kind,filename", EXAMPLES.items())
def test_committed_example_matches_schema(kind, filename):
    with (CONFIG_ROOT / kind / filename).open() as stream:
        instance = yaml.safe_load(stream)
    jsonschema.Draft202012Validator(load_schema(kind)).validate(instance)


@pytest.mark.parametrize("kind,filename", EXAMPLES.items())
def test_unknown_schema_version_is_rejected(kind, filename):
    with (CONFIG_ROOT / kind / filename).open() as stream:
        instance = yaml.safe_load(stream)
    instance["schema_version"] = 2
    with pytest.raises(jsonschema.ValidationError):
        jsonschema.Draft202012Validator(load_schema(kind)).validate(instance)
