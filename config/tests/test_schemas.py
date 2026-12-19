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
    "plant",
    "calibration",
    "controller",
    "backend",
    "safety",
    "scenarios",
    "experiments",
    "runtime",
)
EXAMPLES = tuple(
    (kind, path.name)
    for kind in CONFIG_KINDS
    for path in sorted((CONFIG_ROOT / kind).glob("*.yaml"))
)


def load_schema(kind):
    """Load the schema corresponding to one versioned configuration directory."""
    # ``rstrip`` handles the historical plural directories, while analysis is
    # already singular and would otherwise be incorrectly reduced to analysi.
    schema_name = kind if kind == "analysis" else kind.rstrip("s")
    with (CONFIG_ROOT / "schemas" / f"{schema_name}.schema.json").open() as stream:
        return json.load(stream)


@pytest.mark.parametrize("kind,filename", EXAMPLES)
def test_committed_example_matches_schema(kind, filename):
    """Ensure every maintained example remains valid input to its declared API."""
    with (CONFIG_ROOT / kind / filename).open() as stream:
        instance = yaml.safe_load(stream)
    jsonschema.Draft202012Validator(load_schema(kind)).validate(instance)


@pytest.mark.parametrize("kind,filename", EXAMPLES)
def test_unknown_schema_version_is_rejected(kind, filename):
    """Prevent readers from silently accepting configuration semantics they lack."""
    with (CONFIG_ROOT / kind / filename).open() as stream:
        instance = yaml.safe_load(stream)
    instance["schema_version"] = 2
    with pytest.raises(jsonschema.ValidationError):
        jsonschema.Draft202012Validator(load_schema(kind)).validate(instance)
