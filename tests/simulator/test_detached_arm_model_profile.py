"""Schema and implementation parity tests for the v2 detached-arm model."""

import dataclasses
import json
from pathlib import Path

import jsonschema
import numpy as np
import yaml
from pidpendulum.simulator.mechanics import MechanicalParameters, ReducedFurutaPlant
from pidpendulum.simulator.motor import EffectiveDriveParameters


def _repository_root():
    """Resolve configuration paths without depending on the test working directory."""
    return Path(__file__).resolve().parents[2]


def test_identified_v2_profile_satisfies_its_versioned_schema():
    """Reject undocumented fields or incomplete provenance in the promoted model."""
    root = _repository_root()
    profile = yaml.safe_load(
        (root / "config/detached_arm_model/identified_v2.yaml").read_text()
    )
    schema = json.loads(
        (root / "config/schemas/detached_arm_model_v2.schema.json").read_text()
    )
    jsonschema.Draft202012Validator(schema).validate(profile)


def test_simulator_defaults_match_identified_v2_moving_parameters():
    """Prevent the effective simulator from drifting away from versioned evidence."""
    root = _repository_root()
    profile = yaml.safe_load(
        (root / "config/detached_arm_model/identified_v2.yaml").read_text()
    )
    defaults = dataclasses.asdict(EffectiveDriveParameters())
    for name, value in profile["moving_parameters"].items():
        assert defaults[name] == value


def test_effective_torque_mapping_predicts_attached_local_gain():
    """Preserve the independently observed detached-to-attached coupling ratio."""
    effective = EffectiveDriveParameters()
    plant = ReducedFurutaPlant(MechanicalParameters(arm_viscous_friction_n_m_s=0.0))
    mass_matrix = plant.mass_matrix(0.0)
    predicted = []
    for gain in (
        effective.positive_gain_rad_s2_per_v_duty,
        effective.negative_gain_rad_s2_per_v_duty,
    ):
        torque_per_v_duty = effective.reference_inertia_kg_m2 * gain
        predicted.append(np.linalg.solve(mass_matrix, (torque_per_v_duty, 0.0))[0])
    np.testing.assert_allclose(predicted[0], 6.009036, rtol=1.0e-6)
    np.testing.assert_allclose(predicted[1], 6.403876, rtol=1.0e-6)
