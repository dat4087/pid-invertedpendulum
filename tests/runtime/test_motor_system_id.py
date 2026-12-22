"""Deterministic planning and recipe-bound tests for the contiguous run."""

from pathlib import Path

import yaml
from pidpendulum.motor_system_id import build_plan, load_experiment, write_recipe


def test_plan_is_balanced_paired_and_deterministic():
    """Every block must contain both signs of every condition exactly once."""
    # Derive the repository from this maintained test instead of caller state.
    repository = Path(__file__).parents[2]
    experiment = load_experiment(
        repository / "config/motor_system_id/detached_arm_system_id.yaml"
    )
    first = build_plan(experiment)
    second = build_plan(experiment)
    assert first == second
    assert len(first) == 130
    assert [pulse.index for pulse in first] == list(range(1, 131))
    assert first[0].condition.duty == 0.125
    first_block_duties = [pulse.condition.duty for pulse in first[:26:2]]
    assert first_block_duties == sorted(first_block_duties)

    for block in range(1, 6):
        selected = [pulse for pulse in first if pulse.block == block]
        assert len(selected) == 26
        observed = {
            (
                pulse.condition.condition_id,
                pulse.condition.duty,
                pulse.condition.duration_ms,
                pulse.sign,
            )
            for pulse in selected
        }
        expected = {
            (condition.condition_id, condition.duty, condition.duration_ms, sign)
            for condition in experiment.conditions
            for sign in (-1, 1)
        }
        assert observed == expected
        for offset in range(0, len(selected), 2):
            assert selected[offset].condition == selected[offset + 1].condition
            assert selected[offset].sign == -selected[offset + 1].sign


def test_generated_high_duty_recipe_retains_exact_bounds(tmp_path):
    """The largest pulse gets no authority beyond its reviewed 50 ms entry."""
    repository = Path(__file__).parents[2]
    experiment = load_experiment(
        repository / "config/motor_system_id/detached_arm_system_id.yaml"
    )
    pulse = next(
        item
        for item in build_plan(experiment)
        if item.condition.condition_id == "d750-t050" and item.sign > 0
    )
    path = tmp_path / "recipe.yaml"
    write_recipe(path, pulse, experiment)
    recipe = yaml.safe_load(path.read_text())
    assert recipe["recipe_id"] == "m1-sysid-d750-t050-positive-v1"
    assert recipe["duty"] == 0.75
    assert recipe["duration_ms"] == 50
    assert recipe["maximum_duty"] == 0.75
    assert recipe["maximum_abs_arm_speed_rad_s"] == 12.0
    assert recipe["cooldown_ms"] == 5000
