"""Contracts for deterministic staged coupled-excitation sequencing."""

from pidpendulum.coupled_excitation_sweep import (
    PROFILES,
    build_plan,
    settling_window_is_valid,
)


def test_plan_qualifies_ascending_then_repeats_seeded_blocks():
    """Cover every signed target once per block without randomizing qualification."""
    plan = build_plan(4087)
    assert len(plan) == 24
    assert [entry["profile"] for entry in plan[:8]] == list(PROFILES)
    for block in (0, 1, 2):
        assert {entry["profile"] for entry in plan if entry["block"] == block} == set(
            PROFILES
        )
    assert plan == build_plan(4087)
    assert plan != build_plan(4088)


def test_settling_gate_checks_arm_pendulum_and_battery():
    """Reject motion, dead-zone noise, and battery violations independently."""
    samples = [
        {
            "arm_count": 100,
            "arm_velocity_rad_s": 0.01,
            "pendulum_adc": 3933,
            "battery_v": 7.8,
        }
        for _ in range(20)
    ]
    assert settling_window_is_valid(samples)
    for field, value in (
        ("arm_count", 104),
        ("pendulum_adc", 3500),
        ("battery_v", 6.4),
    ):
        invalid = [dict(sample) for sample in samples]
        invalid[-1][field] = value
        assert not settling_window_is_valid(invalid)
