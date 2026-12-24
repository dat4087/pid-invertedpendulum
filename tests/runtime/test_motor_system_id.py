"""Deterministic planning and recipe-bound tests for the contiguous run."""

import os
import socket
import threading
import time
from pathlib import Path

import yaml
from pidpendulum.motor_system_id import (
    _wait_for_socket,
    build_plan,
    load_experiment,
    select_pulse,
    settling_window_is_valid,
    write_recipe,
)


class _RunningProcess:
    """Minimal child-process stand-in that remains alive during IPC tests."""

    @staticmethod
    def poll():
        """Match ``Popen.poll`` by returning None for a running process."""
        return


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


def test_breakaway_plan_is_randomized_balanced_and_speed_bounded(tmp_path):
    """The low-duty profile must generate exactly three trials per direction."""
    repository = Path(__file__).parents[2]
    experiment = load_experiment(
        repository / "config/motor_system_id/detached_arm_breakaway.yaml"
    )
    plan = build_plan(experiment)
    assert len(plan) == 42
    assert experiment.maximum_pulse_speed_rad_s == 4.0
    for block in range(1, 4):
        selected = [pulse for pulse in plan if pulse.block == block]
        assert len(selected) == 14
        assert {(pulse.condition.duty, pulse.sign) for pulse in selected} == {
            (duty, sign)
            for duty in (0.08, 0.09, 0.10, 0.11, 0.12, 0.13, 0.15)
            for sign in (-1, 1)
        }

    recipe_path = tmp_path / "breakaway.yaml"
    write_recipe(recipe_path, plan[-1], experiment)
    recipe = yaml.safe_load(recipe_path.read_text())
    assert recipe["duration_ms"] in (100, 125, 150, 400)
    assert recipe["maximum_abs_arm_speed_rad_s"] == 4.0


def test_steady_decay_plan_pairs_modes_directions_and_native_timing(tmp_path):
    """The compound plan must keep every decay phase inside native authority.

    This protects the central experimental requirement: Python may choose the
    next immutable condition, but cannot time either the five-second plateau or
    ten-second electrical decay interval from the non-realtime host process.
    """
    repository = Path(__file__).parents[2]
    experiment = load_experiment(
        repository / "config/motor_system_id/detached_arm_steady_decay.yaml"
    )
    plan = build_plan(experiment)
    assert len(plan) == 72
    assert experiment.maximum_pulse_speed_rad_s == 70.0
    for block in range(1, 4):
        selected = [pulse for pulse in plan if pulse.block == block]
        assert len(selected) == 24
        assert {
            (
                pulse.condition.duty,
                pulse.condition.terminal_bridge_mode,
                pulse.sign,
            )
            for pulse in selected
        } == {
            (duty, mode, sign)
            for duty in (0.15, 0.20, 0.30, 0.40, 0.50, 0.65)
            for mode in ("coast", "brake")
            for sign in (-1, 1)
        }

    coast = next(
        pulse
        for pulse in plan
        if pulse.condition.duty == 0.30
        and pulse.condition.terminal_bridge_mode == "coast"
        and pulse.sign > 0
    )
    recipe_path = tmp_path / "steady-decay.yaml"
    write_recipe(recipe_path, coast, experiment)
    recipe = yaml.safe_load(recipe_path.read_text())
    assert recipe["recipe_id"] == "m1-decay-d300-t5000-coast-positive-v1"
    assert recipe["duration_ms"] == 5000
    assert recipe["terminal_bridge_mode"] == "coast"
    assert recipe["terminal_duration_ms"] == 10_000


def test_recovery_selection_cannot_expand_the_reviewed_plan():
    """Single-pulse recovery must select, not synthesize, motor authority."""
    repository = Path(__file__).parents[2]
    experiment = load_experiment(
        repository / "config/motor_system_id/attached_pendulum_system_id.yaml"
    )
    plan = build_plan(experiment)
    assert select_pulse(plan, 130) == (plan[-1],)
    for invalid in (0, 131):
        try:
            select_pulse(plan, invalid)
        except ValueError:
            pass
        else:
            raise AssertionError("invalid recovery index was accepted")


def test_attached_profile_uses_same_plan_with_pendulum_gate():
    """Attached identification stays paired with the detached pulse matrix."""
    repository = Path(__file__).parents[2]
    experiment = load_experiment(
        repository / "config/motor_system_id/attached_pendulum_system_id.yaml"
    )
    assert experiment.mechanism_configuration == "pendulum_attached"
    assert len(build_plan(experiment)) == 130
    assert experiment.pendulum_down_min_count == 3925
    assert experiment.pendulum_down_max_count == 3975
    assert experiment.pendulum_settle_counts == 20


def test_attached_settling_requires_stable_down_adc():
    """Reject motion, excessive variation, and readings outside the down arc."""
    repository = Path(__file__).parents[2]
    experiment = load_experiment(
        repository / "config/motor_system_id/attached_pendulum_system_id.yaml"
    )
    stable = [(0.0, 100, 0.01, 3932), (1.0, 101, 0.02, 3935)]
    outside = [(0.0, 100, 0.01, 3900), (1.0, 101, 0.02, 3901)]
    noisy = [(0.0, 100, 0.01, 3930), (1.0, 101, 0.02, 3941)]
    varying = [(0.0, 100, 0.01, 3930), (1.0, 101, 0.02, 3951)]
    assert settling_window_is_valid(stable, experiment)
    assert settling_window_is_valid(noisy, experiment)
    assert not settling_window_is_valid(outside, experiment)
    assert not settling_window_is_valid(varying, experiment)


def test_socket_wait_ignores_stale_inode_until_listener_is_connectable():
    """Do not mistake a previous one-shot daemon's socket path for readiness."""
    # macOS limits AF_UNIX names to 104 bytes, shorter than pytest's usual
    # per-test temporary path, so use a process-unique short name in /tmp.
    path = Path("/tmp") / f"pidp-ipc-{os.getpid()}.sock"
    if path.exists():
        path.unlink()
    stale = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    stale.bind(str(path))
    stale.close()

    def replace_with_listener():
        """Reproduce native startup removing stale IPC before binding anew."""
        time.sleep(0.1)
        path.unlink()
        listener = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        listener.bind(str(path))
        listener.listen(1)
        connection, _ = listener.accept()
        connection.close()
        listener.close()

    server = threading.Thread(target=replace_with_listener)
    server.start()
    _wait_for_socket(path, _RunningProcess(), timeout_s=1.0)
    server.join(timeout=1.0)
    assert not server.is_alive()
    path.unlink()
