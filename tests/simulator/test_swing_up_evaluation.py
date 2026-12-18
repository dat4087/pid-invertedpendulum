"""End-to-end tests for simulation-only swing-up evaluation."""

from pidpendulum.simulator.swing_up_evaluation import (
    SwingUpEvaluationConfig,
    run_swing_up_evaluation,
)


def test_short_swing_up_sweep_is_deterministic_and_bounded():
    """Protect case ordering, standard pipeline use, and recorded extrema."""
    config = SwingUpEvaluationConfig(
        analysis_id="test-swing-up",
        duty_limits=(0.1,),
        arm_position_gains=(0.2,),
        energy_gain=1.0,
        arm_velocity_gain=0.02,
        maximum_duty_rate_per_s=2.0,
        duration_s=0.1,
        control_period_s=0.005,
        integration_step_s=0.00025,
        maximum_arm_velocity_rad_s=15.0,
        capture_angle_rad=0.26,
        capture_rate_rad_s=3.0,
    )
    first = run_swing_up_evaluation(config)
    second = run_swing_up_evaluation(config)
    assert first == second
    summary, trace = first[0]
    assert summary.peak_abs_duty <= 0.1
    assert summary.maximum_pendulum_energy_fraction >= 0.0
    assert trace[0]["time_s"] == 0.0
    assert trace[-1]["time_s"] == 0.095


def test_energy_shaper_adds_pendulum_energy_from_downward_rest():
    """Independently verify that the selected pumping sign adds, not removes, energy."""
    config = SwingUpEvaluationConfig(
        analysis_id="test-energy-flow",
        duty_limits=(0.2,),
        arm_position_gains=(0.4,),
        energy_gain=1.0,
        arm_velocity_gain=0.02,
        maximum_duty_rate_per_s=2.0,
        duration_s=2.0,
        control_period_s=0.005,
        integration_step_s=0.00025,
        maximum_arm_velocity_rad_s=15.0,
        capture_angle_rad=0.26,
        capture_rate_rad_s=3.0,
    )
    summary, _trace = run_swing_up_evaluation(config)[0]
    assert summary.maximum_pendulum_energy_fraction > 0.05
