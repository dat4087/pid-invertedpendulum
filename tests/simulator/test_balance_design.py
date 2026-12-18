"""Linearization, LQR design, and local balance-controller regression tests."""

import math

import control
import numpy as np
import pytest
from pidpendulum.contracts import BridgeMode, EstimatedState, Validity
from pidpendulum.simulator.balance_design import (
    design_discrete_lqr,
    linearize_upright,
    nonlinear_voltage_dynamics,
)
from pidpendulum.simulator.controllers import LqrBalanceController
from pidpendulum.simulator.mechanics import MechanicalParameters
from pidpendulum.simulator.motor import MotorParameters


def _valid_state(**changes):
    """Build a fully valid local-balance observation with concise overrides."""
    fields = {
        "validity": (
            Validity.ARM_POSITION
            | Validity.PENDULUM_POSITION
            | Validity.ARM_VELOCITY
            | Validity.PENDULUM_VELOCITY
        ),
        "pendulum_position_rad": math.pi,
        **changes,
    }
    return EstimatedState(**fields)


def test_upright_linearization_has_small_residual_and_expected_unstable_mode():
    """Catch equilibrium or gravity-sign errors before they enter gain design."""
    continuous_a, continuous_b, residual = linearize_upright()
    assert np.linalg.norm(residual) < 1e-10
    assert continuous_a.shape == (4, 4)
    assert continuous_b.shape == (4, 1)
    assert max(np.linalg.eigvals(continuous_a).real) > 0.0


def test_central_jacobian_predicts_independent_small_nonlinear_perturbation():
    """Verify local derivatives against a withheld nonlinear state/input point."""
    plant = MechanicalParameters()
    motor = MotorParameters()
    continuous_a, continuous_b, _residual = linearize_upright(plant, motor)
    perturbation = np.array([2e-5, -3e-5, 4e-5, -2e-5])
    voltage_v = 3e-5
    equilibrium = np.array([0.0, math.pi, 0.0, 0.0])
    nonlinear = nonlinear_voltage_dynamics(
        equilibrium + perturbation, voltage_v, plant, motor
    )
    linear = continuous_a @ perturbation + continuous_b[:, 0] * voltage_v
    assert np.linalg.norm(nonlinear - linear) < 1e-7


def test_discrete_lqr_is_controllable_observable_stable_and_matches_control():
    """Cross-check SciPy's DARE gain with the independent python-control solver."""
    design = design_discrete_lqr()
    discrete_a = np.array(design.discrete_a)
    discrete_b = np.array(design.discrete_b_voltage)
    state_cost = np.diag(design.state_cost_diagonal)
    reference_gain, _solution, _eigenvalues = control.dlqr(
        discrete_a, discrete_b, state_cost, design.voltage_cost
    )
    assert design.controllability_rank == 4
    assert design.observability_rank == 4
    assert np.array(design.gain_voltage) == pytest.approx(reference_gain[0])
    assert (
        max(abs(complex(*value)) for value in design.closed_loop_discrete_eigenvalues)
        < 1.0
    )


def test_balance_controller_latches_capture_arm_reference_and_corrects_tilt():
    """Protect local sign, arbitrary arm orientation, saturation, and reset semantics."""
    design = design_discrete_lqr()
    controller = LqrBalanceController(
        gain_voltage=design.gain_voltage,
        maximum_duty=0.25,
        maximum_duty_rate_per_s=5.0,
    )
    tilted = _valid_state(arm_position_rad=20.0, pendulum_position_rad=math.pi + 0.05)
    action = controller.step(tilted, 0.005)
    assert action.bridge_mode is BridgeMode.DRIVE
    assert action.duty < 0.0
    assert abs(action.duty) <= 0.025
    controller.reset()
    assert controller._arm_reference_rad is None


def test_balance_controller_waits_for_initial_rate_then_aborts_invalid_position():
    """Allow estimator warm-up but fail closed after losing a required position."""
    design = design_discrete_lqr()
    controller = LqrBalanceController(gain_voltage=design.gain_voltage)
    positions_only = _valid_state(
        validity=Validity.ARM_POSITION | Validity.PENDULUM_POSITION
    )
    assert controller.step(positions_only, 0.005).bridge_mode is BridgeMode.STANDBY
    assert not controller.aborted
    invalid = _valid_state(validity=Validity.ARM_POSITION)
    assert controller.step(invalid, 0.005).bridge_mode is BridgeMode.STANDBY
    assert controller.aborted
