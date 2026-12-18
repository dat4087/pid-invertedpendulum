"""Physical invariants and numerical convergence for reduced mechanics."""

import math

import numpy as np
import pytest
from pidpendulum.simulator.mechanics import (
    MechanicalParameters,
    PlantState,
    ReducedFurutaPlant,
)


def test_downward_and_upright_are_unforced_equilibria():
    """Protect the two named equilibria and the alpha zero/pi convention."""
    plant = ReducedFurutaPlant()
    for alpha in (0.0, math.pi):
        derivative = plant.derivative(np.array([0.0, alpha, 0.0, 0.0]))
        assert np.allclose(derivative, 0.0, atol=1e-12)


def test_gravity_accelerates_small_displacement_toward_downward():
    """Catch a reversed gravity term near the stable hanging equilibrium."""
    plant = ReducedFurutaPlant()
    derivative = plant.derivative(np.array([0.0, 0.1, 0.0, 0.0]))
    assert derivative[3] < 0.0


def test_positive_motor_torque_accelerates_positive_arm():
    """Lock motor torque to the documented positive theta direction."""
    plant = ReducedFurutaPlant()
    derivative = plant.derivative(np.zeros(4), motor_torque_n_m=0.01)
    assert derivative[2] > 0.0


def test_default_pendulum_parameters_reproduce_measured_small_angle_period():
    """Tie the default inertia to the documented 0.652 s video observation."""
    parameters = MechanicalParameters()
    period_s = (
        2.0
        * math.pi
        * math.sqrt(
            parameters.pendulum_pivot_inertia_kg_m2
            / (
                parameters.pendulum_mass_kg
                * parameters.gravity_m_s2
                * parameters.pendulum_com_m
            )
        )
    )
    # The rounded committed parameters reproduce the video fit within its
    # practical frame-tracking/systematic precision, not bit-for-bit.
    assert period_s == pytest.approx(0.652, abs=0.002)


def test_lossless_energy_is_conserved():
    """Cross-check dynamics against mechanical energy over one simulated second."""
    parameters = MechanicalParameters(
        arm_viscous_friction_n_m_s=0.0,
        pendulum_viscous_friction_n_m_s=0.0,
    )
    plant = ReducedFurutaPlant(
        parameters,
        PlantState(0.0, 0.7, 0.4, -0.2),
    )
    initial = plant.energy_j()
    for _ in range(4000):
        plant.step_rk4(0.00025, lambda _: 0.0)
    assert abs(plant.energy_j() - initial) < 1e-9


def _integrate(step_s):
    """Integrate one fixed scenario for the convergence comparison below."""
    plant = ReducedFurutaPlant(initial_state=PlantState(0.0, 0.5, 0.0, 0.0))
    for _ in range(round(0.2 / step_s)):
        plant.step_rk4(step_s, lambda _: 0.01)
    return plant.state.as_array()


def test_rk4_converges_when_step_is_halved():
    """Detect integration errors hidden by testing only one arbitrary step size."""
    reference = _integrate(0.000125)
    coarse_error = np.linalg.norm(_integrate(0.001) - reference)
    fine_error = np.linalg.norm(_integrate(0.0005) - reference)
    assert fine_error < coarse_error / 8.0
