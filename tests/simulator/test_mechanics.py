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


def test_pendulum_coordinate_sign_is_an_exact_state_reflection():
    """Changing measured chirality must reflect alpha without changing physics."""
    canonical = ReducedFurutaPlant(MechanicalParameters(pendulum_coordinate_sign=1))
    reflected = ReducedFurutaPlant(MechanicalParameters(pendulum_coordinate_sign=-1))
    state = np.array([0.4, 1.1, -3.2, 4.7])
    reflected_state = state * np.array([1.0, -1.0, 1.0, -1.0])
    expected = canonical.derivative(state, motor_torque_n_m=0.083)
    actual = reflected.derivative(reflected_state, motor_torque_n_m=0.083)
    assert actual == pytest.approx(expected * np.array([1.0, -1.0, 1.0, -1.0]))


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
        pendulum_coulomb_friction_n_m=0.0,
    )
    plant = ReducedFurutaPlant(
        parameters,
        PlantState(0.0, 0.7, 0.4, -0.2),
    )
    initial = plant.energy_j()
    for _ in range(4000):
        plant.step_rk4(0.00025, lambda _: 0.0)
    assert abs(plant.energy_j() - initial) < 1e-9


def test_equations_match_upright_zero_furuta_reference_coordinates():
    """Cross-check every nonlinear term against an independent convention.

    Many published Furuta models call the upright position zero.  This project
    instead calls the hanging position zero, so a superficial comparison makes
    the cross-inertia and gravity signs look different.  Evaluate the published
    scalar equations in ``q = pi - alpha`` coordinates, transform their result
    back, and compare at a deliberately dynamic state.  Writing the reference
    equations out here, rather than calling plant helpers, protects the mass,
    Coriolis, centrifugal, gravity, damping, and input signs independently.
    """
    parameters = MechanicalParameters(pendulum_coulomb_friction_n_m=0.0)
    plant = ReducedFurutaPlant(parameters)
    state = np.array([0.4, 1.1, -3.2, 4.7])
    motor_torque = 0.083

    arm_inertia = (
        parameters.arm_inertia_kg_m2
        + parameters.pendulum_mass_kg * parameters.arm_radius_m**2
    )
    pendulum_inertia = parameters.pendulum_pivot_inertia_kg_m2
    coupling = (
        parameters.pendulum_mass_kg
        * parameters.arm_radius_m
        * parameters.pendulum_com_m
    )
    gravity = (
        parameters.pendulum_mass_kg
        * parameters.gravity_m_s2
        * parameters.pendulum_com_m
    )

    # Reference q is zero upright and increases opposite to project alpha.
    q = math.pi - state[1]
    q_dot = -state[3]
    sine = math.sin(q)
    cosine = math.cos(q)
    reference_mass = np.array(
        [
            [
                arm_inertia + pendulum_inertia * sine**2,
                coupling * cosine,
            ],
            [coupling * cosine, pendulum_inertia],
        ]
    )
    reference_rhs = np.array(
        [
            motor_torque
            - parameters.arm_viscous_friction_n_m_s * state[2]
            - 2.0 * pendulum_inertia * sine * cosine * state[2] * q_dot
            + coupling * sine * q_dot**2,
            pendulum_inertia * cosine * sine * state[2] ** 2
            + gravity * sine
            - parameters.pendulum_viscous_friction_n_m_s * q_dot,
        ]
    )
    theta_ddot, q_ddot = np.linalg.solve(reference_mass, reference_rhs)
    transformed_reference = np.array([state[2], state[3], theta_ddot, -q_ddot])

    assert plant.derivative(state, motor_torque) == pytest.approx(
        transformed_reference, abs=1e-12
    )


def test_regularized_coulomb_torque_opposes_pendulum_motion():
    """Protect measured dry-friction sign, magnitude, and zero-speed symmetry."""
    parameters = MechanicalParameters(
        pendulum_coulomb_friction_n_m=0.00044,
        pendulum_coulomb_smoothing_rad_s=0.01,
    )
    plant = ReducedFurutaPlant(parameters)
    assert plant.pendulum_friction_torque(0.0) == 0.0
    assert plant.pendulum_friction_torque(0.1) == pytest.approx(-0.00044, rel=1.0e-8)
    assert plant.pendulum_friction_torque(-0.1) == pytest.approx(0.00044, rel=1.0e-8)


def test_characterized_restrained_decay_matches_period_and_linear_loss():
    """Reproduce the measured period and near-constant turning-point loss."""
    parameters = MechanicalParameters(
        pendulum_pivot_inertia_kg_m2=0.00104715,
        pendulum_viscous_friction_n_m_s=0.0,
        pendulum_coulomb_friction_n_m=0.00044,
        pendulum_coulomb_smoothing_rad_s=0.01,
    )
    plant = ReducedFurutaPlant(parameters)
    step_s = 0.001
    state = np.array([math.radians(14.687), 0.0])
    turning_times = []
    turning_amplitudes = []
    previous_velocity = state[1]
    for tick in range(1, 5001):
        # Fixed RK4 is sufficient for this scalar validation and uses the same
        # regularized torque function as the coupled plant.
        k1 = plant.restrained_pendulum_derivative(*state)
        k2 = plant.restrained_pendulum_derivative(*(state + 0.5 * step_s * k1))
        k3 = plant.restrained_pendulum_derivative(*(state + 0.5 * step_s * k2))
        k4 = plant.restrained_pendulum_derivative(*(state + step_s * k3))
        state = state + step_s * (k1 + 2 * k2 + 2 * k3 + k4) / 6.0
        if previous_velocity * state[1] < 0.0:
            turning_times.append(tick * step_s)
            turning_amplitudes.append(abs(math.degrees(state[0])))
        previous_velocity = state[1]

    half_periods = np.diff(turning_times[:10])
    half_cycle_losses = -np.diff(turning_amplitudes[:10])
    assert 2.0 * np.median(half_periods) == pytest.approx(0.646, abs=0.006)
    assert np.mean(half_cycle_losses) == pytest.approx(0.518, abs=0.03)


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
