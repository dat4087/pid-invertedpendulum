"""Linearize the upright Furuta model and design a discrete voltage-input LQR.

State order is arm error, upright pendulum error, arm rate, and pendulum rate.
The input is average motor-terminal voltage, not duty. Central finite
differences use the same nonlinear mechanics and quasi-static motor parameters
as simulation; exact zero-order-hold discretization and a discrete Riccati
solution then produce the 200 Hz feedback gain.
"""

import dataclasses
import math

import numpy as np
from scipy.linalg import solve_discrete_are
from scipy.signal import cont2discrete

from pidpendulum.contracts import Action, BridgeMode

from .mechanics import MechanicalParameters, ReducedFurutaPlant
from .motor import MotorParameters, QuasiStaticMotor


@dataclasses.dataclass(frozen=True)
class BalanceDesign:
    """Complete continuous/discrete model and LQR verification artifacts."""

    state_order: tuple
    sample_period_s: float
    equilibrium_residual: tuple
    continuous_a: tuple
    continuous_b_voltage: tuple
    discrete_a: tuple
    discrete_b_voltage: tuple
    state_cost_diagonal: tuple
    voltage_cost: float
    riccati_solution: tuple
    gain_voltage: tuple
    open_loop_continuous_eigenvalues: tuple
    closed_loop_discrete_eigenvalues: tuple
    controllability_rank: int
    observability_rank: int


def _tuple_matrix(matrix):
    """Convert a NumPy matrix to immutable JSON-friendly nested tuples."""
    return tuple(tuple(float(value) for value in row) for row in np.asarray(matrix))


def nonlinear_voltage_dynamics(state, voltage_v, plant_parameters, motor_parameters):
    """Evaluate nonlinear four-state dynamics for average terminal voltage."""
    if abs(voltage_v) > motor_parameters.bus_voltage_v:
        raise ValueError("linearization voltage must remain within the modeled bus")
    plant = ReducedFurutaPlant(parameters=plant_parameters)
    motor = QuasiStaticMotor(parameters=motor_parameters)
    duty = voltage_v / motor_parameters.bus_voltage_v
    motor_result = motor.evaluate(
        Action(bridge_mode=BridgeMode.DRIVE, duty=duty), float(state[2])
    )
    return plant.derivative(np.asarray(state), motor_result.arm_torque_n_m)


def linearize_upright(
    plant_parameters=None,
    motor_parameters=None,
    state_perturbations=(1e-6, 1e-6, 1e-6, 1e-6),
    voltage_perturbation_v=1e-6,
):
    """Return central-difference continuous Jacobians at upright equilibrium."""
    plant_parameters = plant_parameters or MechanicalParameters()
    motor_parameters = motor_parameters or MotorParameters()
    plant_parameters.validate()
    motor_parameters.validate()
    equilibrium = np.array([0.0, math.pi, 0.0, 0.0])
    perturbations = np.asarray(state_perturbations, dtype=float)
    if perturbations.shape != (4,) or np.any(perturbations <= 0.0):
        raise ValueError("four positive state perturbations are required")
    if voltage_perturbation_v <= 0.0:
        raise ValueError("voltage perturbation must be positive")

    def dynamics(state, voltage):
        """Bind selected parameter profiles for Jacobian evaluation."""
        return nonlinear_voltage_dynamics(
            state, voltage, plant_parameters, motor_parameters
        )

    continuous_a = np.column_stack(
        [
            (
                dynamics(equilibrium + np.eye(4)[index] * perturbations[index], 0.0)
                - dynamics(equilibrium - np.eye(4)[index] * perturbations[index], 0.0)
            )
            / (2.0 * perturbations[index])
            for index in range(4)
        ]
    )
    continuous_b = (
        dynamics(equilibrium, voltage_perturbation_v)
        - dynamics(equilibrium, -voltage_perturbation_v)
    ).reshape(4, 1) / (2.0 * voltage_perturbation_v)
    residual = dynamics(equilibrium, 0.0)
    return continuous_a, continuous_b, residual


def design_discrete_lqr(
    plant_parameters=None,
    motor_parameters=None,
    sample_period_s=0.005,
    state_cost_diagonal=(4.0, 131.32, 0.04, 0.16),
    voltage_cost=1.0 / (3.7**2),
):
    """Design and verify exact-ZOH discrete LQR feedback in volts."""
    if sample_period_s <= 0.0:
        raise ValueError("sample period must be positive")
    costs = np.asarray(state_cost_diagonal, dtype=float)
    if costs.shape != (4,) or np.any(costs < 0.0):
        raise ValueError("four nonnegative state costs are required")
    if voltage_cost <= 0.0:
        raise ValueError("voltage cost must be positive")
    plant_parameters = plant_parameters or MechanicalParameters()
    motor_parameters = motor_parameters or MotorParameters()
    continuous_a, continuous_b, residual = linearize_upright(
        plant_parameters, motor_parameters
    )
    discrete_a, discrete_b, _c, _d, _dt = cont2discrete(
        (continuous_a, continuous_b, np.eye(4), np.zeros((4, 1))),
        sample_period_s,
        method="zoh",
    )
    controllability = np.hstack(
        [np.linalg.matrix_power(discrete_a, power) @ discrete_b for power in range(4)]
    )
    output = np.array([[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0]])
    observability = np.vstack(
        [output @ np.linalg.matrix_power(discrete_a, power) for power in range(4)]
    )
    controllability_rank = int(np.linalg.matrix_rank(controllability))
    observability_rank = int(np.linalg.matrix_rank(observability))
    if controllability_rank != 4 or observability_rank != 4:
        raise ValueError("upright design model is not controllable and observable")
    state_cost = np.diag(costs)
    input_cost = np.array([[voltage_cost]])
    riccati = solve_discrete_are(discrete_a, discrete_b, state_cost, input_cost)
    gain = np.linalg.solve(
        input_cost + discrete_b.T @ riccati @ discrete_b,
        discrete_b.T @ riccati @ discrete_a,
    )
    closed_loop_eigenvalues = np.linalg.eigvals(discrete_a - discrete_b @ gain)
    if np.max(np.abs(closed_loop_eigenvalues)) >= 1.0:
        raise ValueError("designed discrete balance controller is unstable")
    return BalanceDesign(
        state_order=(
            "arm_error_rad",
            "upright_error_rad",
            "arm_velocity_rad_s",
            "pendulum_velocity_rad_s",
        ),
        sample_period_s=sample_period_s,
        equilibrium_residual=tuple(float(value) for value in residual),
        continuous_a=_tuple_matrix(continuous_a),
        continuous_b_voltage=_tuple_matrix(continuous_b),
        discrete_a=_tuple_matrix(discrete_a),
        discrete_b_voltage=_tuple_matrix(discrete_b),
        state_cost_diagonal=tuple(float(value) for value in costs),
        voltage_cost=float(voltage_cost),
        riccati_solution=_tuple_matrix(riccati),
        gain_voltage=tuple(float(value) for value in gain[0]),
        open_loop_continuous_eigenvalues=tuple(
            (float(value.real), float(value.imag))
            for value in np.linalg.eigvals(continuous_a)
        ),
        closed_loop_discrete_eigenvalues=tuple(
            (float(value.real), float(value.imag)) for value in closed_loop_eigenvalues
        ),
        controllability_rank=controllability_rank,
        observability_rank=observability_rank,
    )
