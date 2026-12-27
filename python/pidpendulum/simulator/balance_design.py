"""Linearize the upright Furuta model and design a discrete voltage-input LQR.

State order is arm error, upright pendulum error, arm rate, and pendulum rate.
The input is average motor-terminal voltage, not duty. Central finite
differences use the same nonlinear mechanics and quasi-static motor parameters
as simulation; exact zero-order-hold discretization and a discrete Riccati
solution then produce the 200 Hz feedback gain.
"""

import dataclasses
import json
import math
import pathlib

import numpy as np
import yaml
from scipy.linalg import solve_discrete_are
from scipy.signal import cont2discrete

from pidpendulum.contracts import Action, BridgeMode

from .mechanics import MechanicalParameters, ReducedFurutaPlant
from .motor import (
    CharacterizedMotor,
    EffectiveDriveParameters,
    MotorParameters,
    QuasiStaticMotor,
)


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
    plant_profile_id: str = "unspecified"
    linearization_friction_policy: str = "as-provided"


@dataclasses.dataclass(frozen=True)
class UprightObserverDesign:
    """Steady-state discrete position-observer design and covariance artifacts."""

    process_covariance_diagonal: tuple
    measurement_covariance_diagonal: tuple
    correction_gain: tuple
    prediction_covariance: tuple
    error_eigenvalues: tuple


def _tuple_matrix(matrix):
    """Convert a NumPy matrix to immutable JSON-friendly nested tuples."""
    return tuple(tuple(float(value) for value in row) for row in np.asarray(matrix))


def load_balance_plant_profile(path):
    """Load a strict plant profile and return parameters plus its identity.

    Keeping this loader beside gain design makes the model provenance explicit
    instead of silently constructing the historical default parameter set.
    """
    payload = yaml.safe_load(pathlib.Path(path).read_text(encoding="utf-8"))
    if not isinstance(payload, dict) or not isinstance(payload.get("parameters"), dict):
        raise TypeError("plant profile must contain a parameters mapping")
    profile_id = payload.get("profile_id")
    if payload.get("schema_version") != 1 or not isinstance(profile_id, str):
        raise ValueError("version-one plant profile identity is required")
    known = {field.name for field in dataclasses.fields(MechanicalParameters)}
    unknown = set(payload["parameters"]) - known
    if unknown:
        raise ValueError(f"unknown mechanical parameters: {sorted(unknown)}")
    parameters = MechanicalParameters(**payload["parameters"])
    parameters.validate()
    return parameters, profile_id


def nonlinear_voltage_dynamics(
    state,
    voltage_v,
    plant_parameters,
    motor_parameters,
    effective_drive_parameters=None,
):
    """Evaluate nonlinear four-state dynamics for average terminal voltage."""
    if abs(voltage_v) > motor_parameters.bus_voltage_v:
        raise ValueError("linearization voltage must remain within the modeled bus")
    plant = ReducedFurutaPlant(parameters=plant_parameters)
    motor = (
        CharacterizedMotor(effective_drive_parameters, motor_parameters)
        if effective_drive_parameters is not None
        else QuasiStaticMotor(parameters=motor_parameters)
    )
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
    effective_drive_parameters=None,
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
            state,
            voltage,
            plant_parameters,
            motor_parameters,
            effective_drive_parameters,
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
    plant_profile_id="unspecified",
    omit_coulomb_friction_from_linearization=True,
    effective_drive_parameters=None,
):
    """Design and verify exact-ZOH discrete LQR feedback in volts.

    Coulomb friction is intentionally omitted from the local Jacobian by
    default. Linearizing its smooth numerical approximation at zero velocity
    would create an artificial viscous term ``tau_c / omega_epsilon`` and make
    the resulting gain depend on a numerical regularization parameter. The
    characterized friction remains active in nonlinear evaluation.
    """
    if sample_period_s <= 0.0:
        raise ValueError("sample period must be positive")
    costs = np.asarray(state_cost_diagonal, dtype=float)
    if costs.shape != (4,) or np.any(costs < 0.0):
        raise ValueError("four nonnegative state costs are required")
    if voltage_cost <= 0.0:
        raise ValueError("voltage cost must be positive")
    plant_parameters = plant_parameters or MechanicalParameters()
    motor_parameters = motor_parameters or MotorParameters()
    linearization_plant = plant_parameters
    friction_policy = "as-provided"
    if omit_coulomb_friction_from_linearization:
        linearization_plant = dataclasses.replace(
            plant_parameters, pendulum_coulomb_friction_n_m=0.0
        )
        friction_policy = "omit-coulomb-retain-viscous"
    linearization_drive = effective_drive_parameters
    if effective_drive_parameters is not None:
        if not isinstance(effective_drive_parameters, EffectiveDriveParameters):
            raise TypeError("effective LQR design requires EffectiveDriveParameters")
        # Static/sliding Coulomb loss has no unique derivative at zero. Remove
        # it from the local design while retaining measured drive damping and
        # voltage gain; nonlinear truth keeps the complete v2 model.
        linearization_drive = dataclasses.replace(
            effective_drive_parameters,
            positive_drive_coulomb_rad_s2=0.0,
            negative_drive_coulomb_rad_s2=0.0,
        )
        linearization_plant = dataclasses.replace(
            linearization_plant, arm_viscous_friction_n_m_s=0.0
        )
        friction_policy = "effective-v2-omit-drive-coulomb"
    continuous_a, continuous_b, residual = linearize_upright(
        linearization_plant,
        motor_parameters,
        effective_drive_parameters=linearization_drive,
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
        plant_profile_id=plant_profile_id,
        linearization_friction_policy=friction_policy,
    )


def write_balance_design_artifact(
    path,
    balance_design,
    observer_design,
    design_id="upright-lqr-observer-characterized-v1",
):
    """Atomically write a named, reviewable design report as JSON."""
    destination = pathlib.Path(path)
    payload = {
        "schema_version": 1,
        "design_id": design_id,
        "balance_design": dataclasses.asdict(balance_design),
        "observer_design": dataclasses.asdict(observer_design),
    }
    temporary = destination.with_suffix(destination.suffix + ".tmp")
    destination.parent.mkdir(parents=True, exist_ok=True)
    temporary.write_text(json.dumps(payload, indent=2, sort_keys=True) + "\n")
    temporary.replace(destination)


def design_upright_observer(
    balance_design=None,
    process_covariance_diagonal=(1e-8, 1e-8, 2e-3, 2e-3),
    measurement_covariance_diagonal=(3.1e-6, 6.0e-7),
):
    """Design a steady-state Kalman correction for two position measurements.

    Covariances are tuning assumptions rather than characterized statistics.
    The arm measurement variance is approximately one encoder-count squared;
    the pendulum variance is approximately one half ADC-count squared. Larger
    velocity process terms allow unmodeled acceleration while avoiding direct
    differentiation of quantized positions.
    """
    selected = balance_design or design_discrete_lqr()
    discrete_a = np.asarray(selected.discrete_a)
    output = np.array([[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0]])
    process_values = np.asarray(process_covariance_diagonal, dtype=float)
    measurement_values = np.asarray(measurement_covariance_diagonal, dtype=float)
    if process_values.shape != (4,) or np.any(process_values <= 0.0):
        raise ValueError("four positive observer process covariances are required")
    if measurement_values.shape != (2,) or np.any(measurement_values <= 0.0):
        raise ValueError("two positive observer measurement covariances are required")
    process_covariance = np.diag(process_values)
    measurement_covariance = np.diag(measurement_values)
    prediction_covariance = solve_discrete_are(
        discrete_a.T, output.T, process_covariance, measurement_covariance
    )
    correction_gain = (
        prediction_covariance
        @ output.T
        @ np.linalg.inv(
            output @ prediction_covariance @ output.T + measurement_covariance
        )
    )
    error_transition = (np.eye(4) - correction_gain @ output) @ discrete_a
    error_eigenvalues = np.linalg.eigvals(error_transition)
    if np.max(np.abs(error_eigenvalues)) >= 1.0:
        raise ValueError("designed upright observer error dynamics are unstable")
    return UprightObserverDesign(
        process_covariance_diagonal=tuple(float(value) for value in process_values),
        measurement_covariance_diagonal=tuple(
            float(value) for value in measurement_values
        ),
        correction_gain=_tuple_matrix(correction_gain),
        prediction_covariance=_tuple_matrix(prediction_covariance),
        error_eigenvalues=tuple(
            (float(value.real), float(value.imag)) for value in error_eigenvalues
        ),
    )
