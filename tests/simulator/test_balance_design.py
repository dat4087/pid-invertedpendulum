"""Linearization, LQR design, and local balance-controller regression tests."""

import dataclasses
import json
import math
import pathlib

import control
import numpy as np
import pytest
from pidpendulum.contracts import BridgeMode, EstimatedState, Validity
from pidpendulum.simulator.balance_design import (
    design_discrete_lqr,
    design_upright_observer,
    linearize_upright,
    load_balance_plant_profile,
    nonlinear_voltage_dynamics,
)
from pidpendulum.simulator.controllers import (
    LqrBalanceController,
    ObserverLqrBalanceController,
)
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


def test_characterized_design_omits_regularized_coulomb_slope_only_from_jacobian():
    """Keep measured friction in truth without tuning gains to smoothing speed."""
    plant, profile_id = load_balance_plant_profile(
        "config/plant/restrained_decay_v1.yaml"
    )
    design = design_discrete_lqr(plant, plant_profile_id=profile_id)
    zero_coulomb = dataclasses.replace(plant, pendulum_coulomb_friction_n_m=0.0)
    reference_a, _reference_b, _residual = linearize_upright(zero_coulomb)
    assert design.plant_profile_id == "restrained-decay-v1"
    assert design.linearization_friction_policy == "omit-coulomb-retain-viscous"
    assert np.asarray(design.continuous_a) == pytest.approx(reference_a)


def test_versioned_characterized_design_report_matches_regeneration():
    """Prevent reviewed deployable matrices from drifting behind model inputs."""
    plant, profile_id = load_balance_plant_profile(
        "config/plant/restrained_decay_v1.yaml"
    )
    design = design_discrete_lqr(plant, plant_profile_id=profile_id)
    observer = design_upright_observer(
        design,
        (1e-8, 1e-8, 2e-5, 2e-5),
        (1.24e-5, 2.4e-6),
    )
    report = json.loads(
        pathlib.Path(
            "config/design_reports/upright_lqr_observer_characterized_v1.json"
        ).read_text(encoding="utf-8")
    )
    assert report["balance_design"] == json.loads(
        json.dumps(dataclasses.asdict(design))
    )
    assert report["observer_design"] == json.loads(
        json.dumps(dataclasses.asdict(observer))
    )


def test_capture_coast_candidate_design_report_matches_regeneration():
    """Keep the simulation-only candidate artifact tied to its inertias."""
    plant, profile_id = load_balance_plant_profile(
        "config/plant/capture_coast_inertia_candidate_v1.yaml"
    )
    design = design_discrete_lqr(plant, plant_profile_id=profile_id)
    observer = design_upright_observer(
        design,
        (1e-8, 1e-8, 2e-5, 2e-5),
        (1.24e-5, 2.4e-6),
    )
    report = json.loads(
        pathlib.Path(
            "config/design_reports/upright_lqr_observer_capture_coast_candidate_v1.json"
        ).read_text(encoding="utf-8")
    )
    assert report["design_id"] == "upright-lqr-observer-capture-coast-candidate-v1"
    assert report["balance_design"] == json.loads(
        json.dumps(dataclasses.asdict(design))
    )
    assert report["observer_design"] == json.loads(
        json.dumps(dataclasses.asdict(observer))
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


def test_observer_design_is_stable_and_matches_independent_dlqe_solution():
    """Cross-check correction gain convention and reject unstable estimation."""
    design = design_discrete_lqr()
    observer = design_upright_observer(design)
    discrete_a = np.array(design.discrete_a)
    output = np.eye(4)[:2]
    process = np.diag(observer.process_covariance_diagonal)
    measurement = np.diag(observer.measurement_covariance_diagonal)
    predictor_gain, _covariance, reference_eigenvalues = control.dlqe(
        discrete_a, np.eye(4), output, process, measurement
    )
    correction_gain = np.array(observer.correction_gain)
    # Independent SciPy/control Riccati solvers differ by a few ulps after the
    # empirical motor-parameter update; this remains a tight numeric cross-check.
    assert discrete_a @ correction_gain == pytest.approx(predictor_gain, abs=5e-9)
    assert max(abs(complex(*value)) for value in observer.error_eigenvalues) < 1.0
    assert max(abs(reference_eigenvalues)) == pytest.approx(
        max(abs(complex(*value)) for value in observer.error_eigenvalues)
    )


def test_observer_controller_uses_positions_without_rate_validity():
    """Ensure quantized derivative fields cannot leak into observer feedback."""
    design = design_discrete_lqr()
    observer = design_upright_observer(design)
    controller = ObserverLqrBalanceController(
        gain_voltage=design.gain_voltage,
        discrete_a=design.discrete_a,
        discrete_b_voltage=design.discrete_b_voltage,
        correction_gain=observer.correction_gain,
    )
    positions_only = _valid_state(
        validity=Validity.ARM_POSITION | Validity.PENDULUM_POSITION,
        pendulum_position_rad=math.pi + 0.05,
        arm_velocity_rad_s=999.0,
        pendulum_velocity_rad_s=-999.0,
    )
    action = controller.step(positions_only, 0.005)
    assert action.bridge_mode is BridgeMode.DRIVE
    assert action.duty < 0.0
    assert controller.estimated_state_vector[2:] == (0.0, 0.0)
    with pytest.raises(ValueError, match="design period"):
        controller.step(positions_only, 0.010)


def test_observer_controller_adds_directional_coulomb_voltage():
    """Compensation must affect physical duty without changing linear request."""
    design = design_discrete_lqr()
    observer = design_upright_observer(design)
    controller = ObserverLqrBalanceController(
        gain_voltage=design.gain_voltage,
        discrete_a=design.discrete_a,
        discrete_b_voltage=design.discrete_b_voltage,
        correction_gain=observer.correction_gain,
        maximum_duty_rate_per_s=1_000.0,
        positive_coulomb_compensation_v=0.30,
        negative_coulomb_compensation_v=0.45,
    )
    state = _valid_state(pendulum_position_rad=math.pi + 0.001)
    action = controller.step(state, 0.005)
    assert controller.requested_voltage_v < 0.0
    assert action.duty == pytest.approx(
        (controller.requested_voltage_v - 0.45) / controller.bus_voltage_v
    )


def test_observer_controller_schedules_rate_gain_after_capture_hold():
    """Keep capture damping, then ramp the rate term without a command step."""
    controller = ObserverLqrBalanceController(
        gain_voltage=(0.0, 0.0, 0.0, 1.0),
        discrete_a=np.eye(4),
        discrete_b_voltage=np.zeros(4),
        correction_gain=np.zeros((4, 2)),
        maximum_duty_rate_per_s=1_000.0,
        steady_pendulum_rate_gain_ratio=0.5,
        rate_gain_hold_s=0.005,
        rate_gain_transition_s=0.005,
    )
    state = _valid_state(pendulum_velocity_rad_s=1.0)

    controller.step(state, 0.005)
    initial_voltage = controller.requested_voltage_v
    controller.step(state, 0.005)
    held_voltage = controller.requested_voltage_v
    controller.step(state, 0.005)
    steady_voltage = controller.requested_voltage_v

    assert initial_voltage == pytest.approx(-1.0)
    assert held_voltage == pytest.approx(-1.0)
    assert steady_voltage == pytest.approx(-0.5)
