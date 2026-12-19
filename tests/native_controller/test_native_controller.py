"""Parity and simulator-integration tests for host native-controller bindings."""

import math

import pytest
from pidpendulum.contracts import BridgeMode, EstimatedState, Validity
from pidpendulum.native_controller import (
    NativeDisabledController,
    NativeManualController,
    NativeObserverLqrBalanceController,
)
from pidpendulum.simulator.backend import SimBackend
from pidpendulum.simulator.balance_design import (
    design_discrete_lqr,
    design_upright_observer,
)
from pidpendulum.simulator.balance_evaluation import (
    BalanceEvaluationConfig,
    BalanceRobustnessCase,
    load_upright_observer_config,
    meets_balance_acceptance,
    simulate_balance_case,
)
from pidpendulum.simulator.controllers import ObserverLqrBalanceController
from pidpendulum.simulator.hybrid_evaluation import (
    load_hybrid_config,
    run_hybrid_evaluation,
)
from pidpendulum.simulator.mechanics import PlantState, ReducedFurutaPlant
from pidpendulum.simulator.runner import SimulationConfig, run_simulation

COMPLETE_STATE = (
    Validity.ARM_POSITION
    | Validity.PENDULUM_POSITION
    | Validity.ARM_VELOCITY
    | Validity.PENDULUM_VELOCITY
)


def _state():
    """Return a nontrivial state proving all contract fields cross the binding."""
    return EstimatedState(
        validity=COMPLETE_STATE,
        sequence=7,
        timestamp_ns=35_000_000,
        arm_position_rad=0.1,
        pendulum_position_rad=math.pi,
        arm_velocity_rad_s=-0.2,
        pendulum_velocity_rad_s=0.3,
    )


def test_native_disabled_controller_is_safe_and_simulator_compatible():
    """Prove Python simulation calls native C++ without a duplicate control law."""
    controller = NativeDisabledController()
    assert controller.step(_state(), 0.005).bridge_mode is BridgeMode.STANDBY

    result = run_simulation(
        SimBackend(),
        controller=controller,
        config=SimulationConfig(duration_s=0.01),
    )
    assert result.controller_id == "native-disabled-v1"
    assert all(
        record.applied_action.bridge_mode is BridgeMode.STANDBY
        for record in result.records
    )


def test_native_manual_controller_matches_native_reset_and_time_semantics():
    """Protect fixed manual vectors shared with the native runtime unit test."""
    controller = NativeManualController(duty=-0.3, enabled=True)
    requested = controller.step(_state(), 0.005)
    assert requested.bridge_mode is BridgeMode.DRIVE
    assert requested.duty == -0.3

    # The native class rejects invalid timing before any safety/limiter stage.
    assert controller.step(_state(), 0.0).bridge_mode is BridgeMode.STANDBY
    controller.reset()
    assert controller.step(_state(), 0.005).bridge_mode is BridgeMode.STANDBY


def _observer_controllers():
    """Construct Python reference and native deployment from one reviewed design."""
    design = design_discrete_lqr()
    config = load_upright_observer_config("config/balance/upright_observer.yaml")
    observer = design_upright_observer(
        design,
        config.process_covariance_diagonal,
        config.measurement_covariance_diagonal,
    )
    settings = {
        "gain_voltage": design.gain_voltage,
        "discrete_a": design.discrete_a,
        "discrete_b_voltage": design.discrete_b_voltage,
        "correction_gain": observer.correction_gain,
    }
    return (
        ObserverLqrBalanceController(**settings),
        NativeObserverLqrBalanceController(**settings),
    )


def test_native_observer_lqr_matches_python_reference_sample_by_sample():
    """Protect estimates, voltage, duty, and modes across a quantized trajectory."""
    reference, native = _observer_controllers()
    positions_only = Validity.ARM_POSITION | Validity.PENDULUM_POSITION
    for tick in range(500):
        time_s = tick * 0.005
        # Count-scale deterministic perturbations exercise corrections without
        # allowing either implementation to consume synthetic velocity truth.
        adc_noise_rad = ((tick * 17) % 9 - 4) * 0.0015
        state = EstimatedState(
            validity=positions_only,
            sequence=tick + 1,
            timestamp_ns=round(time_s * 1e9),
            arm_position_rad=0.03 * math.sin(1.7 * time_s),
            pendulum_position_rad=(
                math.pi
                + 0.04 * math.exp(-0.8 * time_s) * math.cos(4.0 * time_s)
                + adc_noise_rad
            ),
            # Deliberately absurd values prove rate fields are ignored equally.
            arm_velocity_rad_s=999.0,
            pendulum_velocity_rad_s=-999.0,
        )
        reference_action = reference.step(state, 0.005)
        native_action = native.step(state, 0.005)
        assert native_action.bridge_mode is reference_action.bridge_mode
        assert native_action.duty == pytest.approx(reference_action.duty, abs=2e-14)
        assert native.requested_voltage_v == pytest.approx(
            reference.requested_voltage_v, abs=2e-13
        )
        assert native.estimated_state_vector == pytest.approx(
            reference.estimated_state_vector, abs=2e-13
        )
        assert native.aborted is reference.aborted


def test_native_observer_lqr_matches_position_fault_and_reset_transitions():
    """Require both implementations to latch and explicitly clear sensor aborts."""
    reference, native = _observer_controllers()
    invalid = EstimatedState(validity=Validity.ARM_POSITION)
    assert reference.step(invalid, 0.005).bridge_mode is BridgeMode.STANDBY
    assert native.step(invalid, 0.005).bridge_mode is BridgeMode.STANDBY
    assert reference.aborted and native.aborted
    reference.reset()
    native.reset()
    valid = EstimatedState(
        validity=Validity.ARM_POSITION | Validity.PENDULUM_POSITION,
        pendulum_position_rad=math.pi,
    )
    assert reference.step(valid, 0.005).bridge_mode is BridgeMode.DRIVE
    assert native.step(valid, 0.005).bridge_mode is BridgeMode.DRIVE
    assert not reference.aborted and not native.aborted


def test_native_observer_lqr_stabilizes_nonlinear_five_degree_case():
    """Run deployable C++ feedback through the ordinary nonlinear simulator path."""
    _reference, native = _observer_controllers()
    result = run_simulation(
        SimBackend(
            plant=ReducedFurutaPlant(
                initial_state=PlantState(
                    pendulum_position_rad=math.pi + math.radians(5.0)
                )
            )
        ),
        controller=native,
        config=SimulationConfig(
            duration_s=5.0,
            visualization_period_s=0.005,
        ),
    )
    final_angle = result.records[-1].true_state.pendulum_position_rad
    final_error = abs(
        math.atan2(math.sin(final_angle - math.pi), math.cos(final_angle - math.pi))
    )
    assert not native.aborted
    assert final_error < 0.005
    assert max(abs(record.motor_current_a) for record in result.records) < 1.0


def test_native_selector_meets_same_nonlinear_noisy_acceptance_gate():
    """Require both implementations to pass despite quantization-path divergence."""
    config = BalanceEvaluationConfig(initial_offsets_deg=(5.0,))
    observer = load_upright_observer_config("config/balance/upright_observer.yaml")
    case = BalanceRobustnessCase(
        case_id="noise",
        sensor_noise_peak_counts=4,
    )
    python_summary, python_result = simulate_balance_case(
        config,
        5.0,
        case,
        use_observer=True,
        observer_config=observer,
        controller_implementation="python",
    )
    native_summary, native_result = simulate_balance_case(
        config,
        5.0,
        case,
        use_observer=True,
        observer_config=observer,
        controller_implementation="native",
    )
    # Roundoff can cross a sensor quantization threshold and make long closed-
    # loop trajectories diverge without indicating control-law disagreement;
    # the separate fixed-input replay above provides sample-exact parity.
    assert meets_balance_acceptance(python_summary, config)
    assert meets_balance_acceptance(native_summary, config)
    assert "observer-lqr-balance" in python_result.controller_id
    assert "native-observer-lqr-balance" in native_result.controller_id


def test_native_balance_controller_completes_nominal_hybrid_handoff():
    """Exercise swing-up/capture through the deployable C++ balance boundary.

    Swing-up and supervisory mode transitions remain simulation-only Python in
    this phase. This integration test specifically proves that capture can hand
    the ordinary quantized position stream to the native observer/LQR binding,
    and that the complete nominal run satisfies the versioned acceptance gate.
    """
    config = load_hybrid_config("config/hybrid/hybrid_nominal.yaml")
    observer = load_upright_observer_config("config/balance/upright_observer.yaml")
    summary, result, modes = run_hybrid_evaluation(
        config,
        observer,
        controller_implementation="native",
    )

    assert summary.accepted
    assert summary.final_mode == "BALANCE"
    assert not summary.aborted
    assert summary.balance_entry_time_s is not None
    assert modes[-1].name == "BALANCE"
    assert "hybrid-sim-native-balance" in result.controller_id
