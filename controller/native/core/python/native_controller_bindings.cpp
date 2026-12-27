#include <pidpendulum/arm_position_excitation.hpp>
#include <pidpendulum/balance_controller.hpp>
#include <pidpendulum/hybrid_controller_profiles.hpp>
#include <pidpendulum/nonlinear_state_estimator.hpp>
#include <pidpendulum/swing_up_controller.hpp>

// Host-only pybind11 boundary for calling deployable native controllers from
// deterministic Python simulation. Python objects and allocation remain on
// this side of the boundary; none of these wrappers is linked into the Blue's
// real-time daemon.

#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <cstdint>
#include <stdexcept>
#include <string>

namespace py = pybind11;

namespace {

using namespace pidpendulum;

/// Convert primitive Python contract values into the native state structure.
EstimatedState make_state(const std::uint16_t schema_version,
                          const std::uint32_t validity,
                          const std::uint32_t faults,
                          const std::uint64_t sequence,
                          const std::int64_t timestamp_ns,
                          const double arm_position_rad,
                          const double pendulum_position_rad,
                          const double arm_velocity_rad_s,
                          const double pendulum_velocity_rad_s) noexcept
{
    EstimatedState state {};
    state.schema_version = schema_version;
    state.validity = static_cast<Validity>(validity);
    state.faults = static_cast<Fault>(faults);
    state.sequence = sequence;
    state.timestamp_ns = timestamp_ns;
    state.arm_position_rad = arm_position_rad;
    state.pendulum_position_rad = pendulum_position_rad;
    state.arm_velocity_rad_s = arm_velocity_rad_s;
    state.pendulum_velocity_rad_s = pendulum_velocity_rad_s;
    return state;
}

/// Return an explicit tuple matching Python's versioned Action constructor.
py::tuple action_tuple(const Action& action)
{
    return py::make_tuple(action.schema_version,
                          static_cast<std::uint8_t>(action.bridge_mode),
                          action.duty, action.diagnostic_led_on);
}

/// Convert one native state to the explicit Python contract field order.
py::tuple state_tuple(const EstimatedState& state)
{
    return py::make_tuple(
        state.schema_version, static_cast<std::uint32_t>(state.validity),
        static_cast<std::uint32_t>(state.faults), state.sequence,
        state.timestamp_ns, state.arm_position_rad,
        state.pendulum_position_rad, state.arm_velocity_rad_s,
        state.pendulum_velocity_rad_s);
}

/// Invoke the native estimator from primitive raw-sample values.
py::tuple update_nonlinear_estimator(
    NonlinearStateEstimator& estimator, const std::uint16_t schema_version,
    const std::uint32_t validity, const std::uint32_t faults,
    const std::uint64_t sequence, const std::int64_t timestamp_ns,
    const std::int64_t arm_encoder_count,
    const std::uint16_t pendulum_adc_count,
    const double battery_voltage_v, const double dt_s)
{
    RawSample sample {};
    sample.schema_version = schema_version;
    sample.validity = static_cast<Validity>(validity);
    sample.faults = static_cast<Fault>(faults);
    sample.sequence = sequence;
    sample.timestamp_ns = timestamp_ns;
    sample.arm_encoder_count = arm_encoder_count;
    sample.pendulum_adc_count = pendulum_adc_count;
    sample.battery_voltage_v = battery_voltage_v;
    return state_tuple(estimator.update(sample, dt_s));
}

/// Latch one primitive action in the native estimator prediction history.
void observe_estimator_action(NonlinearStateEstimator& estimator,
                              const std::uint16_t schema_version,
                              const std::uint8_t bridge_mode,
                              const double duty,
                              const bool diagnostic_led_on)
{
    Action action {};
    action.schema_version = schema_version;
    action.bridge_mode = static_cast<BridgeMode>(bridge_mode);
    action.duty = duty;
    action.diagnostic_led_on = diagnostic_led_on;
    estimator.observe_applied_action(action);
}

/// Copy one Python numeric sequence into fixed native storage at construction.
template <std::size_t Size>
std::array<double, Size> fixed_array(const py::sequence& values,
                                     const char* name)
{
    if (values.size() != static_cast<py::ssize_t>(Size)) {
        throw std::invalid_argument(std::string(name) +
                                    " has incorrect element count");
    }
    std::array<double, Size> result {};
    for (std::size_t index = 0; index < Size; ++index) {
        result[index] = values[static_cast<py::ssize_t>(index)].cast<double>();
    }
    return result;
}

/// Construct fixed native configuration from host-owned Python sequences.
ObserverLqrBalanceController make_observer_lqr(
    const py::sequence& discrete_a,
    const py::sequence& discrete_b_voltage,
    const py::sequence& correction_gain,
    const py::sequence& gain_voltage,
    const double sample_period_s,
    const double bus_voltage_v,
    const double maximum_duty,
    const double maximum_duty_rate_per_s,
    const double exit_upright_error_rad,
    const double maximum_arm_velocity_rad_s,
    const double maximum_pendulum_velocity_rad_s,
    const double positive_coulomb_compensation_v,
    const double negative_coulomb_compensation_v,
    const int pendulum_measurement_sign)
{
    ObserverLqrBalanceConfig config {};
    config.discrete_a = fixed_array<16>(discrete_a, "discrete_a");
    config.discrete_b_voltage =
        fixed_array<4>(discrete_b_voltage, "discrete_b_voltage");
    config.correction_gain = fixed_array<8>(correction_gain, "correction_gain");
    config.gain_voltage = fixed_array<4>(gain_voltage, "gain_voltage");
    config.sample_period_s = sample_period_s;
    config.bus_voltage_v = bus_voltage_v;
    config.maximum_duty = maximum_duty;
    config.maximum_duty_rate_per_s = maximum_duty_rate_per_s;
    config.exit_upright_error_rad = exit_upright_error_rad;
    config.maximum_arm_velocity_rad_s = maximum_arm_velocity_rad_s;
    config.maximum_pendulum_velocity_rad_s =
        maximum_pendulum_velocity_rad_s;
    config.positive_coulomb_compensation_v =
        positive_coulomb_compensation_v;
    config.negative_coulomb_compensation_v =
        negative_coulomb_compensation_v;
    config.pendulum_measurement_sign = pendulum_measurement_sign;
    return ObserverLqrBalanceController(config);
}

/// Construct the native signed-energy shaper from host configuration scalars.
CaptureAwareSwingUpController make_capture_aware_swing_up(
    const double pendulum_mass_kg, const double pendulum_com_m,
    const double pendulum_inertia_kg_m2, const double gravity_m_s2,
    const double energy_gain, const double arm_position_gain,
    const double arm_velocity_gain, const double maximum_duty,
    const double maximum_duty_rate_per_s, const double startup_duty,
    const double startup_rate_threshold_rad_s,
    const double maximum_arm_velocity_rad_s,
    const double maximum_pendulum_velocity_rad_s,
    const double far_target_energy_scale,
    const double near_target_energy_scale,
    const double energy_transition_angle_rad)
{
    CaptureAwareSwingUpConfig config {};
    config.pendulum_mass_kg = pendulum_mass_kg;
    config.pendulum_com_m = pendulum_com_m;
    config.pendulum_inertia_kg_m2 = pendulum_inertia_kg_m2;
    config.gravity_m_s2 = gravity_m_s2;
    config.energy_gain = energy_gain;
    config.arm_position_gain = arm_position_gain;
    config.arm_velocity_gain = arm_velocity_gain;
    config.maximum_duty = maximum_duty;
    config.maximum_duty_rate_per_s = maximum_duty_rate_per_s;
    config.startup_duty = startup_duty;
    config.startup_rate_threshold_rad_s = startup_rate_threshold_rad_s;
    config.maximum_arm_velocity_rad_s = maximum_arm_velocity_rad_s;
    config.maximum_pendulum_velocity_rad_s =
        maximum_pendulum_velocity_rad_s;
    config.far_target_energy_scale = far_target_energy_scale;
    config.near_target_energy_scale = near_target_energy_scale;
    config.energy_transition_angle_rad = energy_transition_angle_rad;
    return CaptureAwareSwingUpController(config);
}

/// Construct the complete native hybrid controller from immutable host inputs.
SwingUpBalanceController make_swing_up_balance(
    const double pendulum_mass_kg, const double pendulum_com_m,
    const double pendulum_inertia_kg_m2, const double gravity_m_s2,
    const double energy_gain, const double arm_position_gain,
    const double arm_velocity_gain, const double swing_maximum_duty,
    const double swing_maximum_duty_rate_per_s, const double startup_duty,
    const double startup_rate_threshold_rad_s,
    const double maximum_arm_velocity_rad_s,
    const double maximum_pendulum_velocity_rad_s,
    const double far_target_energy_scale,
    const double near_target_energy_scale,
    const double energy_transition_angle_rad, const py::sequence& discrete_a,
    const py::sequence& discrete_b_voltage,
    const py::sequence& correction_gain, const py::sequence& gain_voltage,
    const double sample_period_s, const double bus_voltage_v,
    const double balance_maximum_duty,
    const double balance_maximum_duty_rate_per_s,
    const double exit_upright_error_rad,
    const double balance_maximum_arm_velocity_rad_s,
    const double balance_maximum_pendulum_velocity_rad_s,
    const double positive_coulomb_compensation_v,
    const double negative_coulomb_compensation_v,
    const int pendulum_measurement_sign,
    const double steady_pendulum_rate_gain_ratio,
    const double rate_gain_hold_s,
    const double rate_gain_transition_s,
    const double capture_entry_angle_rad,
    const double capture_entry_pendulum_rate_rad_s,
    const double capture_entry_arm_rate_rad_s,
    const double capture_exit_angle_rad,
    const double capture_exit_pendulum_rate_rad_s,
    const double capture_exit_arm_rate_rad_s,
    const std::size_t capture_dwell_ticks,
    const double capture_minimum_upright_lead_time_s,
    const double capture_brake_entry_angle_rad,
    const double capture_brake_entry_pendulum_rate_rad_s,
    const double capture_brake_entry_arm_rate_rad_s,
    const double capture_brake_exit_angle_rad,
    const double capture_brake_exit_pendulum_rate_rad_s,
    const double capture_brake_exit_arm_rate_rad_s,
    const double capture_brake_gain,
    const double capture_brake_maximum_duty,
    const double capture_brake_maximum_duty_rate_per_s,
    const double capture_brake_minimum_energy_scale,
    const bool capture_coast_enabled,
    const double capture_coast_timeout_s,
    const double capture_coast_maximum_pendulum_rate_rad_s,
    const double capture_coast_maximum_arm_rate_rad_s)
{
    CaptureAwareSwingUpConfig swing {};
    swing.pendulum_mass_kg = pendulum_mass_kg;
    swing.pendulum_com_m = pendulum_com_m;
    swing.pendulum_inertia_kg_m2 = pendulum_inertia_kg_m2;
    swing.gravity_m_s2 = gravity_m_s2;
    swing.energy_gain = energy_gain;
    swing.arm_position_gain = arm_position_gain;
    swing.arm_velocity_gain = arm_velocity_gain;
    swing.maximum_duty = swing_maximum_duty;
    swing.maximum_duty_rate_per_s = swing_maximum_duty_rate_per_s;
    swing.startup_duty = startup_duty;
    swing.startup_rate_threshold_rad_s = startup_rate_threshold_rad_s;
    swing.maximum_arm_velocity_rad_s = maximum_arm_velocity_rad_s;
    swing.maximum_pendulum_velocity_rad_s = maximum_pendulum_velocity_rad_s;
    swing.far_target_energy_scale = far_target_energy_scale;
    swing.near_target_energy_scale = near_target_energy_scale;
    swing.energy_transition_angle_rad = energy_transition_angle_rad;

    ObserverLqrBalanceConfig balance {};
    balance.discrete_a = fixed_array<16>(discrete_a, "discrete_a");
    balance.discrete_b_voltage =
        fixed_array<4>(discrete_b_voltage, "discrete_b_voltage");
    balance.correction_gain =
        fixed_array<8>(correction_gain, "correction_gain");
    balance.gain_voltage = fixed_array<4>(gain_voltage, "gain_voltage");
    balance.sample_period_s = sample_period_s;
    balance.bus_voltage_v = bus_voltage_v;
    balance.maximum_duty = balance_maximum_duty;
    balance.maximum_duty_rate_per_s = balance_maximum_duty_rate_per_s;
    balance.exit_upright_error_rad = exit_upright_error_rad;
    balance.maximum_arm_velocity_rad_s =
        balance_maximum_arm_velocity_rad_s;
    balance.maximum_pendulum_velocity_rad_s =
        balance_maximum_pendulum_velocity_rad_s;
    balance.positive_coulomb_compensation_v =
        positive_coulomb_compensation_v;
    balance.negative_coulomb_compensation_v =
        negative_coulomb_compensation_v;
    balance.pendulum_measurement_sign = pendulum_measurement_sign;
    balance.steady_pendulum_rate_gain_ratio =
        steady_pendulum_rate_gain_ratio;
    balance.rate_gain_hold_s = rate_gain_hold_s;
    balance.rate_gain_transition_s = rate_gain_transition_s;

    SwingUpBalanceConfig hybrid {};
    hybrid.capture_entry_angle_rad = capture_entry_angle_rad;
    hybrid.capture_entry_pendulum_rate_rad_s =
        capture_entry_pendulum_rate_rad_s;
    hybrid.capture_entry_arm_rate_rad_s = capture_entry_arm_rate_rad_s;
    hybrid.capture_exit_angle_rad = capture_exit_angle_rad;
    hybrid.capture_exit_pendulum_rate_rad_s =
        capture_exit_pendulum_rate_rad_s;
    hybrid.capture_exit_arm_rate_rad_s = capture_exit_arm_rate_rad_s;
    hybrid.capture_dwell_ticks = capture_dwell_ticks;
    hybrid.capture_minimum_upright_lead_time_s =
        capture_minimum_upright_lead_time_s;
    hybrid.capture_brake_entry_angle_rad = capture_brake_entry_angle_rad;
    hybrid.capture_brake_entry_pendulum_rate_rad_s =
        capture_brake_entry_pendulum_rate_rad_s;
    hybrid.capture_brake_entry_arm_rate_rad_s =
        capture_brake_entry_arm_rate_rad_s;
    hybrid.capture_brake_exit_angle_rad = capture_brake_exit_angle_rad;
    hybrid.capture_brake_exit_pendulum_rate_rad_s =
        capture_brake_exit_pendulum_rate_rad_s;
    hybrid.capture_brake_exit_arm_rate_rad_s =
        capture_brake_exit_arm_rate_rad_s;
    hybrid.capture_brake_gain = capture_brake_gain;
    hybrid.capture_brake_maximum_duty = capture_brake_maximum_duty;
    hybrid.capture_brake_maximum_duty_rate_per_s =
        capture_brake_maximum_duty_rate_per_s;
    hybrid.capture_brake_minimum_energy_scale =
        capture_brake_minimum_energy_scale;
    hybrid.capture_coast_enabled = capture_coast_enabled;
    hybrid.capture_coast_timeout_s = capture_coast_timeout_s;
    hybrid.capture_coast_maximum_pendulum_rate_rad_s =
        capture_coast_maximum_pendulum_rate_rad_s;
    hybrid.capture_coast_maximum_arm_rate_rad_s =
        capture_coast_maximum_arm_rate_rad_s;
    return SwingUpBalanceController(swing, balance, hybrid);
}

/// Construct the deployable arm excitation from primitive host configuration.
ArmPositionExcitationController make_arm_position_excitation(
    const double sample_period_s, const double excursion_rad,
    const double outbound_duration_s, const double return_duration_s,
    const double position_gain_duty_per_rad,
    const double velocity_gain_duty_per_rad_s,
    const double positive_breakaway_duty,
    const double negative_breakaway_duty,
    const double breakaway_activation_error_rad,
    const double breakaway_release_motion_rad,
    const double breakaway_rearm_stationary_s,
    const double breakaway_stationary_velocity_rad_s,
    const double maximum_duty,
    const double maximum_duty_rate_per_s,
    const double maximum_position_error_rad,
    const double maximum_arm_velocity_rad_s)
{
    ArmPositionExcitationConfig config {};
    config.sample_period_s = sample_period_s;
    config.excursion_rad = excursion_rad;
    config.outbound_duration_s = outbound_duration_s;
    config.return_duration_s = return_duration_s;
    config.position_gain_duty_per_rad = position_gain_duty_per_rad;
    config.velocity_gain_duty_per_rad_s = velocity_gain_duty_per_rad_s;
    config.positive_breakaway_duty = positive_breakaway_duty;
    config.negative_breakaway_duty = negative_breakaway_duty;
    config.breakaway_activation_error_rad = breakaway_activation_error_rad;
    config.breakaway_release_motion_rad = breakaway_release_motion_rad;
    config.breakaway_rearm_stationary_s = breakaway_rearm_stationary_s;
    config.breakaway_stationary_velocity_rad_s =
        breakaway_stationary_velocity_rad_s;
    config.maximum_duty = maximum_duty;
    config.maximum_duty_rate_per_s = maximum_duty_rate_per_s;
    config.maximum_position_error_rad = maximum_position_error_rad;
    config.maximum_arm_velocity_rad_s = maximum_arm_velocity_rad_s;
    return ArmPositionExcitationController(config);
}

/// Convert the fixed diagnostic state without exposing native object memory.
py::object observer_estimate(const ObserverLqrBalanceController& controller)
{
    if (!controller.estimate_initialized()) {
        return py::none();
    }
    const auto& state = controller.estimated_state();
    return py::make_tuple(state[0], state[1], state[2], state[3]);
}

/// Convert signed canonical -Kx terms without exposing native object memory.
py::tuple observer_feedback_terms(
    const ObserverLqrBalanceController& controller)
{
    const auto& terms = controller.feedback_voltage_terms();
    return py::make_tuple(terms[0], terms[1], terms[2], terms[3]);
}

/// Bind the common state arguments used by every native controller step.
template <typename ControllerType>
py::tuple step_controller(ControllerType& controller,
                          const std::uint16_t schema_version,
                          const std::uint32_t validity,
                          const std::uint32_t faults,
                          const std::uint64_t sequence,
                          const std::int64_t timestamp_ns,
                          const double arm_position_rad,
                          const double pendulum_position_rad,
                          const double arm_velocity_rad_s,
                          const double pendulum_velocity_rad_s,
                          const double dt_s)
{
    return action_tuple(controller.step(
        make_state(schema_version, validity, faults, sequence, timestamp_ns,
                   arm_position_rad, pendulum_position_rad,
                   arm_velocity_rad_s, pendulum_velocity_rad_s),
        dt_s));
}

} // namespace

// The leading underscore marks this as an implementation module. Users import
// pidpendulum.native_controller, whose adapter preserves the simulator API and
// converts the tuple back into the authoritative Python contract type.
PYBIND11_MODULE(_pidpendulum_native_controller, module)
{
    module.doc() =
        "Host simulation bindings for deployable native controller classes";

    py::class_<NonlinearStateEstimator>(module, "NonlinearStateEstimator")
        .def(py::init([](const bool use_characterized_drive) {
                 NonlinearStateEstimatorConfig config {};
                 config.use_characterized_drive = use_characterized_drive;
                 return std::make_unique<NonlinearStateEstimator>(config);
             }),
             py::arg("use_characterized_drive") = false)
        .def("reset", &NonlinearStateEstimator::reset)
        .def("update", &update_nonlinear_estimator)
        .def("observe_applied_action", &observe_estimator_action)
        .def_property_readonly(
            "last_pendulum_measurement_accepted",
            &NonlinearStateEstimator::last_pendulum_measurement_accepted)
        .def_property_readonly(
            "rejected_pendulum_measurement_count",
            &NonlinearStateEstimator::rejected_pendulum_measurement_count)
        .def_property_readonly(
            "consecutive_pendulum_rejection_count",
            &NonlinearStateEstimator::consecutive_pendulum_rejection_count)
        .def_property_readonly(
            "pendulum_prediction_valid",
            &NonlinearStateEstimator::pendulum_prediction_valid)
        .def_property_readonly(
            "last_pendulum_innovation_rad",
            &NonlinearStateEstimator::last_pendulum_innovation_rad)
        .def_property_readonly(
            "last_pendulum_innovation_gate_rad",
            &NonlinearStateEstimator::last_pendulum_innovation_gate_rad)
        .def_property_readonly(
            "pendulum_reacquisition_progress",
            &NonlinearStateEstimator::pendulum_reacquisition_progress)
        .def_property_readonly(
            "completed_pendulum_reacquisition_count",
            &NonlinearStateEstimator::completed_pendulum_reacquisition_count)
        .def_property_readonly(
            "completed_pendulum_adc_wrap_count",
            &NonlinearStateEstimator::completed_pendulum_adc_wrap_count)
        .def_property_readonly("state", &NonlinearStateEstimator::state)
        .def_property_readonly("covariance",
                               &NonlinearStateEstimator::covariance);

    py::class_<DisabledController>(module, "DisabledController")
        .def(py::init<>())
        .def("reset", &DisabledController::reset,
             "Clear controller history; disabled control has none.")
        .def("step", &step_controller<DisabledController>,
             "Evaluate one native controller release from an SI state.");

    py::class_<ManualController>(module, "ManualController")
        .def(py::init<>())
        .def("reset", &ManualController::reset,
             "Erase stored manual intent and return to STANDBY.")
        .def("set_request", &ManualController::set_request,
             "Store unclamped manual duty intent for the next release.")
        .def("step", &step_controller<ManualController>,
             "Evaluate one native controller release from an SI state.");

    py::class_<ArmPositionExcitationController>(
        module, "ArmPositionExcitationController")
        .def(py::init(&make_arm_position_excitation),
             py::arg("sample_period_s") = 0.005,
             py::arg("excursion_rad") = 0.2617993877991494,
             py::arg("outbound_duration_s") = 0.75,
             py::arg("return_duration_s") = 0.75,
             py::arg("position_gain_duty_per_rad") = 0.30,
             py::arg("velocity_gain_duty_per_rad_s") = 0.05,
             py::arg("positive_breakaway_duty") = 0.0,
             py::arg("negative_breakaway_duty") = 0.0,
             py::arg("breakaway_activation_error_rad") =
                 0.005817764173314432,
             py::arg("breakaway_release_motion_rad") =
                 0.011635528346628864,
             py::arg("breakaway_rearm_stationary_s") = 0.10,
             py::arg("breakaway_stationary_velocity_rad_s") = 0.05,
             py::arg("maximum_duty") = 0.15,
             py::arg("maximum_duty_rate_per_s") = 1.0,
             py::arg("maximum_position_error_rad") = 0.35,
             py::arg("maximum_arm_velocity_rad_s") = 3.5)
        .def("reset", &ArmPositionExcitationController::reset,
             "Clear captured reference, trajectory time, duty, and abort state.")
        .def("step", &step_controller<ArmPositionExcitationController>,
             "Evaluate one native excitation/position-hold release.")
        .def_property_readonly("aborted",
                               &ArmPositionExcitationController::aborted)
        .def_property_readonly(
            "phase", [](const ArmPositionExcitationController& controller) {
                return static_cast<std::uint8_t>(controller.phase());
            })
        .def_property_readonly("reference_rad",
                               &ArmPositionExcitationController::reference_rad)
        .def_property_readonly(
            "target_position_rad",
            &ArmPositionExcitationController::target_position_rad)
        .def_property_readonly(
            "target_velocity_rad_s",
            &ArmPositionExcitationController::target_velocity_rad_s)
        .def_property_readonly(
            "breakaway_active",
            &ArmPositionExcitationController::breakaway_active);

    py::class_<ObserverLqrBalanceController>(module,
                                             "ObserverLqrBalanceController")
        .def(py::init(&make_observer_lqr),
             py::arg("discrete_a"), py::arg("discrete_b_voltage"),
             py::arg("correction_gain"), py::arg("gain_voltage"),
             py::arg("sample_period_s") = 0.005,
             py::arg("bus_voltage_v") = 7.4,
             py::arg("maximum_duty") = 0.4,
             py::arg("maximum_duty_rate_per_s") = 20.0,
             py::arg("exit_upright_error_rad") = 0.4363323129985824,
             py::arg("maximum_arm_velocity_rad_s") = 15.0,
             py::arg("maximum_pendulum_velocity_rad_s") = 15.0,
             py::arg("positive_coulomb_compensation_v") = 0.0,
             py::arg("negative_coulomb_compensation_v") = 0.0,
             py::arg("pendulum_measurement_sign") = 1)
        .def("reset", &ObserverLqrBalanceController::reset,
             "Clear native observer, reference, output, and abort state.")
        .def("step", &step_controller<ObserverLqrBalanceController>,
             "Evaluate one native observer/LQR release from measured positions.")
        .def_property_readonly("aborted",
                               &ObserverLqrBalanceController::aborted)
        .def_property_readonly("requested_voltage_v",
                               &ObserverLqrBalanceController::requested_voltage_v)
        .def_property_readonly("feedback_voltage_terms",
                               &observer_feedback_terms)
        .def_property_readonly(
            "limited_linear_voltage_v",
            &ObserverLqrBalanceController::limited_linear_voltage_v)
        .def_property_readonly(
            "compensation_voltage_v",
            &ObserverLqrBalanceController::compensation_voltage_v)
        .def_property_readonly("estimated_state", &observer_estimate);

    py::class_<CaptureAwareSwingUpController>(
        module, "CaptureAwareSwingUpController")
        .def(py::init(&make_capture_aware_swing_up),
             py::arg("pendulum_mass_kg") = 0.154,
             py::arg("pendulum_com_m") = 0.065,
             py::arg("pendulum_inertia_kg_m2") = 0.00106,
             py::arg("gravity_m_s2") = 9.80665,
             py::arg("energy_gain") = 1.0,
             py::arg("arm_position_gain") = 0.04,
             py::arg("arm_velocity_gain") = 0.01,
             py::arg("maximum_duty") = 0.25,
             py::arg("maximum_duty_rate_per_s") = 2.0,
             py::arg("startup_duty") = 0.04,
             py::arg("startup_rate_threshold_rad_s") = 0.05,
             py::arg("maximum_arm_velocity_rad_s") = 15.0,
             py::arg("maximum_pendulum_velocity_rad_s") = 27.0,
             py::arg("far_target_energy_scale") = 1.5,
             py::arg("near_target_energy_scale") = 1.0,
             py::arg("energy_transition_angle_rad") = 0.5235987755982988)
        .def("reset", &CaptureAwareSwingUpController::reset,
             "Clear native swing-up duty history and abort latch.")
        .def("step", &step_controller<CaptureAwareSwingUpController>,
             "Evaluate one native signed-energy swing-up release.")
        .def_property_readonly("aborted",
                               &CaptureAwareSwingUpController::aborted);

    py::class_<SwingUpBalanceController>(module,
                                         "SwingUpBalanceController")
        .def(py::init(&make_swing_up_balance),
             py::arg("pendulum_mass_kg"), py::arg("pendulum_com_m"),
             py::arg("pendulum_inertia_kg_m2"), py::arg("gravity_m_s2"),
             py::arg("energy_gain"), py::arg("arm_position_gain"),
             py::arg("arm_velocity_gain"), py::arg("swing_maximum_duty"),
             py::arg("swing_maximum_duty_rate_per_s"),
             py::arg("startup_duty"),
             py::arg("startup_rate_threshold_rad_s"),
             py::arg("maximum_arm_velocity_rad_s"),
             py::arg("maximum_pendulum_velocity_rad_s"),
             py::arg("far_target_energy_scale"),
             py::arg("near_target_energy_scale"),
             py::arg("energy_transition_angle_rad"),
             py::arg("discrete_a"), py::arg("discrete_b_voltage"),
             py::arg("correction_gain"), py::arg("gain_voltage"),
             py::arg("sample_period_s"), py::arg("bus_voltage_v"),
             py::arg("balance_maximum_duty"),
             py::arg("balance_maximum_duty_rate_per_s"),
             py::arg("exit_upright_error_rad"),
             py::arg("balance_maximum_arm_velocity_rad_s"),
             py::arg("balance_maximum_pendulum_velocity_rad_s"),
             py::arg("positive_coulomb_compensation_v"),
             py::arg("negative_coulomb_compensation_v"),
             py::arg("pendulum_measurement_sign"),
             py::arg("steady_pendulum_rate_gain_ratio"),
             py::arg("rate_gain_hold_s"),
             py::arg("rate_gain_transition_s"),
             py::arg("capture_entry_angle_rad"),
             py::arg("capture_entry_pendulum_rate_rad_s"),
             py::arg("capture_entry_arm_rate_rad_s"),
             py::arg("capture_exit_angle_rad"),
             py::arg("capture_exit_pendulum_rate_rad_s"),
             py::arg("capture_exit_arm_rate_rad_s"),
             py::arg("capture_dwell_ticks"),
             py::arg("capture_minimum_upright_lead_time_s"),
             py::arg("capture_brake_entry_angle_rad"),
             py::arg("capture_brake_entry_pendulum_rate_rad_s"),
             py::arg("capture_brake_entry_arm_rate_rad_s"),
             py::arg("capture_brake_exit_angle_rad"),
             py::arg("capture_brake_exit_pendulum_rate_rad_s"),
             py::arg("capture_brake_exit_arm_rate_rad_s"),
             py::arg("capture_brake_gain"),
             py::arg("capture_brake_maximum_duty"),
             py::arg("capture_brake_maximum_duty_rate_per_s"),
             py::arg("capture_brake_minimum_energy_scale"),
             py::arg("capture_coast_enabled"),
             py::arg("capture_coast_timeout_s"),
             py::arg("capture_coast_maximum_pendulum_rate_rad_s"),
             py::arg("capture_coast_maximum_arm_rate_rad_s"))
        .def_static("nominal_shadow", &nominal_hybrid_shadow_controller,
                    "Construct the exact fixed Blue shadow profile.")
        .def("reset", &SwingUpBalanceController::reset,
             "Reset native swing-up, capture, and balance state.")
        .def("step", &step_controller<SwingUpBalanceController>,
             "Evaluate one complete native hybrid-controller release.")
        .def_property_readonly("mode", [](const SwingUpBalanceController& item) {
            return static_cast<std::uint8_t>(item.mode());
        })
        .def_property_readonly("aborted", &SwingUpBalanceController::aborted)
        .def_property_readonly(
            "first_capture_timestamp_ns",
            &SwingUpBalanceController::first_capture_timestamp_ns)
        .def_property_readonly(
            "balance_entry_timestamp_ns",
            &SwingUpBalanceController::balance_entry_timestamp_ns);
}
