#include <pidpendulum/runtime.hpp>

// Host-only pybind11 boundary for calling deployable native controllers from
// deterministic Python simulation. Python objects and allocation remain on
// this side of the boundary; none of these wrappers is linked into the Blue's
// real-time daemon.

#include <pybind11/pybind11.h>

#include <cstdint>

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
}
