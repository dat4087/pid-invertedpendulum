#pragma once

// Authoritative, hardware-independent data contracts shared by simulation,
// replay, native tests, and the BeagleBone controller. Every physical value is
// in SI units unless its field name explicitly identifies a raw count.

#include <cstdint>
#include <type_traits>

namespace pidpendulum {

// Increment only for an incompatible field, unit, or numeric-enum change.
// Readers must reject versions they do not explicitly support.
constexpr std::uint16_t contract_schema_version = 2;

// A numeric field is usable only when its corresponding bit is set. This rule
// prevents a disconnected sensor from masquerading as a legitimate zero. Raw
// flags apply to RawSample; calibrated position/rate flags apply to
// EstimatedState. Multiple bits may be combined.
enum class Validity : std::uint32_t {
    none = 0,
    arm_encoder = 1U << 0U,
    pendulum_adc = 1U << 1U,
    battery_voltage = 1U << 2U,
    arm_position = 1U << 3U,
    pendulum_position = 1U << 4U,
    arm_velocity = 1U << 5U,
    pendulum_velocity = 1U << 6U,
};

// Faults explain why data or output became invalid and remain latched until a
// documented disarmed reset. Multiple causes may be reported simultaneously.
enum class Fault : std::uint32_t {
    none = 0,
    sensor_invalid = 1U << 0U,
    stale_sample = 1U << 1U,
    deadline_missed = 1U << 2U,
    backend_error = 1U << 3U,
    supervisor_expired = 1U << 4U,
    capability_missing = 1U << 5U,
    // A valid finite state crossed a configured physical operating bound.
    // This differs from sensor_invalid: the measurement may be trustworthy
    // even though continued actuation is no longer authorized.
    limit_exceeded = 1U << 6U,
};

constexpr Fault operator|(const Fault left, const Fault right)
{
    return static_cast<Fault>(static_cast<std::uint32_t>(left) |
                              static_cast<std::uint32_t>(right));
}

constexpr bool has_fault(const Fault value, const Fault flag)
{
    return (static_cast<std::uint32_t>(value) &
            static_cast<std::uint32_t>(flag)) != 0U;
}

constexpr Validity operator|(const Validity left, const Validity right)
{
    return static_cast<Validity>(static_cast<std::uint32_t>(left) |
                                 static_cast<std::uint32_t>(right));
}

constexpr bool has_validity(const Validity value, const Validity flag)
{
    return (static_cast<std::uint32_t>(value) &
            static_cast<std::uint32_t>(flag)) != 0U;
}

// Electrical motor-terminal intent. These numeric values are schema data and
// must remain synchronized with Python. See the architecture document for the
// distinct DRIVE, COAST, BRAKE, and STANDBY electrical models.
enum class BridgeMode : std::uint8_t {
    standby = 0,
    coast = 1,
    brake = 2,
    drive = 3,
};

// High-level mode reported by the mode manager. Not every experiment traverses
// every mode, but FAULT and DISARMED always imply a safe actuator action.
enum class ControllerMode : std::uint8_t {
    disarmed = 0,
    calibrate = 1,
    characterize = 2,
    swing_up = 3,
    capture = 4,
    balance = 5,
    fault = 6,
};

// Facilities a backend can actually provide. Experiment admission compares
// its required mask with this mask before outputs may be armed.
enum class Capability : std::uint32_t {
    none = 0,
    motor = 1U << 0U,
    arm_encoder = 1U << 1U,
    pendulum_adc = 1U << 2U,
    battery_voltage = 1U << 3U,
    motor_current = 1U << 4U,
    watchdog = 1U << 5U,
    diagnostic_led = 1U << 6U,
};

constexpr Capability operator|(const Capability left, const Capability right)
{
    return static_cast<Capability>(static_cast<std::uint32_t>(left) |
                                   static_cast<std::uint32_t>(right));
}

constexpr bool has_capability(const Capability value, const Capability flag)
{
    return (static_cast<std::uint32_t>(value) &
            static_cast<std::uint32_t>(flag)) != 0U;
}

struct RawSample {
    // Version of this contract, not the application or IPC protocol version.
    std::uint16_t schema_version = contract_schema_version;
    // Per-field validity at timestamp_ns; unset fields must not be consumed.
    Validity validity = Validity::none;
    // Acquisition/backend fault causes associated with this observation.
    Fault faults = Fault::none;
    // Monotonically increasing backend sample number. Reset may restart at 1.
    std::uint64_t sequence = 0;
    // Acquisition time from the backend's monotonic clock, in nanoseconds.
    std::int64_t timestamp_ns = 0;
    // Signed accumulated quadrature count; rollover handling is backend-owned.
    std::int64_t arm_encoder_count = 0;
    // Uncalibrated ADC code. The valid hardware range belongs in its profile.
    std::uint16_t pendulum_adc_count = 0;
    // Measured motor-bus voltage in volts, not the ADC pin voltage.
    double battery_voltage_v = 0.0;
};

struct EstimatedState {
    std::uint16_t schema_version = contract_schema_version;
    // Flags identify independently usable state components.
    Validity validity = Validity::none;
    // Input and estimator fault causes associated with this state.
    Fault faults = Fault::none;
    // Normally copied from the RawSample that caused this estimator update.
    std::uint64_t sequence = 0;
    // Monotonic observation time in nanoseconds, normally copied from input.
    std::int64_t timestamp_ns = 0;
    // Base-arm angle in radians using the calibrated encoder-positive sign.
    double arm_position_rad = 0.0;
    // Pendulum angle in radians: zero downward, pi upright, calibrated sign.
    double pendulum_position_rad = 0.0;
    // Time derivative of arm_position_rad, in radians per second.
    double arm_velocity_rad_s = 0.0;
    // Time derivative of pendulum_position_rad, in radians per second.
    double pendulum_velocity_rad_s = 0.0;
};

struct Action {
    std::uint16_t schema_version = contract_schema_version;
    // STANDBY is the default so value initialization always requests safe I/O.
    BridgeMode bridge_mode = BridgeMode::standby;
    // Signed normalized command in [-1, 1], meaningful only in DRIVE. Safety
    // and backend boundaries must reject or clamp invalid values explicitly.
    double duty = 0.0;
    // Diagnostic output is orthogonal to motor output and temporary to the LED
    // vertical slice; production controllers should normally leave it false.
    bool diagnostic_led_on = false;
};

struct TimingTelemetry {
    std::uint16_t schema_version = contract_schema_version;
    // Monotonically increasing published control-iteration number.
    std::uint64_t sequence = 0;
    // Scheduled absolute release time for this iteration, in monotonic ns.
    std::int64_t release_time_ns = 0;
    // Time acquisition completed, in the same monotonic clock domain.
    std::int64_t acquisition_time_ns = 0;
    // Control-thread execution duration excluding the wait, in nanoseconds.
    std::int64_t execution_time_ns = 0;
    // Nonnegative actual wake time minus release_time_ns, in nanoseconds.
    std::int64_t lateness_ns = 0;
    // Whole periods skipped before this iteration; never execute catch-up bursts.
    std::uint64_t skipped_periods = 0;
    // Preserve both values so logs expose every safety or limiter intervention.
    Action requested_action {};
    Action applied_action {};
};

// Standard layout permits deliberate field-offset checks, but does not make
// object memory a portable wire encoding: compilers may insert padding and use
// different endianness. Serialization must encode fields individually.
static_assert(std::is_standard_layout<RawSample>::value, "contract must be standard layout");
static_assert(std::is_standard_layout<EstimatedState>::value, "contract must be standard layout");
static_assert(std::is_standard_layout<Action>::value, "contract must be standard layout");
static_assert(std::is_standard_layout<TimingTelemetry>::value, "contract must be standard layout");

} // namespace pidpendulum
