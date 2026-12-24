#pragma once

// Strict startup-only recipe for the first powered M1 characterization pulse.
// The loader rejects missing, duplicate, unknown, or out-of-range fields so a
// typo can never silently increase actuator authority.

#include <pidpendulum/contracts.hpp>

#include <cstdint>
#include <string>

namespace pidpendulum {

/// Immutable bounds for one operator-triggered, non-repeating M1 pulse.
struct MotorCharacterizationRecipe {
    /// Configuration format version; only version 1 is accepted.
    std::uint16_t schema_version = 1;
    /// Stable identity included in experiment records and operator review.
    std::string recipe_id;
    /// Physical Blue motor channel; this first recipe permits only M1.
    int motor_channel = 1;
    /// Signed normalized motor command, independently constrained by admission.
    double duty = 0.0;
    /// Maximum cumulative DRIVE duration in monotonic milliseconds.
    std::uint32_t duration_ms = 0;
    /// Independent absolute normalized-duty clamp.
    double maximum_duty = 0.0;
    /// Independent maximum duty change per second.
    double maximum_duty_slew_per_s = 0.0;
    /// Absolute measured arm-speed trip threshold in radians per second.
    double maximum_abs_arm_speed_rad_s = 0.0;
    /// Minimum same-process battery sample that permits DRIVE, in volts.
    double minimum_battery_voltage_v = 0.0;
    /// Maximum same-process battery sample that permits DRIVE, in volts.
    double maximum_battery_voltage_v = 0.0;
    /// Electrical state applied after completion, abort, or disarm.
    BridgeMode terminal_bridge_mode = BridgeMode::standby;
    /// Native-owned COAST/BRAKE measurement duration; zero means no phase.
    std::uint32_t terminal_duration_ms = 0;
    /// Minimum delay before CONFIGURE may re-arm the one-shot, in milliseconds.
    std::uint32_t cooldown_ms = 0;
};

/// Load a flat version-1 YAML recipe and enforce conservative authority bounds.
bool load_motor_characterization_recipe(
    const std::string& path, MotorCharacterizationRecipe& recipe) noexcept;

/// Independently actuated physical output disabled by heartbeat loss.
enum class IndependentDisconnectTarget : std::uint8_t {
    none = 0,
    motor_power = 1,
    driver_standby = 2,
};

/// Verified bench evidence required before connected-motor authorization.
struct ConnectedTestSafetyEvidence {
    /// Mechanism is restrained and its remaining swept volume is cleared.
    bool mechanism_restrained = false;
    /// An operator-accessible E-stop directly removes motor authority.
    bool estop_accessible = false;
    /// Installed fast fuse rating in amperes; zero means absent/unverified.
    double fuse_rating_a = 0.0;
    /// External current instrumentation is installed in the motor-power path.
    bool current_measurement_installed = false;
    /// Selected instrument range in amperes; must cover the protection limit.
    double current_measurement_range_a = 0.0;
    /// Independent heartbeat-loss circuit has passed a physical disconnect test.
    bool watchdog_disconnect_tested = false;
    /// Measured heartbeat-loss-to-disable bound in milliseconds.
    std::uint32_t watchdog_timeout_ms = 0;
    /// Physical authority removed by the independent watchdog circuit.
    IndependentDisconnectTarget watchdog_target =
        IndependentDisconnectTarget::none;
};

/// Bitwise reasons a connected test remains fail-closed and unauthorized.
enum class ConnectedTestDenial : std::uint32_t {
    none = 0,
    recipe_authority = 1U << 0U,
    mechanism = 1U << 1U,
    estop = 1U << 2U,
    fuse = 1U << 3U,
    current_measurement = 1U << 4U,
    independent_watchdog = 1U << 5U,
};

/// Combine independent denial causes without permitting one to mask another.
constexpr ConnectedTestDenial operator|(ConnectedTestDenial left,
                                        ConnectedTestDenial right) noexcept
{
    return static_cast<ConnectedTestDenial>(
        static_cast<std::uint32_t>(left) | static_cast<std::uint32_t>(right));
}

// Evaluate immutable recipe bounds and externally verified evidence. This is
// deliberately not wired to a daemon command-line flag yet: passing unit tests
// cannot substitute for supplying and recording real bench measurements.
ConnectedTestDenial evaluate_connected_test_admission(
    const MotorCharacterizationRecipe& recipe,
    const ConnectedTestSafetyEvidence& evidence) noexcept;

// Admit only the exact low-authority envelope approved for an attended bench
// exception without an independent watchdog. This does not evaluate or waive
// mechanism restraint, E-stop, fuse, or current-instrument requirements.
bool admits_attended_connected_recipe(
    const MotorCharacterizationRecipe& recipe) noexcept;

} // namespace pidpendulum
