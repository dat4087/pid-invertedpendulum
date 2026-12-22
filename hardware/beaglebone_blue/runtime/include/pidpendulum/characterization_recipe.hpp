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
    /// Signed normalized motor command in the closed interval [-0.05, 0.05].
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
    /// Minimum delay before CONFIGURE may re-arm the one-shot, in milliseconds.
    std::uint32_t cooldown_ms = 0;
};

/// Load a flat version-1 YAML recipe and enforce conservative authority bounds.
bool load_motor_characterization_recipe(
    const std::string& path, MotorCharacterizationRecipe& recipe) noexcept;

} // namespace pidpendulum
