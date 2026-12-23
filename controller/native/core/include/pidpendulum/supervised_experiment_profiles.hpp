#pragma once

// Reviewed fixed profiles for early supervised hardware authority tests.
// Keeping these values in the native core lets host tests inspect exactly the
// configuration linked into Blue executables without parsing in real time.

#include <pidpendulum/arm_position_excitation.hpp>

#include <cmath>
#include <string_view>

namespace pidpendulum {

/// Return the immutable first 2-degree, 5%-duty M1 excursion profile.
inline ArmPositionExcitationConfig first_supervised_motor_excursion() noexcept
{
    ArmPositionExcitationConfig config {};
    config.excursion_rad = 0.03490658503988659;
    config.outbound_duration_s = 1.0;
    config.return_duration_s = 1.0;
    config.position_gain_duty_per_rad = 0.30;
    config.velocity_gain_duty_per_rad_s = 0.05;
    config.positive_breakaway_duty = 0.04;
    config.negative_breakaway_duty = 0.04;
    config.breakaway_activation_error_rad = 0.005;
    config.maximum_duty = 0.05;
    config.maximum_duty_rate_per_s = 0.5;
    config.maximum_position_error_rad = 0.10;
    config.maximum_arm_velocity_rad_s = 1.0;
    return config;
}

/// Return the second profile, using previously exercised breakaway authority.
inline ArmPositionExcitationConfig second_supervised_motor_excursion() noexcept
{
    auto config = first_supervised_motor_excursion();
    config.positive_breakaway_duty = 0.105;
    config.negative_breakaway_duty = 0.105;
    // Two 1080-count/revolution encoder increments prove that motion began
    // before removing the static-friction boost.
    config.breakaway_release_motion_rad = 0.011635528346628864;
    config.maximum_duty = 0.125;
    return config;
}

/// Return a profile that can reach the empirically demonstrated breakaway duty.
inline ArmPositionExcitationConfig third_supervised_motor_excursion() noexcept
{
    auto config = second_supervised_motor_excursion();
    config.positive_breakaway_duty = 0.125;
    config.negative_breakaway_duty = 0.125;
    config.maximum_duty = 0.15;
    config.maximum_duty_rate_per_s = 1.0;
    return config;
}

/// Return a profile that applies the previously exercised 15% breakaway level.
inline ArmPositionExcitationConfig fourth_supervised_motor_excursion() noexcept
{
    auto config = third_supervised_motor_excursion();
    config.positive_breakaway_duty = 0.15;
    config.negative_breakaway_duty = 0.15;
    return config;
}

/// Return a profile using previously characterized 20% attached authority.
inline ArmPositionExcitationConfig fifth_supervised_motor_excursion() noexcept
{
    auto config = fourth_supervised_motor_excursion();
    config.positive_breakaway_duty = 0.20;
    config.negative_breakaway_duty = 0.20;
    config.maximum_duty = 0.20;
    return config;
}

/// Preserve v5 authority while v6 changes only the estimator composition.
inline ArmPositionExcitationConfig sixth_supervised_motor_excursion() noexcept
{
    return fifth_supervised_motor_excursion();
}

/// Preserve v6 control authority while v7 extends returned-reference HOLD.
inline ArmPositionExcitationConfig seventh_supervised_motor_excursion() noexcept
{
    return sixth_supervised_motor_excursion();
}

/// Stop v7 after its 2 s trajectory plus 1.5 s of HOLD observation.
inline constexpr double seventh_supervised_motor_excursion_stop_s = 3.5;

/// Reduce stick-slip kicks to encoder resolution for the final servo trial.
inline ArmPositionExcitationConfig eighth_supervised_motor_excursion() noexcept
{
    auto config = seventh_supervised_motor_excursion();
    // One count releases the 20% breakaway effort. A slightly wider quiet band
    // treats the encoder's +/-one-count hold resolution as settled instead of
    // repeatedly commanding another full static-friction kick.
    config.breakaway_release_motion_rad =
        2.0 * std::acos(-1.0) / 1080.0;
    config.breakaway_activation_error_rad = 0.006;
    return config;
}

/// Excite coupled pendulum motion using the qualified v7 servo behavior.
inline ArmPositionExcitationConfig ninth_supervised_motor_excursion() noexcept
{
    auto config = seventh_supervised_motor_excursion();
    config.excursion_rad = 2.5 * std::acos(-1.0) / 180.0;
    return config;
}

/// Resolve one fixed signed target for the staged coupled-excitation sweep.
inline bool compound_excitation_profile(
    const std::string_view name, ArmPositionExcitationConfig& config,
    const char*& recipe_id) noexcept
{
    // Bind each accepted CLI spelling to fixed signed authority and evidence ID.
    struct Entry {
        std::string_view name;
        double signed_degrees;
        const char* recipe_id;
    };
    constexpr Entry entries[] = {
        {"pos2p5", 2.5, "supervised-coupled-sweep-pos2p5-v3"},
        {"neg2p5", -2.5, "supervised-coupled-sweep-neg2p5-v3"},
        {"pos3", 3.0, "supervised-coupled-sweep-pos3-v3"},
        {"neg3", -3.0, "supervised-coupled-sweep-neg3-v3"},
        {"pos4", 4.0, "supervised-coupled-sweep-pos4-v3"},
        {"neg4", -4.0, "supervised-coupled-sweep-neg4-v3"},
        {"pos5", 5.0, "supervised-coupled-sweep-pos5-v3"},
        {"neg5", -5.0, "supervised-coupled-sweep-neg5-v3"},
    };
    // A linear startup-only lookup keeps the real-time controller path unchanged.
    for (const auto& entry : entries) {
        if (entry.name == name) {
            config = seventh_supervised_motor_excursion();
            config.excursion_rad =
                entry.signed_degrees * std::acos(-1.0) / 180.0;
            // The earlier 1 rad/s characterization guard constrained normal
            // small-excursion motion. Five rad/s remains a bounded diagnostic
            // envelope while avoiding false aborts well below swing-up rates.
            config.maximum_arm_velocity_rad_s = 5.0;
            recipe_id = entry.recipe_id;
            return true;
        }
    }
    return false;
}

} // namespace pidpendulum
