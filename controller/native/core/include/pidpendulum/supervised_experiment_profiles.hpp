#pragma once

// Reviewed fixed profiles for early supervised hardware authority tests.
// Keeping these values in the native core lets host tests inspect exactly the
// configuration linked into Blue executables without parsing in real time.

#include <pidpendulum/arm_position_excitation.hpp>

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

} // namespace pidpendulum
