#pragma once

// Reviewed immutable native-controller profiles.
//
// These factories deliberately keep deployment constants out of daemon call
// sites. The nominal shadow profile mirrors the versioned hybrid YAML, the
// characterized plant profile, and the generated upright design report named
// below. Any retuning must update those sources, this copy, and parity tests as
// one reviewed change; runtime code never parses simulation configuration.

#include <pidpendulum/swing_up_controller.hpp>

namespace pidpendulum {

/// Return energy-shaping values mirrored from hybrid_nominal.yaml and its plant.
inline CaptureAwareSwingUpConfig nominal_hybrid_swing_config() noexcept
{
    CaptureAwareSwingUpConfig config {};
    config.pendulum_mass_kg = 0.154;
    config.pendulum_com_m = 0.065;
    config.pendulum_inertia_kg_m2 = 0.00104715;
    config.gravity_m_s2 = 9.80665;
    config.energy_gain = 0.4;
    config.arm_position_gain = 0.0;
    config.arm_velocity_gain = 0.005;
    config.maximum_duty = 0.4;
    config.maximum_duty_rate_per_s = 10.0;
    config.startup_duty = 0.06;
    config.startup_rate_threshold_rad_s = 0.03;
    config.maximum_arm_velocity_rad_s = 15.0;
    config.maximum_pendulum_velocity_rad_s = 27.0;
    config.far_target_energy_scale = 3.0;
    config.near_target_energy_scale = 1.0;
    config.energy_transition_angle_rad = 0.5235987755982988;
    return config;
}

/// Return matrices from upright_lqr_observer_characterized_v1.json.
inline ObserverLqrBalanceConfig nominal_hybrid_balance_config() noexcept
{
    ObserverLqrBalanceConfig config {};
    config.discrete_a = {
        1.0, 0.000728347353074783, 0.004936448204681901,
        0.0000012163166825508273,
        0.0, 1.002258394395097, -0.00009479003841886301,
        0.005003767281957,
        0.0, 0.29020978230962385, 0.9746827952194604,
        0.0007283473530747829,
        0.0, 0.9018503880360549, -0.03776906210824745,
        1.002258394395097,
    };
    config.discrete_b_voltage = {
        0.00025048040736100905,
        0.0003736015216891978,
        0.09978417973765037,
        0.14886141320106372,
    };
    config.correction_gain = {
        0.08776861825661321, -0.028224260207683545,
        -0.005462760040196815, 0.19150138325206087,
        0.7495358160107337, -0.11568214831842083,
        -0.33203721966493016, 3.7065260277487035,
    };
    config.gain_voltage = {
        -6.180890284352843,
        57.441158467318004,
        -3.4989647722782324,
        4.457727769435069,
    };
    config.sample_period_s = 0.005;
    config.bus_voltage_v = 7.4;
    config.maximum_duty = 0.4;
    config.maximum_duty_rate_per_s = 20.0;
    config.exit_upright_error_rad = 0.4363323129985824;
    config.maximum_arm_velocity_rad_s = 15.0;
    config.maximum_pendulum_velocity_rad_s = 15.0;
    return config;
}

/// Return capture hysteresis mirrored from hybrid_nominal.yaml.
inline SwingUpBalanceConfig nominal_hybrid_supervisor_config() noexcept
{
    SwingUpBalanceConfig config {};
    config.capture_entry_angle_rad = 0.2617993877991494;
    config.capture_entry_pendulum_rate_rad_s = 1.0;
    config.capture_entry_arm_rate_rad_s = 5.0;
    config.capture_exit_angle_rad = 0.3490658503988659;
    config.capture_exit_pendulum_rate_rad_s = 1.5;
    config.capture_exit_arm_rate_rad_s = 7.0;
    config.capture_dwell_ticks = 3U;
    return config;
}

/// Construct the complete fixed profile used only by the sensor shadow daemon.
inline SwingUpBalanceController nominal_hybrid_shadow_controller() noexcept
{
    return SwingUpBalanceController(nominal_hybrid_swing_config(),
                                    nominal_hybrid_balance_config(),
                                    nominal_hybrid_supervisor_config());
}

/// Construct the first powered-test profile qualified in nominal simulation.
inline SwingUpBalanceController first_powered_hybrid_controller() noexcept
{
    CaptureAwareSwingUpConfig swing = nominal_hybrid_swing_config();
    // The characterized nominal simulation captures at about 6.50 s with this
    // cap and remains below the 27 rad/s boundary. Intermediate 0.25--0.35 caps
    // approach the boundary without capture and are therefore not allowlisted.
    swing.maximum_duty = 0.20;
    return SwingUpBalanceController(swing, nominal_hybrid_balance_config(),
                                    nominal_hybrid_supervisor_config());
}

} // namespace pidpendulum
