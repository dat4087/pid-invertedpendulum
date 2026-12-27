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

/// Construct the characterized effective-drive v2 hardware candidate.
inline SwingUpBalanceController powered_hybrid_effective_v2_controller(
    const bool capture_identification = false,
    const bool capture_identification_qualification = false,
    const int capture_identification_direction = -1,
    const double capture_identification_energy_scale = 1.04) noexcept
{
    CaptureAwareSwingUpConfig swing = nominal_hybrid_swing_config();
    swing.energy_gain = 0.75;
    swing.maximum_duty = 0.40;
    swing.far_target_energy_scale = 3.0;
    // Hardware reached 28.81 rad/s with a valid coherent ADC trajectory. Keep
    // margin above that observation while retaining a finite abort boundary.
    swing.maximum_pendulum_velocity_rad_s = 35.0;
    // The 6% simulation seed did not move the physical mechanism. Detached-arm
    // trials established reliable positive breakaway at 12%; unlike 13--15%,
    // this measured threshold retains the qualified simulated trajectory.
    swing.startup_duty = 0.12;

    ObserverLqrBalanceConfig balance = nominal_hybrid_balance_config();
    // Identified from the direction-separated steady-speed/decay data. These
    // voltages compensate moving Coulomb loss, not static breakaway friction.
    balance.positive_coulomb_compensation_v = 0.298;
    balance.negative_coulomb_compensation_v = 0.452;
    balance.maximum_pendulum_velocity_rad_s = 35.0;
    // Keep the observer and position feedback in the measured coordinate. The
    // rate-aware handoff supplies the damping direction; nominal position
    // feedback must regain authority after rate crosses zero.
    // The first separated-polarity run braked -4.45 rad/s toward -2.1 rad/s,
    // then nominal position feedback reduced duty before reversal. A 15%
    // empirical rate-gain increase is the smallest replayed value that retains
    // braking authority throughout that captured local trajectory.
    balance.gain_voltage[3] *= 1.15;
    // A physical A/B run rejected the lower 0.85 steady multiplier: the
    // mechanism lost balance after 9.5 s. Retain the qualified gain throughout.
    balance.steady_pendulum_rate_gain_ratio = 1.0;
    balance.rate_gain_hold_s = 0.0;
    balance.rate_gain_transition_s = 0.0;
    balance.pendulum_measurement_sign = 1;
    // Rate-aware observer initialization recovers the latest measured handoff
    // at the original reviewed 40% authority. Retain that lower cap rather
    // than promoting authority to compensate for a false zero-rate handoff.
    balance.maximum_duty = 0.40;
    balance.maximum_duty_rate_per_s = 20.0;
    SwingUpBalanceConfig supervisor = nominal_hybrid_supervisor_config();
    // Rate-aware balance initialization removes the false zero-rate handoff
    // assumed by the earlier threshold study. The latest physical run contains
    // Voltage-normalized physical runs repeatedly failed after handoffs at
    // 4.06--4.69 rad/s, while successful entries were at or below 3.04 rad/s.
    // A 3.5 rad/s entry retains nominal timing and fixed-case acceptance while
    // rejecting those empirically unrecoverable states. Exit remains 6 rad/s.
    supervisor.capture_entry_pendulum_rate_rad_s = 3.5;
    supervisor.capture_exit_pendulum_rate_rad_s = 6.0;
    // Successful physical handoffs retained at least 71 ms before upright;
    // recent 12--39 ms handoffs all failed. Preserve 11 ms margin to the
    // smallest observed success with a symmetric directional lead-time gate.
    supervisor.capture_minimum_upright_lead_time_s = 0.060;
    // Admit the local rate brake only with at least upright-target pendulum
    // energy. This skips the measured 0.1934 J premature reversal below the
    // 0.1963 J target without weakening the narrow three-release LQR dwell.
    supervisor.capture_brake_entry_angle_rad = 0.3490658503988659;
    supervisor.capture_brake_entry_pendulum_rate_rad_s = 10.0;
    supervisor.capture_brake_entry_arm_rate_rad_s = 6.0;
    supervisor.capture_brake_exit_angle_rad = 1.3962634015954636;
    supervisor.capture_brake_exit_pendulum_rate_rad_s = 16.0;
    supervisor.capture_brake_exit_arm_rate_rad_s = 9.0;
    // Physical no-handoff runs used only 5% median/8% peak braking while the
    // 20% cap remained inactive. A conservative 50% gain increase improves the
    // fixed uncertainty suite from 5/17 to 6/17 without changing any boundary.
    supervisor.capture_brake_gain = 0.0075;
    supervisor.capture_brake_maximum_duty = 0.2;
    supervisor.capture_brake_maximum_duty_rate_per_s = 20.0;
    supervisor.capture_brake_minimum_energy_scale = 1.0;
    // Once a sufficiently energetic upright approach reaches the broad
    // capture window, stop replenishing its limit cycle and wait up to three
    // seconds for a naturally slower crossing into the narrow LQR boundary.
    supervisor.capture_coast_enabled = true;
    supervisor.capture_coast_timeout_s = 3.0;
    supervisor.capture_coast_maximum_pendulum_rate_rad_s = 35.0;
    supervisor.capture_coast_maximum_arm_rate_rad_s = 15.0;
    // Replace balance handoff with a bounded passive-coast experiment only
    // when the dedicated identification runtime explicitly requests it.
    if (capture_identification) {
        // Identification observes complete passive revolutions and must never
        // transfer to BALANCE. A deliberately unreachable dwell preserves the
        // ordinary state machine while the longer bounded coast gathers data.
        supervisor.capture_dwell_ticks = 1'000'000U;
        supervisor.capture_coast_timeout_s = 5.0;
        supervisor.capture_identification_schedule_enabled = true;
        supervisor.capture_identification_energy_tolerance = 0.03;
        supervisor.capture_identification_acquisition_timeout_s = 15.0;
        supervisor.capture_identification_qualification_only =
            capture_identification_qualification;
        supervisor.capture_identification_qualification_direction =
            capture_identification_qualification
                ? capture_identification_direction
                : 0;
        supervisor.capture_identification_qualification_energy_scale =
            capture_identification_qualification
                ? capture_identification_energy_scale
                : 0.0;
        if (capture_identification_qualification) {
            // Prior physical releases clustered at 1.019--1.049. Qualify the
            // mechanism and logging path at the demonstrated 1.04 condition
            // before attempting the more ambitious six-condition matrix.
            supervisor.capture_identification_energy_tolerance = 0.02;
        }
    }
    return SwingUpBalanceController(swing, balance, supervisor);
}

} // namespace pidpendulum
