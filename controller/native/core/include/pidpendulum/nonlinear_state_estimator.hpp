#pragma once

// Allocation-free nonlinear state estimator for encoder/ADC fusion.
//
// The estimator mirrors the simulation reference: RK4 prediction uses the
// characterized reduced Furuta mechanics and the exact previously applied
// bridge action; a numerical transition Jacobian propagates covariance; scalar
// Joseph-form updates correct arm and pendulum position. Pendulum measurements
// pass an innovation gate because a successful ADC read does not prove that the
// continuously rotating potentiometer wiper is on its resistive track.

#include <pidpendulum/interfaces.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>

namespace pidpendulum {

/// Fixed physical, calibration, covariance, and validity assumptions.
struct NonlinearStateEstimatorConfig {
    std::int32_t encoder_counts_per_revolution = 1080;
    std::int32_t encoder_sign = 1;
    std::int32_t adc_bits = 12;
    double pendulum_track_start_rad = 0.470054508725;
    double pendulum_electrical_span_rad = 6.062592797573;
    std::int32_t pendulum_sign = -1;

    double arm_inertia_kg_m2 = 0.001072867;
    double pendulum_mass_kg = 0.154;
    double arm_radius_m = 0.156;
    double pendulum_com_m = 0.065;
    double pendulum_pivot_inertia_kg_m2 = 0.00104715;
    double arm_viscous_friction_n_m_s = 0.002;
    double pendulum_viscous_friction_n_m_s = 0.0;
    double pendulum_coulomb_friction_n_m = 0.00044;
    double pendulum_coulomb_smoothing_rad_s = 0.01;
    double gravity_m_s2 = 9.80665;

    double resistance_ohm = 3.95;
    double torque_constant_n_m_a = 0.0107;
    double back_emf_v_s_rad = 0.0107;
    double reduction_ratio = 20.0;
    double bus_voltage_v = 7.4;
    double driver_resistance_ohm = 0.30;
    double brake_resistance_ohm = 0.30;

    // Optional effective-drive prediction. These acceleration-domain values
    // come from detached-arm encoder evidence without current measurement.
    // The reference inertia maps them into generalized torque for the coupled
    // Furuta equations; enabling this mode also suppresses the separate arm
    // viscous term because moving loss is already included below.
    bool use_characterized_drive = false;
    double effective_reference_inertia_kg_m2 = 0.001072867;
    double effective_positive_gain_rad_s2_per_v_duty = 14.115244;
    double effective_negative_gain_rad_s2_per_v_duty = 15.042724;
    double effective_drive_decay_per_s = 3.6780370;
    double effective_positive_drive_coulomb_rad_s2 = 4.2073183;
    double effective_negative_drive_coulomb_rad_s2 = 6.8048639;
    double effective_positive_coast_decay_per_s = 0.38133890;
    double effective_negative_coast_decay_per_s = 0.67698399;
    double effective_positive_coast_coulomb_rad_s2 = 8.5137948;
    double effective_negative_coast_coulomb_rad_s2 = 5.3180771;
    double effective_positive_brake_decay_per_s = 4.7564057;
    double effective_negative_brake_decay_per_s = 4.2100117;
    double effective_positive_brake_coulomb_rad_s2 = 6.8435221;
    double effective_negative_brake_coulomb_rad_s2 = 5.5397039;

    std::array<double, 4> process_covariance_diagonal {
        1e-7, 2e-6, 2e-3, 2e-2};
    std::array<double, 2> measurement_covariance_diagonal {3.4e-5,
                                                           2.2e-6};
    double maximum_pendulum_position_std_rad = 0.35;
    double pendulum_innovation_gate_std = 6.0;
    // Powered traces show coherent central-track residuals up to about 0.14 rad
    // during fast coupled motion. A 0.15 rad floor admits those corrections;
    // measured electrical-gap artifacts remain an order of magnitude larger.
    double minimum_pendulum_innovation_gate_rad = 0.15;
    // Five powered traces qualify this rate-dependent margin. The 0.40 rad cap
    // remains far below observed 1--2 rad electrical-gap artifacts.
    double pendulum_innovation_rate_gate_s = 0.015;
    double maximum_pendulum_innovation_gate_rad = 0.40;
    std::uint32_t maximum_consecutive_pendulum_rejections = 20;
    std::uint32_t pendulum_reacquisition_samples = 6;
    double maximum_pendulum_reacquisition_step_rad = 0.15;
    double maximum_pendulum_reacquisition_prediction_error_rad = 0.5;
    double maximum_pendulum_reacquisition_rate_rad_s = 15.0;
    // Empirical downward data is stable through approximately count 4035;
    // reserve only the 32-count electrical endpoint region for gap rejection.
    std::uint16_t pendulum_reacquisition_endpoint_guard_counts = 32;
    std::uint16_t pendulum_cyclic_approach_counts = 128;
    std::uint16_t pendulum_cyclic_slow_approach_counts = 32;
    std::uint16_t pendulum_cyclic_fast_delta_counts = 32;
    std::uint16_t pendulum_cyclic_endpoint_band_counts = 256;
    std::uint16_t pendulum_cyclic_reentry_samples = 3;
    std::uint16_t pendulum_cyclic_reversal_samples = 6;
    std::uint16_t pendulum_endpoint_reanchor_samples = 6;
    std::uint16_t pendulum_endpoint_reanchor_excursion_counts = 32;
};

/// Predict and correct the canonical arm/pendulum position/rate state.
class NonlinearStateEstimator final : public Estimator {
public:
    /// Construct with reviewed defaults or one explicitly supplied parameter set.
    explicit NonlinearStateEstimator(
        const NonlinearStateEstimatorConfig& config = {}) noexcept
        : config_(config), config_valid_(valid_config(config))
    {
        reset();
    }

    /// Clear state, covariance, applied action, and diagnostic counters.
    void reset() noexcept override
    {
        state_.fill(0.0);
        covariance_.fill(0.0);
        applied_action_ = Action {};
        prediction_bus_voltage_v_ = config_.bus_voltage_v;
        initialized_ = false;
        last_pendulum_measurement_accepted_ = false;
        rejected_pendulum_measurement_count_ = 0;
        consecutive_pendulum_rejection_count_ = 0;
        pendulum_prediction_valid_ = false;
        reacquisition_count_ = 0;
        completed_reacquisition_count_ = 0;
        reacquisition_elapsed_s_ = 0.0;
        endpoint_reanchor_count_ = 0;
        endpoint_reanchor_elapsed_s_ = 0.0;
        pendulum_adc_has_last_count_ = false;
        pendulum_adc_last_count_ = 0;
        pendulum_adc_direction_ = 0;
        pendulum_adc_gap_direction_ = 0;
        pendulum_adc_reentry_count_ = 0;
        pendulum_adc_central_departure_count_ = 0;
        pendulum_adc_central_has_last_count_ = false;
        pendulum_adc_gap_departed_source_ = false;
        pendulum_adc_blocked_endpoint_ = 0;
        pendulum_adc_block_origin_count_ = 0;
        pendulum_adc_turns_ = 0;
        completed_pendulum_adc_wrap_count_ = 0;
        last_pendulum_innovation_rad_ = 0.0;
        last_pendulum_innovation_gate_rad_ = 0.0;
        previous_timestamp_ns_ = 0;
        has_previous_timestamp_ = false;
    }

    /// Latch the exact post-limiter action used over the next interval.
    void observe_applied_action(const Action& action) noexcept override
    {
        if (finite_action(action)) {
            applied_action_ = action;
        } else {
            applied_action_ = Action {};
        }
    }

    /// Predict from prior action, correct plausible positions, and qualify.
    EstimatedState update(const RawSample& sample,
                          const double dt_s) noexcept override
    {
        EstimatedState output {};
        output.faults = sample.faults;
        output.sequence = sample.sequence;
        output.timestamp_ns = sample.timestamp_ns;
        last_pendulum_measurement_accepted_ = false;
        if (!config_valid_ || !std::isfinite(dt_s) || dt_s <= 0.0 ||
            sample.schema_version != contract_schema_version) {
            output.faults = output.faults | Fault::sensor_invalid;
            return output;
        }
        double elapsed_s = dt_s;
        if (has_previous_timestamp_) {
            const std::int64_t elapsed_ns =
                sample.timestamp_ns - previous_timestamp_ns_;
            if (elapsed_ns <= 0) {
                output.faults = output.faults | Fault::sensor_invalid;
                return output;
            }
            elapsed_s = static_cast<double>(elapsed_ns) * 1e-9;
        }
        previous_timestamp_ns_ = sample.timestamp_ns;
        has_previous_timestamp_ = true;
        const bool arm_valid =
            has_validity(sample.validity, Validity::arm_encoder);
        const bool pendulum_read =
            has_validity(sample.validity, Validity::pendulum_adc);
        if (has_validity(sample.validity, Validity::battery_voltage) &&
            std::isfinite(sample.battery_voltage_v) &&
            sample.battery_voltage_v > 0.0) {
            prediction_bus_voltage_v_ = sample.battery_voltage_v;
        }
        const std::uint16_t maximum_adc = static_cast<std::uint16_t>(
            (std::uint64_t {1} << config_.adc_bits) - 1U);
        const bool pendulum_at_endpoint =
            sample.pendulum_adc_count <=
                config_.pendulum_cyclic_endpoint_band_counts ||
            sample.pendulum_adc_count >=
                maximum_adc - config_.pendulum_cyclic_endpoint_band_counts;
        const double arm = decode_arm(sample.arm_encoder_count);
        double pendulum_branch = 0.0;
        const bool pendulum_cyclic_valid = pendulum_read &&
            decode_cyclic_pendulum(sample.pendulum_adc_count, pendulum_branch);
        const bool pendulum_measured = pendulum_read && pendulum_cyclic_valid;

        if (!initialized_) {
            if (!arm_valid || !pendulum_measured) {
                return output;
            }
            state_ = {arm, pendulum_branch, 0.0, 0.0};
            covariance_.fill(0.0);
            covariance_[index(0, 0)] = 3.4e-5;
            covariance_[index(1, 1)] = 2.2e-6;
            covariance_[index(2, 2)] = 0.25;
            covariance_[index(3, 3)] = 1.0;
            initialized_ = true;
            last_pendulum_measurement_accepted_ = true;
            pendulum_prediction_valid_ = true;
        } else {
            const Matrix4 transition = transition_jacobian(state_, elapsed_s);
            state_ = transition_state(state_, elapsed_s);
            covariance_ = propagated_covariance(transition, covariance_);
            for (std::size_t axis = 0; axis < 4; ++axis) {
                covariance_[index(axis, axis)] +=
                    config_.process_covariance_diagonal[axis];
            }
            if (arm_valid) {
                correct_scalar(0, arm,
                               config_.measurement_covariance_diagonal[0],
                               false);
            }
            if (pendulum_measured && pendulum_prediction_valid_) {
                const double pendulum = pendulum_branch;
                // The ADC decoder carries an explicit turn count, but a gap
                // reversal can temporarily select the adjacent equivalent
                // branch. Gate the physical angular residual modulo 2*pi so a
                // correct post-gap sample is not rejected merely for differing
                // by one revolution from model prediction. The state itself
                // remains continuous because correction adds this small error
                // to the existing unwrapped estimate.
                const double innovation = wrapped_error(pendulum, state_[1]);
                const double innovation_std = std::sqrt(std::max(
                    0.0, covariance_[index(1, 1)] +
                             config_.measurement_covariance_diagonal[1]));
                const double rate_floor = std::min(
                    config_.maximum_pendulum_innovation_gate_rad,
                    config_.minimum_pendulum_innovation_gate_rad +
                        config_.pendulum_innovation_rate_gate_s *
                            std::abs(state_[3]));
                const double gate = std::max(
                    rate_floor,
                    config_.pendulum_innovation_gate_std * innovation_std);
                last_pendulum_innovation_rad_ = innovation;
                last_pendulum_innovation_gate_rad_ = gate;
                if (std::abs(innovation) <= gate) {
                    correct_scalar(
                        1, pendulum,
                        config_.measurement_covariance_diagonal[1], true);
                    last_pendulum_measurement_accepted_ = true;
                    consecutive_pendulum_rejection_count_ = 0;
                    // A normal correction supersedes any partial sequence of
                    // central-track evidence accumulated during an earlier
                    // disagreement with the model prediction.
                    reacquisition_count_ = 0;
                    reacquisition_elapsed_s_ = 0.0;
                    reset_endpoint_reanchor();
                } else {
                    ++rejected_pendulum_measurement_count_;
                    // A rail-band code can be either real endpoint motion or
                    // the floating wiper. A consistent code remains useful,
                    // but an inconsistent one supplies no evidence that the
                    // model is wrong and therefore cannot consume the
                    // consecutive-rejection budget. Central-track conflicts
                    // retain the ordinary fail-closed behavior.
                    if (pendulum_at_endpoint &&
                        try_endpoint_reanchor(sample.pendulum_adc_count,
                                              pendulum, elapsed_s)) {
                        last_pendulum_measurement_accepted_ = true;
                    } else if (!pendulum_at_endpoint) {
                        reset_endpoint_reanchor();
                        // Coherent central-track motion can prove that the
                        // nonlinear predictor missed a physical reversal.
                        // Apply the existing bounded step/rate qualification
                        // before invalidating pendulum state, while leaving
                        // endpoint/dead-zone handling fail-closed.
                        if (try_pendulum_reacquisition(
                                sample.pendulum_adc_count, pendulum,
                                elapsed_s)) {
                            last_pendulum_measurement_accepted_ = true;
                        } else {
                            ++consecutive_pendulum_rejection_count_;
                            if (consecutive_pendulum_rejection_count_ >=
                                config_.maximum_consecutive_pendulum_rejections) {
                                pendulum_prediction_valid_ = false;
                                reacquisition_count_ = 0;
                                reacquisition_elapsed_s_ = 0.0;
                            }
                        }
                    }
                }
            } else if (pendulum_measured) {
                reset_endpoint_reanchor();
                if (try_pendulum_reacquisition(sample.pendulum_adc_count,
                                                pendulum_branch, elapsed_s)) {
                    last_pendulum_measurement_accepted_ = true;
                } else {
                    ++rejected_pendulum_measurement_count_;
                    ++consecutive_pendulum_rejection_count_;
                }
            } else {
                reset_endpoint_reanchor();
            }
        }

        if (arm_valid) {
            output.validity = output.validity | Validity::arm_position |
                              Validity::arm_velocity;
        }
        const double pendulum_std = std::sqrt(
            std::max(0.0, covariance_[index(1, 1)]));
        if (pendulum_prediction_valid_ &&
            pendulum_std <= config_.maximum_pendulum_position_std_rad) {
            output.validity = output.validity | Validity::pendulum_position |
                              Validity::pendulum_velocity;
        }
        output.arm_position_rad = state_[0];
        output.pendulum_position_rad = state_[1];
        output.arm_velocity_rad_s = state_[2];
        output.pendulum_velocity_rad_s = state_[3];
        return output;
    }

    /// Report whether one complete encoder/ADC sample established the state.
    bool initialized() const noexcept { return initialized_; }

    /// Report whether the latest ADC observation passed innovation gating.
    bool last_pendulum_measurement_accepted() const noexcept
    {
        return last_pendulum_measurement_accepted_;
    }
    /// Count pendulum observations rejected since construction or reset.
    std::uint64_t rejected_pendulum_measurement_count() const noexcept
    {
        return rejected_pendulum_measurement_count_;
    }

    /// Report consecutive unusable observations since the latest correction.
    std::uint64_t consecutive_pendulum_rejection_count() const noexcept
    {
        return consecutive_pendulum_rejection_count_;
    }

    /// Report whether model prediction is still qualified for control use.
    bool pendulum_prediction_valid() const noexcept
    {
        return pendulum_prediction_valid_;
    }
    /// Return the latest wrapped ADC-minus-prediction residual.
    double last_pendulum_innovation_rad() const noexcept
    {
        return last_pendulum_innovation_rad_;
    }
    /// Return the threshold applied to the latest innovation residual.
    double last_pendulum_innovation_gate_rad() const noexcept
    {
        return last_pendulum_innovation_gate_rad_;
    }
    /// Return consistent samples accumulated toward reacquisition.
    std::size_t pendulum_reacquisition_progress() const noexcept
    {
        return reacquisition_count_;
    }
    /// Count completed pendulum reacquisitions since reset.
    std::uint64_t completed_pendulum_reacquisition_count() const noexcept
    {
        return completed_reacquisition_count_;
    }
    /// Count ADC endpoint-to-endpoint crossings confirmed since reset.
    std::uint64_t completed_pendulum_adc_wrap_count() const noexcept
    {
        return completed_pendulum_adc_wrap_count_;
    }
    /// Expose canonical state for deterministic diagnostics and parity tests.
    const std::array<double, 4>& state() const noexcept { return state_; }

    /// Expose row-major covariance for diagnostics and parity tests.
    const std::array<double, 16>& covariance() const noexcept
    {
        return covariance_;
    }

private:
    using Vector4 = std::array<double, 4>;
    using Matrix4 = std::array<double, 16>;

    static constexpr double pi =
        3.141592653589793238462643383279502884;

    /// Convert a matrix row and column to fixed row-major storage.
    static constexpr std::size_t index(const std::size_t row,
                                       const std::size_t column) noexcept
    {
        return row * 4 + column;
    }

    /// Accept only schema-compatible actions with a physical normalized duty.
    static bool finite_action(const Action& action) noexcept
    {
        return action.schema_version == contract_schema_version &&
               std::isfinite(action.duty) && action.duty >= -1.0 &&
               action.duty <= 1.0;
    }

    /// Test a scalar used where the model requires a strict positive value.
    static bool positive(const double value) noexcept
    {
        return std::isfinite(value) && value > 0.0;
    }

    /// Test a finite scalar used for damping or friction magnitudes.
    static bool nonnegative(const double value) noexcept
    {
        return std::isfinite(value) && value >= 0.0;
    }

    /// Reject invalid calibration, plant, motor, and covariance assumptions.
    static bool valid_config(const NonlinearStateEstimatorConfig& c) noexcept
    {
        if (c.encoder_counts_per_revolution <= 0 || c.adc_bits <= 0 ||
            (c.encoder_sign != -1 && c.encoder_sign != 1) ||
            (c.pendulum_sign != -1 && c.pendulum_sign != 1) ||
            !positive(c.pendulum_electrical_span_rad) ||
            c.pendulum_electrical_span_rad >= 2.0 * pi) {
            return false;
        }
        const std::array<double, 25> positive_values {
            c.arm_inertia_kg_m2,
            c.pendulum_mass_kg,
            c.arm_radius_m,
            c.pendulum_com_m,
            c.pendulum_pivot_inertia_kg_m2,
            c.pendulum_coulomb_smoothing_rad_s,
            c.gravity_m_s2,
            c.resistance_ohm,
            c.torque_constant_n_m_a,
            c.back_emf_v_s_rad,
            c.reduction_ratio,
            c.bus_voltage_v,
            c.driver_resistance_ohm,
            c.brake_resistance_ohm,
            c.effective_reference_inertia_kg_m2,
            c.effective_positive_gain_rad_s2_per_v_duty,
            c.effective_negative_gain_rad_s2_per_v_duty,
            c.process_covariance_diagonal[0],
            c.process_covariance_diagonal[1],
            c.process_covariance_diagonal[2],
            c.process_covariance_diagonal[3],
            c.measurement_covariance_diagonal[0],
            c.measurement_covariance_diagonal[1],
            c.maximum_pendulum_position_std_rad,
            c.pendulum_innovation_gate_std};
        for (const double value : positive_values) {
            if (!positive(value)) {
                return false;
            }
        }
        const std::array<double, 9> effective_losses {
            c.effective_drive_decay_per_s,
            c.effective_positive_drive_coulomb_rad_s2,
            c.effective_negative_drive_coulomb_rad_s2,
            c.effective_positive_coast_decay_per_s,
            c.effective_negative_coast_decay_per_s,
            c.effective_positive_coast_coulomb_rad_s2,
            c.effective_negative_coast_coulomb_rad_s2,
            c.effective_positive_brake_decay_per_s,
            c.effective_negative_brake_decay_per_s};
        for (const double value : effective_losses) {
            if (!nonnegative(value)) {
                return false;
            }
        }
        if (!nonnegative(c.effective_positive_brake_coulomb_rad_s2) ||
            !nonnegative(c.effective_negative_brake_coulomb_rad_s2)) {
            return false;
        }
        const std::uint64_t maximum_adc =
            (std::uint64_t {1} << c.adc_bits) - 1U;
        return positive(c.minimum_pendulum_innovation_gate_rad) &&
               nonnegative(c.pendulum_innovation_rate_gate_s) &&
               positive(c.maximum_pendulum_innovation_gate_rad) &&
               c.maximum_pendulum_innovation_gate_rad >=
                   c.minimum_pendulum_innovation_gate_rad &&
               c.maximum_consecutive_pendulum_rejections > 0U &&
               c.pendulum_reacquisition_samples >= 2U &&
               c.pendulum_reacquisition_samples <= 6U &&
               positive(c.maximum_pendulum_reacquisition_step_rad) &&
               positive(c.maximum_pendulum_reacquisition_prediction_error_rad) &&
               positive(c.maximum_pendulum_reacquisition_rate_rad_s) &&
               c.pendulum_reacquisition_endpoint_guard_counts < maximum_adc / 2U &&
               c.pendulum_cyclic_endpoint_band_counts > 0U &&
               c.pendulum_cyclic_endpoint_band_counts < maximum_adc / 2U &&
               c.pendulum_cyclic_approach_counts > 0U &&
               c.pendulum_cyclic_approach_counts <=
                   c.pendulum_cyclic_endpoint_band_counts &&
               c.pendulum_cyclic_slow_approach_counts > 0U &&
               c.pendulum_cyclic_slow_approach_counts <=
                   c.pendulum_cyclic_approach_counts &&
               c.pendulum_cyclic_fast_delta_counts >= 2U &&
               c.pendulum_cyclic_reentry_samples >= 2U &&
               c.pendulum_cyclic_reversal_samples >=
                   c.pendulum_cyclic_reentry_samples &&
               c.pendulum_endpoint_reanchor_samples >= 2U &&
               c.pendulum_endpoint_reanchor_samples <= 6U &&
               c.pendulum_endpoint_reanchor_excursion_counts > 0U &&
               c.pendulum_endpoint_reanchor_excursion_counts <=
                   c.pendulum_cyclic_endpoint_band_counts &&
               nonnegative(c.arm_viscous_friction_n_m_s) &&
               nonnegative(c.pendulum_viscous_friction_n_m_s) &&
               nonnegative(c.pendulum_coulomb_friction_n_m);
    }

    /// Convert signed encoder counts to the continuous arm coordinate.
    double decode_arm(const std::int64_t count) const noexcept
    {
        return static_cast<double>(config_.encoder_sign) *
               static_cast<double>(count) * 2.0 * pi /
               static_cast<double>(config_.encoder_counts_per_revolution);
    }

    /// Convert one ADC code to the principal pendulum electrical-track branch.
    double decode_pendulum(const std::uint16_t count) const noexcept
    {
        const auto maximum =
            static_cast<double>((std::uint64_t {1} << config_.adc_bits) - 1U);
        const double fraction = static_cast<double>(count) / maximum;
        return static_cast<double>(config_.pendulum_sign) *
               (config_.pendulum_track_start_rad +
                fraction * config_.pendulum_electrical_span_rad);
    }

    /// Reject electrical-gap artifacts and attach an explicit revolution count.
    bool decode_cyclic_pendulum(const std::uint16_t count,
                                double& position) noexcept
    {
        const std::int32_t maximum =
            static_cast<std::int32_t>((std::uint64_t {1} << config_.adc_bits) - 1U);
        const std::int32_t band = config_.pendulum_cyclic_endpoint_band_counts;
        const bool low = count <= band;
        const bool high = count >= maximum - band;
        if (!pendulum_adc_has_last_count_) {
            pendulum_adc_blocked_endpoint_ = high ? 1 : (low ? -1 : 0);
            pendulum_adc_block_origin_count_ = count;
        }
        if (pendulum_adc_gap_direction_ != 0) {
            const bool destination = pendulum_adc_gap_direction_ > 0 ? high : low;
            const bool source = pendulum_adc_gap_direction_ > 0 ? low : high;
            if (source && !pendulum_adc_gap_departed_source_) {
                pendulum_adc_last_count_ = count;
                pendulum_adc_has_last_count_ = true;
                position = decode_pendulum(count) +
                           static_cast<double>(pendulum_adc_turns_) * 2.0 * pi;
                return true;
            }
            if (!source) {
                pendulum_adc_gap_departed_source_ = true;
            }
            // A real electrical crossing reaches the opposite rail within a
            // few releases. Sustained central-track samples instead prove that
            // a rail artifact started a false candidate and the wiper turned
            // back without crossing. Cancel after the same six-sample dwell
            // used for a source-rail reversal, retaining the current turn.
            if (!source && !destination &&
                pendulum_adc_gap_departed_source_) {
                const std::int32_t central_delta =
                    static_cast<std::int32_t>(count) -
                    static_cast<std::int32_t>(
                        pendulum_adc_central_last_count_);
                const bool coherent =
                    pendulum_adc_central_has_last_count_ &&
                    std::abs(central_delta) >= 2 &&
                    std::abs(central_delta) <= 128 &&
                    central_delta * pendulum_adc_gap_direction_ > 0;
                pendulum_adc_central_departure_count_ = coherent
                    ? pendulum_adc_central_departure_count_ + 1U
                    : 1U;
                pendulum_adc_central_last_count_ = count;
                pendulum_adc_central_has_last_count_ = true;
                if (pendulum_adc_central_departure_count_ <
                    config_.pendulum_cyclic_reversal_samples) {
                    return false;
                }
                pendulum_adc_gap_direction_ = 0;
                pendulum_adc_reentry_count_ = 0;
                pendulum_adc_central_departure_count_ = 0;
                pendulum_adc_central_has_last_count_ = false;
                pendulum_adc_gap_departed_source_ = false;
                pendulum_adc_direction_ = 0;
                pendulum_adc_blocked_endpoint_ = 0;
            } else {
                pendulum_adc_central_departure_count_ = 0;
                pendulum_adc_central_has_last_count_ = false;
            }
            if (pendulum_adc_gap_direction_ != 0) {
            pendulum_adc_reentry_count_ =
                destination || (source && pendulum_adc_gap_departed_source_)
                    ? pendulum_adc_reentry_count_ + 1U : 0U;
            const std::uint16_t required_samples = source
                ? config_.pendulum_cyclic_reversal_samples
                : config_.pendulum_cyclic_reentry_samples;
            if (pendulum_adc_reentry_count_ < required_samples) {
                return false;
            }
            if (source) {
                pendulum_adc_gap_direction_ = 0;
                pendulum_adc_reentry_count_ = 0;
                pendulum_adc_gap_departed_source_ = false;
                pendulum_adc_direction_ = 0;
                pendulum_adc_blocked_endpoint_ = low ? -2 : 2;
                pendulum_adc_block_origin_count_ = count;
            } else {
                pendulum_adc_turns_ += pendulum_adc_gap_direction_;
                ++completed_pendulum_adc_wrap_count_;
                pendulum_adc_gap_direction_ = 0;
                pendulum_adc_reentry_count_ = 0;
                pendulum_adc_gap_departed_source_ = false;
                pendulum_adc_direction_ = 0;
                pendulum_adc_blocked_endpoint_ = high ? 2 : -2;
                pendulum_adc_block_origin_count_ = count;
            }
            }
        } else if (pendulum_adc_has_last_count_) {
            const std::int32_t delta = static_cast<std::int32_t>(count) -
                                       static_cast<std::int32_t>(pendulum_adc_last_count_);
            if (std::abs(delta) >= 2 && std::abs(delta) <= 128) {
                pendulum_adc_direction_ = delta > 0 ? 1 : -1;
            }
            const std::int32_t approach =
                std::abs(delta) >= config_.pendulum_cyclic_fast_delta_counts
                    ? config_.pendulum_cyclic_approach_counts
                    : config_.pendulum_cyclic_slow_approach_counts;
            const bool low_approach = count <= approach;
            const bool high_approach = count >= maximum - approach;
            if (pendulum_adc_blocked_endpoint_ == 2 &&
                count < maximum - band / 2) {
                pendulum_adc_blocked_endpoint_ = 0;
            } else if (pendulum_adc_blocked_endpoint_ == -2 &&
                       count > band / 2) {
                pendulum_adc_blocked_endpoint_ = 0;
            } else if (pendulum_adc_blocked_endpoint_ == 1 &&
                count < maximum - 2 * band) {
                pendulum_adc_blocked_endpoint_ = 0;
            } else if (pendulum_adc_blocked_endpoint_ == -1 && count > 2 * band) {
                pendulum_adc_blocked_endpoint_ = 0;
            }
            const std::int32_t directed_excursion =
                static_cast<std::int32_t>(count) -
                static_cast<std::int32_t>(pendulum_adc_block_origin_count_);
            if ((pendulum_adc_blocked_endpoint_ > 0 &&
                 pendulum_adc_direction_ > 0 && directed_excursion >= 64) ||
                (pendulum_adc_blocked_endpoint_ < 0 &&
                 pendulum_adc_direction_ < 0 && directed_excursion <= -64)) {
                pendulum_adc_blocked_endpoint_ = 0;
            }
            if (low_approach && pendulum_adc_direction_ < 0 &&
                pendulum_adc_blocked_endpoint_ >= 0) {
                pendulum_adc_gap_direction_ = 1;
                pendulum_adc_reentry_count_ = 0;
                pendulum_adc_central_departure_count_ = 0;
                pendulum_adc_central_has_last_count_ = false;
                pendulum_adc_gap_departed_source_ = false;
                return false;
            }
            if (high_approach && pendulum_adc_direction_ > 0 &&
                pendulum_adc_blocked_endpoint_ <= 0) {
                pendulum_adc_gap_direction_ = -1;
                pendulum_adc_reentry_count_ = 0;
                pendulum_adc_central_departure_count_ = 0;
                pendulum_adc_central_has_last_count_ = false;
                pendulum_adc_gap_departed_source_ = false;
                return false;
            }
        }
        pendulum_adc_last_count_ = count;
        pendulum_adc_has_last_count_ = true;
        position = decode_pendulum(count) +
                   static_cast<double>(pendulum_adc_turns_) * 2.0 * pi;
        return true;
    }

    /// Return the shortest angular difference from reference to value.
    static double wrapped_error(const double value,
                                const double reference) noexcept
    {
        return std::atan2(std::sin(value - reference),
                          std::cos(value - reference));
    }

    /// Reset the short coherent endpoint-motion candidate window.
    void reset_endpoint_reanchor() noexcept
    {
        endpoint_reanchor_count_ = 0U;
        endpoint_reanchor_elapsed_s_ = 0.0;
    }

    /// Reanchor position/rate after coherent motion away from one ADC rail.
    bool try_endpoint_reanchor(const std::uint16_t adc_count,
                               const double branch,
                               const double dt_s) noexcept
    {
        const std::uint16_t maximum = static_cast<std::uint16_t>(
            (std::uint64_t {1} << config_.adc_bits) - 1U);
        const std::uint16_t band =
            config_.pendulum_cyclic_endpoint_band_counts;
        const bool endpoint = adc_count <= band || adc_count >= maximum - band;
        if (!endpoint) {
            reset_endpoint_reanchor();
            return false;
        }
        // Attach the electrical branch to the nearest representation of the
        // continuous predicted state before computing motion across samples.
        const double position =
            state_[1] + wrapped_error(branch, state_[1]);
        if (std::abs(position - state_[1]) >
            config_.maximum_pendulum_reacquisition_prediction_error_rad) {
            reset_endpoint_reanchor();
            return false;
        }
        if (endpoint_reanchor_count_ > 0U &&
            std::abs(position -
                     endpoint_reanchor_positions_[endpoint_reanchor_count_ - 1U]) >
                config_.maximum_pendulum_reacquisition_step_rad) {
            reset_endpoint_reanchor();
        }
        if (endpoint_reanchor_count_ > 0U) {
            endpoint_reanchor_elapsed_s_ += dt_s;
        }
        endpoint_reanchor_positions_[endpoint_reanchor_count_] = position;
        endpoint_reanchor_counts_[endpoint_reanchor_count_] = adc_count;
        ++endpoint_reanchor_count_;
        if (endpoint_reanchor_count_ <
            config_.pendulum_endpoint_reanchor_samples) {
            return false;
        }
        const std::int32_t count_excursion =
            static_cast<std::int32_t>(adc_count) -
            static_cast<std::int32_t>(endpoint_reanchor_counts_[0]);
        const bool departed_high =
            endpoint_reanchor_counts_[0] >= maximum - band &&
            count_excursion <= -static_cast<std::int32_t>(
                config_.pendulum_endpoint_reanchor_excursion_counts);
        const bool departed_low = endpoint_reanchor_counts_[0] <= band &&
            count_excursion >= static_cast<std::int32_t>(
                config_.pendulum_endpoint_reanchor_excursion_counts);
        const double recovered_rate =
            (position - endpoint_reanchor_positions_[0]) /
            endpoint_reanchor_elapsed_s_;
        if ((!departed_high && !departed_low) ||
            std::abs(recovered_rate) >
                config_.maximum_pendulum_reacquisition_rate_rad_s) {
            // Slide the window forward. Stationary rail noise can never meet
            // the directed excursion requirement, while real track departure
            // gets another bounded opportunity on the next samples.
            endpoint_reanchor_positions_[0] = position;
            endpoint_reanchor_counts_[0] = adc_count;
            endpoint_reanchor_count_ = 1U;
            endpoint_reanchor_elapsed_s_ = 0.0;
            return false;
        }
        state_[1] = position;
        state_[3] = recovered_rate;
        for (const std::size_t axis : {std::size_t {1}, std::size_t {3}}) {
            for (std::size_t other = 0; other < 4; ++other) {
                covariance_[index(axis, other)] = 0.0;
                covariance_[index(other, axis)] = 0.0;
            }
        }
        covariance_[index(1, 1)] =
            config_.measurement_covariance_diagonal[1];
        covariance_[index(3, 3)] = 1.0;
        consecutive_pendulum_rejection_count_ = 0;
        ++completed_reacquisition_count_;
        reset_endpoint_reanchor();
        return true;
    }

    /// Reinitialize pendulum state from a bounded non-rail measurement sequence.
    bool try_pendulum_reacquisition(const std::uint16_t adc_count,
                                    const double branch,
                                    const double dt_s) noexcept
    {
        const std::uint64_t maximum_adc =
            (std::uint64_t {1} << config_.adc_bits) - 1U;
        const std::uint64_t guard =
            config_.pendulum_reacquisition_endpoint_guard_counts;
        if (adc_count <= guard || adc_count >= maximum_adc - guard) {
            reacquisition_count_ = 0;
            reacquisition_elapsed_s_ = 0.0;
            return false;
        }
        const double position = branch;
        if (reacquisition_count_ == 0U &&
            completed_pendulum_adc_wrap_count_ == 0U &&
            std::abs(position - state_[1]) >
                config_.maximum_pendulum_reacquisition_prediction_error_rad) {
            reacquisition_elapsed_s_ = 0.0;
            return false;
        }
        if (reacquisition_count_ > 0U &&
            std::abs(position -
                     reacquisition_positions_[reacquisition_count_ - 1U]) >
                config_.maximum_pendulum_reacquisition_step_rad) {
            reacquisition_positions_[0] = position;
            reacquisition_count_ = 1U;
            reacquisition_elapsed_s_ = 0.0;
            return false;
        }
        if (reacquisition_count_ > 0U) {
            reacquisition_elapsed_s_ += dt_s;
        }
        reacquisition_positions_[reacquisition_count_++] = position;
        if (reacquisition_count_ < config_.pendulum_reacquisition_samples) {
            return false;
        }
        const double recovered_rate =
            (position - reacquisition_positions_[0]) / reacquisition_elapsed_s_;
        if (std::abs(recovered_rate) >
            config_.maximum_pendulum_reacquisition_rate_rad_s) {
            // Retain the newest plausible position as a fresh continuity
            // window instead of accepting an impossible recovered velocity.
            reacquisition_positions_[0] = position;
            reacquisition_count_ = 1U;
            reacquisition_elapsed_s_ = 0.0;
            return false;
        }
        state_[1] = position;
        state_[3] = recovered_rate;
        for (const std::size_t axis : {std::size_t {1}, std::size_t {3}}) {
            for (std::size_t other = 0; other < 4; ++other) {
                covariance_[index(axis, other)] = 0.0;
                covariance_[index(other, axis)] = 0.0;
            }
        }
        covariance_[index(1, 1)] =
            config_.measurement_covariance_diagonal[1];
        covariance_[index(3, 3)] = 1.0;
        pendulum_prediction_valid_ = true;
        ++completed_reacquisition_count_;
        consecutive_pendulum_rejection_count_ = 0;
        reacquisition_count_ = 0;
        reacquisition_elapsed_s_ = 0.0;
        return true;
    }

    /// Evaluate quasi-static output torque from the last established action.
    double motor_torque(const double arm_velocity) const noexcept
    {
        if (config_.use_characterized_drive) {
            return characterized_motor_torque(arm_velocity);
        }
        const double back_emf = config_.back_emf_v_s_rad *
                                config_.reduction_ratio * arm_velocity;
        double current = 0.0;
        if (applied_action_.bridge_mode == BridgeMode::drive) {
            current = (applied_action_.duty * prediction_bus_voltage_v_ - back_emf) /
                      (config_.resistance_ohm +
                       config_.driver_resistance_ohm);
        } else if (applied_action_.bridge_mode == BridgeMode::brake) {
            current = -back_emf /
                      (config_.resistance_ohm + config_.brake_resistance_ohm);
        }
        return config_.reduction_ratio * config_.torque_constant_n_m_a *
               current;
    }

    /// Map characterized detached-arm acceleration into generalized torque.
    double characterized_motor_torque(const double arm_velocity) const noexcept
    {
        const double velocity_direction =
            arm_velocity > 0.0 ? 1.0 : (arm_velocity < 0.0 ? -1.0 : 0.0);
        double acceleration = 0.0;
        if (applied_action_.bridge_mode == BridgeMode::drive) {
            const double command_direction = applied_action_.duty > 0.0
                ? 1.0
                : (applied_action_.duty < 0.0 ? -1.0 : 0.0);
            const double motion_direction = velocity_direction != 0.0
                ? velocity_direction
                : command_direction;
            const double gain = applied_action_.duty >= 0.0
                ? config_.effective_positive_gain_rad_s2_per_v_duty
                : config_.effective_negative_gain_rad_s2_per_v_duty;
            const double coulomb = motion_direction >= 0.0
                ? config_.effective_positive_drive_coulomb_rad_s2
                : config_.effective_negative_drive_coulomb_rad_s2;
            acceleration = gain * applied_action_.duty * prediction_bus_voltage_v_ -
                config_.effective_drive_decay_per_s * arm_velocity -
                coulomb * motion_direction;
            if (velocity_direction == 0.0 &&
                acceleration * command_direction <= 0.0) {
                acceleration = 0.0;
            }
        } else if (velocity_direction != 0.0) {
            const bool positive_velocity = velocity_direction > 0.0;
            const bool braking =
                applied_action_.bridge_mode == BridgeMode::brake;
            const double decay = braking
                ? (positive_velocity
                       ? config_.effective_positive_brake_decay_per_s
                       : config_.effective_negative_brake_decay_per_s)
                : (positive_velocity
                       ? config_.effective_positive_coast_decay_per_s
                       : config_.effective_negative_coast_decay_per_s);
            const double coulomb = braking
                ? (positive_velocity
                       ? config_.effective_positive_brake_coulomb_rad_s2
                       : config_.effective_negative_brake_coulomb_rad_s2)
                : (positive_velocity
                       ? config_.effective_positive_coast_coulomb_rad_s2
                       : config_.effective_negative_coast_coulomb_rad_s2);
            acceleration =
                -decay * arm_velocity - coulomb * velocity_direction;
        }
        return config_.effective_reference_inertia_kg_m2 * acceleration;
    }

    /// Evaluate the characterized nonlinear four-state Furuta derivative.
    Vector4 derivative(const Vector4& state) const noexcept
    {
        const double alpha = state[1];
        const double theta_dot = state[2];
        const double alpha_dot = state[3];
        const double sine = std::sin(alpha);
        const double cosine = std::cos(alpha);
        const double sine_double = std::sin(2.0 * alpha);
        const double a = config_.arm_inertia_kg_m2 +
                         config_.pendulum_mass_kg *
                             config_.arm_radius_m * config_.arm_radius_m;
        const double b = config_.pendulum_pivot_inertia_kg_m2;
        const double c = config_.pendulum_mass_kg * config_.arm_radius_m *
                         config_.pendulum_com_m;
        const double d = config_.pendulum_mass_kg * config_.gravity_m_s2 *
                         config_.pendulum_com_m;
        const double m00 = a + b * sine * sine;
        const double m01 = c * cosine;
        const double base_rhs =
            -b * sine_double * theta_dot * alpha_dot +
            c * sine * alpha_dot * alpha_dot -
            (config_.use_characterized_drive
                 ? 0.0
                 : config_.arm_viscous_friction_n_m_s * theta_dot) +
            motor_torque(theta_dot);
        const double pendulum_rhs =
            0.5 * b * sine_double * theta_dot * theta_dot - d * sine -
            config_.pendulum_viscous_friction_n_m_s * alpha_dot -
            config_.pendulum_coulomb_friction_n_m *
                std::tanh(alpha_dot /
                          config_.pendulum_coulomb_smoothing_rad_s);
        const double determinant = m00 * b - m01 * m01;
        if (!positive(determinant)) {
            return {0.0, 0.0, 0.0, 0.0};
        }
        const double theta_ddot =
            (b * base_rhs - m01 * pendulum_rhs) / determinant;
        const double alpha_ddot =
            (m00 * pendulum_rhs - m01 * base_rhs) / determinant;
        return {theta_dot, alpha_dot, theta_ddot, alpha_ddot};
    }

    /// Form one RK4 intermediate state without allocating temporary storage.
    static Vector4 add_scaled(const Vector4& state, const Vector4& delta,
                              const double scale) noexcept
    {
        Vector4 result {};
        for (std::size_t axis = 0; axis < 4; ++axis) {
            result[axis] = state[axis] + scale * delta[axis];
        }
        return result;
    }

    /// Advance the nonlinear state by one interval using fourth-order RK.
    Vector4 transition_state(const Vector4& state,
                             const double dt_s) const noexcept
    {
        const Vector4 k1 = derivative(state);
        const Vector4 k2 = derivative(add_scaled(state, k1, 0.5 * dt_s));
        const Vector4 k3 = derivative(add_scaled(state, k2, 0.5 * dt_s));
        const Vector4 k4 = derivative(add_scaled(state, k3, dt_s));
        Vector4 result {};
        for (std::size_t axis = 0; axis < 4; ++axis) {
            result[axis] = state[axis] +
                           dt_s * (k1[axis] + 2.0 * k2[axis] +
                                   2.0 * k3[axis] + k4[axis]) /
                               6.0;
        }
        return result;
    }

    /// Numerically linearize the discrete transition using central differences.
    Matrix4 transition_jacobian(const Vector4& state,
                                const double dt_s) const noexcept
    {
        const Vector4 perturbations {1e-6, 1e-6, 1e-5, 1e-5};
        Matrix4 result {};
        for (std::size_t column = 0; column < 4; ++column) {
            Vector4 positive_state = state;
            Vector4 negative_state = state;
            positive_state[column] += perturbations[column];
            negative_state[column] -= perturbations[column];
            const Vector4 positive_value =
                transition_state(positive_state, dt_s);
            const Vector4 negative_value =
                transition_state(negative_state, dt_s);
            for (std::size_t row = 0; row < 4; ++row) {
                result[index(row, column)] =
                    (positive_value[row] - negative_value[row]) /
                    (2.0 * perturbations[column]);
            }
        }
        return result;
    }

    /// Compute transition times covariance times transition transpose.
    static Matrix4 propagated_covariance(const Matrix4& transition,
                                         const Matrix4& covariance) noexcept
    {
        Matrix4 intermediate {};
        Matrix4 result {};
        for (std::size_t row = 0; row < 4; ++row) {
            for (std::size_t column = 0; column < 4; ++column) {
                for (std::size_t inner = 0; inner < 4; ++inner) {
                    intermediate[index(row, column)] +=
                        transition[index(row, inner)] *
                        covariance[index(inner, column)];
                }
            }
        }
        for (std::size_t row = 0; row < 4; ++row) {
            for (std::size_t column = 0; column < 4; ++column) {
                for (std::size_t inner = 0; inner < 4; ++inner) {
                    result[index(row, column)] +=
                        intermediate[index(row, inner)] *
                        transition[index(column, inner)];
                }
            }
        }
        return result;
    }

    /// Apply one scalar Joseph-form correction to state and covariance.
    void correct_scalar(const std::size_t axis, const double measurement,
                        const double variance, const bool angular) noexcept
    {
        double innovation = measurement - state_[axis];
        if (angular) {
            innovation = wrapped_error(measurement, state_[axis]);
        }
        const double innovation_variance =
            covariance_[index(axis, axis)] + variance;
        if (!positive(innovation_variance)) {
            return;
        }
        Vector4 gain {};
        for (std::size_t row = 0; row < 4; ++row) {
            gain[row] =
                covariance_[index(row, axis)] / innovation_variance;
            state_[row] += gain[row] * innovation;
        }
        Matrix4 residual {};
        for (std::size_t row = 0; row < 4; ++row) {
            for (std::size_t column = 0; column < 4; ++column) {
                residual[index(row, column)] =
                    (row == column ? 1.0 : 0.0) -
                    gain[row] * (column == axis ? 1.0 : 0.0);
            }
        }
        covariance_ = propagated_covariance(residual, covariance_);
        for (std::size_t row = 0; row < 4; ++row) {
            for (std::size_t column = 0; column < 4; ++column) {
                covariance_[index(row, column)] +=
                    gain[row] * gain[column] * variance;
            }
        }
    }

    NonlinearStateEstimatorConfig config_ {};
    bool config_valid_ = false;
    Vector4 state_ {};
    Matrix4 covariance_ {};
    Action applied_action_ {};
    double prediction_bus_voltage_v_ = 0.0;
    bool initialized_ = false;
    bool last_pendulum_measurement_accepted_ = false;
    std::uint64_t rejected_pendulum_measurement_count_ = 0;
    std::uint64_t consecutive_pendulum_rejection_count_ = 0;
    bool pendulum_prediction_valid_ = false;
    std::array<double, 6> reacquisition_positions_ {};
    std::size_t reacquisition_count_ = 0;
    std::uint64_t completed_reacquisition_count_ = 0;
    double reacquisition_elapsed_s_ = 0.0;
    std::array<double, 6> endpoint_reanchor_positions_ {};
    std::array<std::uint16_t, 6> endpoint_reanchor_counts_ {};
    std::size_t endpoint_reanchor_count_ = 0;
    double endpoint_reanchor_elapsed_s_ = 0.0;
    double last_pendulum_innovation_rad_ = 0.0;
    double last_pendulum_innovation_gate_rad_ = 0.0;
    std::int64_t previous_timestamp_ns_ = 0;
    bool has_previous_timestamp_ = false;
    bool pendulum_adc_has_last_count_ = false;
    std::uint16_t pendulum_adc_last_count_ = 0;
    std::int32_t pendulum_adc_direction_ = 0;
    std::int32_t pendulum_adc_gap_direction_ = 0;
    std::uint16_t pendulum_adc_reentry_count_ = 0;
    std::uint16_t pendulum_adc_central_departure_count_ = 0;
    std::uint16_t pendulum_adc_central_last_count_ = 0;
    bool pendulum_adc_central_has_last_count_ = false;
    bool pendulum_adc_gap_departed_source_ = false;
    std::int32_t pendulum_adc_blocked_endpoint_ = 0;
    std::uint16_t pendulum_adc_block_origin_count_ = 0;
    std::int64_t pendulum_adc_turns_ = 0;
    std::uint64_t completed_pendulum_adc_wrap_count_ = 0;
};

} // namespace pidpendulum
