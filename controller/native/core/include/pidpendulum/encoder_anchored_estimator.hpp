#pragma once

// Estimator composition for low-speed supervised arm-position experiments.
// Pendulum state retains the nonlinear model/measurement estimator, while arm
// feedback comes directly from E1 so modeled motor motion cannot masquerade as
// physical breakaway.

#include <pidpendulum/nonlinear_state_estimator.hpp>

#include <cmath>
#include <cstdint>

namespace pidpendulum {

/// Combine nonlinear pendulum estimation with encoder-anchored arm feedback.
class EncoderAnchoredEstimator final : public Estimator {
public:
    /// Select the measured encoder scale and arm-velocity filter cutoff.
    explicit EncoderAnchoredEstimator(
        const double counts_per_revolution = 1080.0,
        const double velocity_cutoff_hz = 8.0) noexcept
        : counts_per_revolution_(counts_per_revolution),
          velocity_cutoff_hz_(velocity_cutoff_hz)
    {
        reset();
    }

    /// Clear both nonlinear state and encoder derivative history.
    void reset() noexcept override
    {
        nonlinear_.reset();
        have_encoder_ = false;
        zero_count_ = 0;
        previous_count_ = 0;
        filtered_velocity_rad_s_ = 0.0;
    }

    /// Estimate pendulum state, then replace arm state with measured E1 data.
    EstimatedState update(const RawSample& sample,
                          const double dt_s) noexcept override
    {
        EstimatedState state = nonlinear_.update(sample, dt_s);
        if (!valid_configuration() || !std::isfinite(dt_s) || dt_s <= 0.0 ||
            !has_validity(sample.validity, Validity::arm_encoder)) {
            state.validity = Validity::none;
            state.faults = state.faults | Fault::sensor_invalid;
            return state;
        }

        const double radians_per_count =
            2.0 * std::acos(-1.0) / counts_per_revolution_;
        if (!have_encoder_) {
            // CONFIGURE occurs while the mechanism is stationary. Publishing
            // zero derivative on this first anchored sample lets the runtime
            // prime before START without accepting model-invented arm speed.
            zero_count_ = sample.arm_encoder_count;
            previous_count_ = sample.arm_encoder_count;
            have_encoder_ = true;
            state.arm_position_rad = 0.0;
            state.arm_velocity_rad_s = 0.0;
        } else {
            const std::int64_t relative =
                sample.arm_encoder_count - zero_count_;
            const std::int64_t delta =
                sample.arm_encoder_count - previous_count_;
            const double raw_velocity =
                static_cast<double>(delta) * radians_per_count / dt_s;
            const double alpha =
                1.0 - std::exp(-2.0 * std::acos(-1.0) *
                               velocity_cutoff_hz_ * dt_s);
            filtered_velocity_rad_s_ +=
                alpha * (raw_velocity - filtered_velocity_rad_s_);
            previous_count_ = sample.arm_encoder_count;
            state.arm_position_rad =
                static_cast<double>(relative) * radians_per_count;
            state.arm_velocity_rad_s = filtered_velocity_rad_s_;
        }
        state.validity = state.validity | Validity::arm_position |
                         Validity::arm_velocity;
        return state;
    }

    /// Preserve causal nonlinear pendulum prediction using applied authority.
    void observe_applied_action(const Action& action) noexcept override
    {
        nonlinear_.observe_applied_action(action);
    }

    /// Expose nonlinear pendulum diagnostics without weakening ownership.
    const NonlinearStateEstimator& nonlinear_estimator() const noexcept
    {
        return nonlinear_;
    }

private:
    /// Reject invalid calibration without division or exponential surprises.
    bool valid_configuration() const noexcept
    {
        return std::isfinite(counts_per_revolution_) &&
               counts_per_revolution_ > 0.0 &&
               std::isfinite(velocity_cutoff_hz_) &&
               velocity_cutoff_hz_ > 0.0;
    }

    NonlinearStateEstimator nonlinear_ {};
    double counts_per_revolution_ = 1080.0;
    double velocity_cutoff_hz_ = 8.0;
    bool have_encoder_ = false;
    std::int64_t zero_count_ = 0;
    std::int64_t previous_count_ = 0;
    double filtered_velocity_rad_s_ = 0.0;
};

} // namespace pidpendulum
