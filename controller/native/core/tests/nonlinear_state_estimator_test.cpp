#include <pidpendulum/encoder_anchored_estimator.hpp>
#include <pidpendulum/nonlinear_state_estimator.hpp>

#include <cassert>
#include <cmath>

// Native lifecycle and innovation-gating smoke tests. Detailed numerical
// equivalence against the Python reference runs through the host binding.

namespace {

using namespace pidpendulum;

/// Construct one complete 200 Hz raw observation with deterministic timing.
RawSample sample(const std::uint64_t sequence, const std::uint16_t adc,
                 const std::int64_t arm_count = 0)
{
    RawSample value {};
    value.validity = Validity::arm_encoder | Validity::pendulum_adc;
    value.sequence = sequence;
    value.timestamp_ns = static_cast<std::int64_t>(sequence - 1) * 5'000'000;
    value.arm_encoder_count = arm_count;
    value.pendulum_adc_count = adc;
    return value;
}

/// Verify initialization and causal prediction from an observed DRIVE action.
void initialization_and_action_prediction()
{
    NonlinearStateEstimator estimator;
    const auto initial = estimator.update(sample(1, 3933), 0.005);
    assert(estimator.initialized());
    assert(has_validity(initial.validity, Validity::pendulum_position));
    Action drive {};
    drive.bridge_mode = BridgeMode::drive;
    drive.duty = 0.2;
    estimator.observe_applied_action(drive);
    const auto predicted = estimator.update(sample(2, 3933), 0.005);
    assert(std::isfinite(predicted.arm_velocity_rad_s));
    assert(predicted.arm_velocity_rad_s > 0.0);
}

/// Verify a gross ADC innovation is rejected while prediction stays qualified.
void implausible_adc_is_rejected_without_losing_prediction()
{
    NonlinearStateEstimator estimator;
    estimator.update(sample(1, 3933), 0.005);
    const auto predicted = estimator.update(sample(2, 1500), 0.005);
    assert(!estimator.last_pendulum_measurement_accepted());
    assert(estimator.rejected_pendulum_measurement_count() == 1);
    assert(std::abs(estimator.last_pendulum_innovation_rad()) >
           estimator.last_pendulum_innovation_gate_rad());
    assert(estimator.consecutive_pendulum_rejection_count() == 1);
    assert(has_validity(predicted.validity, Validity::pendulum_position));
}

/// Require arm feedback to follow E1 even when applied action predicts motion.
void encoder_anchor_rejects_model_invented_arm_motion()
{
    EncoderAnchoredEstimator estimator;
    const auto initial = estimator.update(sample(1, 3933, 100), 0.005);
    assert(initial.arm_position_rad == 0.0);
    assert(initial.arm_velocity_rad_s == 0.0);
    Action drive {};
    drive.bridge_mode = BridgeMode::drive;
    drive.duty = 0.2;
    estimator.observe_applied_action(drive);
    const auto stationary = estimator.update(sample(2, 3933, 100), 0.005);
    assert(stationary.arm_position_rad == 0.0);
    assert(stationary.arm_velocity_rad_s == 0.0);
    assert(has_validity(stationary.validity, Validity::pendulum_position));

    const auto moved = estimator.update(sample(3, 3933, 102), 0.005);
    assert(std::abs(moved.arm_position_rad - 4.0 * std::acos(-1.0) / 1080.0) <
           1.0e-12);
    assert(moved.arm_velocity_rad_s > 0.0);
}

/// Permit reacquisition in the empirically stable upper downward ADC region.
void upper_track_samples_restore_expired_pendulum_prediction()
{
    NonlinearStateEstimator estimator;
    estimator.update(sample(1, 2000), 0.005);
    for (std::uint64_t sequence = 2; sequence <= 21; ++sequence) {
        estimator.update(sample(sequence, 3933), 0.005);
    }
    assert(!estimator.pendulum_prediction_valid());
    EstimatedState recovered {};
    for (std::uint64_t sequence = 22; sequence <= 27; ++sequence) {
        recovered = estimator.update(sample(sequence, 2000), 0.005);
        if (sequence < 27) {
            assert(estimator.pendulum_reacquisition_progress() ==
                   sequence - 21);
        }
    }
    assert(estimator.pendulum_prediction_valid());
    assert(estimator.last_pendulum_measurement_accepted());
    assert(estimator.pendulum_reacquisition_progress() == 0);
    assert(estimator.completed_pendulum_reacquisition_count() == 1);
    assert(has_validity(recovered.validity, Validity::pendulum_position));
}

/// Refuse a coherent sequence that begins too far from propagated position.
void reacquisition_rejects_prediction_discontinuity()
{
    NonlinearStateEstimator estimator;
    estimator.update(sample(1, 2000), 0.005);
    for (std::uint64_t sequence = 2; sequence <= 27; ++sequence) {
        estimator.update(sample(sequence, 3933), 0.005);
    }
    assert(!estimator.pendulum_prediction_valid());
    assert(estimator.pendulum_reacquisition_progress() == 0);
    assert(estimator.completed_pendulum_reacquisition_count() == 0);
}

/// Refuse a continuous ADC sequence whose recovered rate exceeds its bound.
void reacquisition_rejects_implausible_rate()
{
    NonlinearStateEstimatorConfig config {};
    config.maximum_pendulum_reacquisition_rate_rad_s = 0.05;
    NonlinearStateEstimator estimator(config);
    estimator.update(sample(1, 3933), 0.005);
    for (std::uint64_t sequence = 2; sequence <= 21; ++sequence) {
        estimator.update(sample(sequence, 2000), 0.005);
    }
    for (std::uint64_t sequence = 22; sequence <= 27; ++sequence) {
        estimator.update(sample(sequence,
                                static_cast<std::uint16_t>(3933 - sequence + 22)),
                         0.005);
    }
    assert(!estimator.pendulum_prediction_valid());
    assert(estimator.pendulum_reacquisition_progress() == 1);
    assert(estimator.completed_pendulum_reacquisition_count() == 0);
}

} // namespace

/// Run allocation-free estimator smoke tests on every native target platform.
int main()
{
    initialization_and_action_prediction();
    implausible_adc_is_rejected_without_losing_prediction();
    encoder_anchor_rejects_model_invented_arm_motion();
    upper_track_samples_restore_expired_pendulum_prediction();
    reacquisition_rejects_prediction_discontinuity();
    reacquisition_rejects_implausible_rate();
    return 0;
}
