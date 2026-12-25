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

/// Select the characterized predictor without changing encoder correction.
void characterized_drive_reduces_ideal_action_prediction()
{
    NonlinearStateEstimator ideal;
    NonlinearStateEstimatorConfig config {};
    config.use_characterized_drive = true;
    NonlinearStateEstimator characterized(config);
    ideal.update(sample(1, 3933), 0.005);
    characterized.update(sample(1, 3933), 0.005);
    Action drive {};
    drive.bridge_mode = BridgeMode::drive;
    drive.duty = 0.2;
    ideal.observe_applied_action(drive);
    characterized.observe_applied_action(drive);
    const auto ideal_prediction = ideal.update(sample(2, 3933), 0.005);
    const auto characterized_prediction =
        characterized.update(sample(2, 3933), 0.005);
    assert(characterized_prediction.arm_velocity_rad_s > 0.0);
    assert(characterized_prediction.arm_velocity_rad_s <
           ideal_prediction.arm_velocity_rad_s);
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
        // Use a contradictory central-track code. Rail-band disagreement is
        // intentionally ambiguous and cannot prove prediction invalidity.
        estimator.update(sample(sequence, 3000), 0.005);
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
        estimator.update(sample(sequence, 3000), 0.005);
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

// A reversal after entering the electrical gap may make the cyclic decoder's
// selected branch differ from model prediction by one full turn. Innovation is
// physical angular error, so it must remain modulo 2*pi instead of timing out a
// still-useful prediction solely because of that representation choice.
void adjacent_cyclic_branch_uses_wrapped_innovation()
{
    NonlinearStateEstimatorConfig config {};
    config.minimum_pendulum_innovation_gate_rad = 0.30;
    NonlinearStateEstimator estimator(config);
    const std::uint16_t adc_counts[] = {
        3941, 3960, 3980, 4000, 4020, 4040, 4060, 4080, 4094, 4095,
        3325, 3451, 3402, 4, 2, 4, 0, 1, 2, 0, 4, 1, 5, 8, 12, 17,
        3266, 3301, 4094, 4095, 4062, 4082, 4094, 4090, 4084, 4069,
        4051, 4034, 4017, 3995, 3981, 3960, 3941, 3922, 3902,
    };
    std::uint64_t sequence = 1;
    for (const std::uint16_t adc : adc_counts) {
        const EstimatedState estimate = estimator.update(
            sample(sequence++, adc), 0.005);
        assert(std::abs(estimator.last_pendulum_innovation_rad()) <=
               std::acos(-1.0));
        assert(has_validity(estimate.validity, Validity::pendulum_position));
    }
    assert(estimator.pendulum_prediction_valid());
    assert(estimator.completed_pendulum_adc_wrap_count() >= 1U);
}

/// Keep ambiguous powered-run endpoint dwell out of consecutive fault counts.
void powered_gap_endpoint_dwell_preserves_prediction()
{
    NonlinearStateEstimatorConfig config {};
    NonlinearStateEstimator estimator(config);
    const std::uint16_t approach[] = {
        3761, 3774, 3787, 3800, 3817, 3834, 3876, 3886, 3906,
        3924, 3944, 3939,
    };
    std::uint64_t sequence = 1;
    for (const std::uint16_t adc : approach) {
        estimator.update(sample(sequence++, adc), 0.005);
    }
    const std::uint16_t gap_and_endpoint_dwell[] = {
        3986, 4000, 4022, 4040, 4057, 4078, 4094, 4094, 4088,
        4093, 3341, 3339, 10,   0,    0,    2,    0,    0,
        8,    15,   21,   27,   36,   38,   41,
    };
    for (const std::uint16_t adc : gap_and_endpoint_dwell) {
        const EstimatedState estimate =
            estimator.update(sample(sequence++, adc), 0.005);
        assert(estimator.pendulum_prediction_valid());
        assert(has_validity(estimate.validity, Validity::pendulum_position));
    }
    // Only the two non-endpoint floating codes may consume consecutive
    // rejection budget; sustained 0--41 rail dwell must not do so.
    assert(estimator.consecutive_pendulum_rejection_count() <= 2U);
}

} // namespace

/// Run allocation-free estimator smoke tests on every native target platform.
int main()
{
    initialization_and_action_prediction();
    characterized_drive_reduces_ideal_action_prediction();
    implausible_adc_is_rejected_without_losing_prediction();
    encoder_anchor_rejects_model_invented_arm_motion();
    upper_track_samples_restore_expired_pendulum_prediction();
    reacquisition_rejects_prediction_discontinuity();
    reacquisition_rejects_implausible_rate();
    adjacent_cyclic_branch_uses_wrapped_innovation();
    powered_gap_endpoint_dwell_preserves_prediction();
    return 0;
}
