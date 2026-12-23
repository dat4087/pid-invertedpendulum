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
    assert(has_validity(predicted.validity, Validity::pendulum_position));
}

} // namespace

/// Run allocation-free estimator smoke tests on every native target platform.
int main()
{
    initialization_and_action_prediction();
    implausible_adc_is_rejected_without_losing_prediction();
    return 0;
}
