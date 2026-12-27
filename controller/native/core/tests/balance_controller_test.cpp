#include <pidpendulum/balance_controller.hpp>

// Allocation-free native observer/LQR lifecycle, sign, and failure tests.

#include <cassert>
#include <cmath>

namespace {

using namespace pidpendulum;

/// Return the reviewed provisional 200 Hz design used by host parity tests.
ObserverLqrBalanceConfig design_config()
{
    ObserverLqrBalanceConfig config {};
    config.discrete_a = {
        1.0, 0.000861728965, 0.00491266466, -0.0000000519242029,
        0.0, 1.00225602, -0.000111331934, 0.00499985839,
        0.0, 0.342713290, 0.965268454, 0.000268222963,
        0.0, 0.899938242, -0.0442771856, 1.00069752,
    };
    config.discrete_b_voltage = {
        0.00035367, 0.00045084, 0.1406464, 0.17930174};
    config.correction_gain = {
        0.08127764388328715, -0.02927760994195392,
        -0.005666634182313662, 0.19095945066893794,
        0.6335702028934627, -0.08412855371724227,
        -0.3423006057642358, 3.683247679716992,
    };
    config.gain_voltage = {
        -6.039347530744537, 56.78385010123126,
        -3.2491305775036414, 4.470826712297429};
    return config;
}

/// Construct positions-only input to prove native feedback ignores rate fields.
EstimatedState positions_only(const double arm, const double pendulum)
{
    EstimatedState state {};
    state.validity = Validity::arm_position | Validity::pendulum_position;
    state.arm_position_rad = arm;
    state.pendulum_position_rad = pendulum;
    state.arm_velocity_rad_s = 999.0;
    state.pendulum_velocity_rad_s = -999.0;
    return state;
}

// Positive upright error must request negative voltage/duty and initialize
// velocities to zero rather than consuming the deliberately invalid fields.
void test_position_only_feedback_sign_and_initialization()
{
    ObserverLqrBalanceController controller(design_config());
    const Action action = controller.step(
        positions_only(20.0, 3.14159265358979323846 + 0.05), 0.005);
    assert(action.bridge_mode == BridgeMode::drive);
    assert(action.duty < 0.0);
    assert(action.duty >= -0.1);
    assert(controller.estimate_initialized());
    assert(controller.estimated_state()[2] == 0.0);
    assert(controller.estimated_state()[3] == 0.0);
    assert(!controller.aborted());
}

// Installed-coordinate reflection must reverse the first local correction
// without changing the measured upright-error magnitude or safety boundary.
void test_reflected_pendulum_measurement_reverses_feedback_sign()
{
    ObserverLqrBalanceConfig config = design_config();
    config.pendulum_measurement_sign = -1;
    ObserverLqrBalanceController controller(config);
    const Action action = controller.step(
        positions_only(20.0, 3.14159265358979323846 + 0.05), 0.005);
    assert(action.bridge_mode == BridgeMode::drive);
    assert(action.duty > 0.0);
    assert(controller.estimated_state()[1] < 0.0);
    assert(!controller.aborted());
}

// Invalid position state and timing must latch STANDBY; reset clears the latch
// and output history so the next valid capture begins independently.
void test_abort_and_reset_are_fail_closed()
{
    ObserverLqrBalanceController controller(design_config());
    EstimatedState invalid = positions_only(0.0, 3.14159265358979323846);
    invalid.validity = Validity::arm_position;
    assert(controller.step(invalid, 0.005).bridge_mode == BridgeMode::standby);
    assert(controller.aborted());
    assert(controller.step(positions_only(0.0, 3.14159265358979323846),
                           0.005).bridge_mode == BridgeMode::standby);
    controller.reset();
    assert(!controller.aborted());
    assert(controller.step(positions_only(0.0, 3.14159265358979323846),
                           0.005).bridge_mode == BridgeMode::drive);
    controller.reset();
    assert(controller.step(positions_only(0.0, 3.14159265358979323846),
                           0.010).bridge_mode == BridgeMode::standby);
    assert(controller.aborted());
}

// Directional compensation must be added after linear feedback while leaving
// the diagnostic LQR voltage unchanged for observer/model interpretation.
void test_directional_coulomb_voltage_compensation()
{
    ObserverLqrBalanceConfig config = design_config();
    config.maximum_duty_rate_per_s = 1'000.0;
    config.positive_coulomb_compensation_v = 0.30;
    config.negative_coulomb_compensation_v = 0.45;
    ObserverLqrBalanceController controller(config);
    const Action negative = controller.step(
        positions_only(0.0, 3.14159265358979323846 + 0.001), 0.005);
    assert(controller.requested_voltage_v() < 0.0);
    const double expected =
        (controller.requested_voltage_v() - 0.45) / config.bus_voltage_v;
    assert(std::abs(negative.duty - expected) < 1.0e-12);
    double term_sum = 0.0;
    for (const double term : controller.feedback_voltage_terms()) {
        term_sum += term;
    }
    assert(std::abs(term_sum - controller.requested_voltage_v()) < 1.0e-12);
    assert(controller.limited_linear_voltage_v() ==
           controller.requested_voltage_v());
    assert(std::abs(controller.compensation_voltage_v() + 0.45) < 1.0e-12);
}

} // namespace

/// Run every native balance-controller unit case without a test dependency.
int main()
{
    test_position_only_feedback_sign_and_initialization();
    test_reflected_pendulum_measurement_reverses_feedback_sign();
    test_abort_and_reset_are_fail_closed();
    test_directional_coulomb_voltage_compensation();
    return 0;
}
