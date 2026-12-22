#include <pidpendulum/motor_backend.hpp>
#include <pidpendulum/posix_runtime.hpp>
#include <pidpendulum/runtime.hpp>
#include <pidpendulum/scheduling.hpp>

#include <unistd.h>

#include <atomic>
#include <csignal>
#include <cstdlib>
#include <iostream>
#include <stdexcept>
#include <string>

// Open-circuit M1 oscilloscope test only. The executable deliberately has no
// encoder/ADC estimator and must never be used while a motor is connected.

namespace {

using namespace pidpendulum;

volatile std::sig_atomic_t stop_requested = 0;

/// Async-signal-safe handler; the loop performs the actual STANDBY transition.
void request_stop(int) { stop_requested = 1; }

/// Install cleanup-triggering handlers before librobotcontrol owns the bridge.
void install_signal_handlers()
{
    struct sigaction action {};
    action.sa_handler = request_stop;
    sigemptyset(&action.sa_mask);
    action.sa_flags = 0;
    if (sigaction(SIGINT, &action, nullptr) != 0 ||
        sigaction(SIGTERM, &action, nullptr) != 0) {
        throw std::runtime_error("failed to install signal handlers");
    }
}

/// Require an explicit physical-disconnection assertion and pulse direction.
double parse_direction(const int argc, char* argv[])
{
    bool confirmed = false;
    double sign = 0.0;
    for (int index = 1; index < argc; ++index) {
        const std::string argument = argv[index];
        if (argument == "--i-confirm-motor-disconnected") {
            confirmed = true;
        } else if (argument == "--direction" && index + 1 < argc) {
            const std::string direction = argv[++index];
            if (direction == "positive") {
                sign = 1.0;
            } else if (direction == "negative") {
                sign = -1.0;
            } else {
                throw std::runtime_error("direction must be positive or negative");
            }
        } else {
            throw std::runtime_error(
                "usage: pidpendulum_motor_scope_test "
                "--i-confirm-motor-disconnected "
                "--direction positive|negative");
        }
    }
    if (!confirmed || sign == 0.0) {
        throw std::runtime_error(
            "motor-disconnected confirmation and direction are required");
    }
    return sign;
}

/// Scope-only estimator that declares zero speed for an open motor connector.
class OpenCircuitEstimator final : public Estimator {
public:
    /// No history exists because this tool cannot observe mechanism motion.
    void reset() noexcept override { }

    // Synthetic zero speed is valid only because command-line confirmation
    // requires the motor to be physically absent. Motor-connected tools must
    // replace this class with measured eQEP acquisition and estimation.
    EstimatedState update(const RawSample& sample, double) noexcept override
    {
        EstimatedState state {};
        state.sequence = sample.sequence;
        state.validity = Validity::arm_velocity;
        return state;
    }
};

/// Initialize M1 safely, emit one fixed pulse, and restore STANDBY on all exits.
int run(const double direction_sign)
{
    constexpr std::int64_t period_ns = 5'000'000;
    constexpr double period_s = 0.005;
    constexpr std::uint64_t total_ticks = 40;

    LibrobotcontrolMotorApi api;
    BlueMotorBackend backend(api, 1);
    if (!backend.initialize()) {
        std::cerr << "M1 initialization or initial STANDBY failed\n";
        return EXIT_FAILURE;
    }

    OpenCircuitEstimator estimator;
    BoundedPulseController controller(BoundedPulseConfig {
        direction_sign * 0.05, 0.1, 1.0, BridgeMode::standby});
    StateSafetySupervisor safety(
        SafetyPolicy {Validity::arm_velocity, BridgeMode::standby});
    DutyOutputLimiter limiter(OutputLimits {0.05, 10.0});
    ModeManager mode;
    RuntimeEngine engine(backend, estimator, controller, safety, limiter, mode);
    if (!mode.complete_boot(true) || !engine.reset_while_disarmed()) {
        backend.shutdown();
        return EXIT_FAILURE;
    }

    std::cout << "M1_STANDBY motor_disconnected=1 pulse_duty="
              << direction_sign * 0.05
              << " pulse_ms=100 pwm_hz=25000 starting_in_s=2\n"
              << std::flush;
    usleep(2'000'000);
    if (stop_requested || !mode.arm_manual(true)) {
        mode.begin_shutdown();
        RuntimeHealth shutdown {};
        shutdown.shutdown_requested = true;
        engine.step(shutdown, period_s);
        return backend.shutdown() ? EXIT_SUCCESS : EXIT_FAILURE;
    }

    PosixMonotonicClock clock;
    AbsolutePeriodicScheduler scheduler(period_ns);
    if (!scheduler.start(clock)) {
        mode.begin_shutdown();
        RuntimeHealth shutdown {};
        shutdown.shutdown_requested = true;
        engine.step(shutdown, period_s);
        backend.shutdown();
        return EXIT_FAILURE;
    }

    bool success = true;
    std::uint64_t completed_ticks = 0;
    while (completed_ticks < total_ticks && !stop_requested) {
        const SchedulerRelease release = scheduler.wait_next(clock);
        if (release.status == ClockWaitStatus::interrupted) {
            continue;
        }
        RuntimeHealth health {};
        health.deadline_missed = release.status != ClockWaitStatus::released;
        const RuntimeStepResult result = engine.step(health, period_s);
        if (!result.primary_apply_succeeded) {
            success = false;
            break;
        }
        ++completed_ticks;
    }

    RuntimeHealth shutdown {};
    shutdown.shutdown_requested = true;
    const RuntimeStepResult cleanup = engine.step(shutdown, period_s);
    success = cleanup.primary_apply_succeeded && backend.shutdown() && success;
    std::cout << "M1_SCOPE_TEST_STOPPED drive_elapsed_ms="
              << controller.elapsed_drive_s() * 1000.0
              << " complete=" << (controller.complete() ? 1 : 0)
              << " aborted=" << (controller.aborted() ? 1 : 0)
              << " signal=" << (stop_requested ? 1 : 0) << '\n';
    return success ? EXIT_SUCCESS : EXIT_FAILURE;
}

} // namespace

/// Parse physical confirmation before any call can release motor standby.
int main(int argc, char* argv[])
{
    try {
        install_signal_handlers();
        return run(parse_direction(argc, argv));
    } catch (const std::exception& error) {
        std::cerr << "pidpendulum_motor_scope_test: " << error.what() << '\n';
        return EXIT_FAILURE;
    }
}
