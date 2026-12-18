#include <pidpendulum/posix_runtime.hpp>
#include <pidpendulum/runtime.hpp>
#include <pidpendulum/runtime_engine.hpp>
#include <pidpendulum/scheduling.hpp>
#include <pidpendulum/supervision.hpp>
#include <pidpendulum/supervisor_ipc.hpp>

// Bounded no-I/O daemon skeleton for exercising production scheduling,
// lifecycle, lease, telemetry, signal cleanup, and ownership on the Blue.
// This executable never initializes librobotcontrol and cannot drive a motor.

#include <csignal>
#include <atomic>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <thread>

namespace {

using namespace pidpendulum;

constexpr std::int64_t control_period_ns = 5'000'000;
constexpr std::int64_t lease_duration_ns = 500'000'000;
constexpr double control_period_s = 0.005;
volatile std::sig_atomic_t stop_requested = 0;

/// Async-signal-safe handler that only publishes a stop flag.
void request_stop(int)
{
    stop_requested = 1;
}

/// Install termination handlers before lifecycle authority can be granted.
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

/// Startup-only command-line values for a bounded diagnostic run.
struct Options {
    std::uint64_t ticks = 0;
    std::string lock_path = "/tmp/pidpendulum-runtime.lock";
    std::string socket_path = "/tmp/pidpendulum-runtime.sock";
    std::int64_t deadline_tolerance_ns = 100'000'000;
};

/// Parse bounded options before locking memory or granting runtime authority.
Options parse_options(const int argc, char* argv[])
{
    Options options;
    for (int index = 1; index < argc; ++index) {
        const std::string argument = argv[index];
        if (argument == "--ticks" && index + 1 < argc) {
            options.ticks = std::stoull(argv[++index]);
        } else if (argument == "--lock" && index + 1 < argc) {
            options.lock_path = argv[++index];
        } else if (argument == "--socket" && index + 1 < argc) {
            options.socket_path = argv[++index];
        } else if (argument == "--deadline-tolerance-ms" && index + 1 < argc) {
            const auto milliseconds = std::stoll(argv[++index]);
            if (milliseconds < 0 || milliseconds > 60'000) {
                throw std::runtime_error("deadline tolerance is out of range");
            }
            options.deadline_tolerance_ns = milliseconds * 1'000'000;
        } else {
            throw std::runtime_error(
                "usage: pidpendulum_runtime_dry_run --ticks N "
                "[--lock PATH] [--socket PATH] "
                "[--deadline-tolerance-ms N]");
        }
    }
    if (options.ticks == 0 || options.ticks > 1'000'000 ||
        options.lock_path.empty() || options.socket_path.empty()) {
        throw std::runtime_error(
            "--ticks must be 1..1000000 and paths must be nonempty");
    }
    return options;
}

/// Backend that timestamps samples and accepts actions without hardware access.
class DryRunBackend final : public Backend {
public:
    /// Report no physical capabilities because all I/O is deliberately absent.
    Capability capabilities() const noexcept override { return Capability::none; }

    /// Produce an identity-only sample from the injected monotonic clock.
    RawSample acquire() noexcept override
    {
        RawSample sample {};
        sample.sequence = ++sequence_;
        sample.timestamp_ns = clock_.now_ns();
        if (sample.timestamp_ns < 0) {
            sample.faults = Fault::backend_error;
        }
        return sample;
    }

    /// Record intent in memory; no GPIO, PWM, or motor API is initialized.
    bool apply(const Action& action) noexcept override
    {
        last_action_ = action;
        return true;
    }

    /// Bind sample timestamps to the same monotonic domain as scheduling.
    explicit DryRunBackend(PosixMonotonicClock& clock) noexcept : clock_(clock) { }

private:
    PosixMonotonicClock& clock_;
    std::uint64_t sequence_ = 0;
    Action last_action_ {};
};

/// Diagnostic estimator declaring a valid stationary zero state.
class DryRunEstimator final : public Estimator {
public:
    /// Stateless diagnostic estimation has no history to reset.
    void reset() noexcept override { }

    /// Preserve sample identity while producing explicitly valid SI zeros.
    EstimatedState update(const RawSample& sample, double) noexcept override
    {
        EstimatedState state {};
        state.sequence = sample.sequence;
        state.timestamp_ns = sample.timestamp_ns;
        state.faults = sample.faults;
        state.validity = Validity::arm_position | Validity::pendulum_position |
                         Validity::arm_velocity | Validity::pendulum_velocity;
        return state;
    }
};

// Apply every queued supervisor command at the control-thread boundary. The
// fixed-capacity queue bounds work per release; at most capacity-1 commands can
// exist, preventing an IPC client from creating an unbounded control workload.
void consume_supervisor_commands(SupervisorCommandMailbox& mailbox,
                                 SupervisorLease& lease, ModeManager& mode,
                                 RuntimeEngine& engine,
                                 ManualController& controller,
                                 bool& configured,
                                 std::atomic<bool>& shutdown_requested) noexcept
{
    SupervisorCommand command {};
    while (mailbox.consume(command)) {
        switch (command.type) {
        case SupervisorCommandType::configure:
            if (mode.state() == RuntimeState::disarmed &&
                mode.latched_faults() == Fault::none &&
                engine.reset_while_disarmed()) {
                controller.set_request(0.05, true);
                configured = true;
            }
            break;
        case SupervisorCommandType::start:
            if (configured && mode.state() == RuntimeState::disarmed &&
                lease.start(command.generation, command.receipt_time_ns)) {
                // STOP resets controller state. Reapply the validated fixed
                // configuration only after a fresh generation is accepted.
                controller.set_request(0.05, true);
                if (!mode.arm_manual(true)) {
                    lease.revoke();
                }
            }
            break;
        case SupervisorCommandType::renew:
            lease.renew(command.generation, command.sequence,
                        command.receipt_time_ns);
            break;
        case SupervisorCommandType::stop:
            lease.revoke();
            if (mode.state() == RuntimeState::armed_manual) {
                mode.disarm();
                engine.reset_while_disarmed();
            }
            break;
        case SupervisorCommandType::reset_fault:
            lease.revoke();
            if (mode.reset_faults(true)) {
                engine.reset_while_disarmed();
                configured = false;
            }
            break;
        case SupervisorCommandType::shutdown:
            lease.revoke();
            shutdown_requested.store(true);
            break;
        }
    }
}

/// Publish one coherent record for non-real-time STATUS serialization.
void publish_telemetry(SupervisorTelemetryExchange& exchange,
                       const ScheduledRuntimeResult& result,
                       const ModeManager& mode, const SupervisorLease& lease,
                       const bool configured) noexcept
{
    SupervisorTelemetry telemetry {};
    telemetry.runtime_state = mode.state();
    telemetry.faults = result.runtime.latched_faults;
    telemetry.timing = result.timing;
    telemetry.lease_generation = lease.active_generation();
    telemetry.lease_expiry_time_ns = lease.expiry_time_ns();
    telemetry.configured = configured;
    telemetry.backend_apply_succeeded =
        result.runtime.primary_apply_succeeded;
    exchange.publish(telemetry);
}

/// Run a bounded 200 Hz diagnostic and always request safe shutdown on exit.
int run(const Options& options)
{
    ProcessOwnerLock owner;
    if (!owner.acquire(options.lock_path)) {
        std::cerr << "runtime owner lock unavailable errno=" << owner.last_error()
                  << '\n';
        return EXIT_FAILURE;
    }

    PosixMonotonicClock clock;
    DryRunBackend backend(clock);
    DryRunEstimator estimator;
    ManualController controller;
    StateSafetySupervisor safety;
    DutyOutputLimiter limiter(OutputLimits {0.05, 10.0});
    ModeManager mode;
    RuntimeEngine engine(backend, estimator, controller, safety, limiter, mode);
    SupervisorLease lease(lease_duration_ns);
    AbsolutePeriodicScheduler scheduler(control_period_ns);
    ScheduledRuntime runtime(engine, clock, lease,
                             options.deadline_tolerance_ns);
    SupervisorCommandMailbox commands;
    SupervisorTelemetryExchange telemetry;
    std::atomic<bool> shutdown_requested {false};
    SupervisorIpcServer ipc(commands, telemetry, clock, shutdown_requested,
                            options.socket_path);

    if (!mode.complete_boot(true) || !engine.reset_while_disarmed()) {
        return EXIT_FAILURE;
    }
    bool configured = false;
    SupervisorTelemetry initial {};
    initial.runtime_state = mode.state();
    telemetry.publish(initial);

    bool ipc_success = false;
    std::thread ipc_thread([&] { ipc_success = ipc.run(); });
    if (!scheduler.start(clock)) {
        shutdown_requested.store(true);
        ipc_thread.join();
        return EXIT_FAILURE;
    }

    TimingTelemetry last_timing {};
    std::uint64_t completed_ticks = 0;
    bool success = true;
    while (completed_ticks < options.ticks && !stop_requested &&
           !shutdown_requested.load()) {
        const SchedulerRelease release = scheduler.wait_next(clock);
        if (release.status == ClockWaitStatus::interrupted) {
            continue;
        }
        if (release.status != ClockWaitStatus::released) {
            success = false;
            break;
        }

        consume_supervisor_commands(commands, lease, mode, engine, controller,
                                    configured, shutdown_requested);
        RuntimeHealth health {};
        health.shutdown_requested =
            stop_requested || shutdown_requested.load();
        const ScheduledRuntimeResult result =
            runtime.execute(release, health, control_period_s);
        last_timing = result.timing;
        publish_telemetry(telemetry, result, mode, lease, configured);
        if (!result.runtime.primary_apply_succeeded) {
            success = false;
            break;
        }
        ++completed_ticks;
    }

    shutdown_requested.store(true);
    lease.revoke();
    RuntimeHealth shutdown {};
    shutdown.shutdown_requested = true;
    const RuntimeStepResult cleanup = engine.step(shutdown, control_period_s);
    success = cleanup.primary_apply_succeeded && success;
    ipc_thread.join();
    success = ipc_success && success;

    // Output occurs only after authority is revoked and the backend is safe.
    std::cout << "DRY_RUN_STOPPED ticks=" << completed_ticks
              << " sequence=" << last_timing.sequence
              << " skipped=" << last_timing.skipped_periods
              << " signal=" << (stop_requested ? 1 : 0) << '\n';
    return success ? EXIT_SUCCESS : EXIT_FAILURE;
}

} // namespace

/// Parse startup configuration, install signals, and run the no-I/O daemon.
int main(int argc, char* argv[])
{
    try {
        install_signal_handlers();
        return run(parse_options(argc, argv));
    } catch (const std::exception& error) {
        std::cerr << "pidpendulum_runtime_dry_run: " << error.what() << '\n';
        return EXIT_FAILURE;
    }
}
