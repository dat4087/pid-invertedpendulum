// Both powered recipes require the same physical backend and lifecycle. Keep a
// single composition guard so a newly named recipe cannot silently fall back
// to the no-I/O DryRunBackend, as the first v2 trial exposed.
#if defined(PIDPENDULUM_HYBRID_POWERED_RUNTIME) ||                          \
    defined(PIDPENDULUM_HYBRID_EFFECTIVE_V2_RUNTIME)
#define PIDPENDULUM_ANY_HYBRID_POWERED_RUNTIME 1
#endif

#include <pidpendulum/arm_position_excitation.hpp>
#include <pidpendulum/encoder_anchored_estimator.hpp>
#include <pidpendulum/hybrid_controller_profiles.hpp>
#include <pidpendulum/characterization_log.hpp>
#include <pidpendulum/posix_runtime.hpp>
#include <pidpendulum/process_runtime.hpp>
#include <pidpendulum/runtime.hpp>
#include <pidpendulum/runtime_engine.hpp>
#include <pidpendulum/scheduling.hpp>
#include <pidpendulum/supervision.hpp>
#include <pidpendulum/supervisor_ipc.hpp>
#include <pidpendulum/supervised_experiment_profiles.hpp>

#if defined(PIDPENDULUM_SENSOR_RUNTIME) ||                                  \
    defined(PIDPENDULUM_HYBRID_SHADOW_RUNTIME) ||                           \
    defined(PIDPENDULUM_ANY_HYBRID_POWERED_RUNTIME) ||                      \
    defined(PIDPENDULUM_MOTOR_STANDBY_RUNTIME) ||                           \
    defined(PIDPENDULUM_MOTOR_EXCURSION_RUNTIME)
#include <pidpendulum/characterization_backend.hpp>
#include <pidpendulum/nonlinear_state_estimator.hpp>
#endif

#include <unistd.h>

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
    RuntimeProcessConfig runtime {};
    bool arm_excitation = false;
    bool capture_identification = false;
    bool capture_identification_qualification = false;
    int capture_identification_direction = -1;
    double capture_identification_energy_scale = 1.04;
    std::string log_path {};
    std::string excitation_profile {"pos2p5"};
};

/// Parse bounded options before locking memory or granting runtime authority.
Options parse_options(const int argc, char* argv[])
{
    Options options;
    for (int index = 1; index < argc; ++index) {
        const std::string argument = argv[index];
        if (argument == "--config" && index + 1 < argc) {
            if (!load_runtime_process_config(argv[++index], options.runtime)) {
                throw std::runtime_error("invalid runtime configuration");
            }
        } else if (argument == "--ticks" && index + 1 < argc) {
            options.runtime.maximum_ticks = std::stoull(argv[++index]);
        } else if (argument == "--lock" && index + 1 < argc) {
            options.runtime.owner_lock_path = argv[++index];
        } else if (argument == "--socket" && index + 1 < argc) {
            options.runtime.socket_path = argv[++index];
        } else if (argument == "--require-realtime") {
            options.runtime.require_realtime = true;
        } else if (argument == "--controller" && index + 1 < argc) {
#if defined(PIDPENDULUM_SENSOR_RUNTIME) ||                                  \
    defined(PIDPENDULUM_HYBRID_SHADOW_RUNTIME) ||                           \
    defined(PIDPENDULUM_ANY_HYBRID_POWERED_RUNTIME) ||                      \
    defined(PIDPENDULUM_MOTOR_STANDBY_RUNTIME) ||                           \
    defined(PIDPENDULUM_MOTOR_EXCURSION_RUNTIME)
            throw std::runtime_error(
                "sensor runtime controller is structurally disabled");
#else
            const std::string controller = argv[++index];
            if (controller == "arm-excitation") {
                options.arm_excitation = true;
            } else if (controller == "pulse") {
                options.arm_excitation = false;
            } else {
                throw std::runtime_error("unknown dry-run controller");
            }
#endif
        } else if (argument == "--log" && index + 1 < argc) {
            options.log_path = argv[++index];
        } else if (argument == "--capture-identification") {
#if defined(PIDPENDULUM_HYBRID_EFFECTIVE_V2_RUNTIME)
            options.capture_identification = true;
#else
            throw std::runtime_error(
                "capture identification requires effective-v2 runtime");
#endif
        } else if (argument == "--capture-identification-qualification") {
#if defined(PIDPENDULUM_HYBRID_EFFECTIVE_V2_RUNTIME)
            options.capture_identification = true;
            options.capture_identification_qualification = true;
#else
            throw std::runtime_error(
                "capture identification qualification requires effective-v2 runtime");
#endif
        } else if (argument == "--capture-identification-direction" &&
                   index + 1 < argc) {
#if defined(PIDPENDULUM_HYBRID_EFFECTIVE_V2_RUNTIME)
            const std::string direction = argv[++index];
            if (direction == "negative") {
                options.capture_identification_direction = -1;
            } else if (direction == "positive") {
                options.capture_identification_direction = 1;
            } else {
                throw std::runtime_error(
                    "capture identification direction must be positive or negative");
            }
#else
            throw std::runtime_error(
                "capture identification direction requires effective-v2 runtime");
#endif
        } else if (argument == "--capture-identification-energy-scale" &&
                   index + 1 < argc) {
#if defined(PIDPENDULUM_HYBRID_EFFECTIVE_V2_RUNTIME)
            options.capture_identification_energy_scale =
                std::stod(argv[++index]);
            if (!std::isfinite(options.capture_identification_energy_scale) ||
                options.capture_identification_energy_scale < 1.0 ||
                options.capture_identification_energy_scale > 1.25) {
                throw std::runtime_error(
                    "capture identification energy scale must be 1.0 through 1.25");
            }
#else
            throw std::runtime_error(
                "capture identification energy requires effective-v2 runtime");
#endif
        } else if (argument == "--excitation-profile" && index + 1 < argc) {
#if defined(PIDPENDULUM_MOTOR_EXCURSION_RUNTIME)
            options.excitation_profile = argv[++index];
#else
            throw std::runtime_error(
                "excitation profiles require the motor excursion runtime");
#endif
        } else if (argument == "--deadline-tolerance-ms" && index + 1 < argc) {
            const auto milliseconds = std::stoll(argv[++index]);
            if (milliseconds < 0 || milliseconds > 60'000) {
                throw std::runtime_error("deadline tolerance is out of range");
            }
            options.runtime.deadline_tolerance_ns = milliseconds * 1'000'000;
        } else {
            throw std::runtime_error(
                "usage: pidpendulum_runtime_dry_run [--config PATH] "
                "[--ticks N] [--lock PATH] [--socket PATH] "
                "[--controller pulse|arm-excitation] "
                "[--log PATH] "
                "[--capture-identification] "
                "[--capture-identification-qualification] "
                "[--capture-identification-direction positive|negative] "
                "[--capture-identification-energy-scale SCALE] "
                "[--excitation-profile NAME] "
                "[--require-realtime] "
                "[--deadline-tolerance-ms N]");
        }
    }
    if (options.runtime.maximum_ticks > 1'000'000 ||
        options.runtime.owner_lock_path.empty() ||
        options.runtime.socket_path.empty() ||
        options.runtime.lease_renewal_period_ns <= 0 ||
        options.runtime.lease_renewal_period_ns >=
            options.runtime.lease_duration_ns) {
        throw std::runtime_error(
            "runtime bounds or paths are invalid");
    }
#if defined(PIDPENDULUM_MOTOR_EXCURSION_RUNTIME)
    options.arm_excitation = true;
#endif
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

#if defined(PIDPENDULUM_SENSOR_RUNTIME) ||                                  \
    defined(PIDPENDULUM_HYBRID_SHADOW_RUNTIME)
/// Read-only backend that rejects every action except zero-duty STANDBY.
class SensorOnlyBackend final : public Backend {
public:
    /// Bind the already-selected E1/AI0 API without opening resources yet.
    explicit SensorOnlyBackend(CharacterizationSensorApi& sensors) noexcept
        : sensors_(sensors)
    {
    }

    /// Release ADC/eQEP resources without ever touching motor hardware.
    ~SensorOnlyBackend() override { sensors_.cleanup(); }

    /// Open only the encoder, ADC, and battery acquisition facilities.
    bool initialize() noexcept { return sensors_.initialize(); }

    /// Advertise exactly the live read-only channels exposed to estimation.
    Capability capabilities() const noexcept override
    {
        return Capability::arm_encoder | Capability::pendulum_adc |
               Capability::battery_voltage;
    }

    /// Acquire raw channels once and preserve partial failures in validity.
    RawSample acquire() noexcept override
    {
        RawSample sample {};
        sample.sequence = ++sequence_;
        sample.timestamp_ns = sensors_.monotonic_time_ns();
        if (sample.timestamp_ns < 0) {
            sample.faults = Fault::backend_error;
            return sample;
        }
        if (sensors_.read_arm_count(sample.arm_encoder_count)) {
            sample.validity = sample.validity | Validity::arm_encoder;
        }
        if (sensors_.read_pendulum_adc(sample.pendulum_adc_count)) {
            sample.validity = sample.validity | Validity::pendulum_adc;
        }
        if (sensors_.read_battery_voltage(sample.battery_voltage_v)) {
            sample.validity = sample.validity | Validity::battery_voltage;
        }
        const Validity required =
            Validity::arm_encoder | Validity::pendulum_adc;
        if ((static_cast<std::uint32_t>(sample.validity) &
             static_cast<std::uint32_t>(required)) !=
            static_cast<std::uint32_t>(required)) {
            sample.faults = sample.faults | Fault::sensor_invalid;
        }
        return sample;
    }

    // No motor implementation is linked. Accepting STANDBY lets the common
    // lifecycle pipeline prove its safe intent; every other action fails.
    bool apply(const Action& action) noexcept override
    {
        return action.schema_version == contract_schema_version &&
               action.bridge_mode == BridgeMode::standby &&
               action.duty == 0.0 && !action.diagnostic_led_on;
    }

private:
    CharacterizationSensorApi& sensors_;
    std::uint64_t sequence_ = 0;
};
#endif

// Apply every queued supervisor command at the control-thread boundary. The
// fixed-capacity queue bounds work per release; at most capacity-1 commands can
// exist, preventing an IPC client from creating an unbounded control workload.
void consume_supervisor_commands(SupervisorCommandMailbox& mailbox,
                                 SupervisorLease& lease, ModeManager& mode,
                                 RuntimeEngine& engine,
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
                configured = true;
            }
            break;
        case SupervisorCommandType::start:
            if (configured && mode.state() == RuntimeState::disarmed &&
                lease.start(command.generation, command.receipt_time_ns)) {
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
                       const bool configured,
                       const RealtimeSetupStatus& realtime,
                       const ArmPositionExcitationController* excitation,
                       const SwingUpBalanceController* hybrid,
                       const bool estimator_primed_override = false) noexcept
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
    telemetry.realtime_scheduling = realtime.scheduling_enabled;
    telemetry.memory_locked = realtime.memory_locked;
    telemetry.raw_sample = result.runtime.raw_sample;
    telemetry.estimated_state = result.runtime.estimated_state;
    telemetry.estimator_primed = estimator_primed_override;
    if (excitation != nullptr) {
        telemetry.estimator_primed =
            excitation->elapsed_s() > 0.0 || excitation->aborted();
        telemetry.recipe_complete =
            excitation->phase() == ArmExcitationPhase::holding;
        telemetry.recipe_aborted = excitation->aborted();
        telemetry.elapsed_drive_s = excitation->elapsed_s();
        telemetry.controller_phase =
            static_cast<std::uint8_t>(excitation->phase());
        telemetry.target_arm_position_rad = excitation->target_position_rad();
        telemetry.target_arm_velocity_rad_s =
            excitation->target_velocity_rad_s();
    }
    if (hybrid != nullptr) {
        // Reuse the generic phase/terminal fields in PDP/1 without extending
        // its bounded wire format merely for shadow-controller diagnostics.
        telemetry.recipe_complete =
            hybrid->mode() == ControllerMode::balance;
        telemetry.recipe_aborted = hybrid->aborted();
        telemetry.controller_phase =
            static_cast<std::uint8_t>(hybrid->mode());
    }
    exchange.publish(telemetry);
}

/// Run a bounded 200 Hz diagnostic and always request safe shutdown on exit.
int run(const Options& options)
{
    ProcessOwnerLock owner;
    if (!owner.acquire(options.runtime.owner_lock_path)) {
        std::cerr << "runtime owner lock unavailable errno=" << owner.last_error()
                  << '\n';
        return EXIT_FAILURE;
    }

    PosixMonotonicClock clock;
#if defined(PIDPENDULUM_SENSOR_RUNTIME) ||                                  \
    defined(PIDPENDULUM_HYBRID_SHADOW_RUNTIME) ||                           \
    defined(PIDPENDULUM_ANY_HYBRID_POWERED_RUNTIME) ||                      \
    defined(PIDPENDULUM_MOTOR_STANDBY_RUNTIME) ||                           \
    defined(PIDPENDULUM_MOTOR_EXCURSION_RUNTIME)
    constexpr const char* e1_position_path =
        "/sys/devices/platform/ocp/48300000.epwmss/48300180.eqep/position";
    BlueCharacterizationSensorApi sensors(e1_position_path);
#if defined(PIDPENDULUM_MOTOR_STANDBY_RUNTIME) ||                           \
    defined(PIDPENDULUM_ANY_HYBRID_POWERED_RUNTIME) ||                      \
    defined(PIDPENDULUM_MOTOR_EXCURSION_RUNTIME)
    LibrobotcontrolMotorApi motor_api;
    BlueMotorBackend motor(motor_api, 1, -1);
    constexpr double maximum_battery_voltage_v =
#if defined(PIDPENDULUM_HYBRID_EFFECTIVE_V2_RUNTIME)
        // The first corrected v2 run measured a repeatable 8.69 V regenerative
        // transient. Keep it observable but inside a recipe-specific 9.0 V
        // ceiling; all earlier qualification recipes retain their 8.5 V bound.
        9.0;
#else
        8.5;
#endif
    BlueCharacterizationBackend backend(
        motor, sensors,
        CharacterizationBackendConfig {6.5, maximum_battery_voltage_v, 2});
#else
    SensorOnlyBackend backend(sensors);
#endif
    if (!backend.initialize()) {
        std::cerr << "supervised hardware backend initialization failed\n";
        return EXIT_FAILURE;
    }
    NonlinearStateEstimatorConfig estimator_config {};
#if defined(PIDPENDULUM_HYBRID_EFFECTIVE_V2_RUNTIME)
    // Match the effective-drive v2 simulation identity. The first physical v2
    // trace exposed that a default legacy electrical predictor rejects coherent
    // ADC motion even while the v2 controller itself is selected.
    estimator_config.use_characterized_drive = true;
#endif
    NonlinearStateEstimator nonlinear_estimator(estimator_config);
    EncoderAnchoredEstimator encoder_anchored_estimator;
#if defined(PIDPENDULUM_MOTOR_EXCURSION_RUNTIME)
    Estimator& estimator = encoder_anchored_estimator;
    const NonlinearStateEstimator* diagnostic_estimator =
        &encoder_anchored_estimator.nonlinear_estimator();
#else
    Estimator& estimator = nonlinear_estimator;
    const NonlinearStateEstimator* diagnostic_estimator = &nonlinear_estimator;
#endif
    DisabledController disabled_controller;
#else
    DryRunBackend backend(clock);
    DryRunEstimator estimator;
    const NonlinearStateEstimator* diagnostic_estimator = nullptr;
#endif
    // The dry-run build uses this bounded pulse for lifecycle coverage. No
    // hardware target selects it, so it cannot contribute actuator intent to
    // a sensor, shadow-controller, or motor qualification composition.
    BoundedPulseController controller(
        BoundedPulseConfig {0.05, 0.1, 5.0, BridgeMode::standby});
    ArmPositionExcitationConfig excitation_config =
#if defined(PIDPENDULUM_MOTOR_EXCURSION_RUNTIME)
        ninth_supervised_motor_excursion();
#else
        ArmPositionExcitationConfig {};
#endif
    const char* excitation_recipe_id =
        "supervised-coupled-excitation-2p5deg-v9";
#if defined(PIDPENDULUM_MOTOR_EXCURSION_RUNTIME)
    if (!compound_excitation_profile(options.excitation_profile,
                                     excitation_config,
                                     excitation_recipe_id)) {
        std::cerr << "unknown allowlisted excitation profile\n";
        return EXIT_FAILURE;
    }
#endif
    ArmPositionExcitationController excitation_controller(excitation_config);
    SwingUpBalanceController hybrid_shadow_controller =
        nominal_hybrid_shadow_controller();
    SwingUpBalanceController powered_hybrid_controller =
        first_powered_hybrid_controller();
    SwingUpBalanceController powered_hybrid_effective_v2_controller_instance =
        powered_hybrid_effective_v2_controller(
            options.capture_identification,
            options.capture_identification_qualification,
            options.capture_identification_direction,
            options.capture_identification_energy_scale);
#if defined(PIDPENDULUM_HYBRID_EFFECTIVE_V2_RUNTIME)
    Controller& selected_controller =
        powered_hybrid_effective_v2_controller_instance;
#elif defined(PIDPENDULUM_HYBRID_POWERED_RUNTIME)
    Controller& selected_controller = powered_hybrid_controller;
#elif defined(PIDPENDULUM_HYBRID_SHADOW_RUNTIME)
    Controller& selected_controller = hybrid_shadow_controller;
#elif defined(PIDPENDULUM_SENSOR_RUNTIME) ||                                \
    defined(PIDPENDULUM_MOTOR_STANDBY_RUNTIME)
    Controller& selected_controller = disabled_controller;
#elif defined(PIDPENDULUM_MOTOR_EXCURSION_RUNTIME)
    Controller& selected_controller = excitation_controller;
#else
    Controller& selected_controller =
        options.arm_excitation ? static_cast<Controller&>(excitation_controller)
                               : static_cast<Controller&>(controller);
#endif
    const SwingUpBalanceController* diagnostic_hybrid =
#if defined(PIDPENDULUM_HYBRID_EFFECTIVE_V2_RUNTIME)
        &powered_hybrid_effective_v2_controller_instance;
#elif defined(PIDPENDULUM_HYBRID_POWERED_RUNTIME)
        &powered_hybrid_controller;
#elif defined(PIDPENDULUM_HYBRID_SHADOW_RUNTIME)
        &hybrid_shadow_controller;
#else
        nullptr;
#endif
    StateSafetySupervisor safety(SafetyPolicy {
#if defined(PIDPENDULUM_HYBRID_SHADOW_RUNTIME) ||                           \
    defined(PIDPENDULUM_ANY_HYBRID_POWERED_RUNTIME)
        // Swing-up tolerates a positions-only warm-up sample. Capture still
        // requires both rate-validity bits inside the controller itself.
        Validity::arm_position | Validity::pendulum_position,
#elif defined(PIDPENDULUM_MOTOR_EXCURSION_RUNTIME)
        // This bounded controller consumes only encoder-anchored arm state.
        // Pendulum raw/estimated channels remain logged, but a temporary
        // innovation rejection cannot invalidate otherwise safe arm control.
        Validity::arm_position | Validity::arm_velocity,
#else
        Validity::arm_position | Validity::pendulum_position |
            Validity::arm_velocity | Validity::pendulum_velocity,
#endif
        options.runtime.fault_bridge_mode,
        options.runtime.maximum_pendulum_velocity_rad_s});
#if defined(PIDPENDULUM_HYBRID_SHADOW_RUNTIME)
    StandbyOutputLimiter limiter;
#elif defined(PIDPENDULUM_ANY_HYBRID_POWERED_RUNTIME)
    // Interpret controller duty at the characterized 7.4 V design bus, then
    // use the live battery measurement to preserve motor-terminal voltage.
    // The independent physical 40% duty and 20 duty/s caps remain final.
    DutyOutputLimiter limiter(OutputLimits {0.40, 20.0, 7.4, 6.5, 9.0});
#elif defined(PIDPENDULUM_SENSOR_RUNTIME) ||                                \
    defined(PIDPENDULUM_MOTOR_STANDBY_RUNTIME)
    DutyOutputLimiter limiter(OutputLimits {0.0, 0.0});
#elif defined(PIDPENDULUM_MOTOR_EXCURSION_RUNTIME)
    DutyOutputLimiter limiter(OutputLimits {0.20, 1.0});
#else
    DutyOutputLimiter limiter(options.arm_excitation
                                  ? OutputLimits {0.15, 1.0}
                                  : OutputLimits {0.05, 10.0});
#endif
    ModeManager mode;
    RuntimeEngine engine(backend, estimator, selected_controller, safety, limiter,
                         mode);
    SupervisorLease lease(options.runtime.lease_duration_ns);
    AbsolutePeriodicScheduler scheduler(options.runtime.control_period_ns);
    ScheduledRuntime runtime(engine, clock, lease,
                             options.runtime.deadline_tolerance_ns);
    SupervisorCommandMailbox commands;
    SupervisorTelemetryExchange telemetry;
    std::atomic<bool> shutdown_requested {false};
    SystemdNotifier notifier;
    SupervisorIpcServer ipc(commands, telemetry, clock, notifier,
                            shutdown_requested, options.runtime.socket_path);
    CharacterizationLogQueue log_queue;
    std::atomic<bool> log_stop_requested {false};
    std::atomic<bool> log_ready {false};
    std::atomic<bool> log_success {true};
    std::thread log_thread;
    if (!options.log_path.empty()) {
        log_success.store(false);
        log_thread = std::thread([&] {
            log_success.store(write_characterization_log(
                options.log_path,
#if defined(PIDPENDULUM_MOTOR_STANDBY_RUNTIME)
                "supervised-motor-standby-v1",
#elif defined(PIDPENDULUM_MOTOR_EXCURSION_RUNTIME)
                excitation_recipe_id,
#elif defined(PIDPENDULUM_HYBRID_SHADOW_RUNTIME)
                "native-hybrid-sensor-shadow-v1",
#elif defined(PIDPENDULUM_HYBRID_EFFECTIVE_V2_RUNTIME)
                options.capture_identification
                    ? "capture-coast-identification-v1"
                    : "powered-hybrid-effective-v2",
#elif defined(PIDPENDULUM_HYBRID_POWERED_RUNTIME)
                "first-powered-hybrid-20pct-v1",
#elif defined(PIDPENDULUM_SENSOR_RUNTIME)
                "supervised-sensor-estimator-v1",
#else
                options.arm_excitation ? "arm-excitation-dry-run-v1"
                                       : "pulse-dry-run-v1",
#endif
                log_queue, log_stop_requested, log_ready));
        });
        for (std::uint32_t attempt = 0;
             attempt < 1'000 && !log_ready.load(); ++attempt) {
            usleep(1'000);
        }
        if (!log_ready.load()) {
            log_stop_requested.store(true);
            log_thread.join();
            return EXIT_FAILURE;
        }
    }
    const auto stop_log = [&] {
        if (log_thread.joinable()) {
            log_stop_requested.store(true);
            log_thread.join();
        }
    };

    if (!mode.complete_boot(true) || !engine.reset_while_disarmed()) {
        stop_log();
        return EXIT_FAILURE;
    }
    bool configured = false;
    bool ipc_success = false;
    std::atomic<bool> ipc_start_requested {false};
    std::thread ipc_thread([&] {
        // Creating this thread before MCL_FUTURE reserves its stack without
        // exposing a connectable socket. The startup gate prevents clients
        // from observing missing initial telemetry on a slower target.
        while (!ipc_start_requested.load() && !shutdown_requested.load()) {
            usleep(1'000);
        }
        if (ipc_start_requested.load()) {
            ipc_success = ipc.run();
        }
    });

    // Create the IPC thread before MCL_FUTURE so its stack allocation cannot
    // fail against a tight memlock limit. It has no authority and STATUS remains
    // unavailable until realtime setup and initial telemetry complete.
    RealtimeSetupStatus realtime {};
    if (!configure_realtime_process(options.runtime, realtime)) {
        std::cerr << "required realtime setup failed scheduling_errno="
                  << realtime.scheduling_error
                  << " memory_errno=" << realtime.memory_error << '\n';
        shutdown_requested.store(true);
        ipc_thread.join();
        stop_log();
        return EXIT_FAILURE;
    }
    SupervisorTelemetry initial {};
    initial.runtime_state = mode.state();
    initial.realtime_scheduling = realtime.scheduling_enabled;
    initial.memory_locked = realtime.memory_locked;
    telemetry.publish(initial);
    ipc_start_requested.store(true);
    for (std::uint32_t attempt = 0;
         attempt < 1'000 && !ipc.ready() && !shutdown_requested.load();
         ++attempt) {
        usleep(1'000);
    }
    if (!ipc.ready()) {
        shutdown_requested.store(true);
        ipc_thread.join();
        stop_log();
        return EXIT_FAILURE;
    }
    notifier.notify("READY=1\nSTATUS=disarmed");

    if (!scheduler.start(clock)) {
        shutdown_requested.store(true);
        ipc_thread.join();
        stop_log();
        return EXIT_FAILURE;
    }

    TimingTelemetry last_timing {};
    std::uint64_t completed_ticks = 0;
#if defined(PIDPENDULUM_ANY_HYBRID_POWERED_RUNTIME)
    std::uint64_t powered_armed_ticks = 0;
    const std::uint64_t maximum_powered_armed_ticks =
#if defined(PIDPENDULUM_HYBRID_EFFECTIVE_V2_RUNTIME)
        options.capture_identification
            ? (options.capture_identification_qualification
                   ? 4'000U // 20 s: acquisition plus one five-second coast.
                   : 12'000U) // 60 s: six scheduled identification legs.
            : 3'000U; // 15 s ordinary capture plus balance observation.
#else
        1'800; // 9.0 s historical first-powered envelope.
#endif
#endif
    bool success = true;
    const double control_period_s =
        static_cast<double>(options.runtime.control_period_ns) / 1.0e9;
    while ((options.runtime.maximum_ticks == 0 ||
            completed_ticks < options.runtime.maximum_ticks) &&
           !stop_requested &&
           !shutdown_requested.load()) {
        const SchedulerRelease release = scheduler.wait_next(clock);
        if (release.status == ClockWaitStatus::interrupted) {
            continue;
        }
        if (release.status != ClockWaitStatus::released) {
            success = false;
            break;
        }

        consume_supervisor_commands(commands, lease, mode, engine, configured,
                                    shutdown_requested);
        RuntimeHealth health {};
        health.shutdown_requested =
            stop_requested || shutdown_requested.load();
        const ScheduledRuntimeResult result =
            runtime.execute(release, health, control_period_s);
        last_timing = result.timing;
        publish_telemetry(
            telemetry, result, mode, lease, configured, realtime,
#if defined(PIDPENDULUM_SENSOR_RUNTIME) ||                                  \
    defined(PIDPENDULUM_HYBRID_SHADOW_RUNTIME) ||                           \
    defined(PIDPENDULUM_ANY_HYBRID_POWERED_RUNTIME) ||                      \
    defined(PIDPENDULUM_MOTOR_STANDBY_RUNTIME)
            nullptr,
#if defined(PIDPENDULUM_HYBRID_EFFECTIVE_V2_RUNTIME)
            &powered_hybrid_effective_v2_controller_instance,
#elif defined(PIDPENDULUM_HYBRID_POWERED_RUNTIME)
            &powered_hybrid_controller,
#elif defined(PIDPENDULUM_HYBRID_SHADOW_RUNTIME)
            &hybrid_shadow_controller,
#else
            nullptr,
#endif
            nonlinear_estimator.initialized());
#else
            options.arm_excitation ? &excitation_controller : nullptr,
            nullptr);
#endif
        if (log_thread.joinable()) {
            CharacterizationLogRecord record {};
            record.tick = completed_ticks + 1U;
            record.release_time_ns = release.release_time_ns;
            record.runtime_state = mode.state();
            record.faults = result.runtime.latched_faults;
            record.raw_sample = result.runtime.raw_sample;
            record.estimated_state = result.runtime.estimated_state;
            record.requested_action = result.runtime.requested_action;
            record.applied_action = result.runtime.applied_action;
            record.configured = configured;
#if defined(PIDPENDULUM_SENSOR_RUNTIME) ||                                  \
    defined(PIDPENDULUM_HYBRID_SHADOW_RUNTIME) ||                           \
    defined(PIDPENDULUM_ANY_HYBRID_POWERED_RUNTIME) ||                      \
    defined(PIDPENDULUM_MOTOR_STANDBY_RUNTIME)
            record.estimator_primed = nonlinear_estimator.initialized();
            record.recipe_complete = false;
            record.recipe_aborted =
#if defined(PIDPENDULUM_HYBRID_EFFECTIVE_V2_RUNTIME)
                powered_hybrid_effective_v2_controller_instance.aborted();
#elif defined(PIDPENDULUM_HYBRID_POWERED_RUNTIME)
                powered_hybrid_controller.aborted();
#elif defined(PIDPENDULUM_HYBRID_SHADOW_RUNTIME)
                hybrid_shadow_controller.aborted();
#else
                false;
#endif
            record.elapsed_drive_s = 0.0;
            record.controller_phase =
#if defined(PIDPENDULUM_HYBRID_EFFECTIVE_V2_RUNTIME)
                static_cast<std::uint8_t>(
                    powered_hybrid_effective_v2_controller_instance.mode());
#elif defined(PIDPENDULUM_HYBRID_POWERED_RUNTIME)
                static_cast<std::uint8_t>(powered_hybrid_controller.mode());
#elif defined(PIDPENDULUM_HYBRID_SHADOW_RUNTIME)
                static_cast<std::uint8_t>(hybrid_shadow_controller.mode());
#else
                0U;
#endif
            record.target_arm_position_rad = 0.0;
            record.target_arm_velocity_rad_s = 0.0;
#else
            record.estimator_primed = excitation_controller.elapsed_s() > 0.0;
            record.recipe_complete =
                options.arm_excitation &&
                excitation_controller.phase() == ArmExcitationPhase::holding;
            record.recipe_aborted =
                options.arm_excitation && excitation_controller.aborted();
            record.elapsed_drive_s =
                options.arm_excitation ? excitation_controller.elapsed_s() : 0.0;
            record.controller_phase =
                options.arm_excitation
                    ? static_cast<std::uint8_t>(excitation_controller.phase())
                    : 0U;
            record.target_arm_position_rad =
                options.arm_excitation
                    ? excitation_controller.target_position_rad()
                    : 0.0;
            record.target_arm_velocity_rad_s =
                options.arm_excitation
                    ? excitation_controller.target_velocity_rad_s()
                    : 0.0;
#endif
#if defined(PIDPENDULUM_HYBRID_EFFECTIVE_V2_RUNTIME)
            if (options.capture_identification) {
                record.identification_condition_index =
                    powered_hybrid_effective_v2_controller_instance
                        .identification_condition_index();
                record.identification_target_direction =
                    powered_hybrid_effective_v2_controller_instance
                        .identification_target_direction();
                record.identification_target_energy_scale =
                    powered_hybrid_effective_v2_controller_instance
                        .identification_target_energy_scale();
                record.identification_complete =
                    powered_hybrid_effective_v2_controller_instance
                        .identification_complete();
            }
#endif
            if (diagnostic_hybrid != nullptr &&
                diagnostic_hybrid->mode() == ControllerMode::balance) {
                const ObserverLqrBalanceController& balance =
                    diagnostic_hybrid->balance_controller();
                record.balance_observer_state = balance.estimated_state();
                record.balance_feedback_voltage_terms =
                    balance.feedback_voltage_terms();
                record.balance_requested_voltage_v =
                    balance.requested_voltage_v();
                record.balance_limited_linear_voltage_v =
                    balance.limited_linear_voltage_v();
                record.balance_compensation_voltage_v =
                    balance.compensation_voltage_v();
            }
            if (diagnostic_estimator != nullptr) {
                record.pendulum_innovation_rad =
                    diagnostic_estimator->last_pendulum_innovation_rad();
                record.pendulum_innovation_gate_rad =
                    diagnostic_estimator->last_pendulum_innovation_gate_rad();
                record.consecutive_pendulum_rejections =
                    diagnostic_estimator
                        ->consecutive_pendulum_rejection_count();
                record.pendulum_prediction_valid =
                    diagnostic_estimator->pendulum_prediction_valid();
                record.pendulum_reacquisition_progress =
                    diagnostic_estimator->pendulum_reacquisition_progress();
                record.completed_pendulum_reacquisitions =
                    diagnostic_estimator
                        ->completed_pendulum_reacquisition_count();
            }
            log_queue.publish(record);
        }
        if (!result.runtime.primary_apply_succeeded) {
            success = false;
            break;
        }
        ++completed_ticks;
#if defined(PIDPENDULUM_ANY_HYBRID_POWERED_RUNTIME)
        // The deadline is owned by the native daemon, not by continued Python
        // renewals. Any hybrid/runtime fault also ends the experiment instead
        // of leaving a faulted process waiting beside an energized mechanism.
        if (mode.state() == RuntimeState::armed_manual) {
            ++powered_armed_ticks;
        }
        if (mode.state() == RuntimeState::fault ||
            (
#if defined(PIDPENDULUM_HYBRID_EFFECTIVE_V2_RUNTIME)
                powered_hybrid_effective_v2_controller_instance.aborted()
#else
                powered_hybrid_controller.aborted()
#endif
                    )) {
            success = false;
            shutdown_requested.store(true);
        } else if (powered_armed_ticks >= maximum_powered_armed_ticks) {
            shutdown_requested.store(true);
        }
#endif
#if defined(PIDPENDULUM_MOTOR_EXCURSION_RUNTIME)
        // End autonomously after a short returned-reference hold. Abort also
        // ends immediately and reports failure after the common safe cleanup.
        if (mode.state() == RuntimeState::fault) {
            success = false;
            shutdown_requested.store(true);
        } else if (excitation_controller.aborted()) {
            success = false;
            shutdown_requested.store(true);
        } else if (excitation_controller.phase() ==
                       ArmExcitationPhase::holding &&
                   excitation_controller.elapsed_s() >=
                       seventh_supervised_motor_excursion_stop_s) {
            shutdown_requested.store(true);
        }
#endif
    }

    shutdown_requested.store(true);
    lease.revoke();
    RuntimeHealth shutdown {};
    shutdown.shutdown_requested = true;
    const RuntimeStepResult cleanup = engine.step(shutdown, control_period_s);
    success = cleanup.primary_apply_succeeded && success;
    notifier.notify("STOPPING=1\nSTATUS=safe shutdown");
    ipc_thread.join();
    success = ipc_success && success;
    if (log_thread.joinable()) {
        stop_log();
        success = log_success.load() && log_queue.dropped() == 0U && success;
    }

    // Output occurs only after authority is revoked and the backend is safe.
#if defined(PIDPENDULUM_MOTOR_STANDBY_RUNTIME)
    std::cout << "MOTOR_STANDBY_RUNTIME_STOPPED ticks=" << completed_ticks
#elif defined(PIDPENDULUM_MOTOR_EXCURSION_RUNTIME)
    std::cout << "MOTOR_EXCURSION_RUNTIME_STOPPED ticks=" << completed_ticks
#elif defined(PIDPENDULUM_HYBRID_SHADOW_RUNTIME)
    std::cout << "HYBRID_SHADOW_RUNTIME_STOPPED ticks=" << completed_ticks
#elif defined(PIDPENDULUM_ANY_HYBRID_POWERED_RUNTIME)
    std::cout << "POWERED_HYBRID_RUNTIME_STOPPED ticks=" << completed_ticks
#elif defined(PIDPENDULUM_SENSOR_RUNTIME)
    std::cout << "SENSOR_RUNTIME_STOPPED ticks=" << completed_ticks
#else
    std::cout << "DRY_RUN_STOPPED ticks=" << completed_ticks
#endif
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
#if defined(PIDPENDULUM_MOTOR_STANDBY_RUNTIME)
        std::cerr << "pidpendulum_motor_standby_runtime: " << error.what()
                  << '\n';
#elif defined(PIDPENDULUM_MOTOR_EXCURSION_RUNTIME)
        std::cerr << "pidpendulum_motor_excursion_runtime: " << error.what()
                  << '\n';
#elif defined(PIDPENDULUM_HYBRID_SHADOW_RUNTIME)
        std::cerr << "pidpendulum_hybrid_shadow_runtime: " << error.what()
                  << '\n';
#elif defined(PIDPENDULUM_ANY_HYBRID_POWERED_RUNTIME)
        std::cerr << "pidpendulum_powered_hybrid_runtime: " << error.what()
                  << '\n';
#elif defined(PIDPENDULUM_SENSOR_RUNTIME)
        std::cerr << "pidpendulum_sensor_runtime: " << error.what() << '\n';
#else
        std::cerr << "pidpendulum_runtime_dry_run: " << error.what() << '\n';
#endif
        return EXIT_FAILURE;
    }
}
