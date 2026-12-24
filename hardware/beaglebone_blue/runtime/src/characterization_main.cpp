#include <pidpendulum/arm_position_excitation.hpp>
#include <pidpendulum/characterization_backend.hpp>
#include <pidpendulum/characterization_log.hpp>
#include <pidpendulum/characterization_recipe.hpp>
#include <pidpendulum/posix_runtime.hpp>
#include <pidpendulum/process_runtime.hpp>
#include <pidpendulum/runtime_engine.hpp>
#include <pidpendulum/scheduling.hpp>
#include <pidpendulum/supervision.hpp>
#include <pidpendulum/supervisor_ipc.hpp>

#include <unistd.h>

#include <atomic>
#include <csignal>
#include <cstdlib>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>

// Production-shaped, deliberately narrow daemon for the first disconnected-M1
// scope pulse. Native code owns acquisition, authorization, bounds, and safe
// termination; Python may request and observe a run but cannot extend it.

namespace {
using namespace pidpendulum;

constexpr const char* e1_position_path =
    "/sys/devices/platform/ocp/48300000.epwmss/48300180.eqep/position";
volatile std::sig_atomic_t stop_requested = 0;

/// Publish only an async-signal-safe flag; the control thread establishes safety.
void request_stop(int) { stop_requested = 1; }

/// Install termination handling before hardware initialization can release STBY.
void install_signal_handlers()
{
    struct sigaction action {};
    action.sa_handler = request_stop;
    sigemptyset(&action.sa_mask);
    if (sigaction(SIGINT, &action, nullptr) != 0 ||
        sigaction(SIGTERM, &action, nullptr) != 0) {
        throw std::runtime_error("failed to install signal handlers");
    }
}

/// Startup-only paths plus an explicit disconnected-motor physical assertion.
struct Options {
    RuntimeProcessConfig runtime {};
    MotorCharacterizationRecipe recipe {};
    bool motor_disconnected = false;
    /// Explicit attended exception for an allowlisted bounded connected pulse.
    bool attended_connected_test = false;
    /// Optional new JSONL path; existing evidence is never overwritten.
    std::string log_path;
};

/// Parse all configuration before obtaining process or hardware ownership.
Options parse_options(int argc, char* argv[])
{
    Options options;
    bool runtime_loaded = false;
    bool recipe_loaded = false;
    for (int index = 1; index < argc; ++index) {
        const std::string argument = argv[index];
        if (argument == "--runtime-config" && index + 1 < argc) {
            runtime_loaded = load_runtime_process_config(
                argv[++index], options.runtime);
        } else if (argument == "--recipe" && index + 1 < argc) {
            recipe_loaded = load_motor_characterization_recipe(
                argv[++index], options.recipe);
        } else if (argument == "--i-confirm-motor-disconnected") {
            options.motor_disconnected = true;
        } else if (argument ==
                   "--i-confirm-attended-connected-test-without-independent-watchdog") {
            options.attended_connected_test = true;
        } else if (argument == "--log" && index + 1 < argc) {
            options.log_path = argv[++index];
        } else if (argument == "--lock" && index + 1 < argc) {
            options.runtime.owner_lock_path = argv[++index];
        } else if (argument == "--socket" && index + 1 < argc) {
            options.runtime.socket_path = argv[++index];
        } else {
            throw std::runtime_error(
                "usage: pidpendulum_runtime_characterize --runtime-config PATH "
                "--recipe PATH --i-confirm-motor-disconnected "
                "| --i-confirm-attended-connected-test-without-independent-watchdog "
                "[--log NEW_PATH] [--lock PATH] [--socket PATH]");
        }
    }
    const bool exactly_one_setup =
        options.motor_disconnected != options.attended_connected_test;
    const bool connected_recipe_allowed =
        !options.attended_connected_test ||
        admits_attended_connected_recipe(options.recipe);
    if (!runtime_loaded || !recipe_loaded || !exactly_one_setup ||
        !connected_recipe_allowed) {
        throw std::runtime_error(
            "valid runtime/recipe and exactly one approved physical setup required");
    }
    return options;
}

/// Return whether the most recent sample independently authorizes START.
bool start_sample_is_safe(const RawSample& sample,
                          const MotorCharacterizationRecipe& recipe) noexcept
{
    const bool attached_capture =
        recipe.recipe_id == "m1-attached-free-decay-capture-v1" ||
        recipe.recipe_id == "m1-attached-free-decay-medium-v1" ||
        recipe.recipe_id == "m1-manual-free-decay-10deg-v1";
    const bool manual_release =
        recipe.recipe_id == "m1-manual-free-decay-10deg-v1";
    const bool pendulum_is_down =
        !attached_capture ||
        (has_validity(sample.validity, Validity::pendulum_adc) &&
         ((manual_release && sample.pendulum_adc_count >= 3780U &&
           sample.pendulum_adc_count <= 3850U) ||
          (!manual_release && sample.pendulum_adc_count >= 3900U &&
           sample.pendulum_adc_count <= 3975U)));
    return pendulum_is_down &&
           has_validity(sample.validity, Validity::arm_encoder) &&
           has_validity(sample.validity, Validity::battery_voltage) &&
           sample.battery_voltage_v >= recipe.minimum_battery_voltage_v &&
           sample.battery_voltage_v <= recipe.maximum_battery_voltage_v;
}

/// Run the supervisor-owned one-shot until signal or explicit shutdown.
int run(const Options& options)
{
    ProcessOwnerLock owner;
    if (!owner.acquire(options.runtime.owner_lock_path)) {
        std::cerr << "runtime owner lock unavailable errno=" << owner.last_error()
                  << '\n';
        return EXIT_FAILURE;
    }

    PosixMonotonicClock clock;
    LibrobotcontrolMotorApi motor_api;
    BlueMotorBackend motor(motor_api, options.recipe.motor_channel,
                           options.runtime.motor_polarity);
    BlueCharacterizationSensorApi sensor_api(e1_position_path);
    BlueCharacterizationBackend backend(
        motor, sensor_api,
        {options.recipe.minimum_battery_voltage_v,
         options.recipe.maximum_battery_voltage_v, 2U});
    if (!backend.initialize()) {
        std::cerr << "sensor/M1 initialization or initial STANDBY failed\n";
        return EXIT_FAILURE;
    }

    ArmCharacterizationEstimator estimator;
    const bool arm_qualification =
        options.recipe.recipe_id == "m1-arm-position-qualification-positive-v1" ||
        options.recipe.recipe_id == "m1-arm-position-motion-boost-v1" ||
        options.recipe.recipe_id == "m1-attached-free-decay-capture-v1" ||
        options.recipe.recipe_id == "m1-attached-free-decay-medium-v1" ||
        options.recipe.recipe_id == "m1-manual-free-decay-10deg-v1";
    const bool motion_boost_qualification =
        options.recipe.recipe_id == "m1-arm-position-motion-boost-v1" ||
        options.recipe.recipe_id == "m1-attached-free-decay-capture-v1" ||
        options.recipe.recipe_id == "m1-attached-free-decay-medium-v1" ||
        options.recipe.recipe_id == "m1-manual-free-decay-10deg-v1";
    const bool medium_free_decay =
        options.recipe.recipe_id == "m1-attached-free-decay-medium-v1";
    const bool manual_free_decay =
        options.recipe.recipe_id == "m1-manual-free-decay-10deg-v1";
    // A nonzero terminal duration is accepted only for an exact native
    // allowlisted decay recipe. It selects the two-phase controller whose
    // completion includes the full COAST/BRAKE observation interval.
    const bool drive_then_decay = options.recipe.terminal_duration_ms > 0U;
    BoundedPulseController controller(
        {options.recipe.duty, options.recipe.duration_ms / 1000.0,
         options.recipe.maximum_abs_arm_speed_rad_s,
         options.recipe.terminal_bridge_mode});
    DriveThenTerminalController decay_controller(
        {options.recipe.duty, options.recipe.duration_ms / 1000.0,
         options.recipe.terminal_duration_ms / 1000.0,
         options.recipe.maximum_abs_arm_speed_rad_s,
         options.recipe.terminal_bridge_mode});
    ArmPositionExcitationConfig excitation_config {};
    excitation_config.excursion_rad = manual_free_decay
                                           ? 0.0
                                           : (medium_free_decay
                                                  ? 0.17453292519943295
                                                  : 0.08726646259971647);
    excitation_config.outbound_duration_s = manual_free_decay ? 0.005 : 1.5;
    excitation_config.return_duration_s = manual_free_decay ? 0.005 : 1.5;
    excitation_config.position_gain_duty_per_rad = 0.15;
    excitation_config.velocity_gain_duty_per_rad_s = 0.04;
    excitation_config.positive_breakaway_duty =
        motion_boost_qualification ? 0.12 : 0.105;
    excitation_config.negative_breakaway_duty =
        motion_boost_qualification ? 0.13 : 0.105;
    excitation_config.breakaway_activation_error_rad = 0.005817764173314432;
    excitation_config.breakaway_release_motion_rad = 0.011635528346628864;
    excitation_config.breakaway_rearm_stationary_s = 0.10;
    excitation_config.breakaway_stationary_velocity_rad_s = 0.05;
    excitation_config.maximum_duty =
        motion_boost_qualification ? 0.15 : 0.125;
    excitation_config.maximum_duty_rate_per_s =
        motion_boost_qualification ? 1.0 : 0.25;
    excitation_config.maximum_position_error_rad = 0.17453292519943295;
    excitation_config.maximum_arm_velocity_rad_s =
        motion_boost_qualification ? 2.0 : 1.0;
    ArmPositionExcitationController excitation_controller(excitation_config);
    Controller& selected_controller =
        arm_qualification
            ? static_cast<Controller&>(excitation_controller)
        : drive_then_decay ? static_cast<Controller&>(decay_controller)
                           : static_cast<Controller&>(controller);
    StateSafetySupervisor safety(
        {Validity::arm_position | Validity::arm_velocity,
         options.recipe.terminal_bridge_mode});
    DutyOutputLimiter limiter(
        {options.recipe.maximum_duty,
         options.recipe.maximum_duty_slew_per_s});
    ModeManager mode;
    RuntimeEngine engine(backend, estimator, selected_controller, safety, limiter,
                         mode);
    SupervisorLease lease(options.runtime.lease_duration_ns);
    AbsolutePeriodicScheduler scheduler(options.runtime.control_period_ns);
    ScheduledRuntime scheduled(engine, clock, lease,
                               options.runtime.deadline_tolerance_ns);
    SupervisorCommandMailbox commands;
    SupervisorTelemetryExchange telemetry;
    std::atomic<bool> shutdown_requested {false};
    std::atomic<bool> log_stop_requested {false};
    std::atomic<bool> log_ready {false};
    CharacterizationLogQueue log_queue;
    std::atomic<bool> log_success {true};
    SystemdNotifier notifier;
    SupervisorIpcServer ipc(commands, telemetry, clock, notifier,
                            shutdown_requested, options.runtime.socket_path);

    if (!mode.complete_boot(true) || !engine.reset_while_disarmed()) {
        backend.shutdown();
        return EXIT_FAILURE;
    }
    RealtimeSetupStatus realtime {};
    bool ipc_success = false;
    std::atomic<bool> start_ipc {false};
    std::thread ipc_thread([&] {
        while (!start_ipc.load() && !shutdown_requested.load()) {
            usleep(1000);
        }
        if (start_ipc.load()) {
            ipc_success = ipc.run();
        }
    });
    // Create the writer before MCL_FUTURE. It owns all filesystem access and
    // drains fixed-size records published by the control thread.
    std::thread log_thread;
    if (!options.log_path.empty()) {
        log_thread = std::thread([&] {
            log_success.store(write_characterization_log(
                options.log_path, options.recipe.recipe_id, log_queue,
                log_stop_requested, log_ready));
        });
        for (int attempt = 0;
             attempt < 1000 && !log_ready.load() && log_thread.joinable() &&
             log_success.load();
             ++attempt) {
            usleep(1000);
        }
        if (!log_ready.load()) {
            shutdown_requested.store(true);
            log_stop_requested.store(true);
            ipc_thread.join();
            log_thread.join();
            backend.shutdown();
            std::cerr << "characterization log could not be created\n";
            return EXIT_FAILURE;
        }
    }
    if (!configure_realtime_process(options.runtime, realtime)) {
        shutdown_requested.store(true);
        ipc_thread.join();
        log_stop_requested.store(true);
        if (log_thread.joinable()) {
            log_thread.join();
        }
        backend.shutdown();
        return EXIT_FAILURE;
    }
    SupervisorTelemetry initial {};
    initial.runtime_state = mode.state();
    initial.realtime_scheduling = realtime.scheduling_enabled;
    initial.memory_locked = realtime.memory_locked;
    telemetry.publish(initial);
    start_ipc.store(true);
    for (int attempt = 0; attempt < 1000 && !ipc.ready(); ++attempt) {
        usleep(1000);
    }
    if (!ipc.ready() || !scheduler.start(clock)) {
        shutdown_requested.store(true);
        ipc_thread.join();
        log_stop_requested.store(true);
        if (log_thread.joinable()) {
            log_thread.join();
        }
        backend.shutdown();
        return EXIT_FAILURE;
    }
    notifier.notify("READY=1\nSTATUS=disarmed characterization");

    const double period_s = options.runtime.control_period_ns / 1.0e9;
    bool configured = false;
    bool estimator_primed = false;
    // Records terminal causes outside the controller itself, such as lease,
    // acquisition, deadline, backend, or explicit operator-stop termination.
    bool external_recipe_abort = false;
    unsigned valid_prime_samples = 0;
    RawSample latest_raw {};
    EstimatedState latest_state {};
    std::int64_t last_terminal_ns =
        clock.now_ns() - static_cast<std::int64_t>(options.recipe.cooldown_ms) *
                             1'000'000;
    bool success = true;
    std::uint64_t ticks = 0;

    while (!stop_requested && !shutdown_requested.load() &&
           (options.runtime.maximum_ticks == 0 ||
            ticks < options.runtime.maximum_ticks)) {
        const SchedulerRelease release = scheduler.wait_next(clock);
        if (release.status == ClockWaitStatus::interrupted) {
            continue;
        }
        if (release.status != ClockWaitStatus::released) {
            success = false;
            break;
        }

        SupervisorCommand command {};
        while (commands.consume(command)) {
            if (command.type == SupervisorCommandType::configure) {
                const auto cooldown_ns =
                    static_cast<std::int64_t>(options.recipe.cooldown_ms) *
                    1'000'000;
                if (mode.state() == RuntimeState::disarmed &&
                    command.receipt_time_ns - last_terminal_ns >= cooldown_ns &&
                    engine.reset_while_disarmed()) {
                    configured = true;
                    estimator_primed = false;
                    valid_prime_samples = 0;
                    external_recipe_abort = false;
                }
            } else if (command.type == SupervisorCommandType::start) {
                if (configured && estimator_primed &&
                    start_sample_is_safe(latest_raw, options.recipe) &&
                    lease.start(command.generation, command.receipt_time_ns) &&
                    !mode.arm_manual(true)) {
                    lease.revoke();
                }
            } else if (command.type == SupervisorCommandType::renew) {
                lease.renew(command.generation, command.sequence,
                            command.receipt_time_ns);
            } else if (command.type == SupervisorCommandType::stop) {
                lease.revoke();
                if (mode.state() == RuntimeState::armed_manual) {
                    external_recipe_abort = true;
                    mode.disarm();
                    last_terminal_ns = command.receipt_time_ns;
                }
                configured = false;
            } else if (command.type == SupervisorCommandType::reset_fault) {
                lease.revoke();
                if (mode.reset_faults(true)) {
                    engine.reset_while_disarmed();
                    configured = false;
                    estimator_primed = false;
                }
            } else if (command.type == SupervisorCommandType::shutdown) {
                lease.revoke();
                shutdown_requested.store(true);
            }
        }

        ScheduledRuntimeResult result {};
        if (mode.state() == RuntimeState::armed_manual) {
            RuntimeHealth health {};
            result = scheduled.execute(release, health, period_s);
            latest_raw = result.runtime.raw_sample;
            latest_state = result.runtime.estimated_state;
            const bool selected_complete =
                arm_qualification
                    ? excitation_controller.phase() ==
                              ArmExcitationPhase::holding &&
                          excitation_controller.elapsed_s() >=
                              options.recipe.duration_ms / 1000.0
                : drive_then_decay ? decay_controller.complete()
                                   : controller.complete();
            const bool selected_aborted =
                arm_qualification ? excitation_controller.aborted()
                : drive_then_decay ? decay_controller.aborted()
                                   : controller.aborted();
            if (selected_complete || selected_aborted ||
                mode.state() == RuntimeState::fault) {
                external_recipe_abort =
                    external_recipe_abort || selected_aborted ||
                    mode.state() == RuntimeState::fault;
                lease.revoke();
                if (mode.state() == RuntimeState::armed_manual) {
                    mode.disarm();
                }
                configured = false;
                last_terminal_ns = release.wake_time_ns;
            }
            success = result.runtime.primary_apply_succeeded && success;
        } else if (mode.state() == RuntimeState::disarmed) {
            // Acquisition and estimation are intentionally allowed while safe;
            // output remains an explicit STANDBY and controller.step is skipped.
            latest_raw = backend.acquire();
            latest_state = estimator.update(latest_raw, period_s);
            if (has_validity(latest_state.validity, Validity::arm_velocity)) {
                estimator_primed = ++valid_prime_samples >= 2;
            } else if (!has_validity(latest_state.validity,
                                     Validity::arm_position)) {
                valid_prime_samples = 0;
                estimator_primed = false;
            }
            success = backend.apply(safe_action()) && success;
        }

        SupervisorTelemetry report {};
        report.runtime_state = mode.state();
        report.faults = mode.latched_faults();
        report.timing = result.timing;
        report.lease_generation = lease.active_generation();
        report.lease_expiry_time_ns = lease.expiry_time_ns();
        report.configured = configured;
        report.backend_apply_succeeded = success;
        report.realtime_scheduling = realtime.scheduling_enabled;
        report.memory_locked = realtime.memory_locked;
        report.raw_sample = latest_raw;
        report.estimated_state = latest_state;
        report.recipe_complete =
            arm_qualification
                ? excitation_controller.phase() == ArmExcitationPhase::holding &&
                      excitation_controller.elapsed_s() >=
                          options.recipe.duration_ms / 1000.0
            : drive_then_decay ? decay_controller.complete()
                               : controller.complete();
        report.recipe_aborted =
            (arm_qualification ? excitation_controller.aborted()
             : drive_then_decay ? decay_controller.aborted()
                                : controller.aborted()) ||
            external_recipe_abort;
        report.elapsed_drive_s =
            arm_qualification ? excitation_controller.elapsed_s()
            : drive_then_decay ? decay_controller.elapsed_drive_s()
                               : controller.elapsed_drive_s();
        if (arm_qualification) {
            report.controller_phase =
                static_cast<std::uint8_t>(excitation_controller.phase());
            report.target_arm_position_rad =
                excitation_controller.target_position_rad();
            report.target_arm_velocity_rad_s =
                excitation_controller.target_velocity_rad_s();
        }
        report.estimator_primed = estimator_primed;
        telemetry.publish(report);
        CharacterizationLogRecord log_record {};
        log_record.tick = ticks + 1U;
        log_record.release_time_ns = release.release_time_ns;
        log_record.runtime_state = report.runtime_state;
        log_record.faults = report.faults;
        log_record.raw_sample = report.raw_sample;
        log_record.estimated_state = report.estimated_state;
        log_record.requested_action = result.runtime.requested_action;
        log_record.applied_action = result.runtime.applied_action;
        log_record.configured = report.configured;
        log_record.estimator_primed = report.estimator_primed;
        log_record.recipe_complete = report.recipe_complete;
        log_record.recipe_aborted = report.recipe_aborted;
        log_record.elapsed_drive_s = report.elapsed_drive_s;
        log_record.controller_phase = report.controller_phase;
        log_record.target_arm_position_rad = report.target_arm_position_rad;
        log_record.target_arm_velocity_rad_s = report.target_arm_velocity_rad_s;
        if (log_thread.joinable()) {
            log_queue.publish(log_record);
        }
        ++ticks;
        if (!success) {
            break;
        }
    }

    shutdown_requested.store(true);
    lease.revoke();
    mode.begin_shutdown();
    success = backend.apply(safe_action()) && backend.shutdown() && success;
    notifier.notify("STOPPING=1\nSTATUS=safe shutdown");
    ipc_thread.join();
    log_stop_requested.store(true);
    if (log_thread.joinable()) {
        log_thread.join();
    }
    std::cout << "CHARACTERIZATION_STOPPED ticks=" << ticks
              << " complete="
              << (arm_qualification
                      ? excitation_controller.phase() ==
                                ArmExcitationPhase::holding &&
                            excitation_controller.elapsed_s() >= 4.0
                  : drive_then_decay ? decay_controller.complete()
                                     : controller.complete())
              << " aborted="
              << ((arm_qualification ? excitation_controller.aborted()
                   : drive_then_decay ? decay_controller.aborted()
                                      : controller.aborted()) ||
                  external_recipe_abort)
              << " drive_elapsed_ms="
              << (arm_qualification ? excitation_controller.elapsed_s()
                                    : controller.elapsed_drive_s()) *
                     1000.0
              << '\n';
    return success && ipc_success && log_success.load() &&
                   log_queue.dropped() == 0
               ? EXIT_SUCCESS
               : EXIT_FAILURE;
}
} // namespace

/// Require explicit disconnected validation before initializing any hardware.
int main(int argc, char* argv[])
{
    try {
        install_signal_handlers();
        return run(parse_options(argc, argv));
    } catch (const std::exception& error) {
        std::cerr << "pidpendulum_runtime_characterize: " << error.what() << '\n';
        return EXIT_FAILURE;
    }
}
