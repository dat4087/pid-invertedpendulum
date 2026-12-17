#include "control_loop.hpp"
#include "control_types.hpp"
#include "ipc_server.hpp"

// Process composition for the 200 Hz demonstration.
//
// main owns every long-lived object, runs IPC on a lower-priority worker, and
// runs ControlLoop on the initial thread. Python is always out of process.

#include <csignal>
#include <cstdlib>
#include <exception>
#include <iostream>
#include <memory>
#include <string>
#include <thread>

namespace {

constexpr const char* default_socket_path =
    "/tmp/pid-inverted-pendulum-control-loop.sock";
// sig_atomic_t is the only state written by the asynchronous signal handler.
// The control thread converts it into the ordinary atomic shutdown contract.
volatile std::sig_atomic_t signal_stop = 0;

void request_stop(int)
{
    signal_stop = 1;
}

struct Options {
    // dry_run swaps only the output backend; timing, IPC, state, and telemetry
    // remain real. require_realtime converts missing OS facilities to failure.
    std::string socket_path = default_socket_path;
    bool dry_run = false;
    bool require_realtime = false;
};

Options parse_options(const int argc, char* argv[])
{
    // Reject unknown or incomplete options so a deployment typo cannot
    // silently select a less safe operating mode.
    Options options;
    for (int index = 1; index < argc; ++index) {
        const std::string argument = argv[index];
        if (argument == "--dry-run") {
            options.dry_run = true;
        } else if (argument == "--require-realtime") {
            options.require_realtime = true;
        } else if (argument == "--socket" && index + 1 < argc) {
            options.socket_path = argv[++index];
        } else {
            throw std::runtime_error(
                "Usage: control_loop_hello_service [--dry-run] "
                "[--require-realtime] [--socket PATH]");
        }
    }
    return options;
}

void install_signal_handlers()
{
    // Avoid non-signal-safe logging or C++ synchronization here. SIGPIPE is
    // ignored because a disappearing telemetry client must not kill control.
    struct sigaction action {};
    action.sa_handler = request_stop;
    sigemptyset(&action.sa_mask);
    action.sa_flags = 0;
    sigaction(SIGINT, &action, nullptr);
    sigaction(SIGTERM, &action, nullptr);
    std::signal(SIGPIPE, SIG_IGN);
}

} // namespace

int main(int argc, char* argv[])
{
    using namespace control_loop_hello;

    try {
        const Options options = parse_options(argc, argv);
        install_signal_handlers();

        // These objects define thread ownership. Atomics carry commands into
        // the loop; TelemetryStore carries snapshots toward IPC.
        CommandMailbox commands;
        TelemetryStore telemetry;
        std::unique_ptr<pidpendulum::Backend> backend;
        if (options.dry_run) {
            backend = std::make_unique<DryRunBackend>();
        } else {
            backend = std::make_unique<RobotControlLedBackend>();
        }

        // IPC may block briefly on a malformed client, so it cannot share the
        // deterministic loop thread. Joining it guarantees socket cleanup.
        IpcServer ipc{commands, telemetry, options.socket_path};
        bool ipc_success = false;
        std::thread ipc_thread{[&] { ipc_success = ipc.run(); }};

        // The calling thread becomes the control thread and attempts SCHED_FIFO
        // inside run(). main requests IPC shutdown before joining on every
        // normal loop exit.
        ControlLoop loop{commands, telemetry, *backend, signal_stop,
                         LoopOptions{options.require_realtime}};
        const bool loop_success = loop.run();
        commands.shutdown_requested.store(true);
        ipc_thread.join();

        std::cout << "STOPPED\n";
        return loop_success && ipc_success ? EXIT_SUCCESS : EXIT_FAILURE;
    } catch (const std::exception& error) {
        std::cerr << "control_loop_hello_service: " << error.what() << '\n';
        return EXIT_FAILURE;
    }
}
