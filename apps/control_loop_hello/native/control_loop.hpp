#pragma once

// Deterministic-loop interfaces and output backends.
//
// ControlLoop depends on OutputBackend rather than librobotcontrol directly.
// The same loop can therefore run against real hardware or a no-I/O backend in
// automated tests. A motor backend will eventually replace the LED backend.

#include "control_types.hpp"

#include <csignal>

namespace control_loop_hello {

class OutputBackend {
public:
    virtual ~OutputBackend() = default;
    // Return false when the requested physical output could not be established.
    virtual bool set_led(bool on) = 0;
};

class DryRunBackend final : public OutputBackend {
public:
    // Accept commands without touching hardware; used by CI and IPC tests.
    bool set_led(bool) override
    {
        return true;
    }
};

class RobotControlLedBackend final : public OutputBackend {
public:
    // Destruction is a final best-effort safe-output boundary.
    ~RobotControlLedBackend() override;
    bool set_led(bool on) override;
};

struct LoopOptions {
    // When true, missing SCHED_FIFO or mlockall is a startup failure rather
    // than a warning followed by best-effort scheduling.
    bool require_realtime = false;
};

class ControlLoop final {
public:
    ControlLoop(CommandMailbox& commands, TelemetryStore& telemetry,
                OutputBackend& backend, volatile std::sig_atomic_t& signal_stop,
                LoopOptions options);

    // Run on the calling thread until IPC or a signal requests shutdown.
    // Returns false if a native timing/backend fault was latched.
    bool run();

private:
    // References outlive run(): main owns every collaborating object and joins
    // the IPC thread before destroying them.
    CommandMailbox& commands_;
    TelemetryStore& telemetry_;
    OutputBackend& backend_;
    volatile std::sig_atomic_t& signal_stop_;
    LoopOptions options_;
};

} // namespace control_loop_hello
