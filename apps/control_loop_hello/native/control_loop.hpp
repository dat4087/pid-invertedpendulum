#pragma once

// Deterministic-loop interfaces and output backends.
//
// ControlLoop depends on the shared Backend contract rather than
// librobotcontrol directly. The same loop can therefore run against real
// hardware or a no-I/O backend in automated tests. A motor backend will
// eventually replace the LED backend.

#include "control_types.hpp"

#include <pidpendulum/interfaces.hpp>

#include <csignal>

namespace control_loop_hello {

class DryRunBackend final : public pidpendulum::Backend {
public:
    pidpendulum::Capability capabilities() const noexcept override;
    pidpendulum::RawSample acquire() noexcept override;
    bool apply(const pidpendulum::Action& action) noexcept override;

private:
    std::uint64_t sequence_ = 0;
};

class RobotControlLedBackend final : public pidpendulum::Backend {
public:
    // Destruction is a final best-effort safe-output boundary.
    ~RobotControlLedBackend() override;
    pidpendulum::Capability capabilities() const noexcept override;
    pidpendulum::RawSample acquire() noexcept override;
    bool apply(const pidpendulum::Action& action) noexcept override;

private:
    std::uint64_t sequence_ = 0;
};

struct LoopOptions {
    // When true, missing SCHED_FIFO or mlockall is a startup failure rather
    // than a warning followed by best-effort scheduling.
    bool require_realtime = false;
};

class ControlLoop final {
public:
    ControlLoop(CommandMailbox& commands, TelemetryStore& telemetry,
                pidpendulum::Backend& backend,
                volatile std::sig_atomic_t& signal_stop,
                LoopOptions options);

    // Run on the calling thread until IPC or a signal requests shutdown.
    // Returns false if a native timing/backend fault was latched.
    bool run();

private:
    // References outlive run(): main owns every collaborating object and joins
    // the IPC thread before destroying them.
    CommandMailbox& commands_;
    TelemetryStore& telemetry_;
    pidpendulum::Backend& backend_;
    volatile std::sig_atomic_t& signal_stop_;
    LoopOptions options_;
};

} // namespace control_loop_hello
