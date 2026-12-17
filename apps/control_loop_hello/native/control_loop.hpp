#pragma once

#include "control_types.hpp"

#include <csignal>

namespace control_loop_hello {

class OutputBackend {
public:
    virtual ~OutputBackend() = default;
    virtual bool set_led(bool on) = 0;
};

class DryRunBackend final : public OutputBackend {
public:
    bool set_led(bool) override
    {
        return true;
    }
};

class RobotControlLedBackend final : public OutputBackend {
public:
    ~RobotControlLedBackend() override;
    bool set_led(bool on) override;
};

struct LoopOptions {
    bool require_realtime = false;
};

class ControlLoop final {
public:
    ControlLoop(CommandMailbox& commands, TelemetryStore& telemetry,
                OutputBackend& backend, volatile std::sig_atomic_t& signal_stop,
                LoopOptions options);

    bool run();

private:
    CommandMailbox& commands_;
    TelemetryStore& telemetry_;
    OutputBackend& backend_;
    volatile std::sig_atomic_t& signal_stop_;
    LoopOptions options_;
};

} // namespace control_loop_hello
