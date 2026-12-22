#include <pidpendulum/motor_backend.hpp>

#include <cassert>
#include <cmath>
#include <vector>

namespace {

using namespace pidpendulum;

/// One recorded mock call, preserving order and numeric motor arguments.
struct Call {
    enum class Kind { initialize, cleanup, standby, duty, coast, brake } kind;
    int integer = 0;
    double duty = 0.0;
};

/// Deterministic API double with one selectable failing call index.
class FakeMotorApi final : public MotorDriverApi {
public:
    int initialize() noexcept override
    {
        return record(Call {Call::Kind::initialize});
    }
    int cleanup() noexcept override
    {
        return record(Call {Call::Kind::cleanup});
    }
    int set_standby(const int enabled) noexcept override
    {
        return record(Call {Call::Kind::standby, enabled});
    }
    int set_duty(const int channel, const double duty) noexcept override
    {
        return record(Call {Call::Kind::duty, channel, duty});
    }
    int free_spin(const int channel) noexcept override
    {
        return record(Call {Call::Kind::coast, channel});
    }
    int brake(const int channel) noexcept override
    {
        return record(Call {Call::Kind::brake, channel});
    }

    /// Zero disables injection; otherwise the selected one-based call fails.
    std::size_t failing_call = 0;
    std::vector<Call> calls;

private:
    /// Append exactly one call and apply the configured deterministic failure.
    int record(const Call call) noexcept
    {
        calls.push_back(call);
        return failing_call == calls.size() ? -1 : 0;
    }
};

/// Construct one valid action without relying on aggregate field ordering.
Action action(const BridgeMode mode, const double duty = 0.0)
{
    Action result {};
    result.bridge_mode = mode;
    result.duty = duty;
    return result;
}

// Initialization must counter the library's standby release immediately, and
// shutdown must repeat both software safe requests before resource cleanup.
void test_initialize_and_shutdown_force_standby()
{
    FakeMotorApi api;
    BlueMotorBackend backend(api);
    assert(backend.initialize());
    assert(backend.initialized());
    assert(api.calls.size() == 3);
    assert(api.calls[0].kind == Call::Kind::initialize);
    assert(api.calls[1].kind == Call::Kind::coast);
    assert(api.calls[1].integer == 1);
    assert(api.calls[2].kind == Call::Kind::standby);
    assert(api.calls[2].integer == 1);
    assert(backend.shutdown());
    assert(!backend.initialized());
    assert(api.calls[3].kind == Call::Kind::coast);
    assert(api.calls[4].kind == Call::Kind::standby);
    assert(api.calls[5].kind == Call::Kind::cleanup);
}

// Portable electrical modes must map exactly to M1 library calls; non-standby
// modes first release global STBY and malformed duty fails closed.
void test_bridge_modes_map_to_channel_one_and_invalid_input_fails_safe()
{
    FakeMotorApi api;
    BlueMotorBackend backend(api);
    assert(backend.initialize());
    api.calls.clear();

    assert(backend.apply(action(BridgeMode::drive, 0.05)));
    assert(api.calls[0].kind == Call::Kind::standby);
    assert(api.calls[0].integer == 0);
    assert(api.calls[1].kind == Call::Kind::duty);
    assert(api.calls[1].integer == 1);
    assert(std::abs(api.calls[1].duty - 0.05) < 1e-12);

    api.calls.clear();
    assert(backend.apply(action(BridgeMode::coast)));
    assert(api.calls[1].kind == Call::Kind::coast);
    api.calls.clear();
    assert(backend.apply(action(BridgeMode::brake)));
    assert(api.calls[1].kind == Call::Kind::brake);

    api.calls.clear();
    assert(!backend.apply(action(BridgeMode::coast, 0.1)));
    assert(api.calls[0].kind == Call::Kind::coast);
    assert(api.calls[1].kind == Call::Kind::standby);
    backend.shutdown();
}

// A failed DRIVE call occurs after standby is released; the backend must make
// an immediate best-effort COAST/STANDBY fallback and expose failure upstream.
void test_driver_call_failure_attempts_global_standby()
{
    FakeMotorApi api;
    BlueMotorBackend backend(api);
    assert(backend.initialize());
    api.calls.clear();
    api.failing_call = 2;
    assert(!backend.apply(action(BridgeMode::drive, -0.04)));
    assert(api.calls.size() == 4);
    assert(api.calls[0].kind == Call::Kind::standby);
    assert(api.calls[1].kind == Call::Kind::duty);
    assert(api.calls[2].kind == Call::Kind::coast);
    assert(api.calls[3].kind == Call::Kind::standby);
    api.failing_call = 0;
    backend.shutdown();
}

// The measured installed polarity is applied only at the driver boundary;
// portable actions retain the simulator/controller coordinate convention.
void test_negative_motor_polarity_inverts_only_drive_duty()
{
    FakeMotorApi api;
    BlueMotorBackend backend(api, 1, -1);
    assert(backend.initialize());
    api.calls.clear();

    assert(backend.apply(action(BridgeMode::drive, 0.15)));
    assert(api.calls.size() == 2);
    assert(api.calls[1].kind == Call::Kind::duty);
    assert(std::abs(api.calls[1].duty + 0.15) < 1e-12);
    backend.shutdown();

    FakeMotorApi invalid_api;
    BlueMotorBackend invalid(invalid_api, 1, 0);
    assert(!invalid.initialize());
}

} // namespace

/// Run dependency-free backend cases on both macOS and BeagleBone ARM builds.
int main()
{
    test_initialize_and_shutdown_force_standby();
    test_bridge_modes_map_to_channel_one_and_invalid_input_fails_safe();
    test_driver_call_failure_attempts_global_standby();
    test_negative_motor_polarity_inverts_only_drive_duty();
    return 0;
}
