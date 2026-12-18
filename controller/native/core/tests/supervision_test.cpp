#include <pidpendulum/supervision.hpp>

#include <cassert>
#include <cstddef>

namespace {

using namespace pidpendulum;

// The command ring must preserve FIFO identity and reject overflow rather than
// allocating, blocking, overwriting an unconsumed safety command, or reordering.
void test_command_mailbox_is_bounded_fifo()
{
    SupervisorCommandMailbox mailbox;
    for (std::size_t index = 0; index < mailbox.capacity - 1; ++index) {
        SupervisorCommand command {};
        command.type = SupervisorCommandType::renew;
        command.sequence = index + 1;
        assert(mailbox.publish(command));
    }
    assert(!mailbox.publish(SupervisorCommand {}));
    for (std::size_t index = 0; index < mailbox.capacity - 1; ++index) {
        SupervisorCommand command {};
        assert(mailbox.consume(command));
        assert(command.sequence == index + 1);
    }
    SupervisorCommand empty {};
    assert(!mailbox.consume(empty));
}

// Triple buffering must expose complete latest records across repeated slot
// reuse without requiring a mutex or making the control-side publisher wait.
void test_telemetry_exchange_returns_coherent_latest_snapshot()
{
    SupervisorTelemetryExchange exchange;
    SupervisorTelemetry snapshot {};
    assert(!exchange.snapshot(snapshot));
    for (std::uint64_t sequence = 1; sequence <= 10; ++sequence) {
        SupervisorTelemetry telemetry {};
        telemetry.timing.sequence = sequence;
        telemetry.timing.release_time_ns =
            static_cast<std::int64_t>(sequence * 100);
        telemetry.lease_generation = sequence;
        telemetry.configured = true;
        exchange.publish(telemetry);
        assert(exchange.snapshot(snapshot));
        assert(snapshot.timing.sequence == sequence);
        assert(snapshot.timing.release_time_ns ==
               static_cast<std::int64_t>(sequence * 100));
        assert(snapshot.lease_generation == sequence);
        assert(snapshot.configured);
    }
}

} // namespace

// Run dependency-free concurrency-contract tests on every native target.
int main()
{
    test_command_mailbox_is_bounded_fifo();
    test_telemetry_exchange_returns_coherent_latest_snapshot();
    return 0;
}
