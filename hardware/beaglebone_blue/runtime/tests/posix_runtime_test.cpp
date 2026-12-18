#include <pidpendulum/posix_runtime.hpp>

#include <unistd.h>

#include <cassert>
#include <cerrno>
#include <cstdint>
#include <string>

namespace {

using namespace pidpendulum;

// The real monotonic adapter must return increasing nonnegative time and honor
// a short absolute deadline without depending on wall-clock synchronization.
void test_posix_clock_reads_and_waits_monotonically()
{
    PosixMonotonicClock clock;
    const std::int64_t before = clock.now_ns();
    assert(before >= 0);
    assert(clock.sleep_until_ns(before + 1'000'000) ==
           ClockWaitStatus::released);
    assert(clock.now_ns() >= before + 1'000'000);
}

// Two separately opened descriptors must not own the backend lock together;
// releasing the first owner must permit a later explicit acquisition.
void test_process_lock_enforces_single_owner_and_releases_cleanly()
{
    const std::string path =
        "/tmp/pidpendulum-runtime-lock-test-" + std::to_string(getpid());
    unlink(path.c_str());
    ProcessOwnerLock first;
    ProcessOwnerLock second;
    assert(first.acquire(path));
    assert(first.owns_lock());
    assert(!second.acquire(path));
    assert(second.last_error() == EWOULDBLOCK || second.last_error() == EAGAIN);
    first.release();
    assert(second.acquire(path));
    second.release();
    assert(unlink(path.c_str()) == 0);
}

} // namespace

// Exercise the exact POSIX APIs available on both the Mac host and Blue target.
int main()
{
    test_posix_clock_reads_and_waits_monotonically();
    test_process_lock_enforces_single_owner_and_releases_cleanly();
    return 0;
}
