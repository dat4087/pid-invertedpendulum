// Minimal native hardware smoke test for the BeagleBone Blue.
//
// This application intentionally has no Python, IPC, controller state machine,
// or real-time scheduling. Its only purpose is to prove that an ARM executable
// can link librobotcontrol and command a harmless board output before more
// complicated software is introduced.
#include <robotcontrol.h>

#include <chrono>
#include <cstdlib>
#include <iostream>
#include <thread>

namespace {

// A 250 ms on/off interval produces five visible flashes in 2.5 seconds while
// keeping the test short enough for repeated toolchain checks.
constexpr auto blink_interval = std::chrono::milliseconds{250};
constexpr int blink_count = 5;

// Centralize error handling around the hardware call. rc_led_set returns zero
// on success and a negative value when the sysfs-backed LED cannot be accessed.
bool set_green_led(const int value)
{
    if (rc_led_set(RC_LED_GREEN, value) == 0) {
        return true;
    }

    std::cerr << "Failed to control the green LED. Try running with sudo.\n";
    return false;
}

} // namespace

int main()
{
    std::cout << "Hello from BeagleBone Blue: blinking the green LED "
              << blink_count << " times.\n";

    for (int blink = 0; blink < blink_count; ++blink) {
        // Check both transitions. A failure to switch off is just as important
        // as a failure to switch on because safe outputs must be de-energized.
        if (!set_green_led(1)) {
            return EXIT_FAILURE;
        }
        std::this_thread::sleep_for(blink_interval);

        if (!set_green_led(0)) {
            return EXIT_FAILURE;
        }
        std::this_thread::sleep_for(blink_interval);
    }

    std::cout << "LED test complete.\n";
    return EXIT_SUCCESS;
}
