#include <robotcontrol.h>

#include <chrono>
#include <cstdlib>
#include <iostream>
#include <thread>

namespace {

constexpr auto blink_interval = std::chrono::milliseconds{250};
constexpr int blink_count = 5;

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
