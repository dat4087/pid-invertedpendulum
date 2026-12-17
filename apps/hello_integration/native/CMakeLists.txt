# The integration service is still a BeagleBone-only target because its native
# process owns the LED through librobotcontrol. Python communicates with that
# process and never loads the hardware library itself.
find_path(ROBOTCONTROL_INCLUDE_DIR robotcontrol.h)
find_library(ROBOTCONTROL_LIBRARY robotcontrol)

if(NOT ROBOTCONTROL_INCLUDE_DIR OR NOT ROBOTCONTROL_LIBRARY)
  message(FATAL_ERROR "librobotcontrol headers and library are required")
endif()

# std::thread implements the bounded blink delay and therefore requires the
# platform thread library explicitly, even when a particular linker would pull
# it in transitively.
find_package(Threads REQUIRED)

add_executable(hello_led_service main.cpp)
target_compile_features(hello_led_service PRIVATE cxx_std_17)
target_compile_options(hello_led_service PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(hello_led_service PRIVATE "${ROBOTCONTROL_INCLUDE_DIR}")
target_link_libraries(
  hello_led_service
  PRIVATE
    "${ROBOTCONTROL_LIBRARY}"
    Threads::Threads
)
