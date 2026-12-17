# Locate the vendor-provided Robot Control Library independently of its Debian
# package layout. The BeagleBoard image installs the umbrella header in
# /usr/include and the shared library in /usr/lib, but find_* keeps the example
# usable if a future image chooses a multiarch location.
find_path(ROBOTCONTROL_INCLUDE_DIR robotcontrol.h)
find_library(ROBOTCONTROL_LIBRARY robotcontrol)

if(NOT ROBOTCONTROL_INCLUDE_DIR OR NOT ROBOTCONTROL_LIBRARY)
  message(FATAL_ERROR "librobotcontrol headers and library are required")
endif()

# Keep this first hardware test deliberately self-contained: it verifies the
# compiler, linker, C++17 runtime, and librobotcontrol without pulling in the
# later IPC or controller components.
add_executable(hello_led main.cpp)
target_compile_features(hello_led PRIVATE cxx_std_17)
target_compile_options(hello_led PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(hello_led PRIVATE "${ROBOTCONTROL_INCLUDE_DIR}")
target_link_libraries(hello_led PRIVATE "${ROBOTCONTROL_LIBRARY}")
