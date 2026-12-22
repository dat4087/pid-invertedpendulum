cmake_minimum_required(VERSION 3.13)

# Keep the project baseline compatible with the CMake 3.13 package supplied by
# the reproduced Debian Buster BeagleBone image. All current native examples
# are C++ and build directly on the ARM board rather than cross-compiling.
project(pid_inverted_pendulum LANGUAGES CXX)

include(CTest)

# Python bindings are a host-simulation tool, not a dependency of the Blue's
# native runtime. Host task configuration enables them explicitly; direct Blue
# builds leave the option off and therefore require neither Python headers nor
# pybind11.
option(BUILD_PYTHON_BINDINGS "Build host Python adapters for native control" OFF)

# Define the hardware option before adding the runtime directory because that
# directory conditionally builds the librobotcontrol M1 backend. Host tasks
# override it explicitly; native Linux builds include hardware tools by default.
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
  option(BUILD_BEAGLEBONE_APPS "Build BeagleBone Blue hardware applications" ON)
else()
  option(BUILD_BEAGLEBONE_APPS "Build BeagleBone Blue hardware applications" OFF)
endif()

# Hardware-independent contracts and controller interfaces build on every
# platform. This makes the Mac build exercise the exact headers consumed by the
# BeagleBone daemon rather than maintaining a second host-only definition.
add_subdirectory(contracts/native)
add_subdirectory(controller/native/core)
add_subdirectory(hardware/beaglebone_blue/runtime)

if(BUILD_TESTING)
  add_subdirectory(contracts/tests/native)
endif()

if(BUILD_BEAGLEBONE_APPS)
  # The apps intentionally progress from direct hardware access, to a simple
  # Python/native boundary, to the representative 200 Hz service architecture.
  add_subdirectory(apps/hello_led)
  add_subdirectory(apps/hello_integration/native)
  add_subdirectory(apps/control_loop_hello/native)
endif()
