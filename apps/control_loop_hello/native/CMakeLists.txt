# The control-loop example is split into an entry point, an IPC component, and
# a deterministic loop/backend component to match the intended production
# layering. Only this native target links the board hardware library.
find_path(ROBOTCONTROL_INCLUDE_DIR robotcontrol.h)
find_library(ROBOTCONTROL_LIBRARY robotcontrol)

if(NOT ROBOTCONTROL_INCLUDE_DIR OR NOT ROBOTCONTROL_LIBRARY)
  message(FATAL_ERROR "librobotcontrol headers and library are required")
endif()

find_package(Threads REQUIRED)

add_executable(
  control_loop_hello_service
  main.cpp
  control_loop.cpp
  ipc_server.cpp
)
# C++17 supplies std::atomic, std::thread, and the language/runtime baseline
# selected for the future controller. Warnings are enabled for every build so
# ARM-specific conversions are caught during native compilation.
target_compile_features(control_loop_hello_service PRIVATE cxx_std_17)
target_compile_options(
  control_loop_hello_service
  PRIVATE
    -Wall
    -Wextra
    -Wpedantic
)
target_include_directories(
  control_loop_hello_service
  PRIVATE
    "${ROBOTCONTROL_INCLUDE_DIR}"
)
target_link_libraries(
  control_loop_hello_service
  PRIVATE
    pidpendulum_controller_core
    "${ROBOTCONTROL_LIBRARY}"
    Threads::Threads
)
