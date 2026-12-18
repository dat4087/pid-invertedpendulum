add_library(
  pidpendulum_blue_runtime
  src/posix_runtime.cpp
  src/process_runtime.cpp
  src/supervisor_ipc.cpp
)
find_package(Threads REQUIRED)
target_compile_features(pidpendulum_blue_runtime PUBLIC cxx_std_17)
target_include_directories(
  pidpendulum_blue_runtime
  PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
)
target_link_libraries(
  pidpendulum_blue_runtime
  PUBLIC pidpendulum_controller_core
  PRIVATE Threads::Threads
)

add_executable(pidpendulum_runtime_dry_run src/dry_run_main.cpp)
target_link_libraries(
  pidpendulum_runtime_dry_run
  PRIVATE pidpendulum_blue_runtime Threads::Threads
)

if(BUILD_TESTING)
  add_executable(blue_posix_runtime_test tests/posix_runtime_test.cpp)
  target_link_libraries(blue_posix_runtime_test PRIVATE pidpendulum_blue_runtime)
  add_test(NAME blue_posix_runtime_test COMMAND blue_posix_runtime_test)

  add_executable(blue_process_runtime_test tests/process_runtime_test.cpp)
  target_link_libraries(blue_process_runtime_test PRIVATE pidpendulum_blue_runtime)
  add_test(
    NAME blue_process_runtime_test
    COMMAND
      blue_process_runtime_test
      "${PROJECT_SOURCE_DIR}/config/runtime/blue_dry_run.yaml"
  )

  add_test(
    NAME blue_runtime_dry_run_test
    COMMAND
      pidpendulum_runtime_dry_run
      --ticks 3
      --lock "${CMAKE_CURRENT_BINARY_DIR}/dry-run-owner.lock"
      --socket "/tmp/pidpendulum-runtime-ctest.sock"
  )

  add_executable(blue_runtime_signal_test tests/dry_run_signal_test.cpp)
  add_test(
    NAME blue_runtime_signal_test
    COMMAND
      blue_runtime_signal_test
      $<TARGET_FILE:pidpendulum_runtime_dry_run>
  )
endif()
