add_library(
  pidpendulum_blue_runtime
  src/posix_runtime.cpp
  src/process_runtime.cpp
  src/characterization_recipe.cpp
  src/characterization_log.cpp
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

if(BUILD_BEAGLEBONE_APPS)
  find_library(ROBOTCONTROL_LIBRARY robotcontrol)
  if(NOT ROBOTCONTROL_LIBRARY)
    message(FATAL_ERROR "librobotcontrol is required for the M1 scope test")
  endif()
  add_library(pidpendulum_blue_sensor_api src/characterization_backend.cpp)
  target_compile_features(pidpendulum_blue_sensor_api PUBLIC cxx_std_17)
  target_include_directories(
    pidpendulum_blue_sensor_api
    PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include"
  )
  target_link_libraries(
    pidpendulum_blue_sensor_api
    PUBLIC pidpendulum_controller_core
    PRIVATE "${ROBOTCONTROL_LIBRARY}"
  )

  add_library(pidpendulum_blue_motor_backend src/motor_backend.cpp)
  target_compile_features(pidpendulum_blue_motor_backend PUBLIC cxx_std_17)
  target_include_directories(
    pidpendulum_blue_motor_backend
    PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include"
  )
  target_link_libraries(
    pidpendulum_blue_motor_backend
    PUBLIC pidpendulum_controller_core
    PRIVATE "${ROBOTCONTROL_LIBRARY}"
  )

  add_executable(
    pidpendulum_motor_scope_test
    src/motor_scope_test_main.cpp
  )
  target_link_libraries(
    pidpendulum_motor_scope_test
    PRIVATE
      pidpendulum_blue_motor_backend
      pidpendulum_blue_runtime
      Threads::Threads
      "${ROBOTCONTROL_LIBRARY}"
  )

  add_executable(
    pidpendulum_characterization_sensor_test
    src/characterization_sensor_test_main.cpp
  )

  add_executable(
    pidpendulum_pendulum_gap_capture
    src/pendulum_gap_capture_main.cpp
  )

  add_executable(
    pidpendulum_estimator_sensor_runtime
    src/estimator_sensor_runtime_main.cpp
  )

  add_executable(
    pidpendulum_supervised_sensor_runtime
    src/dry_run_main.cpp
  )

  add_executable(
    pidpendulum_hybrid_sensor_shadow_runtime
    src/dry_run_main.cpp
  )

  add_executable(
    pidpendulum_first_powered_hybrid_runtime
    src/dry_run_main.cpp
  )
  add_executable(
    pidpendulum_powered_hybrid_effective_v2_runtime
    src/dry_run_main.cpp
  )

  add_executable(
    pidpendulum_supervised_motor_standby_runtime
    src/dry_run_main.cpp
  )

  add_executable(
    pidpendulum_supervised_motor_excursion_runtime
    src/dry_run_main.cpp
  )
  target_compile_definitions(
    pidpendulum_supervised_motor_excursion_runtime
    PRIVATE PIDPENDULUM_MOTOR_EXCURSION_RUNTIME=1
  )
  target_compile_definitions(
    pidpendulum_supervised_motor_standby_runtime
    PRIVATE PIDPENDULUM_MOTOR_STANDBY_RUNTIME=1
  )
  target_compile_definitions(
    pidpendulum_supervised_sensor_runtime
    PRIVATE PIDPENDULUM_SENSOR_RUNTIME=1
  )
  target_compile_definitions(
    pidpendulum_hybrid_sensor_shadow_runtime
    PRIVATE PIDPENDULUM_HYBRID_SHADOW_RUNTIME=1
  )
  target_compile_definitions(
    pidpendulum_first_powered_hybrid_runtime
    PRIVATE PIDPENDULUM_HYBRID_POWERED_RUNTIME=1
  )
  target_compile_definitions(
    pidpendulum_powered_hybrid_effective_v2_runtime
    PRIVATE PIDPENDULUM_HYBRID_EFFECTIVE_V2_RUNTIME=1
  )

  add_executable(
    pidpendulum_runtime_characterize
    src/characterization_main.cpp
  )
  target_link_libraries(
    pidpendulum_runtime_characterize
    PRIVATE
      pidpendulum_blue_motor_backend
      pidpendulum_blue_sensor_api
      pidpendulum_blue_runtime
      Threads::Threads
      "${ROBOTCONTROL_LIBRARY}"
  )
  target_link_libraries(
    pidpendulum_characterization_sensor_test
    PRIVATE
      pidpendulum_blue_sensor_api
      "${ROBOTCONTROL_LIBRARY}"
  )
  target_link_libraries(
    pidpendulum_pendulum_gap_capture
    PRIVATE
      pidpendulum_blue_sensor_api
      "${ROBOTCONTROL_LIBRARY}"
  )
  target_link_libraries(
    pidpendulum_estimator_sensor_runtime
    PRIVATE
      pidpendulum_blue_sensor_api
      "${ROBOTCONTROL_LIBRARY}"
  )
  target_link_libraries(
    pidpendulum_supervised_sensor_runtime
    PRIVATE
      pidpendulum_blue_sensor_api
      pidpendulum_blue_runtime
      Threads::Threads
      "${ROBOTCONTROL_LIBRARY}"
  )
  target_link_libraries(
    pidpendulum_hybrid_sensor_shadow_runtime
    PRIVATE
      pidpendulum_blue_sensor_api
      pidpendulum_blue_runtime
      Threads::Threads
      "${ROBOTCONTROL_LIBRARY}"
  )
  target_link_libraries(
    pidpendulum_first_powered_hybrid_runtime
    PRIVATE
      pidpendulum_blue_motor_backend
      pidpendulum_blue_sensor_api
      pidpendulum_blue_runtime
      Threads::Threads
      "${ROBOTCONTROL_LIBRARY}"
  )
  target_link_libraries(
    pidpendulum_powered_hybrid_effective_v2_runtime
    PRIVATE
      pidpendulum_blue_motor_backend
      pidpendulum_blue_sensor_api
      pidpendulum_blue_runtime
      Threads::Threads
      "${ROBOTCONTROL_LIBRARY}"
  )
  target_link_libraries(
    pidpendulum_supervised_motor_standby_runtime
    PRIVATE
      pidpendulum_blue_motor_backend
      pidpendulum_blue_sensor_api
      pidpendulum_blue_runtime
      Threads::Threads
      "${ROBOTCONTROL_LIBRARY}"
  )
  target_link_libraries(
    pidpendulum_supervised_motor_excursion_runtime
    PRIVATE
      pidpendulum_blue_motor_backend
      pidpendulum_blue_sensor_api
      pidpendulum_blue_runtime
      Threads::Threads
      "${ROBOTCONTROL_LIBRARY}"
  )
endif()

if(BUILD_TESTING)
  add_executable(blue_motor_backend_test tests/motor_backend_test.cpp)
  target_link_libraries(blue_motor_backend_test PRIVATE pidpendulum_controller_core)
  target_include_directories(
    blue_motor_backend_test
    PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/include"
  )
  add_test(NAME blue_motor_backend_test COMMAND blue_motor_backend_test)

  add_executable(
    blue_characterization_backend_test
    tests/characterization_backend_test.cpp
  )
  target_link_libraries(
    blue_characterization_backend_test
    PRIVATE pidpendulum_controller_core
  )
  target_include_directories(
    blue_characterization_backend_test
    PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/include"
  )
  add_test(
    NAME blue_characterization_backend_test
    COMMAND blue_characterization_backend_test
  )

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
      "${PROJECT_SOURCE_DIR}/config/runtime/blue_powered_hybrid_effective_v2.yaml"
  )

  add_executable(
    blue_characterization_recipe_test
    tests/characterization_recipe_test.cpp
  )
  target_link_libraries(
    blue_characterization_recipe_test PRIVATE pidpendulum_blue_runtime
  )
  add_test(
    NAME blue_characterization_recipe_test
    COMMAND
      blue_characterization_recipe_test
      "${PROJECT_SOURCE_DIR}/config/motor_characterization/m1_initial_scope.yaml"
      "${PROJECT_SOURCE_DIR}/config/motor_characterization/m1_first_connected_candidate.yaml"
      "${PROJECT_SOURCE_DIR}/config/motor_characterization/m1_connected_step2.yaml"
      "${PROJECT_SOURCE_DIR}/config/motor_characterization/m1_connected_step3.yaml"
      "${PROJECT_SOURCE_DIR}/config/motor_characterization/m1_connected_reverse.yaml"
      "${PROJECT_SOURCE_DIR}/config/motor_characterization/m1_sweep_positive20.yaml"
      "${PROJECT_SOURCE_DIR}/config/motor_characterization/m1_sweep_negative20.yaml"
      "${PROJECT_SOURCE_DIR}/config/motor_characterization/m1_sweep_positive25.yaml"
      "${PROJECT_SOURCE_DIR}/config/motor_characterization/m1_sweep_negative25.yaml"
      "${PROJECT_SOURCE_DIR}/config/motor_characterization/m1_arm_position_qualification_positive.yaml"
      "${PROJECT_SOURCE_DIR}/config/motor_characterization/m1_arm_position_motion_boost.yaml"
      "${PROJECT_SOURCE_DIR}/config/motor_characterization/m1_attached_free_decay_capture.yaml"
      "${PROJECT_SOURCE_DIR}/config/motor_characterization/m1_attached_free_decay_medium.yaml"
      "${PROJECT_SOURCE_DIR}/config/motor_characterization/m1_manual_free_decay_10deg.yaml"
  )

  add_executable(
    blue_characterization_log_test
    tests/characterization_log_test.cpp
  )
  target_link_libraries(
    blue_characterization_log_test PRIVATE pidpendulum_blue_runtime
  )
  add_test(
    NAME blue_characterization_log_test
    COMMAND blue_characterization_log_test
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
