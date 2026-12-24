add_library(pidpendulum_controller_core INTERFACE)
target_compile_features(pidpendulum_controller_core INTERFACE cxx_std_17)
target_include_directories(
  pidpendulum_controller_core
  INTERFACE
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
)
target_link_libraries(pidpendulum_controller_core INTERFACE pidpendulum_contracts)

if(BUILD_PYTHON_BINDINGS)
  # Select CMake's current FindPython implementation instead of pybind11's
  # deprecated compatibility finder. This branch is host-only and uses the
  # modern CMake supplied by Pixi, while Blue builds never enter it.
  set(PYBIND11_FINDPYTHON ON)
  find_package(pybind11 CONFIG REQUIRED)
  pybind11_add_module(
    pidpendulum_native_controller
    MODULE
    python/native_controller_bindings.cpp
  )
  target_link_libraries(
    pidpendulum_native_controller
    PRIVATE pidpendulum_controller_core
  )
  set_target_properties(
    pidpendulum_native_controller
    PROPERTIES
      OUTPUT_NAME "_pidpendulum_native_controller"
      LIBRARY_OUTPUT_DIRECTORY "${PROJECT_BINARY_DIR}/python"
  )
endif()

if(BUILD_TESTING)
  add_executable(controller_runtime_test tests/runtime_test.cpp)
  target_link_libraries(controller_runtime_test PRIVATE pidpendulum_controller_core)
  add_test(NAME controller_runtime_test COMMAND controller_runtime_test)

  add_executable(controller_runtime_engine_test tests/runtime_engine_test.cpp)
  target_link_libraries(controller_runtime_engine_test PRIVATE pidpendulum_controller_core)
  add_test(NAME controller_runtime_engine_test COMMAND controller_runtime_engine_test)

  add_executable(controller_scheduling_test tests/scheduling_test.cpp)
  target_link_libraries(controller_scheduling_test PRIVATE pidpendulum_controller_core)
  add_test(NAME controller_scheduling_test COMMAND controller_scheduling_test)

  add_executable(controller_supervision_test tests/supervision_test.cpp)
  target_link_libraries(controller_supervision_test PRIVATE pidpendulum_controller_core)
  add_test(NAME controller_supervision_test COMMAND controller_supervision_test)

  add_executable(controller_balance_test tests/balance_controller_test.cpp)
  target_link_libraries(controller_balance_test PRIVATE pidpendulum_controller_core)
  add_test(NAME controller_balance_test COMMAND controller_balance_test)

  add_executable(
    controller_nonlinear_state_estimator_test
    tests/nonlinear_state_estimator_test.cpp
  )
  target_link_libraries(
    controller_nonlinear_state_estimator_test
    PRIVATE pidpendulum_controller_core
  )
  add_test(
    NAME controller_nonlinear_state_estimator_test
    COMMAND controller_nonlinear_state_estimator_test
  )

  add_executable(
    controller_arm_position_excitation_test
    tests/arm_position_excitation_test.cpp
  )
  target_link_libraries(
    controller_arm_position_excitation_test PRIVATE pidpendulum_controller_core
  )
  add_test(
    NAME controller_arm_position_excitation_test
    COMMAND controller_arm_position_excitation_test
  )

  add_executable(
    controller_swing_up_test
    tests/swing_up_controller_test.cpp
  )
  target_link_libraries(
    controller_swing_up_test PRIVATE pidpendulum_controller_core
  )
  add_test(
    NAME controller_swing_up_test
    COMMAND controller_swing_up_test
  )
endif()
