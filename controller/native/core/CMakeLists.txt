add_library(pidpendulum_controller_core INTERFACE)
target_compile_features(pidpendulum_controller_core INTERFACE cxx_std_17)
target_include_directories(
  pidpendulum_controller_core
  INTERFACE
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
)
target_link_libraries(pidpendulum_controller_core INTERFACE pidpendulum_contracts)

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
endif()
