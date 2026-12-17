add_library(pidpendulum_controller_core INTERFACE)
target_compile_features(pidpendulum_controller_core INTERFACE cxx_std_17)
target_include_directories(
  pidpendulum_controller_core
  INTERFACE
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
)
target_link_libraries(pidpendulum_controller_core INTERFACE pidpendulum_contracts)
