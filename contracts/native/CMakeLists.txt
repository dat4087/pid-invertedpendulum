add_library(pidpendulum_contracts INTERFACE)
target_compile_features(pidpendulum_contracts INTERFACE cxx_std_17)
target_include_directories(
  pidpendulum_contracts
  INTERFACE
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
)
