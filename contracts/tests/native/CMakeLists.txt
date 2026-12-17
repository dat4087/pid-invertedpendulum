add_executable(contract_native_test contract_test.cpp)
target_compile_options(contract_native_test PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(
  contract_native_test
  PRIVATE
    pidpendulum_contracts
    pidpendulum_controller_core
)
add_test(NAME contract_native_test COMMAND contract_native_test)
