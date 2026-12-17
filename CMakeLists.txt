cmake_minimum_required(VERSION 3.13)

project(pid_inverted_pendulum LANGUAGES CXX)

if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
  option(BUILD_BEAGLEBONE_APPS "Build BeagleBone Blue hardware applications" ON)
else()
  option(BUILD_BEAGLEBONE_APPS "Build BeagleBone Blue hardware applications" OFF)
endif()

if(BUILD_BEAGLEBONE_APPS)
  add_subdirectory(apps/hello_led)
  add_subdirectory(apps/hello_integration/native)
  add_subdirectory(apps/control_loop_hello/native)
endif()
