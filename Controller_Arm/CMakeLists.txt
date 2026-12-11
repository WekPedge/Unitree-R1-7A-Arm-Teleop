cmake_minimum_required(VERSION 3.16)
project(controller_arm LANGUAGES CXX)

add_library(controller_arm src/feetech.cpp)
target_compile_features(controller_arm PUBLIC cxx_std_17)
target_include_directories(controller_arm PUBLIC include)
target_compile_options(controller_arm PRIVATE -Wall -Wextra -Wpedantic)

add_executable(controller_arm_monitor src/monitor.cpp)
target_link_libraries(controller_arm_monitor PRIVATE controller_arm)
target_compile_options(controller_arm_monitor PRIVATE -Wall -Wextra -Wpedantic)

include(CTest)
if(BUILD_TESTING AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../test/controller_arm/test_pty.py")
  find_package(Python3 COMPONENTS Interpreter)
  if(Python3_Interpreter_FOUND)
    add_test(NAME feetech_pty COMMAND "${Python3_EXECUTABLE}" -B
      "${CMAKE_CURRENT_SOURCE_DIR}/../test/controller_arm/test_pty.py"
      $<TARGET_FILE:controller_arm_monitor>)
    add_test(NAME leader_mapping COMMAND "${Python3_EXECUTABLE}" -B
      "${CMAKE_CURRENT_SOURCE_DIR}/../test/controller_arm/test_mapping.py")
    add_test(NAME calibration_pty COMMAND "${Python3_EXECUTABLE}" -B
      "${CMAKE_CURRENT_SOURCE_DIR}/../test/controller_arm/test_calibration_pty.py"
      $<TARGET_FILE:controller_arm_monitor>)
    add_test(NAME leader_preview COMMAND "${Python3_EXECUTABLE}" -B
      "${CMAKE_CURRENT_SOURCE_DIR}/../test/controller_arm/test_preview.py")
    set_tests_properties(feetech_pty leader_mapping calibration_pty leader_preview PROPERTIES TIMEOUT 45)
  endif()
endif()
