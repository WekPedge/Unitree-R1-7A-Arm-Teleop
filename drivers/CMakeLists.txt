cmake_minimum_required(VERSION 3.18)
project(r1_arm_driver LANGUAGES C CXX)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(Threads REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/JointCommand.msg"
  "msg/JointFeedback.msg"
  "srv/Transition.srv"
  DEPENDENCIES builtin_interfaces)

set(R1_SDK_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../SDK/r1-7a_sdk" CACHE PATH "Unitree r1-dex-1 SDK")
if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|amd64)$")
  set(MOTOR_ARCH x86)
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm64)$")
  set(MOTOR_ARCH aarch64)
else()
  message(FATAL_ERROR "The Unitree motor_controller library does not support ${CMAKE_SYSTEM_PROCESSOR}")
endif()
set(MOTOR_DIR "${R1_SDK_DIR}/thirdparty/motor_controller")
set(MOTOR_LIBRARY "${MOTOR_DIR}/lib/${MOTOR_ARCH}/libmotor_controller.so.0")
if(NOT EXISTS "${MOTOR_LIBRARY}" AND EXISTS "${MOTOR_LIBRARY}.1.0")
  # The packaged SDK can contain only the versioned file, without its SONAME link.
  string(APPEND MOTOR_LIBRARY ".1.0")
endif()
if(NOT EXISTS "${MOTOR_LIBRARY}")
  message(FATAL_ERROR "Unitree motor_controller library missing: ${MOTOR_LIBRARY}")
endif()

include(cmake/InstrumentSdk.cmake)
set(SDK_OVERLAY "${CMAKE_CURRENT_BINARY_DIR}/sdk_overlay")
r1_arm_instrument_sdk("${R1_SDK_DIR}" "${SDK_OVERLAY}")

add_executable(arm_driver
  src/arm_driver.cpp
  src/backend.cpp
  "${SDK_OVERLAY}/arm_motor_bus.cpp")
target_compile_features(arm_driver PRIVATE cxx_std_17)
target_compile_options(arm_driver PRIVATE -Wall -Wextra)
target_include_directories(arm_driver PRIVATE
  include "${SDK_OVERLAY}" "${MOTOR_DIR}/include"
  "${R1_SDK_DIR}/thirdparty/dex-1/include")
ament_target_dependencies(arm_driver ament_index_cpp rclcpp)
rosidl_get_typesupport_target(cpp_typesupport ${PROJECT_NAME} rosidl_typesupport_cpp)
target_link_libraries(arm_driver "${cpp_typesupport}" Threads::Threads "${MOTOR_LIBRARY}")
set_target_properties(arm_driver PROPERTIES INSTALL_RPATH "$ORIGIN;$ORIGIN/..")

install(TARGETS arm_driver DESTINATION lib/${PROJECT_NAME})
get_filename_component(MOTOR_LIBRARY_REAL "${MOTOR_LIBRARY}" REALPATH)
install(FILES "${MOTOR_LIBRARY_REAL}" DESTINATION lib/${PROJECT_NAME} RENAME libmotor_controller.so.0)
install(FILES "${R1_SDK_DIR}/config/joint_calib_right.txt" DESTINATION share/${PROJECT_NAME}/config)
install(FILES "${R1_SDK_DIR}/LICENSE" DESTINATION share/${PROJECT_NAME} RENAME UNITREE_LICENSE)

if(BUILD_TESTING)
  enable_testing()
  add_executable(test_support_hold tests/support_hold.cpp)
  target_compile_features(test_support_hold PRIVATE cxx_std_17)
  target_include_directories(test_support_hold PRIVATE include "${SDK_OVERLAY}")
  add_test(NAME support_hold COMMAND test_support_hold)
  add_executable(test_j6_startup tests/j6_startup.cpp)
  target_compile_features(test_j6_startup PRIVATE cxx_std_17)
  target_include_directories(test_j6_startup PRIVATE include "${SDK_OVERLAY}")
  add_test(NAME j6_startup COMMAND test_j6_startup)
endif()

install(FILES include/r1_arm_driver/gravity_command.hpp include/r1_arm_driver/gripper_force.hpp DESTINATION include/r1_arm_driver/r1_arm_driver)
ament_export_include_directories(include/r1_arm_driver)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
