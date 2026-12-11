cmake_minimum_required(VERSION 3.16)
project(r1_terminal_control LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(urdfdom_headers REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(r1_arm_driver REQUIRED)

# The build wrapper extracts the SDK URDF before every build. Stage the workspace
# description alongside those meshes before the wrapper generates the MuJoCo view.
set(robot_description "R1-7a-DEX1-R-2")
set(staged_urdf_dir "${CMAKE_CURRENT_SOURCE_DIR}/.deps/model/${robot_description}/urdf")
add_custom_target(stage_workspace_urdf ALL
    COMMAND "${CMAKE_COMMAND}" -E make_directory "${staged_urdf_dir}"
    COMMAND "${CMAKE_COMMAND}" -E copy_if_different
        "${CMAKE_CURRENT_SOURCE_DIR}/../urdf/urdf/${robot_description}.urdf"
        "${staged_urdf_dir}/${robot_description}.urdf"
    VERBATIM)

# The driver's position limits are private to arm_driver.cpp.
set(driver_source "${CMAKE_CURRENT_SOURCE_DIR}/../drivers/src/arm_driver.cpp")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${driver_source}")
file(READ "${driver_source}" driver_code)
set(position_limits "")
foreach(name IN ITEMS kMinQ kMaxQ)
  string(REGEX MATCH "constexpr JointValues ${name}[ \t\r\n]*\\{[^}]+\\};" declaration "${driver_code}")
  if(NOT declaration)
    message(FATAL_ERROR "Cannot read ${name} from ${driver_source}")
  endif()
  string(APPEND position_limits "${declaration}\n")
endforeach()
file(GENERATE OUTPUT "${CMAKE_CURRENT_BINARY_DIR}/driver_position_limits.hpp" CONTENT
"#pragma once
#include <array>
namespace r1_terminal_control {
using JointValues = std::array<double, 8>;
${position_limits}}
")

set(PINOCCHIO_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/.deps/pinocchio" CACHE PATH
    "Pinocchio 4.1 headers and libraries")
set(PINOCCHIO_COMPAT_DIR "${PINOCCHIO_ROOT}/lib" CACHE PATH
    "Compatibility libraries required by the Pinocchio parser")
set(pinocchio_libdir "${PINOCCHIO_ROOT}/lib")
set(pinocchio_libraries
    "${pinocchio_libdir}/libpinocchio_default.so.4.1.0"
    "${pinocchio_libdir}/libpinocchio_parsers.so.4.1.0"
    "${PINOCCHIO_COMPAT_DIR}/libboost_filesystem.so.1.74.0"
    "${PINOCCHIO_COMPAT_DIR}/liburdfdom_model.so.3.0")
foreach(path IN LISTS pinocchio_libraries)
  if(NOT EXISTS "${path}")
    message(FATAL_ERROR "Missing local Pinocchio component: ${path}. Prepare Terminal_Control dependencies before building.")
  endif()
endforeach()

add_library(terminal_kinematics STATIC src/kinematics.cpp)
target_compile_features(terminal_kinematics PUBLIC cxx_std_17)
target_include_directories(terminal_kinematics PUBLIC include PRIVATE "${CMAKE_CURRENT_BINARY_DIR}")
target_include_directories(terminal_kinematics SYSTEM PRIVATE "${PINOCCHIO_ROOT}/include")
target_compile_definitions(terminal_kinematics PRIVATE
    BOOST_MPL_LIMIT_LIST_SIZE=30 BOOST_MPL_LIMIT_VECTOR_SIZE=30
    BOOST_MPL_CFG_NO_PREPROCESSED_HEADERS BOOST_FUSION_INVOKE_MAX_ARITY=12)
target_compile_options(terminal_kinematics PRIVATE -Wall -Wextra)
target_link_libraries(terminal_kinematics PUBLIC Eigen3::Eigen PRIVATE urdfdom_headers::urdfdom_headers)

add_executable(terminal_control_node src/terminal_control_node.cpp)
target_compile_options(terminal_control_node PRIVATE -Wall -Wextra)
ament_target_dependencies(terminal_control_node rclcpp geometry_msgs sensor_msgs std_msgs std_srvs r1_arm_driver)
# Keep the parser's two legacy dependencies direct: its own RUNPATH does not
# include our private directory.
target_link_libraries(terminal_control_node terminal_kinematics
    "-Wl,--push-state,--no-as-needed" ${pinocchio_libraries} "-Wl,--pop-state")
target_link_options(terminal_control_node PRIVATE "-Wl,--disable-new-dtags")
set_target_properties(terminal_control_node PROPERTIES
    BUILD_RPATH "${pinocchio_libdir};${PINOCCHIO_COMPAT_DIR}"
    INSTALL_RPATH "${pinocchio_libdir};${PINOCCHIO_COMPAT_DIR}")
install(TARGETS terminal_control_node DESTINATION lib/${PROJECT_NAME})
if(BUILD_TESTING)
  enable_testing()
  add_executable(test_startup_return tests/startup_return.cpp)
  target_compile_features(test_startup_return PRIVATE cxx_std_17)
  target_include_directories(test_startup_return PRIVATE include)
  add_test(NAME startup_return COMMAND test_startup_return)
endif()
ament_package()
