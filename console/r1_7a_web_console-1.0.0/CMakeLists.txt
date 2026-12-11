# r1_7a_web_console -- browser console for the official R1-7a SDK.
#
# 本工程只编译控制台本体（src/web_console.cpp）。ArmMotorBus 仍取自官方 SDK，
# 包里不保留第二份驱动代码，两边不会各改各的。
#
#   cmake -S . -B build -DR1_7A_SDK_DIR=/path/to/r1-7a_sdk-main
#   cmake --build build
#
# 默认使用工作区 algo/ 下与网页模型配套的七轴 SDK。

cmake_minimum_required(VERSION 3.16)
project(r1_7a_web_console CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_SOURCE_DIR}/bin)

# 构建期就写入安装期 rpath：否则 CMake 会把构建机的绝对路径也塞进 RUNPATH，
# 交付出去既无用又暴露内部目录结构。
set(CMAKE_BUILD_WITH_INSTALL_RPATH TRUE)

find_package(Threads REQUIRED)

# ----- 官方 SDK（只借 include/ 与 src/arm_motor_bus.cpp） -----
if(NOT R1_7A_SDK_DIR)
  foreach(cand "${CMAKE_CURRENT_SOURCE_DIR}/../../algo"
               "${CMAKE_CURRENT_SOURCE_DIR}/../r1-7a_sdk-main"
               "${CMAKE_CURRENT_SOURCE_DIR}/r1-7a_sdk-main")
    if(EXISTS "${cand}/include/arm_motor_bus.h")
      set(R1_7A_SDK_DIR "${cand}")
      break()
    endif()
  endforeach()
endif()

if(NOT R1_7A_SDK_DIR OR NOT EXISTS "${R1_7A_SDK_DIR}/include/arm_motor_bus.h")
  message(FATAL_ERROR
    "找不到官方 SDK 的 include/arm_motor_bus.h。\n"
    "请指定：cmake -S . -B build -DR1_7A_SDK_DIR=<r1-7a_sdk-main 的绝对路径>")
endif()
message(STATUS "官方 SDK: ${R1_7A_SDK_DIR}")

# ----- 预编译 motor_controller（随本包分发，目录名与官方 SDK 一致） -----
if(R1_7A_PLATFORM)
  set(PLATFORM "${R1_7A_PLATFORM}")
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64")
  set(PLATFORM "aarch64")
else()
  set(PLATFORM "x86")
endif()

set(MC_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/thirdparty/motor_controller")
if(NOT EXISTS "${MC_ROOT}/lib/${PLATFORM}/libmotor_controller.so")
  message(FATAL_ERROR
    "本包没有 ${PLATFORM} 平台的 motor_controller 库：${MC_ROOT}/lib/${PLATFORM}\n"
    "可从官方 SDK 的 thirdparty/motor_controller/lib/ 下对应目录复制过来。")
endif()

add_executable(r1_7a_web
  src/web_console.cpp
  ${R1_7A_SDK_DIR}/src/arm_motor_bus.cpp
)

target_include_directories(r1_7a_web PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/src
  ${R1_7A_SDK_DIR}/include
  ${MC_ROOT}/include
)

target_link_libraries(r1_7a_web PRIVATE
  "${MC_ROOT}/lib/${PLATFORM}/libmotor_controller.so"
  Threads::Threads
)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(r1_7a_web PRIVATE -Wall -Wextra)
endif()

# 包会被解到任意目录，运行库搜索路径必须相对 $ORIGIN。
set_target_properties(r1_7a_web PROPERTIES
  BUILD_RPATH "$ORIGIN/../thirdparty/motor_controller/lib/${PLATFORM}"
  INSTALL_RPATH "$ORIGIN/../thirdparty/motor_controller/lib/${PLATFORM}"
)
