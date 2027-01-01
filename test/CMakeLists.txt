# いまの制御を PC で動かすテスト。本物の src/ を、偽の FreeRTOS、CAN、UART、モータ、サーボにつなぐ
#   cmake -S test -B build/host_test -G Ninja && cmake --build build/host_test && ctest --test-dir build/host_test --output-on-failure
cmake_minimum_required(VERSION 3.16)
project(gamma_turret_fw_test CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
# 出力を 1 ビットまで比べるので、最適化と浮動小数点の扱いを固定する
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O2 -ffp-contract=off")

include(FetchContent)
FetchContent_Declare(
  googletest
  URL https://github.com/google/googletest/archive/refs/tags/v1.15.2.zip
)
set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(googletest)
find_package(Threads REQUIRED)

set(FW_DIR ${CMAKE_CURRENT_SOURCE_DIR}/..)
set(FW_SRC_DIR ${FW_DIR}/src CACHE PATH "テストするソースの場所")
file(GLOB RABCL_SRCS CONFIGURE_DEPENDS ${FW_DIR}/components/rabcl/src/*/*.cpp)

add_executable(gamma_turret_fw_test
  ${FW_SRC_DIR}/can_sched.cpp
  ${FW_SRC_DIR}/comm.cpp
  ${FW_SRC_DIR}/control.cpp
  ${FW_SRC_DIR}/feeder_task.cpp
  ${FW_SRC_DIR}/servo_bus.cpp
  ${RABCL_SRCS}
  fakes/fake_io.cpp
  fakes/fake_motor.cpp
  fakes/fake_rtos.cpp
  fakes/fake_servo.cpp
  firmware_rig.cpp
  scenarios.cpp
  trace.cpp
  test_baseline.cpp
  test_rig.cpp
  test_scenarios.cpp
)
# fakes を先頭に置き、本物のヘッダの代わりにする。ここに無いものは rabcl_esp32 のテストの偽物を使う
target_include_directories(gamma_turret_fw_test PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}
  ${CMAKE_CURRENT_SOURCE_DIR}/fakes
  ${FW_DIR}/components/rabcl_esp32/test/fakes
  ${FW_SRC_DIR}
  ${FW_DIR}/components/rabcl/include
  ${FW_DIR}/components/rabcl_esp32/include
)
target_compile_definitions(gamma_turret_fw_test PRIVATE
  BASELINE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/baseline"
  TRACE_DIR="${CMAKE_CURRENT_BINARY_DIR}/trace"
)
target_compile_options(gamma_turret_fw_test PRIVATE -Wall -Wextra)
target_link_libraries(gamma_turret_fw_test PRIVATE GTest::gtest_main Threads::Threads)

enable_testing()
include(GoogleTest)
gtest_discover_tests(gamma_turret_fw_test)
