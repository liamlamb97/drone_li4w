cmake_minimum_required(VERSION 3.16)
project(drone_li4w CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()

option(DRONE_WITH_GZ "Build Gazebo HAL and drone_sim (needs gz-transport13)" OFF)
option(DRONE_TESTS "Build unit tests (needs GoogleTest)" ON)
option(DRONE_SANITIZE "Build with AddressSanitizer + UBSan" OFF)

add_compile_options(-Wall -Wextra -Wpedantic -Werror -Wshadow -Wconversion -Wno-sign-conversion)
if(DRONE_SANITIZE)
  add_compile_options(-fsanitize=address,undefined -fno-omit-frame-pointer)
  add_link_options(-fsanitize=address,undefined)
endif()

# Lõi thuật toán: không gọi hệ điều hành, test được ở mọi nơi.
add_library(drone_core STATIC
  src/core/estimator.cpp
  src/core/altitude_estimator.cpp
  src/core/altitude_controller.cpp
  src/core/attitude_controller.cpp
  src/core/rate_controller.cpp
  src/core/mixer.cpp
  src/core/pilot_mapper.cpp
  src/core/flight_state_machine.cpp
  src/core/safety_gate.cpp
  src/core/flight_loop.cpp
)
target_include_directories(drone_core PUBLIC src)

# Phần dùng chung cho mọi chương trình chạy thật: Linux HAL, config, log.
add_library(drone_app STATIC
  src/hal/linux/joystick.cpp
  src/hal/linux/serial_port.cpp
  src/hal/linux/bno055_protocol.cpp
  src/hal/linux/bno055_imu.cpp
  src/hal/linux/dronecan_protocol.cpp
  src/hal/linux/socketcan.cpp
  src/hal/fake/scripted_pilot.cpp
  src/app/config.cpp
  src/app/logger.cpp
  src/app/joy_motor_test.cpp
)
target_link_libraries(drone_app PUBLIC drone_core)
find_package(Threads REQUIRED)
target_link_libraries(drone_app PUBLIC Threads::Threads)

# Chương trình trên Pi: IMU thật, chưa có motor.
add_executable(drone_pi src/app/main_pi.cpp)
target_link_libraries(drone_pi PRIVATE drone_app)

# Làm quen từng ESC DroneCAN qua can0: quét, đọc thông tin, đặt node ID / esc_index.
add_executable(esc_tool src/app/main_esc_tool.cpp)
target_link_libraries(esc_tool PRIVATE drone_app)

if(DRONE_WITH_GZ)
  find_package(gz-transport13 REQUIRED)
  find_package(gz-msgs10 REQUIRED)
  # gz-msgs dùng protobuf, header của nó không sạch với các cờ cảnh báo của ta.
  add_library(drone_gz STATIC src/hal/gz/gz_world.cpp)
  target_compile_options(drone_gz PRIVATE -Wno-conversion -Wno-shadow -Wno-pedantic)
  target_link_libraries(drone_gz PUBLIC drone_core gz-transport13::core gz-msgs10::core)

  add_executable(drone_sim src/app/main_sim.cpp)
  target_link_libraries(drone_sim PRIVATE drone_app drone_gz)
endif()

if(DRONE_TESTS)
  find_package(GTest REQUIRED)
  enable_testing()
  add_executable(unit_tests
    tests/unit/test_math.cpp
    tests/unit/test_mixer.cpp
    tests/unit/test_pilot_mapper.cpp
    tests/unit/test_safety_gate.cpp
    tests/unit/test_flight_state_machine.cpp
    tests/unit/test_estimator.cpp
    tests/unit/test_altitude.cpp
    tests/unit/test_rate_controller.cpp
    tests/unit/test_flight_loop.cpp
    tests/unit/test_config.cpp
    tests/unit/test_bno055.cpp
    tests/unit/test_dronecan.cpp
    tests/unit/test_joy_motor_test.cpp
  )
  target_link_libraries(unit_tests PRIVATE drone_app GTest::gtest_main)
  target_compile_definitions(unit_tests PRIVATE DRONE_SOURCE_DIR="${CMAKE_SOURCE_DIR}")
  include(GoogleTest)
  gtest_discover_tests(unit_tests)
endif()
