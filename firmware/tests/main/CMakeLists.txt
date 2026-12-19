# Tests for firmware/main's Zephyr adapters, run on native_sim against
# Zephyr's emulated drivers:
#   west twister -p native_sim -T firmware/tests

cmake_minimum_required(VERSION 3.20.0)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(wallckr_main_tests LANGUAGES CXX)

set(MAIN_SRC ${CMAKE_CURRENT_LIST_DIR}/../../main/src)

add_subdirectory(../../lib wallckr_lib)
target_link_libraries(app PRIVATE wallckr_lib)

target_include_directories(app PRIVATE ${MAIN_SRC})

target_sources(app PRIVATE
    ${MAIN_SRC}/ZephyrAnalogSensors.cpp
    ${MAIN_SRC}/ZephyrMotorController.cpp
    ${MAIN_SRC}/ZephyrRobotIndicators.cpp
    ${MAIN_SRC}/ZephyrSteeringServo.cpp
    ${MAIN_SRC}/ZephyrUltrasonicSensor.cpp
    ${MAIN_SRC}/ZephyrWheelEncoder.cpp
    src/log_module.cpp
    src/test_analog_sensors.cpp
    src/test_motion_adapters.cpp
    src/test_robot_indicators.cpp
    src/test_ultrasonic_sensor.cpp
    src/test_wheel_encoder.cpp
)

# The minimal C++ library has no STL headers; ETL must not reach for them.
target_compile_definitions(app PRIVATE ETL_NO_STL)
