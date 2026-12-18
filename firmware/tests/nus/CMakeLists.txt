# Tests for firmware/main's ZephyrNusStream, run on native_sim without the
# Bluetooth stack: the test provides the few Bluetooth functions the stream
# calls.
#   west twister -p native_sim -T firmware/tests

cmake_minimum_required(VERSION 3.20.0)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(wallckr_nus_tests LANGUAGES CXX)

set(MAIN_SRC ${CMAKE_CURRENT_LIST_DIR}/../../main/src)

add_subdirectory(../../lib wallckr_lib)
target_link_libraries(app PRIVATE wallckr_lib)

target_include_directories(app PRIVATE ${MAIN_SRC})

target_sources(app PRIVATE
    ${MAIN_SRC}/ZephyrNusStream.cpp
    src/fake_bluetooth.cpp
    src/test_nus_stream.cpp
)

# CONFIG_BT is off, so the Kconfig symbols the stream uses come from here:
# the device name main's prj.conf sets...
target_compile_definitions(app PRIVATE ETL_NO_STL CONFIG_BT_DEVICE_NAME="wallckr")
# ...and the connection callback section that CONFIG_BT_CONN would add.
zephyr_linker_sources(ROM_SECTIONS bt_conn_cb.ld)
