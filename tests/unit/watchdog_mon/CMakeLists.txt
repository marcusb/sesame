cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(test_watchdog_mon)

set(ROOT_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../../..)

target_sources(app PRIVATE
    ${ROOT_DIR}/src/watchdog_mon.c
    test_watchdog_mon.c
)

target_include_directories(app PRIVATE
    ${ROOT_DIR}/include
)
