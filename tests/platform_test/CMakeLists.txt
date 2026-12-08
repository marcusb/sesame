cmake_minimum_required(VERSION 3.20.0)

set(BOARD_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/../.. CACHE PATH "board root")
set(SOC_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/../.. CACHE PATH "soc root")
set(DTS_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/../.. CACHE PATH "dts root")
set(MW320_SDK_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../../mw320_sdk CACHE PATH "MW320 SDK directory")
list(APPEND ZEPHYR_EXTRA_MODULES ${CMAKE_CURRENT_SOURCE_DIR}/../../modules/mw320_sdk)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(platform_test LANGUAGES C)

target_sources(app PRIVATE
    src/main.c
    src/test_bbram.c
    src/test_clock_control.c
    src/test_counter.c
    src/test_entropy.c
    src/test_flash.c
    src/test_gpio.c
    src/test_pinctrl.c
    src/test_uart.c
    src/test_wdt.c
)
