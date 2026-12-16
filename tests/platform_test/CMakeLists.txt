cmake_minimum_required(VERSION 3.20.0)

set(BOARD_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/../.. CACHE PATH "board root")
set(SOC_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/../.. CACHE PATH "soc root")
set(DTS_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/../.. CACHE PATH "dts root")
list(APPEND ZEPHYR_EXTRA_MODULES ${CMAKE_CURRENT_SOURCE_DIR}/../..)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(platform_test LANGUAGES C)

target_sources(app PRIVATE
    src/main.c
    src/test_bbram.c
    src/test_clock_control.c
    src/test_counter.c
    src/test_crc.c
    src/test_crypto.c
    src/test_dma.c
    src/test_entropy.c
    src/test_flash.c
    src/test_gpio.c
    src/test_pinctrl.c
    src/test_pm.c
    src/test_power_domain.c
    src/test_reset.c
    src/test_retained_mem.c
    src/test_sdhc.c
    src/test_uart.c
    src/test_wdt.c
    src/test_wifi.c
    ../../drivers/wifi/mw320/wifi_mw320_sdio.c
    ../../drivers/wifi/mw320/wifi_mw320_cmd.c
)

target_include_directories(app PRIVATE
    ../../drivers/wifi/mw320
)

zephyr_code_relocate(
    FILES
        src/test_crypto.c
        src/test_dma.c
        src/test_flash.c
        src/test_pinctrl.c
    LOCATION SRAM1
    NOKEEP
)
