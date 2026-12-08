if(CONFIG_WIFI_MW320)

if(NOT DEFINED MW320_SDK_DIR)
    get_filename_component(MW320_SDK_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../../../mw320_sdk ABSOLUTE)
endif()

set(MW320_WIFI_DIR ${MW320_SDK_DIR}/middleware/wifi)

file(GLOB MW320_WIFIDRIVER_SRCS
    ${MW320_WIFI_DIR}/wifidriver/*.c
)
list(REMOVE_ITEM MW320_WIFIDRIVER_SRCS
    ${MW320_WIFI_DIR}/wifidriver/mlan_sdio.c
)

target_sources(app PRIVATE
    wifi_mw320.c
    os_zephyr.c
    sdio_zephyr_shim.c
    ${MW320_WIFIDRIVER_SRCS}
    ${MW320_WIFI_DIR}/wlcmgr/wlan.c
    ${MW320_WIFI_DIR}/wlcmgr/wlan_txpwrlimit_cfg.c
)

# Use Zephyr's port of the OS abstractions and SDHC shim
target_include_directories(app PRIVATE
    os_zephyr
    ${MW320_WIFI_DIR}/incl
    ${MW320_WIFI_DIR}/incl/port/os
    ${MW320_WIFI_DIR}/incl/wlcmgr
    ${MW320_WIFI_DIR}/incl/wifidriver
    ${MW320_WIFI_DIR}/wifidriver
    ${MW320_WIFI_DIR}/wifidriver/incl
)

target_compile_options(app PRIVATE
    -DSD8801
    -DSDIO_ENABLED
    -include ${CMAKE_CURRENT_SOURCE_DIR}/os_zephyr/wm_os.h
)

endif()
