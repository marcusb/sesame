if(CONFIG_WIFI_MW320)
    zephyr_library()
    zephyr_library_sources(
        wifi_mw320.c
        wifi_mw320_sdio.c
        wifi_mw320_cmd.c
    )
endif()
