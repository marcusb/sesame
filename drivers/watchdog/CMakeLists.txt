if(CONFIG_WATCHDOG_MW320)
    zephyr_library()
    zephyr_library_sources(wdt_mw320.c)
endif()
