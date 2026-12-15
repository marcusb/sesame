if(CONFIG_POWER_DOMAIN_MW320)
    zephyr_library()
    zephyr_library_sources(pmu_mw320.c power_domain_mw320.c)
endif()
