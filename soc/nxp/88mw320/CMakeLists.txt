zephyr_sources(soc.c)
zephyr_include_directories(.)

set(SOC_LINKER_SCRIPT ${ZEPHYR_BASE}/include/zephyr/arch/arm/cortex_m/scripts/linker.ld CACHE INTERNAL "")
if(CONFIG_CODE_DATA_RELOCATION AND CONFIG_XIP)
    zephyr_code_relocate(FILES ${CMAKE_CURRENT_SOURCE_DIR}/soc.c LOCATION RAM)
endif()
