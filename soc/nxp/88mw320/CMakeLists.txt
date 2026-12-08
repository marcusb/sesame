if(NOT DEFINED MW320_SDK_DIR)
    get_filename_component(MW320_SDK_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../../../mw320_sdk ABSOLUTE)
endif()

zephyr_sources(soc.c)
zephyr_include_directories(.)
zephyr_include_directories(${MW320_SDK_DIR}/devices/88MW320)
zephyr_include_directories(${MW320_SDK_DIR}/devices/88MW320/drivers)

zephyr_compile_definitions(CPU_88MW320_A0_NAPC)
zephyr_compile_definitions(SERIAL_PORT_TYPE_UART=1)

set(SOC_LINKER_SCRIPT ${ZEPHYR_BASE}/include/zephyr/arch/arm/cortex_m/scripts/linker.ld CACHE INTERNAL "")
# Only relocate code for flash build; RAM build runs entirely from SRAM
if(NOT CONFIG_BOARD_MARVELL_MW302_RAM)
zephyr_code_relocate(FILES ${CMAKE_CURRENT_SOURCE_DIR}/soc.c LOCATION RAM)
endif()
