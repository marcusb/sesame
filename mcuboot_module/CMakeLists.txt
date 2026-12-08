zephyr_library()
zephyr_include_directories(${CMAKE_CURRENT_SOURCE_DIR}/../include)

zephyr_library_sources(
    ${CMAKE_CURRENT_SOURCE_DIR}/../src/partition.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../src/boot_utils.c
)

if(TARGET drivers__clock_control)
    set_property(TARGET drivers__clock_control PROPERTY ALLOW_EMPTY TRUE)
endif()
if(TARGET drivers__serial)
    set_property(TARGET drivers__serial PROPERTY ALLOW_EMPTY TRUE)
endif()
if(TARGET drivers__entropy)
    set_property(TARGET drivers__entropy PROPERTY ALLOW_EMPTY TRUE)
endif()
if(TARGET ..__..__mcuboot_module)
    set_property(TARGET ..__..__mcuboot_module PROPERTY ALLOW_EMPTY TRUE)
endif()
if(TARGET drivers__counter)
    set_property(TARGET drivers__counter PROPERTY ALLOW_EMPTY TRUE)
endif()
if(TARGET drivers__bbram)
    set_property(TARGET drivers__bbram PROPERTY ALLOW_EMPTY TRUE)
endif()
