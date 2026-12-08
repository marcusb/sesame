zephyr_library()
zephyr_include_directories(${CMAKE_CURRENT_SOURCE_DIR}/../include)

zephyr_library_sources(
    ${CMAKE_CURRENT_SOURCE_DIR}/../src/partition.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../src/boot_utils.c
)
