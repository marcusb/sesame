# Zephyr Standalone Application CMakeLists.txt
cmake_minimum_required(VERSION 3.20.0)

set(CMAKE_POLICY_DEFAULT_CMP0219 NEW)

# Register this repository as a Zephyr module (provides MW320 platform drivers)
list(APPEND ZEPHYR_EXTRA_MODULES ${CMAKE_CURRENT_SOURCE_DIR})

# Custom board and SOC root directories (freestanding application)
# Zephyr looks for $BOARD_ROOT/boards/<arch>/<board> and $SOC_ROOT/soc/<vendor>/<soc>
set(BOARD_ROOT ${CMAKE_CURRENT_SOURCE_DIR} CACHE PATH "Board root directory")
set(SOC_ROOT ${CMAKE_CURRENT_SOURCE_DIR} CACHE PATH "SOC root directory")

# Board selection (use marvell_mw302 for flash/XIP, marvell_mw302_ram for RAM load)
set(BOARD genie_idcm/88mw320/cpu0 CACHE STRING "Zephyr board")

# --- Dynamically set APP_VERSION based on Git commit and VERSION file ---
execute_process(
    COMMAND git rev-parse --git-dir
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    OUTPUT_VARIABLE GIT_DIR
    RESULT_VARIABLE GIT_DIR_RESULT
    OUTPUT_STRIP_TRAILING_WHITESPACE
    ERROR_QUIET
)

if(GIT_DIR_RESULT EQUAL 0)
    if(NOT IS_ABSOLUTE "${GIT_DIR}")
        set(GIT_DIR "${CMAKE_CURRENT_SOURCE_DIR}/${GIT_DIR}")
    endif()
    get_filename_component(GIT_DIR "${GIT_DIR}" REALPATH)

    set(GIT_DEPS "${CMAKE_CURRENT_SOURCE_DIR}/VERSION")
    if(EXISTS "${GIT_DIR}/HEAD")
        list(APPEND GIT_DEPS "${GIT_DIR}/HEAD")
        file(READ "${GIT_DIR}/HEAD" GIT_HEAD_CONTENT)
        if("${GIT_HEAD_CONTENT}" MATCHES "ref: ([^\r\n]+)")
            set(GIT_REF "${CMAKE_MATCH_1}")
            if(EXISTS "${GIT_DIR}/${GIT_REF}")
                list(APPEND GIT_DEPS "${GIT_DIR}/${GIT_REF}")
            endif()
            if(EXISTS "${GIT_DIR}/logs/${GIT_REF}")
                list(APPEND GIT_DEPS "${GIT_DIR}/logs/${GIT_REF}")
            endif()
        endif()
    endif()
    if(EXISTS "${GIT_DIR}/packed-refs")
        list(APPEND GIT_DEPS "${GIT_DIR}/packed-refs")
    endif()
    if(EXISTS "${GIT_DIR}/logs/HEAD")
        list(APPEND GIT_DEPS "${GIT_DIR}/logs/HEAD")
    endif()

    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${GIT_DEPS})
endif()

execute_process(
    COMMAND git rev-parse --short=7 HEAD
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    OUTPUT_VARIABLE GIT_COMMIT_HASH
    OUTPUT_STRIP_TRAILING_WHITESPACE
)


file(READ ${CMAKE_CURRENT_SOURCE_DIR}/VERSION VER_CONTENT)

string(REGEX MATCH "VERSION_MAJOR = ([0-9]*)" _ "${VER_CONTENT}")
set(APP_VERSION_MAJOR ${CMAKE_MATCH_1})
string(REGEX MATCH "VERSION_MINOR = ([0-9]*)" _ "${VER_CONTENT}")
set(APP_VERSION_MINOR ${CMAKE_MATCH_1})
string(REGEX MATCH "PATCHLEVEL = ([0-9]*)" _ "${VER_CONTENT}")
set(APP_PATCHLEVEL ${CMAKE_MATCH_1})

set(APP_TAG "v${APP_VERSION_MAJOR}.${APP_VERSION_MINOR}.${APP_PATCHLEVEL}")

execute_process(
    COMMAND git rev-list --count ${APP_TAG}..HEAD
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    OUTPUT_VARIABLE GIT_COMMIT_COUNT
    RESULT_VARIABLE GIT_REV_LIST_RESULT
    OUTPUT_STRIP_TRAILING_WHITESPACE
    ERROR_QUIET
)

if(NOT GIT_REV_LIST_RESULT EQUAL 0)
    message(FATAL_ERROR "Tag ${APP_TAG} not found or git error. Please create the tag for the current version in the VERSION file.")
endif()

if(GIT_COMMIT_COUNT GREATER 255)
    message(FATAL_ERROR "Tweak version exceeds 255 (Current: ${GIT_COMMIT_COUNT})! Bump semver in VERSION and create a new tag.")
endif()

math(EXPR MATTER_SOFTWARE_VERSION_INT "(${APP_VERSION_MAJOR} << 24) + (${APP_VERSION_MINOR} << 16) + (${APP_PATCHLEVEL} << 8) + ${GIT_COMMIT_COUNT}")
set(APP_FIRMWARE_VERSION "${APP_VERSION_MAJOR}.${APP_VERSION_MINOR}.${APP_PATCHLEVEL}+${GIT_COMMIT_COUNT}")

set(NEW_APP_VERSION_FILE_CONTENT
"VERSION_MAJOR = ${APP_VERSION_MAJOR}
VERSION_MINOR = ${APP_VERSION_MINOR}
PATCHLEVEL = ${APP_PATCHLEVEL}
VERSION_TWEAK = ${GIT_COMMIT_COUNT}
EXTRAVERSION =
")
if(EXISTS "${CMAKE_CURRENT_BINARY_DIR}/app_version_file")
    file(READ "${CMAKE_CURRENT_BINARY_DIR}/app_version_file" CURRENT_APP_VERSION_FILE_CONTENT)
else()
    set(CURRENT_APP_VERSION_FILE_CONTENT "")
endif()
if(NOT "${CURRENT_APP_VERSION_FILE_CONTENT}" STREQUAL "${NEW_APP_VERSION_FILE_CONTENT}")
    file(WRITE ${CMAKE_CURRENT_BINARY_DIR}/app_version_file "${NEW_APP_VERSION_FILE_CONTENT}")
endif()

set(VERSION_FILE ${CMAKE_CURRENT_SOURCE_DIR}/deps/zephyr/VERSION ${CMAKE_CURRENT_BINARY_DIR}/app_version_file)
set(VERSION_TYPE KERNEL APP)

# Tell MCUboot to sign the image with this version
if(NOT "${BOARD}" MATCHES "native_sim")
    set(NEW_APP_VERSION_CONF "CONFIG_MCUBOOT_IMGTOOL_SIGN_VERSION=\"${APP_FIRMWARE_VERSION}\"\n")
    if(EXISTS "${CMAKE_CURRENT_BINARY_DIR}/app_version.conf")
        file(READ "${CMAKE_CURRENT_BINARY_DIR}/app_version.conf" CURRENT_APP_VERSION_CONF)
    else()
        set(CURRENT_APP_VERSION_CONF "")
    endif()
    if(NOT "${CURRENT_APP_VERSION_CONF}" STREQUAL "${NEW_APP_VERSION_CONF}")
        file(WRITE ${CMAKE_CURRENT_BINARY_DIR}/app_version.conf "${NEW_APP_VERSION_CONF}")
    endif()
    list(APPEND EXTRA_CONF_FILE ${CMAKE_CURRENT_BINARY_DIR}/app_version.conf)
endif()
# Load Zephyr build system
# Auto-detect or use prebuilt Matter libraries when building sesame_test
get_filename_component(CHIP_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/third_party/connectedhomeip REALPATH)
get_filename_component(CURRENT_BIN_DIR_NAME ${CMAKE_BINARY_DIR} NAME)
set(REUSE_PREBUILT_CHIP FALSE)
if("${CURRENT_BIN_DIR_NAME}" STREQUAL "sesame_test" OR DEFINED CHIP_PREBUILT_DIR)
    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/sysbuild/sesame_test.conf")
        list(APPEND EXTRA_CONF_FILE "${CMAKE_CURRENT_SOURCE_DIR}/sysbuild/sesame_test.conf")
    endif()
    if(NOT DEFINED DTC_OVERLAY_FILE AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/sysbuild/sesame_test.overlay")
        set(DTC_OVERLAY_FILE "${CMAKE_CURRENT_SOURCE_DIR}/sysbuild/sesame_test.overlay")
    endif()

    if(NOT DEFINED CHIP_PREBUILT_DIR)
        set(CHIP_PREBUILT_DIR "${CMAKE_BINARY_DIR}/../sesame/modules/connectedhomeip")
    endif()
    get_filename_component(CHIP_PREBUILT_DIR "${CHIP_PREBUILT_DIR}" ABSOLUTE)
    if(EXISTS "${CHIP_PREBUILT_DIR}/lib/libCHIP.a")
        set(REUSE_PREBUILT_CHIP TRUE)
        message(STATUS "sesame_test: Reusing prebuilt Matter libraries from ${CHIP_PREBUILT_DIR}")
    endif()
endif()

if(REUSE_PREBUILT_CHIP)
    list(APPEND ZEPHYR_EXTRA_MODULES ${CMAKE_CURRENT_SOURCE_DIR}/modules/chip_prebuilt)
else()
    # Inject IPv6 multicast implementation and TF-PSA-Crypto config for CHIP
    set(CHIP_CFLAGS "${CHIP_CFLAGS} -DIPV6_MULTICAST_IMPLEMENTED=1 -Dipv6mr_interface=ipv6mr_ifindex -DTF_PSA_CRYPTO_CONFIG_FILE=\"config-tf-psa-crypto.h\"")
    list(APPEND ZEPHYR_EXTRA_MODULES ${CMAKE_CURRENT_SOURCE_DIR}/third_party/connectedhomeip/config/zephyr/chip-module)
endif()

add_compile_definitions(
    SESAME_VERSION_STR="${APP_FIRMWARE_VERSION}"
)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})

project(sesame)
configure_file(src/matter/AppVersion.h.in ${CMAKE_CURRENT_SOURCE_DIR}/src/matter/AppVersion.h @ONLY)

if(CONFIG_CHIP)
    get_filename_component(CHIP_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/third_party/connectedhomeip REALPATH)
    set(ZAP_FILE ${CMAKE_CURRENT_SOURCE_DIR}/src/matter/window-app.zap)
    if(DEFINED sysbuild_toplevel_BINARY_DIR)
        set(COMMON_GEN_DIR "${sysbuild_toplevel_BINARY_DIR}/gen")
    elseif(DEFINED APPLICATION_BINARY_DIR AND NOT "${APPLICATION_BINARY_DIR}" STREQUAL "${CMAKE_CURRENT_BINARY_DIR}")
        set(COMMON_GEN_DIR "${APPLICATION_BINARY_DIR}/gen")
    elseif(EXISTS "${CMAKE_BINARY_DIR}/../domains.yaml" OR EXISTS "${CMAKE_BINARY_DIR}/../_sysbuild")
        get_filename_component(COMMON_GEN_DIR "${CMAKE_BINARY_DIR}/../gen" ABSOLUTE)
    else()
        set(COMMON_GEN_DIR "${CMAKE_CURRENT_BINARY_DIR}/gen")
    endif()

    set(MATTER_IDL_FILE ${COMMON_GEN_DIR}/window-app.matter)

    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${ZAP_FILE})

    find_package(Python3 REQUIRED COMPONENTS Interpreter)
    set(ZAP_CLI "${CHIP_ROOT}/.environment/cipd/packages/zap/zap-cli")
    set(NEEDS_ZAP_GEN FALSE)
    if(NOT EXISTS ${MATTER_IDL_FILE})
        set(NEEDS_ZAP_GEN TRUE)
    elseif(${ZAP_FILE} IS_NEWER_THAN ${MATTER_IDL_FILE})
        set(NEEDS_ZAP_GEN TRUE)
    elseif(EXISTS "${ZAP_CLI}" AND "${ZAP_CLI}" IS_NEWER_THAN ${MATTER_IDL_FILE})
        set(NEEDS_ZAP_GEN TRUE)
    endif()

    if(NEEDS_ZAP_GEN)
        file(MAKE_DIRECTORY ${COMMON_GEN_DIR})
        execute_process(
            COMMAND ${Python3_EXECUTABLE} ${CHIP_ROOT}/scripts/tools/zap/generate.py
                    ${ZAP_FILE} -m ${MATTER_IDL_FILE}.tmp
            RESULT_VARIABLE ZAP_GEN_RES
            OUTPUT_VARIABLE ZAP_GEN_OUT
            ERROR_VARIABLE ZAP_GEN_ERR
        )
        if(NOT ZAP_GEN_RES EQUAL 0)
            message(FATAL_ERROR "Failed to generate ${MATTER_IDL_FILE}: ${ZAP_GEN_ERR}\n${ZAP_GEN_OUT}")
        endif()
        file(RENAME ${MATTER_IDL_FILE}.tmp ${MATTER_IDL_FILE})
    endif()

    include(${CHIP_ROOT}/src/app/chip_data_model.cmake)
    chip_configure_data_model(app
        ZAP_FILE ${ZAP_FILE}
        IDL ${MATTER_IDL_FILE}
    )
endif()

# --- Linker settings ---
zephyr_linker_sources(SECTIONS custom_bss.ld)
zephyr_linker_sources(RODATA custom_rodata.ld)
target_link_libraries(app PRIVATE -lm)

if(CONFIG_BOARD_NATIVE_SIM)
    zephyr_compile_definitions(_POSIX_C_SOURCE=200809L)
endif()

# Application Sources
target_sources(app PRIVATE
    src/config_manager.c
    src/leds.c
    src/main.c
    src/httpd.c
    src/network.c
    src/pic_uart.c
    src/pic_updater.c
    src/mqtt.c
    src/sesame_syslog.c
    src/time_util.c
    src/log_ring_buf.c
    src/ws_logs.c
    src/partition.c
    src/boot_utils.c
    src/diag.c
    src/watchdog_mon.c
    src/buttons.c
)

if(CONFIG_BOOTLOADER_MCUBOOT)
    target_sources(app PRIVATE
        src/mcuboot_updater.c
        src/ota.c
        src/ota_client.c
    )
    zephyr_ld_options(
        -Wl,--wrap=flash_img_get_upload_slot
        -Wl,--wrap=boot_fetch_active_slot
        -Wl,--wrap=boot_request_upgrade_multi
        -Wl,--wrap=boot_is_img_confirmed
        -Wl,--wrap=boot_write_img_confirmed
        -Wl,--wrap=boot_write_img_confirmed_multi
    )
else()
    target_sources(app PRIVATE
        src/mcuboot_updater.c
    )
endif()

if(CONFIG_FLASH_SIMULATOR)
    target_sources(app PRIVATE tests/system/firmware/test_config_injector.c)
endif()

if(CONFIG_CHIP)
    target_sources(app PRIVATE src/matter/MatterTask.cpp src/matter/MatterOTA.cpp src/matter/MatterInfo.cpp third_party/connectedhomeip/examples/providers/DeviceInfoProviderImpl.cpp)
endif()

zephyr_include_directories(include)
zephyr_include_directories(${CMAKE_CURRENT_SOURCE_DIR}/third_party/connectedhomeip/examples/providers)
zephyr_include_directories(${CMAKE_CURRENT_SOURCE_DIR}/bootloader/mcuboot/boot/bootutil/include)
zephyr_include_directories(${CMAKE_CURRENT_SOURCE_DIR}/bootloader/mcuboot/boot/zephyr/include)

set(nanopb_SOURCE_DIR ${CMAKE_SOURCE_DIR}/third_party/connectedhomeip/third_party/nanopb/repo)
add_subdirectory(${nanopb_SOURCE_DIR} ${CMAKE_BINARY_DIR}/nanopb)
list(APPEND CMAKE_MODULE_PATH "${nanopb_SOURCE_DIR}/extra")
find_package(Nanopb REQUIRED)

# Generate nanopb sources
nanopb_generate_cpp(TARGET proto_app RELPATH proto proto/app_config.proto proto/api.proto)
target_include_directories(app PRIVATE ${CMAKE_CURRENT_BINARY_DIR})
target_link_libraries(nanopb PRIVATE zephyr_interface)
target_link_libraries(app PRIVATE proto_app nanopb)

if(NOT CONFIG_BOARD_GENIE_IDCM_RAM)
    if(CONFIG_BUILD_OUTPUT_BIN)
        get_filename_component(CURRENT_BIN_DIR_NAME ${CMAKE_BINARY_DIR} NAME)
        if("${CURRENT_BIN_DIR_NAME}" STREQUAL "sesame_test")
            set(SESAME_BIN_NAME "sesame_test.bin")
            set(SESAME_TARGET_NAME "sesame_test_bin")
        else()
            set(SESAME_BIN_NAME "sesame.bin")
            set(SESAME_TARGET_NAME "sesame_bin")
        endif()

        add_custom_command(
            OUTPUT ${CMAKE_BINARY_DIR}/${SESAME_BIN_NAME}
            COMMAND ${CMAKE_COMMAND} -E copy
                    ${CMAKE_BINARY_DIR}/zephyr/zephyr.signed.confirmed.bin
                    ${CMAKE_BINARY_DIR}/${SESAME_BIN_NAME}
            DEPENDS zephyr_final ${CMAKE_BINARY_DIR}/zephyr/zephyr.signed.confirmed.bin
            COMMENT "Copying zephyr.signed.confirmed.bin -> ${SESAME_BIN_NAME}"
            VERBATIM
        )
        add_custom_target(${SESAME_TARGET_NAME} ALL DEPENDS ${CMAKE_BINARY_DIR}/${SESAME_BIN_NAME})
    endif()
endif()

if(CONFIG_SOC_88MW320)
    target_sources(app PRIVATE src/mw_watchdog.c)
endif()

# Custom test targets
add_custom_target(test_unit
    COMMAND ctest --output-on-failure
    WORKING_DIRECTORY ${CMAKE_BINARY_DIR}
    COMMENT "Running unit tests"
)

add_custom_target(test_integration
    COMMAND bash ${CMAKE_SOURCE_DIR}/run_tests.sh integration
    WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
    DEPENDS app
    COMMENT "Running integration tests"
)

add_custom_target(test_system
    COMMAND echo "System tests not implemented yet"
    COMMENT "Running system tests"
)

add_custom_target(test_all
    DEPENDS test_unit test_integration test_system
    COMMENT "Running all tests"
)

# Automatically build sesame_test target alongside the main hardware target
if(NOT CONFIG_BOARD_NATIVE_SIM)
    get_filename_component(BIN_DIR_NAME ${CMAKE_BINARY_DIR} NAME)

    if(NOT "${BIN_DIR_NAME}" STREQUAL "sesame_test")
        if("${BIN_DIR_NAME}" STREQUAL "sesame")
            set(SESAME_TEST_OUTDIR ${CMAKE_BINARY_DIR}/../sesame_test)
        else()
            set(SESAME_TEST_OUTDIR ${CMAKE_BINARY_DIR}/sesame_test)
        endif()
        get_filename_component(SESAME_TEST_OUTDIR ${SESAME_TEST_OUTDIR} ABSOLUTE)

        include(ExternalProject)
        ExternalProject_Add(
            sesame_test_build
            SOURCE_DIR ${CMAKE_SOURCE_DIR}
            BINARY_DIR ${SESAME_TEST_OUTDIR}
            CONFIGURE_COMMAND west build -b genie_idcm/88mw320/cpu0 -d ${SESAME_TEST_OUTDIR} ${CMAKE_SOURCE_DIR}
            BUILD_COMMAND ""
            INSTALL_COMMAND ""
            BUILD_ALWAYS TRUE
        )
        add_dependencies(test_system sesame_test_build)
    endif()

    # When building the on-device system test firmware, also produce the OTA
    # update images (B and C) and the Matter/BDX container for B so the system
    # tests don't have to shell out to imgtool/ota_image_tool themselves.
    # B and C are plain-signed (no --confirm/--pad): they are written to the
    # secondary slot via OTA and booted in test mode, which the tests assert on.
    if("${BIN_DIR_NAME}" STREQUAL "sesame_test")
        set(OTA_IMGTOOL ${CMAKE_CURRENT_SOURCE_DIR}/bootloader/mcuboot/scripts/imgtool.py)
        set(OTA_SIGN_KEY ${CMAKE_CURRENT_SOURCE_DIR}/bootloader/mcuboot/root-rsa-2048.pem)
        set(OTA_IMAGE_TOOL ${CMAKE_CURRENT_SOURCE_DIR}/third_party/connectedhomeip/src/app/ota_image_tool.py)
        set(MATTER_PY_SRC ${CMAKE_CURRENT_SOURCE_DIR}/third_party/connectedhomeip/src/controller/python)
        set(SESAME_RAW_BIN ${CMAKE_BINARY_DIR}/zephyr/zephyr.bin)
        set(SESAME_OUT_DIR ${CMAKE_BINARY_DIR}/zephyr)
        math(EXPR OTA_B_PATCH "${APP_PATCHLEVEL} + 1")
        math(EXPR OTA_C_PATCH "${APP_PATCHLEVEL} + 2")
        set(OTA_B_VERSION "${APP_VERSION_MAJOR}.${APP_VERSION_MINOR}.${OTA_B_PATCH}")
        set(OTA_C_VERSION "${APP_VERSION_MAJOR}.${APP_VERSION_MINOR}.${OTA_C_PATCH}")

        add_custom_command(
            OUTPUT ${SESAME_OUT_DIR}/image_b.signed.bin
            COMMAND ${PYTHON_EXECUTABLE} ${OTA_IMGTOOL} sign
                    --version ${OTA_B_VERSION}+1
                    --header-size ${CONFIG_ROM_START_OFFSET}
                    --slot-size ${CONFIG_FLASH_LOAD_SIZE}
                    --align 4
                    --key ${OTA_SIGN_KEY}
                    ${SESAME_RAW_BIN}
                    ${SESAME_OUT_DIR}/image_b.signed.bin
            DEPENDS zephyr_final ${SESAME_RAW_BIN}
            COMMENT "Signing OTA test image B (v${OTA_B_VERSION})"
            VERBATIM
        )
        add_custom_command(
            OUTPUT ${SESAME_OUT_DIR}/image_c.signed.bin
            COMMAND ${PYTHON_EXECUTABLE} ${OTA_IMGTOOL} sign
                    --version ${OTA_C_VERSION}+1
                    --header-size ${CONFIG_ROM_START_OFFSET}
                    --slot-size ${CONFIG_FLASH_LOAD_SIZE}
                    --align 4
                    --key ${OTA_SIGN_KEY}
                    ${SESAME_RAW_BIN}
                    ${SESAME_OUT_DIR}/image_c.signed.bin
            DEPENDS zephyr_final ${SESAME_RAW_BIN}
            COMMENT "Signing OTA test image C (v${OTA_C_VERSION})"
            VERBATIM
        )
        # The BDX vendor version (-vn) is compared against the running firmware's
        # CHIP_DEVICE_CONFIG_DEVICE_SOFTWARE_VERSION (MATTER_SOFTWARE_VERSION_INT,
        # e.g. 131144 for 0.2.0+72). It must be strictly greater or the requestor
        # silently ignores the update, so derive it from the same formula with the
        # patch component bumped by one (0.2.1) rather than a hardcoded small int.
        math(EXPR OTA_B_VN "(${APP_VERSION_MAJOR} << 24) + (${APP_VERSION_MINOR} << 16) + ((${APP_PATCHLEVEL} + 1) << 8) + 1")
        add_custom_command(
            OUTPUT ${SESAME_OUT_DIR}/image_b.ota
            COMMAND ${CMAKE_COMMAND} -E env
                    PYTHONPATH=${MATTER_PY_SRC}
                    ${PYTHON_EXECUTABLE} ${OTA_IMAGE_TOOL} create
                    -v 0xFFF1
                    -p 0x8001
                    -vn ${OTA_B_VN}
                    -vs ${OTA_B_VERSION}
                    -da sha256
                    ${SESAME_OUT_DIR}/image_b.signed.bin
                    ${SESAME_OUT_DIR}/image_b.ota
            DEPENDS ${SESAME_OUT_DIR}/image_b.signed.bin
            COMMENT "Creating Matter/BDX OTA container for image B (vn ${OTA_B_VN})"
            VERBATIM
        )
        add_custom_target(sesame_test_ota_images ALL
            DEPENDS ${SESAME_OUT_DIR}/image_b.signed.bin
                    ${SESAME_OUT_DIR}/image_c.signed.bin
                    ${SESAME_OUT_DIR}/image_b.ota
        )
    endif()
endif()

find_program(GPASM_BIN NAMES gpasm HINTS ${CMAKE_CURRENT_SOURCE_DIR}/tools/gputils/usr/bin)
set(PIC_SRC ${CMAKE_CURRENT_SOURCE_DIR}/src/pic/sensor.asm)
if(GPASM_BIN AND EXISTS ${PIC_SRC} AND NOT "${CURRENT_BIN_DIR_NAME}" STREQUAL "native_sim" AND NOT "${CURRENT_BIN_DIR_NAME}" STREQUAL "sesame_test")
    if(DEFINED sysbuild_toplevel_BINARY_DIR)
        set(COMMON_PIC_DIR "${sysbuild_toplevel_BINARY_DIR}/pic")
    elseif(DEFINED APPLICATION_BINARY_DIR AND NOT "${APPLICATION_BINARY_DIR}" STREQUAL "${CMAKE_CURRENT_BINARY_DIR}")
        set(COMMON_PIC_DIR "${APPLICATION_BINARY_DIR}/pic")
    elseif(EXISTS "${CMAKE_BINARY_DIR}/../domains.yaml" OR EXISTS "${CMAKE_BINARY_DIR}/../_sysbuild")
        get_filename_component(COMMON_PIC_DIR "${CMAKE_BINARY_DIR}/../pic" ABSOLUTE)
    else()
        set(COMMON_PIC_DIR "${CMAKE_CURRENT_SOURCE_DIR}/build/pic")
    endif()

    set(PIC_HEX ${COMMON_PIC_DIR}/sensor.hex)
    set(PIC_HEX_C ${COMMON_PIC_DIR}/pic_firmware_hex.c)
    set(PIC_HEX_H ${COMMON_PIC_DIR}/pic_firmware_hex.h)

    add_custom_command(
        OUTPUT ${PIC_HEX} ${PIC_HEX_C} ${PIC_HEX_H}
        COMMAND ${CMAKE_CURRENT_SOURCE_DIR}/tools/pic/build_pic.sh ${COMMON_PIC_DIR}
        DEPENDS ${PIC_SRC} ${CMAKE_CURRENT_SOURCE_DIR}/VERSION ${CMAKE_CURRENT_SOURCE_DIR}/tools/pic/build_pic.sh
        COMMENT "Assembling PIC firmware ${PIC_HEX} (v${APP_VERSION_MAJOR}.${APP_VERSION_MINOR}.${APP_PATCHLEVEL}+${GIT_COMMIT_COUNT})"
    )
    add_custom_target(pic_firmware ALL DEPENDS ${PIC_HEX} ${PIC_HEX_C} ${PIC_HEX_H})
    if(TARGET app)
        add_dependencies(app pic_firmware)
    endif()
endif()


