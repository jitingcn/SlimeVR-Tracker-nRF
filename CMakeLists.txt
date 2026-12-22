#
# Copyright (c) 2023 Nordic Semiconductor
#
# SPDX-License-Identifier: LicenseRef-Nordic-5-Clause
#
cmake_minimum_required(VERSION 3.20.0)

# Configure VERSION from repository tags, or a deterministic development fallback.
find_package(Git QUIET)

if(GIT_FOUND)
  execute_process(
    COMMAND ${GIT_EXECUTABLE} branch --show-current
    WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
    OUTPUT_VARIABLE GIT_BRANCH
    OUTPUT_STRIP_TRAILING_WHITESPACE
    ERROR_QUIET
    )
  execute_process(
    COMMAND ${GIT_EXECUTABLE} describe --tags --long --match [0-9]*.[0-9]*.[0-9]*
    WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
    OUTPUT_VARIABLE GIT_VERSION
    RESULT_VARIABLE GIT_VERSION_RESULT
    OUTPUT_STRIP_TRAILING_WHITESPACE
    ERROR_QUIET
    )
  execute_process(
    COMMAND ${GIT_EXECUTABLE} config --get remote.origin.https.url
    WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
    OUTPUT_VARIABLE GIT_REPO_URL
    OUTPUT_STRIP_TRAILING_WHITESPACE
    ERROR_QUIET
    )
  if("${GIT_REPO_URL}" STREQUAL "")
    execute_process(
      COMMAND ${GIT_EXECUTABLE} config --get remote.origin.url
      WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
      OUTPUT_VARIABLE GIT_REPO_URL
      OUTPUT_STRIP_TRAILING_WHITESPACE
      ERROR_QUIET
      )
  endif()
endif()

if("${GIT_BRANCH}" STREQUAL "")
  set(GIT_BRANCH unknown)
  message(WARNING "Unknown Git Branch")
endif()

# Normalize GitHub SSH URLs to HTTPS for display in firmware info
if(GIT_REPO_URL MATCHES "^git@github\\.com:(.+)$")
  set(GIT_REPO_URL "https://github.com/${CMAKE_MATCH_1}")
elseif(GIT_REPO_URL MATCHES "^ssh://git@github\\.com/(.+)$")
  set(GIT_REPO_URL "https://github.com/${CMAKE_MATCH_1}")
endif()
string(REGEX REPLACE "\\.git$" "" GIT_REPO_URL "${GIT_REPO_URL}")

if("${GIT_REPO_URL}" STREQUAL "")
  set(GIT_REPO_URL unknown)
  message(WARNING "Unknown Git Repo URL")
endif()

if(GIT_VERSION_RESULT STREQUAL "0" AND
   GIT_VERSION MATCHES "^([0-9]+)\\.([0-9]+)\\.([0-9]+)-([0-9]+)-g[0-9a-f]+$")
  set(GIT_MAJOR ${CMAKE_MATCH_1})
  set(GIT_MINOR ${CMAKE_MATCH_2})
  set(GIT_PATCH ${CMAKE_MATCH_3})
  set(GIT_TWEAK ${CMAKE_MATCH_4})
else()
  set(GIT_MAJOR 0)
  set(GIT_MINOR 0)
  set(GIT_PATCH 0)
  set(GIT_TWEAK 0)
  message(STATUS "No Git release version available; using development version 0.0.0")
endif()
# Zephyr and Nordic configure APP_VERSION from the app source directory.
configure_file(${CMAKE_SOURCE_DIR}/VERSION_SRC ${CMAKE_SOURCE_DIR}/VERSION @ONLY)

# Pass metadata to C compilation units
add_compile_definitions(
  FW_GIT_BRANCH="${GIT_BRANCH}"
  FW_GIT_REPO_URL="${GIT_REPO_URL}"
)

# Zephyr
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(NONE)

find_package(Python3 QUIET COMPONENTS Interpreter)

if(NOT Python3_Interpreter_FOUND)
  find_program(PYTHON_EXECUTABLE NAMES python3 python REQUIRED)
  set(Python3_EXECUTABLE ${PYTHON_EXECUTABLE})
endif()

set(SOFTDEVICE_HEX_52840 ${CMAKE_SOURCE_DIR}/softdevice/s140_nrf52_7.3.0_softdevice.hex)
set(UF2_FAMILY_ID_52840 0xADA52840)

if(WITH_SOFTDEVICE)
  if(CONFIG_SOC_NRF52840)
    set(sd_softdevice_hex ${SOFTDEVICE_HEX_52840})
    set(sd_uf2_family_id ${UF2_FAMILY_ID_52840})
  else()
    message(FATAL_ERROR "WITH_SOFTDEVICE is currently only supported on nRF52840 targets")
  endif()

  if(DEFINED sd_softdevice_hex)
    if(NOT EXISTS ${sd_softdevice_hex})
      message(FATAL_ERROR "SoftDevice hex not found: ${sd_softdevice_hex}")
    endif()

    set(sd_merged_hex ${CMAKE_BINARY_DIR}/zephyr/zephyr_sd.hex)
    set(sd_merged_uf2 ${CMAKE_BINARY_DIR}/zephyr/zephyr_sd.uf2)

    add_custom_command(
      OUTPUT ${sd_merged_hex} ${sd_merged_uf2}
      COMMAND ${Python3_EXECUTABLE} ${ZEPHYR_BASE}/scripts/build/mergehex.py --overlap=replace -o ${sd_merged_hex} ${sd_softdevice_hex} ${CMAKE_BINARY_DIR}/zephyr/zephyr.hex
      COMMAND ${Python3_EXECUTABLE} ${ZEPHYR_BASE}/scripts/build/uf2conv.py ${sd_merged_hex} -c -f ${sd_uf2_family_id} -o ${sd_merged_uf2}
      DEPENDS ${sd_softdevice_hex} ${CMAKE_BINARY_DIR}/zephyr/zephyr.hex
      VERBATIM
    )

    add_custom_target(sd_merged_uf2 ALL DEPENDS ${sd_merged_hex} ${sd_merged_uf2})
  endif()
endif()

# NORDIC SDK APP START
file(GLOB_RECURSE app_sources CONFIGURE_DEPENDS src/*.c)
if(NOT CONFIG_SENSOR_USE_VQF)
  list(FILTER app_sources EXCLUDE REGEX ".*/sensor/fusion/vqf/vqf\\.c$")
endif()
if(NOT CONFIG_CONNECTION_OVER_HID)
  list(FILTER app_sources EXCLUDE REGEX ".*/hid\\.c$")
endif()
if(NOT CONFIG_TDMA_DIAGNOSTICS AND NOT CONFIG_CONNECTION_RELAY)
  list(FILTER app_sources EXCLUDE REGEX ".*/radio_capture\\.c$")
endif()
if(NOT CONFIG_CONNECTION_RELAY)
  list(FILTER app_sources EXCLUDE REGEX ".*/connection/relay(_radio)?\\.c$")
endif()
if(NOT CONFIG_LED_DEBUG)
  list(FILTER app_sources EXCLUDE REGEX ".*/led_debug\\.c$")
endif()
if(NOT CONFIG_CUSTOMER_INFO OR NOT CONFIG_SOC_SERIES_NRF52)
  list(FILTER app_sources EXCLUDE REGEX ".*/customer_info(_parser)?\\.c$")
endif()
if(NOT CONFIG_CONNECTION_RAW_COLLECTION)
  list(FILTER app_sources EXCLUDE REGEX ".*/sensor/raw_collection\\.c$")
endif()
if(NOT CONFIG_SOC_NRF52840)
  list(FILTER app_sources EXCLUDE REGEX ".*/system/ota_flash_copy\\.c$")
endif()
if(NOT CONFIG_SOC_NRF52840 AND NOT CONFIG_SOC_NRF52833)
  list(FILTER app_sources EXCLUDE REGEX ".*/system/ota_bootloader_trampoline\\.c$")
endif()
if(NOT CONFIG_SENSOR_USE_MAGNETOMETER)
  list(FILTER app_sources EXCLUDE REGEX ".*/sensor/scan_ext\\.c$")
  list(FILTER app_sources EXCLUDE REGEX ".*/sensor/calibration/(online_mag|mag_fit|magneto)\\.c$")
endif()
list(FILTER app_sources EXCLUDE REGEX ".*/sensor/imu/.*\\.c$")
list(FILTER app_sources EXCLUDE REGEX ".*/sensor/mag/.*\\.c$")
# Isolate bare-metal OTA flash writers and the MBR handoff trampoline from LTO,
# jump tables, implicit libc calls, and stack-protector accesses.
set_source_files_properties(src/system/ota_ram_engine.c src/system/ota_flash_copy.c src/system/ota_bootloader_trampoline.c PROPERTIES
  COMPILE_OPTIONS "-fno-lto;-fno-jump-tables;$<$<C_COMPILER_ID:GNU>:-fno-tree-loop-distribute-patterns>;-fno-builtin;-fno-stack-protector"
)
target_sources(app PRIVATE ${app_sources})

# IMU drivers
if(CONFIG_SENSOR_DRV_ICM42688 OR CONFIG_SENSOR_DRV_ICM42686)
  target_sources(app PRIVATE src/sensor/imu/icm426xx.c)
endif()
if(CONFIG_SENSOR_DRV_ICM45686)
  target_sources(app PRIVATE src/sensor/imu/ICM45686.c)
  if(CONFIG_SENSOR_USE_MAGNETOMETER)
    target_sources(app PRIVATE src/sensor/imu/ICM45686_i2cm.c)
  endif()
endif()
if(CONFIG_SENSOR_DRV_ICM56686)
  target_sources(app PRIVATE src/sensor/imu/ICM56686.c)
endif()
if(CONFIG_SENSOR_DRV_LSM6DSM)
  target_sources(app PRIVATE src/sensor/imu/LSM6DSM.c)
endif()
if(CONFIG_SENSOR_DRV_LSM6DSO)
  target_sources(app PRIVATE src/sensor/imu/LSM6DSO.c)
endif()
if(CONFIG_SENSOR_DRV_LSM6DSV)
  target_sources(app PRIVATE src/sensor/imu/LSM6DSV.c)
  if(CONFIG_SENSOR_USE_MAGNETOMETER)
    target_sources(app PRIVATE src/sensor/imu/LSM6DSV_shub.c)
  endif()
endif()

# Magnetometer drivers
if(CONFIG_SENSOR_USE_MAGNETOMETER)
if(CONFIG_SENSOR_DRV_AK09940)
  target_sources(app PRIVATE src/sensor/mag/AK09940.c)
endif()
if(CONFIG_SENSOR_DRV_BMM150)
  target_sources(app PRIVATE src/sensor/mag/BMM150.c)
endif()
if(CONFIG_SENSOR_DRV_BMM350)
  target_sources(app PRIVATE src/sensor/mag/BMM350.c)
endif()
if(CONFIG_SENSOR_DRV_ICT153XX)
  target_sources(app PRIVATE src/sensor/mag/ICT153xx.c)
endif()
if(CONFIG_SENSOR_DRV_IST8306 OR CONFIG_SENSOR_DRV_IST8308)
  target_sources(app PRIVATE src/sensor/mag/ist83xx.c)
endif()
if(CONFIG_SENSOR_DRV_IST8306)
  target_sources(app PRIVATE src/sensor/mag/IST8306.c)
endif()
if(CONFIG_SENSOR_DRV_IST8308)
  target_sources(app PRIVATE src/sensor/mag/IST8308.c)
endif()
if(CONFIG_SENSOR_DRV_LIS2MDL)
  target_sources(app PRIVATE src/sensor/mag/LIS2MDL.c)
endif()
if(CONFIG_SENSOR_DRV_LIS3MDL)
  target_sources(app PRIVATE src/sensor/mag/LIS3MDL.c)
endif()
if(CONFIG_SENSOR_DRV_MMC5603NJ OR CONFIG_SENSOR_DRV_MMC5983MA)
  target_sources(app PRIVATE src/sensor/mag/mmc5xxx_common.c)
endif()
if(CONFIG_SENSOR_DRV_MMC5603NJ)
  target_sources(app PRIVATE src/sensor/mag/MMC5603NJ.c)
endif()
if(CONFIG_SENSOR_DRV_MMC5983MA)
  target_sources(app PRIVATE src/sensor/mag/MMC5983MA.c)
endif()
if(CONFIG_SENSOR_DRV_QMC5883L OR CONFIG_SENSOR_DRV_QMC6309 OR CONFIG_SENSOR_DRV_QMC5883P)
  target_sources(app PRIVATE src/sensor/mag/qmc_ext_filter.c)
endif()
if(CONFIG_SENSOR_DRV_QMC5883L)
  target_sources(app PRIVATE src/sensor/mag/QMC5883L.c)
endif()
if(CONFIG_SENSOR_DRV_QMC6309)
  target_sources(app PRIVATE src/sensor/mag/QMC6309.c)
endif()
if(CONFIG_SENSOR_DRV_QMC5883P)
  target_sources(app PRIVATE src/sensor/mag/QMC5883P.c)
endif()
endif()

set(_slimenrf_imu_drv_count 0)
foreach(_d ICM42688 ICM42686 ICM45686 ICM56686 LSM6DSM LSM6DSO LSM6DSV)
  if(CONFIG_SENSOR_DRV_${_d})
    math(EXPR _slimenrf_imu_drv_count "${_slimenrf_imu_drv_count}+1")
  endif()
endforeach()
if(_slimenrf_imu_drv_count EQUAL 0)
  message(FATAL_ERROR "No IMU SENSOR_DRV_* enabled. Enable at least one, or turn off SENSOR_IMU_DRIVERS_MINIMAL.")
endif()
# NORDIC SDK APP END

if(CONFIG_SENSOR_USE_VQF)
  if(CONFIG_SENSOR_VQF_BOUNDED_OSCILLATION_REST)
    # The wrapper and the native core share the vqf_state_t layout.
    target_compile_definitions(app PRIVATE
      VQF_BOUNDED_OSCILLATION_REST
      VQF_OSCILLATION_DWELL_S=${CONFIG_SENSOR_VQF_OSCILLATION_DWELL_S})
  endif()
  target_sources(app PRIVATE vqf-c/src/vqf.c)
  target_include_directories(app PRIVATE vqf-c/src)
  set_property(SOURCE vqf-c/src/vqf.c APPEND PROPERTY COMPILE_DEFINITIONS
    VQF_EXACT_LP VQF_EXACT_INV VQF_EXACT_MEAN)
  # The exact kernels rely on NaN sentinels and separate rounding of products and sums.
  set_property(SOURCE vqf-c/src/vqf.c APPEND PROPERTY COMPILE_OPTIONS
    -Wno-double-promotion -fno-fast-math -ffp-contract=off)
  if(NOT CONFIG_SOC_NRF52833)
    set_property(SOURCE vqf-c/src/vqf.c APPEND PROPERTY COMPILE_OPTIONS -O2)
  endif()
endif()

# One UTC stamp for the app sources and generated configuration; a no-op build keeps it.
get_target_property(fw_sources app SOURCES)
file(GLOB_RECURSE fw_headers CONFIGURE_DEPENDS src/*.h src/*.inc)
if(CONFIG_SENSOR_USE_VQF)
  list(APPEND fw_headers "${CMAKE_CURRENT_SOURCE_DIR}/vqf-c/src/vqf.h")
endif()
set(fw_stamp "${CMAKE_CURRENT_BINARY_DIR}/fw_build_stamp.h")
set(stamp_script "${CMAKE_CURRENT_SOURCE_DIR}/cmake/write_build_stamp.cmake")
set(stamp_inputs "${CMAKE_CURRENT_BINARY_DIR}/fw_build_inputs")
file(GENERATE OUTPUT "${stamp_inputs}" CONTENT "${fw_sources}\n${fw_headers}\n")
add_custom_command(
  OUTPUT "${fw_stamp}"
  COMMAND ${CMAKE_COMMAND} "-DOUTPUT=${fw_stamp}" -P "${stamp_script}"
  DEPENDS ${fw_sources} ${fw_headers} "${stamp_inputs}" "${stamp_script}" "${CMAKE_CURRENT_LIST_FILE}"
    "${AUTOCONF_H}" "${DEVICETREE_GENERATED_H}"
    "${ZEPHYR_BINARY_DIR}/include/generated/zephyr/app_version.h"
  VERBATIM
)
target_sources(app PRIVATE "${fw_stamp}")
target_include_directories(app PRIVATE src "${CMAKE_CURRENT_BINARY_DIR}")
