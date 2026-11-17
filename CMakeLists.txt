#
# Copyright (c) 2023 Nordic Semiconductor
#
# SPDX-License-Identifier: LicenseRef-Nordic-5-Clause
#
cmake_minimum_required(VERSION 3.20.0)

# Configure VERSION from repository tags, or a deterministic development fallback.
find_package(Git)

if(GIT_EXECUTABLE)
  execute_process(
    COMMAND ${GIT_EXECUTABLE} branch --show-current
    WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
    OUTPUT_VARIABLE GIT_BRANCH
    )
  execute_process(
    COMMAND ${GIT_EXECUTABLE} describe --dirty --tags --long --match [0-9]*.[0-9]*.[0-9]*
    WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
    OUTPUT_VARIABLE GIT_VERSION
    RESULT_VARIABLE GIT_VERSION_RESULT
    OUTPUT_STRIP_TRAILING_WHITESPACE
    ERROR_QUIET
    )
  # Prefer a https URL for display (falls back to ssh/origin.url)
  execute_process(
    COMMAND ${GIT_EXECUTABLE} config --get remote.origin.url
    WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
    OUTPUT_VARIABLE GIT_REPO_URL_SSH
    )
  execute_process(
    COMMAND ${GIT_EXECUTABLE} config --get remote.origin.https.url
    WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
    OUTPUT_VARIABLE GIT_REPO_URL_HTTPS
    )
  execute_process(
    COMMAND ${GIT_EXECUTABLE} log -1 --pretty=%an
    WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
    OUTPUT_VARIABLE GIT_AUTHOR
    )
endif()

if(GIT_BRANCH STREQUAL "")
  set(GIT_BRANCH unknown)
  message(WARNING "Unknown Git Branch")
endif()

# Choose URL: origin.https.url > origin.url
if(NOT GIT_REPO_URL_HTTPS STREQUAL "")
  set(GIT_REPO_URL ${GIT_REPO_URL_HTTPS})
else()
  set(GIT_REPO_URL ${GIT_REPO_URL_SSH})
endif()

# Normalize GitHub SSH URLs to HTTPS for display in firmware info
if(GIT_REPO_URL MATCHES "^git@github\\.com:(.+)$")
  set(GIT_REPO_URL "https://github.com/${CMAKE_MATCH_1}")
elseif(GIT_REPO_URL MATCHES "^ssh://git@github\\.com/(.+)$")
  set(GIT_REPO_URL "https://github.com/${CMAKE_MATCH_1}")
endif()
string(REGEX REPLACE "\\.git$" "" GIT_REPO_URL "${GIT_REPO_URL}")

if(GIT_REPO_URL STREQUAL "")
  set(GIT_REPO_URL unknown)
  message(WARNING "Unknown Git Repo URL")
endif()

if(GIT_AUTHOR STREQUAL "")
  set(GIT_AUTHOR unknown)
  message(WARNING "Unknown Git Author")
endif()

string(STRIP ${GIT_BRANCH} GIT_BRANCH)
string(STRIP ${GIT_REPO_URL} GIT_REPO_URL)
string(STRIP ${GIT_AUTHOR} GIT_AUTHOR)

if(GIT_VERSION_RESULT STREQUAL "0" AND
   GIT_VERSION MATCHES "^([0-9]+)\\.([0-9]+)\\.([0-9]+)-([0-9]+)-g[0-9a-f]+(-dirty)?$")
  set(GIT_MAJOR ${CMAKE_MATCH_1})
  set(GIT_MINOR ${CMAKE_MATCH_2})
  set(GIT_PATCH ${CMAKE_MATCH_3})
  set(GIT_TWEAK ${CMAKE_MATCH_4})
  configure_file(${CMAKE_SOURCE_DIR}/VERSION_SRC ${CMAKE_SOURCE_DIR}/VERSION @ONLY)
else()
  # VERSION is generated; never reuse stale release numbers from another branch.
  # Zephyr supplies commit provenance separately through APP_BUILD_VERSION.
  set(GIT_MAJOR 0)
  set(GIT_MINOR 0)
  set(GIT_PATCH 0)
  set(GIT_TWEAK 0)
  configure_file(${CMAKE_SOURCE_DIR}/VERSION_SRC ${CMAKE_SOURCE_DIR}/VERSION @ONLY)
  message(STATUS "No Git release version available; using development version 0.0.0")
endif()

# Pass metadata to C compilation units
add_compile_definitions(
  FW_GIT_BRANCH="${GIT_BRANCH}"
  FW_GIT_REPO_URL="${GIT_REPO_URL}"
  FW_GIT_AUTHOR="${GIT_AUTHOR}"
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
FILE(GLOB_RECURSE app_sources src/*.c)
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
if(NOT CONFIG_SENSOR_USE_MAGNETOMETER)
  list(FILTER app_sources EXCLUDE REGEX ".*/sensor/scan_ext\\.c$")
  list(FILTER app_sources EXCLUDE REGEX ".*/sensor/calibration/(online_mag|mag_fit|magneto|mag_offset_track)\\.c$")
endif()
if(CONFIG_BOARD_NRF52_BSIM)
  # Simulated tracker (tools/bsim): emulated sensors, stubbed battery, host-side data reader.
  list(FILTER app_sources EXCLUDE REGEX ".*/system/battery\\.c$")
  target_sources(app PRIVATE
    tools/bsim/port/icm45686_emul.c
    tools/bsim/port/qmc6309_emul.c
    tools/bsim/port/sim_stubs.c)
  target_include_directories(app PRIVATE tools/bsim/port)
  # nrfx helpers missing from the bsim nrfx replacement headers.
  target_compile_options(app PRIVATE "-DNRFX_ABS(x)=((x)<0?-(x):(x))" "-DNRF_STATIC_ASSERT(c,m)=_Static_assert(c,m)")
  target_sources(native_simulator INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/tools/bsim/port/sim_host.c)
  # nrf_hw_models lacks the nRF54 errata helper used by NCS esb_workarounds.c.
  # (function-like macro: CMake drops those from COMPILE_DEFINITIONS, so pass it as an option)
  zephyr_compile_options("-DNRF_ERRATA_STATIC_CHECK(a,b)=0")
endif()
list(FILTER app_sources EXCLUDE REGEX ".*/sensor/imu/.*\\.c$")
list(FILTER app_sources EXCLUDE REGEX ".*/sensor/mag/.*\\.c$")
target_sources(app PRIVATE ${app_sources})

# IMU drivers
if(CONFIG_SENSOR_DRV_ICM42688)
  target_sources(app PRIVATE src/sensor/imu/ICM42688.c)
endif()
if(CONFIG_SENSOR_DRV_ICM42686)
  target_sources(app PRIVATE src/sensor/imu/ICM42686.c)
endif()
if(CONFIG_SENSOR_DRV_ICM45686)
  target_sources(app PRIVATE src/sensor/imu/ICM45686.c)
endif()
if(CONFIG_SENSOR_DRV_LSM6DSM)
  target_sources(app PRIVATE src/sensor/imu/LSM6DSM.c)
endif()
if(CONFIG_SENSOR_DRV_LSM6DSO)
  target_sources(app PRIVATE src/sensor/imu/LSM6DSO.c)
endif()
# LSM6DSM/DSO vtables call shared helpers defined in LSM6DSV.c (lsm_shutdown,
# lsm_accel_read, …). Compile that TU whenever any LSM6 family DRV is on, even
# if SENSOR_DRV_LSM6DSV=n — keep the Kconfig off so scan/vtable stay trimmed and
# SENSOR_IMU_DRV_COUNT is not inflated.
if(CONFIG_SENSOR_DRV_LSM6DSV OR CONFIG_SENSOR_DRV_LSM6DSM OR CONFIG_SENSOR_DRV_LSM6DSO)
  target_sources(app PRIVATE src/sensor/imu/LSM6DSV.c)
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
if(CONFIG_SENSOR_DRV_MMC5603NJ)
  target_sources(app PRIVATE src/sensor/mag/MMC5603NJ.c)
endif()
if(CONFIG_SENSOR_DRV_MMC5983MA)
  target_sources(app PRIVATE src/sensor/mag/MMC5983MA.c)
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
foreach(_d ICM42688 ICM42686 ICM45686 LSM6DSM LSM6DSO LSM6DSV)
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
  set_property(SOURCE vqf-c/src/vqf.c APPEND PROPERTY COMPILE_OPTIONS -Wno-double-promotion)
endif()

target_include_directories(app PRIVATE src)

# Force recompile for updated build timestamp
add_custom_target(touch_util_h ALL
    COMMAND ${CMAKE_COMMAND} -E touch ${CMAKE_SOURCE_DIR}/src/build_defines.h
)
