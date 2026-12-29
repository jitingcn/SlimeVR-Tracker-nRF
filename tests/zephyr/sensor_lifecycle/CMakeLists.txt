cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(tracker_sensor_lifecycle)
find_package(Python3 REQUIRED COMPONENTS Interpreter)

set(TRACKER "${CMAKE_CURRENT_SOURCE_DIR}/../../.." CACHE PATH "Tracker checkout")
set(TWIM "$ENV{ZEPHYR_BASE}/drivers/i2c/i2c_nrfx_twim.c" CACHE FILEPATH "Actual TWIM driver")
set(GENERATED "${CMAKE_CURRENT_BINARY_DIR}/generated")
set(SENSOR_DIR "${TRACKER}/src/sensor")
set(SENSOR_SOURCE "${SENSOR_DIR}/sensor.c")
file(GLOB SENSOR_SIBLINGS CONFIGURE_DEPENDS
  "${SENSOR_DIR}/sensor_scan.c" "${SENSOR_DIR}/sensor_temp.c" "${SENSOR_DIR}/sensor_internal.h")
file(CONFIGURE OUTPUT "${GENERATED}/sensor_sources.txt" CONTENT "${SENSOR_SOURCE};${SENSOR_SIBLINGS}\n")
add_custom_command(
  OUTPUT ${GENERATED}/twim_data.inc ${GENERATED}/twim_funcs.inc ${GENERATED}/scan_funcs.inc
         ${GENERATED}/lifecycle_funcs.inc ${GENERATED}/sensor_loop.inc ${GENERATED}/sensor_wait.inc
         ${GENERATED}/sensor_suspend_heated.inc
  COMMAND ${CMAKE_COMMAND} -E make_directory ${GENERATED}
  COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/extract.py ${TRACKER} ${TWIM} ${GENERATED}
  DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/extract.py ${CMAKE_CURRENT_SOURCE_DIR}/../../host/harness/python/c_extract.py
          ${SENSOR_SOURCE} ${SENSOR_SIBLINGS} ${GENERATED}/sensor_sources.txt
          ${SENSOR_DIR}/scan.c ${TWIM}
  VERBATIM)
target_sources(app PRIVATE src/main.c ${TRACKER}/src/sensor/scan_table.c
               ${GENERATED}/twim_data.inc ${GENERATED}/twim_funcs.inc
               ${GENERATED}/scan_funcs.inc ${GENERATED}/lifecycle_funcs.inc
               ${GENERATED}/sensor_loop.inc ${GENERATED}/sensor_wait.inc ${GENERATED}/sensor_suspend_heated.inc)
target_include_directories(app PRIVATE ${GENERATED} ${TRACKER}/src)
