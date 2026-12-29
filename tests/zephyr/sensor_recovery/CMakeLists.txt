cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(tracker_sensor_recovery)
find_package(Python3 REQUIRED COMPONENTS Interpreter)

set(SENSOR_SOURCE "${CMAKE_CURRENT_SOURCE_DIR}/../../../src/sensor/sensor.c" CACHE FILEPATH "Sensor lifecycle source under test")
set(GENERATED_SENSOR "${CMAKE_CURRENT_BINARY_DIR}/sensor_lifecycle.inc")
get_filename_component(SENSOR_DIR "${SENSOR_SOURCE}" DIRECTORY)
file(GLOB SENSOR_SIBLINGS CONFIGURE_DEPENDS
  "${SENSOR_DIR}/sensor_scan.c" "${SENSOR_DIR}/sensor_temp.c" "${SENSOR_DIR}/sensor_internal.h")
file(CONFIGURE OUTPUT "${CMAKE_CURRENT_BINARY_DIR}/sensor_sources.txt" CONTENT "${SENSOR_SOURCE};${SENSOR_SIBLINGS}\n")
add_custom_command(
  OUTPUT ${GENERATED_SENSOR}
  COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/extract_sensor.py ${SENSOR_SOURCE} ${GENERATED_SENSOR}
  DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/extract_sensor.py ${CMAKE_CURRENT_SOURCE_DIR}/../../host/harness/python/c_extract.py
          ${SENSOR_SOURCE} ${SENSOR_SIBLINGS} ${CMAKE_CURRENT_BINARY_DIR}/sensor_sources.txt
  VERBATIM
)
target_sources(app PRIVATE src/main.c ${GENERATED_SENSOR})
target_include_directories(app PRIVATE ${CMAKE_CURRENT_BINARY_DIR} ../../../src)
target_compile_definitions(app PRIVATE CONFIG_CONNECTION_RAW_COLLECTION=1 CONFIG_SENSOR_USE_MAGNETOMETER=1)
