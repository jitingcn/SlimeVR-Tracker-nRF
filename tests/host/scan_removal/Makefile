CC ?= cc
CFLAGS ?= -O1 -g -std=c11 -Wall -Wextra -Werror
CFLAGS += -Wno-unused-parameter -fsanitize=address,undefined -fno-sanitize-recover=all
CPPFLAGS += -I. -I../imu_drivers -I../../../src -include zephyr/kernel.h
CPPFLAGS += -DCONFIG_SENSOR_USE_MAGNETOMETER=0
LDFLAGS += -fsanitize=address,undefined

.DEFAULT_GOAL := check
IMU_MAPPING := .generated/server_imu_id.inc

$(IMU_MAPPING): ../../../src/connection/connection.c extract_imu.py ../harness/python/c_extract.py
	mkdir -p .generated
	python3 extract_imu.py $< $@

SCAN_SOURCES := ../../../src/sensor/scan.c ../../../src/sensor/scan_table.c ../../../src/sensor/scan_spi.c \
	../../../src/sensor/sensors_tables.c ../../../src/sensor/sensor_none.c
SOURCES := test_scan_removal.c $(SCAN_SOURCES)
SCAN_HEADERS := $(wildcard zephyr/*.h zephyr/*/*.h) app_version.h fw_build_stamp.h \
	../imu_drivers/zephyr/kernel.h ../imu_drivers/zephyr/types.h \
	../imu_drivers/zephyr/logging/log.h ../harness/include/driver_util.h \
	../harness/include/device_types.h ../harness/include/i2c_types.h ../harness/include/spi_types.h \
	$(wildcard ../../../src/sensor/*.h) \
	$(wildcard ../../../src/sensor/imu/*.h) ../../../src/build_defines.h \
	../../../src/system/status.h
HEADERS := $(SCAN_HEADERS) $(IMU_MAPPING)

FULL_CONFIG := -DCONFIG_SENSOR_DRV_ICM42688=1 -DCONFIG_SENSOR_DRV_ICM42686=1 \
	-DCONFIG_SENSOR_DRV_ICM45686=1 -DCONFIG_SENSOR_DRV_ICM56686=1 -DCONFIG_SENSOR_DRV_LSM6DSM=1 \
	-DCONFIG_SENSOR_DRV_LSM6DSO=1 -DCONFIG_SENSOR_DRV_LSM6DSV=1
MINIMAL_CONFIG := -DCONFIG_SENSOR_IMU_DRIVERS_MINIMAL=1
MIXED_CONFIG := $(MINIMAL_CONFIG) -DCONFIG_SENSOR_DRV_ICM42688=1 \
	-DCONFIG_SENSOR_DRV_ICM45686=1 -DCONFIG_SENSOR_DRV_LSM6DSV=1
GROUP_A_CONFIG := $(MINIMAL_CONFIG) -DCONFIG_SENSOR_DRV_ICM42686=1
GROUP_B_CONFIG := $(MINIMAL_CONFIG) -DCONFIG_SENSOR_DRV_LSM6DSO=1
ICM_TESTS := test_minimal_icm45686 test_minimal_icm56686

MAG_SPI_CONFIG := -UCONFIG_SENSOR_USE_MAGNETOMETER -DCONFIG_SENSOR_USE_MAGNETOMETER=1
MAG_I2C_DRIVERS := -DCONFIG_SENSOR_DRV_QMC6309=1 -DCONFIG_SENSOR_DRV_QMC5883P=1 \
	-DCONFIG_SENSOR_DRV_QMC5883L=1 -DCONFIG_SENSOR_DRV_BMM350=1 \
	-DCONFIG_SENSOR_DRV_IST8306=1 -DCONFIG_SENSOR_DRV_IST8308=1 \
	-DCONFIG_SENSOR_DRV_MMC5603NJ=1 -DCONFIG_SENSOR_DRV_ICT153XX=1
MAG_SPI_SUBSET := -DCONFIG_SENSOR_DRV_MMC5983MA=1 -DCONFIG_SENSOR_DRV_AK09940=1
MAG_SPI_ALL := $(MAG_SPI_SUBSET) -DCONFIG_SENSOR_DRV_LIS3MDL=1 \
	-DCONFIG_SENSOR_DRV_LIS2MDL=1 -DCONFIG_SENSOR_DRV_BMM150=1
MAG_SPI_TESTS := test_mag_spi_full test_mag_spi_minimal test_mag_spi_i2c_only test_mag_spi_no_drivers
MAG_SPI_SOURCES := test_mag_spi.c $(SCAN_SOURCES)
MAG_SPI_HEADERS := $(SCAN_HEADERS) $(wildcard ../../../src/sensor/mag/*.h)

PROBE_CPPFLAGS := -I../sensor_drivers -I../imu_drivers -I../../../src \
	-include ../sensor_drivers/zephyr/kernel.h -DCONFIG_SENSOR_USE_MAGNETOMETER=1 \
	-DCONFIG_SENSOR_DRV_ICT153XX=1 -DCONFIG_CONNECTION_RAW_COLLECTION=1
PROBE_SOURCES := test_ext_probes.c ../sensor_drivers/host_log.c \
	../../../src/sensor/scan_ext.c ../../../src/sensor/scan_table.c ../../../src/sensor/interface.c
PROBE_HEADERS := $(wildcard ../../../src/sensor/*.h ../../../src/sensor/imu/*.h) \
	../../../src/sensor/mag/ICT153xx.h \
	$(wildcard ../sensor_drivers/zephyr/*.h ../sensor_drivers/zephyr/*/*.h) \
	$(wildcard ../harness/include/*.h)

.PHONY: check clean

check: test_full test_minimal_mixed test_minimal_group_a test_minimal_group_b $(ICM_TESTS) \
	test_ext_dso test_ext_dsv test_ext_icm $(MAG_SPI_TESTS)
	python3 test_scan_retry.py
	./test_full
	./test_minimal_mixed
	./test_minimal_group_a
	./test_minimal_group_b
	./test_minimal_icm45686
	./test_minimal_icm56686
	./test_ext_dso
	./test_ext_dsv
	./test_ext_icm
	./test_mag_spi_full
	./test_mag_spi_minimal
	./test_mag_spi_i2c_only
	./test_mag_spi_no_drivers

test_full: $(SOURCES) $(HEADERS) Makefile
	$(CC) $(CPPFLAGS) $(FULL_CONFIG) $(CFLAGS) $(SOURCES) $(LDFLAGS) $(LDLIBS) -o $@

test_minimal_mixed: $(SOURCES) $(HEADERS) Makefile
	$(CC) $(CPPFLAGS) $(MIXED_CONFIG) $(CFLAGS) $(SOURCES) $(LDFLAGS) $(LDLIBS) -o $@

test_minimal_group_a: $(SOURCES) $(HEADERS) Makefile
	$(CC) $(CPPFLAGS) $(GROUP_A_CONFIG) $(CFLAGS) $(SOURCES) $(LDFLAGS) $(LDLIBS) -o $@

test_minimal_group_b: $(SOURCES) $(HEADERS) Makefile
	$(CC) $(CPPFLAGS) $(GROUP_B_CONFIG) $(CFLAGS) $(SOURCES) $(LDFLAGS) $(LDLIBS) -o $@

test_minimal_icm45686: MINIMAL_CONFIG += -DCONFIG_SENSOR_DRV_ICM45686=1
test_minimal_icm56686: MINIMAL_CONFIG += -DCONFIG_SENSOR_DRV_ICM56686=1
$(ICM_TESTS): $(SOURCES) $(HEADERS) Makefile
	$(CC) $(CPPFLAGS) $(MINIMAL_CONFIG) $(CFLAGS) $(SOURCES) $(LDFLAGS) $(LDLIBS) -o $@

test_mag_spi_full: MAG_SPI_CONFIG += $(MAG_I2C_DRIVERS) $(MAG_SPI_ALL)
test_mag_spi_minimal: MAG_SPI_CONFIG += $(MAG_I2C_DRIVERS) $(MAG_SPI_SUBSET) -DCONFIG_SENSOR_MAG_DRIVERS_MINIMAL=1
test_mag_spi_i2c_only: MAG_SPI_CONFIG += $(MAG_I2C_DRIVERS)
$(MAG_SPI_TESTS): $(MAG_SPI_SOURCES) $(MAG_SPI_HEADERS) Makefile
	$(CC) $(CPPFLAGS) $(MAG_SPI_CONFIG) $(CFLAGS) -ffunction-sections -fdata-sections \
		$(MAG_SPI_SOURCES) $(LDFLAGS) -Wl,--gc-sections $(LDLIBS) -o $@

QMC_FILTER := ../../../src/sensor/mag/qmc_ext_filter.c

test_ext_dso: $(PROBE_SOURCES) $(PROBE_HEADERS) ../sensor_drivers/test_lsm6dso.c \
		../../../src/sensor/imu/LSM6DSO.c $(QMC_FILTER) $(QMC_FILTER:.c=.h) \
		../../../src/sensor/mag/QMC6309.c ../../../src/sensor/sensor_none.c Makefile
	$(CC) $(PROBE_CPPFLAGS) -DPROBE_DSO=1 $(CFLAGS) -ffunction-sections -fdata-sections \
		$(PROBE_SOURCES) ../../../src/sensor/imu/LSM6DSO.c \
		../../../src/sensor/mag/QMC6309.c $(QMC_FILTER) ../../../src/sensor/sensor_none.c \
		$(LDFLAGS) -Wl,--gc-sections -lm -o $@

test_ext_dsv: $(PROBE_SOURCES) $(PROBE_HEADERS) ../sensor_drivers/test_lsm6dsv.c \
		../../../src/sensor/imu/LSM6DSV.c ../../../src/sensor/imu/LSM6DSV_shub.c Makefile
	$(CC) $(PROBE_CPPFLAGS) -DPROBE_DSV=1 $(CFLAGS) -ffunction-sections -fdata-sections \
		$(PROBE_SOURCES) ../../../src/sensor/imu/LSM6DSV.c ../../../src/sensor/imu/LSM6DSV_shub.c \
		$(LDFLAGS) -Wl,--gc-sections -lm -o $@

test_ext_icm: $(PROBE_SOURCES) $(PROBE_HEADERS) ../sensor_drivers/test_icm45686.c \
		../../../src/sensor/imu/ICM45686.c ../../../src/sensor/imu/ICM45686_i2cm.c Makefile
	$(CC) $(PROBE_CPPFLAGS) -DPROBE_ICM=1 $(CFLAGS) -ffunction-sections -fdata-sections \
		$(PROBE_SOURCES) ../../../src/sensor/imu/ICM45686.c ../../../src/sensor/imu/ICM45686_i2cm.c \
		$(LDFLAGS) -Wl,--gc-sections -lm -o $@

clean:
	$(RM) test_full test_minimal_mixed test_minimal_group_a test_minimal_group_b $(ICM_TESTS) \
		test_ext_dso test_ext_dsv test_ext_icm $(MAG_SPI_TESTS)
	$(RM) $(IMU_MAPPING)
