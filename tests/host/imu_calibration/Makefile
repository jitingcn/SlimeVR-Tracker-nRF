CC ?= cc
CFLAGS ?= -O1 -g -std=c11 -Wall -Wextra -Werror
CFLAGS += -fsanitize=undefined -fno-sanitize-recover=undefined -pthread -I. -I.generated -I../../../src
CFLAGS += -DCONFIG_SENSOR_USE_ACCEL_CALIBRATION=1 -DCONFIG_SENSOR_USE_TCAL=1 -DCONFIG_CMSIS_DSP=0 -DCONFIG_SENSOR_USE_SENS_CALIBRATION=0
CFLAGS += -DCONFIG_CONNECTION_RAW_COLLECTION=1 -DCONFIG_SENSOR_USE_MAGNETOMETER=1
LDLIBS += -lm -fsanitize=undefined -pthread

SOURCES := test_imu_calibration.c ../../../src/sensor/calibration/imu_calibration.c
HEADERS := ../../../src/sensor/calibration/imu_calibration.h ../../../src/sensor/calibration/calibration.h globals.h system/system.h util.h zephyr/kernel.h
HEADERS += event_probe.h ../../../src/connection/tracker_events.h ../../../src/connection/tracker_event_protocol.h
HEADERS += ../../../src/sensor/calibration/tcal_runtime.h ../../../src/sensor/calibration/cal_sample.h

.PHONY: check clean

check: test_imu_calibration test_lifecycle test_button test_button_extra test_imu_worker
	./test_imu_calibration
	./test_lifecycle
	./test_button
	./test_button_extra
	./test_imu_worker

test_imu_calibration: $(SOURCES) $(HEADERS)
	$(CC) $(CFLAGS) -o $@ $(SOURCES) $(LDLIBS)

SENSOR_DIR := ../../../src/sensor
SENSOR_SPLIT := $(wildcard $(addprefix $(SENSOR_DIR)/,sensor_scan.c sensor_temp.c sensor_internal.h))

SYSTEM_DIR := ../../../src/system
SYSTEM_SPLIT := $(wildcard $(SYSTEM_DIR)/button.c)

.generated.stamp: extract_lifecycle.py ../harness/python/c_extract.py ../harness/python/system_extract.py \
                  $(SYSTEM_DIR) $(SYSTEM_DIR)/system.c $(SYSTEM_SPLIT) \
                  $(SENSOR_DIR) $(SENSOR_DIR)/sensor.c $(SENSOR_SPLIT) $(SENSOR_DIR)/calibration/cal_imu.c
	python3 extract_lifecycle.py .generated
	touch $@

test_lifecycle: test_lifecycle.c ../../../src/sensor/calibration/imu_calibration.c $(HEADERS) .generated.stamp
	$(CC) $(CFLAGS) -DTEST_LIFECYCLE -o $@ test_lifecycle.c ../../../src/sensor/calibration/imu_calibration.c $(LDLIBS)

test_imu_worker: test_imu_worker.c ../../../src/sensor/calibration/imu_calibration.c $(HEADERS) .generated.stamp
	$(CC) $(CFLAGS) -UCONFIG_SENSOR_USE_TCAL -DCONFIG_SENSOR_USE_TCAL=0 -DTEST_IMU_PREEMPT -o $@ test_imu_worker.c ../../../src/sensor/calibration/imu_calibration.c $(LDLIBS)

test_button: test_button.c .generated.stamp
	$(CC) $(CFLAGS) -DCONFIG_USER_EXTRA_ACTIONS=0 -o $@ test_button.c $(LDLIBS)

test_button_extra: test_button.c .generated.stamp
	$(CC) $(CFLAGS) -DCONFIG_USER_EXTRA_ACTIONS=1 -o $@ test_button.c $(LDLIBS)

clean:
	$(RM) test_imu_calibration test_lifecycle test_button test_button_extra test_imu_worker .generated.stamp
	$(RM) -r .generated
