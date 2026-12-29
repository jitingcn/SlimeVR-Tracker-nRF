#ifndef SLIMENRF_SENSOR_INTERNAL_H
#define SLIMENRF_SENSOR_INTERNAL_H

#include "sensor.h"

struct sensor_binding {
	const sensor_imu_t *imu;
#if CONFIG_SENSOR_USE_MAGNETOMETER
	const sensor_mag_t *mag;
	int8_t mag_id;
	bool mag_available;
#endif
	int8_t imu_id;
};

int sensor_scan(struct sensor_binding *binding);
void sensor_scan_reset_hints(void);
void sensor_scan_log_spi(enum sensor_interface_dev dev);
#if CONFIG_SENSOR_USE_MAGNETOMETER
bool sensor_mag_uses_i2c_passthrough(void);
const char *sensor_mag_display_name(int mag_id);
#endif

void sensor_temperature_reset_schedule(void);
float sensor_last_imu_temperature(void);
void sensor_loop_read_temperature(
	const sensor_imu_t *imu
#if CONFIG_CONNECTION_RAW_COLLECTION
	, float *raw_collect_temp_c
#endif
#if CONFIG_SENSOR_TCAL_HEATED
	, uint32_t temperature_read_epoch, int64_t temperature_sampled_at_ms
#endif
);

#if CONFIG_SENSOR_TCAL_HEATED
bool sensor_is_running(void);
int sensor_temperature_invalidate(void);
void sensor_temperature_resume(void);
uint32_t sensor_temperature_read_epoch(void);
#endif

#endif
