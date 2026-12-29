/*
	SlimeVR Code is placed under the MIT license
	Copyright (c) 2025 SlimeVR Contributors

	Permission is hereby granted, free of charge, to any person obtaining a copy
	of this software and associated documentation files (the "Software"), to deal
	in the Software without restriction, including without limitation the rights
	to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
	copies of the Software, and to permit persons to whom the Software is
	furnished to do so, subject to the following conditions:

	The above copyright notice and this permission notice shall be included in
	all copies or substantial portions of the Software.

	THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
	IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
	FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
	AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
	LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
	OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
	THE SOFTWARE.
*/
#if CONFIG_SENSOR_TCAL_HEATED
#include <errno.h>
#endif
#if CONFIG_CONNECTION_RAW_COLLECTION
#include <math.h>
#endif
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include "sensor_internal.h"
#include "connection/connection.h"
#include "util.h"
#if CONFIG_SENSOR_USE_TCAL
#include "calibration/calibration.h"
#endif
#if CONFIG_SENSOR_TCAL_HEATED
#include "calibration/tcal_heated.h"
#include "system/esb_ota.h"
#include "system/power.h"
#endif

#if DEBUG
LOG_MODULE_DECLARE(sensor, LOG_LEVEL_DBG);
#else
LOG_MODULE_DECLARE(sensor, LOG_LEVEL_INF);
#endif

static float temp; // sensor temperature
#define SENSOR_TEMP_REG_READ_INTERVAL_MS 40
static int64_t next_temp_read_ms;
#if CONFIG_CONNECTION_RAW_COLLECTION
static int64_t last_temp_time = -1000;
#endif

#if CONFIG_SENSOR_USE_TCAL
/* Single LPF: τ=500ms without active curve, τ=100ms when LUT/MLS apply ready. */
#ifndef SENSOR_TCAL_TEMP_FILTER_TAU_MS
#define SENSOR_TCAL_TEMP_FILTER_TAU_MS 500 // ms — ZRO / collect / display
#endif
#ifndef SENSOR_TCAL_TEMP_CURVE_TAU_MS
#define SENSOR_TCAL_TEMP_CURVE_TAU_MS 100 // ms — when curve compensation active
#endif

static float sensor_tcal_temp = 25.0f;
static float sensor_tcal_temp_raw = 25.0f;
static bool sensor_tcal_temp_filter_initialized = false;
static int64_t sensor_tcal_temp_filter_last_ms = 0;
#endif

#if CONFIG_SENSOR_TCAL_HEATED
static struct k_spinlock temperature_observation_lock;
static K_MUTEX_DEFINE(temperature_lifecycle_lock);
static struct sensor_temperature_observation temperature_observation;
static bool temperature_observation_valid;
static bool temperature_observation_enabled;
static uint32_t temperature_filter_epoch;
static uint32_t temperature_epoch;

int sensor_get_imu_temperature_observation(
	struct sensor_temperature_observation *out, int64_t max_age_ms)
{
	if (!out || max_age_ms < 0) {
		return -EINVAL;
	}
	k_spinlock_key_t key = k_spin_lock(&temperature_observation_lock);
	struct sensor_temperature_observation sample = temperature_observation;
	bool valid = temperature_observation_valid;
	k_spin_unlock(&temperature_observation_lock, key);
	int64_t age = k_uptime_get() - sample.sampled_at_ms;
	if (!valid || age < 0 || age > max_age_ms) {
		return -EAGAIN;
	}
	*out = sample;
	return 0;
}

int sensor_temperature_invalidate(void)
{
	/* Never enter from a calibration/core lock: closing admission may take
	 * the shared request gate and synchronously stop the PWM. */
	k_mutex_lock(&temperature_lifecycle_lock, K_FOREVER);
	k_spinlock_key_t key = k_spin_lock(&temperature_observation_lock);
	temperature_observation_valid = false;
	temperature_observation_enabled = false;
	temperature_epoch++;
	k_spin_unlock(&temperature_observation_lock, key);
	int err = sensor_tcal_heated_abort(TCAL_HEATED_STOP_SENSOR_STOP);
	k_mutex_unlock(&temperature_lifecycle_lock);
	return err;
}

void sensor_temperature_resume(void)
{
	k_mutex_lock(&temperature_lifecycle_lock, K_FOREVER);
	k_spinlock_key_t key = k_spin_lock(&temperature_observation_lock);
	temperature_observation_enabled = sensor_is_running();
	temperature_observation_valid = false;
	temperature_epoch++;
	k_spin_unlock(&temperature_observation_lock, key);
	k_mutex_unlock(&temperature_lifecycle_lock);
}

uint32_t sensor_temperature_read_epoch(void)
{
	k_spinlock_key_t key = k_spin_lock(&temperature_observation_lock);
	uint32_t epoch = temperature_epoch;
	k_spin_unlock(&temperature_observation_lock, key);
	return epoch;
}

static void sensor_temperature_publish(uint32_t epoch, int64_t sampled_at_ms)
{
	k_mutex_lock(&temperature_lifecycle_lock, K_FOREVER);
	k_spinlock_key_t key = k_spin_lock(&temperature_observation_lock);
	bool accepted = temperature_observation_enabled && epoch == temperature_epoch
		&& sensor_is_running()
		&& v_finite(&sensor_tcal_temp_raw, 1) && v_finite(&sensor_tcal_temp, 1)
		&& sensor_tcal_temp_raw > -20.0f && sensor_tcal_temp_raw < 60.0f
		&& sensor_tcal_temp > -20.0f && sensor_tcal_temp < 60.0f;
	if (accepted) {
		temperature_observation.raw_c = sensor_tcal_temp_raw;
		temperature_observation.filtered_c = sensor_tcal_temp;
		temperature_observation.sampled_at_ms = sampled_at_ms;
		temperature_observation.sequence++;
		temperature_observation_valid = true;
	}
	k_spin_unlock(&temperature_observation_lock, key);
	if (accepted && heater_power_ready() && !esb_ota_is_active() && !connection_get_ota_suppressed()) {
		sensor_tcal_heated_set_ready(true);
	}
	k_mutex_unlock(&temperature_lifecycle_lock);
}
#endif

void sensor_temperature_reset_schedule(void)
{
	next_temp_read_ms = 0;
}

float sensor_last_imu_temperature(void)
{
	return temp;
}

#if CONFIG_SENSOR_USE_TCAL
float sensor_get_current_imu_temperature(void)
{
	return sensor_tcal_temp_filter_initialized ? sensor_tcal_temp : sensor_tcal_temp_raw;
}
#endif

void sensor_loop_read_temperature(
	const sensor_imu_t *imu
#if CONFIG_CONNECTION_RAW_COLLECTION
	, float *raw_collect_temp_c
#endif
#if CONFIG_SENSOR_TCAL_HEATED
	, uint32_t temperature_read_epoch, int64_t temperature_sampled_at_ms
#endif
)
{
#if CONFIG_SENSOR_TCAL_HEATED
	if (temperature_read_epoch != temperature_filter_epoch) {
		temperature_filter_epoch = temperature_read_epoch;
		sensor_tcal_temp_filter_initialized = false;
		next_temp_read_ms = 0;
	}
#endif
	// FIFO-backed temperatures belong to the current accel/gyro batch.
	bool do_temp_read = !imu->temp_reg_read || k_uptime_get() >= next_temp_read_ms;
#if CONFIG_SENSOR_TCAL_HEATED
	do_temp_read = do_temp_read || sensor_tcal_heated_busy();
#endif
	if (do_temp_read) {
		temp = imu->temp_read();
		int64_t now_ms = k_uptime_get();
#if CONFIG_SENSOR_USE_TCAL
		if (v_finite(&temp, 1) && temp != 0.0f && temp > -20.0f && temp < 60.0f) {
			if (imu->temp_reg_read) {
				next_temp_read_ms = now_ms + SENSOR_TEMP_REG_READ_INTERVAL_MS;
			}
#if CONFIG_CONNECTION_RAW_COLLECTION
			last_temp_time = now_ms;
#endif
			sensor_tcal_temp_raw = temp;

			if (!sensor_tcal_temp_filter_initialized) {
				sensor_tcal_temp = temp;
				sensor_tcal_temp_filter_initialized = true;
			} else {
				int64_t dt_ms = now_ms - sensor_tcal_temp_filter_last_ms;
				if (dt_ms < 0 || dt_ms > 10000) {
					sensor_tcal_temp = temp;
				} else {
					if (dt_ms == 0) {
						dt_ms = 1;
					}
					float dt = (float)dt_ms;
					unsigned int tau_ms
						= sensor_tcal_curve_apply_ready() ? SENSOR_TCAL_TEMP_CURVE_TAU_MS : SENSOR_TCAL_TEMP_FILTER_TAU_MS;
					float alpha = dt / ((float)tau_ms + dt);
					sensor_tcal_temp = sensor_tcal_temp + alpha * (temp - sensor_tcal_temp);
				}
			}
			sensor_tcal_temp_filter_last_ms = now_ms;
#if CONFIG_SENSOR_TCAL_HEATED
			sensor_temperature_publish(temperature_read_epoch, temperature_sampled_at_ms);
#endif
			connection_update_sensor_temp(sensor_tcal_temp);
		}
#if CONFIG_SENSOR_TCAL_HEATED
		else {
			/* Invalid transactions must not leave an admissible cached reading.
			 * In particular, an out-of-range hot reading is not mere absence. */
			k_mutex_lock(&temperature_lifecycle_lock, K_FOREVER);
			k_spinlock_key_t key = k_spin_lock(&temperature_observation_lock);
			temperature_observation_valid = false;
			k_spin_unlock(&temperature_observation_lock, key);
			enum tcal_heated_stop_reason reason = v_finite(&temp, 1)
				&& temp >= CONFIG_SENSOR_TCAL_HEATED_MAX_TEMP_C
				? TCAL_HEATED_STOP_OVERTEMP : TCAL_HEATED_STOP_STALE_TEMP;
			int err = sensor_tcal_heated_abort(reason);
			if (err) {
				LOG_ERR("Heater temperature fault shutdown failed: %d", err);
			}
			sensor_tcal_heated_set_ready(false);
			k_mutex_unlock(&temperature_lifecycle_lock);
		}
#endif
#else
		if (imu->temp_reg_read && v_finite(&temp, 1)) {
			next_temp_read_ms = now_ms + SENSOR_TEMP_REG_READ_INTERVAL_MS;
		}
#if CONFIG_CONNECTION_RAW_COLLECTION
		last_temp_time = now_ms;
#endif
		connection_update_sensor_temp(temp);
#endif
	}
#if CONFIG_SENSOR_TCAL_HEATED
	sensor_tcal_heated_check_safety();
#endif

#if CONFIG_CONNECTION_RAW_COLLECTION
	*raw_collect_temp_c = NAN;
	int64_t temp_age_ms = k_uptime_get() - last_temp_time;
#if CONFIG_SENSOR_USE_TCAL
	if (last_temp_time >= 0 && temp_age_ms <= 1000) {
		*raw_collect_temp_c = sensor_tcal_temp_filter_initialized ? sensor_tcal_temp : sensor_tcal_temp_raw;
	}
#else
	if (last_temp_time >= 0 && temp_age_ms <= 1000) {
		*raw_collect_temp_c = temp;
	}
#endif
#endif
}
