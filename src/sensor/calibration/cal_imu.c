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
#include "globals.h"
#include "sensor/sensor.h"
#include "system/system.h"
#include "system/watchdog.h"
#include "util.h"
#include "connection/tracker_events.h"

#include <math.h>
#include <errno.h>
#include <string.h>

#include "sensor/magneto/magneto1_4.h"

#include "bias_collect.h"
#include "cal_imu.h"
#include "cal_mag.h"
#include "cal_sample.h"
#include "calibration.h"
#if CONFIG_SENSOR_USE_TCAL
#include "tcal_mls_lut.h"
#include "tcal_runtime.h"
#endif

LOG_MODULE_REGISTER(cal_imu, LOG_LEVEL_INF);

static void imu_step(uint16_t operation_id, struct led_token feedback, uint8_t phase)
{
	cal_event_step(operation_id, phase, 0);
	sensor_calibration_stage(feedback,
		phase == CAL_PHASE_COLLECT ? LED_COLLECT_STILL : LED_PROCESSING);
	if (operation_id) {
		tracker_events_notify();
	}
}

static void imu_failed(uint16_t operation_id, struct led_token feedback, uint8_t phase, uint8_t reason)
{
	cal_event_end(operation_id, CAL_OUTCOME_FAILED, phase, reason);
	sensor_calibration_result(feedback, LED_FAILED);
	if (operation_id) {
		tracker_events_notify();
	}
}

static void imu_cancelled(uint16_t operation_id, struct led_token feedback)
{
	cal_event_end(operation_id, CAL_OUTCOME_CANCELLED, CAL_PHASE_APPLY_PENDING, CAL_REASON_RESET);
	sensor_calibration_result(feedback, LED_CANCELLED);
	if (operation_id) {
		tracker_events_notify();
	}
}


void sensor_calibrate_imu(void)
{
	const uint16_t operation_id = sensor_calibration_current_operation();
	const struct led_token feedback = sensor_calibration_current_feedback();
	const uint32_t generation = sensor_calibration_current_generation();
	int prior_error = 0;
	float g_bias[3] = {0};
	LOG_INF("Calibrating main gyroscope zero rate offset");
	LOG_INF("Rest the device on a stable surface");

	sensor_calibration_stage(feedback, LED_WAIT_STILL);
	if (!wait_for_motion(false, 6)) // Wait for accelerometer to settle, timeout 3s
	{
		imu_failed(operation_id, feedback, CAL_PHASE_WAIT_STILL, CAL_REASON_MOTION);
		return; // Timeout, calibration failed
	}

	sensor_calibration_stage(feedback, LED_COLLECT_STILL);
	k_msleep(500); // Delay before beginning acquisition

#if CONFIG_SENSOR_USE_TCAL
	// Variables to store average temperature and temperature range from calibration
	float avg_temp = NAN;
	float temp_range = NAN;
#endif

	LOG_INF("Reading data");
	imu_step(operation_id, feedback, CAL_PHASE_COLLECT);
#if CONFIG_SENSOR_USE_TCAL
	int err = sensor_offsetBias(g_bias, &avg_temp, &temp_range);
#else
	int err = sensor_offsetBias(g_bias, NULL, NULL);
#endif
	if (err) // This takes about 3s
	{
		if (err == -1) {
			LOG_INF("Motion detected");
		} else if (err == -2) {
			LOG_WRN("Calibration sampling timed out");
		} else if (err == -3) {
			LOG_INF("Temperature instability detected");
		} else if (err == BIAS_COLLECT_INSUFFICIENT_SAMPLES) {
			LOG_WRN("Calibration sampling completed with insufficient samples");
		} else {
			LOG_WRN("Calibration failed: %d", err);
		}
		/* Do not run NAN-through-validate: CMSIS v_epsilon can treat NaN as
		 * in-range and then apply cleared zero bias to NVS/fusion. */
		LOG_INF("Previous calibration unchanged");
		imu_failed(operation_id, feedback, CAL_PHASE_COLLECT,
			   err == -1 ? CAL_REASON_MOTION : err == -2 ? CAL_REASON_SAMPLE_TIMEOUT :
			   err == -3 ? CAL_REASON_TEMPERATURE :
			   err == BIAS_COLLECT_INSUFFICIENT_SAMPLES ? CAL_REASON_INSUFFICIENT_SAMPLES :
			   CAL_REASON_SENSOR_UNAVAILABLE);
		return;
	}
	LOG_INF("Gyroscope bias: %.5f %.5f %.5f", (double)g_bias[0], (double)g_bias[1], (double)g_bias[2]);
#if CONFIG_SENSOR_USE_TCAL
	sys_warm_transaction_begin();
	if (!sensor_calibration_generation_valid(generation)) {
		sys_warm_transaction_end(false);
		imu_cancelled(operation_id, feedback);
		return;
	}
#endif
	bool persist_gyro = true;
#if CONFIG_SENSOR_USE_TCAL
	persist_gyro = !sensor_tcal_get_auto_calibration() || isnan(avg_temp);
#endif
	if (feedback.session && sensor_calibration_generation_valid(generation)) {
		sensor_calibration_result(feedback, LED_STAGE_ACK);
	}
	imu_step(operation_id, feedback, CAL_PHASE_APPLY_PENDING);
	int commit_err = sensor_calibration_commit_bias(g_bias, persist_gyro, operation_id, feedback, prior_error,
		generation);
	if (commit_err) {
#if CONFIG_SENSOR_USE_TCAL
		sys_warm_transaction_end(false);
#endif
		LOG_WRN("Calibration candidate rejected: %d; previous calibration unchanged", commit_err);
		if (commit_err == -ECANCELED) {
			imu_cancelled(operation_id, feedback);
		} else {
			imu_failed(operation_id, feedback, CAL_PHASE_APPLY_PENDING, CAL_REASON_CANDIDATE_REJECTED);
		}
		return;
	}

#if CONFIG_SENSOR_USE_TCAL
	if (!persist_gyro) {
		// Auto temperature calibration enabled: save to tcal data points only, don't change gyro bias
		int temp_err = sys_write(MAIN_GYRO_TEMP_ID, &retained->gyroTemp, &avg_temp, sizeof(avg_temp));
		if (temp_err < 0) {
			prior_error = temp_err;
		}
		LOG_INF("T-Cal auto-calibration enabled: saving to tcal data only, not updating gyro bias");

		sensor_tcal_lock();
		sensor_tcal_track_direction(avg_temp);

		// Check if T-Cal coverage is good - if so, skip saving a redundant point
		tcal_quality_t quality;
		bool has_good_coverage = false;

		if (sensor_tcal_assess_quality(avg_temp, &quality) && quality.temp_in_range) {
			// Find closest point and check for upper/lower bounds
			float closest_distance = INFINITY;
			bool has_lower_bound = false; // Point below current temp
			bool has_upper_bound = false; // Point above current temp
			float sampling_interval = 1.0f / CONFIG_SENSOR_POLY_STEPS_PER_DEGREE;

			for (int i = 0; i < TCAL_BUFFER_SIZE; i++) {
				if (retained->tempCalPoints[i].temp != 0.0f) {
					float point_temp = retained->tempCalPoints[i].temp;
					float distance = fabsf(point_temp - avg_temp);

					if (distance < closest_distance) {
						closest_distance = distance;
					}

					// Check if this point is below or above current temp
					if (point_temp < avg_temp) {
						has_lower_bound = true;
					} else if (point_temp > avg_temp) {
						has_upper_bound = true;
					}
				}
			}

			// Coverage is good when the closest point is within the sampling interval.
			if (closest_distance <= sampling_interval) {
				// Very close to existing point - definitely good coverage
				has_good_coverage = true;
				LOG_INF(
					"T-Cal: Excellent coverage at %.2fC (closest: %.2fC away, within sampling interval)",
					(double)avg_temp,
					(double)closest_distance
				);
			} else {
				// Log why coverage is insufficient
				if (!has_lower_bound || !has_upper_bound) {
					LOG_INF(
						"T-Cal: Coverage insufficient at %.2fC (missing %s bound, closest: %.2fC)",
						(double)avg_temp,
						!has_lower_bound ? "lower" : "upper",
						(double)closest_distance
					);
				} else {
					LOG_INF(
						"T-Cal: Coverage insufficient at %.2fC (closest: %.2fC > threshold: %.2fC)",
						(double)avg_temp,
						(double)closest_distance,
						(double)(sampling_interval * 1.0f)
					);
				}
			}
		}

		if (has_good_coverage) {
			LOG_INF("T-Cal: Coverage sufficient at %.2fC, skipping point save", (double)avg_temp);
		}

		if (!has_good_coverage) {
			// Save as new calibration point
			LOG_INF(
				"T-Cal: Saving calibration point at average temp %.2fC (range: %.2fC)",
				(double)avg_temp,
				(double)temp_range
			);
			int idx = TEMP_TO_IDX(avg_temp);
			if (idx >= 0 && idx < TCAL_BUFFER_SIZE) {
				struct TempCalPoint *point = &retained->tempCalPoints[idx];
				sensor_tcal_blend_point(point, g_bias, g_bias);
				retained->tempCalState.count += point->temp == 0.0f;
				point->temp = avg_temp;
				memcpy(point->bias, g_bias, sizeof(point->bias));
				sensor_tcal_refresh_model();
				sensor_tcal_mark_measured_bias();
				sensor_tcal_unlock();
				/* User-initiated: warm-mark then flush so pin-reset keeps points. */
				update_tcal_state();
				int warm_err = sys_flush_warm();
				if (warm_err < 0) {
					prior_error = warm_err;
				}

			} else {
				sensor_tcal_unlock();
				LOG_WRN(
					"T-Cal: Temperature %.2fC is outside the configured calibration range. Point not saved.",
					(double)avg_temp
				);
			}
		} else {
			sensor_tcal_unlock();
		}
	}
#endif

#if CONFIG_SENSOR_USE_TCAL
	sensor_calibration_record_storage_error(generation, prior_error);
	sys_warm_transaction_end(false);
#endif
	LOG_INF("Calibration queued for next sensor frame");
}

#if CONFIG_SENSOR_USE_ACCEL_CALIBRATION
// Collect 18 distinct orientations; no fixed face/edge template is enforced.
#define CALIB_TARGET_SAMPLES 18
// Orientation difference threshold (cosine value): cos(25 deg) ~= 0.90.
#define MIN_ORIENTATION_DIFF_COS 0.90f
// Acceleration threshold for determining stationary state
#define THRESHOLD_ACC 0.02f
// Number of samples to collect for each orientation
#define SAMPLES_PER_ORIENTATION 500
// Timeout for waiting for new pose (30 seconds in milliseconds)
#define CALIB_POSE_TIMEOUT_MS 30000
typedef struct {
	float x, y, z;
} Vector3;

static int sensor_calibration_collect_accel_poses(float a_inv[][3], int *captured_count_out)
{
	const uint16_t op = sensor_calibration_current_operation();
	const struct led_token feedback = sensor_calibration_current_feedback();
	int64_t last_motion_event = -1000;
	struct accel_rest_state rest_state = {0};
	struct sensor_accel_observation observation;
	const float *pose_reference = observation.v;
	float rate = sensor_get_accel_odr() / CONFIG_SENSOR_ACCEL_OVERSAMPLING;
	/* Allow three output periods and two polling intervals, up to the existing wait timeout. */
	uint32_t max_gap_ms = isfinite(rate) && rate > 0.0f
		? (uint32_t)fminf(1000.0f, fmaxf(100.0f, 40.0f + ceilf(3000.0f / rate)))
		: 1000U;

	Vector3 captured_dirs[CALIB_TARGET_SAMPLES];
	int captured_count = 0;
	int64_t last_new_pose_time = k_uptime_get(); // Track time of last new pose

	// Initialize output parameter
	if (captured_count_out) {
		*captured_count_out = 0;
	}

	magneto_reset();

	LOG_INF("Starting accelerometer calibration (Target: %d orientations)", CALIB_TARGET_SAMPLES);
	LOG_INF("Please rotate device to random orientations and hold still.");

	// Main loop: until target number of samples collected
	while (captured_count < CALIB_TARGET_SAMPLES) {

		cal_event_step(op, CAL_PHASE_WAIT_POSE, captured_count + 1);
		tracker_events_notify();
		// 1. Wait for device to be stationary
		sensor_calibration_stage(feedback, LED_WAIT_MOVE);
		bool pose_timeout = false;
		while (1) {
			/* Feed watchdog during user interaction wait */
			watchdog_feed(WDT_CHANNEL_CALIBRATION);

			/* Check for timeout - no new pose in CALIB_POSE_TIMEOUT_MS */
			if ((k_uptime_get() - last_new_pose_time) > CALIB_POSE_TIMEOUT_MS) {
				LOG_WRN("Timeout: No new pose detected for %d seconds", CALIB_POSE_TIMEOUT_MS / 1000);
				pose_timeout = true;
				break;
			}

			if (sensor_wait_accel_observation(&observation, K_MSEC(1000))) {
				cal_event_end(op, CAL_OUTCOME_FAILED, CAL_PHASE_WAIT_POSE, CAL_REASON_SAMPLE_TIMEOUT);
				tracker_events_notify();
				return -2; // Timeout, magneto state not handled here
			}

			bool rest = isAccRest(&observation, k_uptime_get_32(), max_gap_ms, THRESHOLD_ACC, &rest_state);

			if (rest) {
				// Device is stationary, now check if this pose is new
				float norm = sqrtf(pose_reference[0] * pose_reference[0] +
					pose_reference[1] * pose_reference[1] + pose_reference[2] * pose_reference[2]);
				if (norm < 0.1f) {
					continue; // Prevent division by zero (unlikely under gravity)
				}

				// Normalize current vector
				float curr_dir_x = pose_reference[0] / norm;
				float curr_dir_y = pose_reference[1] / norm;
				float curr_dir_z = pose_reference[2] / norm;

				bool is_duplicate = false;
				// Compare with historical data
				for (int i = 0; i < captured_count; i++) {
					// Calculate cosine of angle using dot product
					float dot = curr_dir_x * captured_dirs[i].x + curr_dir_y * captured_dirs[i].y
							  + curr_dir_z * captured_dirs[i].z;

					if (dot > MIN_ORIENTATION_DIFF_COS) {
						is_duplicate = true;
						break;
					}
				}

				if (!is_duplicate) {
					// This is a new valid pose! Break the wait loop and start capturing data
					captured_dirs[captured_count].x = curr_dir_x;
					captured_dirs[captured_count].y = curr_dir_y;
					captured_dirs[captured_count].z = curr_dir_z;
					break;
				}
				// Repeated orientations are normal attempts, not failures.
				sensor_calibration_stage(feedback, LED_WAIT_MOVE);
				k_msleep(100); // Debounce slightly
			}
			k_msleep(20);
		}

		// Check if we timed out waiting for a new pose
		if (pose_timeout) {
			if (captured_count_out) {
				*captured_count_out = captured_count;
			}
			// Return -3 for timeout with captured_count available for partial save decision
			return -3;
		}

		// Reset timeout counter when a new valid pose is found
		last_new_pose_time = k_uptime_get();

		/* Only the calibration worker collects poses. Keep upper-triangular
		 * rollback storage off its stack (ATA is symmetric). */
		static struct {
			double ata[55];
			double norm_sum;
			double sample_count;
		} committed;
		{
			size_t k = 0;
			for (int i = 0; i < 10; i++) {
				for (int j = i; j < 10; j++) {
					committed.ata[k++] = mag_cal_workspace.ata[i * 10 + j];
				}
			}
		}
		committed.norm_sum = norm_sum;
		committed.sample_count = sample_count;

		LOG_INF("Capturing pose %d/%d...", captured_count + 1, CALIB_TARGET_SAMPLES);
		cal_event_step(op, CAL_PHASE_CAPTURE_POSE, captured_count + 1);
		tracker_events_notify();
		sensor_calibration_stage(feedback, LED_COLLECT_STILL);
		sensor_discard_pending_accel();

		float rawData[3];
		int sample_idx = 0;
		while (sample_idx < SAMPLES_PER_ORIENTATION) {
			if (sensor_wait_accel(rawData, K_MSEC(1000))) {
				cal_event_end(op, CAL_OUTCOME_FAILED, CAL_PHASE_CAPTURE_POSE, CAL_REASON_SAMPLE_TIMEOUT);
				tracker_events_notify();
				return -2;
			}

			if (!v_epsilon(rawData, pose_reference, 0.03f)) {
				LOG_INF("Motion detected during capture, retrying...");
				int64_t now = k_uptime_get();
				if (now - last_motion_event >= 1000) {
					last_motion_event = now;
					cal_event_step(op, CAL_PHASE_RETRY, CAL_REASON_MOTION);
					tracker_events_notify();
				}
				sample_idx = -1;
				break;
			}
			magneto_sample(rawData[0], rawData[1], rawData[2], mag_cal_workspace.ata, &norm_sum, &sample_count);

			sample_idx++;

			if (sample_idx % 50 == 0) {
				printk(".");
				/* Feed watchdog periodically during sampling */
				watchdog_feed(WDT_CHANNEL_CALIBRATION);
			}
		}

		if (sample_idx == -1) {
			size_t k = 0;
			for (int i = 0; i < 10; i++) {
				for (int j = i; j < 10; j++) {
					double v = committed.ata[k++];
					mag_cal_workspace.ata[i * 10 + j] = v;
					mag_cal_workspace.ata[j * 10 + i] = v;
				}
			}
			norm_sum = committed.norm_sum;
			sample_count = committed.sample_count;
			rest_state.initialized = false;
			continue;
		}

		captured_count++;
		rest_state.initialized = false;
		cal_event_step(op, CAL_PHASE_POSE_DONE, captured_count);
		tracker_events_notify();
		sensor_calibration_result(feedback, LED_STAGE_ACK);
		sensor_calibration_stage(feedback, LED_WAIT_MOVE);
		LOG_INF("Pose %d saved!", captured_count);

		k_msleep(500);
	}

	if (captured_count_out) {
		*captured_count_out = captured_count;
	}

	LOG_INF("Calculating calibration matrix...");
	cal_event_step(op, CAL_PHASE_FIT, 0);
	sensor_calibration_stage(feedback, LED_PROCESSING);
	tracker_events_notify();

	wait_for_threads();
	int err = magneto_current_calibration(a_inv, mag_cal_workspace.ata, norm_sum, sample_count);

	magneto_reset();
	if (err) {
		cal_event_end(op, CAL_OUTCOME_FAILED, CAL_PHASE_FIT, CAL_REASON_FIT_ERROR);
		tracker_events_notify();
		return err;
	}

	LOG_INF("Calibration calculation complete.");
	return 0;
}

// Minimum poses required to save a partial accelerometer calibration.
#define CALIB_MIN_POSES_FOR_PARTIAL 6

void sensor_calibrate_accel(void)
{
	const uint16_t operation_id = sensor_calibration_current_operation();
	const struct led_token feedback = sensor_calibration_current_feedback();
	const uint32_t generation = sensor_calibration_current_generation();
	bool partial = false;
	float a_inv[4][3];
	int captured_count = 0;
	LOG_INF("Calibrating main accelerometer (18 orientations)");
	LOG_INF("Rest the device on a stable surface");

	sensor_calibration_identity_accel(a_inv);
	int err = sensor_calibration_collect_accel_poses(a_inv, &captured_count);
	if (err) {
		if (err == -3) {
			// Timeout occurred - check if we have enough samples for partial calibration
			LOG_WRN("Calibration timeout after %d poses (minimum: %d)", captured_count, CALIB_MIN_POSES_FOR_PARTIAL);
			if (captured_count >= CALIB_MIN_POSES_FOR_PARTIAL) {
				// We have enough samples, try to calculate calibration from partial data
				LOG_INF("Attempting partial calibration with %d poses...", captured_count);
				imu_step(operation_id, feedback, CAL_PHASE_FIT);
				wait_for_threads();
				err = magneto_current_calibration(a_inv, mag_cal_workspace.ata, norm_sum, sample_count);
				magneto_reset();
				partial = !err;
			} else {
				// Not enough samples - discard and restore previous calibration
				LOG_ERR("Insufficient poses for calibration, discarding data");
				magneto_reset();
				imu_failed(operation_id, feedback, CAL_PHASE_WAIT_POSE, CAL_REASON_INSUFFICIENT_SAMPLES);
				return; // Existing calibration is preserved in accBAinv
			}
		} else {
			magneto_reset();
			if (err == -1) {
				LOG_INF("Motion detected");
			}
		}
	}
	if (err) {
		LOG_WRN("Accelerometer calibration failed: %d; previous calibration unchanged", err);
		imu_failed(operation_id, feedback, CAL_PHASE_FIT, CAL_REASON_FIT_ERROR);
		return;
	}

	if (!err) {
		LOG_INF("Accelerometer matrix:");
		for (int i = 0; i < 3; i++) {
			LOG_INF(
				"%.5f %.5f %.5f %.5f",
				(double)a_inv[0][i],
				(double)a_inv[1][i],
				(double)a_inv[2][i],
				(double)a_inv[3][i]
			);
		}
	}
	if (partial) {
		cal_event_set_completion_reason(operation_id, CAL_REASON_PARTIAL);
	}
	imu_step(operation_id, feedback, CAL_PHASE_APPLY_PENDING);
	int commit_err = sensor_calibration_commit_accel(a_inv, operation_id, feedback, partial, generation);
	if (commit_err) {
		LOG_WRN("Accelerometer calibration candidate rejected: %d; previous calibration unchanged", commit_err);
		if (commit_err == -ECANCELED) {
			imu_cancelled(operation_id, feedback);
		} else {
			imu_failed(operation_id, feedback, CAL_PHASE_APPLY_PENDING, CAL_REASON_CANDIDATE_REJECTED);
		}
		return;
	}
	LOG_INF("Accelerometer calibration queued for next sensor frame");

}
#endif
