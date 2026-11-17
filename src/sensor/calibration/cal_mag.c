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
#include "connection/tracker_events.h"
#include "sensor/sensor.h"
#include "system/system.h"
#include "system/watchdog.h"
#include "util.h"
#include <errno.h>

#include <math.h>
#include <string.h>

#if CONFIG_CMSIS_DSP
#include <arm_math.h>
#endif

#include "sensor/magneto/magneto1_4.h"

#include "bias_collect.h"
#include "cal_mag.h"
#include "cal_sample.h"
#include "calibration.h"
#if CONFIG_SENSOR_USE_MAGNETOMETER
#include "mag_common.h"
#include "online_mag.h"
#include "mag_offset_track.h"
#endif

LOG_MODULE_REGISTER(cal_mag, LOG_LEVEL_INF);

union mag_cal_workspace mag_cal_workspace;
double norm_sum;
double sample_count;

#if CONFIG_SENSOR_USE_MAGNETOMETER
/* Owned here; declared in mag_common.h for online_mag / calibration glue. */
uint8_t magneto_progress;

static int64_t mag_cal_last_status_log;
static uint8_t mag_cal_coverage;


/* Direction range tracking for manual calibration: per-axis min/max of normalized direction */
static float dir_min[3];
static float dir_max[3];

static mag_center_estimator_t manual_center_estimator;

/* Manual collection accepts changes in magnetic or trustworthy gravity direction. */
static float manual_last_dir[3];
static float manual_last_accel_dir[3];

static void magneto_update_dir_range(const float v[3]);
static float magneto_min_dir_range(void);
static void sensor_sample_mag_magneto_sample(const float m[3], float m_inv[4][3]);

/* Sample reservoir to check fit quality (calibrated field strength variation). */
#define MAG_CAL_CHECK_SAMPLES 64
static float mag_cal_check[MAG_CAL_CHECK_SAMPLES][3];
static uint32_t mag_cal_check_seen;

static void mag_cal_check_add(const float m[3])
{
	uint32_t slot = mag_cal_check_seen++;
	if (slot >= MAG_CAL_CHECK_SAMPLES) {
		static uint32_t x = 2463534242u; /* xorshift32: uniform enough for a reservoir */
		x ^= x << 13;
		x ^= x >> 17;
		x ^= x << 5;
		slot = x % mag_cal_check_seen;
	}
	if (slot < MAG_CAL_CHECK_SAMPLES) {
		memcpy(mag_cal_check[slot], m, sizeof(mag_cal_check[slot]));
	}
}

#if CONFIG_SENSOR_MAG_CAL_SPHERE
/* Sphere fit |m|^2 = 2 c.m + k via normal equations. */
static double sphere_ata[4][4];
static double sphere_atb[4];

static void sphere_add(const float m[3])
{
	double row[4] = {2.0 * m[0], 2.0 * m[1], 2.0 * m[2], 1.0};
	double target = (double)m[0] * m[0] + (double)m[1] * m[1] + (double)m[2] * m[2];
	for (int i = 0; i < 4; i++) {
		for (int j = 0; j < 4; j++) {
			sphere_ata[i][j] += row[i] * row[j];
		}
		sphere_atb[i] += row[i] * target;
	}
}

static bool sphere_solve(float center[3])
{
	double x[4];
	if (!mag_sphere_solve(sphere_ata, sphere_atb, x)) {
		return false;
	}
	for (int i = 0; i < 3; i++) {
		center[i] = (float)x[i];
	}
	return true;
}

static float outlier_ref[4]; /* center xyz, radius; radius 0 = not fitted yet */
static uint32_t outlier_ref_count;
#endif
static uint32_t mag_cal_rejected;

/* True for a sample disturbed by a nearby magnet (see MAG_CAL_MAX_RAW_NORM_G). */
static bool mag_cal_outlier(const float m[3])
{
	if (magneto_norm_sq(m) > MAG_CAL_MAX_RAW_NORM_G * MAG_CAL_MAX_RAW_NORM_G) {
		return true;
	}
#if CONFIG_SENSOR_MAG_CAL_SPHERE
	uint32_t n = (uint32_t)sample_count;
	if (n < MAG_CAL_OUTLIER_MIN_SAMPLES) {
		return false;
	}
	if (n != outlier_ref_count && (n % 16 == 0 || !(outlier_ref[3] > 0))) {
		double x[4];
		outlier_ref_count = n;
		if (mag_sphere_solve(sphere_ata, sphere_atb, x)) {
			double r2 = x[3] + x[0] * x[0] + x[1] * x[1] + x[2] * x[2];
			outlier_ref[3] = r2 > 0 ? (float)sqrt(r2) : 0;
			for (int i = 0; i < 3; i++) {
				outlier_ref[i] = (float)x[i];
			}
		}
	}
	if (!(outlier_ref[3] > 0)) {
		return false;
	}
	float d[3] = {m[0] - outlier_ref[0], m[1] - outlier_ref[1], m[2] - outlier_ref[2]};
	return fabsf(sqrtf(magneto_norm_sq(d)) / outlier_ref[3] - 1.0f) > MAG_CAL_OUTLIER_FRAC;
#else
	return false;
#endif
}

/* Field strength variation (%) of the reservoir under m_inv. */
static float mag_cal_norm_cv(const float m_inv[4][3])
{
	uint32_t n = MIN(mag_cal_check_seen, MAG_CAL_CHECK_SAMPLES);
	float sum = 0, sum_sq = 0;
	for (uint32_t k = 0; k < n; k++) {
		float v[3];
		memcpy(v, mag_cal_check[k], sizeof(v));
		apply_BAinv(v, (float(*)[3])m_inv);
		float norm = sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
		sum += norm;
		sum_sq += norm * norm;
	}
	if (n < 2 || sum <= 0) {
		return INFINITY;
	}
	float mean = sum / n;
	return 100.0f * sqrtf(fmaxf(sum_sq / n - mean * mean, 0.0f)) / mean;
}

static void manual_finish(uint16_t op, struct led_token feedback, uint8_t phase, uint8_t reason)
{
	sensor_calibration_samples_end();
	magneto_reset();
	set_status(SYS_STATUS_CALIBRATION_RUNNING, false);
	if (reason != CAL_REASON_NONE) {
		sensor_calibration_result(feedback, LED_FAILED);
		cal_event_end(op, CAL_OUTCOME_FAILED, phase, reason);
	}
	tracker_events_notify();
}

static void manual_cancelled(uint16_t op, struct led_token feedback)
{
	sensor_calibration_samples_end();
	magneto_reset();
	set_status(SYS_STATUS_CALIBRATION_RUNNING, false);
	cal_event_end(op, CAL_OUTCOME_CANCELLED, CAL_PHASE_APPLY_PENDING, CAL_REASON_RESET);
	sensor_calibration_result(feedback, LED_CANCELLED);
	tracker_events_notify();
}

int sensor_calibrate_mag(void)
{
	const uint16_t op = sensor_calibration_current_operation();
	const struct led_token feedback = sensor_calibration_current_feedback();
	const uint32_t generation = sensor_calibration_current_generation();
	if (!sensor_calibration_generation_valid(generation)) {
		manual_cancelled(op, feedback);
		return -ECANCELED;
	}

	if (!get_status(SYS_STATUS_CALIBRATION_RUNNING)) {
		set_status(SYS_STATUS_CALIBRATION_RUNNING, true);
	}

	float m[3];
	float m_inv[4][3];
	if (sensor_wait_mag(m, K_MSEC(1000))) {
		manual_finish(op, feedback, CAL_PHASE_COLLECT, CAL_REASON_SAMPLE_TIMEOUT);
		return -1; // Timeout
	}
	sensor_sample_mag_magneto_sample(m, m_inv); // 400us
	uint8_t coverage = (uint8_t)(fmaxf(0.0f, fminf(magneto_min_dir_range() / 2.0f, 1.0f)) * 10.0f) * 10;
	if (coverage > mag_cal_coverage) {
		mag_cal_coverage = coverage;
		cal_event_step(op, CAL_PHASE_COVERAGE, coverage);
		tracker_events_notify();
	}

	// Periodic status log every 1 second
	int64_t now = k_uptime_get();
	if (now - mag_cal_last_status_log >= 1000) {
		mag_cal_last_status_log = now;
		LOG_INF("Mag cal: %d samples collected", (int)sample_count);
	}

	if (magneto_progress != 0b11111111) {
		return 1; // Still collecting - signal caller to use short sleep
	}

	LOG_INF("Calibrating magnetometer hard/soft iron offset");
	cal_event_step(op, CAL_PHASE_FIT, 0);
	sensor_calibration_stage(feedback, LED_PROCESSING);
	tracker_events_notify();

#if DEBUG
	printk("ata:\n");
	for (int i = 0; i < 10; i++) {
		for (int j = 0; j < 10; j++) {
			printk("%7.2f, ", (double)mag_cal_workspace.ata[i * 10 + j]);
		}
		printk("\n");
		k_msleep(3);
	}
	printk("norm_sum: %.2f, sample_count: %.0f\n", norm_sum, sample_count);
#endif
	wait_for_threads();
	/* Generic Magneto uses mean raw norm as its fitted target. Normalize
	 * only the magnetic correction matrix, leaving hard-iron bias intact. */
	const float scale = (float)(.5 * sample_count / norm_sum);
	for (unsigned i = 1; i < 4; i++) {
		for (unsigned j = 0; j < 3; j++) {
			m_inv[i][j] *= scale;
		}
	}
#if CONFIG_SENSOR_MAG_CAL_SPHERE
	{
		/* Keep the ellipsoid's scale, replace offset and shape. */
		float center[3];
		float diag = (m_inv[1][0] + m_inv[2][1] + m_inv[3][2]) / 3.0f;
		if (sphere_solve(center) && isfinite(diag) && diag > 0) {
			LOG_INF("Mag cal: sphere fit offset %.4f %.4f %.4f (ellipsoid %.4f %.4f %.4f)", (double)center[0],
				(double)center[1], (double)center[2], (double)m_inv[0][0], (double)m_inv[0][1],
				(double)m_inv[0][2]);
			memcpy(m_inv[0], center, sizeof(center));
			for (unsigned i = 1; i < 4; i++) {
				for (unsigned j = 0; j < 3; j++) {
					m_inv[i][j] = (i - 1 == j) ? diag : 0.0f;
				}
			}
		} else {
			LOG_WRN("Mag cal: sphere fit failed, keeping ellipsoid");
		}
	}
#endif
	float norm_cv = mag_cal_norm_cv(m_inv); /* before magneto_reset() clears the reservoir */
	LOG_INF("Mag cal quality: field strength CV %.2f%% over %u samples", (double)norm_cv,
		(unsigned)MIN(mag_cal_check_seen, MAG_CAL_CHECK_SAMPLES));
	if (!(norm_cv <= MAG_CAL_MAX_NORM_CV_PCT)) {
		LOG_WRN("Mag cal rejected: field not uniform (CV %.2f%% > %.1f%%). Calibrate away from metal, "
			"cables and magnets.", (double)norm_cv, (double)MAG_CAL_MAX_NORM_CV_PCT);
		manual_finish(op, feedback, CAL_PHASE_FIT, CAL_REASON_INVALID_MODEL);
		return -1;
	}
	magneto_reset();

	LOG_INF("Magnetometer matrix:");
	for (int i = 0; i < 3; i++) {
		LOG_INF(
			"%.5f %.5f %.5f %.5f",
			(double)m_inv[0][i],
			(double)m_inv[1][i],
			(double)m_inv[2][i],
			(double)m_inv[3][i]
		);
	}
	sys_warm_transaction_begin();
	if (!sensor_calibration_generation_valid(generation)) {
		sys_warm_transaction_end(false);
		manual_cancelled(op, feedback);
		return -ECANCELED;
	}
	if (sensor_calibration_validate_mag(m_inv, false)) {
		manual_finish(op, feedback, CAL_PHASE_FIT, CAL_REASON_INVALID_MODEL);
		sys_warm_transaction_end(false);
		return -1;
	}
	LOG_INF("Applying calibration");
	cal_event_step(op, CAL_PHASE_APPLY_PENDING, 0);
	tracker_events_notify();
	sensor_calibration_online_mag_retained_clear();
	magneto_online_replace_BAinv_and_reset(m_inv, op, feedback);
	sensor_fusion_reset_mag_ref();
	sensor_mag_ref_reset(); // Recompute magRef from new calibration
							// fusion invalidation not necessary
	int storage_err = sys_write(MAIN_MAG_BIAS_ID, &retained->magBAinv, m_inv, sizeof(retained->magBAinv));
	magneto_online_feedback_storage(feedback, storage_err);
	if (storage_err) {
		cal_event_step(op, CAL_PHASE_STORAGE, CAL_REASON_STORAGE_ERROR);
		tracker_events_notify();
	}
	sys_warm_transaction_end(false);

	LOG_INF("Finished calibration");
	manual_finish(op, feedback, CAL_PHASE_APPLY_PENDING, CAL_REASON_NONE);
	sensor_refresh_sensor_ids(); // Refresh reported mag status after calibration
	return 0;
}
#endif

void magneto_reset(void)
{
#if CONFIG_SENSOR_USE_MAGNETOMETER
	magneto_progress = 0;
	mag_cal_check_seen = 0;
#if CONFIG_SENSOR_MAG_CAL_SPHERE
	memset(sphere_ata, 0, sizeof(sphere_ata));
	memset(sphere_atb, 0, sizeof(sphere_atb));
	memset(outlier_ref, 0, sizeof(outlier_ref));
	outlier_ref_count = 0;
#endif
	mag_cal_rejected = 0;
	mag_cal_last_status_log = 0;
	mag_cal_coverage = 0;
#endif
	memset(mag_cal_workspace.ata, 0, sizeof(mag_cal_workspace.ata));
	norm_sum = 0;
	sample_count = 0;
#if CONFIG_SENSOR_USE_MAGNETOMETER
	for (int i = 0; i < 3; i++) {
		dir_min[i] = 2.0f;  // start high
		dir_max[i] = -2.0f; // start low
	}
	magneto_center_reset(&manual_center_estimator);
	memset(manual_last_dir, 0, sizeof(manual_last_dir));
	memset(manual_last_accel_dir, 0, sizeof(manual_last_accel_dir));
#endif
}

#if CONFIG_SENSOR_USE_MAGNETOMETER
/**
 * Update direction range tracking (min/max per axis of normalized direction).
 * Used only by manual calibration to ensure sufficient multi-axis rotation.
 */
static void magneto_update_dir_range(const float v[3])
{
	float d[3];
	if (!magneto_normalize_direction(v, d)) {
		return;
	}
	for (int i = 0; i < 3; i++) {
		if (d[i] < dir_min[i]) {
			dir_min[i] = d[i];
		}
		if (d[i] > dir_max[i]) {
			dir_max[i] = d[i];
		}
	}
}

/**
 * Get minimum direction range across all three axes.
 * Range = max - min of normalized direction per axis.
 * Higher = more diverse coverage.
 */
static float magneto_min_dir_range(void)
{
	float min_range = 2.0f;
	for (int i = 0; i < 3; i++) {
		float range = dir_max[i] - dir_min[i];
		if (range < min_range) {
			min_range = range;
		}
	}
	return min_range;
}
#endif

#if CONFIG_SENSOR_USE_ACCEL_CALIBRATION
// Collect 18 distinct orientations; no fixed face/edge template is enforced.
#define CALIB_TARGET_SAMPLES 18
// Orientation difference threshold (cosine value).
// cos(25 degrees) ≈ 0.90. If dot product > 0.90, the angle between two directions is less than 25 degrees, considered
// duplicate.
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

int sensor_calibration_collect_accel_poses(float a_inv[][3], int *captured_count_out)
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
				// Calculate current vector magnitude
#if CONFIG_CMSIS_DSP
				float norm_sq;
				arm_dot_prod_f32(pose_reference, pose_reference, 3, &norm_sq);
				float norm;
				arm_sqrt_f32(norm_sq, &norm);
#else
				float norm = sqrtf(pose_reference[0] * pose_reference[0] +
					pose_reference[1] * pose_reference[1] + pose_reference[2] * pose_reference[2]);
#endif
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

					// If dot product is close to 1, the directions are almost the same,
					// or a slight wobble of a previous direction
					if (dot > MIN_ORIENTATION_DIFF_COS) {
						is_duplicate = true;
						break;
					}
				}

				if (!is_duplicate) {
					// This is a new valid pose! Break the wait loop and start capturing data
					// Save this direction vector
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

		/* Only the calibration worker collects poses. Keep rollback storage
		 * off its stack while preserving accepted-sample addition order. */
		static struct {
			double ata[100];
			double norm_sum;
			double sample_count;
		} committed;
		memcpy(committed.ata, mag_cal_workspace.ata, sizeof(committed.ata));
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
			memcpy(mag_cal_workspace.ata, committed.ata, sizeof(committed.ata));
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
#endif

#if CONFIG_SENSOR_USE_MAGNETOMETER
// Collect magnetometer sample for manual calibration.
// Accumulates into ATA and periodically runs trial calibration for quality check.
static void sensor_sample_mag_magneto_sample(const float m[3], float m_inv[4][3])
{
	// Manual collection accepts magnetic or trustworthy gravity direction changes.
	//
	// Gate accelerometer by magnitude as well: skip the direction check
	// entirely when the device is under strong linear acceleration, falling
	// back to mag-only for that sample.
	float accel_snapshot[3];
	bool have_accel = sensor_peek_accel(accel_snapshot);
	float accel_mag_sq = have_accel ? accel_snapshot[0] * accel_snapshot[0] + accel_snapshot[1] * accel_snapshot[1]
										  + accel_snapshot[2] * accel_snapshot[2]
									: 0.0f;
	bool accel_trustworthy = (accel_mag_sq >= MAG_CAL_ACCEL_MAG_MIN_SQ && accel_mag_sq <= MAG_CAL_ACCEL_MAG_MAX_SQ);

	float raw_mag[3] = {m[0], m[1], m[2]};
	float cur_mag_dir[3];
	if (magneto_norm_sq(raw_mag) < 1e-8f) {
		return;
	}
	if (mag_cal_outlier(raw_mag)) {
		mag_cal_rejected++; /* before any estimator sees it */
		return;
	}
	magneto_center_update(&manual_center_estimator, raw_mag);
	if (!magneto_centered_direction(&manual_center_estimator, raw_mag, cur_mag_dir)) {
		return;
	}

	// Normalize accelerometer (if trustworthy)
	float cur_accel_dir[3] = {0};
	if (accel_trustworthy) {
		float accel_inv = 1.0f / sqrtf(accel_mag_sq);
		cur_accel_dir[0] = accel_snapshot[0] * accel_inv;
		cur_accel_dir[1] = accel_snapshot[1] * accel_inv;
		cur_accel_dir[2] = accel_snapshot[2] * accel_inv;
	}

	if (sample_count > 0) {
		float min_change = magneto_online_min_dir_change_threshold();

		// Mag direction change
		float mag_dot = cur_mag_dir[0] * manual_last_dir[0] + cur_mag_dir[1] * manual_last_dir[1]
					  + cur_mag_dir[2] * manual_last_dir[2];
		bool mag_changed = (1.0f - mag_dot >= min_change);

		// Accel direction change (only if accel is trustworthy)
		bool accel_changed = false;
		if (accel_trustworthy) {
			float accel_dot = cur_accel_dir[0] * manual_last_accel_dir[0] + cur_accel_dir[1] * manual_last_accel_dir[1]
							+ cur_accel_dir[2] * manual_last_accel_dir[2];
			accel_changed = (1.0f - accel_dot >= min_change);
		}

		// Accept only if at least one direction source shows movement
		if (!mag_changed && !accel_changed) {
			return; // redundant sample
		}
	}

	// Update last accepted directions
	manual_last_dir[0] = cur_mag_dir[0];
	manual_last_dir[1] = cur_mag_dir[1];
	manual_last_dir[2] = cur_mag_dir[2];
	if (accel_trustworthy) {
		manual_last_accel_dir[0] = cur_accel_dir[0];
		manual_last_accel_dir[1] = cur_accel_dir[1];
		manual_last_accel_dir[2] = cur_accel_dir[2];
	}

	// Accept sample - add to Magneto accumulator
	magneto_sample(m[0], m[1], m[2], mag_cal_workspace.ata, &norm_sum, &sample_count); // 400us
	mag_cal_check_add(m);
#if CONFIG_SENSOR_MAG_CAL_SPHERE
	sphere_add(m);
#endif
	float coverage_mag[3];
	magneto_coverage_sample(&manual_center_estimator, raw_mag, coverage_mag);
	magneto_update_dir_range(coverage_mag);

	// Attempt trial calibration every MAG_CAL_TRIAL_INTERVAL samples
	if (sample_count >= MAG_CAL_MIN_SAMPLES && (int)sample_count % MAG_CAL_TRIAL_INTERVAL < 1) {
		float min_range = magneto_min_dir_range();
		float raw_range = magneto_center_min_range(&manual_center_estimator);
		LOG_INF(
			"Mag cal check: %d samples (%u disturbed ignored), min_range=%.2f (need %.2f), raw_range=%.3f (need %.3f)",
			(int)sample_count,
			mag_cal_rejected,
			(double)min_range,
			(double)MAG_CAL_MIN_DIR_RANGE,
			(double)raw_range,
			(double)MAG_CAL_MIN_RAW_AXIS_RANGE
		);

		// Require minimum directional coverage before attempting calibration
		if (min_range < MAG_CAL_MIN_DIR_RANGE || raw_range < MAG_CAL_MIN_RAW_AXIS_RANGE) {
			LOG_INF("Mag cal: need more rotation, keep turning");
			return;
		}

		if (magneto_quality_check(mag_cal_workspace.ata, norm_sum, sample_count, m_inv)) {
			magneto_progress |= 0b01111111;
			LOG_INF("Mag cal ready: %d samples, min_range=%.2f", (int)sample_count, (double)min_range);
			struct led_token feedback = sensor_calibration_current_feedback();
			sensor_calibration_result(feedback, LED_STAGE_ACK);
			sensor_calibration_stage(feedback, LED_PROCESSING);
		} else {
			LOG_INF("Mag cal: not ready yet, keep rotating (%d samples)", (int)sample_count);
		}
	}
}
#endif
