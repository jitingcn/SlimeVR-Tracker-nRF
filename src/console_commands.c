#include "console_internal.h"

#if SLIMENRF_CONSOLE_ENABLED

#include "connection/relay.h"
#include "globals.h"
#include "system/system.h"
#include "system/battery_tracker.h"
#include "system/test_mode.h"
#include "system/wom_timeout.h"
#include "sensor/sensor.h"
#include "sensor/calibration/calibration.h"
#if CONFIG_SENSOR_USE_MAGNETOMETER
#include "sensor/calibration/online_mag.h"
#endif
#include "system/led.h"
#if CONFIG_LED_DEBUG
#include "system/led_debug.h"
#endif
#if CONFIG_VQF_BENCH
#include "sensor/fusion/vqf/vqf.h"
#include "sensor/diagnostics.h"
#endif
#include "connection/esb.h"
#include "connection/connection.h"
#include "connection/channel_control.h"
#include "connection/tdma.h"
#if defined(CONFIG_TDMA_DIAGNOSTICS)
#include "connection/radio_capture.h"
#endif
#include "build_defines.h"
#include "parse_args.h"
#include "zephyr/sys/printk.h"
#if CONFIG_SENSOR_USE_TCAL
#include "sensor/calibration/tcal_runtime.h"
#endif
#if CONFIG_THREAD_ANALYZER
#include <zephyr/debug/thread_analyzer.h>
#endif
#if CONFIG_CUSTOMER_INFO
#include "system/customer_info.h"
#endif
#if CONFIG_SENSOR_TCAL_HEATED
#include "sensor/calibration/tcal_heated.h"
#include "util.h"
#endif

#include <zephyr/kernel.h>

#include <string.h>
#include <ctype.h>
#include <math.h>
#include <stdlib.h>
#include <errno.h>
#include <limits.h>

#if CONFIG_SENSOR_USE_TCAL
static uint32_t console_command_input_generation;
#endif
#if CONFIG_LED_DEBUG
static uint32_t console_command_led_session;
#endif

#if CONFIG_SENSOR_USE_SENS_CALIBRATION
#define SENS_CAL_DEFAULT_REVOLUTIONS CONFIG_SENSOR_SENS_REV
#define SENS_CAL_MAX_REVOLUTIONS     100
#endif

#define CONSOLE_BUTTON_EXISTS DT_NODE_HAS_PROP(DT_ALIAS(sw0), gpios)

static const char *meows[] = {
	"Mew", "Meww", "Meow", "Meow meow", "Mrrrp", "Mrrf", "Mreow", "Mrrrow", "Mrrr", "Purr",
	"mew", "meww", "meow", "meow meow", "mrrrp", "mrrf", "mreow", "mrrrow", "mrrr", "purr",
};

static const char *meow_punctuations[] = {".", "?", "!", "-", "~", ""};

static const char *meow_suffixes[]
	= {" :3", " :3c", " ;3", " ;3c", " x3", " x3c", " X3", " X3c", " >:3", " >:3c", " >;3", " >;3c", ""};

static void print_board(void)
{
#if USB_CONSOLE_IS_CDC
	printk(CONFIG_SLIMEVR_USB_DEVICE_MANUFACTURER " " CONFIG_SLIMEVR_USB_DEVICE_PRODUCT "\n");
#endif
	printk(FW_STRING);
	printk("Repo: %s | Branch: %s\n\nBoard: " CONFIG_BOARD "\nSOC: " CONFIG_SOC "\nTarget: " CONFIG_BOARD_TARGET "\n",
	       FW_GIT_REPO_URL, FW_GIT_BRANCH);
	sys_print_bootloader();
}

static void print_sens_calibration_info(void)
{
#if CONFIG_SENSOR_USE_SENS_CALIBRATION
	// Display Gyro sensitivity
	float scale_x = retained->gyroSensScale[0];
	float scale_y = retained->gyroSensScale[1];
	float scale_z = retained->gyroSensScale[2];

	// Calculate the approximate input degrees difference based on the stored scale factor
	// degrees = (1.0 - (1.0 / scale)) * 360.0 * number of revolutions
	float deg_x = (1.0f - (1.0f / scale_x)) * (360.0f * CONFIG_SENSOR_SENS_REV);
	float deg_y = (1.0f - (1.0f / scale_y)) * (360.0f * CONFIG_SENSOR_SENS_REV);
	float deg_z = (1.0f - (1.0f / scale_z)) * (360.0f * CONFIG_SENSOR_SENS_REV);

	printk(
		"Gyro sens diff (%u rev): %.3f %.3f %.3f\nGyro sens scale: %.5f %.5f %.5f\n",
		(int)CONFIG_SENSOR_SENS_REV,
		(double)deg_x,
		(double)deg_y,
		(double)deg_z,
		(double)scale_x,
		(double)scale_y,
		(double)scale_z
	);
#endif
}

static void print_sensor_identity(void)
{
	printk("IMU: %s\n", (retained->imu_addr & 0x7F) != 0x7F ? sensor_get_sensor_imu_name() : "Not searching");
	if (retained->imu_reg != 0xFF) {
		printk("Interface: %s\n", (retained->imu_reg & 0x80) ? "SPI" : "I2C");
	}
	printk("Address: 0x%02X%02X\n", retained->imu_addr, retained->imu_reg);

#if CONFIG_SENSOR_USE_MAGNETOMETER
	printk(
		"\nMagnetometer: %s (%s)\n",
		(retained->mag_addr & 0x7F) != 0x7F ? sensor_get_sensor_mag_name() : "Not searching",
		sensor_get_mag_enabled() ? "enabled" : "disabled"
	);
	if (retained->mag_reg != 0xFF) {
		const char *mag_interface;
		if (retained->mag_addr & 0x80) {
			// External magnetometer (via IMU I2CM or passthrough)
			if (retained->imu_reg & 0x80) {
				mag_interface = "EXT (SPI IMU I2CM)";
			} else {
				mag_interface = "I2C (passthrough)";
			}
		} else {
			mag_interface = (retained->mag_reg & 0x80) ? "SPI" : "I2C";
		}
		printk("Interface: %s\n", mag_interface);
	}
	printk("Address: 0x%02X%02X\n", retained->mag_addr, retained->mag_reg);
#else
	printk("\nMagnetometer: unavailable in this firmware\n");
#endif
}

static void print_odr_summary_line(void)
{
	float gyro_hz = sensor_get_gyro_odr();
	float accel_hz = sensor_get_accel_odr();
	float mag_hz = sensor_get_mag_odr();
	float fusion_hz = sensor_get_fusion_rate();

	if (mag_hz > 0.0f) {
		printk(
			"\nODR: gyro %.1fHz / accel %.1fHz / mag %.1fHz | fusion %.1fHz\n",
			(double)gyro_hz,
			(double)accel_hz,
			(double)mag_hz,
			(double)fusion_hz
		);
	} else {
		printk(
			"\nODR: gyro %.1fHz / accel %.1fHz / mag n/a | fusion %.1fHz\n",
			(double)gyro_hz,
			(double)accel_hz,
			(double)fusion_hz
		);
	}
}

#if CONFIG_SENSOR_USE_MAGNETOMETER
static void print_mag_calibration_status(void)
{
	struct online_mag_diagnostics status;
	sensor_calibration_online_mag_diagnostics(&status);
	printk(
		"Online mag debug: %s (runtime)\nCalibration: %s (norm_cv=%.3f)\n",
		sensor_calibration_get_online_mag_debug() ? "on" : "off",
		status.trial ? "trial" : (status.has_model ? "active" : "none"),
		(double)sensor_calibration_get_mag_quality()
	);
	if (!sensor_calibration_get_online_mag_enabled()) {
		printk("Online: disabled\n");
		return;
	}
	float dir_bias;
	int samples = sensor_calibration_online_mag_status(&dir_bias);
	static const char *const phases[] = {
		[TRAINING] = "collecting",
		[FREEZE_REQUESTED] = "freeze-req",
		[FROZEN] = "fitting",
		[VALIDATION_READY] = "val-ready",
		[VALIDATING] = "validating",
		[PROBATION] = "probation",
		[CONFIRMATION_READY] = "confirm-ready",
	};
	static const char *const outcomes[] = {
		[ONLINE_MAG_NONE] = "pending",
		[ONLINE_MAG_UNCHANGED] = "unchanged",
		[ONLINE_MAG_ENVIRONMENT] = "env-ref",
		[ONLINE_MAG_UPDATED] = "updated",
		[ONLINE_MAG_REJECTED] = "rejected",
	};
	static const char *const rejections[] = {
		[ONLINE_MAG_REJECT_NONE] = "none",
		[ONLINE_MAG_REJECT_FIT] = "fit",
		[ONLINE_MAG_REJECT_RADIAL] = "radial",
		[ONLINE_MAG_REJECT_DIP] = "dip",
		[ONLINE_MAG_REJECT_COVERAGE] = "coverage",
		[ONLINE_MAG_REJECT_TIMEOUT] = "timeout",
		[ONLINE_MAG_REJECT_CANCELLED] = "cancelled",
		[ONLINE_MAG_REJECT_MATRIX] = "matrix",
		[ONLINE_MAG_REJECT_SAMPLE] = "sample",
		[ONLINE_MAG_REJECT_OVERFLOW] = "overflow",
		[ONLINE_MAG_REJECT_NO_BENEFIT] = "no-benefit",
	};
	printk(
		"Online: enabled, %d samples, dir_bias=%.2f\n"
		"  Phase: %s; result: %s; reject: %s; err=%d; gate: %s\n",
		samples,
		(double)dir_bias,
		status.phase < ARRAY_SIZE(phases) ? phases[status.phase] : "unknown",
		status.outcome < ARRAY_SIZE(outcomes) ? outcomes[status.outcome] : "unknown",
		status.rejection < ARRAY_SIZE(rejections) ? rejections[status.rejection] : "unknown",
		status.fit_errno,
		status.last_gate < ARRAY_SIZE(rejections) ? rejections[status.last_gate] : "unknown"
	);
	if (status.score_valid) {
		printk(
			"  Ev (%s, %u ms): rad=%u/%uc grav=%u/%uc rms=%.4f->%.4f\n"
			"  Poles: r=0x%02x g=0x%02x worst=%.4f max=%.4f\n"
			"  Dip: %.2f->%.2f d=%.2f deg\n",
			status.score_phase < ARRAY_SIZE(phases) ? phases[status.score_phase] : "unknown",
			(unsigned)status.phase_age_ms,
			status.radial_count,
			status.radial_cells,
			status.dip_count,
			status.dip_cells,
			(double)status.old_rms,
			(double)status.new_rms,
			status.radial_poles,
			status.dip_poles,
			(double)status.worst_cell_rms,
			(double)status.max_radial_error,
			(double)(status.old_dip_sd * 57.2957795f),
			(double)(status.new_dip_sd * 57.2957795f),
			(double)(status.dip_delta * 57.2957795f)
		);
	} else {
		printk(
			"  Ev: no holdout; age=%u ms err=%.4f\n",
			(unsigned)status.phase_age_ms,
			(double)status.max_radial_error
		);
	}
}

static void print_mag_matrix(void)
{
	for (int i = 0; i < 3; i++) {
		printk(
			"%.5f %.5f %.5f %.5f\n",
			(double)retained->magBAinv[0][i],
			(double)retained->magBAinv[1][i],
			(double)retained->magBAinv[2][i],
			(double)retained->magBAinv[3][i]
		);
	}
}
#endif

static void print_sensor_summary(void)
{
	sensor_imu_calibration_t calibration;
	sensor_calibration_snapshot(&calibration);
	print_sensor_identity();
	print_odr_summary_line();

	printk(
		"Gyroscope bias: %.5f %.5f %.5f\n",
		(double)calibration.gyro_bias[0],
		(double)calibration.gyro_bias[1],
		(double)calibration.gyro_bias[2]
	);
#if CONFIG_SENSOR_USE_TCAL
	float current_gyro_offset[3];
	sensor_calibration_get_last_gyro_offset(current_gyro_offset);
	printk(
		"T-Cal: %s apply=%s pts=%u\nT-Cal bias: %.5f %.5f %.5f @ %.2f C\n",
		sensor_tcal_get_enabled() ? "on" : "off",
		sensor_tcal_get_apply_mode_name(),
		retained->tempCalState.count,
		(double)current_gyro_offset[0],
		(double)current_gyro_offset[1],
		(double)current_gyro_offset[2],
		(double)sensor_get_current_imu_temperature()
	);
#endif
	print_sens_calibration_info();
	printk("\nFusion: %s\n", sensor_get_sensor_fusion_name());
}

static void print_sensor_detail(void)
{
	sensor_imu_calibration_t calibration;
	sensor_calibration_snapshot(&calibration);
	printk("=== Sensor detail ===\n");
#if CONFIG_SENSOR_USE_MAGNETOMETER
	printk(
		"IMU: %s | Mag: %s (%s)\n",
		(retained->imu_addr & 0x7F) != 0x7F ? sensor_get_sensor_imu_name() : "Not searching",
		(retained->mag_addr & 0x7F) != 0x7F ? sensor_get_sensor_mag_name() : "Not searching",
		sensor_get_mag_enabled() ? "enabled" : "disabled"
	);
#else
	printk("IMU: %s | Mag: unavailable in this firmware\n",
		(retained->imu_addr & 0x7F) != 0x7F ? sensor_get_sensor_imu_name() : "Not searching");
#endif

	float mag_hz = sensor_get_mag_odr();
	float mag_feed_hz = sensor_get_mag_feed_hz();
	float work_time_ms = sensor_get_processing_work_time_ms();
	printk(
		"\nRates: gyro %.2f Hz | accel %.2f Hz | fusion %.2f Hz\n",
		(double)sensor_get_gyro_odr(),
		(double)sensor_get_accel_odr(),
		(double)sensor_get_fusion_rate()
	);
	if (mag_hz > 0.0f) {
		printk("Mag ODR: %.2f Hz", (double)mag_hz);
		if (mag_feed_hz > 0.0f) {
			printk(" (feed ~%.1f Hz)", (double)mag_feed_hz);
		} else if (sensor_get_mag_enabled()) {
			printk(" (measuring)");
		}
		printk("\n");
	} else {
		printk("Mag ODR: n/a\n");
	}
#if CONFIG_SENSOR_GYRO_OVERSAMPLING > 1 || CONFIG_SENSOR_ACCEL_OVERSAMPLING > 1
	printk("Oversample: gyro %dx, accel %dx\n", CONFIG_SENSOR_GYRO_OVERSAMPLING, CONFIG_SENSOR_ACCEL_OVERSAMPLING);
#endif
	if (work_time_ms > 0.0f) {
		printk("Work: ~%.1f ms/loop\n", (double)work_time_ms);
	}
	printk(
		"Test mode: %s (target=%u, eff=%u TPS)\n",
		test_mode_get() ? "on" : "off",
		test_mode_get_target_tps(),
		test_mode_effective_tps()
	);

#if CONFIG_SENSOR_USE_ACCEL_CALIBRATION
	printk("\nAccel matrix:\n");
	for (int i = 0; i < 3; i++) {
		printk(
			"%.5f %.5f %.5f %.5f\n",
			(double)calibration.accel_matrix[0][i],
			(double)calibration.accel_matrix[1][i],
			(double)calibration.accel_matrix[2][i],
			(double)calibration.accel_matrix[3][i]
		);
	}
	printk(
		"Accel off: [%.5f, %.5f, %.5f] scale: [%.5f, %.5f, %.5f]\n",
		(double)calibration.accel_matrix[0][0],
		(double)calibration.accel_matrix[0][1],
		(double)calibration.accel_matrix[0][2],
		(double)calibration.accel_matrix[1][0],
		(double)calibration.accel_matrix[2][1],
		(double)calibration.accel_matrix[3][2]
	);
#endif
#if CONFIG_SENSOR_USE_MAGNETOMETER
	printk("Mag matrix (stored):\n");
	print_mag_matrix();
	print_mag_calibration_status();
#endif
}

static void print_connection(void)
{
	bool paired = retained->paired_addr[0];
	printk(paired ? "Tracker ID: %u\n" : "\nTracker ID: None\n", retained->paired_addr[1]);
	uint64_t device_address = (uint64_t)NRF_FICR->DEVICEADDR[0] |
		((uint64_t)NRF_FICR->DEVICEADDR[1] << 32);
	printk("Device address: %012llX\n", device_address & 0xFFFFFFFFFFFF);
	uint64_t receiver_address;
	memcpy(&receiver_address, retained->paired_addr, sizeof(receiver_address));
	printk(
		paired ? "Receiver address: %012llX\n" : "Receiver address: None\n",
		(receiver_address >> 16) & 0xFFFFFFFFFFFF
	);

	// Display RF channel info (stored value is encoded)
	uint8_t rf_ch = esb_rf_channel_decode(retained->rf_channel);
	if (rf_ch != ESB_RF_CHANNEL_DEFAULT) {
		printk("RF Channel: %u (custom)\n", rf_ch);
	} else {
		printk("RF Channel: %u (default)\n", CONFIG_RADIO_RF_CHANNEL);
	}
}

static void print_battery(void)
{
	int battery_mV = sys_get_valid_battery_mV();
	int16_t calibrated_pptt = sys_get_calibrated_battery_pptt(sys_get_valid_battery_pptt());
	uint64_t unplugged_time = sys_get_last_unplugged_time();
	uint64_t remaining = sys_get_battery_remaining_time_estimate();
	uint64_t runtime = sys_get_battery_runtime_estimate();
	if (battery_mV > 0 && calibrated_pptt >= 0) {
		unplugged_time = k_ticks_to_us_floor64(k_uptime_ticks() - unplugged_time);
		uint32_t hours = unplugged_time / 3600000000;
		unplugged_time %= 3600000000;
		uint8_t minutes = unplugged_time / 60000000;
		unsigned pct = ((unsigned)calibrated_pptt + 50u) / 100u;
		if (hours > 0 || minutes > 0) {
			printk("Battery: %u%% (Read %uh %umin ago)\n", pct, hours, minutes);
		} else {
			printk("Battery: %u%%\n", pct);
		}
	} else if (battery_mV > 0) {
		printk("Battery: %d mV (charge level not available)\n", battery_mV);
	} else {
		printk("Battery: Waiting for valid unplugged reading\n");
	}
	if (remaining > 0) {
		remaining = k_ticks_to_us_floor64(remaining);
		uint32_t hours = remaining / 3600000000;
		remaining %= 3600000000;
		uint8_t minutes = remaining / 60000000;
		printk("Remaining runtime: %uh %umin\n", hours, minutes);
	} else {
		printk("Remaining runtime: Not available\n");
	}
	if (runtime > 0) {
		runtime = k_ticks_to_us_floor64(runtime);
		uint32_t hours = runtime / 3600000000;
		runtime %= 3600000000;
		uint8_t minutes = runtime / 60000000;
		printk("Fully charged runtime: %uh %umin\n", hours, minutes);
	} else {
		printk("Fully charged runtime: Not available\n");
	}
}

static void print_info(void)
{
	print_board();
#if CONFIG_CUSTOMER_INFO
	printk("\n");
	customer_info_report(CUSTOMER_INFO_REPORT_CONSOLE_SUMMARY);
#endif
	printk("\n");
	print_sensor_summary();
	printk("\n");
	print_connection();
	printk("\n");
	print_battery();
}

static void print_uptime(const uint64_t ticks, const char *name)
{
	uint64_t uptime = k_ticks_to_us_floor64(ticks);

	uint32_t hours = uptime / 3600000000;
	uptime %= 3600000000;
	uint8_t minutes = uptime / 60000000;
	uptime %= 60000000;
	uint8_t seconds = uptime / 1000000;
	uptime %= 1000000;
	uint16_t milliseconds = uptime / 1000;
	uint16_t microseconds = uptime % 1000;

	printk("%s: %02u:%02u:%02u.%03u,%03u\n", name, hours, minutes, seconds, milliseconds, microseconds);
}

static void print_battery_tracker(void)
{
	int adc_mV = sys_get_battery_mV();
	printk("ADC: %d mV\n", adc_mV);

	int battery_mV = sys_get_valid_battery_mV();
	int16_t pptt = sys_get_valid_battery_pptt();
	int16_t calibrated_pptt = sys_get_calibrated_battery_pptt(pptt);
	uint64_t unplugged_time = sys_get_last_unplugged_time();
	if (battery_mV > 0 && calibrated_pptt >= 0) {
		unsigned raw_mag = (unsigned)(pptt < 0 ? -pptt : pptt);
		printk(
			"\nBattery: %u.%02u%% (Raw %s%u.%02u%%, %d mV)\n",
			(unsigned)calibrated_pptt / 100u,
			(unsigned)calibrated_pptt % 100u,
			pptt < 0 ? "-" : "",
			raw_mag / 100u,
			raw_mag % 100u,
			battery_mV
		);
	} else if (battery_mV > 0) {
		printk("\nBattery: %d mV (charge level not available)\n", battery_mV);
	} else {
		printk("\nBattery: Waiting for valid unplugged reading\n");
	}
	if (unplugged_time > 0) {
		print_uptime(k_uptime_ticks() - unplugged_time, "Last updated");
	} else {
		printk("Last updated: Never\n");
	}

	uint64_t runtime = sys_get_battery_runtime_estimate();
	uint64_t runtime_min = sys_get_battery_runtime_min_estimate();
	uint64_t runtime_max = sys_get_battery_runtime_max_estimate();
	uint64_t remaining = sys_get_battery_remaining_time_estimate();
	if (remaining > 0) {
		print_uptime(remaining, "\nRemaining runtime");
	} else {
		printk("Remaining runtime: Not available\n");
	}
	if (runtime > 0) {
		print_uptime(runtime, "Fully charged runtime");
	} else {
		printk("Fully charged runtime: Not available\n");
	}
	if (runtime_min > 0) {
		print_uptime(runtime_min, "Minimum runtime");
	} else {
		printk("Minimum runtime: Not available\n");
	}
	if (runtime_max > 0) {
		print_uptime(runtime_max, "Maximum runtime");
	} else {
		printk("Maximum runtime: Not available\n");
	}

	int16_t last_min = sys_get_last_cycle_min_pptt();
	int16_t last_max = sys_get_last_cycle_max_pptt();
	int16_t last_calibrated_min = sys_get_calibrated_battery_pptt(last_min);
	int16_t last_calibrated_max = sys_get_calibrated_battery_pptt(last_max);
	uint64_t last_runtime = sys_get_last_cycle_runtime();
	if (last_min >= 0 && last_max >= 0 && last_runtime > 0) {
		unsigned cal_max_mag = (unsigned)(last_calibrated_max < 0 ? -last_calibrated_max : last_calibrated_max);
		unsigned cal_min_mag = (unsigned)(last_calibrated_min < 0 ? -last_calibrated_min : last_calibrated_min);
		printk(
			"\nLast discharge cycle: %s%u.%02u%% -> %s%u.%02u%% (Raw %u.%02u%% -> %u.%02u%%)\n",
			last_calibrated_max < 0 ? "-" : "",
			cal_max_mag / 100u,
			cal_max_mag % 100u,
			last_calibrated_min < 0 ? "-" : "",
			cal_min_mag / 100u,
			cal_min_mag % 100u,
			(unsigned)last_max / 100u,
			(unsigned)last_max % 100u,
			(unsigned)last_min / 100u,
			(unsigned)last_min % 100u
		);
		print_uptime(last_runtime, "Last cycle runtime");
	} else {
		printk("\nLast cycle: Not available\n");
	}

	uint8_t coverage = sys_get_battery_calibration_coverage() * 5;
	int16_t min = sys_get_calibrated_battery_range_min_pptt();
	int16_t max = sys_get_calibrated_battery_range_max_pptt();
	if (min >= 0 && max >= 0) {
		printk(
			"\nCalibration: %d%% - %d%% (%u%% coverage)\n",
			min / 100,
			max / 100,
			(unsigned)coverage
		);
	} else {
		printk("\nCalibration: None\n");
	}
	uint32_t cycles_centi = sys_get_battery_cycles() * 5u;
	printk("Cycle count: ~%u.%02u\n", cycles_centi / 100u, cycles_centi % 100u);

	// Print debug information
	sys_print_battery_tracker_debug();
}

static void print_meow(void)
{
	int64_t ticks = k_uptime_ticks();

	ticks %= ARRAY_SIZE(meows) * ARRAY_SIZE(meow_punctuations) * ARRAY_SIZE(meow_suffixes); // silly number generator
	uint8_t meow = ticks / (ARRAY_SIZE(meow_punctuations) * ARRAY_SIZE(meow_suffixes));
	ticks %= (ARRAY_SIZE(meow_punctuations) * ARRAY_SIZE(meow_suffixes));
	uint8_t punctuation = ticks / ARRAY_SIZE(meow_suffixes);
	uint8_t suffix = ticks % ARRAY_SIZE(meow_suffixes);

	printk("%s%s%s\n", meows[meow], meow_punctuations[punctuation], meow_suffixes[suffix]);
}

static void print_button_help(void)
{
	static const char button_help[] =
		"Buttons:\n"
#if CONSOLE_BUTTON_EXISTS
		" 1x: reboot\n"
#if CONFIG_USER_EXTRA_ACTIONS
		" 2x: ZRO cal | 3x: clear pair\n"
#if DFU_EXISTS
#if defined(CONFIG_BOARD_STYRIA_MINI_UF2)
		" 6x/7x: DFU\n"
#else
		" 4x/5x: DFU\n"
#endif
#if ADAFRUIT_BOOTLOADER
		" 8x/9x: BLE OTA DFU (SD)\n"
#else
		" 8x/9x: DFU\n"
#endif
#endif
#if USER_SHUTDOWN_ENABLED
		" Hold 1s: power off (5s: cancel)\n"
#else
		" Hold 1s: reboot (5s: cancel)\n"
#endif
#else
#if USER_SHUTDOWN_ENABLED
		" Hold 1s: power off (5s: clear pair)\n"
#else
		" Hold 1s: reboot (5s: clear pair)\n"
#endif
#endif
#if USB_CONSOLE_IS_CDC && DFU_EXISTS
		" Hold on USB plug: DFU\n"
#endif
#else
		" No sw0 button\n"
#endif
		;
	printk("%s", button_help);
#if CONFIG_SENSOR_TCAL_HEATED && DT_NODE_HAS_PROP(DT_ALIAS(heater_button), gpios)
	printk(" Heater hold 3s: heated T-Cal (%d C)\n", CONFIG_SENSOR_TCAL_HEATED_DEFAULT_TARGET_C);
#endif
}

static void print_help(void)
{
	static const char help_text[] =
		"\nCommands:\n"
		"Info: info | "
#if CONFIG_CUSTOMER_INFO
		"customer | "
#endif
		"sensor | uptime | battery | nvs"
#if CONFIG_THREAD_ANALYZER
		" | stack"
#endif
		"\n"
		"Sensor: scan | calibrate"
#if CONFIG_SENSOR_USE_ACCEL_CALIBRATION
		" [acc] (6-side)"
#endif
		"\n"
#if CONFIG_SENSOR_USE_MAGNETOMETER
		" mag [on|off|auto <on|off>|debug <on|off>|clear|cal]\n"
#endif
#if CONFIG_SENSOR_USE_SENS_CALIBRATION
		" sens <x,y,z|auto <x|y|z> [rev]|reset>\n"
#endif
#if CONFIG_SENSOR_USE_TCAL
		" tcal <on|off|status|clear|dump|test|remove|check|auto|boot|export|import"
#if CONFIG_SENSOR_TCAL_HEATED
		"|heat"
#endif
		">\n"
#endif
		"Link: set <addr> | pair | clear | tdma [on|off] | "
#if CONFIG_CONNECTION_RELAY
		"relay | "
#endif
		"radio <on|off> | channel <0-100> | clearchannel\n"
		"System: wom <enter|timeout [min]> | shutdown | reboot"
#if DFU_EXISTS
		" | dfu"
#if ADAFRUIT_BOOTLOADER
		" [ota]"
#endif
#endif
		"\n"
		"Other: ping [stats] | test [on|off] | debug [sec] | meow | help"
#if CONFIG_VQF_BENCH
		" | vqfbench [n]"
#endif
#if CONFIG_LED_DEBUG
		" | led"
#endif
		"\n"
		"Reset: reset <zro"
#if CONFIG_SENSOR_USE_ACCEL_CALIBRATION
		"|acc"
#endif
#if CONFIG_SENSOR_USE_SENS_CALIBRATION
		"|sens"
#endif
#if CONFIG_SENSOR_USE_TCAL
		"|tcal"
#endif
#if CONFIG_SENSOR_USE_MAGNETOMETER
		"|mag"
#endif
		"|bat|fusion|all>\n\n";
	printk("%s", help_text);
	print_button_help();
}

// --- Command Implementations ---

static bool console_feedback_enabled;

/* Parser failures terminate only the attempted request, never an owner's
 * already-running operation. Applied/accepted outcomes belong to that owner. */
static void console_reject(void)
{
	if (!console_feedback_enabled) {
		return;
	}
	led_request_event(LED_OWNER_SYSTEM, led_request_id(), led_event_id(), LED_REJECTED);
}

static bool console_require_args(size_t argc, size_t minimum, size_t maximum, const char *usage)
{
	if (argc >= minimum && argc <= maximum) {
		return true;
	}
	printk("%s", usage ? usage : "Invalid number of arguments\n");
	console_reject();
	return false;
}

static bool parse_on_off(const char *arg, bool *enabled)
{
	if (arg == NULL) {
		return false;
	}
	if (strcmp(arg, "on") == 0) {
		*enabled = true;
		return true;
	}
	if (strcmp(arg, "off") == 0) {
		*enabled = false;
		return true;
	}
	return false;
}

#if CONFIG_SENSOR_USE_SENS_CALIBRATION
static void cmd_sens_set(float x, float y, float z)
{
	const float degrees[3] = {x, y, z};
	int err = sensor_calibration_set_sensitivity(degrees);
	if (err) {
		printk("Sens update failed: %d (RAM may change)\n", err);
	} else {
		printk("Sens set: %.3f, %.3f, %.3f\n", (double)x, (double)y, (double)z);
	}
}

static void cmd_sens_reset(void)
{
	int err = sensor_calibration_reset_sensitivity();
	if (err) {
		printk("Sens reset failed: %d (RAM may change)\n", err);
	} else {
		printk("Sens reset\n");
	}
}

static void cmd_sens_auto(const char *axis_str, const char *rev_str)
{
	// Axis is a single character; the command parser has already lowercased it.
	if (axis_str == NULL || axis_str[0] == '\0' || axis_str[1] != '\0') {
		printk("Usage: sens auto <x|y|z> [rev]\n");
		console_reject();
		return;
	}

	uint8_t axis;
	switch (axis_str[0]) {
	case 'x':
		axis = 0;
		break;
	case 'y':
		axis = 1;
		break;
	case 'z':
		axis = 2;
		break;
	default:
		printk("Invalid axis '%s' (x/y/z)\n", axis_str);
		console_reject();
		return;
	}

	uint16_t revolutions = SENS_CAL_DEFAULT_REVOLUTIONS;
	if (rev_str != NULL) {
		long value;
		if (!parse_long_bounded(rev_str, 1, SENS_CAL_MAX_REVOLUTIONS, &value)) {
			printk("Invalid rev '%s' (1-%u)\n", rev_str, SENS_CAL_MAX_REVOLUTIONS);
			console_reject();
			return;
		}
		revolutions = (uint16_t)value;
	}

	int err = sensor_request_calibration_sens(axis, revolutions);
	if (err) {
		printk("Cal rejected: %d\n", err);
		return;
	}
	char axis_char = "XYZ"[axis];
	printk("Sens auto %c (%u rev): hold still on steady LED, then spin %u turns on pulse and stop.\n",
	       axis_char, revolutions, revolutions);
}
#endif

static void cmd_reset_zro(void)
{
	int err = sensor_calibration_reset_imu();
	if (err) {
		printk("IMU reset rejected: %d\n", err);
	}
}

#if CONFIG_SENSOR_USE_ACCEL_CALIBRATION
static void cmd_reset_acc(void)
{
	int err = sensor_calibration_reset_accel();
	if (err) {
		printk("Accel reset rejected: %d\n", err);
	}
}
#endif

#if CONFIG_SENSOR_USE_TCAL
static void cmd_reset_tcal(void)
{
	sensor_tcal_clear();
}
#endif

static void cmd_reset_bat(void)
{
	if (!console_reset_confirm(CONSOLE_RESET_BAT))
		return;
	int err = sys_reset_battery_tracker();
	if (err) {
		printk("Battery calibration reset failed (%d)\n", err);
	} else {
		printk("Battery calibration cleared\n");
	}
}

static void cmd_fusion_reset(void)
{
	int err = sensor_request_fusion_reset(true);
	if (err) {
		printk("Fusion reset rejected: %d\n", err);
	} else {
		printk("Fusion reset requested\n");
	}
}

static void cmd_ping_start(void)
{
	printk("Ping!\n");
	led_identify();
}

static void cmd_shutdown(void)
{
	int err = sys_command_shutdown();
	if (err < 0) {
		printk("Shutdown rejected: %d\n", err);
	} else {
		printk("Shutting down\n");
	}
}

static inline void strtolower(char *str)
{
	for (int i = 0; str[i] != '\0'; i++) {
		str[i] = (char)tolower((unsigned char)str[i]);
	}
}

typedef void (*console_cmd_fn)(size_t argc, char **argv);
enum console_feedback_class { CONSOLE_QUERY, CONSOLE_MUTATION, CONSOLE_MIXED };

struct console_cmd {
	const char *name;
	console_cmd_fn fn;
	enum console_feedback_class feedback;
	uint8_t argc_min;
	uint8_t argc_max;
	const char *usage;
};

static void console_cmd_help(size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	print_help();
}

static void console_cmd_info(size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	print_info();
}

#if CONFIG_CUSTOMER_INFO
static void console_cmd_customer(size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	customer_info_report(CUSTOMER_INFO_REPORT_CONSOLE_DETAILS);
}
#endif

static void console_cmd_sensor(size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	print_sensor_detail();
}

static void console_cmd_uptime(size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	uint64_t uptime = k_uptime_ticks();
	print_uptime(uptime, "Uptime");
	sys_print_last_fatal();
	printk("Reset reason: 0x%08x; watchdog total=%u channel=%u at_ms=%u\n",
		sys_get_reset_reason(), retained->watchdog_state.total_wdt_resets,
		retained->watchdog_state.last_failed_channel, retained->watchdog_state.last_reset_uptime);
	print_uptime(uptime - retained->uptime_latest + retained->uptime_sum, "Accumulated");
}

static void console_cmd_shutdown(size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	cmd_shutdown();
}

static void console_cmd_reboot(size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	int err = sys_user_reboot();
	if (err) {
		printk("Reboot rejected: %d\n", err);
	}
}

static void console_cmd_battery(size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	print_battery_tracker();
}

static void console_cmd_scan(size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	int err = sensor_request_scan(true, true);
	if (err) {
		printk("Scan failed: %d\n", err);
	}
}

static void console_calibrate_acc(void)
{
#if CONFIG_SENSOR_USE_ACCEL_CALIBRATION
	sensor_request_calibration_accel();
#else
	printk("Accel cal unavailable\n");
	console_reject();
#endif
}

static void console_cmd_calibrate(size_t argc, char **argv)
{
	if (argc == 1) {
		sensor_request_calibration();
	} else if (argc == 2 && strcmp(argv[1], "acc") == 0) {
		console_calibrate_acc();
	} else {
		printk("Usage: calibrate [acc]\n");
		console_reject();
	}
}

#if CONFIG_SENSOR_USE_SENS_CALIBRATION
static void console_cmd_sens(size_t argc, char **argv)
{
	char *arg = argv[1];
	char *arg2 = argc > 2 ? argv[2] : NULL;
	char *arg3 = argc > 3 ? argv[3] : NULL;

	// check if this is the auto-calibration subcommand
	if (strcmp(arg, "auto") == 0) {
		if (argc > 4) {
			printk("Usage: sens auto <x|y|z> [rev]\n");
			console_reject();
		} else {
			cmd_sens_auto(arg2, arg3);
		}
	}
	// check if the argument is "reset"
	else if (strcmp(arg, "reset") == 0) {
		if (console_require_args(argc, 2, 2, NULL)) {
			cmd_sens_reset();
		}
	} else {
		if (!console_require_args(argc, 2, 2, NULL)) {
			return;
		}
		float values[3];
		if (parse_float_triplet(arg, values)) {
			cmd_sens_set(values[0], values[1], values[2]);
		} else {
			printk("Usage: sens <x,y,z|auto <x|y|z> [rev]|reset>\n");
			console_reject();
		}
	}
}
#endif

#if CONFIG_SENSOR_USE_TCAL
#if CONFIG_SENSOR_TCAL_HEATED
static void console_cmd_tcal_heat(size_t argc, char **argv)
{
	if (argc < 3 || argc > 4) {
		printk("Usage: tcal heat <start [temp]|stop|status>\n");
		console_reject();
		return;
	}
	int err;
	if (strcmp(argv[2], "start") == 0) {
		float target = CONFIG_SENSOR_TCAL_HEATED_DEFAULT_TARGET_C;
		if (argc == 4) {
			char *end = NULL;
			errno = 0;
			target = strtof(argv[3], &end);
			if (end == argv[3] || *end != '\0' || errno == ERANGE || !v_finite(&target, 1)) {
				printk("Invalid target temp\n");
				console_reject();
				return;
			}
		}
		err = sensor_tcal_heated_start(target);
	} else if (strcmp(argv[2], "stop") == 0 && argc == 3) {
		err = sensor_tcal_heated_stop();
	} else if (strcmp(argv[2], "status") == 0 && argc == 3) {
		sensor_tcal_heated_report();
		return;
	} else {
		printk("Usage: tcal heat <start [temp]|stop|status>\n");
		console_reject();
		return;
	}
	if (err) {
		printk("Heated T-Cal %s failed (%d)\n", argv[2], err);
	}
	/* A successful reservation is not a completed calibration or NVS save. */
	sensor_tcal_heated_report();
}
#endif

static void console_cmd_tcal(size_t argc, char **argv)
{
	if (strcmp(argv[1], "export") == 0 || strcmp(argv[1], "import") == 0) {
		sensor_tcal_backup_command(argc, argv, console_command_input_generation);
		return;
	}
#if CONFIG_SENSOR_TCAL_HEATED
	if (strcmp(argv[1], "heat") == 0) {
		console_cmd_tcal_heat(argc, argv);
		return;
	}
#endif
	char *subcmd = argv[1];
	char *arg2 = argc > 2 ? argv[2] : NULL;
	size_t minimum = (strcmp(subcmd, "auto") == 0 || strcmp(subcmd, "remove") == 0) ? 3 : 2;
	size_t maximum = (strcmp(subcmd, "auto") == 0 || strcmp(subcmd, "remove") == 0 ||
		strcmp(subcmd, "test") == 0 || strcmp(subcmd, "boot") == 0) ? 3 : 2;
	if (!console_require_args(argc, minimum, maximum, NULL)) {
		return;
	}

	bool toggle;
	if (parse_on_off(subcmd, &toggle)) {
		sensor_tcal_set_enabled(toggle);
		if (sensor_tcal_get_enabled() == toggle) {
			printk("T-Cal %s\n", toggle ? "enabled" : "disabled");
		}
	} else if (strcmp(subcmd, "status") == 0) {
		sensor_tcal_status();
		printk(
			"T-Cal: %s | apply=%s | auto=%s\n",
			sensor_tcal_get_enabled() ? "on" : "off",
			sensor_tcal_get_apply_mode_name(),
			sensor_tcal_get_auto_calibration() ? "on" : "off"
		);
	} else if (strcmp(subcmd, "clear") == 0) {
		cmd_reset_tcal();
	} else if (strcmp(subcmd, "auto") == 0) {
		if (parse_on_off(arg2, &toggle)) {
			sensor_tcal_set_auto_calibration(toggle);
			if (sensor_tcal_get_auto_calibration() == toggle) {
				printk("%s\n", toggle ? "T-Cal auto on (sleep inhibited)" : "T-Cal auto off");
			}
		} else {
			printk("Usage: tcal auto <on|off>\n");
			console_reject();
		}
	} else if (strcmp(subcmd, "dump") == 0) {
		if (retained->tempCalState.count == 0) {
			printk("No T-Cal points\n");
			return;
		}

		printk("T-Cal dump (%u pts):\nIdx  | Temp(C)  | Bias X   | Bias Y   | Bias Z\n",
		       retained->tempCalState.count);

		uint16_t points_printed = 0;
		for (int i = 0; i < TCAL_BUFFER_SIZE; i++) {
			if (retained->tempCalPoints[i].temp != 0.0f) {
				printk(
					"%-4d | %-8.2f | %-8.5f | %-8.5f | %-8.5f\n",
					i,
					(double)retained->tempCalPoints[i].temp,
					(double)retained->tempCalPoints[i].bias[0],
					(double)retained->tempCalPoints[i].bias[1],
					(double)retained->tempCalPoints[i].bias[2]
				);
				points_printed++;
			}

			if (points_printed % 10 == 0 && points_printed > 0) {
				k_msleep(20);
			}
		}
		printk("Total: %u\n", points_printed);
	} else if (strcmp(subcmd, "remove") == 0) {
		char *idx_str = arg2;
		char *endptr = NULL;
		errno = 0;
		long index = strtol(idx_str, &endptr, 10);
		if (endptr != NULL) {
			while (*endptr != '\0' && isspace((unsigned char)*endptr)) {
				endptr++;
			}
		}

		if (endptr == NULL || endptr == idx_str || *endptr != '\0' || errno == ERANGE ||
		    index < INT_MIN || index > INT_MAX) {
			printk("Invalid index '%s'\n", idx_str);
			console_reject();
		} else {
			sensor_tcal_remove_point((int)index);
		}
	} else if (strcmp(subcmd, "test") == 0) {
		char *temp_str = arg2;
		if (temp_str == NULL) {
			float current_temp = sensor_get_current_imu_temperature();
			if (!isfinite(current_temp)) {
				printk("Temp unavailable; use: tcal test <temp>\n");
			} else {
				sensor_tcal_test_methods(current_temp);
			}
		} else {
			char *endptr = NULL;
			errno = 0;
			float test_temp = strtof(temp_str, &endptr);

			if (endptr == temp_str || *endptr != '\0' || errno == ERANGE || !isfinite(test_temp)) {
				printk("Invalid temp '%s'\n", temp_str);
			} else {
				sensor_tcal_test_methods(test_temp);
			}
		}
	} else if (strcmp(subcmd, "check") == 0) {
		float current_temp = sensor_get_current_imu_temperature();
		if (isnan(current_temp)) {
			printk("Temp unavailable\n");
		} else {
			float closest_temp, distance_c;
			bool needs_cal = sensor_tcal_needs_nearby_point(current_temp, &closest_temp, &distance_c);
			printk("Temp: %.2fC\n", (double)current_temp);
			if (!isnan(closest_temp)) {
				float sampling_interval = 1.0f / CONFIG_SENSOR_POLY_STEPS_PER_DEGREE;
				printk("Closest: %.2fC (d=%.2fC, step=%.2fC) -> %s\n",
				       (double)closest_temp, (double)distance_c, (double)sampling_interval,
				       needs_cal ? "needs cal" : "ok");
			} else {
				printk("No T-Cal points\n");
			}
		}
	} else if (strcmp(subcmd, "boot") == 0) {
		char *boot_arg = arg2;
		if (boot_arg == NULL) {
			printk("Boot cal: en=%s done=%s att=%u doff=%s\n",
			       retained->bootCalState.enabled ? "yes" : "no",
			       retained->bootCalState.completed ? "yes" : "no",
			       retained->bootCalState.attempt_count,
			       retained->bootCalState.doffset_valid ? "yes" : "no");
			if (retained->bootCalState.doffset_valid) {
				printk("  D_offset: [%.5f, %.5f, %.5f] dps\n",
				       (double)retained->bootCalState.doffset[0],
				       (double)retained->bootCalState.doffset[1],
				       (double)retained->bootCalState.doffset[2]);
			}
			printk("Usage: tcal boot <on|off>\n");
		} else if (parse_on_off(boot_arg, &toggle)) {
			sensor_boot_cal_set_enabled(toggle);
			printk("Boot cal %s\n", toggle ? "on" : "off");
		} else {
			printk("Usage: tcal boot <on|off>\n");
			console_reject();
		}
	} else {
		printk("Usage: tcal <on|off|status|clear|dump|test|remove|check|auto|boot|export|import>\n");
		console_reject();
	}
}
#endif

static void console_cmd_calibrate_acc_alias(size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	printk("Alias for 'calibrate acc'\n");
	console_calibrate_acc();
}

#if CONFIG_SENSOR_USE_MAGNETOMETER
static void console_cmd_mag(size_t argc, char **argv)
{
	char *arg = argc > 1 ? argv[1] : NULL;
	char *arg2 = argc > 2 ? argv[2] : NULL;
	if (arg != NULL) {
		size_t expected = (strcmp(arg, "auto") == 0 || strcmp(arg, "online") == 0 ||
			strcmp(arg, "debug") == 0) ? 3 : 2;
		if (!console_require_args(argc, expected, expected, NULL)) {
			return;
		}
	}

	if (arg == NULL) {
		// No argument: show status
		printk("Magnetometer: %s\nHardware: %s\nMag matrix (stored):\n",
		       sensor_get_mag_enabled() ? "enabled" : "disabled",
		       sensor_get_sensor_mag_name());
		print_mag_matrix();
		print_mag_calibration_status();
	} else {
		char *subcmd = arg;
		bool enabled;
		if (parse_on_off(subcmd, &enabled)) {
			int err = sensor_set_mag_enabled(enabled);
			if (err) {
				printk("Mag setting failed (%d)\n", err);
			} else {
				printk("Mag: %s\n", subcmd);
			}
		} else if (strcmp(subcmd, "auto") == 0 || strcmp(subcmd, "online") == 0) {
			if (parse_on_off(arg2, &enabled)) {
				int err = sensor_calibration_set_online_mag_enabled(enabled);
				const char *state = enabled ? "enabled" : "disabled";
				if (err) {
					printk("Online mag %s in RAM, not saved (%d)\n", state, err);
				} else {
					printk("Online mag %s (saved)\n", state);
				}
			} else {
				printk("Usage: mag %s <on|off>\n", subcmd);
				console_reject();
			}
		} else if (strcmp(subcmd, "debug") == 0) {
			if (!parse_on_off(arg2, &enabled)) {
				printk("Usage: mag debug <on|off>\n");
				console_reject();
			} else {
				sensor_calibration_set_online_mag_debug(enabled);
				printk("Online mag debug: %s (runtime)\n",
				       sensor_calibration_get_online_mag_debug() ? "on" : "off");
			}
		} else if (strcmp(subcmd, "clear") == 0) {
			int err = sensor_calibration_clear_mag(NULL, true, true);
			if (err) {
				printk("Mag clear rejected (%d)\n", err);
			} else {
				printk("Mag cal cleared\n");
			}
		} else if (strcmp(subcmd, "cal") == 0 || strcmp(subcmd, "calibrate") == 0) {
			int err = sensor_request_calibration_mag();
			if (err) {
				printk("Mag cal rejected (%d)\n", err);
			} else {
				printk("Mag cal requested\n");
			}
		} else {
			printk("Usage: mag [on|off|clear|cal|auto <on|off>|debug <on|off>]\n");
			console_reject();
		}
	}
}
#endif

static void console_cmd_set(size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	char *arg = argv[1];
	uint64_t addr = parse_u64(arg, 16);
	char buf[17];
	snprintk(buf, 17, "%016llx", addr);
	if (addr != 0 && strcmp(buf, arg) == 0) {
		esb_set_pair(addr);
	} else {
		printk("Invalid address\n");
		console_reject();
	}
}

static void console_cmd_pair(size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	esb_user_pair();
}

static void console_cmd_clear(size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	esb_clear_pair();
}

static void console_cmd_wom(size_t argc, char **argv)
{
	if (strcmp(argv[1], "enter") == 0) {
		if (!console_require_args(argc, 2, 2, NULL)) {
			return;
		}
		int err = sys_request_WOM_now();
		if (err) {
			printk("WOM rejected: %d\n", err);
			console_reject();
		} else {
			printk("WOM requested (>=5s warning)\n");
		}
		return;
	}
	if (strcmp(argv[1], "timeout") != 0) {
		printk("Usage: wom <enter|timeout [0|1-35791]>\n");
		console_reject();
		return;
	}
	if (argc == 2) {
		uint16_t minutes = wom_timeout_get_minutes();
		if (!minutes) {
#if CONFIG_USE_ACTIVE_TIMEOUT && CONFIG_SLEEP_ON_ACTIVE_TIMEOUT && CONFIG_USE_IMU_WAKE_UP
			printk("WOM timeout: %lld ms (not representable in minutes)\n",
			       (long long)wom_timeout_get_delay_ms());
#else
			printk("WOM timeout unavailable\n");
#endif
		} else {
			printk("WOM timeout: %u min\n", minutes);
		}
		return;
	}
	bool digits_ok = argv[2][0] != '\0';
	for (const char *p = argv[2]; *p; p++) {
		if (*p < '0' || *p > '9') {
			digits_ok = false;
			break;
		}
	}
	long minutes;
	if (!digits_ok || !parse_long_bounded(argv[2], 0, WOM_TIMEOUT_MAX_MINUTES, &minutes)) {
		printk("Invalid minutes (0 or 1-35791)\n");
		console_reject();
		return;
	}
	int err = wom_timeout_set_minutes((uint16_t)minutes);
	if (err) {
		printk("WOM timeout failed: %d (setting unchanged)\n", err);
		console_reject();
	} else if (minutes == 0) {
		printk("WOM timeout restored to firmware default: %lld ms\n",
		       (long long)wom_timeout_get_delay_ms());
	} else {
		printk("WOM timeout saved: %ld min\n", minutes);
	}
}

static void console_cmd_channel(size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	long channel;
	if (!parse_long_bounded(argv[1], 0, 100, &channel)) {
		printk("Invalid channel (0-100)\n");
		console_reject();
	} else {
		int err = channel_control_set((int)channel);
		if (err) {
			printk("Channel update failed: %d (RAM/RF may change)\n", err);
		} else {
			printk("RF channel: %d (saved)\n", (int)channel);
		}
	}
}

static void console_cmd_clearchannel(size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	int err = channel_control_reset();
	if (err) {
		printk("Channel reset failed: %d (RAM/RF may change)\n", err);
	} else {
		printk("RF channel reset to default\n");
	}
}

static void console_cmd_radio(size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	char *arg = argv[1];

	bool enabled;
	if (parse_on_off(arg, &enabled)) {
		int err = esb_user_set_enabled(enabled);
		if (err) {
			if (enabled) {
				printk("ESB enable failed\n");
			} else {
				printk("ESB disable failed: %d\n", err);
			}
		} else {
			printk("ESB %s\n", enabled ? "enabled" : "disabled");
		}
	} else {
		printk("Usage: radio <on|off>\n");
		console_reject();
	}
}

#if DFU_EXISTS
static void console_cmd_dfu(size_t argc, char **argv)
{
	char *arg = argc > 1 ? argv[1] : NULL;
	bool ota = false;

#if ADAFRUIT_BOOTLOADER
	// Subcommands:
	//   dfu      -> UF2 DFU (USB MSC/CDC)
	//   dfu ota  -> OTA DFU (BLE)
	if (arg && strcmp(arg, "ota") == 0) {
		ota = true;
	} else if (arg != NULL) {
		printk("Unknown dfu argument: %s\n", arg);
		console_reject();
		return;
	}
#else
	if (arg != NULL) {
		printk("Unknown dfu argument: %s\n", arg);
		console_reject();
		return;
	}
#endif

	printk("Entering DFU bootloader...\n");
	sys_enter_dfu(ota);
}
#endif

static void console_cmd_ping(size_t argc, char **argv)
{
	if (argc == 2 && strcmp(argv[1], "stats") != 0) {
		printk("Usage: ping [stats]\n");
		console_reject();
		return;
	}
	if (argc > 1 && strcmp(argv[1], "stats") == 0) {
		connection_print_ping_stats();
		return;
	}
	cmd_ping_start();
}

#if CONFIG_CONNECTION_RELAY
static void console_cmd_relay(size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	relay_print_status();
}
#endif

static void console_cmd_nvs(size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	sys_nvs_stats();
}

#if CONFIG_THREAD_ANALYZER
static void console_cmd_stack(size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	printk("Thread/ISR stack high-water usage:\n");
	thread_analyzer_print(0);
}
#endif

static void console_cmd_meow(size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	print_meow();
}

static void console_cmd_debug(size_t argc, char **argv)
{
	char *arg = argc > 1 ? argv[1] : NULL;

	uint32_t duration = 1; // Default 1 second
	if (arg) {
		long dur;
		if (parse_long_bounded(arg, 1, SENSOR_DEBUG_MAX_DURATION_SEC, &dur)) {
			duration = (uint32_t)dur;
		} else {
			printk(
				"Invalid duration (1-%us).\n",
				SENSOR_DEBUG_MAX_DURATION_SEC
			);
			console_reject();
			return;
		}
	}
	sensor_debug_start(duration);
}

#if CONFIG_VQF_BENCH
static void console_cmd_vqfbench(size_t argc, char **argv)
{
	char *arg = argc > 1 ? argv[1] : NULL;

	uint32_t iterations = 1000;
	if (arg) {
		long parsed;
		if (parse_long_bounded(arg, 1, 20000, &parsed)) {
			iterations = (uint32_t)parsed;
		} else {
			printk("Invalid iteration count (1-20000).\n");
			console_reject();
			return;
		}
	}
	uint32_t request = led_request_id();
	led_request_event(LED_OWNER_SENSOR, request, led_event_id(), LED_ACCEPTED);
	sensor_benchmark_active(true);
	vqf_run_benchmark(iterations);
	sensor_benchmark_active(false);
	led_request_event(LED_OWNER_SENSOR, request, led_event_id(), LED_SUCCESS);
}
#endif // CONFIG_VQF_BENCH

static void console_cmd_reset(size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	char *arg = argv[1];

	if (strcmp(arg, "zro") == 0) {
		cmd_reset_zro();
	}
#if CONFIG_SENSOR_USE_ACCEL_CALIBRATION
	else if (strcmp(arg, "acc") == 0) {
		cmd_reset_acc();
	}
#endif
#if CONFIG_SENSOR_USE_MAGNETOMETER
	else if (strcmp(arg, "mag") == 0) {
		int err = sensor_calibration_clear_mag(NULL, true, true);
		if (err) {
			printk("Mag reset rejected (%d)\n", err);
		}
	}
#endif
#if CONFIG_SENSOR_USE_SENS_CALIBRATION
	else if (strcmp(arg, "sens") == 0) {
		cmd_sens_reset();
	}
#endif
#if CONFIG_SENSOR_USE_TCAL
	else if (strcmp(arg, "tcal") == 0) {
		cmd_reset_tcal();
	}
#endif
	else if (strcmp(arg, "bat") == 0) {
		cmd_reset_bat();
	} else if (strcmp(arg, "fusion") == 0) {
		cmd_fusion_reset();
	} else if (strcmp(arg, "all") == 0) {
		if (console_reset_confirm(CONSOLE_RESET_ALL)) {
			int err = sys_clear();
			if (err) {
				printk("Settings reset failed (%d)\n", err);
			} else {
				printk("Settings cleared\n");
			}
		}
	} else {
		printk("Invalid argument\n");
		console_reject();
	}
}

static void console_cmd_tdma(size_t argc, char **argv)
{
	char *arg = argc > 1 ? argv[1] : NULL;
	bool enabled;

	if (parse_on_off(arg, &enabled)) {
		if (!console_require_args(argc, 2, 2, NULL)) {
			return;
		}
		int err = tdma_user_set_enabled(enabled);
		if (err) {
			printk("TDMA %s rejected: %d.\n", enabled ? "enable" : "disable", err);
		} else {
			printk("TDMA %s\n", enabled ? "enabled" : "disabled");
		}
	} else if (arg && strcmp(arg, "capture") == 0) {
#if defined(CONFIG_TDMA_DIAGNOSTICS)
		char *state = argc > 2 ? argv[2] : NULL;
		if (argc > 3 || (state != NULL && !parse_on_off(state, &enabled))) {
			printk("Usage: tdma capture [on|off]\n");
			console_reject();
			return;
		}
		if (state != NULL) {
			int err = radio_capture_user_set_enabled(enabled);
			if (err) {
				printk("RADIO capture %s rejected: %d.\n", enabled ? "enable" : "disable", err);
			} else {
				printk("RADIO capture %s\n", enabled ? "enabled" : "disabled");
			}
		} else {
			printk("RADIO capture: %s\n", radio_capture_is_enabled() ? "enabled" : "disabled");
			radio_capture_print_stats();
		}
#else
		printk("tdma capture requires CONFIG_TDMA_DIAGNOSTICS=y\n");
		if (argc > 2) {
			console_reject();
		}
#endif
	} else if (arg && strcmp(arg, "stats") == 0) {
#if defined(CONFIG_TDMA_DIAGNOSTICS)
		tdma_print_stats();
#else
		printk("tdma stats requires CONFIG_TDMA_DIAGNOSTICS=y\n");
#endif
	} else {
		if (argc != 1) {
			printk("Usage: tdma [on|off|stats|capture [on|off]]\n");
			console_reject();
			return;
		}
		printk("TDMA: %s\n", tdma_is_enabled() ? "enabled" : "disabled");
	}
}

static void console_cmd_test(size_t argc, char **argv)
{
	char *arg = argc > 1 ? argv[1] : NULL;
	bool enabled;

	if (parse_on_off(arg, &enabled)) {
		if (!console_require_args(argc, 2, 2, NULL)) {
			return;
		}
		test_mode_user_set(enabled);
		printk("Test mode %s\n", enabled ? "enabled" : "disabled");
	} else {
		if (argc != 1) {
			printk("Usage: test [on|off]\n");
			console_reject();
			return;
		}
		printk("Test mode: %s\n", test_mode_get() ? "enabled" : "disabled");
	}
}

#if !CONFIG_SENSOR_USE_MAGNETOMETER || !CONFIG_SENSOR_USE_SENS_CALIBRATION || !CONFIG_SENSOR_USE_TCAL || !CONFIG_VQF_BENCH || !DFU_EXISTS
static void console_cmd_unavailable(size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	printk("Command unavailable in this firmware\n");
	console_reject();
}
#endif

#if CONFIG_LED_DEBUG
static void console_cmd_led(size_t argc, char **argv)
{
	led_debug_command(console_command_led_session, argc, argv);
}
#endif

static const struct console_cmd console_cmds[] = {
	{"help", console_cmd_help, CONSOLE_QUERY, 1, 7, NULL},
	{"info", console_cmd_info, CONSOLE_QUERY, 1, 7, NULL},
#if CONFIG_CUSTOMER_INFO
	{"customer", console_cmd_customer, CONSOLE_QUERY, 1, 7, NULL},
#endif
	{"sensor", console_cmd_sensor, CONSOLE_QUERY, 1, 7, NULL},
	{"uptime", console_cmd_uptime, CONSOLE_QUERY, 1, 7, NULL},
	{"shutdown", console_cmd_shutdown, CONSOLE_MUTATION, 1, 1, NULL},
	{"reboot", console_cmd_reboot, CONSOLE_MUTATION, 1, 1, NULL},
	{"battery", console_cmd_battery, CONSOLE_QUERY, 1, 7, NULL},
	{"scan", console_cmd_scan, CONSOLE_MUTATION, 1, 1, NULL},
	{"calibrate", console_cmd_calibrate, CONSOLE_MUTATION, 1, 2, "Usage: calibrate [acc]\n"},
#if CONFIG_SENSOR_USE_SENS_CALIBRATION
	{"sens", console_cmd_sens, CONSOLE_MUTATION, 2, 7,
		"Usage: sens <x,y,z|auto <x|y|z> [rev]|reset>\n"},
#else
	{"sens", console_cmd_unavailable, CONSOLE_MUTATION, 1, 7, NULL},
#endif
#if CONFIG_SENSOR_USE_TCAL
	{"tcal", console_cmd_tcal, CONSOLE_MIXED, 2, 7,
		"Usage: tcal <on|off|status|clear|dump|test|remove|check|auto|boot|export|import>\n"},
#else
	{"tcal", console_cmd_unavailable, CONSOLE_MIXED, 1, 7, NULL},
#endif
	{"6-side", console_cmd_calibrate_acc_alias, CONSOLE_MUTATION, 1, 1,
		"Usage: calibrate acc\n"},
#if CONFIG_SENSOR_USE_MAGNETOMETER
	{"mag", console_cmd_mag, CONSOLE_MIXED, 1, 3, NULL},
#else
	{"mag", console_cmd_unavailable, CONSOLE_MIXED, 1, 7, NULL},
#endif
	{"set", console_cmd_set, CONSOLE_MUTATION, 2, 2, NULL},
	{"pair", console_cmd_pair, CONSOLE_MUTATION, 1, 1, NULL},
	{"clear", console_cmd_clear, CONSOLE_MUTATION, 1, 1, NULL},
	{"channel", console_cmd_channel, CONSOLE_MUTATION, 2, 2, NULL},
	{"clearchannel", console_cmd_clearchannel, CONSOLE_MUTATION, 1, 1, NULL},
	{"wom", console_cmd_wom, CONSOLE_MIXED, 2, 3, NULL},
	{"radio", console_cmd_radio, CONSOLE_MUTATION, 2, 2, NULL},
#if DFU_EXISTS
	{"dfu", console_cmd_dfu, CONSOLE_MUTATION, 1, 2, NULL},
#else
	{"dfu", console_cmd_unavailable, CONSOLE_MUTATION, 1, 7, NULL},
#endif
	{"ping", console_cmd_ping, CONSOLE_MIXED, 1, 2, "Usage: ping [stats]\n"},
	{"nvs", console_cmd_nvs, CONSOLE_QUERY, 1, 7, NULL},
#if CONFIG_CONNECTION_RELAY
	{"relay", console_cmd_relay, CONSOLE_QUERY, 1, 3, NULL},
#endif
	{"meow", console_cmd_meow, CONSOLE_QUERY, 1, 7, NULL},
	{"debug", console_cmd_debug, CONSOLE_MUTATION, 1, 2, NULL},
#if CONFIG_THREAD_ANALYZER
	{"stack", console_cmd_stack, CONSOLE_QUERY, 1, 7, NULL},
#endif
#if CONFIG_VQF_BENCH
	{"vqfbench", console_cmd_vqfbench, CONSOLE_MUTATION, 1, 2, NULL},
#else
	{"vqfbench", console_cmd_unavailable, CONSOLE_MUTATION, 1, 7, NULL},
#endif
	{"reset", console_cmd_reset, CONSOLE_MUTATION, 2, 2, NULL},
	{"tdma", console_cmd_tdma, CONSOLE_MIXED, 1, 7, NULL},
	{"test", console_cmd_test, CONSOLE_MIXED, 1, 7, NULL},
#if CONFIG_LED_DEBUG
	{"led", console_cmd_led, CONSOLE_QUERY, 1, 7, NULL},
#endif
};

static const struct console_cmd *console_find_command(const char *name)
{
	for (size_t i = 0; i < ARRAY_SIZE(console_cmds); i++) {
		if (strcmp(name, console_cmds[i].name) == 0) {
			return &console_cmds[i];
		}
	}
	return NULL;
}

/* Query/mutation is determined by the actual subcommand, never by whether a
 * name contains 'test' or 'debug'. Malformed known mutations still get NO. */
static bool console_command_mutates(const struct console_cmd *command, size_t argc, char **argv)
{
	if (command->feedback != CONSOLE_MIXED) {
		return command->feedback == CONSOLE_MUTATION;
	}
	const char *subcommand = argc > 1 ? argv[1] : NULL;
	if (strcmp(command->name, "wom") == 0) {
		return argc != 2 || subcommand == NULL || strcmp(subcommand, "timeout") != 0;
	}
	if (strcmp(command->name, "tcal") == 0) {
		return subcommand == NULL || !(strcmp(subcommand, "status") == 0 || strcmp(subcommand, "dump") == 0 ||
			strcmp(subcommand, "export") == 0 || strcmp(subcommand, "check") == 0 || strcmp(subcommand, "test") == 0 ||
			(strcmp(subcommand, "boot") == 0 && argc == 2) ||
			(strcmp(subcommand, "heat") == 0 && argc > 2 && strcmp(argv[2], "status") == 0));
	}
	if (strcmp(command->name, "ping") == 0) {
		return subcommand == NULL || strcmp(subcommand, "stats") != 0;
	}
	if (strcmp(command->name, "tdma") == 0) {
		return subcommand != NULL && strcmp(subcommand, "stats") != 0 &&
			!(strcmp(subcommand, "capture") == 0 && argc == 2);
	}
	return subcommand != NULL; /* mag/test without arguments are readonly */
}

void console_execute_line(const struct console_line *input)
{
	char *line = input->text;
#if CONFIG_SENSOR_USE_TCAL
	console_command_input_generation = input->input_generation;
#endif
#if CONFIG_LED_DEBUG
	console_command_led_session = input->led_session;
#endif

	char *argv[8] = {NULL};
	char *command_name = line;
	while (isspace((unsigned char)*command_name)) {
		command_name++;
	}
	size_t argc = parse_args(line, argv, ARRAY_SIZE(argv));
	if (argc == 0) {
		console_reset_cancel();
		/* Token overflow preserves the first token in the line and the
		 * remaining parsed pointers; blank/noise lines remain silent. */
		strtolower(command_name);
		for (size_t i = 1; i < ARRAY_SIZE(argv) && argv[i] != NULL; i++) {
			strtolower(argv[i]);
		}
		const struct console_cmd *command = console_find_command(command_name);
#if CONFIG_SENSOR_USE_TCAL
		if (strcmp(command_name, "tcal") == 0 && argv[1] != NULL &&
		    strcmp(argv[1], "import") == 0) {
			sensor_tcal_backup_input_lost();
			printk("T-Cal import aborted: too many arguments.\n");
		}
#endif
		if (command != NULL) {
			console_feedback_enabled = console_command_mutates(command, ARRAY_SIZE(argv), argv);
			console_reject();
		}
		return;
	}
	for (size_t i = 0; i < argc; i++) {
		strtolower(argv[i]);
	}
	if (argc != 2 || strcmp(argv[0], "reset") != 0 ||
	    (strcmp(argv[1], "all") != 0 && strcmp(argv[1], "bat") != 0)) {
		console_reset_cancel();
	}

	const struct console_cmd *command = console_find_command(argv[0]);
	if (command != NULL) {
		console_feedback_enabled = console_command_mutates(command, argc, argv);
		if (console_require_args(argc, command->argc_min, command->argc_max, command->usage)) {
			command->fn(argc, argv);
		}
	} else {
		printk("Unknown command\n");
	}
}

#endif
