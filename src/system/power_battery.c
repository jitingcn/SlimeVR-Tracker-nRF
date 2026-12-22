#include "globals.h"
#include "battery_tracker.h"
#include "status.h"

#include <string.h>
#include <stdint.h>
#include <zephyr/kernel.h>

#include "power_battery.h"

#if DT_NODE_HAS_STATUS(DT_NODELABEL(pmic_charger), okay)
#define BATTERY_SAMPLES 24
#define BATTERY_MIN_SAMPLES 24
#else
/* Keep 2.5 s initial fill (5 x 500 ms), then grow to 20 samples (10 s)
 * covering two 5 s test-mode LED breathe cycles with middle-16 averaging. */
#define BATTERY_SAMPLES 20
#define BATTERY_MIN_SAMPLES 5
#endif
#define BATTERY_PLUG_DEBOUNCE_MS 500
#define BATTERY_PLUG_SETTLE_MS 3000

static int16_t calibrated_battery_pptt = -1;
static int16_t current_battery_pptt = INT16_MIN;
static int32_t hysteresis_pptt = -1;
static int32_t average_pptt = -1;
static int16_t last_pptt[BATTERY_SAMPLES - 1] = {[0 ... BATTERY_SAMPLES - 2] = -1};
static int last_pptt_index = 0;
static uint8_t samples = 0;
static int16_t pending_jump_pptt = -1;
static bool battery_low = false;

static bool device_plugged = false;
static int64_t last_plug_signal_change_ms = -BATTERY_PLUG_SETTLE_MS;

LOG_MODULE_REGISTER(power_battery, LOG_LEVEL_INF);

bool power_battery_pptt_is_valid(int16_t battery_pptt)
{
	return battery_pptt >= 0 && battery_pptt <= 10000;
}

static void reset_battery_filter(void)
{
	memset(last_pptt, -1, sizeof(last_pptt));
	last_pptt_index = 0;
	samples = 0;
	pending_jump_pptt = -1;
	average_pptt = -1;
	hysteresis_pptt = -1;
}

bool power_battery_update_plugged_state(bool raw_device_plugged, int64_t now_ms)
{
	static bool initialized = false;
	static bool pending_device_plugged = false;
	static int64_t pending_device_plugged_since_ms = 0;

	if (!initialized)
	{
		initialized = true;
		pending_device_plugged = raw_device_plugged;
		pending_device_plugged_since_ms = now_ms;
		device_plugged = raw_device_plugged;
		if (device_plugged)
			set_status(SYS_STATUS_PLUGGED, true);
		last_plug_signal_change_ms = now_ms - BATTERY_PLUG_SETTLE_MS;
		return false;
	}

	if (raw_device_plugged != pending_device_plugged)
	{
		pending_device_plugged = raw_device_plugged;
		pending_device_plugged_since_ms = now_ms;
		last_plug_signal_change_ms = now_ms;
		reset_battery_filter();
	}

	if (pending_device_plugged != device_plugged
		&& now_ms - pending_device_plugged_since_ms >= BATTERY_PLUG_DEBOUNCE_MS)
	{
		device_plugged = pending_device_plugged;
		set_status(SYS_STATUS_PLUGGED, device_plugged);
		last_plug_signal_change_ms = now_ms;
		reset_battery_filter();
	}

	return pending_device_plugged != device_plugged;
}

bool power_battery_plug_signal_settling(bool plug_state_debouncing, int64_t now_ms)
{
	return plug_state_debouncing
		|| now_ms - last_plug_signal_change_ms < BATTERY_PLUG_SETTLE_MS;
}

static int16_t remap_pptt(int32_t pptt)
{
	// Remap 1–100% to 0–100%; a valid sample below 1% still reports empty.
	return MAX(pptt - 100, 0) * 100 / 99;
}

static bool update_battery(int16_t battery_pptt)
{
	if (!power_battery_pptt_is_valid(battery_pptt))
		return false;

	// Plugged state will cause a sudden change in SOC >10%, so reset the sample array.
	// Once warmed up, require two consecutive same-direction >10% samples so an
	// isolated ADC spike is trimmed out instead of wiping the window and hysteresis.
	if (average_pptt >= 0 && NRFX_ABS(battery_pptt - average_pptt) > 1000)
	{
		if (samples < BATTERY_MIN_SAMPLES || battery_pptt == 0)
		{
			if (!device_plugged)
				LOG_INF("Change to battery SOC: %u.%02u%% -> %u.%02u%%",
					(unsigned)average_pptt / 100u, (unsigned)average_pptt % 100u,
					(unsigned)battery_pptt / 100u, (unsigned)battery_pptt % 100u);
			memset(last_pptt, -1, sizeof(last_pptt)); // reset array
			last_pptt_index = 0;
			samples = 1;
			pending_jump_pptt = -1;
		}
		else if (pending_jump_pptt >= 0
			&& ((battery_pptt > average_pptt) == (pending_jump_pptt > average_pptt)))
		{
			if (!device_plugged)
				LOG_INF("Change to battery SOC: %u.%02u%% -> %u.%02u%%",
					(unsigned)average_pptt / 100u, (unsigned)average_pptt % 100u,
					(unsigned)battery_pptt / 100u, (unsigned)battery_pptt % 100u);
			memset(last_pptt, -1, sizeof(last_pptt)); // reset array
			last_pptt[0] = pending_jump_pptt;
			last_pptt_index = 1;
			samples = 2;
			pending_jump_pptt = -1;
		}
		else
		{
			pending_jump_pptt = battery_pptt;
		}
	}
	else
	{
		pending_jump_pptt = -1;
	}

	// Initalize sorted array
	int16_t sorted_pptt[BATTERY_SAMPLES];
	memcpy(sorted_pptt, last_pptt, sizeof(last_pptt));
	sorted_pptt[BATTERY_SAMPLES - 1] = battery_pptt;

	// Now add the last reading to the sample array
	last_pptt[last_pptt_index] = battery_pptt;
	last_pptt_index++;
	last_pptt_index %= BATTERY_SAMPLES - 1;

	// Sort sample array
	for (int i = 1; i < BATTERY_SAMPLES; i++)
	{
		int16_t key = sorted_pptt[i];
		int8_t j = i - 1;
		while (j >= 0 && sorted_pptt[j] > key)
		{
			sorted_pptt[j + 1] = sorted_pptt[j];
			j = j - 1;
		}
		sorted_pptt[j + 1] = key;
	}

	/* Retain warmup averaging and middle-75% trimming. Once the ADC window
	 * reaches BATTERY_MIN_SAMPLES, drop at least one extreme on each side. */
	uint8_t trim = samples / 8;
#if !DT_NODE_HAS_STATUS(DT_NODELABEL(pmic_charger), okay)
	if (samples >= BATTERY_MIN_SAMPLES && samples < 8)
		trim = 1;
#endif
	average_pptt = 0;
	uint8_t valid_samples = 0;
	for (uint8_t i = BATTERY_SAMPLES - samples + trim; i < BATTERY_SAMPLES - trim; i++)
	{
		if (sorted_pptt[i] != -1)
		{
			average_pptt += sorted_pptt[i];
			valid_samples++;
		}
	}
	if (valid_samples > 0)
		average_pptt /= valid_samples;
	else
		average_pptt = battery_pptt;

	if (average_pptt + 100 < hysteresis_pptt) // Lower bound -100pptt
		hysteresis_pptt = average_pptt + 100;
	else if (average_pptt > hysteresis_pptt) // Upper bound +0pptt
		hysteresis_pptt = average_pptt;

	current_battery_pptt = remap_pptt(hysteresis_pptt);
	return true;
}

bool power_battery_device_plugged(void)
{
	return device_plugged;
}

int32_t power_battery_average_pptt(void)
{
	return average_pptt;
}

int16_t power_battery_current_pptt(void)
{
	return current_battery_pptt;
}

int16_t power_battery_calibrated_pptt(void)
{
	return calibrated_battery_pptt;
}

bool power_battery_is_low(void)
{
	return battery_low;
}

static void refresh_battery_low(bool battery_available)
{
	bool current_battery_pptt_valid = power_battery_pptt_is_valid(current_battery_pptt);
	if (battery_available && current_battery_pptt_valid && !battery_low && current_battery_pptt < 1000)
		battery_low = true;
	else if (!battery_available || !current_battery_pptt_valid || (battery_low && current_battery_pptt > 1000)) // hysteresis alrerady provided
		battery_low = false;
}

void power_battery_feed_and_track(bool battery_pptt_valid, bool plug_signal_settling,
				  int16_t battery_pptt, bool battery_available, int battery_mV)
{
	// Only feed valid SOC readings into the filter. ADC errors would
	// otherwise look like real 0%/100% jumps and poison the estimate.
	// USB/charger contact bounce also shifts the battery ADC, so wait for
	// the plug signal to settle before accepting the next SOC sample.
	if (battery_pptt_valid && !plug_signal_settling)
	{
		if (samples < BATTERY_SAMPLES)
			samples++;
		update_battery(battery_pptt);
	}

	bool current_battery_pptt_valid = power_battery_pptt_is_valid(current_battery_pptt);

	sys_update_battery_tracker_voltage(battery_mV, device_plugged || plug_signal_settling);
	if ((battery_pptt_valid || device_plugged) && current_battery_pptt_valid && !plug_signal_settling
		&& (samples >= BATTERY_MIN_SAMPLES || device_plugged))
	{
		int16_t unhysteretic_pptt = average_pptt == hysteresis_pptt
			? current_battery_pptt : remap_pptt(average_pptt);
		int16_t tracked_pptt = sys_update_filtered_battery_tracker(
			current_battery_pptt, unhysteretic_pptt, device_plugged);
		if (tracked_pptt != current_battery_pptt)
		{
			hysteresis_pptt = (tracked_pptt * 99 + 99) / 100 + 100;
			current_battery_pptt = tracked_pptt;
		}
	}
	refresh_battery_low(battery_available);
	if (current_battery_pptt_valid)
		calibrated_battery_pptt = sys_get_calibrated_battery_pptt(current_battery_pptt);
}

static struct k_spinlock runtime_lock;
static uint64_t remaining_runtime_us;

void power_battery_publish_runtime(bool battery_available, int64_t now_ms)
{
	// Match the normal RUNTIME packet cadence, not the ADC sampling rate.
	static int64_t next_publish_ms;
	if (battery_available && now_ms < next_publish_ms)
		return;
	next_publish_ms = battery_available ? now_ms + 1000 : now_ms;
	uint64_t runtime_us = battery_available
		? k_ticks_to_us_floor64(sys_get_battery_remaining_time_estimate()) : 0;
	k_spinlock_key_t key = k_spin_lock(&runtime_lock);
	remaining_runtime_us = runtime_us;
	k_spin_unlock(&runtime_lock, key);
}

uint64_t power_battery_runtime_us(void)
{
	k_spinlock_key_t key = k_spin_lock(&runtime_lock);
	uint64_t runtime_us = remaining_runtime_us;
	k_spin_unlock(&runtime_lock, key);
	return runtime_us;
}
