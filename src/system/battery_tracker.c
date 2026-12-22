#include "retained.h"
#include "system/system.h"

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include "battery_tracker.h"

enum battery_cache_valid {
	BATTERY_CACHE_RUNTIME_ESTIMATE = 1,
	BATTERY_CACHE_RUNTIME_MIN_ESTIMATE = 2,
	BATTERY_CACHE_RUNTIME_MAX_ESTIMATE = 4,
	BATTERY_CACHE_REMAINING_TIME_ESTIMATE = 8,
	BATTERY_CACHE_CYCLES = 16,
	BATTERY_CACHE_CALIBRATION_COVERAGE = 32,
	BATTERY_CACHE_CALIBRATED_PPTT = 64,
};

static K_MUTEX_DEFINE(battery_tracker_lock);
static uint8_t valid_cache_mask = 0; // track when data should be recalculated

// #define DEBUG true

LOG_MODULE_REGISTER(battery_tracker, LOG_LEVEL_INF);

struct battery_tracker
{
	int16_t last_max_battery_pptt;
	int16_t last_min_battery_pptt;
	uint64_t last_battery_runtime;
};

struct battery_tracker_interval
{
	uint16_t cycles;
	uint64_t runtime;
	uint64_t runtime_min;
	uint64_t runtime_max;
};

static const int32_t default_battery_pptt_curve[18] = {
	500, 1000, 1700, 2500, 4000, 5400, 5800, 6200, 6600,
	6900, 7300, 7600, 7900, 8200, 8500, 8700, 9000, 9200
};

/* Anomaly gates operate on the default capacity curve (nearly uniform in voltage
 * across both 95%-30% and 30%-5% segments) with raw pptt floors/caps and a
 * confirmation window exceeding the 10 s ADC filter window. */
#define BATTERY_REBOUND_MIN_RAW_PPTT 100
#define BATTERY_REBOUND_CAL_PPTT 300
#define BATTERY_DROP_MIN_RAW_PPTT 100
#define BATTERY_DROP_MAX_RAW_PPTT 300
#define BATTERY_DROP_CAL_PPTT 200
#define BATTERY_ANOMALY_CONFIRM_S 15

enum battery_anomaly {
	BATTERY_ANOMALY_NONE = 0,
	BATTERY_ANOMALY_DROP,
	BATTERY_ANOMALY_REBOUND,
};

static enum battery_anomaly pending_anomaly = BATTERY_ANOMALY_NONE;
static uint64_t pending_anomaly_since = 0;

static void clear_pending_anomaly(void)
{
	pending_anomaly = BATTERY_ANOMALY_NONE;
	pending_anomaly_since = 0;
}

static bool confirm_anomaly(enum battery_anomaly kind, uint64_t now)
{
	if (pending_anomaly != kind)
	{
		pending_anomaly = kind;
		pending_anomaly_since = now;
		return false;
	}
	return now - pending_anomaly_since >= (uint64_t)CONFIG_SYS_CLOCK_TICKS_PER_SEC * BATTERY_ANOMALY_CONFIRM_S;
}

static bool battery_pptt_is_valid(int16_t pptt)
{
	return pptt >= 0 && pptt <= 10000;
}

static int32_t default_curve_pptt(int16_t pptt)
{
	if (pptt <= 0)
		return 0;
	if (pptt >= 10000)
		return 10000;

	uint8_t interval_id = (uint8_t)(pptt / 500);
	int32_t pb = (interval_id > 0 && interval_id <= ARRAY_SIZE(default_battery_pptt_curve))
		? default_battery_pptt_curve[interval_id - 1] : (int32_t)interval_id * 500;
	int32_t pa = (interval_id < ARRAY_SIZE(default_battery_pptt_curve))
		? default_battery_pptt_curve[interval_id] : (int32_t)(interval_id + 1) * 500;
	return (int32_t)(pptt % 500) * (pa - pb) / 500 + pb;
}

static bool soc_is_rebound_anomaly(int16_t pptt, int16_t min_pptt)
{
	return pptt > min_pptt + BATTERY_REBOUND_MIN_RAW_PPTT
		&& default_curve_pptt(pptt) > default_curve_pptt(min_pptt) + BATTERY_REBOUND_CAL_PPTT;
}

static bool soc_is_drop_anomaly(int16_t pptt, int16_t min_pptt)
{
	if (pptt >= min_pptt - BATTERY_DROP_MIN_RAW_PPTT)
		return false;
	return pptt < min_pptt - BATTERY_DROP_MAX_RAW_PPTT
		|| default_curve_pptt(min_pptt) - default_curve_pptt(pptt) > BATTERY_DROP_CAL_PPTT;
}

static int32_t get_battery_curve_point(size_t index)
{
	if (index >= ARRAY_SIZE(default_battery_pptt_curve))
		return 0;

	int32_t learned_pptt = retained->battery_pptt_curve[index];
	return learned_pptt != 0 ? learned_pptt : default_battery_pptt_curve[index];
}

static int32_t get_interval_span(uint8_t i)
{
	if (i >= ARRAY_SIZE(default_battery_pptt_curve))
		return 10000 - default_battery_pptt_curve[ARRAY_SIZE(default_battery_pptt_curve) - 1];
	int32_t hi = default_battery_pptt_curve[i];
	int32_t lo = (i > 0) ? default_battery_pptt_curve[i - 1] : 0;
	return hi - lo;
}

static uint64_t cb_runtime_avg(uint8_t i, uint64_t *out)
{
	struct battery_tracker_interval interval = {0};
	sys_read(BATT_STATS_INTERVAL_0 + i, &interval, sizeof(interval));
	if (interval.cycles == 0)
		return 0;
	*out = interval.runtime / interval.cycles;
	return *out;
}

static uint64_t cb_runtime_min(uint8_t i, uint64_t *out)
{
	struct battery_tracker_interval interval = {0};
	sys_read(BATT_STATS_INTERVAL_0 + i, &interval, sizeof(interval));
	if (interval.cycles == 0)
		return 0;
	*out = interval.runtime_min;
	return *out;
}

static uint64_t cb_runtime_max(uint8_t i, uint64_t *out)
{
	struct battery_tracker_interval interval = {0};
	sys_read(BATT_STATS_INTERVAL_0 + i, &interval, sizeof(interval));
	if (interval.cycles == 0)
		return 0;
	*out = interval.runtime_max;
	return *out;
}

static uint64_t extrapolate_runtime(uint64_t (*cb)(uint8_t, uint64_t *),
	uint32_t mask)
{
	uint64_t known_sum = 0;
	uint64_t known_span_sum = 0;

	for (uint8_t i = 0; i < 19; i++)
	{
		if (mask && !(mask & (1U << i)))
			continue;

		uint64_t val = 0;
		if (cb(i, &val) == 0)
			continue;

		known_sum += val;
		known_span_sum += get_interval_span(i);
	}

	uint64_t rate = 0;
	if (known_span_sum > 0)
		rate = known_sum / known_span_sum;

	if (rate == 0)
	{
		uint64_t all_sum = 0, all_span = 0;
		for (uint8_t i = 0; i < 19; i++)
		{
			uint64_t val = 0;
			if (cb(i, &val) == 0)
				continue;
			all_sum += val;
			all_span += get_interval_span(i);
		}
		if (all_span > 0)
			rate = all_sum / all_span;
	}

	if (rate == 0)
		return 0;

	uint64_t total = known_sum;
	for (uint8_t i = 0; i < 19; i++)
	{
		if (mask && !(mask & (1U << i)))
			continue;

		uint64_t val = 0;
		if (cb(i, &val) > 0)
			continue;

		total += rate * get_interval_span(i);
	}

	return total;
}

static uint64_t extrapolate_interval_runtime(uint64_t (*cb)(uint8_t, uint64_t *),
	uint8_t i)
{
	if (i >= 19)
		return 0;
	return extrapolate_runtime(cb, 1U << i);
}

static void update_statistics(void)
{
	if (retained->max_battery_pptt - retained->min_battery_pptt < 1000)
		return;

	// save last statistics
	struct battery_tracker tracker;
	tracker.last_max_battery_pptt = retained->max_battery_pptt;
	tracker.last_min_battery_pptt = retained->min_battery_pptt;
	tracker.last_battery_runtime = retained->battery_runtime_sum;

	sys_write(BATT_STATS_LAST_RUN_ID, NULL, &tracker, sizeof(tracker));
	LOG_DBG("Discharge: %6.2f%% -> %5.2f%%, %llu us", (double)tracker.last_max_battery_pptt / 100.0, (double)tracker.last_min_battery_pptt / 100.0, k_ticks_to_us_floor64(tracker.last_battery_runtime));
}

static void update_runtime(void)
{
	uint64_t now = k_uptime_ticks();
	retained->battery_runtime_sum += (now - retained->battery_uptime_latest);
	retained->battery_uptime_latest = now;
}

static void reset_tracker(int16_t pptt)
{
	update_runtime(); // update battery_runtime_sum before resetting
	clear_pending_anomaly();

	retained->max_battery_pptt = pptt; // reset
	retained->min_battery_pptt = pptt;
	retained->battery_runtime_sum = 0;
	retained->battery_runtime_saved = 0;
	retained->battery_interval_pending_runtime = 0;
	int32_t saved_pptt = ((int32_t)pptt + 499) / 500 * 500;
	retained->battery_pptt_saved = (int16_t)saved_pptt;
	if (pptt >= 0)
		LOG_INF("Reset battery tracker: start=%.2f%%, saved=%.2f%%, first interval below %.2f%%, valid below %.2f%%",
			(double)pptt / 100.0,
			(double)retained->battery_pptt_saved / 100.0,
			(double)(retained->battery_pptt_saved - 500) / 100.0,
			(double)(pptt - 800) / 100.0);
	else
		LOG_DBG("Reset battery tracker");
}

static bool write_interval(uint8_t interval_id, uint64_t runtime)
{
	struct battery_tracker_interval interval = {0};
	sys_read(BATT_STATS_INTERVAL_0 + interval_id, &interval, sizeof(interval));

	interval.cycles++;
	interval.runtime += runtime;
	if (runtime < interval.runtime_min || interval.runtime_min == 0)
		interval.runtime_min = runtime;
	if (runtime > interval.runtime_max)
		interval.runtime_max = runtime;
	int err = sys_write(BATT_STATS_INTERVAL_0 + interval_id, NULL, &interval, sizeof(interval));
	if (err)
	{
		LOG_ERR("Interval %u not saved: %d", interval_id, err);
		return false;
	}
	valid_cache_mask = 0; // invalidate all
	LOG_INF("Interval %u saved: %u cycles, %llu us total (current: %llu us, min: %llu us, max: %llu us)",
		interval_id, interval.cycles, k_ticks_to_us_floor64(interval.runtime),
		k_ticks_to_us_floor64(runtime), k_ticks_to_us_floor64(interval.runtime_min), k_ticks_to_us_floor64(interval.runtime_max));
	return true;
}

static bool retry_interval(void)
{
	uint64_t runtime = retained->battery_interval_pending_runtime;
	if (!runtime)
		return true;

	int16_t boundary = retained->battery_pptt_saved - 500;
	if (!write_interval(boundary / 500, runtime))
		return false;
	retained->battery_pptt_saved = boundary;
	retained->battery_runtime_saved += runtime;
	retained->battery_interval_pending_runtime = 0;
	return true;
}

static void update_tracker(int16_t pptt)
{
	int16_t previous_min = retained->min_battery_pptt;
	bool passed_boundary = previous_min <= retained->battery_pptt_saved - 1000;
	if (pptt < previous_min)
		retained->min_battery_pptt = pptt;

	update_runtime();
	if (!retry_interval())
		return;
	int16_t boundary = retained->battery_pptt_saved - 500;

	if (pptt > boundary || pptt > retained->max_battery_pptt - 300)
		return;

	int16_t reached = (pptt + 499) / 500 * 500;
	if (passed_boundary || reached != boundary || retained->battery_runtime_saved == UINT64_MAX
		|| boundary > retained->max_battery_pptt - 800)
	{
		// A missed crossing cannot anchor a complete interval.
		retained->battery_pptt_saved = reached;
		retained->battery_runtime_saved = pptt == reached || previous_min > reached
			? retained->battery_runtime_sum : UINT64_MAX;
		return;
	}

	uint64_t runtime = retained->battery_runtime_sum - retained->battery_runtime_saved;
	if (runtime < (uint64_t)CONFIG_SYS_CLOCK_TICKS_PER_SEC * 60 * 5)
		return;
	if (!write_interval(boundary / 500, runtime))
	{
		retained->battery_interval_pending_runtime = runtime;
		return;
	}
	retained->battery_pptt_saved = boundary;
	retained->battery_runtime_saved = retained->battery_runtime_sum;
}

bool sys_migrate_battery_curve(void)
{
	int32_t first_valid = -1;
	int32_t last_filled = -1;

	for (uint8_t i = 0; i < 18; i++)
	{
		if (retained->battery_pptt_curve[i] > 0)
		{
			if (first_valid < 0)
				first_valid = i;
			last_filled = i;
		}
	}

	if (first_valid < 2 || last_filled < first_valid)
		return false;

	if (retained->battery_pptt_curve[first_valid] >= default_battery_pptt_curve[first_valid - 1])
		return false;

	int32_t old_lo = first_valid * 500;
	int32_t old_hi = old_lo + (last_filled + 2 - first_valid) * 500;
	int32_t new_lo = default_battery_pptt_curve[first_valid - 1];
	int32_t next_boundary = last_filled + 1;
	int32_t new_hi = (next_boundary < 17) ? default_battery_pptt_curve[next_boundary] : 10000;
	int32_t old_span = old_hi - old_lo;
	int32_t new_span = new_hi - new_lo;

	if (old_span <= 0 || new_span <= 0)
		return false;

	LOG_INF("Migrating old curve format: [%d,%d] -> [%d,%d]", old_lo, old_hi, new_lo, new_hi);

	for (int32_t i = first_valid; i <= last_filled; i++)
	{
		int32_t old_val = retained->battery_pptt_curve[i];
		if (old_val <= 0)
			continue;
		int32_t ratio = (int32_t)((int64_t)(old_val - old_lo) * 10000 / old_span);
		int32_t new_val = (int32_t)((int64_t)ratio * new_span / 10000) + new_lo;
		retained->battery_pptt_curve[i] = (int16_t)new_val;
	}

	sys_write(BATT_STATS_CURVE_ID, NULL, retained->battery_pptt_curve,
		sizeof(retained->battery_pptt_curve));
	retained_update();
	valid_cache_mask = 0;
	return true;
}

static void update_curve(void)
{
	// Only the power thread reaches this function (including shutdown paths).
	// Keep its bounded scratch off the 1024-byte power stack.
	static uint64_t intervals[19];
	static int16_t curve[18];
	uint64_t curve_runtime = 0;

	int32_t first_valid = -1;
	int32_t last_valid = -1;
	uint8_t valid_intervals = 0;

	// read intervals
	for (uint8_t i = 0; i < 19; i++)
	{
		struct battery_tracker_interval interval = {0};
		sys_read(BATT_STATS_INTERVAL_0 + i, &interval, sizeof(interval));
#if DEBUG
		LOG_DBG("Interval %u: %u cycles, %llu us", i, interval.cycles, k_ticks_to_us_floor64(interval.runtime));
#endif
		if (interval.cycles > 0)
		{
			uint64_t interval_runtime = interval.runtime / interval.cycles;
			intervals[i] = interval_runtime;
			curve_runtime += interval_runtime;
			if (first_valid < 0)
				first_valid = i;
			last_valid = i;
			valid_intervals++;
			// the valid intervals should be continuous, if there is a gap the average is used instead
		}
		else
		{
			intervals[i] = 0;
		}
	}

	if (valid_intervals < 2 || first_valid < 0) // not enough data
	{
		LOG_WRN("Not enough data to calculate discharge curve");
		return;
	}

	memset(curve, 0, sizeof(curve));

	int32_t lo_cal = (first_valid > 0) ? default_battery_pptt_curve[first_valid - 1] : 0;
	int32_t hi_cal = (last_valid < 17) ? default_battery_pptt_curve[last_valid] : 10000;
	int32_t cal_span = hi_cal - lo_cal;

	if (cal_span <= 0)
	{
		LOG_ERR("Invalid discharge curve span");
		return;
	}

	uint64_t average_runtime = curve_runtime / valid_intervals;
	curve_runtime += average_runtime * (last_valid + 1 - first_valid - valid_intervals);

	uint64_t runtime = 0;
	for (int32_t i = first_valid; i < last_valid; i++)
	{
		runtime += intervals[i] ? intervals[i] : average_runtime;
		int32_t curve_point = (int32_t)(runtime * (uint64_t)cal_span / curve_runtime) + lo_cal;
		curve[i] = (int16_t)curve_point;
#if DEBUG
		LOG_DBG("Map %5.2f%% -> %5.2f%%, %llu us", (i + 1) * 5.0, (double)curve[i] / 100.0, k_ticks_to_us_floor64(intervals[i]));
#endif
	}

	sys_write(BATT_STATS_CURVE_ID, retained->battery_pptt_curve, curve, sizeof(curve));
	// sys_write updates the retained curve even if flash persistence fails.
	valid_cache_mask &= (uint8_t)~(BATTERY_CACHE_REMAINING_TIME_ESTIMATE | BATTERY_CACHE_CALIBRATED_PPTT);
}

static int16_t apply_curve(int16_t pptt)
{
	if (!battery_pptt_is_valid(pptt))
		return -1;

	uint8_t interval_id = pptt / 500; // above point
	int32_t pb = (interval_id > 0 && interval_id < 19) ? get_battery_curve_point(interval_id - 1) : 0;
	pb = pb ? pb : interval_id * 500;
	int32_t pa = (interval_id < 18) ? get_battery_curve_point(interval_id) : 0;
	pa = pa ? pa : (interval_id + 1) * 500;
	if (pb < 0 || pa < 0 || pb > 10000 || pa > 10500 || pa < pb)
	{
		LOG_ERR("Invalid curve");
		return pptt;
	}
	int32_t calibrated_pptt = (int32_t)(pptt % 500) * (pa - pb) / 500 + pb;
	return (int16_t)calibrated_pptt;
}

static int last_mV = -1;
static int last_unplugged_mV = -1;
static int16_t last_unplugged_pptt = -1;
static uint64_t last_unplugged_time = 0;
static uint64_t last_unplugged_runtime = 0;

static int16_t last_saved_pptt = -1;
static uint64_t last_saved_time = 0;

void sys_update_battery_tracker_voltage(int mV, bool plugged)
{
	k_mutex_lock(&battery_tracker_lock, K_FOREVER);
	last_mV = mV;
	if (!plugged)
	{
		last_unplugged_mV = mV;
		last_unplugged_time = k_uptime_ticks();
	}
	k_mutex_unlock(&battery_tracker_lock);
}

// Check if tracker state is valid (properly initialized)
static bool is_tracker_valid(void)
{
	// Tracker is valid if max_battery_pptt is a reasonable battery percentage (0-100%)
	return retained->max_battery_pptt >= 0 && retained->max_battery_pptt <= 10000;
}

static bool startup_soc_rebound(int16_t pptt, bool plugged, int16_t *filtered_pptt)
{
	static bool seen;
	static uint64_t deadline;
	bool elevated = !plugged && is_tracker_valid() && pptt > retained->min_battery_pptt + 100;
	uint64_t now = k_uptime_ticks();
	if (!seen && elevated)
	{
		// Give retained SOC a full sample window under the wake load.
		deadline = now + (uint64_t)CONFIG_SYS_CLOCK_TICKS_PER_SEC * BATTERY_ANOMALY_CONFIRM_S;
	}
	seen = true;
	if (!plugged && deadline)
	{
		// On settling, keep normal hysteresis but forget the elevated wake reading.
		*filtered_pptt = elevated ? pptt : MAX(pptt, MIN(*filtered_pptt, retained->min_battery_pptt));
	}
	if (!elevated || now >= deadline)
		deadline = 0;
	return deadline != 0;
}

int16_t sys_update_filtered_battery_tracker(int16_t pptt, int16_t unhysteretic_pptt, bool plugged)
{
	k_mutex_lock(&battery_tracker_lock, K_FOREVER);
	LOG_DBG("sys_update_battery_tracker: pptt=%.2f%%, plugged=%d, tracker_valid=%d",
		(double)pptt / 100.0, plugged, is_tracker_valid());

	if (plugged)
	{
		last_saved_pptt = -1; // reset saved pptt
	}

	// Skip update if pptt is invalid (not yet read from ADC)
	if (!battery_pptt_is_valid(pptt))
	{
		LOG_DBG("Skipping battery tracker update: pptt=%d (invalid)", pptt);
		k_mutex_unlock(&battery_tracker_lock);
		return pptt;
	}

	bool rebound = startup_soc_rebound(unhysteretic_pptt, plugged, &pptt);
	uint64_t now = k_uptime_ticks();

	if (!plugged)
	{
		if (last_unplugged_pptt != pptt)
			valid_cache_mask &= (uint8_t)~BATTERY_CACHE_REMAINING_TIME_ESTIMATE; // invalidate remaining runtime (pptt changed)
		last_unplugged_pptt = pptt;
		last_unplugged_time = now;
		if (!rebound && last_saved_pptt == -1)
		{
			last_saved_pptt = pptt;
			last_saved_time = now;
		}
	}

	// Handle tracker state transitions
	if (plugged)
	{
		// When plugged in with valid tracker data, save statistics and reset
		if (is_tracker_valid())
		{
			LOG_INF("Tracker reset (charging)");
			retry_interval();
			update_statistics();
			reset_tracker(-1);
			update_curve(); // recalculate curve for next discharge
		}
		clear_pending_anomaly();
		// If not valid, just stay in uninitialized state (will init when unplugged)
	}
	else if (!is_tracker_valid())
	{
		// Unplugged with invalid/uninitialized tracker - initialize it
		LOG_INF("Tracker initialized: %.2f%%", (double)pptt / 100.0);
		reset_tracker(pptt);
	}
	else if (rebound)
	{
		if (soc_is_rebound_anomaly(pptt, retained->min_battery_pptt))
			(void)confirm_anomaly(BATTERY_ANOMALY_REBOUND, now);
		else
			clear_pending_anomaly();
		update_runtime();
	}
	else
	{
		// Normal unplugged operation with valid tracker (pptt already validated >= 0)
		if (soc_is_drop_anomaly(pptt, retained->min_battery_pptt)) // discharge (caused by long shutdown) event
		{
			if (confirm_anomaly(BATTERY_ANOMALY_DROP, now))
			{
				LOG_WRN("Unaccounted change to battery SOC: %.2f%% (min) -> %.2f%%", (double)retained->min_battery_pptt / 100.0, (double)pptt / 100.0);
				update_statistics();
				reset_tracker(pptt);
			}
			else
			{
				update_runtime();
			}
		}
		else if (soc_is_rebound_anomaly(pptt, retained->min_battery_pptt)) // possible charge (should not happen!) event
		{
			if (confirm_anomaly(BATTERY_ANOMALY_REBOUND, now))
			{
				LOG_ERR("Abnormal change to battery SOC: %.2f%% (min) -> %.2f%%", (double)retained->min_battery_pptt / 100.0, (double)pptt / 100.0);
				update_statistics();
				reset_tracker(pptt);
				update_curve(); // it is also possible for a device to have no usable charge indicators
			}
			else
			{
				update_runtime();
			}
		}
		else if (last_saved_pptt != -1 && pptt < retained->min_battery_pptt
			&& pptt < last_saved_pptt - 100
			&& now - last_saved_time <= (uint64_t)CONFIG_SYS_CLOCK_TICKS_PER_SEC * 60) // rapid "discharge" (ex. after unplugging)
		{
			clear_pending_anomaly();
			uint64_t delta = k_ticks_to_us_floor64(now - last_saved_time);
			LOG_INF("Rapid SOC change: %.2f%%/min (%.2f%% -> %.2f%% in %llu us)", (double)(pptt - last_saved_pptt) / 100.0 / ((double)delta / 60000000), (double)last_saved_pptt / 100.0, (double)pptt / 100.0, delta);
			update_statistics();
			reset_tracker(pptt);
			last_saved_pptt = pptt; // reset saved pptt
			last_saved_time = now;
		}
		else
		{
			clear_pending_anomaly();
			update_tracker(pptt);
		}
	}

	if (!plugged)
		last_unplugged_runtime = retained->battery_runtime_sum;
	retained_update();
	k_mutex_unlock(&battery_tracker_lock);
	return pptt;
}

void sys_update_battery_tracker(int16_t pptt, bool plugged)
{
	sys_update_filtered_battery_tracker(pptt, pptt, plugged);
}

static int16_t last_pptt = -1;
static int16_t last_calibrated_battery_pptt = -1;

int16_t sys_get_calibrated_battery_pptt(int16_t pptt)
{
	if (!battery_pptt_is_valid(pptt))
		return -1;

	k_mutex_lock(&battery_tracker_lock, K_FOREVER);
	if (!(valid_cache_mask & BATTERY_CACHE_CALIBRATED_PPTT) || pptt != last_pptt)
	{
		last_pptt = pptt;
		last_calibrated_battery_pptt = apply_curve(pptt);
		valid_cache_mask |= BATTERY_CACHE_CALIBRATED_PPTT;
	}
	int16_t calibrated = last_calibrated_battery_pptt;
	k_mutex_unlock(&battery_tracker_lock);
	return calibrated;
}

int sys_get_battery_mV(void)
{
	k_mutex_lock(&battery_tracker_lock, K_FOREVER);
	int mv = last_mV;
	k_mutex_unlock(&battery_tracker_lock);
	return mv;
}

int sys_get_valid_battery_mV(void)
{
	k_mutex_lock(&battery_tracker_lock, K_FOREVER);
	int mv = last_unplugged_mV;
	k_mutex_unlock(&battery_tracker_lock);
	return mv > 1500 && mv <= 6000 ? mv : -1;
}

int16_t sys_get_valid_battery_pptt(void)
{
	k_mutex_lock(&battery_tracker_lock, K_FOREVER);
	int16_t pptt = last_unplugged_pptt;
	k_mutex_unlock(&battery_tracker_lock);
	return pptt;
}

uint64_t sys_get_last_unplugged_time(void)
{
	k_mutex_lock(&battery_tracker_lock, K_FOREVER);
	uint64_t time = last_unplugged_time;
	k_mutex_unlock(&battery_tracker_lock);
	return time;
}

static uint64_t get_runtime_estimate(uint64_t (*cb)(uint8_t, uint64_t *),
				    uint8_t cache_bit, uint64_t *cache)
{
	k_mutex_lock(&battery_tracker_lock, K_FOREVER);
	if (!(valid_cache_mask & cache_bit))
	{
		*cache = extrapolate_runtime(cb, 0);
		valid_cache_mask |= cache_bit;
	}
	uint64_t result = *cache;
	k_mutex_unlock(&battery_tracker_lock);
	return result;
}

uint64_t sys_get_battery_runtime_estimate(void)
{
	static uint64_t runtime = 0;

	return get_runtime_estimate(cb_runtime_avg, BATTERY_CACHE_RUNTIME_ESTIMATE, &runtime);
}

uint64_t sys_get_battery_runtime_min_estimate(void)
{
	static uint64_t runtime = 0;

	return get_runtime_estimate(cb_runtime_min, BATTERY_CACHE_RUNTIME_MIN_ESTIMATE, &runtime);
}

uint64_t sys_get_battery_runtime_max_estimate(void)
{
	static uint64_t runtime = 0;

	return get_runtime_estimate(cb_runtime_max, BATTERY_CACHE_RUNTIME_MAX_ESTIMATE, &runtime);
}

static uint64_t get_remaining_time_estimate(void)
{
	static uint64_t result = 0;

	if (last_unplugged_runtime <= CONFIG_SYS_CLOCK_TICKS_PER_SEC * 60)
		return 0; // SOC may not be valid yet.
	if (valid_cache_mask & BATTERY_CACHE_REMAINING_TIME_ESTIMATE)
		return result;

	int16_t pptt = last_unplugged_pptt;
	if (pptt < 0)
		return 0; // no valid pptt

	uint8_t full_intervals = pptt / 500;
	if (full_intervals > 19)
		full_intervals = 19;

	uint32_t mask = 0;
	for (uint8_t i = 0; i < full_intervals; i++)
		mask |= (1U << i);

	result = (full_intervals > 0) ? extrapolate_runtime(cb_runtime_avg, mask) : 0;

	uint16_t partial_pptt = (uint16_t)(pptt % 500);
	if (partial_pptt > 0 && full_intervals < 19)
	{
		uint64_t interval_runtime = extrapolate_interval_runtime(cb_runtime_avg, full_intervals);
		result += interval_runtime * partial_pptt / 500;
	}

	LOG_DBG("Remaining: raw=%.2f%%, full_intervals=%u, %llu us",
		(double)pptt / 100.0, full_intervals,
		k_ticks_to_us_floor64(result));

	valid_cache_mask |= BATTERY_CACHE_REMAINING_TIME_ESTIMATE;
	return result;
}

uint64_t sys_get_battery_remaining_time_estimate(void)
{
	k_mutex_lock(&battery_tracker_lock, K_FOREVER);
	uint64_t result = get_remaining_time_estimate();
	k_mutex_unlock(&battery_tracker_lock);
	return result;
}

// LSB is 1/20 cycles
uint32_t sys_get_battery_cycles(void)
{
	static uint32_t cycles = 0;

	k_mutex_lock(&battery_tracker_lock, K_FOREVER);
	if (!(valid_cache_mask & BATTERY_CACHE_CYCLES))
	{
		cycles = 0;
		for (uint8_t i = 0; i < 19; i++)
		{
			struct battery_tracker_interval interval;
			sys_read(BATT_STATS_INTERVAL_0 + i, &interval, sizeof(interval));
			cycles += interval.cycles;
		}
		valid_cache_mask |= BATTERY_CACHE_CYCLES;
	}

	uint32_t result = cycles;
	k_mutex_unlock(&battery_tracker_lock);
	return result;
}

// LSB is 5% intervals
uint8_t sys_get_battery_calibration_coverage(void)
{
	static uint8_t valid_intervals = 0;

	k_mutex_lock(&battery_tracker_lock, K_FOREVER);
	if (!(valid_cache_mask & BATTERY_CACHE_CALIBRATION_COVERAGE))
	{
		valid_intervals = 0;
		for (uint8_t i = 0; i < 19; i++)
		{
			struct battery_tracker_interval interval;
			sys_read(BATT_STATS_INTERVAL_0 + i, &interval, sizeof(interval));
			if (interval.cycles > 0)
				valid_intervals++;
		}
		valid_cache_mask |= BATTERY_CACHE_CALIBRATION_COVERAGE;
	}

	uint8_t result = valid_intervals;
	k_mutex_unlock(&battery_tracker_lock);
	return result;
}

int16_t sys_get_calibrated_battery_range_min_pptt(void)
{
	int16_t pptt = -1;
	k_mutex_lock(&battery_tracker_lock, K_FOREVER);
	for (uint8_t i = 0; i < 18; i++)
	{
		if (retained->battery_pptt_curve[i] > 0)
		{
			pptt = (int16_t)(i * 500);
			break;
		}
	}
	k_mutex_unlock(&battery_tracker_lock);
	return pptt;
}

int16_t sys_get_calibrated_battery_range_max_pptt(void)
{
	int16_t pptt = -1;
	k_mutex_lock(&battery_tracker_lock, K_FOREVER);
	for (int8_t i = 17; i >= 0; i--)
	{
		if (retained->battery_pptt_curve[i] > 0)
		{
			pptt = (int16_t)((i + 2) * 500);
			break;
		}
	}
	k_mutex_unlock(&battery_tracker_lock);
	return pptt;
}

int16_t sys_get_last_cycle_min_pptt(void)
{
	struct battery_tracker tracker = {0};
	sys_read(BATT_STATS_LAST_RUN_ID, &tracker, sizeof(tracker));
	if (tracker.last_min_battery_pptt < 0)
		return -1;
	return tracker.last_min_battery_pptt;
}

int16_t sys_get_last_cycle_max_pptt(void)
{
	struct battery_tracker tracker = {0};
	sys_read(BATT_STATS_LAST_RUN_ID, &tracker, sizeof(tracker));
	if (tracker.last_max_battery_pptt < 0)
		return -1;
	return tracker.last_max_battery_pptt;
}

uint64_t sys_get_last_cycle_runtime(void)
{
	struct battery_tracker tracker = {0};
	sys_read(BATT_STATS_LAST_RUN_ID, &tracker, sizeof(tracker));
	return tracker.last_battery_runtime;
}

static void invalidate_tracker_history(void)
{
	valid_cache_mask = 0;
	last_unplugged_runtime = 0;
	last_saved_pptt = -1;
	clear_pending_anomaly();
}

void sys_battery_full_reset_begin(void)
{
	k_mutex_lock(&battery_tracker_lock, K_FOREVER);
}

void sys_battery_full_reset_end(bool cleared)
{
	if (cleared)
		invalidate_tracker_history();
	k_mutex_unlock(&battery_tracker_lock);
}

int sys_reset_battery_tracker(void)
{
	k_mutex_lock(&battery_tracker_lock, K_FOREVER);

	reset_tracker(-1);
	struct battery_tracker tracker = {0};
	int result = sys_write(BATT_STATS_LAST_RUN_ID, NULL, &tracker, sizeof(tracker));
	for (uint8_t i = 0; i < 19; i++)
	{
		struct battery_tracker_interval interval = {0};
		int err = sys_write(BATT_STATS_INTERVAL_0 + i, NULL, &interval, sizeof(interval));
		if (err && !result) result = err;
	}
	int16_t curve[18] = {0};
	int curve_err = sys_write(BATT_STATS_CURVE_ID, retained->battery_pptt_curve, curve, sizeof(curve));
	if (curve_err && !result) result = curve_err;
	invalidate_tracker_history();
	k_mutex_unlock(&battery_tracker_lock);
	if (!result)
		LOG_INF("Battery tracker reset");
	led_request_event(LED_OWNER_POWER, led_request_id(), led_event_id(), result ? LED_PARTIAL : LED_SUCCESS);
	return result;
}

void sys_print_battery_tracker_debug(void)
{
	int16_t max_pptt, min_pptt, saved_pptt, unplugged_pptt;
	int16_t curve[18];
	uint64_t runtime_sum, runtime_saved, averages[19] = {0};
	uint16_t cycles[19];
	k_mutex_lock(&battery_tracker_lock, K_FOREVER);
	max_pptt = retained->max_battery_pptt;
	min_pptt = retained->min_battery_pptt;
	saved_pptt = retained->battery_pptt_saved;
	runtime_sum = retained->battery_runtime_sum;
	runtime_saved = retained->battery_runtime_saved;
	unplugged_pptt = last_unplugged_pptt;
	memcpy(curve, retained->battery_pptt_curve, sizeof(curve));
	for (uint8_t i = 0; i < ARRAY_SIZE(cycles); i++)
	{
		struct battery_tracker_interval interval;
		sys_read(BATT_STATS_INTERVAL_0 + i, &interval, sizeof(interval));
		cycles[i] = interval.cycles;
		if (interval.cycles)
			averages[i] = interval.runtime / interval.cycles;
	}
	k_mutex_unlock(&battery_tracker_lock);

	printk("\n=== Battery Tracker Debug ===\n");

	bool valid = battery_pptt_is_valid(max_pptt);
	printk("Tracker state: %s\n", valid ? "VALID" : "NOT INITIALIZED");

	printk("\nRetained data:\n");
	if (!battery_pptt_is_valid(max_pptt))
		printk("  max_battery_pptt: INVALID (%d)\n", max_pptt);
	else
		printk("  max_battery_pptt: %.2f%%\n", (double)max_pptt / 100.0);

	if (!battery_pptt_is_valid(min_pptt))
		printk("  min_battery_pptt: INVALID (%d)\n", min_pptt);
	else
		printk("  min_battery_pptt: %.2f%%\n", (double)min_pptt / 100.0);

	if (!battery_pptt_is_valid(saved_pptt))
		printk("  battery_pptt_saved: INVALID (%d)\n", saved_pptt);
	else
		printk("  battery_pptt_saved: %.2f%%\n", (double)saved_pptt / 100.0);

	printk("  battery_runtime_sum: %llu us\n", k_ticks_to_us_floor64(runtime_sum));
	if (runtime_saved == UINT64_MAX)
		printk("  battery_runtime_saved: no interval start\n");
	else
		printk("  battery_runtime_saved: %llu us\n", k_ticks_to_us_floor64(runtime_saved));

	printk("\nCurrent session:\n");
	printk("  last_unplugged_pptt: %.2f%%\n", (double)unplugged_pptt / 100.0);

	if (runtime_saved == UINT64_MAX)
		printk("  Waiting for next interval start at: %.2f%%\n", (double)(saved_pptt - 500) / 100.0);
	else if (valid)
	{
		// Calculate current interval progress
		uint64_t current_interval_runtime = runtime_sum - runtime_saved;
		printk("  current_interval_runtime: %llu us (need 5 min active time min)\n",
			k_ticks_to_us_floor64(current_interval_runtime));

		// Show what's needed to record next interval
		int32_t next_interval_pptt = (int32_t)saved_pptt - 500;
		int32_t valid_below_pptt = (int32_t)max_pptt - 800;
		printk("  next_interval triggers at: %.2f%% (valid if <= %.2f%%)\n",
			(double)next_interval_pptt / 100.0,
			(double)valid_below_pptt / 100.0);
	}

	printk("\nInterval data from NVS:\n");
	uint8_t valid_count = 0;
	for (uint8_t i = 0; i < ARRAY_SIZE(cycles); i++)
	{
		if (cycles[i] > 0)
		{
			printk("  Interval %u (%.0f%%-%.0f%%): %u cycles, avg %llu us\n",
				i, (double)(i + 1) * 5.0, (double)i * 5.0,
				cycles[i], k_ticks_to_us_floor64(averages[i]));
			valid_count++;
		}
	}
	if (valid_count == 0)
	{
		printk("  No interval data recorded yet\n");
	}

	printk("\nCalibration curve:\n");
	bool has_curve = false;
	for (uint8_t i = 0; i < 18; i++)
	{
		bool learned = curve[i] > 0;
		int32_t point = learned ? curve[i] : default_battery_pptt_curve[i];
		printk("  %.0f%% -> %.2f%%%s\n", (double)(i + 1) * 5.0,
			(double)point / 100.0, learned ? "" : " (default)");
		if (learned)
			has_curve = true;
	}
	if (!has_curve)
		printk("  (No learned data yet, all defaults)\n");
	printk("==============================\n");
}
