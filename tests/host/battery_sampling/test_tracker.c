#include <assert.h>
#include <errno.h>
#include <ctype.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "system/battery.h"

#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define MAX(a, b) ((a) > (b) ? (a) : (b))
#define MIN(a, b) ((a) < (b) ? (a) : (b))
#define CONFIG_SYS_CLOCK_TICKS_PER_SEC 1000
#define BATT_STATS_INTERVAL_0 0
#define BATT_STATS_LAST_RUN_ID 19
#define BATT_STATS_CURVE_ID 20
#define LOG_MODULE_REGISTER(...)
#define LOG_LEVEL_INF 0
/* Evaluate arguments, without imposing host printf ABI on Zephyr formats. */
static void log_message(const char *format, ...) { (void)format; }
#define LOG_INF(...) log_message(__VA_ARGS__)
#define LOG_ERR(...) log_message(__VA_ARGS__)
#define LOG_WRN(...) log_message(__VA_ARGS__)
#define LOG_DBG(...) log_message(__VA_ARGS__)
static void console_printk(const char *format, ...);
#define printk(...) console_printk(__VA_ARGS__)
#define LED_OWNER_POWER 0
#define LED_INPUT_ACK 1
#define LED_PARTIAL 2
#define LED_SUCCESS 3
static int led_request_id(void) { return 0; }
static int led_event_id(void) { return 0; }
static void led_request_event(int owner, int request, int event, int input)
{ (void)owner; (void)request; (void)event; (void)input; }

static struct {
    int16_t battery_pptt_curve[18];
    int16_t max_battery_pptt, min_battery_pptt, battery_pptt_saved;
    uint64_t battery_runtime_sum, battery_runtime_saved, battery_uptime_latest;
    uint64_t battery_interval_pending_runtime;
} retained_data, *const retained = &retained_data;
static uint64_t ticks;
static uint64_t k_uptime_ticks(void) { return ticks; }
static unsigned long long k_ticks_to_us_floor64(uint64_t value) { return value * 1000; }
static void retained_update(void) {}
#define K_FOREVER 0
struct k_mutex { bool held; };
#define K_MUTEX_DEFINE(name) struct k_mutex name
static void k_mutex_lock(struct k_mutex *mutex, int timeout)
{
    assert(!mutex->held && timeout == K_FOREVER);
    mutex->held = true;
}
static void k_mutex_unlock(struct k_mutex *mutex)
{
    assert(mutex->held);
    mutex->held = false;
}
static unsigned char storage[21][64];
static int write_error, write_calls, read_error, read_error_id = -1;
static int sys_read_status(uint16_t id, void *data, size_t len)
{
    assert(id < ARRAY_SIZE(storage) && len <= sizeof(storage[0]));
    if (read_error && (read_error_id < 0 || id == (uint16_t)read_error_id)) {
        memset(data, 0, len);
        return read_error;
    }
    memcpy(data, storage[id], len);
    return 0;
}
static void sys_read(uint16_t id, void *data, size_t len)
{
    (void)sys_read_status(id, data, len);
}
static int sys_write(uint16_t id, void *retained_ptr, const void *data, size_t len)
{
    assert(id < ARRAY_SIZE(storage) && len <= sizeof(storage[0]));
    write_calls++;
    /* Match the eager storage contract: retained RAM changes even on failure. */
    if (retained_ptr) memcpy(retained_ptr, data, len);
    if (write_error) return write_error;
    memcpy(storage[id], data, len);
    return 0;
}
/* A baseline heap request fails the behavior test, rather than being silently mocked. */
static void *forbidden_alloc(size_t size) __attribute__((unused));
static void *forbidden_alloc(size_t size) { (void)size; assert(!"curve allocated heap"); return NULL; }
#define k_malloc forbidden_alloc
#define k_free free
#include "production.inc"

#define DT_NODE_HAS_STATUS(node, status) 0
#define NRFX_ABS(value) abs(value)
#define SYS_STATUS_PLUGGED 0
static void set_status(int status, bool enabled) { (void)status; (void)enabled; }
struct k_spinlock { bool held; };
typedef int k_spinlock_key_t;
static k_spinlock_key_t k_spin_lock(struct k_spinlock *lock)
{
    assert(!lock->held);
    lock->held = true;
    return 0;
}
static void k_spin_unlock(struct k_spinlock *lock, k_spinlock_key_t key)
{
    assert(lock->held && key == 0);
    lock->held = false;
}
#define last_pptt filter_last_pptt
#include "filter.inc"
#undef last_pptt
#include "mapping.inc"

static char console_output[4096];
static size_t console_length;
static void console_printk(const char *format, ...)
{
    va_list args;
    va_start(args, format);
    int written = vsnprintf(console_output + console_length,
                            sizeof(console_output) - console_length, format, args);
    va_end(args);
    assert(written >= 0 && (size_t)written < sizeof(console_output) - console_length);
    console_length += (size_t)written;
}
#include "console.inc"
#undef printk

static void assert_battery_rendering(int expected_mV, int16_t expected_pptt)
{
    assert(sys_get_valid_battery_mV() == expected_mV);
    assert(sys_get_valid_battery_pptt() == expected_pptt);
    void (*const renderers[])(void) = {print_battery, print_battery_tracker};
    for (size_t renderer = 0; renderer < ARRAY_SIZE(renderers); renderer++) {
        console_length = 0;
        console_output[0] = '\0';
        renderers[renderer]();
        char *line = strstr(console_output, "Battery:");
        assert(line && (line == console_output || line[-1] == '\n'));
        char *end = strchr(line, '\n');
        assert(end);
        *end = '\0';
        /* Calibration and cycle percentages elsewhere are not battery SOC. */
        unsigned percentages = 0;
        for (char *cursor = line; *cursor;) {
            if (isdigit((unsigned char)*cursor) || *cursor == '-' || *cursor == '+') {
                char *number_end;
                double value = strtod(cursor, &number_end);
                if (number_end != cursor) {
                    if (*number_end == '%') {
                        assert(expected_pptt >= 0);
                        assert(value >= 0.0 && value <= 100.0);
                        if (expected_pptt == 0)
                            assert(value == 0.0);
                        else
                            assert(value > 0.0);
                        if (percentages > 0)
                            assert(value == (double)expected_pptt / 100.0);
                        percentages++;
                    }
                    cursor = number_end;
                    continue;
                }
            }
            cursor++;
        }
        if (expected_pptt < 0) {
            assert(!strchr(line, '%'));
        } else {
            assert(percentages == (renderer == 0 ? 1U : 2U));
        }
        if (expected_mV > 0 && (expected_pptt < 0 || renderer == 1)) {
            char voltage[32];
            snprintf(voltage, sizeof(voltage), "%d mV", expected_mV);
            assert(strstr(line, voltage));
        } else if (expected_mV < 0) {
            assert(!strstr(line, " mV"));
        }
    }
}

static void console_scenario(void)
{
    /* Cold USB boot must not turn charged USB-side measurements into battery SOC. */
    ticks = 1000;
    sys_update_battery_tracker_voltage(4300, true);
    sys_update_battery_tracker(10000, true);
    assert(sys_get_battery_mV() == 4300);
    assert_battery_rendering(-1, -1);

    /* Voltage can settle before the SOC filter produces its first valid sample. */
    ticks += 1000;
    sys_update_battery_tracker_voltage(4211, false);
    sys_update_battery_tracker(-1, false);
    assert(sys_get_battery_mV() == 4211);
    assert_battery_rendering(4211, -1);

    /* Replug holds the last unplugged voltage, without inventing its missing SOC. */
    ticks += 1000;
    sys_update_battery_tracker_voltage(4350, true);
    sys_update_battery_tracker(10000, true);
    assert(sys_get_battery_mV() == 4350);
    assert_battery_rendering(4211, -1);

    ticks += 1000;
    sys_update_battery_tracker_voltage(3900, false);
    sys_update_battery_tracker(7500, false);
    assert_battery_rendering(3900, 7500);

    /* Real empty-battery SOC is valid and must not be hidden with the sentinel. */
    ticks += 1000;
    sys_update_battery_tracker_voltage(3000, false);
    sys_update_battery_tracker(0, false);
    assert_battery_rendering(3000, 0);
}

static struct battery_tracker_interval interval(unsigned id)
{
    struct battery_tracker_interval result;
    sys_read(id, &result, sizeof(result));
    return result;
}
static void seed(unsigned id, uint64_t runtime)
{
    struct battery_tracker_interval value = {
        .cycles = 1, .runtime = runtime, .runtime_min = runtime, .runtime_max = runtime,
    };
    memcpy(storage[id], &value, sizeof(value));
}
static void seed_minmax(unsigned id, uint16_t cycles, uint64_t runtime, uint64_t rmin, uint64_t rmax)
{
    struct battery_tracker_interval value = {
        .cycles = cycles, .runtime = runtime, .runtime_min = rmin, .runtime_max = rmax,
    };
    memcpy(storage[id], &value, sizeof(value));
}
static void seed_uniform(unsigned first, unsigned last, uint64_t ticks_per_pptt)
{
    for (unsigned i = first; i <= last; ++i)
        seed(i, (uint64_t)get_interval_span((uint8_t)i) * ticks_per_pptt);
}
static void set_curve(const int16_t *values, unsigned first, unsigned count)
{
    memset(retained->battery_pptt_curve, 0, sizeof(retained->battery_pptt_curve));
    memcpy(&retained->battery_pptt_curve[first], values, count * sizeof(values[0]));
}
/* Track a valid SOC for longer than the 60 s remaining-time warmup. */
static void settle_unplugged(int16_t pptt)
{
    retained->max_battery_pptt = -1;
    ticks += 1000;
    sys_update_battery_tracker(pptt, false);
    ticks += 61000;
    sys_update_battery_tracker(pptt, false);
}
static void hold_pptt(int16_t pptt, int steps)
{
    for (int i = 0; i < steps; ++i) {
        ticks += 500;
        sys_update_battery_tracker(pptt, false);
    }
}
static void setup_discharge(void)
{
    retained->max_battery_pptt = 10000;
    retained->min_battery_pptt = 9000;
    retained->battery_pptt_saved = 9500;
    retained->battery_runtime_saved = 10000;
    retained->battery_runtime_sum = 10000;
    ticks = 300000;
}

static void feed_voltage(int mv)
{
    ticks += 500;
    power_battery_feed_and_track(true, false, battery_level_pptt(mv, levels), true, mv);
}

static void feed_window(int mv)
{
    for (int i = 0; i < BATTERY_SAMPLES; ++i)
        feed_voltage(mv);
}

static void wom_sleep(void)
{
    retained->max_battery_pptt = -1;
    assert(!power_battery_update_plugged_state(false, ticks));
    feed_window(3920);
    ticks += 61000;
    for (int mv = 3918; mv > 3895; mv -= 2)
        feed_voltage(mv);
    feed_window(3895);
    assert(power_battery_current_pptt() == 5656);
    assert(retained->min_battery_pptt == 5656 && retained->max_battery_pptt > 6000);
    assert(retained->battery_runtime_sum > 60000);
    sys_update_battery_tracker(power_battery_current_pptt(), false);
    retained->battery_uptime_latest = 0;
    assert(fwrite(retained, sizeof(*retained), 1, stdout) == 1);
}

static void wom_wake(const char *scenario)
{
    assert(fread(retained, sizeof(*retained), 1, stdin) == 1);
    uint64_t previous_runtime = retained->battery_runtime_sum;
    int16_t previous_max = retained->max_battery_pptt;
    bool persistent_charge = !strcmp(scenario, "wom_persistent");
    bool mild_rebound = !strcmp(scenario, "wom_rebound") || !strcmp(scenario, "wom_mild_persistent");
    bool rebound = persistent_charge || mild_rebound;
    int wake_mv = persistent_charge ? 3930 : (mild_rebound ? 3910 : 3901);
    assert(!power_battery_update_plugged_state(false, ticks));
    feed_window(wake_mv);
    int16_t wake_pptt = power_battery_current_pptt();
    assert(rebound ? wake_pptt > 5756 : wake_pptt == 5686);
    assert(retained->min_battery_pptt == 5656);
    assert(retained->battery_runtime_sum <= previous_runtime + ticks
        && retained->battery_runtime_sum + (uint64_t)CONFIG_SYS_CLOCK_TICKS_PER_SEC * BATTERY_TRACKER_IDLE_COMMIT_S
            > previous_runtime + ticks);

    if (persistent_charge) {
        /* Stay elevated through 17.0 s (14.5 s after first tracked sample at 2.5 s), then confirm at 17.5 s. */
        while (ticks < 17000)
            feed_voltage(wake_mv);
        assert(retained->max_battery_pptt == previous_max);
        assert(retained->battery_runtime_sum == previous_runtime + ticks);
        feed_voltage(wake_mv);
        assert(retained->max_battery_pptt == wake_pptt && retained->battery_runtime_sum == 0);
        return;
    }

    if (!strcmp(scenario, "wom_mild_persistent")) {
        /* A persistent +15 mV rebound stays below the charge threshold and settling back must not trigger rapid reset. */
        while (ticks < 20000)
            feed_voltage(wake_mv);
        assert(retained->max_battery_pptt == previous_max);
        assert(retained->min_battery_pptt == 5656);
        feed_window(3895);
        assert(power_battery_current_pptt() == 5656);
        assert(retained->max_battery_pptt == previous_max);
        assert(retained->min_battery_pptt == 5656);
        return;
    }

    feed_window(3895);
    assert(power_battery_current_pptt() == 5656);
    assert(retained->min_battery_pptt == 5656 && retained->max_battery_pptt == previous_max);
    assert(retained->battery_runtime_sum <= previous_runtime + ticks
        && retained->battery_runtime_sum + (uint64_t)CONFIG_SYS_CLOCK_TICKS_PER_SEC * BATTERY_TRACKER_IDLE_COMMIT_S
            > previous_runtime + ticks);
    if (!strcmp(scenario, "wom_small")) {
        sys_update_battery_tracker(power_battery_current_pptt(), false);
        assert(retained->battery_runtime_sum == previous_runtime + ticks);
    }

    if (!strcmp(scenario, "wom_rapid")) {
        feed_window(3891);
        assert(power_battery_current_pptt() == 5568);
        assert(retained->min_battery_pptt == 5568);
        assert(retained->max_battery_pptt < 5586 && retained->max_battery_pptt >= 5568);
        assert(retained->battery_runtime_sum < ticks);
    }
}

static int real_soc_to_buck_mv(int32_t real_pptt)
{
    static const int32_t cal_pts[21] = {
        0, 500, 1000, 1700, 2500, 4000, 5400, 5800, 6200, 6600,
        6900, 7300, 7600, 7900, 8200, 8500, 8700, 9000, 9200, 9500, 10000
    };
    static const int32_t raw_pts[21] = {
        0, 500, 1000, 1500, 2000, 2500, 3000, 3500, 4000, 4500,
        5000, 5500, 6000, 6500, 7000, 7500, 8000, 8500, 9000, 9500, 10000
    };
    int32_t raw = 10000;
    for (size_t i = 1; i < ARRAY_SIZE(cal_pts); ++i) {
        if (real_pptt <= cal_pts[i]) {
            raw = raw_pts[i - 1] + (raw_pts[i] - raw_pts[i - 1])
                * (real_pptt - cal_pts[i - 1]) / (cal_pts[i] - cal_pts[i - 1]);
            break;
        }
    }
    for (size_t i = 1; i < ARRAY_SIZE(levels); ++i) {
        if (raw >= (int32_t)levels[i].lvl_pptt) {
            return (int)levels[i].lvl_mV + (int)((levels[i - 1].lvl_mV - levels[i].lvl_mV)
                * (raw - (int32_t)levels[i].lvl_pptt)
                / (int32_t)(levels[i - 1].lvl_pptt - levels[i].lvl_pptt));
        }
    }
    return (int)levels[ARRAY_SIZE(levels) - 1].lvl_mV;
}
int main(int argc, char **argv)
{
    assert(argc == 2);
    if (!strcmp(argv[1], "wom_sleep")) {
        wom_sleep();
        return 0;
    } else if (!strncmp(argv[1], "wom_", 4)) {
        wom_wake(argv[1]);
    } else if (!strcmp(argv[1], "console")) {
        console_scenario();
    } else if (!strcmp(argv[1], "retry")) {
        setup_discharge();
        seed(18, 400000);
        for (int failure = 0; failure < 2; failure++) {
            write_error = failure ? -ENOSPC : -EIO;
            sys_update_battery_tracker(9000, false);
            assert(write_calls == failure + 1);
            assert(retained->battery_pptt_saved == 9500);
            assert(retained->battery_runtime_saved == 10000);
            assert(interval(18).cycles == 1 && interval(18).runtime == 400000);
            ticks += 1000;
        }
        write_error = 0;
        sys_update_battery_tracker(9000, false);
        assert(write_calls == 3);
        assert(retained->battery_pptt_saved == 9000);
        assert(retained->battery_runtime_saved == 310000);
        assert(interval(18).cycles == 2 && interval(18).runtime == 700000);
        sys_update_battery_tracker(9000, false);
        assert(write_calls == 3 && interval(18).cycles == 2);
    } else if (!strcmp(argv[1], "retry_crossed")) {
        setup_discharge();
        write_error = -EIO;
        sys_update_battery_tracker(9000, false);
        for (int pptt = 8950; pptt > 8500; pptt -= 50) {
            ticks += 30000;
            sys_update_battery_tracker(pptt, false);
        }
        assert(retained->battery_pptt_saved == 9500);
        assert(retained->battery_interval_pending_runtime == 300000);
        /* A warm reboot restarts the uptime clock, retaining the interval. */
        retained->battery_uptime_latest = 0;
        ticks = 0;
        last_saved_pptt = -1;
        write_error = 0;
        ticks += 30000;
        sys_update_battery_tracker(8500, false);
        assert(retained->battery_pptt_saved == 8500);
        assert(retained->battery_runtime_saved == 610000);
        assert(retained->battery_interval_pending_runtime == 0);
        assert(interval(18).cycles == 1 && interval(18).runtime == 300000);
        assert(interval(17).cycles == 1 && interval(17).runtime == 300000);
    } else if (!strcmp(argv[1], "retry_missed")) {
        setup_discharge();
        write_error = -EIO;
        sys_update_battery_tracker(9000, false);
        for (int pptt = 8950; pptt > 8200; pptt -= 50) {
            ticks += 30000;
            sys_update_battery_tracker(pptt, false);
        }
        write_error = 0;
        sys_update_battery_tracker(8200, false);
        assert(interval(18).cycles == 1 && interval(18).runtime == 300000);
        assert(interval(17).cycles == 0 && retained->battery_interval_pending_runtime == 0);
        sys_print_battery_tracker_debug();
        assert(strstr(console_output, "battery_runtime_saved: no interval start\n"));
        assert(strstr(console_output, "Waiting for next interval start at: 80.00%\n"));
        assert(!strstr(console_output, "current_interval_runtime:"));
        for (int pptt = 8150; pptt > 7950; pptt -= 50) {
            ticks += 100000;
            sys_update_battery_tracker(pptt, false);
        }
        assert(interval(16).cycles == 0);
        assert(retained->battery_pptt_saved == 8000);
        console_length = 0;
        sys_print_battery_tracker_debug();
        assert(strstr(console_output, "current_interval_runtime: 0 us"));
        for (int pptt = 7950; pptt >= 7500; pptt -= 50) {
            ticks += 33000;
            sys_update_battery_tracker(pptt, false);
        }
        assert(interval(15).cycles == 1 && interval(15).runtime == 330000);
        assert(interval(18).cycles == 1 && interval(17).cycles == 0 && interval(16).cycles == 0);
    } else if (!strcmp(argv[1], "retry_charge") || !strcmp(argv[1], "retry_charge_failure")
               || !strcmp(argv[1], "short_charge")) {
        setup_discharge();
        bool complete = strcmp(argv[1], "short_charge") != 0;
        if (!complete)
            ticks--;
        write_error = -EIO;
        sys_update_battery_tracker(9000, false);
        assert(write_calls == complete && interval(18).cycles == 0);
        bool recovered = strcmp(argv[1], "retry_charge_failure") != 0;
        write_error = recovered ? 0 : -EIO;
        ticks += 3500;
        sys_update_battery_tracker(9700, true);
        assert(write_calls == 1 + 2 * complete);
        assert(retained->min_battery_pptt == -1 && retained->battery_interval_pending_runtime == 0);
        assert(interval(18).cycles == (complete && recovered));
        assert(interval(18).runtime == ((complete && recovered) ? 300000 : 0));
        sys_update_battery_tracker(9700, true);
        assert(write_calls == 1 + 2 * complete);
    } else if (!strcmp(argv[1], "short")) {
        setup_discharge();
        ticks = 299999;
        sys_update_battery_tracker(9000, false);
        assert(write_calls == 0 && retained->battery_pptt_saved == 9500);
        ticks++;
        sys_update_battery_tracker(9000, false);
        assert(write_calls == 1 && retained->battery_pptt_saved == 9000);
    } else if (!strcmp(argv[1], "short_crossed")) {
        setup_discharge();
        ticks = 100000;
        last_saved_pptt = 9000;
        for (int pptt = 9000; pptt >= 8500; pptt -= 50) {
            sys_update_battery_tracker(pptt, false);
            ticks += 10000;
        }
        assert(write_calls == 0 && retained->battery_pptt_saved == 8500);
        for (int pptt = 8450; pptt >= 8000; pptt -= 50) {
            ticks += 30000;
            sys_update_battery_tracker(pptt, false);
        }
        assert(interval(16).cycles == 1 && interval(16).runtime == 310000);
        assert(retained->battery_pptt_saved == 8000);
    } else if (!strcmp(argv[1], "partial")) {
        setup_discharge();
        retained->min_battery_pptt = 9500;
        retained->battery_pptt_saved = 10000;
        sys_update_battery_tracker(9500, false);
        assert(write_calls == 0 && retained->battery_pptt_saved == 9500);
    } else if (!strncmp(argv[1], "rebound_", 8)) {
        retained->max_battery_pptt = 6000;
        retained->min_battery_pptt = 5555;
        retained->battery_pptt_saved = 6000;
        retained->battery_runtime_sum = 3600000;
        ticks = 2500;
        sys_update_battery_tracker(6100, false);
        assert(retained->min_battery_pptt == 5555 && retained->battery_runtime_sum == 3602500);
        ticks += 14500;
        if (!strcmp(argv[1], "rebound_charge")) {
            sys_update_battery_tracker(6100, true);
            assert(retained->min_battery_pptt == -1);
        } else if (!strcmp(argv[1], "rebound_transient")) {
            sys_update_battery_tracker(5555, false);
            ticks += 500;
            sys_update_battery_tracker(5480, false);
            assert(retained->min_battery_pptt == 5480 && retained->battery_runtime_sum == 3617500);
        } else {
            assert(!strcmp(argv[1], "rebound_persistent"));
            ticks -= 14500;
            hold_pptt(6100, 29);
            assert(retained->min_battery_pptt == 5555);
            hold_pptt(6100, 1);
            assert(retained->min_battery_pptt == 6100 && retained->battery_runtime_sum == 0);
        }
    } else if (!strcmp(argv[1], "noisy_discharge_buck")) {
        /* 36 h discharge (100% -> 10% real) with 5 s LED ripple, +-5 mV jitter,
         * slow +-8 mV temperature wave, and periodic -70 mV single-sample glitches. */
        retained->max_battery_pptt = -1;
        assert(!power_battery_update_plugged_state(false, ticks));
        uint32_t rng = 0x12345678u;
        const int total_steps = 36 * 3600 * 2;
        for (int step = 0; step < total_steps; ++step) {
            int32_t real_pptt = 10000 - (int32_t)((int64_t)step * 9000 / total_steps);
            int mv = real_soc_to_buck_mv(real_pptt);
            /* 12 mVpp 5 s square ripple matching LED_STYLE_BREATHE GPIO (4 s ON / 1 s OFF). */
            if ((step % 10) < 8)
                mv -= 12;
            /* Slow triangle temperature drift +-8 mV across the discharge. */
            int phase = (step / 2) % 86400;
            int drift = phase < 43200 ? (phase * 16 / 43200 - 8) : ((86400 - phase) * 16 / 43200 - 8);
            mv += drift;
            /* Deterministic pseudo-Gaussian jitter (~3.5 mV RMS) via sum of 3 uniforms. */
            int jitter = 0;
            for (int k = 0; k < 3; ++k) {
                rng = rng * 1664525u + 1013904223u;
                jitter += (int)((rng >> 24) % 9u) - 4;
            }
            mv += jitter / 2;
            /* Single-sample -70 mV ADC glitch every 1000 samples (~8 min). */
            if (step > 20 && (step % 1000) == 500)
                mv -= 70;
            feed_voltage(mv);
        }
        assert(retained->max_battery_pptt >= 9500);
        assert(retained->battery_runtime_sum >= (uint64_t)35 * 3600 * 1000);
        for (unsigned id = 3; id <= 18; ++id)
            assert(interval(id).cycles == 1);
        /* 36 h over 90% of real capacity: 40 h full, about 4 h left at 10%. */
        uint64_t full = sys_get_battery_runtime_estimate();
        uint64_t remaining = sys_get_battery_remaining_time_estimate();
        assert(full >= (uint64_t)36 * 3600 * 1000 && full <= (uint64_t)44 * 3600 * 1000);
        assert(remaining >= (uint64_t)25 * 360 * 1000 && remaining <= (uint64_t)55 * 360 * 1000);
    } else if (!strcmp(argv[1], "runtime_transient_anomaly")) {
        retained->max_battery_pptt = 7000;
        retained->min_battery_pptt = 6000;
        retained->battery_pptt_saved = 6500;
        retained->battery_runtime_sum = 3600000;
        ticks = 100000;
        sys_update_battery_tracker(6000, false);
        /* 10 s upward spike above rebound gate must not reset. */
        for (int i = 0; i < 20; ++i) {
            ticks += 500;
            sys_update_battery_tracker(6600, false);
        }
        assert(retained->max_battery_pptt == 7000 && retained->min_battery_pptt == 6000);
        ticks += 500;
        sys_update_battery_tracker(5990, false);
        assert(retained->max_battery_pptt == 7000 && retained->min_battery_pptt == 5990);
        /* 10 s downward load sag below drop gate must not reset. */
        for (int i = 0; i < 20; ++i) {
            ticks += 500;
            sys_update_battery_tracker(5550, false);
        }
        assert(retained->max_battery_pptt == 7000 && retained->min_battery_pptt == 5990);
        ticks += 500;
        sys_update_battery_tracker(5980, false);
        assert(retained->max_battery_pptt == 7000 && retained->min_battery_pptt == 5980);
        assert(retained->battery_runtime_sum == 3600000 + ticks);
    } else if (!strcmp(argv[1], "runtime_sustained_charge")) {
        retained->max_battery_pptt = 7500;
        retained->min_battery_pptt = 6000;
        retained->battery_pptt_saved = 6500;
        retained->battery_runtime_sum = 3600000;
        ticks = 100000;
        sys_update_battery_tracker(6000, false);
        hold_pptt(6600, 30);
        assert(retained->max_battery_pptt == 7500 && retained->min_battery_pptt == 6000);
        hold_pptt(6600, 1);
        assert(retained->max_battery_pptt == 6600 && retained->min_battery_pptt == 6600);
        assert(retained->battery_runtime_sum == 0);
        assert(sys_get_last_cycle_runtime() == 3600000 + ticks);
    } else if (!strcmp(argv[1], "runtime_sustained_drop")) {
        retained->max_battery_pptt = 7500;
        retained->min_battery_pptt = 6000;
        retained->battery_pptt_saved = 6500;
        retained->battery_runtime_sum = 3600000;
        ticks = 100000;
        sys_update_battery_tracker(6000, false);
        hold_pptt(5650, 30);
        assert(retained->max_battery_pptt == 7500 && retained->min_battery_pptt == 6000);
        hold_pptt(5650, 1);
        assert(retained->max_battery_pptt == 5650 && retained->min_battery_pptt == 5650);
        assert(retained->battery_runtime_sum == 0);
        assert(sys_get_last_cycle_runtime() == 3600000 + ticks);
    } else if (!strcmp(argv[1], "low_soc_rebound_parity")) {
        /* Below 30%, +200 raw (+560 cal > 300) still confirms a real charge reset,
         * while +80 raw stays inside the raw floor. */
        retained->max_battery_pptt = 4000;
        retained->min_battery_pptt = 2500;
        retained->battery_pptt_saved = 3000;
        retained->battery_runtime_sum = 3600000;
        ticks = 100000;
        sys_update_battery_tracker(2500, false);
        ticks += 20000;
        sys_update_battery_tracker(2580, false);
        assert(retained->max_battery_pptt == 4000 && retained->min_battery_pptt == 2500);
        hold_pptt(2700, 31);
        assert(retained->max_battery_pptt == 2700 && retained->min_battery_pptt == 2700);
        assert(retained->battery_runtime_sum == 0);
        assert(sys_get_last_cycle_runtime() == 3600000 + ticks);
    } else if (!strcmp(argv[1], "top_interval_extrapolation")) {
        /* Interval 18 (95%-90%) spans 300 cal pptt (95%-92%), not 800 (100%-92%).
         * 1.2 h over 3% implies a 40.0 h full runtime and smooth 95%-100% extrapolation. */
        const uint64_t ticks_per_pptt = 14400; /* 40 h = 144,000,000 ticks at 1000 Hz */
        seed(18, 300 * ticks_per_pptt);
        retained->max_battery_pptt = -1;
        ticks = 1000;
        sys_update_battery_tracker(8750, false);
        ticks += 61000;
        sys_update_battery_tracker(8750, false);
        assert(sys_get_battery_runtime_estimate() == 10000 * ticks_per_pptt);
        /* 87.5% raw = 9000 (0..16) + 250/500 * 200 (interval 17) = 9100 cal pptt. */
        assert(sys_get_battery_remaining_time_estimate() == 9100 * ticks_per_pptt);
        /* 97.5% raw includes partial extrapolation inside unrecorded interval 19 (100%-95%). */
        sys_update_battery_tracker(9750, false);
        assert(sys_get_battery_remaining_time_estimate() == 9750 * ticks_per_pptt);
        sys_update_battery_tracker(10000, false);
        assert(sys_get_battery_remaining_time_estimate() == 10000 * ticks_per_pptt);
    } else if (!strcmp(argv[1], "top_curve_bounds")) {
        /* Full discharge up to Interval 18 (95%-90%) must anchor hi_cal at 9500 (not 10000),
         * keeping learned curve[17] <= 9500 so apply_curve(9250) stays valid and monotonic. */
        for (uint8_t i = 2; i <= 18; ++i)
            seed(i, (uint64_t)get_interval_span(i) * 10000u);
        update_curve();
        assert(retained->battery_pptt_curve[17] == 9200);
        assert(sys_get_calibrated_battery_pptt(9000) == 9200);
        assert(sys_get_calibrated_battery_pptt(9250) == 9350);
        assert(sys_get_calibrated_battery_pptt(9500) == 9500);
        /* Up to Interval 17 (90%-85%) must anchor hi_cal at 9200 (default[17]), not 10000. */
        memset(storage, 0, sizeof(storage));
        for (uint8_t i = 2; i <= 17; ++i)
            seed(i, (uint64_t)get_interval_span(i) * 10000u);
        update_curve();
        assert(retained->battery_pptt_curve[16] == 9000);
        assert(retained->battery_pptt_curve[17] == 0);
    } else if (!strcmp(argv[1], "curve") || !strcmp(argv[1], "curve_failure")) {
        seed(0, 300000);
        seed(1, 900000);
        assert(sys_get_calibrated_battery_pptt(500) == 500);
        write_error = !strcmp(argv[1], "curve_failure") ? -EIO : 0;
        update_curve();
        assert(write_calls == 1 && retained->battery_pptt_curve[0] == 250);
        assert(sys_get_calibrated_battery_pptt(500) == 250);
        assert(sys_get_calibrated_battery_pptt(500) == 250);
    } else if (!strcmp(argv[1], "reset") || !strcmp(argv[1], "reset_failure")) {
        seed(0, 300000);
        retained->max_battery_pptt = -1;
        ticks = 1000;
        sys_update_battery_tracker(500, false);
        ticks += 61000;
        sys_update_battery_tracker(500, false);
        assert(sys_get_battery_remaining_time_estimate() == 300000);
        retained->battery_pptt_curve[0] = 250;
        assert(sys_get_calibrated_battery_pptt(500) == 250);
        write_error = !strcmp(argv[1], "reset_failure") ? -EIO : 0;
        assert(sys_reset_battery_tracker() == write_error);
        assert(sys_get_calibrated_battery_pptt(500) == 500);
        assert(sys_get_battery_remaining_time_estimate() == 0);
    } else if (!strcmp(argv[1], "migration")) {
        retained->battery_pptt_curve[5] = 3000;
        assert(sys_get_calibrated_battery_pptt(3000) == 3000);
        assert(sys_migrate_battery_curve());
        assert(sys_get_calibrated_battery_pptt(3000) == 4900);
    } else if (!strcmp(argv[1], "insufficient")) {
        retained->battery_pptt_curve[0] = 250;
        seed(0, 300000);
        update_curve();
        assert(write_calls == 0 && retained->battery_pptt_curve[0] == 250);
    } else if (!strcmp(argv[1], "gaps")) {
        seed(0, 300000);
        seed(2, 900000);
        update_curve();
        /* The gap uses the same 1000 ticks/pptt global rate as runtime extrapolation. */
        assert(retained->battery_pptt_curve[0] == 300);
        assert(retained->battery_pptt_curve[1] == 800);
        assert(write_calls == 1);
        /* Reuse the private workspace with a different learned region. */
        memset(storage, 0, sizeof(storage));
        seed(2, 300000);
        seed(3, 300000);
        update_curve();
        assert(retained->battery_pptt_curve[0] == 0);
        assert(retained->battery_pptt_curve[1] == 0);
        assert(retained->battery_pptt_curve[2] == 1750);
        assert(write_calls == 2);
    } else if (!strcmp(argv[1], "legacy_curve_top")) {
        /* Pre-fix curves anchored the last learned interval at 100%, overshooting 9500. */
        const int16_t top18[] = {1700, 2500, 4000, 5400, 5800, 6200, 6600, 6900,
                                 7300, 7600, 7900, 8200, 8500, 8700, 9000, 9682};
        seed_uniform(2, 18, 10000);
        set_curve(top18, 2, ARRAY_SIZE(top18));
        read_error = -EIO;
        assert(!sys_migrate_battery_curve());
        assert(write_calls == 0 && retained->battery_pptt_curve[17] == 9682);
        read_error = 0;
        assert(sys_migrate_battery_curve());
        assert(write_calls == 1 && retained->battery_pptt_curve[17] == 9200);
        assert(sys_get_calibrated_battery_pptt(9250) == 9350);
        assert(!sys_migrate_battery_curve() && write_calls == 1);
        /* Monotonic but shifted high: still rebuilt from history. */
        retained->battery_pptt_curve[17] = 9450;
        assert(sys_migrate_battery_curve() && retained->battery_pptt_curve[17] == 9200);
        assert(!sys_migrate_battery_curve() && write_calls == 2);
        /* History through Interval 17 anchors at 90%, leaving curve[17] on the default. */
        memset(storage, 0, sizeof(storage));
        seed_uniform(2, 17, 10000);
        set_curve(top18, 2, ARRAY_SIZE(top18) - 1);
        retained->battery_pptt_curve[16] = 9780;
        assert(sys_migrate_battery_curve());
        assert(retained->battery_pptt_curve[16] == 9000 && retained->battery_pptt_curve[17] == 0);
        for (int16_t pptt = 8500; pptt < 9500; pptt += 50)
            assert(sys_get_calibrated_battery_pptt(pptt) <= sys_get_calibrated_battery_pptt(pptt + 50));
        assert(!sys_migrate_battery_curve() && write_calls == 3);
    } else if (!strcmp(argv[1], "legacy_curve_no_history")) {
        retained->battery_pptt_curve[16] = 9780;
        retained->battery_pptt_curve[17] = 9682;
        assert(sys_migrate_battery_curve() && write_calls == 1);
        for (unsigned i = 0; i < ARRAY_SIZE(retained->battery_pptt_curve); ++i)
            assert(retained->battery_pptt_curve[i] == 0);
        /* A valid high-end curve stays when history cannot rebuild it. */
        seed(17, 200000);
        retained->battery_pptt_curve[16] = 9000;
        assert(!sys_migrate_battery_curve() && write_calls == 1);
        assert(retained->battery_pptt_curve[16] == 9000);
    } else if (!strcmp(argv[1], "interval_read_failure")) {
        setup_discharge();
        seed_minmax(18, 30, 129600000, 4000000, 4400000);
        read_error = -EIO;
        read_error_id = 18;
        sys_update_battery_tracker(9000, false);
        assert(write_calls == 0 && retained->battery_interval_pending_runtime == 300000);
        read_error = 0;
        ticks += 1000;
        sys_update_battery_tracker(9000, false);
        assert(write_calls == 1 && retained->battery_interval_pending_runtime == 0);
        assert(interval(18).cycles == 31 && interval(18).runtime == 129900000);
        assert(interval(18).runtime_min == 300000 && interval(18).runtime_max == 4400000);
        ticks += 1000;
        sys_update_battery_tracker(9000, false);
        assert(write_calls == 1 && interval(18).cycles == 31);
    } else if (!strcmp(argv[1], "runtime_global_rate")) {
        /* 1000 and 2000 ticks/pptt: gaps use the 1375 ticks/pptt global rate. */
        seed(0, 500000);
        seed(18, 600000);
        settle_unplugged(1000);
        assert(sys_get_battery_remaining_time_estimate() == 1187500);
        assert(sys_get_battery_runtime_estimate() == 13750000);
    } else if (!strcmp(argv[1], "runtime_remainder_minmax")) {
        /* Interval 19 shares an ID with the last run record here and must never be read. */
        memset(storage[BATT_STATS_LAST_RUN_ID], 0x5a, sizeof(storage[0]));
        seed_minmax(18, 2, 600002, 600000, 1200000);
        assert(sys_get_battery_runtime_estimate() == 10000033);
        assert(sys_get_battery_runtime_min_estimate() == 20000000);
        assert(sys_get_battery_runtime_max_estimate() == 40000000);
    } else if (!strcmp(argv[1], "runtime_full_coverage")) {
        seed_uniform(0, 18, 10000);
        assert(sys_get_battery_runtime_estimate() == 100000000);
        const int16_t pptts[] = {9500, 9750, 10000};
        for (size_t i = 0; i < ARRAY_SIZE(pptts); ++i) {
            settle_unplugged(pptts[i]);
            assert(sys_get_battery_remaining_time_estimate() == (uint64_t)pptts[i] * 10000);
        }
    } else if (!strcmp(argv[1], "runtime_sparse_curve")) {
        /* The learned curve and the remaining-time estimate share one gap model. */
        seed(2, 700000);
        seed(18, 300000);
        update_curve();
        assert(retained->battery_pptt_curve[5] == 5400);
        settle_unplugged(3000);
        assert(sys_get_battery_remaining_time_estimate() * 10000
            == sys_get_battery_runtime_estimate() * 5400);
    } else if (!strcmp(argv[1], "runtime_read_recovery")) {
        seed(16, 300000);
        seed(17, 200000);
        seed(18, 600000);
        settle_unplugged(9750);
        read_error = -EIO;
        read_error_id = 18;
        (void)sys_get_battery_runtime_estimate();
        (void)sys_get_battery_remaining_time_estimate();
        assert(sys_get_battery_cycles() == 2 && sys_get_battery_calibration_coverage() == 2);
        update_curve();
        assert(write_calls == 0 && retained->battery_pptt_curve[16] == 0);
        read_error = 0;
        assert(sys_get_battery_runtime_estimate() == 13750000);
        assert(sys_get_battery_remaining_time_estimate() == 13406250);
        assert(sys_get_battery_cycles() == 3 && sys_get_battery_calibration_coverage() == 3);
        update_curve();
        assert(write_calls == 1 && retained->battery_pptt_curve[16] != 0);
    } else if (!strcmp(argv[1], "charging_runtime_zero")) {
        seed(18, 300000);
        sys_update_battery_tracker_voltage(3900, false);
        settle_unplugged(5000);
        assert(sys_get_battery_remaining_time_estimate() == 6900000);
        ticks += 500;
        sys_update_battery_tracker_voltage(4200, true);
        sys_update_battery_tracker(5000, true);
        assert(sys_get_battery_remaining_time_estimate() == 0);
        assert(sys_get_valid_battery_pptt() == 5000 && sys_get_valid_battery_mV() == 3900);
        settle_unplugged(5000);
        assert(sys_get_battery_remaining_time_estimate() == 6900000);
        sys_update_battery_tracker(-1, true);
        assert(sys_get_battery_remaining_time_estimate() == 0);
    } else if (!strcmp(argv[1], "idle_gate")) {
        retained->max_battery_pptt = 8000;
        retained->min_battery_pptt = 7000;
        retained->battery_pptt_saved = 7000;
        retained->battery_runtime_sum = 3600000;
        ticks = 100000;
        sys_update_filtered_battery_tracker(7000, 7000, false);
        assert(retained->battery_runtime_sum == 3700000);
        for (int i = 0; i < 9; ++i) {
            ticks += 500;
            sys_update_filtered_battery_tracker(7000, 7000, false);
            assert(retained->battery_runtime_sum == 3700000);
        }
        ticks += 500;
        sys_update_filtered_battery_tracker(7000, 7000, false);
        assert(retained->battery_runtime_sum == 3705000);
        ticks += 500;
        sys_update_battery_tracker(7000, false);
        assert(retained->battery_runtime_sum == 3705500);
        ticks += 500;
        sys_update_filtered_battery_tracker(7000, 6990, false);
        assert(retained->battery_runtime_sum == 3706000);
        ticks += 500;
        sys_update_filtered_battery_tracker(7000, 6990, false);
        assert(retained->battery_runtime_sum == 3706000);
        /* A pending anomaly keeps every sample. */
        ticks += 500;
        sys_update_filtered_battery_tracker(6500, 6500, false);
        assert(retained->battery_runtime_sum == 3707000);
        ticks += 500;
        sys_update_filtered_battery_tracker(6500, 6500, false);
        assert(retained->battery_runtime_sum == 3707500);
        ticks += 500;
        sys_update_filtered_battery_tracker(7000, 7000, false);
        assert(retained->battery_runtime_sum == 3708000);
        for (int i = 0; i < 9; ++i) {
            ticks += 500;
            sys_update_filtered_battery_tracker(7000, 7000, false);
        }
        assert(retained->battery_runtime_sum == 3708000);
        /* Plugging in flushes the gated tail up to the last unplugged sample. */
        uint64_t last_unplugged = ticks;
        ticks += 500;
        sys_update_filtered_battery_tracker(7000, 7000, true);
        assert(sys_get_last_cycle_runtime() == 3600000 + last_unplugged);
    } else if (!strcmp(argv[1], "anomaly_sample_gap")) {
        retained->max_battery_pptt = 7500;
        retained->min_battery_pptt = 6000;
        retained->battery_pptt_saved = 6500;
        retained->battery_runtime_sum = 3600000;
        ticks = 100000;
        sys_update_battery_tracker(6000, false);
        hold_pptt(6600, 1);
        /* A 16 s sampling gap restarts confirmation instead of completing it. */
        ticks += 15500;
        hold_pptt(6600, 1);
        assert(retained->max_battery_pptt == 7500 && retained->min_battery_pptt == 6000);
        hold_pptt(6600, 29);
        assert(retained->max_battery_pptt == 7500 && retained->min_battery_pptt == 6000);
        hold_pptt(6600, 1);
        assert(retained->max_battery_pptt == 6600 && retained->min_battery_pptt == 6600);
    } else {
        assert(!"unknown scenario");
    }
    printf("PASS battery tracker %s\n", argv[1]);
    return 0;
}
