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
static int write_error, write_calls;
static int sys_read_status(uint16_t id, void *data, size_t len)
{
    assert(id < ARRAY_SIZE(storage) && len <= sizeof(storage[0]));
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
    assert(retained->battery_runtime_sum == previous_runtime + ticks);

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
    assert(retained->battery_runtime_sum == previous_runtime + ticks);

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
    static const int32_t cal_pts[20] = {
        0, 500, 1000, 1700, 2500, 4000, 5400, 5800, 6200, 6600,
        6900, 7300, 7600, 7900, 8200, 8500, 8700, 9000, 9200, 10000
    };
    static const int32_t raw_pts[20] = {
        0, 500, 1000, 1500, 2000, 2500, 3000, 3500, 4000, 4500,
        5000, 5500, 6000, 6500, 7000, 7500, 8000, 8500, 9000, 10000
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
            sys_update_battery_tracker(6100, false);
            assert(retained->min_battery_pptt == 5555);
            ticks += 500;
            sys_update_battery_tracker(6100, false);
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
        ticks += 500;
        sys_update_battery_tracker(6600, false);
        ticks += 14500;
        sys_update_battery_tracker(6600, false);
        assert(retained->max_battery_pptt == 7500 && retained->min_battery_pptt == 6000);
        ticks += 500;
        sys_update_battery_tracker(6600, false);
        assert(retained->max_battery_pptt == 6600 && retained->min_battery_pptt == 6600);
        assert(retained->battery_runtime_sum == 0);
    } else if (!strcmp(argv[1], "runtime_sustained_drop")) {
        retained->max_battery_pptt = 7500;
        retained->min_battery_pptt = 6000;
        retained->battery_pptt_saved = 6500;
        retained->battery_runtime_sum = 3600000;
        ticks = 100000;
        sys_update_battery_tracker(6000, false);
        ticks += 500;
        sys_update_battery_tracker(5650, false);
        ticks += 14500;
        sys_update_battery_tracker(5650, false);
        assert(retained->max_battery_pptt == 7500 && retained->min_battery_pptt == 6000);
        ticks += 500;
        sys_update_battery_tracker(5650, false);
        assert(retained->max_battery_pptt == 5650 && retained->min_battery_pptt == 5650);
        assert(retained->battery_runtime_sum == 0);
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
        ticks += 500;
        sys_update_battery_tracker(2700, false);
        ticks += 15000;
        sys_update_battery_tracker(2700, false);
        assert(retained->max_battery_pptt == 2700 && retained->min_battery_pptt == 2700);
        assert(retained->battery_runtime_sum == 0);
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
        assert(retained->battery_pptt_curve[0] == 283);
        assert(retained->battery_pptt_curve[1] == 850);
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
    } else {
        assert(!"unknown scenario");
    }
    printf("PASS battery tracker %s\n", argv[1]);
    return 0;
}
