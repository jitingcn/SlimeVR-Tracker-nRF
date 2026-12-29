#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <errno.h>
#include <setjmp.h>
#include <stdio.h>

#include <string.h>
#include "../../../src/connection/tracker_event_protocol.h"
#include "../led_feedback_stub.h"
#define USER_SHUTDOWN_ENABLED 1
#define BUTTON_EXISTS 1
#define WDT_CHANNEL_BUTTON 0
#define SYS_STATUS_BUTTON_PRESSED 0
#define LOG_INF(...) ((void)0)
#define LOG_WRN(...) ((void)0)
#define LOG_ERR(...) ((void)0)
#define SYS_REBOOT_COLD 0
static void sys_reboot(int mode) { (void)mode; assert(!"unexpected reboot"); }

static int64_t now, press_time, last_press_duration, last_press_started_at;
static uint32_t press_generation, last_press_generation;
#define K_FOREVER INT64_MAX
#define BIT(n) (1U << (n))
#define K_EVENT_DEFINE(name) uint32_t name
#define K_TIMEOUT_ABS_MS(ms) (ms)
static bool button_status, hold_to_cancel;
static unsigned reads, pairs, requests;
static bool watchdog_registered, watchdog_fed, watchdog_paused;
static int admission_result;
static jmp_buf iteration_done;
static bool scripted, ota_busy, test_busy;
static struct { int64_t time, duration; } script[600];
static unsigned script_count, script_index, notices;
static uint8_t counts[4];
static void tracker_event_notice(uint8_t kind, uint8_t phase, uint8_t detail)
{
	assert(kind == TRACKER_EVENT_KIND_BUTTON && phase == BUTTON_CLICK_GROUP);
	assert(notices < 4 && detail);
	counts[notices++] = detail;
}
static void tracker_events_notify(void) {}

static int64_t k_uptime_get(void) { return now; }
static bool button_read(void) { return !scripted && (reads++ < 2 || hold_to_cancel); }
static void set_status(int id, bool value) { (void)id; button_status = value; }
static bool get_status(int id) { (void)id; return button_status; }
static int watchdog_register_thread(int channel, int timeout)
{ assert(channel == WDT_CHANNEL_BUTTON); (void)timeout; watchdog_registered = true; return 0; }
static void watchdog_feed(int channel)
{ assert(channel == WDT_CHANNEL_BUTTON && watchdog_registered && !watchdog_paused); watchdog_fed = true; }
static void watchdog_pause(int channel)
{ assert(channel == WDT_CHANNEL_BUTTON && watchdog_registered && !watchdog_paused); watchdog_paused = true; }
static void watchdog_resume(int channel)
{ assert(channel == WDT_CHANNEL_BUTTON && watchdog_paused); watchdog_paused = false; }
static inline unsigned int irq_lock(void) { return 0; }
static inline void irq_unlock(unsigned int key) { (void)key; }
static void reboot_counter_write(int value) { (void)value; }
static bool esb_ota_is_active(void) { return ota_busy; }
/* Readonly UI eligibility cannot reserve final mailbox admission. Model the
 * allowed snapshot followed by a real terminal producer rejecting the action. */
static bool sys_exit_feedback_allowed(bool reboot) { (void)reboot; return true; }
static bool connection_get_ota_suppressed(void) { return false; }
static bool test_mode_get(void) { return test_busy; }
#if !CONFIG_USER_EXTRA_ACTIONS
static int esb_user_pair(void) { pairs++; return 0; }
#endif
static int sys_request_system_off(void) { requests++; return admission_result; }
static int sys_request_system_reboot(void) { requests++; return admission_result; }
#if CONFIG_USER_EXTRA_ACTIONS
static void sys_reset_mode(int mode) { (void)mode; }
#endif
static void k_msleep(int ms) { now += ms; }
static uint32_t k_event_wait_safe(uint32_t *events, uint32_t mask, bool reset, int64_t deadline);
#include "button.inc"

static uint32_t k_event_wait_safe(uint32_t *events, uint32_t mask, bool reset, int64_t deadline)
{
	assert(events == &control_events && watchdog_registered && !reset && (mask & CONTROL_BUTTON));
	assert(deadline == K_FOREVER ? watchdog_paused : watchdog_fed && !watchdog_paused);
	assert(deadline > now);
	watchdog_fed = false;
	if (scripted) {
		if (script_index + 1 >= script_count) longjmp(iteration_done, 1);
		if (script[script_index + 1].time <= deadline) {
			now = script[++script_index].time;
			if (script[script_index].duration) {
				last_press_duration = script[script_index].duration;
				last_press_generation = led_button_input();
			}
			return CONTROL_BUTTON;
		}
	}
	if (deadline == K_FOREVER) longjmp(iteration_done, 1);
	now = deadline;
	return 0;
}

static void dispatch(int result, bool cancel)
{
	now = 10000;
	press_time = 1;
	last_press_duration = last_press_started_at = 0;
	press_generation = led_button_input(); last_press_generation = 0;
	button_status = false;
	hold_to_cancel = cancel;
	reads = pairs = requests = 0;
	watchdog_registered = watchdog_fed = watchdog_paused = false;
	memset(led_test_events, 0, sizeof(led_test_events));
	led_test_quiesced = false;
	admission_result = result;
	if (setjmp(iteration_done) == 0) {
		control_thread();
	}
}

static void add_iteration(int64_t time, int64_t duration)
{
	assert(script_count < 600);
	script[script_count].time = time;
	script[script_count++].duration = duration;
}

static void run_script(void)
{
	scripted = true;
	script_index = notices = requests = 0;
	watchdog_registered = watchdog_fed = watchdog_paused = false;
	last_press_started_at = 0;
	press_time = 0;
	press_generation = 0; last_press_generation = led_button_input();
	now = script[0].time;
	last_press_duration = script[0].duration;
	if (setjmp(iteration_done) == 0) {
		control_thread();
	}
	scripted = false;
}

static void click_groups(void)
{
	script_count = 0;
	add_iteration(100, 50); /* exactly 50ms is not accepted */
	add_iteration(1200, 0);
	run_script();
	assert(notices == 0);
	script_count = 0;
	add_iteration(100, 51);
	add_iteration(1100, 0); /* exactly 1000ms does not close the group */
	run_script();
	assert(notices == 0);
	script_count = 0;
	add_iteration(100, 51); add_iteration(200, 60); add_iteration(1201, 0);
	run_script();
	assert(notices == 1 && counts[0] == 2);
	for (unsigned blocked = 0; blocked < 3; blocked++) {
		ota_busy = blocked == 1; test_busy = blocked == 2;
		script_count = 0;
		add_iteration(100, 60); add_iteration(1101, 0);
		add_iteration(1200, 60); add_iteration(2201, 0);
		add_iteration(6000, 0);
		run_script();
		assert(notices == 2 && counts[0] == 1 && counts[1] == 1);
		assert(requests == (blocked ? 0U : 2U));
	}
	ota_busy = test_busy = false;
	for (unsigned count = 255; count <= 258; count += 3) {
		script_count = 0;
		for (unsigned i = 0; i < count; i++) add_iteration(100 + i * 20, 60);
		add_iteration(100 + (count - 1) * 20 + 1001, 0);
		run_script();
		assert(notices == 1 && counts[0] == 255);
	}
}

int main(void)
{
	dispatch(-EBUSY, false);
	assert(requests == 1 && pairs == 0);
	assert(press_time == 0 && !button_status);
	assert(!led_test_quiesced);
	assert(watchdog_paused); /* Refused gesture returns to indefinite idle. */
	dispatch(0, false);
	assert(requests == 1 && pairs == 0 && watchdog_paused);
	assert(!press_time && !button_status && now == 10020 + LED_MANUAL_EXIT_MS);
	dispatch(0, true);
	assert(requests == 0 && now == 14001 && led_test_events[LED_CANCELLED] == 1);
	assert(watchdog_paused);
	assert(pairs == (CONFIG_USER_EXTRA_ACTIONS ? 0U : 1U));
	assert(press_time == 0 && !button_status);
	assert(!led_test_quiesced);
	assert(notices == 0); /* long hold/reset-counter paths are not click groups */
	click_groups();
	puts("Actual shutdown producer/button error dispatch regressions passed");
	return 0;
}
