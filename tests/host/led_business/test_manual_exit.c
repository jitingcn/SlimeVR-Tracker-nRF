#include <errno.h>
#include <setjmp.h>
#include "../led_sync/test_runtime.h"
#include "../../../src/system/power_request.h"
#include "../../../src/connection/tracker_event_protocol.h"

#define LOG_INF(...) ((void)0)
#define LOG_WRN(...) ((void)0)
#define LOG_DBG(...) ((void)0)
#define WDT_CHANNEL_BUTTON 0
#define SYS_STATUS_BUTTON_PRESSED 1
#define HEATED_BUTTON_EXISTS 0
#define CONFIG_SENSOR_TCAL_HEATED 0
#define BUTTON_EXISTS 1
#define CONFIG_SENSOR_USE_TCAL 0
#define CONFIG_DISABLE_SENSOR_GPIOS_ON_SHUTDOWN 0
#define IMU_INT_EXISTS 0
#define CHARGER_STAT_EXISTS 0
#define ADAFRUIT_BOOTLOADER 0
#define DT_NODE_HAS_PROP(...) 0
#define SYS_REGULATOR_LDO 0
#define SYS_REBOOT_COLD 0
struct device { int unused; };
struct gpio_callback { int unused; };
struct k_mutex { bool locked; };
static unsigned manual_request_attempts;
static void fixture_mutex_lock(struct k_mutex *mutex, int64_t timeout, const char *caller)
{
	(void)timeout; assert(!mutex->locked); mutex->locked = true;
	manual_request_attempts += strcmp(caller, "sys_power_state_request") == 0;
}
#define k_mutex_lock(mutex, timeout) fixture_mutex_lock((mutex), (timeout), __func__)
static void k_mutex_unlock(struct k_mutex *mutex)
{ assert(mutex->locked); mutex->locked = false; }
static struct k_mutex power_plan_lock;
static struct power_request_mailbox power_requests;
static struct k_sem power_wake_sem;
static int64_t press_time, last_press_duration, last_press_started_at;
static uint32_t press_generation, last_press_generation;
static bool button_held_from_init, button_wait_release, physical_pressed, ota_busy;
#define BIT(n) (1U << (n))
#define K_EVENT_DEFINE(name) uint32_t name
#define K_TIMEOUT_ABS_MS(ms) (ms)
static void k_event_post(uint32_t *events, uint32_t bits) { *events |= bits; }
static bool host_vbus_present;
static uint32_t host_reset_reason;
static bool button_status;
static unsigned pair_requests, reset_requests, click_notices, physical_offs, physical_reboots;
static uint32_t handoff_release_ms;
static uint32_t queued_at_ms, hold_first_ms, hold_last_ms, exit_origin_ms, power_notice_ms;
static bool saw_exit, saw_cancel, saw_failed;
static uint16_t last_exit_value;
static jmp_buf script_finished;
static unsigned watchdog_pauses, watchdog_feeds, idle_waits;
static bool watchdog_idle;
static uint32_t watchdog_pause_ms, watchdog_feed_ms;

static bool button_read(void) { return physical_pressed; }
static int button0;
static int gpio_pin_get_dt(const int *pin) { (void)pin; return physical_pressed; }
static void set_status(int status, bool value)
{
	assert(status == SYS_STATUS_BUTTON_PRESSED);
	if (!value) assert(!press_generation && last_press_duration <= 50);
	button_status = value;
}
static bool get_status(int status) { (void)status; return button_status; }
static int watchdog_register_thread(int channel, int timeout)
{ assert(channel == WDT_CHANNEL_BUTTON && timeout == 0); return 0; }
static void watchdog_feed(int channel)
{
	assert(channel == WDT_CHANNEL_BUTTON && !watchdog_idle);
	watchdog_feeds++;
	watchdog_feed_ms = host_now_ms;
}
static void watchdog_pause(int channel)
{
	assert(channel == WDT_CHANNEL_BUTTON && !watchdog_idle);
	watchdog_idle = true;
	if (power_requests.state == POWER_REQUEST_QUEUED) {
		watchdog_pauses++;
		watchdog_pause_ms = host_now_ms;
	}
}
static void watchdog_resume(int channel)
{
	assert(channel == WDT_CHANNEL_BUTTON && watchdog_idle);
	watchdog_idle = false;
}
static unsigned int irq_depth;
static void (*irq_deferred)(void);
static inline unsigned int irq_lock(void) { return irq_depth++; }
static inline void irq_unlock(unsigned int key)
{
	assert(irq_depth == key + 1); irq_depth = key;
	if (!irq_depth && irq_deferred) {
		void (*pending)(void) = irq_deferred; irq_deferred = NULL; pending();
	}
}
static bool esb_ota_is_active(void) { return ota_busy; }
static bool connection_get_ota_suppressed(void) { return false; }
static bool test_mode_get(void) { return false; }
static void reboot_counter_write(int value) { (void)value; }
static void sys_cancel_WOM_locked(void) { (void)power_request_cancel_wom(&power_requests); }
static void tracker_reset_mode(uint8_t mode);
static void sys_reset_mode(uint8_t mode) { ++reset_requests; tracker_reset_mode(mode); }
static int esb_user_pair(void) { ++pair_requests; return 0; }
#if CONFIG_USER_EXTRA_ACTIONS
static void sensor_request_calibration(void) {}
#endif
static void tracker_event_notice(uint8_t kind, uint8_t phase, uint8_t detail)
{
	(void)detail;
	if (kind == TRACKER_EVENT_KIND_BUTTON) {
		assert(phase == BUTTON_CLICK_GROUP); ++click_notices;
	} else {
		assert(kind == TRACKER_EVENT_KIND_POWER); power_notice_ms = host_now_ms;
	}
}
static void tracker_events_notify(void) {}
static bool configure_system_off(bool allow_imu_failure)
{
	(void)allow_imu_failure;
	led_shutdown();
	return true;
}
static int sys_flush_warm(void) { return 0; }
static void sensor_calibration_online_mag_cold_start(void) {}
static void sensor_retained_write(void) {}
static void retained_update(void) { assert(engine.quiesced && power_requests.physical_started); }
static void set_regulator(int regulator) { (void)regulator; }
static void sys_disconnect_interface_pins(void) {}
static int power_battery_current_pptt(void) { return 5000; }
static bool power_battery_device_plugged(void) { return false; }
static void sys_update_battery_tracker(int pptt, bool plugged) { (void)pptt; (void)plugged; }
static void wait_for_logging(void) {}
static void sys_poweroff(void)
{ assert(irq_depth); ++physical_offs; irq_depth = 0; /* Model the terminal return. */ }
static void sys_reboot(int mode) { (void)mode; ++physical_reboots; }
static void k_msleep(int milliseconds);
static uint32_t k_event_wait_safe(uint32_t *events, uint32_t mask, bool reset, k_timeout_t deadline);
#if USB_DEVICE_ENABLED
static bool usb_configured;
static bool button_status_at_usb_start;
static uint32_t usb_serviced[16];
static unsigned usb_calls;
static int64_t usb_ctrl_step(void)
{
	assert(!watchdog_idle && usb_calls < sizeof(usb_serviced) / sizeof(usb_serviced[0]));
	if (!usb_calls) button_status_at_usb_start = button_status;
	usb_serviced[usb_calls++] = host_now_ms;
	if (!usb_configured) return 0;
	return host_now_ms < 600 ? 600 : host_now_ms + 1000;
}
#endif
#include "manual_production.inc"

enum action_kind {
	EDGE, OTA_RESERVE, OTA_ACTIVE, PROTECTIVE_OFF, SAFETY_ON, SAFETY_OFF, LOW_ON, STALE_SUCCESS,
#if USB_DEVICE_ENABLED
	USB_CONFIG,
#endif
};
struct action { uint32_t at_ms; enum action_kind kind; bool pressed; };
static struct action actions[8];
static unsigned action_count, action_index;
static uint32_t end_ms;
static uint16_t expected_exit_value(uint32_t age, bool gpio)
{
	if (age < 250 || age >= 1250) return 0;
	return gpio ? 10000 : (1250 - age) * 10;
}
static void observe(void)
{
	assert(!engine.winner.button_count); /* Terminal actions never stack N=1. */
	assert(engine.winner.semantic != LED_ACCEPTED && engine.winner.semantic != LED_SUCCESS);
	if (engine.winner.semantic == LED_BUTTON_HOLD) {
		if (!physical_pressed) {
			assert(last_press_duration >= LED_BUTTON_HOLD_MS || last_press_started_at == engine.winner.origin_ms);
		}
		if (led_output_enabled()) {
			uint32_t age = host_now_ms - engine.winner.origin_ms;
			assert(host_role == LED_ROLE_INTERACTION && host_level == LED_LEVEL_NOTICE);
			uint16_t expected = age < 1000 ? 10000 : age < 2500
				? expected_exit_value(age - 1000, host_hardware.gpio)
				: (age - 2500) % 1000 < 500 ? 10000 : 0;
			assert(host_value == expected);
		}
		if (!hold_first_ms) hold_first_ms = host_now_ms;
		hold_last_ms = host_now_ms;
	}
	if (engine.winner.semantic == LED_MANUAL_EXIT) {
		if (!saw_exit) {
			saw_exit = true; exit_origin_ms = engine.winner.origin_ms; last_exit_value = 10000;
		}
		assert(engine.winner.origin_ms == exit_origin_ms);
		assert(host_role == LED_ROLE_INTERACTION && host_level == LED_LEVEL_NOTICE);
		assert(host_value == expected_exit_value(host_now_ms - exit_origin_ms, host_hardware.gpio));
		last_exit_value = host_value;
	}
	saw_cancel |= engine.winner.semantic == LED_CANCELLED;
	saw_failed |= engine.winner.semantic == LED_FAILED || engine.winner.semantic == LED_REJECTED;
	if (engine.quiesced) {
		assert(engine.winner.priority == LED_PRIORITY_SHUTDOWN && host_value == 0);
	}
	if (handoff_release_ms && host_now_ms >= handoff_release_ms && !engine.quiesced) {
		assert(engine.winner.semantic == LED_BUTTON_HOLD || engine.winner.semantic == LED_MANUAL_EXIT);
		assert(host_role == LED_ROLE_INTERACTION && host_level == LED_LEVEL_NOTICE);
	}
}
static void apply_actions(void)
{
	while (action_index < action_count && actions[action_index].at_ms == host_now_ms) {
		const struct action *action = &actions[action_index++];
		switch (action->kind) {
		case EDGE:
			physical_pressed = action->pressed; button_interrupt_handler(NULL, NULL, 1); break;
#if USB_DEVICE_ENABLED
		case USB_CONFIG:
			usb_configured = action->pressed;
			sys_control_usb_wake();
			break;
#endif
		case OTA_RESERVE: assert(power_request_ota_reserve(&power_requests) == 0); break;
		case OTA_ACTIVE: ota_busy = true; break;
		case PROTECTIVE_OFF: assert(sys_system_off()); break;
		case SAFETY_ON: led_fault_publish(LED_OWNER_SENSOR, LED_FAULT_SAFETY, 0); break;
		case SAFETY_OFF: led_fault_publish(LED_OWNER_SENSOR, LED_FAULT_NONE, 0); break;
		case LOW_ON: led_power_publish(LED_POWER_BATTERY, true); break;
		case STALE_SUCCESS:
			assert(led_request_event(LED_OWNER_ACC, led_request_id(), led_event_id(), LED_SUCCESS) == LED_ADMITTED);
			break;
		}
	}
}
static void advance_button_clock(uint32_t until, const uint32_t *wake)
{
	while (host_now_ms < until && (!wake || !*wake)) {
		++host_now_ms; apply_actions(); host_step(host_now_ms); observe();
		if (wake && host_now_ms >= end_ms) longjmp(script_finished, 1);
	}
}
static void k_msleep(int milliseconds)
{
	advance_button_clock(host_now_ms + (uint32_t)milliseconds, NULL);
}
static uint32_t k_event_wait_safe(uint32_t *events, uint32_t mask, bool reset, k_timeout_t deadline)
{
	assert(events == &control_events && !reset && watchdog_idle == (deadline == K_FOREVER));
	if (deadline == K_FOREVER) idle_waits++;
	else {
		assert(watchdog_feeds && watchdog_feed_ms == host_now_ms);
		assert(deadline > host_now_ms && deadline - host_now_ms < 10000);
	}
	if (power_requests.state == POWER_REQUEST_QUEUED && !queued_at_ms) {
		queued_at_ms = host_now_ms;
		handoff_release_ms = 0;
	}
	advance_button_clock(deadline == K_FOREVER ? end_ms : (uint32_t)deadline, events);
	uint32_t pending = *events & mask;
	*events &= ~pending;
	return pending;
}
static void reset_case(enum led_capability capability)
{
	host_reset(capability); memset(&power_requests, 0, sizeof(power_requests));
	power_plan_lock.locked = false; power_wake_sem.count = 0;
	manual_request_attempts = 0;
	press_time = last_press_duration = last_press_started_at = 0;
	press_generation = last_press_generation = 0;
	irq_depth = 0; irq_deferred = NULL;
	button_held_from_init = button_wait_release = physical_pressed = ota_busy = button_status = false;
	control_events = 0;
#if USB_DEVICE_ENABLED
	usb_calls = 0;
	usb_configured = false;
#endif
	idle_waits = 0;
	watchdog_idle = false;
	host_vbus_present = false; host_reset_reason = 0;
	pair_requests = reset_requests = click_notices = physical_offs = physical_reboots = 0;
	queued_at_ms = hold_first_ms = hold_last_ms = exit_origin_ms = power_notice_ms = 0;
	watchdog_pauses = watchdog_feeds = watchdog_pause_ms = watchdog_feed_ms = 0;
	saw_exit = saw_cancel = saw_failed = false;
	handoff_release_ms = 0;
	action_count = action_index = 0; end_ms = 8000;
}
static void add_action(uint32_t at, enum action_kind kind, bool pressed)
{
	assert(action_count < sizeof(actions) / sizeof(actions[0]));
	assert(!action_count || actions[action_count - 1].at_ms < at);
	actions[action_count++] = (struct action){at, kind, pressed};
}
static void run_button(uint32_t finish)
{
	end_ms = finish; host_step(0);
	if (setjmp(script_finished) == 0) control_thread();
}
static void held_release_and_complete(void)
{
	reset_case(LED_CAP_RGB_PWM);
	handoff_release_ms = 1300;
	add_action(100, EDGE, true); add_action(1300, EDGE, false); add_action(1400, STALE_SUCCESS, false);
	run_button(4000);
	assert(hold_first_ms == 100 && hold_last_ms == 1300);
	assert(saw_exit && exit_origin_ms == 1100 && last_exit_value == 0);
	assert(queued_at_ms == 1300 + LED_MANUAL_EXIT_MS && !engine.button_hold_active);
	assert(watchdog_pauses == 1 && watchdog_pause_ms == queued_at_ms);
	assert(click_notices == 0 && !saw_cancel && !saw_failed);
	assert(power_requests.request == (USER_SHUTDOWN_ENABLED ? SYS_POWER_REQ_SYSTEM_OFF : SYS_POWER_REQ_REBOOT));
	assert(USER_SHUTDOWN_ENABLED ? sys_system_off() : sys_system_reboot());
	assert(engine.quiesced && host_value == 0 && physical_offs + physical_reboots == 1);
	assert(host_now_ms - power_notice_ms == TRACKER_EVENT_POWER_FLUSH_MS);
}
static void qualified_release_preempts_older_click_deadline(void)
{
	reset_case(LED_CAP_RGB_PWM);
	add_action(100, EDGE, true); add_action(180, EDGE, false);
	add_action(190, EDGE, true); add_action(1190, EDGE, false);
	handoff_release_ms = 1190;
	run_button(4000);
	assert(power_requests.request == (USER_SHUTDOWN_ENABLED ? SYS_POWER_REQ_SYSTEM_OFF : SYS_POWER_REQ_REBOOT));
	assert(manual_request_attempts == 1 && !click_notices && !saw_failed);
	assert(saw_exit && exit_origin_ms == 1190 && last_exit_value == 0);
	assert(queued_at_ms == 1190 + LED_MANUAL_EXIT_MS && !engine.button_hold_active);
	assert(physical_reboots == 0 && physical_offs == 0);
}

static void short_hold_release_and_single_click(void)
{
	reset_case(LED_CAP_MONO_GPIO);
	add_action(100, EDGE, true); add_action(900, EDGE, false);
	run_button(5000);
	assert(hold_last_ms == 899 && !engine.button_hold_active && saw_exit);
	assert(click_notices == 1 && exit_origin_ms > 1900 && exit_origin_ms <= 1920);
	assert(queued_at_ms == exit_origin_ms + LED_MANUAL_EXIT_MS);
	assert(watchdog_pauses == 1 && idle_waits >= 2 && watchdog_idle && watchdog_feed_ms == queued_at_ms - 20);
	assert(power_requests.request == SYS_POWER_REQ_REBOOT && reset_requests == (CONFIG_USER_EXTRA_ACTIONS ? 1U : 0U));
}
static void physical_origin_and_duplicate_edges(void)
{
	reset_case(LED_CAP_RGB_PWM);
	host_now_ms = 101; physical_pressed = true;
	button_interrupt_handler(NULL, NULL, 1);
	assert(host_writes == 0); /* ISR only publishes facts, never driver work. */
	uint32_t generation = press_generation;
	host_step(351); /* Deliberately delay the first worker until 250ms of press. */
	assert(engine.winner.semantic == LED_BUTTON_HOLD && host_value == 10000);
	uint32_t identity = engine.winner.identity;
	host_now_ms = 601; button_interrupt_handler(NULL, NULL, 1); /* Duplicate pressed IRQ. */
	host_step(601);
	assert(host_value == 10000 && press_generation == generation && press_time == 101);
	assert(engine.winner.identity == identity && engine.winner.origin_ms == 101);
	assert(led_button_hold(generation, true, 601) == LED_DUPLICATE);
	host_step(851); assert(host_value == 10000 && engine.winner.identity == identity);
	host_step(1101); assert(host_value == 0);
	host_step(1351); assert(host_value == 10000);
	host_step(1851); assert(host_value == 5000);
	host_step(2351); assert(host_value == 0);
	host_step(2601); assert(host_value == 10000);
	host_step(3101); assert(host_value == 0);
	host_step(4101); assert(host_value == 0 && engine.winner.origin_ms == 101);
	reset_case(LED_CAP_MONO_GPIO);
	host_now_ms = 101; physical_pressed = true; button_interrupt_handler(NULL, NULL, 1);
	host_step(101); assert(host_value == 10000); /* Explicit binary fallback. */
	reset_case(LED_CAP_MONO_PWM);
	physical_pressed = true; button_interrupt_handler(NULL, NULL, 1);
	host_step(250); assert(host_value == 10000); /* Uptime zero is a real physical origin. */
	host_step(1000); assert(host_value == 0);
	reset_case(LED_CAP_MONO_PWM);
	host_now_ms = UINT32_MAX - 499U; physical_pressed = true;
	button_interrupt_handler(NULL, NULL, 1);
	host_step(0); assert(host_value == 10000); /* Uptime32 origin crosses wrap. */
	host_step(500); assert(host_value == 0);
}

static void release_boundaries_between_polls(void)
{
	for (unsigned duration = 999; duration <= 1001; ++duration) {
		reset_case(LED_CAP_RGB_PWM);
		uint32_t released = 105 + duration;
		add_action(105, EDGE, true); add_action(released, EDGE, false);
		if (duration >= LED_BUTTON_HOLD_MS) handoff_release_ms = released;
		run_button(5000);
		assert(saw_exit && last_exit_value == 0 && manual_request_attempts == 1);
		if (duration < LED_BUTTON_HOLD_MS) {
			assert(click_notices == 1 && queued_at_ms == exit_origin_ms + LED_MANUAL_EXIT_MS);
			assert(exit_origin_ms > released + 1000 && exit_origin_ms <= released + 1040);
			assert(power_requests.request == SYS_POWER_REQ_REBOOT);
		} else {
			assert(!click_notices && exit_origin_ms == 1105);
			assert(queued_at_ms == released + LED_MANUAL_EXIT_MS);
			assert(power_requests.request == (USER_SHUTDOWN_ENABLED ? SYS_POWER_REQ_SYSTEM_OFF : SYS_POWER_REQ_REBOOT));
		}
		assert(!engine.button_hold_active && !saw_cancel && !saw_failed);
	}
}
static void physical_press_priority_and_phase_restoration(void)
{
	reset_case(LED_CAP_RGB_PWM);
	host_begin(LED_OWNER_ACC, LED_COLLECT_STILL);
	assert(led_request_event(LED_OWNER_IMU, led_request_id(), led_event_id(), LED_FAILED) == LED_ADMITTED);
	host_now_ms = 101; physical_pressed = true; button_interrupt_handler(NULL, NULL, 1);
	host_step(351);
	assert(engine.winner.semantic == LED_BUTTON_HOLD && host_value == 10000);
	led_fault_publish(LED_OWNER_SYSTEM, LED_FAULT_SYSTEM, 0); host_step(401);
	assert(engine.winner.semantic == LED_BLOCKING_FAULT && host_role == LED_ROLE_NEGATIVE);
	led_fault_publish(LED_OWNER_SYSTEM, LED_FAULT_NONE, 0); host_step(601);
	assert(engine.winner.semantic == LED_BUTTON_HOLD && host_value == 10000);
	led_fault_publish(LED_OWNER_TCAL, LED_FAULT_SAFETY, 0); host_step(701);
	assert(engine.winner.semantic == LED_SAFETY_FAULT && host_role == LED_ROLE_NEGATIVE);
	led_fault_publish(LED_OWNER_TCAL, LED_FAULT_NONE, 0); host_step(851);
	assert(engine.winner.semantic == LED_BUTTON_HOLD && host_value == 10000);
	led_power_publish(LED_POWER_BATTERY, true); host_step(901);
	assert(engine.winner.semantic == LED_LOW_BATTERY);
	led_power_publish(LED_POWER_BATTERY, false); host_step(1101);
	assert(engine.winner.semantic == LED_BUTTON_HOLD && host_value == 0);
	led_quiesce(); host_step(1151);
	assert(engine.quiesced && host_value == 0);
}

static void deliberate_cancel_and_refusal(void)
{
	reset_case(LED_CAP_MONO_GPIO);
	add_action(100, EDGE, true); add_action(5500, EDGE, false);
	run_button(7200);
	assert(saw_cancel && !saw_exit && !engine.button_hold_active && !press_time);
	assert(power_requests.state == POWER_REQUEST_EMPTY && !queued_at_ms && !click_notices);
	assert(pair_requests == (CONFIG_USER_EXTRA_ACTIONS ? 0U : 1U));
	reset_case(LED_CAP_RGB_PWM);
	add_action(100, EDGE, true); add_action(1000, OTA_RESERVE, false); add_action(1300, EDGE, false);
	run_button(3500);
	assert(saw_failed && !saw_exit && !engine.button_hold_active && !press_time && !queued_at_ms);
	assert(power_requests.state == POWER_REQUEST_EMPTY && power_requests.ota_reboot == POWER_OTA_REBOOT_RESERVED);
	assert(click_notices == 0); /* Refused after release is not another click. */
	assert(watchdog_pauses == 0 && idle_waits >= 2 && watchdog_idle && watchdog_feed_ms < 1300);
	reset_case(LED_CAP_RGB_PWM);
	add_action(100, EDGE, true); add_action(900, OTA_ACTIVE, false); add_action(1500, EDGE, false);
	run_button(3500);
	assert(saw_failed && !saw_exit && !engine.button_hold_active && !press_time);
	assert(click_notices == 0 && power_requests.state == POWER_REQUEST_EMPTY && !queued_at_ms);
}
static void pending_new_tap(void)
{
	physical_pressed = true; host_now_ms = 1400; button_interrupt_handler(NULL, NULL, 1);
	physical_pressed = false; host_now_ms = 1500; button_interrupt_handler(NULL, NULL, 1);
}
static void pending_new_press(void)
{
	physical_pressed = false; host_now_ms = 1300; button_interrupt_handler(NULL, NULL, 1);
	physical_pressed = true; host_now_ms = 1400; button_interrupt_handler(NULL, NULL, 1);
}
static void irq_delivery_cannot_split_identity_and_clear(void)
{
	reset_case(LED_CAP_MONO_GPIO); host_now_ms = 1300;
	last_press_started_at = 100; last_press_duration = 1200;
	irq_deferred = pending_new_tap;
	button_release_consume(100);
	assert(!irq_depth && !irq_deferred && last_press_started_at == 1400 && last_press_duration == 100);
	reset_case(LED_CAP_MONO_GPIO); host_now_ms = 1300;
	press_time = 100; physical_pressed = true; irq_deferred = pending_new_press;
	press_generation = led_button_input();
	button_press_cancel(100);
	assert(!irq_depth && !irq_deferred && press_time == 1400 && physical_pressed);
	button_status = true;
	button_status_clear_if_idle();
	assert(button_status); /* Old cleanup cannot drop the new held input's veto. */
	reset_case(LED_CAP_MONO_GPIO); host_now_ms = 1300;
	last_press_started_at = 100; last_press_duration = 1200;
	irq_deferred = pending_new_tap;
	button_press_cancel(100);
	assert(last_press_started_at == 1400 && last_press_duration == 100);
}

static void fresh_input_survives_late_veto(void)
{
	reset_case(LED_CAP_RGB_PWM);
	add_action(100, EDGE, true); add_action(1300, EDGE, false);
	add_action(1400, EDGE, true); add_action(1500, EDGE, false);
	add_action(1600, OTA_RESERVE, false);
	run_button(2900);
	assert(saw_exit && saw_failed && !queued_at_ms && manual_request_attempts == 0);
	assert(click_notices == 1 && !press_time && !button_status);
	assert(power_requests.state == POWER_REQUEST_EMPTY);
	reset_case(LED_CAP_RGB_PWM);
	add_action(100, EDGE, true); add_action(1300, EDGE, false);
	add_action(1500, EDGE, true); add_action(1600, OTA_RESERVE, false);
	run_button(2300);
	/* The newer physical feedback outranks the old handler's ordinary refusal.
	 * Check its real terminal receipt, not visibility behind a held press. */
	assert(saw_exit && !saw_failed && !queued_at_ms && manual_request_attempts == 0);
	assert(engine.owners[LED_OWNER_SYSTEM].terminal == LED_FAILED);
	assert(engine.events[LED_OWNER_SYSTEM].present && engine.events[LED_OWNER_SYSTEM].semantic == LED_FAILED);
	assert(press_time == 1500 && physical_pressed && button_status && engine.button_hold_active);
	assert(engine.winner.semantic == LED_BUTTON_HOLD && engine.winner.origin_ms == 1500);
	assert(host_role == LED_ROLE_INTERACTION && host_value == 10000);
	assert(!click_notices && power_requests.state == POWER_REQUEST_EMPTY);
}

static void invisible_output_never_adds_manual_wait(void)
{
	reset_case(LED_CAP_NO_LED);
	add_action(100, EDGE, true); add_action(1300, EDGE, false);
	run_button(3500);
	assert(queued_at_ms == 1300 && !saw_exit && !host_writes);
	assert(power_requests.state == POWER_REQUEST_QUEUED);
	reset_case(LED_CAP_MONO_PWM); host_hardware.global_limit_pptt = 0;
	add_action(100, EDGE, true); add_action(1300, EDGE, false);
	run_button(3500);
	assert(queued_at_ms == 1300 && !saw_exit && !host_writes);
	assert(power_requests.state == POWER_REQUEST_QUEUED);
}

static void protective_priority_and_reversible_veto(void)
{
	reset_case(LED_CAP_RGB_PWM);
	add_action(100, EDGE, true); add_action(1300, EDGE, false); add_action(1600, PROTECTIVE_OFF, false);
	run_button(2500);
	assert(saw_exit && engine.quiesced && !engine.button_hold_active && physical_offs == 1);
	assert(power_notice_ms == 1600 && host_value == 0 && power_requests.physical_started);
	assert(!queued_at_ms && !press_time && manual_request_attempts == 0);
	reset_case(LED_CAP_RGB_PWM);
	add_action(100, EDGE, true); add_action(1300, EDGE, false); add_action(1600, OTA_RESERVE, false);
	run_button(3000);
	assert(saw_exit && saw_failed && engine.owners[LED_OWNER_SYSTEM].semantic == LED_NONE);
	assert(!queued_at_ms && !engine.button_hold_active && power_requests.state == POWER_REQUEST_EMPTY);
	assert(manual_request_attempts == 0);
	/* OTA begins after terminal single-click recognition but before commit.
	 * esb_ota_is_active alone must prevent the new delayed button request. */
	reset_case(LED_CAP_RGB_PWM);
	add_action(100, EDGE, true); add_action(900, EDGE, false); add_action(2220, OTA_ACTIVE, false);
	run_button(4000);
	assert(saw_exit && saw_failed && !queued_at_ms && manual_request_attempts == 0);
	assert(power_requests.state == POWER_REQUEST_EMPTY && engine.owners[LED_OWNER_SYSTEM].semantic == LED_NONE);
	/* Reservation appears in the final sleep, after the last loop check. */
	reset_case(LED_CAP_MONO_GPIO);
	add_action(100, EDGE, true); add_action(1300, EDGE, false); add_action(3100, OTA_RESERVE, false);
	run_button(4000);
	assert(saw_exit && saw_failed && !queued_at_ms && manual_request_attempts == 0);
	assert(power_requests.state == POWER_REQUEST_EMPTY && engine.owners[LED_OWNER_SYSTEM].semantic == LED_NONE);
	reset_case(LED_CAP_RGB_PWM);
	add_action(100, EDGE, true); add_action(1300, EDGE, false);
	add_action(1600, SAFETY_ON, false); add_action(1800, SAFETY_OFF, false);
	run_button(4000);
	assert(queued_at_ms == 1300 + LED_MANUAL_EXIT_MS && exit_origin_ms == 1100);
	reset_case(LED_CAP_MONO_GPIO);
	add_action(100, EDGE, true); add_action(1300, EDGE, false); add_action(1600, LOW_ON, false);
	run_button(1300 + LED_MANUAL_EXIT_MS + 1);
	assert(queued_at_ms == 1300 + LED_MANUAL_EXIT_MS && engine.winner.semantic == LED_LOW_BATTERY);
	host_step(4000);
	assert(engine.low && engine.winner.semantic == LED_MANUAL_EXIT && exit_origin_ms == 1100);
}
static void stale_hold_and_command_budget(void)
{
	reset_case(LED_CAP_MONO_GPIO);
	uint32_t old = led_button_input();
	assert(led_button_hold(old, true, 0) == LED_ADMITTED);
	uint32_t current = led_button_input();
	assert(led_button_hold(old, true, 0) == LED_STALE && !engine.button_hold_active);
	assert(led_button_hold(current, true, 0) == LED_ADMITTED);
	assert(led_button_hold(old, false, 0) == LED_STALE && engine.button_hold_active);
	led_quiesce();
	assert(led_button_hold(old, true, 0) == LED_SHUTDOWN);
	reset_case(LED_CAP_MONO_GPIO);
	assert(sys_command_shutdown_request(led_request_id(), led_event_id(), led_event_id()) == 0);
	assert(host_now_ms == 1500 && power_requests.request == SYS_POWER_REQ_SYSTEM_OFF);
	assert(engine.winner.semantic == LED_EXIT_PENDING && host_value == 0);
	reset_case(LED_CAP_MONO_GPIO);
	assert(sys_user_reboot() == 0);
	assert(host_now_ms == 0 && power_requests.request == SYS_POWER_REQ_REBOOT);
	assert(engine.owners[LED_OWNER_SYSTEM].semantic != LED_MANUAL_EXIT);
}
#define IGNORE_RESET 0
#define POWER_RESETREAS_RESETPIN_Msk 1U
#define POWER_RESETREAS_OFF_Msk (1U << 16)
static uint32_t sys_get_reset_reason(void) { return host_reset_reason; }
static uint8_t reboot_counter_read(void) { return 100; }
static bool dock_read(void) { return false; }
static bool chg_read(void) { return false; }
static bool stby_read(void) { return false; }
static bool vin_read(void) { return false; }
static bool vbus_read(void) { return host_vbus_present; }
static int64_t system_uptime_since_boot_ms(void) { return host_now_ms; }
#define main startup_main
#include "startup_production.inc"
#undef main

static void startup_pulses_without_fake_input_or_ready(void)
{
	const uint32_t reasons[] = {0, POWER_RESETREAS_OFF_Msk};
	const enum led_capability capabilities[] = {LED_CAP_MONO_GPIO, LED_CAP_RGB_PWM};
	for (unsigned reason = 0; reason < sizeof(reasons) / sizeof(reasons[0]); ++reason) {
		for (unsigned cap = 0; cap < sizeof(capabilities) / sizeof(capabilities[0]); ++cap) {
			reset_case(capabilities[cap]);
			host_reset_reason = reasons[reason];
			assert(startup_main() == 0 && host_now_ms == 0 && reset_requests == 1);
			for (uint32_t time = 0; time < 1200; ++time) {
				host_now_ms = time;
				if (time == 250) led_startup(); /* Duplicate cannot shift the origin. */
				uint32_t wait = host_step(time);
				assert(wait > 0 && wait <= 200 - time % 200);
				assert(engine.winner.semantic == LED_STARTUP && engine.winner.origin_ms == 0);
				assert(host_role == LED_ROLE_NEUTRAL && host_level == LED_LEVEL_NOTICE);
				assert(host_value == (time % 400 < 200 ? 10000 : 0));
				assert(!engine.ready && !engine.button_hold_active);
				assert(!button_status && !press_generation && !click_notices);
			}
			host_step(1200);
			assert(engine.winner.semantic == LED_NONE && host_value == 0 && !engine.ready);
			led_startup(); /* Idempotence extends beyond expiration. */
			host_step(1200);
			assert(engine.winner.semantic == LED_NONE && host_value == 0);
			host_step(2400);
			assert(engine.winner.semantic == LED_NONE && host_value == 0);
		}
	}
}

static void startup_uses_original_local_epoch(void)
{
	const uint32_t origins[] = {517, UINT32_MAX - 350U};
	const uint32_t samples[] = {0, 199, 200, 399, 400, 799, 800, 999, 1000, 1199};
	for (unsigned i = 0; i < sizeof(origins) / sizeof(origins[0]); ++i) {
		reset_case(LED_CAP_MONO_GPIO);
		host_now_ms = origins[i];
		assert(startup_main() == 0 && host_now_ms == origins[i]);
		for (unsigned j = 0; j < sizeof(samples) / sizeof(samples[0]); ++j) {
			uint32_t age = samples[j];
			host_step(origins[i] + age);
			assert(engine.winner.semantic == LED_STARTUP && engine.winner.origin_ms == origins[i]);
			assert(host_value == (age % 400 < 200 ? 10000 : 0));
		}
		host_step(origins[i] + 1200U);
		assert(engine.winner.semantic == LED_NONE && host_value == 0);
	}
}

static void startup_restores_real_state(void)
{
	reset_case(LED_CAP_RGB_PWM);
	host_begin(LED_OWNER_SENSOR, LED_INITIALIZING);
	assert(startup_main() == 0);
	host_step(300); assert(engine.winner.semantic == LED_STARTUP && host_value == 0);
	host_step(400); assert(engine.winner.semantic == LED_STARTUP && host_value == 10000);
	host_step(1199); assert(engine.winner.semantic == LED_STARTUP && host_value == 0);
	host_step(1200); assert(engine.winner.semantic == LED_INITIALIZING && !engine.ready);

	reset_case(LED_CAP_RGB_PWM);
	assert(startup_main() == 0);
	const struct led_connection_facts ready = {
		.radio_required = true, .paired = true, .healthy = true, .output_ready = true
	};
	led_connection_publish(&ready);
	host_step(1199); assert(engine.winner.semantic == LED_STARTUP && engine.ready);
	host_step(1200); assert(engine.winner.semantic == LED_READY && engine.ready);
}

static void startup_preemption_does_not_extend_window(void)
{
	reset_case(LED_CAP_MONO_GPIO);
	assert(startup_main() == 0);
	host_step(0); assert(engine.winner.semantic == LED_STARTUP && host_value == 10000);
	host_now_ms = 100;
	struct led_token task = host_begin(LED_OWNER_ACC, LED_WAIT_STILL);
	host_step(100); assert(engine.winner.semantic == LED_WAIT_STILL);
	host_now_ms = 350; assert(led_state(task, 2, LED_NONE) == LED_ADMITTED);
	host_step(350); assert(engine.winner.semantic == LED_STARTUP && host_value == 0);
	host_step(400); assert(engine.winner.semantic == LED_STARTUP && host_value == 10000);
	host_step(1200); assert(engine.winner.semantic == LED_NONE && host_value == 0);

	const enum led_fault_kind faults[] = {LED_FAULT_SENSOR, LED_FAULT_SAFETY};
	const enum led_semantic fault_semantics[] = {LED_SENSOR_FAULT, LED_SAFETY_FAULT};
	for (unsigned i = 0; i < sizeof(faults) / sizeof(faults[0]); ++i) {
		reset_case(LED_CAP_RGB_PWM);
		assert(startup_main() == 0);
		host_step(0); host_now_ms = 100;
		led_fault_publish(LED_OWNER_SENSOR, faults[i], 0);
		host_step(100); assert(engine.winner.semantic == fault_semantics[i]);
		host_step(1300); assert(engine.winner.semantic == fault_semantics[i]);
		led_fault_publish(LED_OWNER_SENSOR, LED_FAULT_NONE, 0);
		host_step(1300); assert(engine.winner.semantic == LED_NONE && host_value == 0);
		led_startup(); host_step(1300);
		assert(engine.winner.semantic == LED_NONE && host_value == 0);
	}

	reset_case(LED_CAP_RGB_PWM);
	assert(startup_main() == 0);
	host_step(0); host_now_ms = 100; led_quiesce(); host_step(100);
	assert(engine.quiesced && engine.winner.priority == LED_PRIORITY_SHUTDOWN && host_value == 0);
	led_startup(); host_step(800);
	assert(engine.quiesced && engine.winner.priority == LED_PRIORITY_SHUTDOWN && host_value == 0);
}

static void startup_yields_to_real_feedback(void)
{
	reset_case(LED_CAP_RGB_PWM);
	assert(startup_main() == 0);
	host_now_ms = 100; physical_pressed = true;
	button_interrupt_handler(NULL, NULL, 1);
	host_step(100); assert(engine.winner.semantic == LED_BUTTON_HOLD && host_value == 10000);

	reset_case(LED_CAP_RGB_PWM);
	assert(startup_main() == 0);
	host_now_ms = 100; led_power_publish(LED_POWER_BATTERY, true);
	host_step(100); assert(engine.winner.semantic == LED_LOW_BATTERY);
	host_step(2100); assert(engine.winner.semantic == LED_NONE && host_value == 0);

	reset_case(LED_CAP_RGB_PWM);
	assert(startup_main() == 0);
	host_now_ms = 100;
	assert(led_request_event(LED_OWNER_ACC, led_request_id(), led_event_id(), LED_FAILED) == LED_ADMITTED);
	host_step(100); assert(engine.winner.semantic == LED_FAILED);

	reset_case(LED_CAP_RGB_PWM);
	assert(startup_main() == 0);
	host_now_ms = 100; led_identify();
	host_step(100); assert(engine.winner.semantic == LED_IDENTIFY);
}

static void startup_usb_prevents_unplugged_shutdown(void)
{
#if USER_SHUTDOWN_ENABLED
	for (unsigned plugged = 0; plugged < 2; ++plugged) {
		reset_case(LED_CAP_RGB_PWM);
		host_reset_reason = POWER_RESETREAS_RESETPIN_Msk;
		host_vbus_present = plugged != 0; /* VIN remains absent independently. */
		assert(startup_main() == 0);
		if (plugged) {
			assert(power_requests.request == SYS_POWER_REQ_NONE && manual_request_attempts == 0);
			assert(!saw_exit && physical_offs == 0 && physical_reboots == 0);
		} else {
			assert(power_requests.request == SYS_POWER_REQ_SYSTEM_OFF && manual_request_attempts == 1);
			assert(saw_exit);
		}
	}
#endif
}

static void startup_pairing_actions(void)
{
	reset_case(LED_CAP_RGB_PWM);
	physical_pressed = true;
	host_vbus_present = true;
	assert(startup_main() == 0 && host_now_ms == 5001);
	assert(pair_requests == (CONFIG_USER_EXTRA_ACTIONS ? 0U : 1U));
	pair_requests = 0;
	sys_reset_mode(2);
	assert(pair_requests == 1);
}

#if USB_DEVICE_ENABLED
static void usb_before_coincident_button_deadline(void)
{
	reset_case(LED_CAP_RGB_PWM);
	add_action(449, EDGE, true); /* The 51 ms debounce expires at USB startup. */
	run_button(501);
	assert(usb_calls == 1 && usb_serviced[0] == 500);
	assert(!button_status_at_usb_start && button_status);
}

static void usb_during_hold_and_exit(void)
{
	reset_case(LED_CAP_RGB_PWM);
	add_action(100, EDGE, true);
	add_action(527, USB_CONFIG, true);
	add_action(1177, USB_CONFIG, false);
	add_action(1300, EDGE, false);
	add_action(1463, USB_CONFIG, true);
	add_action(2521, USB_CONFIG, false);
	add_action(15000, USB_CONFIG, true);
	add_action(16020, USB_CONFIG, false);
	run_button(17000);

	/* Neither the release wait nor the fade may defer USB to the next button tick. */
	const uint32_t expected[] = {500, 527, 600, 1177, 1463, 2463, 2521, 15000, 16000, 16020};
	assert(usb_calls == sizeof(expected) / sizeof(expected[0]) && !memcmp(expected, usb_serviced, sizeof(expected)));
	assert(saw_exit && queued_at_ms == 1300 + LED_MANUAL_EXIT_MS && manual_request_attempts == 1);
	assert(idle_waits == 2 && watchdog_idle);
}
#endif

int main(void)
{
#if USB_DEVICE_ENABLED
	usb_before_coincident_button_deadline();
	usb_during_hold_and_exit();
	puts("USB deadlines, lifecycle wakeups during hold and exit, and watchdog idle/resume passed");
#else
	qualified_release_preempts_older_click_deadline();
	startup_pulses_without_fake_input_or_ready(); startup_uses_original_local_epoch();
	startup_restores_real_state(); startup_preemption_does_not_extend_window();
	startup_yields_to_real_feedback();
	startup_usb_prevents_unplugged_shutdown();
	startup_pairing_actions();
	held_release_and_complete(); short_hold_release_and_single_click();
	fresh_input_survives_late_veto(); invisible_output_never_adds_manual_wait();
	irq_delivery_cannot_split_identity_and_clear();
	physical_origin_and_duplicate_edges(); release_boundaries_between_polls();
	physical_press_priority_and_phase_restoration();
	deliberate_cancel_and_refusal(); protective_priority_and_reversible_veto(); stale_hold_and_command_budget();
	puts("Actual button ISR/thread/power owner: physical-origin full/marker/linear fade, 999/1000/1001ms qualification, inherited release phase, provenance races, cancellation/refusal and unchanged short/protected/command paths passed");
#endif
	return 0;
}
