#include "globals.h"
#include "test_mode.h"
#include "connection/connection.h"
#include "connection/esb.h"
#include "connection/tracker_events.h"
#include "system/esb_ota.h"
#include "system.h"
#include "usb.h"
#include "watchdog.h"

#include <zephyr/drivers/gpio.h>
#include <zephyr/sys/reboot.h>
#include <hal/nrf_power.h>
#include <errno.h>

#define BUTTON_EXISTS DT_NODE_HAS_PROP(DT_ALIAS(sw0), gpios)
#define HEATED_BUTTON_EXISTS (CONFIG_SENSOR_TCAL_HEATED && DT_NODE_HAS_PROP(DT_ALIAS(heater_button), gpios))

#if HEATED_BUTTON_EXISTS
#include "sensor/calibration/tcal_heated.h"
#endif

LOG_MODULE_DECLARE(system, LOG_LEVEL_INF);

#if BUTTON_EXISTS || HEATED_BUTTON_EXISTS || USB_DEVICE_ENABLED
#define CONTROL_BUTTON BIT(0)
#define CONTROL_USB BIT(1)
static K_EVENT_DEFINE(control_events);

#if USB_DEVICE_ENABLED
void sys_control_usb_wake(void)
{
	k_event_post(&control_events, CONTROL_USB);
}
#endif

static void control_thread(void);
K_THREAD_DEFINE(control_thread_id, CONFIG_USB_CTRL_THREAD_STACK_SIZE, control_thread,
	NULL, NULL, NULL, CONTROL_THREAD_PRIORITY, 0, 0);
#endif

#if HEATED_BUTTON_EXISTS
static const struct gpio_dt_spec heater_button = GPIO_DT_SPEC_GET(DT_ALIAS(heater_button), gpios);
static struct gpio_callback heated_button_cb;
static struct k_spinlock heated_button_lock;
static bool heated_button_edge;
static bool heated_button_ready;
/* Require a debounced release at boot, and after an ambiguous GPIO read. */
static bool heated_button_handled = true;
static int heated_button_level = -1;
static int64_t heated_button_changed_at;

static void heated_button_interrupt(const struct device *dev, struct gpio_callback *cb, uint32_t pins)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(cb);
	ARG_UNUSED(pins);
	k_spinlock_key_t key = k_spin_lock(&heated_button_lock);
	heated_button_edge = true;
	k_spin_unlock(&heated_button_lock, key);
	k_event_post(&control_events, CONTROL_BUTTON);
}

static int sys_heated_button_init(void)
{
	if (!gpio_is_ready_dt(&heater_button)) {
		return -ENODEV;
	}
	int err = gpio_pin_configure_dt(&heater_button, GPIO_INPUT);
	if (err) {
		return err;
	}
	gpio_init_callback(&heated_button_cb, heated_button_interrupt, BIT(heater_button.pin));
	err = gpio_add_callback(heater_button.port, &heated_button_cb);
	if (err) {
		return err;
	}
	err = gpio_pin_interrupt_configure_dt(&heater_button, GPIO_INT_EDGE_BOTH);
	if (err) {
		gpio_remove_callback(heater_button.port, &heated_button_cb);
		return err;
	}
	heated_button_ready = true;
	return 0;
}

SYS_INIT(sys_heated_button_init, APPLICATION, CONFIG_APPLICATION_INIT_PRIORITY);

static int64_t heated_button_poll(bool ota_busy)
{
	if (!heated_button_ready) {
		return 0;
	}
	int level = gpio_pin_get_dt(&heater_button);
	int64_t now = k_uptime_get();
	/* Serialize the final gesture decision with the ISR, after the GPIO
	 * sample. An edge during the read invalidates that hold too. The consumed
	 * gesture linearizes here; never hold this lock across heater admission. */
	k_spinlock_key_t key = k_spin_lock(&heated_button_lock);
	bool edge = heated_button_edge;
	heated_button_edge = false;
	if (level < 0) {
		heated_button_level = -1;
		heated_button_handled = true;
		k_spin_unlock(&heated_button_lock, key);
		return 0;
	}
	/* Even a release/repress between polls breaks a continuous hold. */
	if (edge || level != heated_button_level) {
		heated_button_level = level;
		heated_button_changed_at = now;
	}
	int64_t deadline = 0;
	if (level == 0) {
		if (heated_button_handled) {
			deadline = heated_button_changed_at + 50;
			if (now >= deadline) {
				heated_button_handled = false;
				deadline = 0;
			}
		}
		k_spin_unlock(&heated_button_lock, key);
		return deadline;
	}
	if (heated_button_handled) {
		k_spin_unlock(&heated_button_lock, key);
		return 0;
	}
	deadline = heated_button_changed_at + 3000;
	if (now < deadline) {
		k_spin_unlock(&heated_button_lock, key);
		return deadline;
	}
	/* Consume rejected gestures too: clearing a blocker is not a new press. */
	heated_button_handled = true;
	k_spin_unlock(&heated_button_lock, key);
	if (ota_busy || sensor_tcal_heated_busy()) {
		led_request_event(LED_OWNER_TCAL, led_request_id(), led_event_id(), LED_REJECTED);
		return 0;
	}
	int err = sensor_tcal_heated_start(CONFIG_SENSOR_TCAL_HEATED_DEFAULT_TARGET_C);
	if (err) {
		LOG_WRN("Heated T-Cal button start rejected: %d", err);
	}
	return 0;
}
#endif

#if BUTTON_EXISTS // Alternate button if available to use as "reset key"
static const struct gpio_dt_spec button0 = GPIO_DT_SPEC_GET(DT_ALIAS(sw0), gpios);
static int64_t press_time = 0;
static int64_t last_press_duration = 0;
/* Provenance makes consuming a recognized hold's release distinct from any
 * later tap that arrives while its reversible exit cue is running. */
static int64_t last_press_started_at = 0;
static uint32_t press_generation;
static uint32_t last_press_generation;
static bool button_held_from_init;
static bool button_wait_release;

static void button_interrupt_handler(const struct device *dev, struct gpio_callback *cb, uint32_t pins)
{
	int level = gpio_pin_get_dt(&button0);
	if (level < 0) {
		/* Unknown is neither a press nor a completed release gesture. */
		if (press_generation) {
			led_button_hold(press_generation, false, 0);
		}
		press_generation = 0;
		press_time = 0;
		last_press_duration = 0;
		k_event_post(&control_events, CONTROL_BUTTON);
		return;
	}
	bool pressed = level > 0;
	if (pressed) {
		if (button_wait_release || press_generation) return;
		int64_t current_time = k_uptime_get();
		press_time = current_time;
		press_generation = led_button_input();
		/* Feedback facts only: all hardware remains owned by the LED worker. */
		led_button_hold(press_generation, true, (uint32_t)current_time);
		k_event_post(&control_events, CONTROL_BUTTON);
		return;
	}
	button_wait_release = false;
	button_held_from_init = false;
	if (press_generation) {
		int64_t duration = k_uptime_get() - press_time;
		if (duration > 50) { /* Preserve business debounce independently of light. */
			last_press_duration = duration;
			last_press_started_at = press_time;
			last_press_generation = press_generation;
		}
		/* A qualified release keeps its visual phase until atomic handoff.
		 * Clearing it here would expose background before the thread polls. */
		if (duration < LED_BUTTON_HOLD_MS) {
			led_button_hold(press_generation, false, 0);
		}
		press_time = 0;
		press_generation = 0;
	}
	k_event_post(&control_events, CONTROL_BUTTON);
}

static void button_release_consume(int64_t original_press_time)
{
	unsigned int key = irq_lock();
	if (last_press_started_at == original_press_time) {
		last_press_duration = 0;
	}
	irq_unlock(key);
}

static void button_press_cancel(int64_t original_press_time)
{
	unsigned int key = irq_lock();
	if (press_generation && press_time == original_press_time) {
		press_time = 0;
		press_generation = 0;
	}
	/* A release can race a held timeout/OTA refusal just before this cleanup. */
	if (last_press_started_at == original_press_time) {
		last_press_duration = 0;
	}
	irq_unlock(key);
}

static void button_status_clear_if_idle(void)
{
	/* Old handlers cannot release the sleep veto of newer queued/held input.
	 * Keep the check and status write indivisible with respect to GPIO ISR. */
	unsigned int key = irq_lock();
	if (!press_generation && last_press_duration <= 50) {
		set_status(SYS_STATUS_BUTTON_PRESSED, false);
	}
	irq_unlock(key);
}

static struct gpio_callback button_cb_data;

static int sys_button_init(void)
{
#ifdef NRF_RESET
#ifdef RESET_RESETREAS_VBUS_Msk
	bool reset_vbus_reset = sys_get_reset_reason() & RESET_RESETREAS_VBUS_Msk;
#else
	/* SoCs without USB (e.g. nRF54L15) have no VBUS reset reason. */
	bool reset_vbus_reset = false;
#endif
#else
	bool reset_vbus_reset = sys_get_reset_reason() & POWER_RESETREAS_VBUS_Msk;
#endif
	int err = gpio_pin_configure_dt(&button0, GPIO_INPUT);
	if (err) {
		return err;
	}
	gpio_init_callback(&button_cb_data, button_interrupt_handler, BIT(button0.pin));
	err = gpio_add_callback(button0.port, &button_cb_data);
	if (err) {
		return err;
	}
	unsigned int key = irq_lock();
	err = gpio_pin_interrupt_configure_dt(&button0, GPIO_INT_EDGE_BOTH);
	int level = gpio_pin_get_dt(&button0);
	/* Main owns the wake hold. A USB wake still exposes it to the DFU filter. */
	button_wait_release = level != 0;
	button_held_from_init = !reset_vbus_reset && level > 0;
	irq_unlock(key);
	if (err) {
		gpio_remove_callback(button0.port, &button_cb_data);
		return err;
	}
	return 0;
}

SYS_INIT(sys_button_init, APPLICATION, CONFIG_APPLICATION_INIT_PRIORITY);
#endif

bool button_read_filtered(void) // ignores initial press only if button was held since boot (e.g. wake key)
{
#if BUTTON_EXISTS // Alternate button if available to use as "reset key"
	return button_held_from_init ? false : gpio_pin_get_dt(&button0) > 0;
#else
	return false;
#endif
}

bool button_read(void)
{
#if BUTTON_EXISTS // Alternate button if available to use as "reset key"
	return gpio_pin_get_dt(&button0) > 0;
#else
	return false;
#endif
}

struct button_exit {
	int64_t press_time;
	int64_t deadline;
	struct led_token token;
	uint32_t request;
	uint32_t generation;
	bool hold;
	bool waiting_release;
	bool feedback;
	int result;
};

static int64_t earlier_deadline(int64_t a, int64_t b)
{
	return b && (!a || b < a) ? b : a;
}

static void button_exit_begin(struct button_exit *exit, bool hold, int64_t started, uint32_t generation)
{
	*exit = (struct button_exit){
		.press_time = started,
		.deadline = k_uptime_get() + 4001,
		.request = led_request_id(),
		.generation = generation,
		.hold = hold,
		.waiting_release = hold,
		.feedback = true,
	};
#if USER_SHUTDOWN_ENABLED
	if (hold) {
		LOG_INF("User shutdown requested");
		reboot_counter_write(0);
	}
#endif
}

/* A nonzero deadline keeps the gesture reversible. Only the final request owns the mailbox. */
static int64_t button_exit_step(struct button_exit *exit)
{
	bool reboot = !exit->hold || !USER_SHUTDOWN_ENABLED;
	int64_t now = k_uptime_get();
	if (exit->waiting_release) {
		bool held = button_read();
#if BUTTON_EXISTS
		unsigned int key = irq_lock();
		/* The boot-held button has no ISR generation. */
		held = held && press_generation == exit->generation && press_time == exit->press_time;
		irq_unlock(key);
#endif
		if (held) {
			if (now >= exit->deadline) {
				if (exit->generation) led_button_hold(exit->generation, false, 0);
				led_request_event(LED_OWNER_SYSTEM, exit->request, led_event_id(), LED_CANCELLED);
				exit->result = 1;
				return 0;
			}
			if (exit->feedback && !sys_exit_feedback_allowed(reboot)) {
				exit->feedback = false;
				if (exit->generation) led_button_hold(exit->generation, false, 0);
			}
			return earlier_deadline(exit->deadline, now + 20);
		}
#if BUTTON_EXISTS
		button_release_consume(exit->press_time);
#endif
		exit->waiting_release = false;
	}

	bool eligible = sys_exit_feedback_allowed(reboot);
	if (!exit->token.session && eligible && led_output_enabled()) {
		exit->token = led_begin(LED_OWNER_SYSTEM, exit->request);
		enum led_admission admitted = exit->generation
			? led_button_exit(exit->token, 1, exit->generation)
			: led_state(exit->token, 1, LED_MANUAL_EXIT);
		exit->deadline = admitted == LED_ADMITTED ? k_uptime_get() + LED_MANUAL_EXIT_MS : 0;
	}
	if (exit->token.session && exit->deadline) {
		if (eligible && now < exit->deadline) return earlier_deadline(exit->deadline, now + 20);
		if (!eligible) led_state(exit->token, 2, LED_NONE);
	}
	if (exit->generation) led_button_hold(exit->generation, false, 0);
	exit->result = eligible && sys_exit_feedback_allowed(reboot)
		? (reboot ? sys_request_system_reboot() : sys_request_system_off()) : -EBUSY;
	if (exit->result) {
		if (exit->token.session) led_result(exit->token, led_event_id(), LED_FAILED);
		else led_request_event(LED_OWNER_SYSTEM, exit->request, led_event_id(), LED_REJECTED);
	}
	return 0;
}

#if BUTTON_EXISTS
struct button_state {
	struct button_exit exit;
	int64_t group_deadline;
	uint32_t group_generation;
	int count;
};

static int64_t button_poll(struct button_state *state, bool ota_busy)
{
	struct button_exit *exit = &state->exit;
	while (1) {
		if (exit->request) {
			int64_t next = button_exit_step(exit);
			if (next) return next;
			if (exit->hold) {
				button_press_cancel(exit->press_time);
				if (exit->result > 0) {
#if CONFIG_USER_EXTRA_ACTIONS
					LOG_INF("Button hold timeout, shutdown canceled");
#else
					if (!ota_busy) esb_user_pair();
#endif
				} else if (exit->result < 0) {
					LOG_WRN("Button shutdown rejected: %d", exit->result);
				}
			}
			exit->request = 0;
		}

		/* Drain input queued during the fade before sleeping again. */
		unsigned int key = irq_lock();
		int64_t duration = last_press_duration;
		int64_t started = press_time;
		uint32_t generation = press_generation;
		bool released_hold = duration >= LED_BUTTON_HOLD_MS;
		if (duration > 50) {
			last_press_duration = 0;
			if (released_hold) {
				started = last_press_started_at;
				generation = last_press_generation;
			} else {
				state->group_generation = last_press_generation;
			}
		}
		irq_unlock(key);
		int64_t now = k_uptime_get();
		if (duration > 50 && !released_hold) {
			state->count++;
			LOG_INF("Button pressed %d times", state->count);
			state->group_deadline = now + 1001;
		}
		if ((duration > 50 || (generation && now - started > 50)) && !get_status(SYS_STATUS_BUTTON_PRESSED)) {
			set_status(SYS_STATUS_BUTTON_PRESSED, true);
		}
		if (released_hold || (generation && now - started >= LED_BUTTON_HOLD_MS && button_read())) {
			/* A qualified hold supersedes the previous group's quiet deadline. */
			state->group_deadline = 0;
			state->count = 0;
			if (!ota_busy) {
				button_exit_begin(exit, true, started, generation);
				continue;
			}
			LOG_INF("Button hold blocked by OTA");
			led_button_hold(generation, false, 0);
			button_press_cancel(started);
			led_request_event(LED_OWNER_SYSTEM, led_request_id(), led_event_id(), LED_REJECTED);
		}
		if (state->group_deadline && now >= state->group_deadline && (state->count != 1 || !generation)) {
			int count = state->count;
			state->count = 0;
			state->group_deadline = 0;
			LOG_INF("Button was pressed %d times", count);
			if (count != 1 && !press_generation && !button_read()) {
				enum led_admission feedback = led_button_group(state->group_generation, (uint32_t)count);
				if (feedback == LED_INVALID) {
					LOG_WRN("Button count feedback exceeds deadline limit: %d", count);
				}
			}
			tracker_event_notice(TRACKER_EVENT_KIND_BUTTON, BUTTON_CLICK_GROUP,
				(uint8_t)(count < 255 ? count : 255));
			tracker_events_notify();
			if (ota_busy) {
				LOG_INF("Button action blocked by OTA");
				led_request_event(LED_OWNER_SYSTEM, led_request_id(), led_event_id(), LED_REJECTED);
			} else if (count == 1) {
				if (test_mode_get()) {
					LOG_INF("Button reboot blocked by test mode");
					led_request_event(LED_OWNER_SYSTEM, led_request_id(), led_event_id(), LED_REJECTED);
				} else {
					button_exit_begin(exit, false, 0, state->group_generation);
				}
			}
#if CONFIG_USER_EXTRA_ACTIONS
			if (!ota_busy) sys_reset_mode(count - 1);
#endif
			if (exit->request) continue;
		}
		if (!state->group_deadline && get_status(SYS_STATUS_BUTTON_PRESSED)) {
			button_status_clear_if_idle();
		}
		key = irq_lock();
		int64_t press_deadline = press_generation
			? press_time + (get_status(SYS_STATUS_BUTTON_PRESSED) ? LED_BUTTON_HOLD_MS : 51) : 0;
		irq_unlock(key);
		/* A failed GPIO read can leave a due hold waiting for its release IRQ. */
		if (press_deadline && press_deadline <= now) press_deadline = now + 20;
		/* A terminal click must not reboot the device during a newer hold. */
		if (press_deadline && state->count == 1) return press_deadline;
		return earlier_deadline(press_deadline, state->group_deadline);
	}
}
#endif

#if BUTTON_EXISTS || HEATED_BUTTON_EXISTS || USB_DEVICE_ENABLED
static void control_thread(void)
{
#if USB_DEVICE_ENABLED
	int64_t usb_deadline = k_uptime_get() + 500;
	bool usb_started = false;
#endif
#if BUTTON_EXISTS
	struct button_state button = {0};
#endif
	uint32_t events = CONTROL_BUTTON;
	int64_t button_deadline = 0;
	if (watchdog_register_thread(WDT_CHANNEL_BUTTON, 0) < 0) {
		LOG_ERR("Control watchdog registration failed");
		sys_reboot(SYS_REBOOT_COLD);
		return;
	}

	while (1) {
#if USB_DEVICE_ENABLED
		if ((usb_started && (events & CONTROL_USB)) || (usb_deadline && k_uptime_get() >= usb_deadline)) {
			usb_started = true;
			usb_deadline = usb_ctrl_step();
		}
#endif
#if BUTTON_EXISTS || HEATED_BUTTON_EXISTS
		if ((events & CONTROL_BUTTON) || (button_deadline && k_uptime_get() >= button_deadline)) {
			bool ota_busy = esb_ota_is_active() || connection_get_ota_suppressed();
			button_deadline = 0;
#if HEATED_BUTTON_EXISTS
			button_deadline = heated_button_poll(ota_busy);
#endif
#if BUTTON_EXISTS
			button_deadline = earlier_deadline(button_deadline, button_poll(&button, ota_busy));
#endif
		}
#endif
		int64_t deadline = button_deadline;
#if USB_DEVICE_ENABLED
		deadline = earlier_deadline(deadline, usb_deadline);
#endif
		if (deadline) watchdog_feed(WDT_CHANNEL_BUTTON);
		else watchdog_pause(WDT_CHANNEL_BUTTON);
		events = k_event_wait_safe(&control_events, CONTROL_BUTTON | CONTROL_USB, false,
			deadline ? K_TIMEOUT_ABS_MS(deadline) : K_FOREVER);
		if (!deadline) watchdog_resume(WDT_CHANNEL_BUTTON);
	}
}
#endif

int sys_user_shutdown(void)
{
#if BUTTON_EXISTS
	unsigned int input_key = irq_lock();
	int64_t original_press_time = press_time;
	uint32_t hold_generation = press_generation;
	irq_unlock(input_key);
#else
	int64_t original_press_time = 0;
	uint32_t hold_generation = 0;
#endif
	struct button_exit exit;
	button_exit_begin(&exit, true, original_press_time, hold_generation);
	int64_t deadline;
	while ((deadline = button_exit_step(&exit))) {
		int64_t remaining = deadline - k_uptime_get();
		if (remaining > 0) k_msleep(remaining);
	}
	return exit.result;
}
