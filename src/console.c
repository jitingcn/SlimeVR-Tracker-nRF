#include "console.h"
#include "console_internal.h"

#if SLIMENRF_CONSOLE_ENABLED

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/printk.h>

#include "build_defines.h"
#include "thread_priority.h"
#include "system/led.h"
#if CONFIG_LED_DEBUG
#include "system/led_debug.h"
#endif
#if CONFIG_SENSOR_USE_TCAL
#include "sensor/calibration/tcal_runtime.h"
#endif

#if USB_CONSOLE_IS_CDC || UART_CONSOLE_EXISTS
#include <zephyr/device.h>
#include <zephyr/drivers/uart.h>
#include <ctype.h>
#include <errno.h>
#include <string.h>
#else
#include "system/rtt_console.h"
#endif

/*
 * Interactive console over the chosen console device. UART input is parsed
 * by the private IRQ line editor below; the worker stays blocked on its queue
 * while USB is disconnected.
 */
LOG_MODULE_REGISTER(console, LOG_LEVEL_INF);
#if CONFIG_LED_DEBUG
static uint32_t console_led_session = 1;
#endif

static void console_thread(void);

#define CONSOLE_RESET_CONFIRM_MS 10000
static enum console_reset_target console_reset_armed;
static int64_t console_reset_deadline;

#if USB_CONSOLE_IS_CDC || UART_CONSOLE_EXISTS
static const struct device *const console_uart_dev = DEVICE_DT_GET(DT_CHOSEN(zephyr_console));
static uint32_t console_command_session;
static uint32_t console_command_loss_generation;
#if USB_CONSOLE_IS_CDC
static struct k_thread console_thread_id;
static K_THREAD_STACK_DEFINE(console_thread_stack, 1536);
static bool console_thread_started;
#endif
static void console_uart_irq(const struct device *dev, void *user_data);

#define CONSOLE_LINE_QUEUE_DEPTH 4
#define CONSOLE_ECHO_BUFFER_SIZE 512
#define CONSOLE_INPUT_DRAIN_MAX 4096
#define CONSOLE_LINE_MAX_LEN CONFIG_CONSOLE_INPUT_MAX_LINE_LEN

BUILD_ASSERT(CONSOLE_LINE_MAX_LEN >= 2, "Console line buffer must hold an empty line");

struct console_line_message {
	uint32_t epoch;
	uint32_t session;
	/* Losses are ordered with completed lines, not worker dispatch. */
	uint32_t loss_generation;
#if CONFIG_SENSOR_USE_TCAL
	uint32_t input_generation;
#endif
#if CONFIG_LED_DEBUG
	uint32_t led_session;
#endif
	char line[CONSOLE_LINE_MAX_LEN];
};

enum console_escape_state {
	CONSOLE_ESCAPE_NONE,
	CONSOLE_ESCAPE_START,
	CONSOLE_ESCAPE_CSI,
	CONSOLE_ESCAPE_SS3,
};

struct console_input_state {
	struct k_spinlock lock;
	bool initialized;
	bool active;
	bool overflow;
	bool last_was_cr;
	enum console_escape_state escape_state;
	bool escape_has_value;
	bool escape_ignore_value;
	uint16_t escape_value;
	uint16_t cursor;
	uint16_t tail;
	uint32_t epoch;
	uint32_t session;
	uint32_t loss_generation;
	uint32_t reset_loss_generation;
	char line[CONSOLE_LINE_MAX_LEN];
	uint8_t echo[CONSOLE_ECHO_BUFFER_SIZE];
	uint16_t echo_head;
	uint16_t echo_tail;
};
static char __noinit __aligned(4) _k_fifo_buf_console_line_msgq[
	CONSOLE_LINE_QUEUE_DEPTH * sizeof(struct console_line_message)];
static STRUCT_SECTION_ITERABLE(k_msgq, console_line_msgq) =
	Z_MSGQ_INITIALIZER(console_line_msgq, _k_fifo_buf_console_line_msgq,
		sizeof(struct console_line_message), CONSOLE_LINE_QUEUE_DEPTH);
#if CONFIG_SENSOR_USE_TCAL
/* Separate from the bounded command queue: completion/close cannot be lost. */
static K_SEM_DEFINE(console_input_wake, 0, 1);
#endif

static struct console_input_state console_input;
static bool console_echo_has_data_locked(void)
{
	return console_input.echo_head != console_input.echo_tail;
}

static void console_echo_put_locked(uint8_t byte)
{
	uint16_t next = (uint16_t)((console_input.echo_head + 1U) % CONSOLE_ECHO_BUFFER_SIZE);

	if (next == console_input.echo_tail) {
		return;
	}

	console_input.echo[console_input.echo_head] = byte;
	console_input.echo_head = next;
}

static void console_echo_text_locked(const char *text)
{
	while (*text != '\0') {
		console_echo_put_locked((uint8_t)*text++);
	}
}

static void console_echo_cursor_locked(uint8_t direction, uint16_t count)
{
	if (count == 0U) {
		return;
	}

	console_echo_put_locked(0x1b);
	console_echo_put_locked('[');
	if (count >= 100U) {
		console_echo_put_locked((uint8_t)('0' + count / 100U));
		count %= 100U;
		console_echo_put_locked((uint8_t)('0' + count / 10U));
		console_echo_put_locked((uint8_t)('0' + count % 10U));
	} else if (count >= 10U) {
		console_echo_put_locked((uint8_t)('0' + count / 10U));
		console_echo_put_locked((uint8_t)('0' + count % 10U));
	} else {
		console_echo_put_locked((uint8_t)('0' + count));
	}
	console_echo_put_locked(direction);
}

static void console_reset_line_locked(void)
{
	console_input.overflow = false;
	console_input.last_was_cr = false;
	console_input.escape_state = CONSOLE_ESCAPE_NONE;
	console_input.escape_has_value = false;
	console_input.escape_ignore_value = false;
	console_input.escape_value = 0;
	console_input.cursor = 0;
	console_input.tail = 0;
}

static void console_drop_queued_lines_locked(void)
{
	struct console_line_message dropped;

	while (k_msgq_get(&console_line_msgq, &dropped, K_NO_WAIT) == 0) {
	}
}

static void console_finish_line_locked(void)
{
	struct console_line_message message = {0};
	uint16_t length = (uint16_t)(console_input.cursor + console_input.tail);

	if (!console_input.overflow) {
		message.epoch = console_input.epoch;
		message.session = console_input.session;
		message.loss_generation = console_input.loss_generation;
#if CONFIG_SENSOR_USE_TCAL
		message.input_generation = sensor_tcal_backup_input_generation();
#endif
#if CONFIG_LED_DEBUG
		message.led_session = console_led_session;
#endif
		memcpy(message.line, console_input.line, length);
		message.line[length] = '\0';
		if (k_msgq_put(&console_line_msgq, &message, K_NO_WAIT) != 0) {
			console_input.loss_generation++;
#if CONFIG_SENSOR_USE_TCAL
			sensor_tcal_backup_input_lost();
#endif
			console_echo_put_locked('\a');
		}
	} else {
		console_input.loss_generation++;
	}
#if CONFIG_SENSOR_USE_TCAL
	k_sem_give(&console_input_wake);
#endif

	console_echo_text_locked("\r\n");
	console_reset_line_locked();
}

static void console_insert_char_locked(uint8_t byte)
{
	uint16_t length = (uint16_t)(console_input.cursor + console_input.tail);

	if (length >= CONSOLE_LINE_MAX_LEN - 1U) {
		if (!console_input.overflow) {
			console_input.overflow = true;
#if CONFIG_SENSOR_USE_TCAL
			sensor_tcal_backup_input_lost();
#endif
			console_echo_put_locked('\a');
		}
		return;
	}

	for (uint16_t i = length; i > console_input.cursor; i--) {
		console_input.line[i] = console_input.line[i - 1U];
	}
	console_input.line[console_input.cursor++] = (char)byte;

	console_echo_put_locked(byte);
	if (console_input.tail != 0U) {
		console_echo_text_locked("\x1b[s");
		for (uint16_t i = console_input.cursor; i < console_input.cursor + console_input.tail; i++) {
			console_echo_put_locked((uint8_t)console_input.line[i]);
		}
		console_echo_text_locked("\x1b[u");
	}
}

static void console_delete_at_cursor_locked(bool backspace)
{
	uint16_t length;

	if (backspace) {
		if (console_input.cursor == 0U) {
			return;
		}
		length = (uint16_t)(console_input.cursor + console_input.tail);
		console_input.cursor--;
	} else {
		if (console_input.tail == 0U) {
			return;
		}
		length = (uint16_t)(console_input.cursor + console_input.tail);
	}

	for (uint16_t i = console_input.cursor; i + 1U < length; i++) {
		console_input.line[i] = console_input.line[i + 1U];
	}
	if (!backspace) {
		console_input.tail--;
		console_echo_cursor_locked('C', 1);
	}

	console_echo_put_locked('\b');
	if (console_input.tail == 0U) {
		console_echo_text_locked(" \b");
	} else {
		console_echo_text_locked("\x1b[s");
		for (uint16_t i = console_input.cursor; i < console_input.cursor + console_input.tail; i++) {
			console_echo_put_locked((uint8_t)console_input.line[i]);
		}
		console_echo_text_locked(" \x1b[u");
	}
}

static void console_move_home_locked(void)
{
	console_echo_cursor_locked('D', console_input.cursor);
	console_input.tail = (uint16_t)(console_input.tail + console_input.cursor);
	console_input.cursor = 0;
}

static void console_move_end_locked(void)
{
	console_echo_cursor_locked('C', console_input.tail);
	console_input.cursor = (uint16_t)(console_input.cursor + console_input.tail);
	console_input.tail = 0;
}

static void console_apply_escape_locked(uint8_t final)
{
	uint16_t count
		= console_input.escape_has_value && console_input.escape_value != 0U ? console_input.escape_value : 1U;

	switch (final) {
	case 'D':
		count = MIN(count, console_input.cursor);
		console_input.cursor -= count;
		console_input.tail = (uint16_t)(console_input.tail + count);
		console_echo_cursor_locked('D', count);
		break;
	case 'C':
		count = MIN(count, console_input.tail);
		console_input.cursor = (uint16_t)(console_input.cursor + count);
		console_input.tail -= count;
		console_echo_cursor_locked('C', count);
		break;
	case 'H':
		console_move_home_locked();
		break;
	case 'F':
		console_move_end_locked();
		break;
	case '~':
		if (console_input.escape_value == 3U) {
			console_delete_at_cursor_locked(false);
		} else if (console_input.escape_value == 1U || console_input.escape_value == 7U) {
			console_move_home_locked();
		} else if (console_input.escape_value == 4U || console_input.escape_value == 8U) {
			console_move_end_locked();
		}
		break;
	default:
		break;
	}
}

static bool console_handle_escape_locked(uint8_t byte)
{
	switch (console_input.escape_state) {
	case CONSOLE_ESCAPE_START:
		if (byte == '[') {
			console_input.escape_state = CONSOLE_ESCAPE_CSI;
			console_input.escape_has_value = false;
			console_input.escape_ignore_value = false;
			console_input.escape_value = 0;
		} else if (byte == 'O') {
			console_input.escape_state = CONSOLE_ESCAPE_SS3;
		} else {
			console_input.escape_state = CONSOLE_ESCAPE_NONE;
		}
		return true;
	case CONSOLE_ESCAPE_CSI:
		if (byte >= 0x30 && byte <= 0x3f) {
			if (byte >= '0' && byte <= '9') {
				if (!console_input.escape_ignore_value) {
					console_input.escape_has_value = true;
					if (console_input.escape_value < 999U) {
						console_input.escape_value
							= (uint16_t)MIN(999U, console_input.escape_value * 10U + (uint16_t)(byte - '0'));
					}
				}
			} else if (byte == ';') {
				console_input.escape_ignore_value = true;
			}
			return true;
		}
		if (byte >= 0x20 && byte <= 0x2f) {
			return true;
		}
		if (byte >= 0x40 && byte <= 0x7e) {
			console_apply_escape_locked(byte);
		}
		console_input.escape_state = CONSOLE_ESCAPE_NONE;
		return true;
	case CONSOLE_ESCAPE_SS3:
		if (byte >= 0x20 && byte <= 0x2f) {
			return true;
		}
		if (byte >= 0x40 && byte <= 0x7e) {
			console_apply_escape_locked(byte);
		}
		console_input.escape_state = CONSOLE_ESCAPE_NONE;
		return true;
	case CONSOLE_ESCAPE_NONE:
	default:
		return false;
	}
}

static void console_input_byte_locked(uint8_t byte)
{
	if (byte == '\n' && console_input.last_was_cr) {
		console_input.last_was_cr = false;
		return;
	}
#if CONFIG_SENSOR_USE_TCAL
	int capture = sensor_tcal_backup_input_byte(byte);
	if (capture != 0) {
		console_input.last_was_cr = byte == '\r';
		if (capture == 2) {
			k_sem_give(&console_input_wake);
		}
		return;
	}
#endif

	if (byte == '\r' || byte == '\n') {
		console_finish_line_locked();
		console_input.last_was_cr = byte == '\r';
		return;
	}

	console_input.last_was_cr = false;
	if (console_input.overflow) {
		return;
	}

	if (console_input.escape_state != CONSOLE_ESCAPE_NONE) {
		(void)console_handle_escape_locked(byte);
		return;
	}

	if (byte == 0x1b) {
		console_input.escape_state = CONSOLE_ESCAPE_START;
		console_input.escape_has_value = false;
		console_input.escape_ignore_value = false;
		console_input.escape_value = 0;
		return;
	}

	switch (byte) {
	case 0x08:
	case 0x7f:
		console_delete_at_cursor_locked(true);
		break;
	case '\t':
		break;
	default:
		if (isprint((unsigned char)byte) != 0) {
			console_insert_char_locked(byte);
		}
		break;
	}
}

static void console_echo_flush(const struct device *dev)
{
	while (true) {
		int ready = uart_irq_tx_ready(dev);
		if (ready <= 0) {
			return;
		}

		k_spinlock_key_t key = k_spin_lock(&console_input.lock);
		if (!console_echo_has_data_locked()) {
			k_spin_unlock(&console_input.lock, key);
			uart_irq_tx_disable(dev);
			return;
		}

		uint16_t head = console_input.echo_head;
		uint16_t tail = console_input.echo_tail;
		uint16_t contiguous = head > tail ? (uint16_t)(head - tail) : (uint16_t)(CONSOLE_ECHO_BUFFER_SIZE - tail);
		int count = (int)contiguous;
		int sent = uart_fifo_fill(dev, &console_input.echo[tail], count);
		if (sent > 0) {
			console_input.echo_tail = (uint16_t)((tail + (uint16_t)sent) % CONSOLE_ECHO_BUFFER_SIZE);
		}
		bool empty = !console_echo_has_data_locked();
		k_spin_unlock(&console_input.lock, key);

		if (sent <= 0) {
			return;
		}
		if (empty) {
			uart_irq_tx_disable(dev);
			return;
		}
	}
}

static void console_uart_irq(const struct device *dev, void *user_data)
{
	ARG_UNUSED(user_data);

	if (dev != console_uart_dev) {
		return;
	}

	while (uart_irq_update(dev) > 0 && uart_irq_is_pending(dev) > 0) {
		if (uart_irq_rx_ready(dev) > 0) {
			do {
				uint8_t byte;
				k_spinlock_key_t key = k_spin_lock(&console_input.lock);
				int received = uart_fifo_read(dev, &byte, 1);

				if (received > 0 && console_input.initialized && console_input.active) {
					console_input_byte_locked(byte);
				}
				k_spin_unlock(&console_input.lock, key);

				if (received <= 0) {
					break;
				}
			} while (uart_irq_rx_ready(dev) > 0);
		}

		if (uart_irq_tx_ready(dev) > 0) {
			console_echo_flush(dev);
		}
	}

	k_spinlock_key_t key = k_spin_lock(&console_input.lock);
	bool echo_pending = console_echo_has_data_locked();
	k_spin_unlock(&console_input.lock, key);
	if (echo_pending) {
		uart_irq_tx_enable(dev);
	} else {
		uart_irq_tx_disable(dev);
	}
}

static void console_drain_uart_locked(void)
{
	unsigned char byte;

	for (size_t i = 0; i < CONSOLE_INPUT_DRAIN_MAX; i++) {
		if (uart_poll_in(console_uart_dev, &byte) != 0) {
			break;
		}
	}
}

static int console_input_install(void)
{
	k_spinlock_key_t key = k_spin_lock(&console_input.lock);
	bool initialized = console_input.initialized;
	k_spin_unlock(&console_input.lock, key);
	if (initialized) {
		return 0;
	}

	if (!device_is_ready(console_uart_dev)) {
		LOG_ERR("Console UART is not ready");
		return -ENODEV;
	}

	uart_irq_rx_disable(console_uart_dev);
	uart_irq_tx_disable(console_uart_dev);
	key = k_spin_lock(&console_input.lock);
	console_drain_uart_locked();
	k_spin_unlock(&console_input.lock, key);

	int ret = uart_irq_callback_user_data_set(console_uart_dev, console_uart_irq, NULL);
	if (ret != 0) {
		LOG_ERR("Failed to install console UART input callback: %d", ret);
		return ret;
	}

	key = k_spin_lock(&console_input.lock);
	console_input.initialized = true;
	k_spin_unlock(&console_input.lock, key);
	uart_irq_rx_enable(console_uart_dev);
	return 0;
}

static bool console_line_is_current(uint32_t epoch)
{
	k_spinlock_key_t key = k_spin_lock(&console_input.lock);
	/* Admission survives DTR close; only a hard lifecycle loss retires it. */
	bool current = console_input.epoch == epoch;
	k_spin_unlock(&console_input.lock, key);
	return current;
}

#endif

#if !USB_CONSOLE_IS_CDC && (UART_CONSOLE_EXISTS || CONFIG_RTT_CONSOLE)
K_THREAD_DEFINE(console_thread_id, 2048, console_thread, NULL, NULL, NULL, CONSOLE_THREAD_PRIORITY, 0, 0);
#endif

int console_serial_start(void)
{
#if USB_CONSOLE_IS_CDC || UART_CONSOLE_EXISTS
#if USB_CONSOLE_IS_CDC
	bool create_thread = false;
#endif

	int ret = console_input_install();
	if (ret != 0) {
		return ret;
	}

	k_spinlock_key_t key = k_spin_lock(&console_input.lock);
	if (console_input.active) {
		k_spin_unlock(&console_input.lock, key);
		return 0;
	}

	uart_irq_rx_disable(console_uart_dev);
	uart_irq_tx_disable(console_uart_dev);
	console_drain_uart_locked();
	console_input.active = true;
#if CONFIG_LED_DEBUG
	led_debug_session_start(console_led_session);
#endif
	console_reset_line_locked();
	console_input.echo_head = 0;
	console_input.echo_tail = 0;
#if USB_CONSOLE_IS_CDC
	if (!console_thread_started) {
		console_thread_started = true;
		create_thread = true;
	}
#endif
	uart_irq_rx_enable(console_uart_dev);
	k_spin_unlock(&console_input.lock, key);

#if USB_CONSOLE_IS_CDC
	if (create_thread) {
		k_thread_create(
			&console_thread_id,
			console_thread_stack,
			K_THREAD_STACK_SIZEOF(console_thread_stack),
			(k_thread_entry_t)console_thread,
			NULL,
			NULL,
			NULL,
			CONSOLE_THREAD_PRIORITY,
			0,
			K_NO_WAIT
		);
	}
#endif
	printk("*** " CONFIG_SLIMEVR_USB_DEVICE_MANUFACTURER " " CONFIG_SLIMEVR_USB_DEVICE_PRODUCT " ***\n");
	printk(FW_STRING);
	printk("Repo: %s | Branch: %s\nType 'help' for commands.\n", FW_GIT_REPO_URL, FW_GIT_BRANCH);
	return 0;
#else
	return 0;
#endif
}

/* USB callers serialize transitions; IRQ/editor state uses its own lock. */
static void console_serial_end(bool invalidate)
{
#if USB_CONSOLE_IS_CDC || UART_CONSOLE_EXISTS
	k_spinlock_key_t key = k_spin_lock(&console_input.lock);
	console_input.active = false;
	console_input.session++;
#if CONFIG_SENSOR_USE_TCAL
	sensor_tcal_backup_input_lost();
#endif
	console_reset_armed = CONSOLE_RESET_NONE;
#if CONFIG_LED_DEBUG
	led_debug_disconnect(console_led_session);
	if (++console_led_session == 0) {
		console_led_session = 1;
	}
#endif
	if (invalidate) {
		console_input.epoch++;
		console_drop_queued_lines_locked();
	}
	console_reset_line_locked();
	console_input.echo_head = 0;
	console_input.echo_tail = 0;
	if (console_input.initialized) {
		uart_irq_tx_disable(console_uart_dev);
		uart_irq_rx_disable(console_uart_dev);
		console_drain_uart_locked();
	}
	k_spin_unlock(&console_input.lock, key);
#if CONFIG_SENSOR_USE_TCAL
	k_sem_give(&console_input_wake);
#endif
#else
	(void)invalidate;
#endif
}

void console_serial_close(void)
{
	console_serial_end(false);
}

void console_serial_stop(void)
{
	console_serial_end(true);
}

/* DTR close retires confirmation even though ordinary queued commands survive.
 * Physical UART/RTT have no observable terminal reconnect; their bound is time. */
void console_reset_cancel(void)
{
#if USB_CONSOLE_IS_CDC || UART_CONSOLE_EXISTS
	k_spinlock_key_t key = k_spin_lock(&console_input.lock);
#endif
	console_reset_armed = CONSOLE_RESET_NONE;
#if USB_CONSOLE_IS_CDC || UART_CONSOLE_EXISTS
	k_spin_unlock(&console_input.lock, key);
#endif
}

bool console_reset_confirm(enum console_reset_target target)
{
#if USB_CONSOLE_IS_CDC || UART_CONSOLE_EXISTS
	k_spinlock_key_t key = k_spin_lock(&console_input.lock);
	if (!console_input.active || console_command_session != console_input.session) {
		k_spin_unlock(&console_input.lock, key);
		return false;
	}
#endif
	int64_t now = k_uptime_get();
#if USB_CONSOLE_IS_CDC || UART_CONSOLE_EXISTS
	bool confirmed = console_reset_armed == target && now < console_reset_deadline &&
		console_input.reset_loss_generation == console_command_loss_generation;
	console_input.reset_loss_generation = console_command_loss_generation;
#else
	bool confirmed = console_reset_armed == target && now < console_reset_deadline;
#endif
	console_reset_armed = confirmed ? CONSOLE_RESET_NONE : target;
	console_reset_deadline = now + CONSOLE_RESET_CONFIRM_MS;
#if USB_CONSOLE_IS_CDC || UART_CONSOLE_EXISTS
	k_spin_unlock(&console_input.lock, key);
#endif
	if (!confirmed) {
		bool bat = target == CONSOLE_RESET_BAT;
		printk("Clears %s. Repeat 'reset %s' within 10 seconds to confirm; "
		       "any other submitted line cancels.\n",
		       bat ? "battery cal" : "all settings",
		       bat ? "bat" : "all");
		if (bat) {
			led_request_event(LED_OWNER_POWER, led_request_id(), led_event_id(), LED_INPUT_ACK);
		}
	}
	return confirmed;
}

static void console_thread(void)
{
#if UART_CONSOLE_EXISTS
	if (console_serial_start() != 0) {
		return;
	}
#elif !USB_CONSOLE_IS_CDC
	printk(FW_STRING);
	printk("Repo: %s | Branch: %s\nType 'help' for commands.\n", FW_GIT_REPO_URL, FW_GIT_BRANCH);
#endif
#if CONFIG_LED_DEBUG && !USB_CONSOLE_IS_CDC && !UART_CONSOLE_EXISTS
	led_debug_session_start(console_led_session);
#endif

	while (1) {
#if CONFIG_SENSOR_USE_TCAL
		sensor_tcal_backup_process();
#endif
#if USB_CONSOLE_IS_CDC || UART_CONSOLE_EXISTS
		struct console_line_message message;
#if CONFIG_SENSOR_USE_TCAL
		if (k_msgq_get(&console_line_msgq, &message, K_NO_WAIT) != 0) {
			k_sem_take(&console_input_wake,
				sensor_tcal_backup_active() ? K_MSEC(1000) : K_FOREVER);
			continue;
		}
		if (!console_line_is_current(message.epoch)) {
			continue;
		}
#else
		if (k_msgq_get(&console_line_msgq, &message, K_FOREVER) != 0 || !console_line_is_current(message.epoch)) {
			continue;
		}
#endif
		console_command_session = message.session;
		console_command_loss_generation = message.loss_generation;
		const struct console_line input = {
			.text = message.line,
#if CONFIG_SENSOR_USE_TCAL
			.input_generation = message.input_generation,
#endif
#if CONFIG_LED_DEBUG
			.led_session = message.led_session,
#endif
		};
#else
		bool input_overflow;
		char *line = rtt_console_getline(&input_overflow);
		if (input_overflow) {
#if CONFIG_SENSOR_USE_TCAL
			sensor_tcal_backup_input_lost();
#endif
			console_reset_cancel();
			printk("Input line too long\n");
			continue;
		}
		const struct console_line input = {
			.text = line,
#if CONFIG_SENSOR_USE_TCAL
			.input_generation = sensor_tcal_backup_input_generation(),
#endif
#if CONFIG_LED_DEBUG
			.led_session = console_led_session,
#endif
		};
#endif
		console_execute_line(&input);
	}
}

#endif
