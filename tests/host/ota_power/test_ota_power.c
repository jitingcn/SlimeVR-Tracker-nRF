/* Actual production bodies are extracted at build time by run.py. These leaves
 * model hardware/storage only; native Zephyr tests cover the real mailbox lock. */
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <setjmp.h>
#include "system/power.h"
#include "system/power_request.h"
#include <zephyr/sys/atomic.h>
#include "connection/esb_internal.h"
#include "connection/tracker_event_protocol.h"
#include "connection/relay_protocol.h"
#define crc8_ccitt relay_crc8
#include "connection/raw_retx.h"
#include "system/esb_ota_flash.h"
#include "../led_feedback_stub.h"

static const struct esb_remote_args no_args = {0};

static inline void log_info(const char *format, ...) { (void)format; }
#define LOG_INF(...) log_info(__VA_ARGS__)
#define LOG_DBG(...) ((void)0)
#define LOG_WRN(...) ((void)0)
#define BIT(n) (1U << (n))
#define atomic_clear(value) atomic_set(value, 0)
#define LOG_ERR(...) ((void)0)
#define CONFIG_BUILD_OUTPUT_UF2 1
#define CONFIG_DELAY_SLEEP_ON_STATUS 1
#ifndef ADAFRUIT_BOOTLOADER
#define ADAFRUIT_BOOTLOADER 0
#endif
#define CONFIG_DISABLE_SENSOR_GPIOS_ON_SHUTDOWN 0
#define NRF_ABS_PIN_LOG_FMT "%u"
#define NRF_ABS_PIN_LOG_ARGS(node) 0U
#define DT_NODE_HAS_PROP(node, prop) 0 /* fixture board has no external regulator */
#define CHARGER_STAT_EXISTS 0
static unsigned irq_depth;
static bool irq_locked;
static unsigned irq_lock(void)
{
	unsigned key = irq_depth++;
	irq_locked = true;
	return key;
}
static void irq_unlock(unsigned key)
{
	assert(irq_locked && irq_depth == key + 1);
	irq_depth = key;
	irq_locked = irq_depth != 0;
}
#define BOARD_TARGET_STRING "host-tracker"
static uint32_t sys_get_le32(const uint8_t *p)
{ return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24; }
static uint16_t sys_get_be16(const uint8_t *p)
{ return (uint16_t)p[0] << 8 | p[1]; }
static uint32_t crc32_ieee(const uint8_t *data, size_t len)
{
	uint32_t crc = 0xFFFFFFFFu;
	for (size_t i = 0; i < len; i++) {
		crc ^= data[i];
		for (int bit = 0; bit < 8; bit++) {
			crc = (crc >> 1) ^ ((crc & 1u) ? UINT32_C(0xEDB88320) : 0);
		}
	}
	return ~crc;
}
#define __aligned(n) __attribute__((aligned(n)))
#define SYS_REGULATOR_LDO 0
#define SYS_REBOOT_COLD 0
#define MAX(a, b) ((a) > (b) ? (a) : (b))
#define MIN(a, b) ((a) < (b) ? (a) : (b))
#define DT_CHOSEN(prop) prop
#define DT_NODELABEL(label) HOST_HAS_##label
#define DT_NODE_EXISTS(node) (node)
#define HOST_HAS_storage_partition 1
#define HOST_OFFSET_slot0_partition HOST_CODE_OFFSET
#define PARTITION_OFFSET(label) HOST_OFFSET_##label
#define PARTITION_NODE_OFFSET(node) HOST_CODE_OFFSET
#define PARTITION_NODE_SIZE(node) HOST_CODE_SIZE
#define IS_ENABLED(option) HOST_ENABLED_##option
#define HOST_ENABLED_CONFIG_ESB_OTA_FORCE_RAM_ENGINE CONFIG_ESB_OTA_FORCE_RAM_ENGINE
#define HOST_ENABLED_CONFIG_BOOTLOADER_MCUBOOT HOST_HAS_slot1_partition
#define __ramfunc
#include "flash_config.inc"
#undef __ramfunc
#define CLAMP(x, low, high) ((x) < (low) ? (low) : ((x) > (high) ? (high) : (x)))
#define CONFIG_DYNAMIC_ACTIVE_TIMEOUT 0
#define CONFIG_SENSOR_LP_TIMEOUT 500
#define CONFIG_USE_IMU_TIMEOUT CONFIG_USE_IMU_WAKE_UP
#ifndef CONFIG_USE_IMU_WAKE_UP
#define CONFIG_USE_IMU_WAKE_UP 1
#endif
#define CONFIG_IMU_TIMEOUT_RAMP_MIN 5000
#define CONFIG_IMU_TIMEOUT_RAMP_MAX 15000
#define CONFIG_USE_ACTIVE_TIMEOUT 1
#define CONFIG_ACTIVE_TIMEOUT_THRESHOLD 15000
#ifndef CONFIG_SLEEP_ON_ACTIVE_TIMEOUT
#define CONFIG_SLEEP_ON_ACTIVE_TIMEOUT 1
#endif
#define CONFIG_SHUTDOWN_ON_ACTIVE_TIMEOUT 1
#define CONFIG_USER_SHUTDOWN 1
#define SYS_STATUS_CALIBRATION_RUNNING 1
#define SYS_STATUS_CONNECTION_ERROR 2
#define SYS_STATUS_SERIAL_ACTIVE 128
#define SYS_STATUS_PLUGGED 16
#define SYS_STATUS_SENSOR_ERROR 3
#define SYS_STATUS_SYSTEM_ERROR 4
#define USER_SHUTDOWN_ENABLED 1
#define CONFIG_CONNECTION_TIMEOUT_DELAY 60000
#define TX_ERROR_THRESHOLD 5
static bool shutdown_requested, connection_error;
static bool relay_woken;
static void relay_wake(void) { relay_woken = true; }
static unsigned relay_resets;
static void relay_reset(void) { relay_resets++; }
static int ping_failures;
static int64_t connection_error_start_time;
enum { ESB_ST_RECOVERING, ESB_ST_SUSPENDED };
static int esb_conn_state;
static bool radio_user_disabled, esb_initialized = true;
static uint8_t paired_addr[8];
static int ping_success_streak;
static atomic_t ota_rx_head, ota_rx_tail;
static bool esb_is_idle(void) { return true; }
static void esb_deinitialize(void) { assert(false); }
static void clocks_stop(void) { assert(false); }
static void set_status(int status, bool value) { assert(status == SYS_STATUS_CONNECTION_ERROR); connection_error = value; }
#if CONFIG_SENSOR_USE_TCAL
static unsigned boot_cal_resets;
static unsigned accum_resets;
static void sensor_tcal_lock(void) {}
static void sensor_tcal_unlock(void) {}
static void tcal_accum_request_reset(void) { accum_resets++; }
static void sensor_boot_cal_reset(void) { boot_cal_resets++; }
static int sensor_request_fusion_reset(bool feedback) { (void)feedback; return 0; }
#if CONFIG_SENSOR_TCAL_HEATED
static bool maintenance_busy;
static int sensor_calibration_maintenance_begin(void) { return maintenance_busy ? -EBUSY : 0; }
static void sensor_calibration_maintenance_end(void) {}
#define printk(...) ((void)0)
#endif
#endif
static bool test_active, calibration_active, ota_suppressed;
#if CONFIG_SENSOR_TCAL_HEATED
static bool heated_pending;
static bool sensor_tcal_heated_busy(void) { return heated_pending; }
#endif
static atomic_t main_suspended;
static int64_t last_data_time, last_suspend_attempt_time;
static bool test_mode_get(void) { return test_active; }
static bool get_status(int status) {
	return status == SYS_STATUS_CONNECTION_ERROR ? connection_error :
		status == SYS_STATUS_CALIBRATION_RUNNING && calibration_active;
}
#define ADAFRUIT_DFU_MAGIC_UF2_RESET 0x57
static struct { uint32_t GPREGRET; } power_registers;
#define NRF_POWER (&power_registers)

static int preparation_result, preparations, physical_offs, physical_reboots, copies;
static int status_sends;
static enum sys_power_request in_flight;
static uint32_t in_flight_generation;
static bool finish_during_preparation;
static bool abort_during_preparation;
static bool observe_abort_clear;
static int abort_gap_observations;
static unsigned notices, shutdown_prepares;
static unsigned shutdown_prepare_attempts, warm_flushes, mag_cold_starts, retained_writes;
static unsigned wom_records, wom_mag_saves;
static bool shutdown_allowed;
static int suspend_result, shutdown_result, sensor_shutdown_calls, suspend_calls;
static bool shutdown_access_quiesced;
static unsigned battery_updates, log_waits, skip_dfu_calls, mag_prepares;
static bool sensor_live, fault_reset_expected;
static jmp_buf fault_reset;
#if CONFIG_SENSOR_TCAL_HEATED
#define TCAL_HEATED_STOP_POWER_DOWN 1
static int heater_abort_result;
static unsigned heater_abort_calls;
static int sensor_tcal_heated_abort(int reason)
{
	assert(reason == TCAL_HEATED_STOP_POWER_DOWN);
	heater_abort_calls++;
	return heater_abort_result;
}
#endif
static bool flash_ready;
static int flash_mutations, flash_result, crc_result;
static uint32_t crc_value;
static size_t flash_last_write_len;
static uint8_t flash_last_write[OTA_FLASH_PAGE_SIZE];
static bool bl_acl_blocks_app;
static int bl_preflight_result, bl_verify_result;
static uint8_t bl_preflight_err = 0x13, bl_verify_err = 0x04, bl_activate_err = 0x10;
static bool bl_activate_ok = true;
static unsigned bl_activate_calls;

static bool ota_bl_is_bootloader_request(uint32_t flash_base)
{
#if ADAFRUIT_BOOTLOADER && defined(CONFIG_SOC_NRF52840)
	return flash_base == 0x000F4000u;
#elif ADAFRUIT_BOOTLOADER && defined(CONFIG_SOC_NRF52833)
	return flash_base == 0x00074000u;
#else
	(void)flash_base;
	return false;
#endif
}
static __attribute__((unused)) bool ota_bl_acl_blocks_app_ota(uint32_t target_base, uint32_t aligned_size,
				      uint32_t staging_base)
{
	(void)target_base;
	(void)aligned_size;
	(void)staging_base;
	return bl_acl_blocks_app;
}
static int ota_bl_begin_preflight(uint32_t image_size, uint32_t running_base, uint32_t running_end,
				  uint32_t ota_flash_end, uint32_t *staging_base_out,
				  uint8_t *ota_error_out)
{
	(void)running_base;
	if (bl_preflight_result) {
		*ota_error_out = bl_preflight_err;
		return bl_preflight_result;
	}
	if (image_size < 0x9810u || image_size > 0xA000u || ota_flash_end <= 0xB000u) {
		*ota_error_out = 0x13;
		return -EINVAL;
	}
	uint32_t base = (ota_flash_end - 0xA000u) & ~(OTA_FLASH_PAGE_SIZE - 1u);
	uint32_t end_aligned = (running_end + OTA_FLASH_PAGE_SIZE - 1u) &
			       ~(OTA_FLASH_PAGE_SIZE - 1u);
	if (base < end_aligned) {
		*ota_error_out = 0x13;
		return -ENOMEM;
	}
	*staging_base_out = base;
	return 0;
}
static int __attribute__((unused)) ota_bl_verify_staged(uint32_t staging_base, uint32_t image_size,
				const char *board_target, uint8_t *ota_error_out)
{
	(void)staging_base;
	(void)image_size;
	(void)board_target;
	if (bl_verify_result) {
		*ota_error_out = bl_verify_err;
		return bl_verify_result;
	}
	return 0;
}
static bool __attribute__((unused)) ota_bl_activate_preflight(uint32_t staging_base, uint8_t *ota_error_out)
{
	(void)staging_base;
	if (!bl_activate_ok) {
		*ota_error_out = bl_activate_err;
		return false;
	}
	return true;
}
static void __attribute__((unused)) ota_bl_activate_and_reset(uint32_t staging_base)
{
	(void)staging_base;
	bl_activate_calls++;
}

static size_t flash_get_write_block_size(const void *dev) { return 4; }
static const void *flash_dev;
int esb_ota_flash_erase_page(uint32_t addr) { return 0; }
int esb_ota_flash_write_page(uint32_t addr, const uint8_t *data, size_t len)
{
	flash_mutations++;
	if (flash_result) return flash_result;
	assert((addr & 3U) == 0 && ((uintptr_t)data & 3U) == 0 && (len & 3U) == 0);
	assert(len <= sizeof(flash_last_write));
	memcpy(flash_last_write, data, len);
	flash_last_write_len = len;
	return 0;
}
bool esb_ota_flash_ready(void) { return flash_ready; }
#if OTA_USE_MCUBOOT
static int region_result;
int esb_ota_flash_mcuboot_region(uint32_t *base, uint32_t *capacity)
{ *base = 0x80000; *capacity = 0x60000; return region_result; }
int esb_ota_flash_prepare_mcuboot_slot(void)
{ flash_mutations++; return flash_result; }
#endif
static void (*suspend_observer)(void);
static int main_imu_suspend(void)
{
	suspend_calls++;
	if (suspend_observer) suspend_observer();
	int result = shutdown_allowed ? suspend_result : -EIO;
	if (!result) sensor_live = false;
	return result;
}
static int sensor_shutdown(bool *access_quiesced)
{
	sensor_shutdown_calls++;
	if (access_quiesced) *access_quiesced = shutdown_access_quiesced;
	return shutdown_result;
}
static unsigned ram_launches;
static uint8_t connection_get_id(void) { return 3; }
#if OTA_USE_RAM_ENGINE
static void ota_launch_ram_engine(void);
static bool ram_engine_irq_disabled;
static unsigned radio_disables;
static int raw_quiesce_error;
static bool raw_quiesced;
static struct { uint32_t CTRL; } mpu_registers;
static struct {
	uint32_t FREQUENCY, MODE, PCNF0, PCNF1, CRCCNF, CRCPOLY, CRCINIT;
	uint32_t BASE0, BASE1, PREFIX0, PREFIX1, TXADDRESS, RXADDRESSES, TXPOWER;
} radio_registers;
#define NRF_RADIO (&radio_registers)
#define MPU (&mpu_registers)
static void __DSB(void) {}
static void __ISB(void) {}
static int esb_raw_rx_quiesce(void)
{
	assert(!raw_quiesced);
	raw_quiesced = !raw_quiesce_error;
	return raw_quiesce_error;
}
static void esb_raw_rx_resume(void) { assert(raw_quiesced); raw_quiesced = false; }
static void esb_disable(void) { assert(raw_quiesced); radio_disables++; }
#else
static int esb_raw_rx_quiesce(void) { return 0; }
static void esb_raw_rx_resume(void) {}
#endif
static uint8_t notice_phase, notice_detail;
static int wom_pin;
static unsigned wom_setup_calls;
static bool link_ready = true;
static bool esb_ready(void) { return link_ready; }
static uint8_t tdma_profile_get(void) { return 0; }
static int esb_relay_clock(bool hold) { assert(!hold); return 0; }
static bool status_ready(void) { return link_ready; }
#if IMU_INT_EXISTS
static void sensor_calibration_online_mag_retained_save(void) { wom_mag_saves++; }
static void sensor_record_wom_sleep(void) { wom_records++; }
static int sensor_setup_WOM(void)
{
	wom_setup_calls++;
	if (wom_pin < 0) shutdown_allowed = false;
	return wom_pin;
}
#define NRF_DT_GPIOS_TO_PSEL(a,b) 0
#define NRF_GPIO_PIN_DIR_INPUT 0
#define NRF_GPIO_PIN_INPUT_DISCONNECT 0
#define NRF_GPIO_PIN_PULLDOWN 0
#define NRF_GPIO_PIN_S0S1 0
#define NRF_GPIO_PIN_NOSENSE 0
static void nrf_gpio_cfg_input(int pin, int config) { (void)pin; (void)config; }
static void nrf_gpio_cfg_sense_set(int pin, int config) { (void)pin; (void)config; }
static void nrf_gpio_cfg(int a,int b,int c,int d,int e,int f)
{ (void)a;(void)b;(void)c;(void)d;(void)e;(void)f; }
#endif
static struct { uint8_t phase, detail; int64_t time; unsigned prepares; } notice_log[32];
static void tracker_event_notice(uint8_t kind, uint8_t phase, uint8_t detail)
{
	assert(kind == TRACKER_EVENT_KIND_POWER);
	assert(notices < 32);
	notice_log[notices].phase = phase;
	notice_log[notices].detail = detail;
	notice_log[notices].time = now_ms;
	notice_log[notices].prepares = shutdown_prepares;
	notices++;
	notice_phase = phase;
	notice_detail = detail;
}
static void tracker_events_notify(void) {}
static void *observe_memset(void *destination, int value, size_t size);
static void power_iteration(void);
static bool sys_system_reboot(void);
static bool sys_reboot_prepared(void);
bool esb_ota_is_active(void);
static int prepare_upgrade(void);

static bool connection_get_ota_suppressed(void) { return ota_suppressed; }
static void connection_set_ota_suppressed(bool enabled) { ota_suppressed = enabled; }
static bool configure_system_off_body(bool allow_imu_failure);
static bool configure_system_off(bool allow_imu_failure)
{
	shutdown_prepare_attempts++;
	assert(notices > 0);
	int64_t lead = now_ms - notice_log[notices - 1].time;
	assert(lead >= (notice_phase == POWER_WILL_WOM ?
		TRACKER_EVENT_WOM_ADVANCE_MS : TRACKER_EVENT_POWER_FLUSH_MS));
	bool prepared = configure_system_off_body(allow_imu_failure);
	unsigned before_cancel = notices;
	sys_cancel_WOM();
	assert(notices == before_cancel);
	return prepared;
}
static void sensor_calibration_online_mag_prepare_power_down(void) { mag_prepares++; }
static void clock_pre_shutdown(void) { assert(relay_resets == shutdown_prepares + 1); }
static void sensor_calibration_prepare_power_down(void) {}
static void set_sensor_clock(bool enabled, int rate, float *actual)
{ (void)enabled; (void)rate; *actual = 0; }
static void configure_sense_pins(void) { shutdown_prepares++; }
static int sys_flush_warm(void) { warm_flushes++; return 0; }
static void sensor_calibration_online_mag_cold_start(void) { mag_cold_starts++; }
static void sensor_retained_write(void) { retained_writes++; }
static void retained_update(void) { assert(battery_updates); }
static void set_regulator(int regulator) { (void)regulator; }
static void sys_disconnect_interface_pins(void) {}
static int power_battery_current_pptt(void) { return 5000; }
static bool power_battery_device_plugged(void) { return false; }
static void sys_update_battery_tracker(int pptt, bool plugged)
{ (void)pptt; (void)plugged; battery_updates++; }
static void wait_for_logging(void) { log_waits++; }
#if ADAFRUIT_BOOTLOADER
static void sys_skip_dfu(void) { skip_dfu_calls++; }
#endif
static void sys_poweroff(void)
{
	assert(irq_locked && irq_depth);
	physical_offs++;
	irq_depth = 0; irq_locked = false; /* Model the terminal return. */
}
static void sys_reboot(int mode)
{
	assert(mode == SYS_REBOOT_COLD);
	physical_reboots++;
	if (fault_reset_expected) longjmp(fault_reset, 1);
}
#if OTA_USE_MCUBOOT
int esb_ota_flash_request_mcuboot_upgrade(void) { return prepare_upgrade(); }
#else
int esb_ota_flash_prepare_bootloader_settings(uint32_t base, uint32_t size, uint8_t *buffer)
{
	(void)base; (void)size; (void)buffer;
	return prepare_upgrade();
}
void esb_ota_flash_copy_and_reset(uint32_t base, uint32_t target, uint32_t size)
{
	(void)base; (void)target; (void)size;
	copies++;
}
#endif
int esb_ota_flash_compute_crc32(uint32_t base, uint32_t size, uint8_t *buffer,
				     uint32_t *result)
{
	(void)base; (void)size; (void)buffer;
	*result = crc_value;
	return crc_result;
}
static void ota_update_led(void);
static void ota_send_status(void) { status_sends++; ota_update_led(); }
#define WDT_CHANNEL_CONNECTION 0
#define PING_INTERVAL_MS 1000
#if CONFIG_CONNECTION_RAW_COLLECTION
static int64_t dc_conn_error_start;
#endif
static uint32_t ping_interval_ms;
static void watchdog_feed(int channel) { (void)channel; }
static bool connection_hid_output_ready(void) { return false; }
static bool sensor_output_ready(void) { return true; }
static void esb_led_connection_facts(struct led_connection_facts *facts) { (void)facts; }
static void connection_feedback_maintenance_update(void) {}
static void connection_request_info_burst(void) { assert(!"registration without transport"); }
bool connection_get_data_collection(void);
bool connection_get_data_collection_batch(void);
#if CONFIG_CONNECTION_RAW_COLLECTION
static atomic_t data_collection_active, data_collection_batch_active, raw_collection_session;
static uint16_t raw_sequence, data_collection_batch_rate_hz;
static bool raw_metadata_sent, raw_metadata_pending, raw_snapshot_ready, raw_request_token_valid, latest_mag_valid;
static uint8_t raw_request_mask, raw_request_chunk, raw_cal_pending_mask;
static int64_t raw_meta_cal_last_ms, raw_collection_start_ms;
static struct k_spinlock raw_request_lock, latest_mag_lock;
static unsigned raw_imu_msgq;
static bool batch_sensor_active;
static void k_msgq_purge(unsigned *queue) { *queue = 0; }
static void sensor_set_batch_collect(bool enabled, float rate) { batch_sensor_active = enabled; }
void connection_stop_raw_collection(void);
#endif

#define memset observe_memset
#include "production.inc"
#undef memset
#if OTA_USE_RAM_ENGINE
void ota_ram_engine(const struct ota_ram_engine_params *params)
{
	assert(flash_mutations == 0);
	assert(irq_locked && irq_depth && MPU->CTRL == 0);
	assert(params->image_size == ota.image_size && params->page_buf == raw_ota_scratch.page);
	assert(((uintptr_t)params->page_buf & 3U) == 0);
	assert(params->flash_limit == HOST_EXPECTED_APP_END);
	ram_engine_irq_disabled = irq_locked;
	ram_launches++;
	/* The hardware leaf returns only for native assertions; no ARM engine runs. */
	irq_depth = 0; irq_locked = false;
}
#endif

static void *observe_memset(void *destination, int value, size_t size)
{
	void *result = memset(destination, value, size);
	if (observe_abort_clear && destination == &ota) {
		/* Exact preemption point: session is now IDLE, and the next statement
		 * in the old implementation had not yet republished its cleared flag. */
		uint8_t begin[OTA_BEGIN_PACKET_SIZE] = {0};
		assert(esb_ota_is_active());
		assert(esb_ota_handle_begin(begin, sizeof(begin)) == -EALREADY);
		abort_gap_observations++;
	}
	return result;
}

static int prepare_upgrade(void)
{
	preparations++;
	assert(!irq_locked);
	if (abort_during_preparation) esb_ota_request_abort();
	/* Flash work must not hold the lock or permit shutdown, even if an owner
	 * already claimed a reboot or an OFF handler completes concurrently. */
	assert(!power_requests.lock.locked);
	assert(!sys_system_reboot());
	assert(!sys_system_off());
#if IMU_INT_EXISTS
	assert(sys_plan_WOM(false, now_ms + 5000, false) == -EBUSY);
#else
	assert(sys_plan_WOM(false, now_ms + 5000, false) == -ENOTSUP);
#endif
	if (finish_during_preparation) {
		assert(in_flight != SYS_POWER_REQ_NONE);
		power_request_finish(&power_requests, in_flight, in_flight_generation,
				     in_flight == SYS_POWER_REQ_WOM);
		in_flight = SYS_POWER_REQ_NONE;
	}
	power_iteration();
	assert(physical_offs == 0 && physical_reboots == 0);
	return preparation_result;
}

static void fixture(void)
{
	memset(&ota, 0, sizeof(ota));
	raw_ota_scratch_owner = RAW_OTA_SCRATCH_NONE;
	atomic_set(&ota_reboot_pending, 0);
	atomic_set(&ota_abort_requested, 0);
	observe_abort_clear = false;
	abort_gap_observations = 0;
	memset(&power_requests, 0, sizeof(power_requests));
	power_wake_sem.count = 0;
	power_registers.GPREGRET = 0;
	preparations = physical_offs = physical_reboots = copies = status_sends = 0;
	preparation_result = 0;
	in_flight = SYS_POWER_REQ_NONE;
	finish_during_preparation = false;
	abort_during_preparation = false;
	notices = shutdown_prepares = relay_resets = 0;
	notice_phase = notice_detail = wom_pin = 0;
	shutdown_prepare_attempts = warm_flushes = mag_cold_starts = retained_writes = 0;
	wom_records = wom_mag_saves = 0;
	battery_updates = log_waits = skip_dfu_calls = mag_prepares = 0;
	sensor_live = true;
	fault_reset_expected = false;
#if CONFIG_SENSOR_TCAL_HEATED
	heater_abort_result = 0;
	heater_abort_calls = 0;
#endif
	wom_setup_calls = 0;
	link_ready = true;
	wom_planned = wom_announced = wom_ready_timeout_initialized = wom_manual = false;
	wom_deadline = wom_commit_at = wom_ready_timeout = wom_last_eligible = 0;
	test_active = calibration_active = ota_suppressed = false;
	shutdown_requested = connection_error = false;
	relay_woken = false;
	ping_failures = 0;
	connection_error_start_time = 0;
	memset(led_test_events, 0, sizeof(led_test_events));
	led_test_quiesced = false;
	ota_feedback = led_begin(LED_OWNER_RADIO, led_request_id());
	ota_feedback_revision = 1;
	ota_feedback_terminal = false;
	ota_feedback_state = LED_NONE;
#if CONFIG_SENSOR_USE_TCAL
	atomic_set(&tcal_auto_calibration_enabled, false);
	boot_cal_resets = 0;
	accum_resets = 0;
#if CONFIG_SENSOR_TCAL_HEATED
	maintenance_busy = false;
#endif
#endif
	shutdown_allowed = true;
	suspend_result = shutdown_result = sensor_shutdown_calls = suspend_calls = 0;
	shutdown_access_quiesced = true;
	suspend_observer = NULL;
	flash_ready = true;
	flash_mutations = flash_result = crc_result = 0;
	flash_last_write_len = 0;
	bl_acl_blocks_app = false;
	bl_preflight_result = bl_verify_result = 0;
	bl_preflight_err = 0x13;
	bl_verify_err = 0x04;
	bl_activate_err = 0x10;
	bl_activate_ok = true;
	bl_activate_calls = 0;
#if CONFIG_CONNECTION_RAW_COLLECTION
	atomic_clear(&data_collection_active);
	atomic_clear(&data_collection_batch_active);
	batch_sensor_active = false;
#endif
	crc_value = 0x12345678;
#if OTA_USE_MCUBOOT
	region_result = 0;
#endif
	ram_launches = 0;
	irq_depth = 0; irq_locked = false;
#if OTA_USE_RAM_ENGINE
	ram_engine_irq_disabled = false;
	radio_disables = 0;
	raw_quiesced = false;
	raw_quiesce_error = 0;
	MPU->CTRL = 1;
#endif
#if CONFIG_SENSOR_TCAL_HEATED
	heated_pending = false;
	atomic_set(&heater_power_terminal, 0);
#endif
	atomic_set(&main_suspended, 0);
	sensor_timeout = SENSOR_SENSOR_TIMEOUT_IMU;
	sensor_mode = SENSOR_SENSOR_MODE_LOW_NOISE;
	was_ota_suppressed = false;
	last_data_time = last_suspend_attempt_time = 0;
	before_mutex_lock = NULL;
	sleep_observer = NULL;
	now_ms = 1000;
	ota.state = OTA_STATE_RECEIVING;
	ota.session_started = true;
	ota.image_size = ota.bytes_written = 4;
	ota.image_crc32 = 0x12345678;
	ota.last_data_time = now_ms;
#if OTA_USES_STAGING
	assert(esb_ota_handle_verify() == 0);
	assert(esb_ota_get_status() == OTA_STATUS_VERIFY_OK);
	assert(led_test_events[LED_SUCCESS] == 0 && ota_feedback_state == LED_OTA_ACTIVE);
#endif
}

static void owner_trace(const char *step)
{
	if (getenv("POWER_SPLIT_TRACE")) {
		printf("POWER-SPLIT %s req=%d state=%d gen=%u ota=%d gate=%d off=%d reboot=%d attempts=%u notices=%u\n",
		       step, power_requests.request, power_requests.state, power_requests.generation,
		       power_requests.ota_reboot, power_requests.physical_started, physical_offs,
		       physical_reboots, shutdown_prepare_attempts, notices);
	}
}

static void reserve_ota_during_request(void)
{
	assert(sys_ota_reboot_reserve() == 0);
}

static void prepare_ota_during_request(void)
{
	assert(sys_ota_reboot_reserve() == 0);
	sys_ota_reboot_resolve(true);
}

#if IMU_INT_EXISTS
static void replace_before_commit(void);
#endif

#if IMU_INT_EXISTS
static void power_until_fault_reset(void)
{
	fault_reset_expected = true;
	if (!setjmp(fault_reset)) {
		power_iteration();
		assert(!"fault reset must not return to mailbox completion");
	}
	fault_reset_expected = false;
}
#endif

static void owner_request_dispatch(void)
{
	fixture(); memset(&ota, 0, sizeof(ota));
	power_iteration();
	assert(power_requests.state == POWER_REQUEST_EMPTY && power_requests.generation == 0);
	assert(physical_offs == 0 && physical_reboots == 0 && notices == 0);
	owner_trace("empty");

	for (int reboot = 0; reboot < 2; reboot++) {
		fixture(); memset(&ota, 0, sizeof(ota));
		assert((reboot ? sys_request_system_reboot() : sys_request_system_off()) == 0);
		shutdown_allowed = false;
		power_iteration();
		assert(power_requests.request == (reboot ? SYS_POWER_REQ_REBOOT : SYS_POWER_REQ_SYSTEM_OFF));
		assert(power_requests.state == POWER_REQUEST_RETRY && power_requests.generation == 1);
		assert(!power_requests.physical_started && shutdown_prepare_attempts == 1);
		assert(physical_offs == 0 && physical_reboots == 0 && notices == 1);
		owner_trace(reboot ? "reboot-quiescence-failed" : "off-quiescence-failed");
		shutdown_allowed = true;
		power_iteration();
		assert(power_requests.request == SYS_POWER_REQ_NONE && power_requests.state == POWER_REQUEST_EMPTY);
		assert(power_requests.generation == 1 && !power_requests.physical_started);
		assert(shutdown_prepare_attempts == 2 && notices == 2);
		assert(physical_offs == !reboot && physical_reboots == reboot);
		owner_trace(reboot ? "reboot-retried" : "off-retried");
	}

	/* Deliberate OFF, private battery/dock OFF and cold reboot all use
	 * best effort only after the sensor owner and buses are quiesced. */
	for (unsigned owner = 0; owner < 3; owner++) {
		fixture(); memset(&ota, 0, sizeof(ota));
		bool reboot = owner == 1;
		if (owner != 2) {
			assert((reboot ? sys_request_system_reboot() : sys_request_system_off()) == 0);
		}
		shutdown_result = -EIO;
		shutdown_access_quiesced = false;
		if (owner == 2) sys_battery_dock_system_off();
		else power_iteration();
		assert(physical_offs == 0 && physical_reboots == 0 && shutdown_prepares == 0);
		assert(!power_requests.physical_started && sensor_shutdown_calls == 1);
		shutdown_result = -ENXIO;
		shutdown_access_quiesced = true;
		if (owner == 2) sys_battery_dock_system_off();
		else power_iteration();
		assert(physical_offs == !reboot && physical_reboots == reboot);
		assert(shutdown_prepares == 1 && sensor_shutdown_calls == 2);
	}

	fixture(); memset(&ota, 0, sizeof(ota));
	assert(sys_request_system_off() == 0);
	before_mutex_lock = reserve_ota_during_request;
	power_iteration();
	assert(power_requests.request == SYS_POWER_REQ_SYSTEM_OFF && power_requests.generation == 1);
	assert(power_requests.state == POWER_REQUEST_RETRY && power_requests.ota_reboot == POWER_OTA_REBOOT_RESERVED);
	assert(!power_requests.physical_started && physical_offs == 0 && notices == 0);
	owner_trace("ota-reserved-after-claim");
	power_iteration();
	assert(power_requests.request == SYS_POWER_REQ_SYSTEM_OFF && power_requests.generation == 1);
	assert(power_requests.state == POWER_REQUEST_RETRY && power_requests.ota_reboot == POWER_OTA_REBOOT_RESERVED);
	owner_trace("ota-deferred");
	sys_ota_reboot_resolve(false);
	power_iteration();
	assert(power_requests.request == SYS_POWER_REQ_NONE && power_requests.state == POWER_REQUEST_EMPTY);
	assert(power_requests.generation == 1 && power_requests.ota_reboot == POWER_OTA_REBOOT_NONE);
	assert(physical_offs == 1 && physical_reboots == 0);
	owner_trace("ota-failure-preserves-off");

	fixture(); memset(&ota, 0, sizeof(ota));
	assert(sys_request_system_off() == 0);
	before_mutex_lock = prepare_ota_during_request;
	power_iteration();
	assert(power_requests.request == SYS_POWER_REQ_SYSTEM_OFF && power_requests.generation == 1);
	assert(power_requests.state == POWER_REQUEST_RETRY && power_requests.ota_reboot == POWER_OTA_REBOOT_READY);
	assert(physical_offs == 0 && physical_reboots == 0);
	owner_trace("ota-ready-after-claim");
	power_iteration();
	assert(power_requests.request == SYS_POWER_REQ_NONE && power_requests.state == POWER_REQUEST_EMPTY);
	assert(power_requests.generation == 2 && power_requests.ota_reboot == POWER_OTA_REBOOT_NONE);
	assert(physical_offs == 0 && physical_reboots == 1);
	owner_trace("ota-supersedes-off");

#if IMU_INT_EXISTS
	for (int force = 0; force < 2; force++) {
		fixture(); memset(&ota, 0, sizeof(ota));
		int64_t deadline = now_ms + 5000;
		assert(sys_plan_WOM(force, deadline, false) == 0);
		for (int i = 0; i < 10; i++) {
			now_ms += 500;
			assert(sys_plan_WOM(force, deadline, false) == 0);
		}
		power_iteration();
		assert(power_requests.request == SYS_POWER_REQ_NONE && power_requests.state == POWER_REQUEST_EMPTY);
		assert(power_requests.generation == 1 && physical_offs == 1 && physical_reboots == 0);
		assert(notices == 1 && notice_phase == POWER_WILL_WOM);
		assert(notice_detail == (force ? POWER_WOM_FORCED : POWER_WOM_NORMAL));
		owner_trace(force ? "wom-forced" : "wom-normal");
	}

	fixture(); memset(&ota, 0, sizeof(ota));
	assert(sys_plan_WOM(false, now_ms + 5000, false) == 0);
	before_mutex_lock = replace_before_commit;
	power_iteration();
	assert(power_requests.request == SYS_POWER_REQ_WOM && power_requests.state == POWER_REQUEST_QUEUED);
	assert(power_requests.generation == 3 && notices == 3 && physical_offs == 0);
	owner_trace("wom-replaced-after-claim");
	power_iteration();
	assert(power_requests.request == SYS_POWER_REQ_WOM && power_requests.state == POWER_REQUEST_RETRY);
	assert(power_requests.generation == 3 && physical_offs == 0);
	owner_trace("wom-replacement-deferred");
	int64_t deadline = now_ms + 5000;
	for (int i = 0; i < 10; i++) {
		now_ms += 500;
		assert(sys_plan_WOM(false, deadline, false) == 0);
		power_iteration();
	}
	assert(power_requests.request == SYS_POWER_REQ_NONE && power_requests.state == POWER_REQUEST_EMPTY);
	assert(power_requests.generation == 3 && physical_offs == 1 && notices == 3);
	owner_trace("wom-replacement-consumed");

	for (int force = 0; force < 2; force++) {
		for (int stage = 0; stage < 4; stage++) {
#if !CONFIG_SENSOR_TCAL_HEATED
			if (stage == 0) continue;
#endif
			fixture(); memset(&ota, 0, sizeof(ota));
			int64_t due = now_ms + 5000;
			assert(sys_plan_WOM(force, due, false) == 0);
			for (int i = 0; i < 10; i++) {
				now_ms += 500;
				assert(sys_plan_WOM(force, due, false) == 0);
			}
#if CONFIG_SENSOR_TCAL_HEATED
			if (stage == 0) heater_abort_result = -EIO;
#endif
			if (stage == 1) suspend_result = -ETIMEDOUT;
			if (stage >= 2) shutdown_result = -EIO;
			shutdown_access_quiesced = stage != 3;
			power_until_fault_reset();
			assert(physical_reboots == 1 && physical_offs == 0);
			assert(power_requests.physical_started);
			assert(power_requests.state == POWER_REQUEST_EXECUTING);
			assert(power_requests.generation == 1);
			assert(notices == 3 && notice_log[0].phase == POWER_WILL_WOM);
			assert(notice_log[1].phase == POWER_WOM_CANCELLED);
			assert(notice_log[1].detail == (force ? POWER_WOM_FORCED : POWER_WOM_NORMAL));
			assert(notice_log[2].phase == POWER_WILL_REBOOT);
			assert(shutdown_prepare_attempts == 1 && shutdown_prepares == 0);
			assert(wom_setup_calls == 0 && wom_records == 0 && wom_mag_saves == 0);
			assert(warm_flushes == 0 && mag_cold_starts == 0 && retained_writes == 0);
			assert(battery_updates == 0 && log_waits == 0);
			assert(skip_dfu_calls == ADAFRUIT_BOOTLOADER);
			assert(sensor_live == (stage < 2));
			assert(suspend_calls == (stage != 0));
			assert(sensor_shutdown_calls == (stage >= 2));
			assert(mag_prepares == (stage != 0));
#if CONFIG_SENSOR_USE_TCAL
			assert(boot_cal_resets == 0);
#endif
#if CONFIG_SENSOR_TCAL_HEATED
			assert(heater_abort_calls == 1 && !heater_power_ready());
#endif
			sys_cancel_WOM();
			assert(notices == 3 && power_requests.physical_started);
			assert(sys_request_system_off() == -EBUSY);
			assert(sys_request_system_reboot() == -EBUSY);
			assert(sys_ota_reboot_reserve() == -EBUSY);
			assert(notices == 3 && physical_reboots == 1);
			owner_trace("wom-failure-cold-reset");
		}
	}
#endif
}

static void activation_with_competitor(enum sys_power_request request, int phase)
{
	fixture();
	if (request != SYS_POWER_REQ_NONE) {
		assert(sys_power_state_request(request) == 0);
		if (phase == 1) {
			power_iteration(); /* OFF enters RETRY. */
		} else if (phase >= 2) {
			in_flight = power_request_begin(&power_requests, &in_flight_generation);
			assert(in_flight == request);
			finish_during_preparation = phase == 2;
		}
	}
	assert(esb_ota_handle_activate() == 0);
	assert(preparations == 1);
	assert(esb_ota_get_status() == OTA_STATUS_COMPLETE);
	assert(esb_ota_is_active());
	if (in_flight != SYS_POWER_REQ_NONE) {
		/* The producer commits first; owner finish must not erase its reboot. */
		power_request_finish(&power_requests, in_flight, in_flight_generation,
				     in_flight == SYS_POWER_REQ_WOM);
	}
	power_iteration();
	assert(physical_reboots == 1 && physical_offs == 0);
	assert(copies == !OTA_USE_MCUBOOT);
	/* The old reproducer advanced time and dispatched 1000 times forever. */
	for (int i = 0; i < 1000; i++) {
		now_ms += OTA_TIMEOUT_MS + 1;
		esb_ota_service();
		power_iteration();
	}
	assert(physical_reboots == 1 && physical_offs == 0);
}

static unsigned activation_sleeps_before_abort;
static void abort_at_activation_sleep(int milliseconds)
{
	(void)milliseconds;
	assert(!irq_locked);
	if (--activation_sleeps_before_abort == 0) {
		sleep_observer = NULL;
		esb_ota_request_abort();
	}
}

static void abort_at_activation_cutoff(void)
{
	for (unsigned phase = 0; phase <= 4; phase++) {
		fixture();
		assert(sys_request_system_off() == 0);
		power_iteration();
		if (phase == 0) {
			abort_during_preparation = true;
		} else {
			activation_sleeps_before_abort = phase;
			sleep_observer = abort_at_activation_sleep;
		}
		/* Before preparation, abort always wins. Legacy settings preparation
		 * still only touches RAM; MCUboot preparation writes the trailer. */
		bool cancelled = phase == 1 || phase == 2 || (!OTA_USE_MCUBOOT && phase <= 3);
		assert(esb_ota_handle_activate() == (cancelled ? -ECANCELED : 0));
		assert(preparations == (phase != 1 && phase != 2));
		assert(copies == (!cancelled && !OTA_USE_MCUBOOT));
		assert(esb_ota_get_status() == (cancelled ? OTA_STATUS_IDLE : OTA_STATUS_COMPLETE));
		assert(led_test_events[LED_CANCELLED] == cancelled);
		assert(!atomic_get(&ota_abort_requested));
		assert(esb_ota_is_active() && power_requests.ota_reboot == POWER_OTA_REBOOT_READY);
		power_iteration();
		assert(physical_reboots == 1 && physical_offs == 0);
	}
}

static void recovery_after_preparation_failure(void)
{
	fixture();
	assert(sys_request_system_off() == 0);
	power_iteration();
	preparation_result = -EIO;
	assert(esb_ota_handle_activate() == -EIO);
	assert(esb_ota_get_status() == OTA_STATUS_FLASH_ERROR);
	assert(led_test_events[LED_FAILED] == 1 && led_test_events[LED_SUCCESS] == 0);
	assert(physical_reboots == 0 && copies == 0);
	assert(power_requests.ota_reboot == POWER_OTA_REBOOT_NONE);
	/* Failed preparation cancels its reservation, preserving ordinary work. */
	assert(sys_request_system_off() == 0);
	assert(sys_request_system_reboot() == -EBUSY);
	power_iteration();
	esb_ota_service();
	assert(esb_ota_get_status() == OTA_STATUS_FLASH_ERROR);
	assert(esb_ota_is_active());
	assert(led_test_events[LED_SUCCESS] == 0);
	power_iteration();
	assert(physical_reboots == 1 && physical_offs == 0);
}

static void abort_preserves_recovery_ownership(void)
{
	fixture();
	assert(sys_request_system_off() == 0);
	power_iteration();
	observe_abort_clear = true;
	esb_ota_request_abort();
	esb_ota_service();
	observe_abort_clear = false;
	assert(abort_gap_observations == 1);
	assert(esb_ota_get_status() == OTA_STATUS_IDLE); /* Existing wire status. */
	assert(esb_ota_is_active()); /* But no premature physical OFF admission. */
	assert(ota_feedback_state == LED_OTA_ACTIVE && led_test_events[LED_CANCELLED] == 1);
	assert(led_test_events[LED_SUCCESS] == 0);
	assert(!sys_system_off());
	power_iteration();
	assert(physical_reboots == 1 && physical_offs == 0);
#if !OTA_USE_MCUBOOT
	assert(NRF_POWER->GPREGRET != ADAFRUIT_DFU_MAGIC_UF2_RESET);
#endif
}

static void physical_shutdown_wins(void)
{
	fixture();
	/* Model the opposite race order: shutdown committed before OTA admission. */
	assert(sys_request_system_off() == 0);
	assert(power_request_begin(&power_requests, &in_flight_generation) == SYS_POWER_REQ_SYSTEM_OFF);
	assert(power_request_start_physical(&power_requests, false));
	assert(esb_ota_handle_activate() == -EBUSY);
	assert(preparations == 0);
	assert(esb_ota_get_status() == OTA_STATUS_VERIFY_OK);
	assert(led_test_events[LED_REJECTED] == 1 && ota_feedback_state == LED_OTA_ACTIVE);
	esb_ota_request_abort();
	esb_ota_service();
	assert(esb_ota_get_status() == OTA_STATUS_VERIFY_OK);
	now_ms += OTA_TIMEOUT_MS + 1;
	esb_ota_service();
	assert(esb_ota_get_status() == OTA_STATUS_VERIFY_OK);
	assert(physical_reboots == 0);
}

static void observe_airtime(int milliseconds)
{
	assert(milliseconds == TRACKER_EVENT_POWER_FLUSH_MS);
	assert(!power_requests.lock.locked && !power_plan_lock.locked);
	assert(shutdown_prepares == 0);
	assert(sys_ota_reboot_reserve() == -EBUSY);
#if IMU_INT_EXISTS
	assert(sys_plan_WOM(true, now_ms, false) == -EBUSY);
#endif
}

static void power_notices(void)
{
	fixture();
	assert(!sys_system_off() && notices == 0); /* OTA rejection */
	fixture(); memset(&ota, 0, sizeof(ota));
	link_ready = false; /* No usable radio must not make shutdown unbounded. */
	sleep_observer = observe_airtime;
	int64_t before = now_ms;
	assert(sys_request_system_off() == 0);
	power_iteration();
	assert(notices == 1 && notice_phase == POWER_WILL_SHUTDOWN);
	assert(notice_detail == POWER_REASON_UNKNOWN && physical_offs == 1);
	assert(shutdown_prepares == 1 && now_ms - before == TRACKER_EVENT_POWER_FLUSH_MS);
	fixture(); memset(&ota, 0, sizeof(ota));
	assert(power_request_ota_reserve(&power_requests) == 0);
	assert(!sys_system_off() && notices == 0);
	fixture(); memset(&ota, 0, sizeof(ota));
	sleep_observer = observe_airtime;
	before = now_ms;
	assert(sys_request_system_reboot() == 0);
	power_iteration();
	assert(notices == 1 && notice_phase == POWER_WILL_REBOOT);
	assert(physical_reboots == 1 && now_ms - before == TRACKER_EVENT_POWER_FLUSH_MS);
	assert(led_test_quiesced);
	/* Owner-private battery/dock entry must use the same pre-teardown window. */
	fixture(); memset(&ota, 0, sizeof(ota));
	sleep_observer = observe_airtime;
	sys_battery_dock_system_off();
	assert(physical_offs == 1 && notice_phase == POWER_WILL_SHUTDOWN);
#if !IMU_INT_EXISTS
	fixture(); memset(&ota, 0, sizeof(ota));
	assert(sys_plan_WOM(false, now_ms, false) == -ENOTSUP);
	sensor_update_sensor_state(true);
	assert(notices == 0 && physical_offs == 0);
#endif
}

static void private_off_failure_releases_only_its_gate(void)
{
	fixture(); memset(&ota, 0, sizeof(ota));
	shutdown_allowed = false;
	sys_battery_dock_system_off();
	assert(!power_requests.physical_started && physical_offs == 0);
	assert(sys_ota_reboot_reserve() == 0);

	fixture(); memset(&ota, 0, sizeof(ota));
	assert(sys_request_system_reboot() == 0);
	uint32_t queued_generation = power_requests.generation;
	shutdown_allowed = false;
	sys_battery_dock_system_off();
	assert(!power_requests.physical_started);
	assert(power_requests.state == POWER_REQUEST_QUEUED);
	assert(power_requests.request == SYS_POWER_REQ_REBOOT);
	assert(power_requests.generation == queued_generation);
	uint32_t claimed_generation = 0;
	assert(power_request_begin(&power_requests, &claimed_generation) == SYS_POWER_REQ_REBOOT);
	assert(claimed_generation == queued_generation);
	assert(power_request_start_physical(&power_requests, true));
	power_request_finish_private(&power_requests);
	assert(power_requests.physical_started); /* executing token still owns it */
	power_request_finish(&power_requests, SYS_POWER_REQ_REBOOT, claimed_generation, false);
	assert(!power_requests.physical_started);

	fixture(); memset(&ota, 0, sizeof(ota));
	assert(sys_ota_reboot_reserve() == 0);
	sys_battery_dock_system_off();
	assert(power_requests.ota_reboot == POWER_OTA_REBOOT_RESERVED);
	assert(!power_requests.physical_started);
}

#if IMU_INT_EXISTS
static void idle_until(int64_t deadline)
{
	while (now_ms < deadline) {
		now_ms += MIN(100, deadline - now_ms);
		sensor_update_sensor_state(true);
		power_iteration();
	}
}

static void sensor_deadlines_and_cancellation(void)
{
	/* Long ramp preserves original deadline; short ramp/debounce extends only
	 * enough to give a full five-second announced lead. */
	fixture(); memset(&ota, 0, sizeof(ota));
	last_data_time = 10000; last_suspend_attempt_time = 0; now_ms = 14999;
	sensor_update_sensor_state(true);
	assert(notices == 0);
	idle_until(15000);
	assert(notices == 1 && notice_phase == POWER_WILL_WOM);
	idle_until(19999);
	assert(physical_offs == 0);
	idle_until(20000);
	assert(physical_offs == 1 && notice_log[0].time == 15000);
	fixture(); memset(&ota, 0, sizeof(ota)); now_ms = 1500;
	sensor_update_sensor_state(true);
	idle_until(6499);
	assert(physical_offs == 0);
	idle_until(6500);
	assert(physical_offs == 1 && notice_log[0].time == 1500);

	/* Each interruption withdraws an already advertised plan and prevents the
	 * old mailbox from becoming physical after the original deadline. */
	for (int interruption = 0; interruption < 5; interruption++) {
		fixture(); memset(&ota, 0, sizeof(ota));
		sensor_update_sensor_state(true);
		assert(notices == 1);
		now_ms += 100;
		test_active = interruption == 1;
		calibration_active = interruption == 2;
		ota_suppressed = interruption == 3;
		atomic_set(&main_suspended, interruption == 4);
		sensor_update_sensor_state(interruption != 0);
		assert(notices == 2 && notice_phase == POWER_WOM_CANCELLED);
		assert(notice_detail == POWER_WOM_NORMAL);
		now_ms += 10000;
		power_iteration();
		assert(physical_offs == 0);
	}

	fixture(); memset(&ota, 0, sizeof(ota));
	sensor_timeout = SENSOR_SENSOR_TIMEOUT_ACTIVITY;
	now_ms = CONFIG_ACTIVE_TIMEOUT_DELAY - TRACKER_EVENT_WOM_ADVANCE_MS;
	sensor_update_sensor_state(true);
	assert(notice_detail == POWER_WOM_FORCED);
	idle_until(CONFIG_ACTIVE_TIMEOUT_DELAY - 1);
	assert(physical_offs == 0);
	idle_until(CONFIG_ACTIVE_TIMEOUT_DELAY);
	assert(physical_offs == 1);
}

static void readiness_cancel_and_rearm(void)
{
	fixture(); memset(&ota, 0, sizeof(ota)); link_ready = false;
	sensor_update_sensor_state(true);
	power_iteration();
	assert(notices == 0 && physical_offs == 0);
	now_ms += 100;
	sensor_update_sensor_state(false); /* historical stale retry defect */
	link_ready = true; now_ms += 10000;
	power_iteration();
	assert(notices == 0 && physical_offs == 0);
	last_data_time = now_ms;
	last_suspend_attempt_time = now_ms;
	sensor_update_sensor_state(true);
	assert(notices == 1);
	int64_t fresh_notice = now_ms;
	idle_until(fresh_notice + 4999);
	assert(physical_offs == 0);
	idle_until(fresh_notice + 5000);
	assert(physical_offs == 1);

	/* Losing readiness after announcement cancels; renewed readiness earns a
	 * new lead rather than resurrecting the old nearly-expired countdown. */
	fixture(); memset(&ota, 0, sizeof(ota));
	sensor_update_sensor_state(true);
	idle_until(now_ms + 4000);
	link_ready = false;
	sensor_update_sensor_state(true);
	assert(notice_phase == POWER_WOM_CANCELLED);
	link_ready = true; now_ms += 100;
	sensor_update_sensor_state(true);
	fresh_notice = now_ms;
	assert(notice_phase == POWER_WILL_WOM && notices == 3);
	idle_until(fresh_notice + 4999);
	assert(physical_offs == 0);
	idle_until(fresh_notice + 5000);
	assert(physical_offs == 1);

	/* Readiness timeout itself is never advertised: first notice appears when
	 * the timeout permits sleep, followed by a new full lead window. */
	fixture(); memset(&ota, 0, sizeof(ota)); link_ready = false;
	sensor_timeout = SENSOR_SENSOR_TIMEOUT_IMU;
	sensor_update_sensor_state(true);
	/* Exercise the plan directly to keep the normal policy (activity normally
	 * supersedes it at15s) and refresh its continuous-eligibility lease. */
	int64_t original_deadline = wom_deadline;
	int64_t ready_at = original_deadline + 30000;
	while (now_ms < ready_at) {
		now_ms += MIN(100, ready_at - now_ms);
		assert(sys_plan_WOM(false, original_deadline, false) == 0);
		power_iteration();
		if (now_ms < ready_at) { assert(notices == 0); }
	}
	assert(notices == 1 && physical_offs == 0);
	fresh_notice = now_ms;
	for (int i = 0; i < 50; i++) {
		now_ms += 100;
		assert(sys_plan_WOM(false, original_deadline, false) == 0);
		power_iteration();
	}
	assert(physical_offs == 1 && now_ms - fresh_notice == 5000);
}

static void replace_before_commit(void)
{
	sys_cancel_WOM();
	assert(sys_plan_WOM(false, now_ms + 5000, false) == 0);
}

static void stale_generation_and_veto(void)
{
	fixture(); memset(&ota, 0, sizeof(ota));
	assert(sys_plan_WOM(false, now_ms + 5000, false) == 0);
	uint32_t generation = 0;
	enum sys_power_request claimed = power_request_begin(&power_requests, &generation);
	assert(claimed == SYS_POWER_REQ_WOM);
	now_ms += 5000;
	/* Cancellation/rearm runs at the final owner-mutex acquisition boundary. */
	before_mutex_lock = replace_before_commit;
	assert(sys_WOM(false, generation));
	power_request_finish(&power_requests, claimed, generation, true);
	assert(physical_offs == 0 && notices == 3);
	int64_t fresh = now_ms;
	for (int i = 0; i < 50; i++) {
		now_ms += 100;
		assert(sys_plan_WOM(false, fresh + 5000, false) == 0);
		power_iteration();
	}
	assert(physical_offs == 1);

	/* A resumed sensor cannot refresh away a missed eligibility interval even
	 * if the power owner was also delayed and never observed the expiry. */
	fixture(); memset(&ota, 0, sizeof(ota));
	sensor_update_sensor_state(true);
	now_ms += WOM_ELIGIBILITY_LEASE_MS;
	sensor_update_sensor_state(true);
	assert(notices == 3 && notice_log[1].phase == POWER_WOM_CANCELLED);
	int64_t resumed = now_ms;
	idle_until(resumed + 4999);
	assert(physical_offs == 0);
	idle_until(resumed + 5000);
	assert(physical_offs == 1);

	/* A new activity can veto after the sensor's last publication. */
	for (int veto = 0; veto < (CONFIG_CONNECTION_RAW_COLLECTION ? 7 : 5); veto++) {
		fixture(); memset(&ota, 0, sizeof(ota));
		assert(sys_plan_WOM(false, now_ms + 5000, false) == 0);
		for (int i = 0; i < 50; i++) {
			now_ms += 100;
			assert(sys_plan_WOM(false, wom_deadline, false) == 0);
		}
		test_active = veto == 0;
		calibration_active = veto == 1;
		ota_suppressed = veto == 2;
		if (veto == 3) { now_ms += WOM_ELIGIBILITY_LEASE_MS; }
		atomic_set(&main_suspended, veto == 4);
#if CONFIG_CONNECTION_RAW_COLLECTION
		if (veto == 5) assert(connection_set_data_collection(true) == 0);
		if (veto == 6) assert(connection_set_data_collection_batch(true, 25) == 0);
#endif
		power_iteration();
		assert(physical_offs == 0 && notice_phase == POWER_WOM_CANCELLED);
	}
}
#if CONFIG_SENSOR_TCAL_HEATED
static void pending_heat_veto(void)
{
	/* Reservation alone must veto physical WoM, before worker status exists. */
	fixture(); memset(&ota, 0, sizeof(ota));
	assert(sys_plan_WOM(false, now_ms + 5000, false) == 0);
	for (int i = 0; i < 50; i++) {
		now_ms += 100;
		assert(sys_plan_WOM(false, wom_deadline, false) == 0);
	}
	heated_pending = true;
	power_iteration();
	assert(physical_offs == 0 && notice_phase == POWER_WOM_CANCELLED);
	assert(heater_power_ready());
	/* Sensor policy cannot quietly downshift ODR while the request is pending. */
	sensor_update_sensor_state(true);
	assert(sensor_mode == SENSOR_SENSOR_MODE_LOW_NOISE);
}
#endif

static void wom_supersession_and_failure(void)
{
	for (int replacement = 0; replacement < 3; replacement++) {
		fixture(); memset(&ota, 0, sizeof(ota));
		assert(sys_plan_WOM(true, now_ms + 5000, false) == 0);
		if (replacement == 0) {
			assert(sys_request_system_off() == 0);
		} else if (replacement == 1) {
			assert(sys_request_system_reboot() == 0);
		} else {
			assert(sys_ota_reboot_reserve() == 0);
			sys_ota_reboot_resolve(true);
		}
		assert(notices == 2 && notice_phase == POWER_WOM_CANCELLED);
		assert(notice_detail == POWER_WOM_FORCED);
		power_iteration();
		assert(physical_offs == (replacement == 0));
		assert(physical_reboots == (replacement != 0));
	}
	fixture(); memset(&ota, 0, sizeof(ota)); wom_pin = -EIO;
	sensor_update_sensor_state(true);
	idle_until(now_ms + 5000);
	assert(physical_offs == 0 && physical_reboots == 1);
	assert(notices == 3 && notice_log[1].phase == POWER_WOM_CANCELLED);
	assert(notice_log[2].phase == POWER_WILL_REBOOT);
	assert(notice_log[2].prepares == 1);
	assert(shutdown_prepare_attempts == 1 && shutdown_prepares == 1);
	assert(wom_setup_calls == 1 && wom_records == 0 && wom_mag_saves == 0);
	assert(warm_flushes == 1 && mag_cold_starts == 1 && retained_writes == 1);
#if CONFIG_SENSOR_USE_TCAL
	assert(boot_cal_resets == 1);
#endif

	fixture(); memset(&ota, 0, sizeof(ota));
	sensor_update_sensor_state(true);
	idle_until(now_ms + 5000);
	assert(physical_offs == 1 && physical_reboots == 0);
	assert(shutdown_prepare_attempts == 1 && shutdown_prepares == 1);
	assert(wom_setup_calls == 1 && wom_records == 1 && wom_mag_saves == 1);
	assert(warm_flushes == 1 && mag_cold_starts == 0 && retained_writes == 1);
}

static void consumed_intent_cleanup(void)
{
	for (int replacement = 0; replacement < 3; replacement++) {
		fixture(); memset(&ota, 0, sizeof(ota));
		assert(sys_plan_WOM(true, now_ms + 5000, false) == 0);
		uint32_t generation = 0;
		enum sys_power_request claimed = power_request_begin(&power_requests, &generation);
		assert(claimed == SYS_POWER_REQ_WOM_FORCE);
		power_request_finish(&power_requests, claimed, generation, true);
		/* A private owner may have consumed WOM without the policy cleanup. */
		if (replacement == 1) {
			assert(power_request_submit(&power_requests, SYS_POWER_REQ_SYSTEM_OFF,
						    &power_wake_sem) == 0);
		} else if (replacement == 2) {
			assert(power_request_ota_reserve(&power_requests) == 0);
			power_request_ota_resolve(&power_requests, true, &power_wake_sem);
			assert(power_request_begin(&power_requests, &generation) == SYS_POWER_REQ_REBOOT);
		}
		sys_cancel_WOM();
		sys_cancel_WOM();
		assert(notices == 2 && notice_phase == POWER_WOM_CANCELLED);
		assert(notice_detail == POWER_WOM_FORCED);
		if (replacement == 0) {
			/* Cleared intent cannot be resurrected with an expired lead. */
			now_ms += 10000;
			assert(sys_plan_WOM(true, now_ms, false) == 0);
			power_iteration();
			assert(notices == 3 && physical_offs == 0);
		} else if (replacement == 1) {
			power_iteration();
			assert(physical_offs == 1);
		} else {
			assert(sys_system_reboot());
			assert(physical_reboots == 1);
		}
	}
}

static void boot_readiness_budget(void)
{
	/* An early plan (including one cancelled before due) must not consume the
	 * boot's readiness budget. Ready and forced plans must not start it either. */
	fixture(); memset(&ota, 0, sizeof(ota));
	assert(sys_plan_WOM(false, 10000, false) == 0);
	sys_cancel_WOM();
	link_ready = false;
	assert(sys_plan_WOM(true, 10000, false) == 0);
	sys_cancel_WOM();
	now_ms = 5000;
	assert(sys_plan_WOM(false, 10000, false) == 0);
	now_ms = 9000;
	sys_cancel_WOM();
	assert(sys_plan_WOM(false, 10000, false) == 0);
	assert(notice_phase == POWER_WOM_CANCELLED);
	unsigned previous_notices = notices;
	for (; now_ms < 20000; now_ms += 100) {
		assert(sys_plan_WOM(false, 10000, false) == 0);
		power_iteration();
	}
	sys_cancel_WOM(); /* budget began at10000; interruption cannot renew it */
	now_ms = 30000;
	for (; now_ms <= 40000; now_ms += 100) {
		assert(sys_plan_WOM(false, 35000, false) == 0);
		power_iteration();
		if (now_ms < 40000) { assert(notices == previous_notices); }
	}
	assert(notices == previous_notices + 1 && notice_phase == POWER_WILL_WOM);
	assert(notice_log[notices - 1].time == 40000 && physical_offs == 0);
	for (; now_ms <= 45000; now_ms += 100) {
		assert(sys_plan_WOM(false, 35000, false) == 0);
		power_iteration();
	}
	assert(physical_offs == 1);

	/* First blocked attempt at uptime zero still gets exactly one budget. */
	fixture(); memset(&ota, 0, sizeof(ota)); link_ready = false; now_ms = 0;
	assert(sys_plan_WOM(false, 0, false) == 0);
	sys_cancel_WOM();
	now_ms = 30000;
	assert(sys_plan_WOM(false, now_ms, false) == 0);
	assert(notices == 1 && notice_log[0].time == 30000);
	power_iteration();
	assert(physical_offs == 0);
}

static void ramp_anchor_tracks_due_attempts(void)
{
	fixture(); memset(&ota, 0, sizeof(ota));
	last_data_time = 10000; now_ms = 15000;
	sensor_update_sensor_state(true); /* early10s-ramp notice */
	assert(notices == 1);
	now_ms = 16000;
	sensor_update_sensor_state(false);
	last_data_time = now_ms; /* real publication follows the policy pass */
	sensor_update_sensor_state(true);
	/* The old anchor still yields a15s ramp, not5s from the early notice. */
	idle_until(25999);
	assert(notices == 2);
	idle_until(26000);
	assert(notices == 3 && notice_phase == POWER_WILL_WOM);
	idle_until(30999);
	assert(physical_offs == 0);
	idle_until(31000);
	assert(physical_offs == 1);

	/* Due accepted attempt preserves the old ramp reset even without LP2. */
	fixture(); memset(&ota, 0, sizeof(ota)); link_ready = false;
	last_data_time = 10000; now_ms = 20001;
	sensor_update_sensor_state(true);
	now_ms = 20100;
	sensor_update_sensor_state(false);
	last_data_time = now_ms;
	link_ready = true;
	sensor_update_sensor_state(true);
	assert(notices == 1 && notice_log[0].time == 20100);
	idle_until(25099);
	assert(physical_offs == 0);
	idle_until(25100);
	assert(physical_offs == 1);
}

/* A committed runtime timeout change is serialized against the plan by the
 * policy lock. It withdraws only a normal-timeout plan: a forced plan already
 * overrode the stored timeout, and a failed/no-op change must leave the plan
 * and its commit deadline untouched. */
static void wom_timeout_change_gate(void)
{
	/* begin() rejects while a physical shutdown has already started. */
	fixture(); memset(&ota, 0, sizeof(ota));
	power_requests.physical_started = true;
	assert(sys_wom_timeout_change_begin() == -EBUSY);
	power_requests.physical_started = false; /* begin() already released */

	/* Committed change withdraws a normal-timeout plan. */
	fixture(); memset(&ota, 0, sizeof(ota));
	assert(sys_plan_WOM(true, now_ms + 5000, true) == 0);
	assert(wom_planned && wom_announced && wom_normal_timeout);
	unsigned before = notices;
	assert(sys_wom_timeout_change_begin() == 0);
	sys_wom_timeout_change_end(true);
	assert(!wom_planned && !wom_announced);
	assert(notices == before + 1 && notice_phase == POWER_WOM_CANCELLED);

	/* Forced plan (normal_timeout=false) survives the same committed change. */
	fixture(); memset(&ota, 0, sizeof(ota));
	assert(sys_plan_WOM(true, now_ms + 5000, false) == 0);
	assert(wom_planned && wom_announced && !wom_normal_timeout);
	int64_t commit_at = wom_commit_at;
	assert(sys_wom_timeout_change_begin() == 0);
	sys_wom_timeout_change_end(true);
	assert(wom_planned && wom_announced && wom_commit_at == commit_at);

	/* A no-op change never withdraws the normal-timeout plan. */
	fixture(); memset(&ota, 0, sizeof(ota));
	assert(sys_plan_WOM(true, now_ms + 5000, true) == 0);
	assert(wom_planned && wom_announced && wom_normal_timeout);
	commit_at = wom_commit_at;
	assert(sys_wom_timeout_change_begin() == 0);
	sys_wom_timeout_change_end(false);
	assert(wom_planned && wom_announced && wom_commit_at == commit_at);
}
#endif
static void failed_shutdown_keeps_power(void)
{
	for (int reboot = 0; reboot < 2; reboot++) {
		fixture(); memset(&ota, 0, sizeof(ota));
		shutdown_allowed = false;
		assert((reboot ? sys_request_system_reboot() : sys_request_system_off()) == 0);
		power_iteration();
		assert(physical_offs == 0 && physical_reboots == 0 && shutdown_prepares == 0);
#if CONFIG_SENSOR_TCAL_HEATED
		assert(!heater_power_ready());
#endif
		shutdown_allowed = true;
		power_iteration();
		assert(physical_reboots == reboot && physical_offs == !reboot);
	}
}



static void put_le32(uint8_t *p, uint32_t value)
{
	for (unsigned i = 0; i < 4; i++) p[i] = value >> (8 * i);
}

static void begin_packet(uint8_t *packet, uint32_t size)
{
	memset(packet, 0, OTA_BEGIN_PACKET_SIZE);
	packet[0] = ESB_OTA_BEGIN_TYPE;
	put_le32(&packet[2], size);
	put_le32(&packet[6], 0x12345678);
	packet[11] = 1;
	packet[12] = OTA_PROTOCOL_VERSION;
	memcpy(&packet[13], BOARD_TARGET_STRING, sizeof(BOARD_TARGET_STRING));
	packet[63] = crc8_ccitt(0, packet, 63);
}

static void idle_fixture(void)
{
	fixture();
	memset(&ota, 0, sizeof(ota));
}

#if CONFIG_CONNECTION_RAW_COLLECTION
static const uint8_t history_packet[RAW_PACKET_SIZE] = {
	0x13, 3, 0, 0, [RAW_PACKET_SIZE - 1] = 0xa5,
};

static void start_raw(bool batch)
{
	assert((batch ? connection_set_data_collection_batch(true, 25) :
		connection_set_data_collection(true)) == 0);
	if (!batch) {
		raw_ring_store(history_packet);
		assert(connection_request_raw_retransmit(0) == 0);
	}
}

static void assert_raw_history(void)
{
	const uint8_t *packet = raw_ring_get(0);
	assert(packet && memcmp(packet, history_packet, sizeof(history_packet)) == 0);
	assert(!raw_ring_get(RAW_RING_SIZE)); /* Same slot, different stored sequence. */
	assert(raw_retx.count == 1);
}

static void assert_raw_stopped(void)
{
	assert(!connection_raw_collection_active());
	assert(!batch_sensor_active && test_active);
	assert(connection_set_data_collection(true) == -EBUSY);
	assert(connection_set_data_collection_batch(true, 25) == -EBUSY);
	assert(connection_request_raw_retransmit(0) == -EACCES);
}

static void raw_ota_suppression(void)
{
	for (unsigned batch = 0; batch < 2; batch++) {
		idle_fixture();
		start_raw(batch);
		test_active = true;
		esb_remote_cmd_ota_suppress(&no_args);
		assert(!esb_ota_is_active() && connection_get_ota_suppressed());
		assert_raw_stopped();
		esb_remote_cmd_ota_unsuppress(&no_args);
		assert(!connection_raw_collection_active() && test_active);
		esb_remote_cmd_ota_suppress(&no_args);
		assert(test_active);
		esb_remote_cmd_ota_unsuppress(&no_args);
		assert(test_active);
		start_raw(batch);
	}
}

static void raw_ota_handoff(void)
{
	for (unsigned batch = 0; batch < 2; batch++) {
		idle_fixture();
		start_raw(batch);
		test_active = true;
		uint8_t begin[OTA_BEGIN_PACKET_SIZE];
		begin_packet(begin, OTA_FLASH_PAGE_SIZE + 3);
		flash_ready = false;
		assert(esb_ota_handle_begin(begin, sizeof(begin)) == (OTA_SUPPORTED ? -EIO : -ENOTSUP));
		assert(connection_raw_collection_active());
		if (batch) assert(batch_sensor_active && test_active);
		else assert_raw_history();
		if (!OTA_SUPPORTED) continue;
		flash_ready = true;
		suspend_observer = assert_raw_stopped;
		assert(esb_ota_handle_begin(begin, sizeof(begin)) == 0);
#if !OTA_USE_RAM_ENGINE
		uint8_t data[OTA_DATA_HEADER_SIZE + OTA_DATA_MAX_PAYLOAD];
		memset(data, 0x6c, sizeof(data));
		data[0] = ESB_OTA_DATA_TYPE;
		data[1] = connection_get_id();
#if OTA_USE_MCUBOOT
		put_le32(data + OTA_DATA_HEADER_SIZE, OTA_MCUBOOT_IMAGE_MAGIC);
#endif
		for (unsigned seq = 0; ota.bytes_written < ota.image_size; seq++) {
			data[2] = seq >> 8;
			data[3] = seq;
			esb_ota_process_rx_packet(data, sizeof(data));
			assert(ota.state == OTA_STATE_RECEIVING && ota.next_expected_seq == seq + 1);
		}
		assert(flash_mutations == (OTA_USE_MCUBOOT ? 3 : 2));
		assert(flash_last_write_len == 4);
		assert(!memcmp(flash_last_write, "\x6c\x6c\x6c\xff", 4));
		assert(raw_ota_scratch.page[4] == 0x6c); /* Unwritten tail was not cleared. */
#endif
		assert(esb_ota_is_active());
		assert_raw_stopped();
		esb_ota_request_abort();
		esb_ota_service();
		assert(esb_ota_get_status() == OTA_STATUS_IDLE && atomic_get(&ota_reboot_pending));
		assert_raw_stopped();
		power_iteration();
		assert(physical_reboots == 1 && physical_offs == 0);
	}
}
#endif

static void rejected_begin_does_not_own_hardware(void)
{
	for (unsigned rejection = 0; rejection < 7; rejection++) {
		for (unsigned old = 0; old < 2; old++) {
			idle_fixture();
			uint8_t packet[OTA_BEGIN_PACKET_SIZE], expected = OTA_STATUS_ERROR;
			begin_packet(packet, 4);
			switch (rejection) {
			case 0: packet[12]++; break;
			case 1: packet[13] = '!'; expected = OTA_STATUS_BOARD_MISMATCH; break;
			case 2: put_le32(&packet[2], 0); expected = OTA_STATUS_SIZE_ERROR; break;
			case 3: packet[62] = 0xff; expected = OTA_STATUS_SIZE_ERROR; break;
			case 4: flash_ready = false; expected = OTA_STATUS_FLASH_ERROR; break;
			case 5:
#if !OTA_USE_MCUBOOT && !OTA_USE_RAM_ENGINE
				put_le32(&packet[2], 0xC0000);
				expected = OTA_STATUS_SIZE_ERROR;
				break;
#else
				continue;
#endif
			case 6:
#if OTA_USE_MCUBOOT
				region_result = -EIO;
				expected = OTA_STATUS_SIZE_ERROR;
				break;
#else
				continue;
#endif
			}
			packet[63] = crc8_ccitt(0, packet, 63);
			if (old) now_ms += OTA_TIMEOUT_MS + 1;
			assert(esb_ota_handle_begin(packet, sizeof(packet)) < 0);
			assert(esb_ota_get_status() == expected && !esb_ota_is_active());
			assert(suspend_calls == 0 && sensor_shutdown_calls == 0 && flash_mutations == 0);
			esb_ota_request_abort();
			link_ready = false;
			connection_no_transport_iteration();
			assert(esb_ota_get_status() == expected && !esb_ota_is_active());
			assert(!atomic_get(&ota_reboot_pending) && preparations == 0 && physical_reboots == 0);
			assert(sys_request_system_off() == 0);
			power_iteration();
			assert(physical_offs == 1 && physical_reboots == 0);
		}
	}
	/* A rejected packet is not a poisoned lifecycle: correct retry works. */
	idle_fixture();
	uint8_t packet[OTA_BEGIN_PACKET_SIZE];
	begin_packet(packet, 4);
	packet[13] = '!';
	packet[63] = crc8_ccitt(0, packet, 63);
	assert(esb_ota_handle_begin(packet, sizeof(packet)) == -EINVAL);
	begin_packet(packet, 4);
	connection_set_ota_suppressed(true);
	assert(esb_ota_handle_begin(packet, sizeof(packet)) == 0);
	assert(esb_ota_is_active() && suspend_calls == 1 && sensor_shutdown_calls == 1);
#if !OTA_USE_RAM_ENGINE
	int begin_statuses = status_sends;
	esb_ota_periodic_status();
	assert(status_sends == begin_statuses + 1 && esb_ota_get_status() == OTA_STATUS_READY);
#endif
}

#if !OTA_USE_MCUBOOT
static void legacy_application_bounds(void)
{
	const uint32_t app_base = HOST_CODE_OFFSET ? HOST_CODE_OFFSET : 0x1000;
#if OTA_USE_RAM_ENGINE
	const uint32_t largest = HOST_EXPECTED_APP_END - app_base;
#else
	const uint32_t running_end = HOST_CODE_OFFSET + 0x40000;
	const uint32_t largest = HOST_EXPECTED_APP_END - running_end;
#endif
	uint8_t packet[OTA_BEGIN_PACKET_SIZE];
	idle_fixture();
	begin_packet(packet, largest);
	assert(esb_ota_handle_begin(packet, sizeof(packet)) == 0);
	assert(ota.target_flash_base == app_base);
#if OTA_USE_RAM_ENGINE
	assert(ram_launches == 1);
#else
	assert(ota.staging_base == running_end);
#endif

	const uint32_t oversized[] = { largest + 1, UINT32_MAX };
	for (unsigned i = 0; i < sizeof(oversized) / sizeof(oversized[0]); i++) {
		idle_fixture();
		begin_packet(packet, oversized[i]);
		assert(esb_ota_handle_begin(packet, sizeof(packet)) ==
		       (i == 0 && !OTA_USE_RAM_ENGINE ? -ENOMEM : -EINVAL));
		assert(esb_ota_get_status() == OTA_STATUS_SIZE_ERROR && !esb_ota_is_active());
		assert(suspend_calls == 0 && flash_mutations == 0 && ram_launches == 0);
	}
}
#endif

static unsigned service_gap_observations;
static void observe_recovery_wait(int milliseconds)
{
	if (milliseconds != 200) return;
	uint8_t packet[OTA_BEGIN_PACKET_SIZE];
	begin_packet(packet, 4);
	assert(atomic_get(&ota_reboot_pending) && esb_ota_is_active());
	assert(esb_ota_handle_begin(packet, sizeof(packet)) == -EALREADY);
	power_iteration();
	assert(physical_offs == 0 && physical_reboots == 0);
	service_gap_observations++;
}

static void assert_immediate_recovery(uint8_t error)
{
	uint8_t packet[OTA_BEGIN_PACKET_SIZE];
	begin_packet(packet, 4);
	packet[12]++; /* Admission precedes even a different invalid request. */
	packet[63] = crc8_ccitt(0, packet, 63);
	assert(esb_ota_is_active() && esb_ota_get_status() == error);
	int old_suspends = suspend_calls;
	assert(esb_ota_handle_begin(packet, sizeof(packet)) == -EALREADY);
	assert(suspend_calls == old_suspends && esb_ota_get_status() == error);
	assert(sys_request_system_off() == 0);
	link_ready = false;
	service_gap_observations = 0;
	sleep_observer = observe_recovery_wait;
	connection_no_transport_iteration();
	sleep_observer = NULL;
	assert(service_gap_observations == 1);
	assert(esb_ota_get_status() == error && esb_ota_is_active());
	assert(atomic_get(&ota_reboot_pending));
	assert(esb_ota_handle_begin(packet, sizeof(packet)) == -EALREADY);
	assert(!sys_system_off());
	if (suspend_result || (shutdown_result && !shutdown_access_quiesced)) {
		power_iteration();
		assert(physical_reboots == 0 && physical_offs == 0);
		assert(power_requests.state == POWER_REQUEST_RETRY);
		assert(warm_flushes == 0 && retained_writes == 0);
		suspend_result = shutdown_result = 0;
		shutdown_access_quiesced = true;
	}
	power_iteration();
	assert(physical_reboots == 1 && physical_offs == 0);
#if !OTA_USE_MCUBOOT
	assert(NRF_POWER->GPREGRET != ADAFRUIT_DFU_MAGIC_UF2_RESET);
#endif
	esb_ota_service();
	power_iteration();
	assert(physical_reboots == 1);
}

static void admitted_errors_recover_without_transport(void)
{
	for (unsigned failure = 0; failure < 6; failure++) {
		for (unsigned old = 0; old < 2; old++) {
			idle_fixture();
			uint8_t packet[OTA_BEGIN_PACKET_SIZE], expected = OTA_STATUS_ERROR;
			begin_packet(packet, 4);
			if (failure == 0) suspend_result = -EIO;
			if (failure == 1) shutdown_result = -ETIMEDOUT;
			int result = esb_ota_handle_begin(packet, sizeof(packet));
			if (failure < 2) {
				assert(result == (failure == 0 ? -EIO : -ETIMEDOUT));
				assert(sensor_shutdown_calls == (failure == 1));
				assert(flash_mutations == 0 && ram_launches == 0);
			} else {
				assert(result == 0);
				uint8_t data[8] = {ESB_OTA_DATA_TYPE, connection_get_id(), 0, 0};
#if OTA_USE_MCUBOOT
				put_le32(&data[4], OTA_MCUBOOT_IMAGE_MAGIC);
#endif
				if (failure == 2) flash_result = -EIO;
				result = esb_ota_handle_data(data, sizeof(data));
				if (failure == 2) {
					assert(result == -EIO);
					expected = OTA_STATUS_FLASH_ERROR;
				} else {
					assert(result == 0);
					if (failure == 3) crc_result = -EIO;
					if (failure == 4) crc_value ^= 1;
					result = esb_ota_handle_verify();
					expected = failure == 4 ? OTA_STATUS_VERIFY_FAIL : OTA_STATUS_FLASH_ERROR;
					if (failure < 5) assert(result < 0);
					else {
						assert(result == 0);
						preparation_result = -EIO;
						assert(esb_ota_handle_activate() == -EIO);
					}
				}
			}
			if (old) now_ms += OTA_TIMEOUT_MS + 1;
			assert_immediate_recovery(expected);
		}
	}
#if OTA_USE_MCUBOOT
	idle_fixture();
	uint8_t packet[OTA_BEGIN_PACKET_SIZE];
	begin_packet(packet, 4);
	flash_result = -EIO;
	assert(esb_ota_handle_begin(packet, sizeof(packet)) == -EIO);
	assert(sensor_shutdown_calls == 1 && flash_mutations == 1);
	assert_immediate_recovery(OTA_STATUS_FLASH_ERROR);
#endif
}

static void receiving_and_verified_timeouts(void)
{
	for (unsigned verified = 0; verified < 2; verified++) {
		fixture();
		if (!verified) { ota.state = OTA_STATE_RECEIVING; ota.error_code = 0; }
		now_ms = ota.last_data_time + OTA_TIMEOUT_MS;
		esb_ota_service();
		assert(!atomic_get(&ota_reboot_pending));
		now_ms++;
		esb_ota_service();
		assert(esb_ota_get_status() == OTA_STATUS_TIMEOUT && esb_ota_is_active());
		power_iteration();
		assert(physical_reboots == 1 && physical_offs == 0);
	}
}

static void begin_timeout_boots_intact_application(void)
{
	idle_fixture();
	uint8_t packet[OTA_BEGIN_PACKET_SIZE];
	begin_packet(packet, 4);
	assert(esb_ota_handle_begin(packet, sizeof(packet)) == 0);
	now_ms = ota.last_data_time + OTA_TIMEOUT_MS + 1;
	esb_ota_service();
	power_iteration();
	assert(esb_ota_get_status() == OTA_STATUS_TIMEOUT && ota.bytes_written == 0);
	assert(physical_reboots == 1 && NRF_POWER->GPREGRET != ADAFRUIT_DFU_MAGIC_UF2_RESET);
}

static void committed_off_rejects_begin(void)
{
	idle_fixture();
	uint8_t packet[OTA_BEGIN_PACKET_SIZE];
	begin_packet(packet, 4);
	assert(sys_request_system_off() == 0);
	uint32_t generation;
	assert(power_request_begin(&power_requests, &generation) == SYS_POWER_REQ_SYSTEM_OFF);
	assert(power_request_start_physical(&power_requests, false));
	assert(esb_ota_handle_begin(packet, sizeof(packet)) == -EBUSY);
	assert(!esb_ota_is_active() && suspend_calls == 0 && flash_mutations == 0);
}

static void request_abort_during_suspend(void)
{
	suspend_observer = NULL;
	assert(esb_ota_is_active() && ota.session_started);
	esb_ota_request_abort();
	/* The ESB producer may enqueue intent, never clear the owner's context. */
	assert(ota.session_started && ota.image_size == 4);
	assert(!atomic_get(&ota_reboot_pending));
	assert(physical_reboots == 0 && physical_offs == 0);
}

#if !OTA_USE_RAM_ENGINE
static void begin_serializes_remote_abort(void)
{
	idle_fixture();
	uint8_t packet[OTA_BEGIN_PACKET_SIZE];
	begin_packet(packet, 4);
	suspend_observer = request_abort_during_suspend;
	assert(esb_ota_handle_begin(packet, sizeof(packet)) == 0);
	assert(ota.session_started && ota.image_size == 4 && ota.state == OTA_STATE_READY);
	assert(sensor_shutdown_calls == 1 && !atomic_get(&ota_reboot_pending));
	esb_ota_service();
	assert(esb_ota_get_status() == OTA_STATUS_IDLE && esb_ota_is_active());
	assert(atomic_get(&ota_reboot_pending));
	assert(esb_ota_handle_begin(packet, sizeof(packet)) == -EALREADY);
	power_iteration();
	assert(physical_reboots == 1 && physical_offs == 0);
	assert(NRF_POWER->GPREGRET != ADAFRUIT_DFU_MAGIC_UF2_RESET);
}
#else
static unsigned launcher_sleep_index, abort_at_sleep;
static void request_abort_during_launcher_sleep(int milliseconds)
{
	(void)milliseconds;
	assert(!irq_locked); /* Recovery service must regain interrupts before sleep. */
	if (++launcher_sleep_index == abort_at_sleep) request_abort_during_suspend();
}

static void ram_handoff_serializes_abort(void)
{
	/* Test the actual complete launcher, including its late sleep and final
	 * IRQ-locked handoff. Peripheral registers and the ARM entry are leaves. */
	for (unsigned phase = 0; phase < 5; phase++) {
		idle_fixture();
		uint8_t packet[OTA_BEGIN_PACKET_SIZE];
		begin_packet(packet, 4);
		launcher_sleep_index = 0;
		abort_at_sleep = phase;
		if (phase == 0) suspend_observer = request_abort_during_suspend;
		sleep_observer = request_abort_during_launcher_sleep;
		assert(esb_ota_handle_begin(packet, sizeof(packet)) == 0);
		sleep_observer = NULL;
		assert(sensor_shutdown_calls == 1 && radio_disables == 1);
		assert(ram_launches == 0 && !ram_engine_irq_disabled);
		assert(MPU->CTRL == 1 && !irq_locked);
		assert(ota.state == OTA_STATE_IDLE && esb_ota_is_active());
		assert(atomic_get(&ota_reboot_pending));
		assert(esb_ota_handle_begin(packet, sizeof(packet)) == -EALREADY);
		power_iteration();
		assert(physical_reboots == 1 && physical_offs == 0);
		assert(NRF_POWER->GPREGRET != ADAFRUIT_DFU_MAGIC_UF2_RESET);
	}
	idle_fixture();
	uint8_t packet[OTA_BEGIN_PACKET_SIZE];
#if CONFIG_CONNECTION_RAW_COLLECTION
	start_raw(false);
#endif
	begin_packet(packet, 4);
	raw_quiesce_error = -ETIMEDOUT;
	assert(esb_ota_handle_begin(packet, sizeof(packet)) == -ETIMEDOUT);
	assert(!esb_ota_is_active() && !sensor_shutdown_calls && !raw_quiesced);
	assert(!radio_disables && !ram_launches && !atomic_get(&ota_reboot_pending));
	assert(esb_ota_handle_data(packet, sizeof(packet)) == (OTA_USES_STAGING ? -EINVAL : -ENOTSUP) && !flash_mutations);
#if CONFIG_CONNECTION_RAW_COLLECTION
	assert(connection_get_data_collection());
	assert_raw_history();
#endif
	raw_quiesce_error = 0;
	assert(esb_ota_handle_begin(packet, sizeof(packet)) == 0);
	assert(ram_launches == 1 && ram_engine_irq_disabled && MPU->CTRL == 0);
	assert(!atomic_get(&ota_reboot_pending));
}
#endif

static void abort_precedes_queued_commands(void)
{
	const uint8_t commands[] = { ESB_OTA_BEGIN_TYPE, ESB_OTA_DATA_TYPE,
		ESB_OTA_VERIFY_TYPE, ESB_OTA_ACTIVATE_TYPE };
	for (unsigned i = 0; i < sizeof(commands); i++) {
		fixture(); /* A verified image would otherwise permit ACTIVATE. */
		uint8_t packet[OTA_BEGIN_PACKET_SIZE];
		begin_packet(packet, 4);
		packet[0] = commands[i];
		packet[63] = crc8_ccitt(0, packet, 63);
		esb_ota_request_abort();
		assert(ota.state == OTA_STATE_VERIFYING && !atomic_get(&ota_reboot_pending));
		esb_ota_process_rx_packet(packet, sizeof(packet));
		assert(esb_ota_get_status() == OTA_STATUS_IDLE && esb_ota_is_active());
		assert(atomic_get(&ota_reboot_pending));
		assert(preparations == 0 && flash_mutations == 0 && suspend_calls == 0);
		/* Later queued packets cannot restart or modify the cancelled session. */
		esb_ota_process_rx_packet(packet, sizeof(packet));
		assert(esb_ota_get_status() == OTA_STATUS_IDLE);
		power_iteration();
		assert(physical_reboots == 1 && physical_offs == 0);
	}
}

static void inactive_abort_does_not_cancel_next_begin(void)
{
	for (unsigned rejected = 0; rejected < 2; rejected++) {
		idle_fixture();
		uint8_t packet[OTA_BEGIN_PACKET_SIZE];
		begin_packet(packet, 4);
		if (rejected) {
			packet[13] = '!';
			packet[63] = crc8_ccitt(0, packet, 63);
			assert(esb_ota_handle_begin(packet, sizeof(packet)) == -EINVAL);
			begin_packet(packet, 4);
		}
		esb_ota_request_abort();
		assert(!atomic_get(&ota_abort_requested));
		assert(esb_ota_handle_begin(packet, sizeof(packet)) == 0);
		esb_ota_service();
		assert(ota.session_started && ota.image_size == 4);
		assert(!atomic_get(&ota_reboot_pending));
		assert(physical_reboots == 0);
	}
}

static void tcal_sleep_policy(void)
{
	/* A deliberate local/remote collection session must not require test mode. */
	fixture(); memset(&ota, 0, sizeof(ota));
	now_ms = (int64_t)CONFIG_CONNECTION_TIMEOUT_DELAY + CONFIG_ACTIVE_TIMEOUT_DELAY + 10000;
	esb_remote_cmd_tcal_auto_on(&no_args);
	assert(!test_mode_get());
#if CONFIG_SENSOR_USE_TCAL
	assert(sensor_tcal_get_auto_calibration());
	sensor_update_sensor_state(true);
	assert(sensor_mode == SENSOR_SENSOR_MODE_LOW_NOISE && !wom_planned);
#endif
	ping_failures = TX_ERROR_THRESHOLD;
	connection_error_start_time = 1;
	esb_timeout_locked(connection_error_start_time, false);
#if CONFIG_SENSOR_USE_TCAL
	assert(!shutdown_requested);
	esb_timeout_locked(0, true);
	assert(!shutdown_requested);
	esb_remote_cmd_tcal_auto_off(&no_args);
	assert(!sensor_tcal_get_auto_calibration() && accum_resets == 1);
	esb_timeout_locked(connection_error_start_time, false);
#else
	esb_remote_cmd_tcal_auto_off(&no_args);
#endif
	assert(shutdown_requested && relay_woken); /* disabled feature / auto off restores timeout */
	power_iteration();
	assert(physical_offs == 1);

	fixture(); memset(&ota, 0, sizeof(ota));
	now_ms = CONFIG_CONNECTION_TIMEOUT_DELAY + 1;
	esb_remote_cmd_tcal_auto_on(&no_args);
#if CONFIG_SENSOR_USE_TCAL
	esb_timeout_locked(0, true);
	assert(!shutdown_requested);
	sensor_tcal_set_auto_calibration(false);
#endif
	esb_timeout_locked(0, true);
	assert(shutdown_requested && relay_woken);
	power_iteration();
	assert(physical_offs == 1);

#if CONFIG_SENSOR_USE_TCAL
	/* Ordinary explicit shutdown and the owner's battery/dock safety path win. */
	for (int safety = 0; safety < 2; safety++) {
		fixture(); memset(&ota, 0, sizeof(ota));
		sensor_tcal_set_auto_calibration(true);
		if (safety) {
			assert(sys_system_off());
		} else {
			assert(sys_request_system_off() == 0);
			power_iteration();
		}
		assert(physical_offs == 1);
	}
#if IMU_INT_EXISTS
	for (int forced = 0; forced < 2; forced++) {
		fixture(); memset(&ota, 0, sizeof(ota));
		assert(sys_plan_WOM(forced, now_ms + 5000, false) == 0);
		uint32_t generation = 0;
		enum sys_power_request claimed = power_request_begin(&power_requests, &generation);
		assert(claimed == (forced ? SYS_POWER_REQ_WOM_FORCE : SYS_POWER_REQ_WOM));
		sensor_tcal_set_auto_calibration(true);
		assert(!wom_planned && notice_phase == POWER_WOM_CANCELLED);
		assert(sys_WOM(forced, generation));
		power_request_finish(&power_requests, claimed, generation, true);
		for (int i = 0; i < 100; i++) {
			now_ms += 1000;
			sensor_update_sensor_state(true);
			power_iteration();
			assert(!wom_planned && physical_offs == 0);
			assert(sensor_mode == SENSOR_SENSOR_MODE_LOW_NOISE);
		}
		/* Even a stale producer's new forced plan cannot bypass final veto. */
		assert(sys_plan_WOM(forced, now_ms, false) == 0);
		power_iteration();
		assert(!wom_planned && physical_offs == 0);
		sensor_tcal_set_auto_calibration(false);
		assert(sensor_tcal_get_enabled()); /* compensation alone is not a veto */
		sensor_update_sensor_state(true);
		assert(wom_planned);
		idle_until(now_ms + 5000);
		assert(physical_offs == 1);
	}
#endif
#if CONFIG_SENSOR_TCAL_HEATED
	fixture(); memset(&ota, 0, sizeof(ota));
	maintenance_busy = true;
	sensor_tcal_set_auto_calibration(true);
	assert(!sensor_tcal_get_auto_calibration());
#endif
#endif
}

static void manual_wom_entry(void)
{
	fixture(); memset(&ota, 0, sizeof(ota));
#if !CONFIG_USE_IMU_WAKE_UP || !IMU_INT_EXISTS
	assert(sys_request_WOM_now() == -ENOTSUP);
	assert(!sys_WOM_manual_pending() && notices == 0 && physical_offs == 0);
#else
	assert(sys_request_WOM_now() == 0);
	int64_t due = wom_commit_at;
	assert(due == now_ms + TRACKER_EVENT_WOM_ADVANCE_MS);
	assert(wom_manual && wom_force && !wom_normal_timeout);
	assert(notices == 1 && notice_phase == POWER_WILL_WOM && notice_detail == POWER_WOM_FORCED);
	/* Moving at 40 Hz cannot cancel entry; neither can an elapsed idle
	 * shutdown profile replace the requested actual WOM with ordinary OFF. */
	sensor_timeout = SENSOR_SENSOR_TIMEOUT_ACTIVITY;
	last_data_time = now_ms - CONFIG_ACTIVE_TIMEOUT_DELAY - 1;
	for (int i = 0; i < 199; i++) {
		now_ms += 25;
		sensor_update_sensor_state(i % 2 != 0);
		assert(sys_request_WOM_now() == 0);
		assert(sys_plan_WOM(true, now_ms, true) == -EBUSY);
		assert(wom_commit_at == due && notices == 1);
		power_iteration();
		assert(physical_offs == 0 && sys_WOM_manual_pending());
	}
	assert(sys_wom_timeout_change_begin() == 0);
	sys_wom_timeout_change_end(true);
	assert(wom_manual && wom_commit_at == due);
	now_ms = due; /* Eligibility lease has long expired; direct request persists. */
	assert(sys_request_WOM_now() == 0 && wom_commit_at == due);
	power_iteration();
	assert(physical_offs == 1 && physical_reboots == 0 && wom_setup_calls == 1);
	assert(!sys_WOM_manual_pending());

	/* Every safety veto rejects admission and also cancels accepted work
	 * throughout the warning and at the due-time physical gate. */
	for (int veto = 0; veto < 7; veto++) {
#if !CONFIG_SENSOR_USE_TCAL
		if (veto == 5) continue;
#endif
#if !CONFIG_SENSOR_TCAL_HEATED
		if (veto == 6) continue;
#endif
		for (int admitted = 0; admitted < 3; admitted++) {
			fixture(); memset(&ota, 0, sizeof(ota));
			if (admitted) assert(sys_request_WOM_now() == 0);
			test_active = veto == 0;
			calibration_active = veto == 1;
			ota_suppressed = veto == 2;
			atomic_set(&main_suspended, veto == 3);
			if (veto == 4) ota.session_started = true;
#if CONFIG_SENSOR_USE_TCAL
			atomic_set(&tcal_auto_calibration_enabled, veto == 5);
#endif
#if CONFIG_SENSOR_TCAL_HEATED
			heated_pending = veto == 6;
#endif
			assert(sys_request_WOM_now() == -EBUSY);
			if (admitted) {
				now_ms = admitted == 1 ? now_ms + 100 : wom_commit_at;
				power_iteration();
				assert(!wom_manual && notice_phase == POWER_WOM_CANCELLED);
			} else assert(notices == 0);
			assert(physical_offs == 0 && physical_reboots == 0);
		}
	}
	for (int owner = 0; owner < 4; owner++) {
		fixture(); memset(&ota, 0, sizeof(ota));
		if (owner == 0) assert(sys_request_system_off() == 0);
		if (owner == 1) assert(sys_request_system_reboot() == 0);
		if (owner == 2) assert(sys_ota_reboot_reserve() == 0);
		if (owner == 3) power_requests.physical_started = true;
		assert(sys_request_WOM_now() == -EBUSY && !wom_manual && notices == 0);
	}
	for (int cancel = 0; cancel < 4; cancel++) {
		fixture(); memset(&ota, 0, sizeof(ota));
		assert(sys_request_WOM_now() == 0);
		if (cancel == 0) sys_cancel_WOM();
		if (cancel == 1) assert(sys_request_system_off() == 0);
		if (cancel == 2) assert(sys_request_system_reboot() == 0);
		if (cancel == 3) assert(sys_ota_reboot_reserve() == 0);
		assert(!sys_WOM_manual_pending() && notice_phase == POWER_WOM_CANCELLED);
	}
	fixture(); memset(&ota, 0, sizeof(ota));
	assert(sys_plan_WOM(false, now_ms + 10000, true) == 0);
	test_active = true;
	assert(sys_request_WOM_now() == -EBUSY);
	assert(wom_planned && !wom_manual && notices == 1);
	test_active = false;
	assert(sys_request_WOM_now() == 0);
	assert(notices == 3 && wom_manual && !wom_normal_timeout);
	assert(wom_commit_at == now_ms + TRACKER_EVENT_WOM_ADVANCE_MS);
	sys_cancel_WOM();
#endif
}

#if !OTA_USE_RAM_ENGINE
static void data_integrity_and_crc32_guards(void)
{
	idle_fixture();
	uint8_t begin[OTA_BEGIN_PACKET_SIZE];
	begin_packet(begin, 180);
	assert(esb_ota_handle_begin(begin, sizeof(begin)) == 0);

	/* Short initial chunk (<44) on multi-packet image must be rejected. */
	uint8_t short_init[OTA_DATA_HEADER_SIZE + 20];
	memset(short_init, 0x55, sizeof(short_init));
	short_init[0] = ESB_OTA_DATA_TYPE;
	short_init[1] = connection_get_id();
	short_init[2] = 0;
	short_init[3] = 0;
	assert(esb_ota_handle_data(short_init, sizeof(short_init)) == -EINVAL);
	assert(ota.next_expected_seq == 0 && ota.bytes_written == 0);

	/* Valid CRC32 packet 0 (68 bytes). */
	uint8_t pkt[OTA_DATA_HEADER_SIZE + OTA_DATA_MAX_PAYLOAD + OTA_DATA_CRC32_SIZE];
	memset(pkt, 0x3A, sizeof(pkt));
	pkt[0] = ESB_OTA_DATA_CRC32_TYPE;
	pkt[1] = connection_get_id();
	pkt[2] = 0;
	pkt[3] = 0;
#if OTA_USE_MCUBOOT
	put_le32(&pkt[4], OTA_MCUBOOT_IMAGE_MAGIC);
#endif
	put_le32(&pkt[64], crc32_ieee(&pkt[2], 62));

	/* Wrong tracker ID is ignored. */
	pkt[1] = connection_get_id() + 1;
	assert(esb_ota_handle_data(pkt, sizeof(pkt)) == -EINVAL);
	assert(ota.next_expected_seq == 0 && !ota.data_crc32_active);
	pkt[1] = connection_get_id();

	/* Single bit flip in payload is caught by CRC32. */
	pkt[10] ^= 0x01;
	assert(esb_ota_handle_data(pkt, sizeof(pkt)) == -EBADMSG);
	assert(ota.next_expected_seq == 0 && !ota.data_crc32_active);
	pkt[10] ^= 0x01;

	/* Uncorrupted packet 0 succeeds and locks session to CRC32. */
	assert(esb_ota_handle_data(pkt, sizeof(pkt)) == 0);
	assert(ota.next_expected_seq == 1 && ota.bytes_written == 60 && ota.data_crc32_active);

	/* Legacy 0x20 downgrade is rejected once CRC32 is active. */
	uint8_t legacy[OTA_DATA_HEADER_SIZE + OTA_DATA_MAX_PAYLOAD];
	memset(legacy, 0x4B, sizeof(legacy));
	legacy[0] = ESB_OTA_DATA_TYPE;
	legacy[1] = connection_get_id();
	legacy[2] = 0;
	legacy[3] = 1;
	assert(esb_ota_handle_data(legacy, sizeof(legacy)) == -EBADMSG);
	assert(ota.next_expected_seq == 1 && ota.bytes_written == 60);

	/* Short non-final CRC32 chunk (50 != 60) is rejected. */
	uint8_t short_mid[OTA_DATA_HEADER_SIZE + 50 + OTA_DATA_CRC32_SIZE];
	memset(short_mid, 0x77, sizeof(short_mid));
	short_mid[0] = ESB_OTA_DATA_CRC32_TYPE;
	short_mid[1] = connection_get_id();
	short_mid[2] = 0;
	short_mid[3] = 1;
	put_le32(&short_mid[54], crc32_ieee(&short_mid[2], 52));
	assert(esb_ota_handle_data(short_mid, sizeof(short_mid)) == -EINVAL);
	assert(ota.next_expected_seq == 1 && ota.bytes_written == 60);
}
#endif

#if OTA_BL_SUPPORTED
static void bootloader_ota_staging_and_preflight_rejection(void)
{
#if defined(CONFIG_SOC_NRF52833)
	const uint32_t bl_base = 0x00074000u;
#else
	const uint32_t bl_base = 0x000F4000u;
#endif
	const uint32_t bl_size = 0x9838u;
	uint8_t packet[OTA_BEGIN_PACKET_SIZE];

	/* Insufficient free flash rejects at BEGIN without owning hardware. */
	idle_fixture();
	bl_preflight_result = -ENOMEM;
	bl_preflight_err = OTA_STATUS_SIZE_ERROR;
	begin_packet(packet, bl_size);
	packet[61] = (uint8_t)((bl_base >> 12) >> 8);
	packet[62] = (uint8_t)(bl_base >> 12);
	packet[63] = crc8_ccitt(0, packet, 63);
	assert(esb_ota_handle_begin(packet, sizeof(packet)) == -ENOMEM);
	assert(esb_ota_get_status() == OTA_STATUS_SIZE_ERROR && !esb_ota_is_active());
	assert(suspend_calls == 0 && flash_mutations == 0 && ram_launches == 0 && bl_activate_calls == 0);

	/* A subsequent normal application OTA BEGIN still succeeds cleanly. */
	bl_preflight_result = 0;
	begin_packet(packet, 4);
	assert(esb_ota_handle_begin(packet, sizeof(packet)) == 0);
	assert(!ota.is_bootloader);
#if OTA_USE_RAM_ENGINE
	assert(ram_launches == 1);
#else
	assert(ota.state == OTA_STATE_READY);
#endif

	/* Bootloader OTA bypasses RAM engine, stages 40 KiB below storage, and activates via MBR. */
	idle_fixture();
	begin_packet(packet, bl_size);
	packet[61] = (uint8_t)((bl_base >> 12) >> 8);
	packet[62] = (uint8_t)(bl_base >> 12);
	packet[63] = crc8_ccitt(0, packet, 63);
	assert(esb_ota_handle_begin(packet, sizeof(packet)) == 0);
	assert(ota.is_bootloader && ota.state == OTA_STATE_READY);
	assert(ota.target_flash_base == bl_base);
	assert(ota.staging_base == ((HOST_EXPECTED_APP_END - 0xA000u) & ~(OTA_FLASH_PAGE_SIZE - 1u)));
	assert(ram_launches == 0 && suspend_calls == 1);

	uint32_t sent = 0;
	uint16_t seq = 0;
	while (sent < bl_size) {
		uint32_t chunk = bl_size - sent;
		if (chunk > 48u) {
			chunk = 48u;
		}
		uint8_t data_pkt[OTA_DATA_HEADER_SIZE + 48];
		memset(data_pkt, 0xA5, OTA_DATA_HEADER_SIZE + chunk);
		data_pkt[0] = ESB_OTA_DATA_TYPE;
		data_pkt[1] = connection_get_id();
		data_pkt[2] = (uint8_t)(seq >> 8);
		data_pkt[3] = (uint8_t)seq;
		assert(esb_ota_handle_data(data_pkt, OTA_DATA_HEADER_SIZE + chunk) == 0);
		sent += chunk;
		seq++;
	}
	assert(ota.bytes_written == bl_size);
	assert(esb_ota_handle_verify() == 0 && esb_ota_get_status() == OTA_STATUS_VERIFY_OK);
	assert(esb_ota_handle_activate() == 0 && esb_ota_get_status() == OTA_STATUS_COMPLETE);
	assert(bl_activate_calls == 1 && copies == 0 && ram_launches == 0);
	power_iteration();
	assert(physical_reboots == 1 && physical_offs == 0);
}
#endif

int main(void)
{
#if CONFIG_CONNECTION_RAW_COLLECTION
	raw_ota_handoff();
	raw_ota_suppression();
#endif
	if (!OTA_SUPPORTED) {
		puts("PASS raw collection without OTA support");
		return 0;
	}
	manual_wom_entry();
	owner_request_dispatch();
#if HOST_MANUAL_ONLY
	puts("PASS manual WOM capability/custom automatic-shutdown policy");
	return 0;
#endif
	tcal_sleep_policy();
#if OTA_USES_STAGING
	activation_with_competitor(SYS_POWER_REQ_NONE, 0);
	for (int phase = 0; phase < 4; phase++) {
		activation_with_competitor(SYS_POWER_REQ_SYSTEM_OFF, phase);
	}
	activation_with_competitor(SYS_POWER_REQ_WOM, 2);
	activation_with_competitor(SYS_POWER_REQ_WOM, 3);
	activation_with_competitor(SYS_POWER_REQ_REBOOT, 2);
	activation_with_competitor(SYS_POWER_REQ_REBOOT, 3);
	abort_at_activation_cutoff();
	recovery_after_preparation_failure();
	abort_preserves_recovery_ownership();
	physical_shutdown_wins();
	failed_shutdown_keeps_power();
	rejected_begin_does_not_own_hardware();
#if !OTA_USE_MCUBOOT
	legacy_application_bounds();
#endif
#if OTA_BL_SUPPORTED
	bootloader_ota_staging_and_preflight_rejection();
#endif
	admitted_errors_recover_without_transport();
	receiving_and_verified_timeouts();
#else
	idle_fixture();
	assert(esb_ota_handle_verify() == -ENOTSUP);
	assert(esb_ota_handle_activate() == -ENOTSUP);
	rejected_begin_does_not_own_hardware();
	legacy_application_bounds();
#endif
	begin_timeout_boots_intact_application();
	committed_off_rejects_begin();
#if !OTA_USE_RAM_ENGINE
	data_integrity_and_crc32_guards();
	begin_serializes_remote_abort();
#else
	ram_handoff_serializes_abort();
#endif
#if OTA_USES_STAGING
	abort_precedes_queued_commands();
#endif
	inactive_abort_does_not_cancel_next_begin();
	power_notices();
	private_off_failure_releases_only_its_gate();
#if IMU_INT_EXISTS
#if CONFIG_SENSOR_TCAL_HEATED
	pending_heat_veto();
#endif
	sensor_deadlines_and_cancellation();
	readiness_cancel_and_rearm();
	stale_generation_and_veto();
	wom_supersession_and_failure();
	consumed_intent_cleanup();
	boot_readiness_budget();
	ramp_anchor_tracks_due_attempts();
	wom_timeout_change_gate();
#endif
	printf("PASS OTA/power activation, owner races, recovery and physical exclusion (MCUboot=%d)\n",
	       OTA_USE_MCUBOOT);
	return 0;
}
