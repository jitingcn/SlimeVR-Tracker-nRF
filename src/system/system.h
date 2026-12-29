#ifndef SLIMENRF_SYSTEM
#define SLIMENRF_SYSTEM

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "led.h"
#include "power.h"
#include "status.h"

#if CONFIG_BOOTLOADER_MCUBOOT ? CONFIG_MCUBOOT_SERIAL_BOOT_MODE_AVAILABLE : \
    (CONFIG_BUILD_OUTPUT_UF2 || CONFIG_BOARD_HAS_NRF5_BOOTLOADER)
#define DFU_EXISTS 1
#else
#define DFU_EXISTS 0
#endif

#define RBT_CNT_ID 1
#define PAIRED_ID 2
#define MAIN_ACCEL_BIAS_ID 3 // Reserved retired accelerometer bias; do not reuse.
#define MAIN_GYRO_BIAS_ID 4
#define MAIN_MAG_BIAS_ID 5
#define MAIN_GYRO_SENS_ID 6
#define MAIN_ACC_6_BIAS_ID 7

#define BATT_STATS_LAST_RUN_ID 8
#define BATT_STATS_INTERVAL_0 9 // ID 9 to 27 (19 stored intervals 0..18; ID 28 reserved)
#define BATT_STATS_CURVE_ID 29

#define MAIN_SENSOR_DATA_ID 30 // Reserved legacy BMI270 data in NVS; do not reuse.
#define RF_CHANNEL_ID 31
#define MAG_ENABLED_ID 37
#define TCAL_ENABLED_ID 38
#define MAG_ONLINE_CALIBRATION_ID 39
#define WOM_TIMEOUT_MINUTES_ID 40

#define MAG_ONLINE_CALIBRATION_DEFAULT 0
#define MAG_ONLINE_CALIBRATION_ENABLED 1
#define MAG_ONLINE_CALIBRATION_DISABLED 2

#if CONFIG_SENSOR_USE_TCAL
#define MAIN_GYRO_TEMP_ID 32
#define MAIN_GYRO_TCAL_POINTS_ID 33
#define MAIN_GYRO_TCAL_COEFFS_ID 34 // Reserved legacy polynomial data; do not reuse.
#define MAIN_GYRO_TCAL_STATE_ID  35
#define MAIN_GYRO_TCAL_CORRECTION_ID 36
#endif

void configure_sense_pins(void);
/* Final SYSTEMOFF gate: re-arm saved STAT SENSE with interrupts disabled. */
void sys_enter_poweroff(void);

/* Complete RESETREAS snapshot captured once at PRE_KERNEL_1, before W1C. */
uint32_t sys_get_reset_reason(void);
/* One-shot bootloader handoff capability; false before PRE_KERNEL_1 capture. */
bool sys_bootloader_supports_recovery(void);

uint8_t reboot_counter_read(void);
void reboot_counter_write(uint8_t reboot_counter);

/* Eager retained + NVS write, thread context only.
 * Returns 0 on persistence success, -EIO if NVS cannot initialize, or the
 * negative NVS write error. On failure retained RAM is still updated/sealed.
 */
int sys_write(uint16_t id, void *ptr, const void *data, size_t len);
void sys_write_warm(uint16_t id, void *retained_ptr, const void *data, size_t len);
void sys_warm_transaction_begin(void);
/* Same ownership/end contract as begin; false leaves storage untouched. */
bool sys_warm_transaction_try_begin(void);
void sys_warm_transaction_mark(uint16_t id, void *retained_ptr, size_t len);
void sys_warm_transaction_end(bool retained_changed);
#if CONFIG_SENSOR_USE_TCAL
void sys_warm_feedback_arm(uint32_t identity); /* Call only with warm transaction held. */
#endif
int sys_flush_warm(void); /* Existing eager flush policy; negative persistence error. */
int sys_read_status(uint16_t id, void *data, size_t len);
void sys_read(uint16_t id, void *data, size_t len);
/* Caller-confirmed reset; cancels deferred IMU writes before clearing storage.
 * Storage errors are logged; live runtime settings still require a reboot. */
int sys_clear(void); /* Caller confirms destructive clear; 0: cleared, negative: failed. */
void sys_nvs_stats(void);

int set_sensor_clock(bool enable, float rate, float* actual_rate);

/* Boolean GPIO readers report active only for a positive sample. Read errors
 * are inactive, not evidence of a button gesture, dock or charging state. */
bool button_read(void);
bool button_read_filtered(void);

bool dock_read(void);
bool chg_read(void);
bool stby_read(void);
/* Fresh complete GPIO charger tuple; errors leave both outputs untouched.
 * stat-gpios supports only driven-low charging, driven-high full, high-Z neither.
 * STAT verifies input direction, connection and weak bias before observations.
 * Weak pull probing is serialized with sleep SENSE setup; -EBUSY once armed.
 * Legacy active CHG wins completion conflicts. Inactive CHG requires STBY or
 * explicit charger-full-on-plug; CHG-only boards remain unknown. */
int sys_charger_snapshot(bool *charging, bool *charged);
void sys_control_usb_wake(void);

/* 0: power request accepted after a manual release-to-exit 1.8s window;
 * positive: deliberate long-hold cancellation; negative: admission rejected
 * (not a pairing request). Protective/automatic paths never use this window. */
int sys_user_shutdown(void);
/* 0: asynchronous OFF request accepted; negative: admission rejected. */
int sys_command_shutdown(void);
int sys_command_shutdown_request(uint32_t request, uint32_t accepted_event, uint32_t terminal_event);
int sys_enter_dfu(bool ota); /* Accepted handoff is not bootloader readiness. */
void sys_skip_dfu(void);
void sys_reset_mode(uint8_t mode);

void sys_print_last_fatal(void);
void sys_get_bootloader_info(uint8_t info[4]);
void sys_print_bootloader(void);

#endif
