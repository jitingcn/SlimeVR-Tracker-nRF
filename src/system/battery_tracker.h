#ifndef SLIMENRF_SYSTEM_BATTERY_TRACKER
#define SLIMENRF_SYSTEM_BATTERY_TRACKER

#include <stdbool.h>
#include <stdint.h>

void sys_update_battery_tracker_voltage(int mV, bool plugged);
/* Power-thread owner only, including its shutdown/reboot paths. */
void sys_update_battery_tracker(int16_t pptt, bool plugged);
/* Track a settled filter window and return the SOC selected for reporting. */
int16_t sys_update_filtered_battery_tracker(int16_t pptt, int16_t unhysteretic_pptt, bool plugged);

bool sys_migrate_battery_curve(void);

int16_t sys_get_calibrated_battery_pptt(int16_t pptt);

int sys_get_battery_mV(void);
int sys_get_valid_battery_mV(void);
int16_t sys_get_valid_battery_pptt(void);
uint64_t sys_get_last_unplugged_time(void);

uint64_t sys_get_battery_runtime_estimate(void);
uint64_t sys_get_battery_runtime_min_estimate(void);
uint64_t sys_get_battery_runtime_max_estimate(void);
uint64_t sys_get_battery_remaining_time_estimate(void);
uint32_t sys_get_battery_cycles(void);

uint8_t sys_get_battery_calibration_coverage(void);
int16_t sys_get_calibrated_battery_range_min_pptt(void);
int16_t sys_get_calibrated_battery_range_max_pptt(void);

int16_t sys_get_last_cycle_min_pptt(void);
int16_t sys_get_last_cycle_max_pptt(void);
uint64_t sys_get_last_cycle_runtime(void);

/* Full settings clear acquires this guard before the storage mutex. */
void sys_battery_full_reset_begin(void);
void sys_battery_full_reset_end(bool cleared);

int sys_reset_battery_tracker(void); /* Negative: incomplete persistence. */
void sys_print_battery_tracker_debug(void);

#endif
