#include "globals.h"
#include "test_mode.h"
#include "sensor/sensor.h"
#include "sensor/calibration/calibration.h"
#if CONFIG_SENSOR_USE_TCAL
#include "sensor/calibration/tcal_mls_lut.h"
#include "sensor/calibration/tcal_runtime.h"
#endif
#include "connection/connection.h"
#include "connection/esb.h"
#include "system/esb_ota.h"
#include "watchdog.h"
#include "wom_timeout.h"
#include <zephyr/sys/atomic.h>

#if CONFIG_SENSOR_TCAL_HEATED
#include "sensor/calibration/tcal_heated.h"
#endif

#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/sys/reboot.h>
#include <zephyr/sys/poweroff.h>
#include <zephyr/fatal.h>
#include <zephyr/logging/log_ctrl.h>
#include <zephyr/drivers/flash.h>
#include <zephyr/storage/flash_map.h>
#include <zephyr/kvss/nvs.h>
#if defined(CONFIG_BOOTLOADER_MCUBOOT)
#include <zephyr/retention/bootmode.h>
#endif
#include <hal/nrf_gpio.h>
#include <hal/nrf_power.h>
#include <errno.h>

#include "system.h"
#include "battery_tracker.h"
#include "build_defines.h"
#include "connection/tracker_events.h"

static struct nvs_fs fs;
static K_MUTEX_DEFINE(sys_storage_lock);

#define NVS_PARTITION storage_partition
#define NVS_PARTITION_DEVICE PARTITION_DEVICE(NVS_PARTITION)
#define NVS_PARTITION_OFFSET PARTITION_OFFSET(NVS_PARTITION)
#define NVS_PARTITION_SIZE PARTITION_SIZE(NVS_PARTITION)

LOG_MODULE_REGISTER(system, LOG_LEVEL_INF);

/* Architecture hook used by the NCS fatal handler as well. */
extern void sys_arch_reboot(int type);

/* Preserve the last fatal without flash writes in the exception path. */
static __noinit struct {
	uint32_t magic, reason, pc, check;
} fatal_record;
#define FATAL_RECORD_MAGIC 0x46544c36U

void sys_print_last_fatal(void)
{
	if (fatal_record.magic == FATAL_RECORD_MAGIC &&
	    fatal_record.check == (FATAL_RECORD_MAGIC ^ fatal_record.reason ^ fatal_record.pc)) {
		printk("Last fatal: reason=%u pc=0x%08x\n", fatal_record.reason, fatal_record.pc);
	} else {
		printk("Last fatal: no valid retained record\n");
	}
}

void k_sys_fatal_error_handler(unsigned int reason, const struct arch_esf *esf)
{
	fatal_record.magic = 0;
	fatal_record.reason = reason;
	fatal_record.pc = esf ? esf->basic.pc : 0;
	fatal_record.check = FATAL_RECORD_MAGIC ^ fatal_record.reason ^ fatal_record.pc;
	__DMB();
	fatal_record.magic = FATAL_RECORD_MAGIC;
	__DSB();
#if ADAFRUIT_FAULT_RECOVERY
	NRF_POWER->GPREGRET = sys_bootloader_supports_recovery() ?
		ADAFRUIT_FATAL_RECOVERY : ADAFRUIT_DFU_MAGIC_UF2_RESET;
	__DSB();
#else
	LOG_PANIC();
#endif
	sys_arch_reboot(0);
	CODE_UNREACHABLE;
}

/* Sole owner of RESETREAS: preserve every cause before clearing the W1C
 * register. All APPLICATION init and main consumers use this boot snapshot,
 * independently of whether task watchdog support is enabled. */
static uint32_t boot_reset_reason;
#if ADAFRUIT_FAULT_RECOVERY
static uint32_t bootloader_version;
static bool bootloader_supports_recovery;
#endif

bool sys_bootloader_supports_recovery(void)
{
#if ADAFRUIT_FAULT_RECOVERY
	return bootloader_supports_recovery;
#else
	return false;
#endif
}

static int sys_reset_reason_init(void)
{
#if ADAFRUIT_FAULT_RECOVERY
	/* Older UF2 loaders publish CC[0] without the recovery token in CC[1]. */
	bootloader_version = NRF_TIMER2->CC[0];
	bootloader_supports_recovery = NRF_TIMER2->CC[1] == ADAFRUIT_RECOVERY_CAPABILITY;
	NRF_TIMER2->CC[1] = 0;
#endif
#ifdef NRF_RESET
	boot_reset_reason = NRF_RESET->RESETREAS;
	NRF_RESET->RESETREAS = boot_reset_reason;
#else
	boot_reset_reason = NRF_POWER->RESETREAS;
	NRF_POWER->RESETREAS = boot_reset_reason;
#if ADAFRUIT_FAULT_RECOVERY
	uint32_t recovery = NRF_POWER->GPREGRET;
	if (sys_bootloader_supports_recovery() &&
	    (recovery == ADAFRUIT_WDT_RETRY_1 || recovery == ADAFRUIT_WDT_RETRY_2)) {
		boot_reset_reason |= POWER_RESETREAS_DOG_Msk;
	}
#endif
#endif
	return 0;
}

SYS_INIT(sys_reset_reason_init, PRE_KERNEL_1, 0);

uint32_t sys_get_reset_reason(void)
{
	return boot_reset_reason;
}

/* Only hardware SYSTEMOFF evidence classifies WAKE; retained sleep intent and
 * fast-wake hints cannot establish that the physical transition succeeded. */
static bool sys_boot_woke_from_off(void)
{
	uint32_t reason = sys_get_reset_reason();
#ifdef NRF_RESET
#ifdef RESET_RESETREAS_OFF_Msk
	return (reason & RESET_RESETREAS_OFF_Msk) != 0;
#else
	return false;
#endif
#else
	return (reason & POWER_RESETREAS_OFF_Msk) != 0;
#endif
}

static int sys_boot_event_init(void)
{
	tracker_events_schedule_boot(sys_boot_woke_from_off(), watchdog_caused_reset());
	return 0;
}

/* Before main's potentially five-second button hold, with kernel services
 * available. The reset snapshot is already immutable at PRE_KERNEL_1. */
SYS_INIT(sys_boot_event_init, APPLICATION, 0);

#if DT_NODE_HAS_PROP(DT_ALIAS(sw0), gpios) // Alternate button if available to use as "reset key"
#define BUTTON_EXISTS true
#else
#pragma message "Button GPIO does not exist"
#endif
#if CONFIG_SENSOR_TCAL_HEATED && DT_NODE_HAS_PROP(DT_ALIAS(heater_button), gpios)
#define HEATED_BUTTON_EXISTS 1
#endif
#if BUTTON_EXISTS || HEATED_BUTTON_EXISTS
static K_SEM_DEFINE(button_wake_sem, 0, 1);
static void button_thread(void);
K_THREAD_DEFINE(
	button_thread_id,
	768,
	button_thread,
	NULL,
	NULL,
	NULL,
	BUTTON_THREAD_PRIORITY,
	0,
	0
);
#endif

#define ZEPHYR_USER_NODE DT_PATH(zephyr_user)
#define CLKOUT_NODE DT_NODELABEL(pwmclock)

#if DT_NODE_HAS_PROP(ZEPHYR_USER_NODE, dock_gpios)
#define DOCK_EXISTS true
static const struct gpio_dt_spec dock = GPIO_DT_SPEC_GET(ZEPHYR_USER_NODE, dock_gpios);
#else
#pragma message "Dock sense GPIO does not exist"
#endif
#if DT_NODE_HAS_PROP(ZEPHYR_USER_NODE, chg_gpios)
#define CHG_EXISTS true
static const struct gpio_dt_spec chg = GPIO_DT_SPEC_GET(ZEPHYR_USER_NODE, chg_gpios);
#else
#pragma message "Charge sense GPIO does not exist"
#endif
#if DT_NODE_HAS_PROP(ZEPHYR_USER_NODE, stby_gpios)
#define STBY_EXISTS true
static const struct gpio_dt_spec stby = GPIO_DT_SPEC_GET(ZEPHYR_USER_NODE, stby_gpios);
#else
#pragma message "Standby sense GPIO does not exist"
#endif
#if DT_NODE_HAS_PROP(ZEPHYR_USER_NODE, charger_full_on_plug) && \
	DT_NODE_HAS_PROP(ZEPHYR_USER_NODE, plug_gpios)
#define CHARGER_FULL_ON_PLUG true
static const struct gpio_dt_spec charger_plug = GPIO_DT_SPEC_GET(ZEPHYR_USER_NODE, plug_gpios);
static int charger_plug_error = -ENODEV;
#endif

#if DT_NODE_HAS_PROP(ZEPHYR_USER_NODE, stat_gpios)
#define CHARGER_STAT_EXISTS true
#if CHG_EXISTS || STBY_EXISTS || DT_NODE_HAS_PROP(ZEPHYR_USER_NODE, charger_full_on_plug) || \
	DT_NODE_HAS_STATUS(DT_NODELABEL(pmic_charger), okay)
#error "Tri-state STAT cannot be combined with CHG/STBY, full-on-plug or PMIC charger status"
#endif
BUILD_ASSERT(DT_GPIO_FLAGS(ZEPHYR_USER_NODE, stat_gpios) == GPIO_ACTIVE_HIGH,
	"Tri-state STAT requires raw active-high levels without devicetree pull/drive flags");
static const struct gpio_dt_spec charger_stat =
	GPIO_DT_SPEC_GET(ZEPHYR_USER_NODE, stat_gpios);
static K_MUTEX_DEFINE(charger_stat_lock);
static bool charger_stat_sense_armed;
static nrf_gpio_pin_sense_t charger_stat_wake_sense = NRF_GPIO_PIN_NOSENSE;

static int charger_stat_verify_input(gpio_flags_t pull)
{
	uint32_t pin = NRF_DT_GPIOS_TO_PSEL(ZEPHYR_USER_NODE, stat_gpios);
	nrf_gpio_pin_pull_t expected = pull == GPIO_PULL_DOWN ?
		NRF_GPIO_PIN_PULLDOWN : NRF_GPIO_PIN_PULLUP;
	return nrf_gpio_pin_dir_get(pin) == NRF_GPIO_PIN_DIR_INPUT &&
		nrf_gpio_pin_input_get(pin) == NRF_GPIO_PIN_INPUT_CONNECT &&
		nrf_gpio_pin_pull_get(pin) == expected ? 0 : -EIO;
}

static int charger_stat_configure_input(gpio_flags_t pull)
{
	int err = gpio_pin_configure(charger_stat.port, charger_stat.pin, GPIO_INPUT | pull);
	return err ? err : charger_stat_verify_input(pull);
}

static int charger_stat_read(gpio_flags_t pull)
{
	int err = gpio_pin_configure(charger_stat.port, charger_stat.pin, GPIO_INPUT | pull);
	if (err) return err;
	k_busy_wait(100);
	err = charger_stat_verify_input(pull);
	return err ? err : gpio_pin_get_raw(charger_stat.port, charger_stat.pin);
}

static void charger_stat_disable_sense(void)
{
	uint32_t pin = NRF_DT_GPIOS_TO_PSEL(ZEPHYR_USER_NODE, stat_gpios);
	unsigned int key = irq_lock();
	nrf_gpio_cfg_sense_set(pin, NRF_GPIO_PIN_NOSENSE);
#if defined(NRF_GPIO_LATCH_PRESENT)
	nrf_gpio_pin_latch_clear(pin);
#endif
	irq_unlock(key);
}

/* Caller holds charger_stat_lock. A low against pull-up establishes charging;
 * otherwise a high against pull-down establishes full. High/low may be high-Z
 * or a transition and establishes neither. Changes after the last read and
 * board RC settling still need electrical qualification; 100 us is not a
 * guaranteed settling specification. */
static int charger_stat_snapshot_locked(bool *charging, bool *charged)
{
	if (!gpio_is_ready_dt(&charger_stat)) return -ENODEV;
	charger_stat_disable_sense();
	int level = charger_stat_read(GPIO_PULL_UP);
	if (level == 0) {
		*charging = true;
		*charged = false;
		return 0; /* The verified input already has its safe idle pull-up. */
	}
	if (level > 0) level = charger_stat_read(GPIO_PULL_DOWN);
	/* Attempt restoration even after a failed configuration/read. Do not
	 * publish a snapshot when restoring the safe idle input bias failed. */
	int restore_err = charger_stat_configure_input(GPIO_PULL_UP);
	if (restore_err) return restore_err;
	if (level < 0) return level;
	*charging = false;
	*charged = level > 0;
	return 0;
}
#endif

#if DT_NODE_HAS_PROP(ZEPHYR_USER_NODE, clk_gpios)
#define CLK_EN_EXISTS true
static const struct gpio_dt_spec clk_en = GPIO_DT_SPEC_GET(ZEPHYR_USER_NODE, clk_gpios);
static const struct pwm_dt_spec clk_out = {0};
#elif DT_NODE_HAS_PROP(CLKOUT_NODE, pwms)
#define CLK_OUT_EXISTS true
static const struct pwm_dt_spec clk_out = PWM_DT_SPEC_GET(CLKOUT_NODE);
#else
#pragma message "Clock enable GPIO or clock PWM out does not exist"
static const struct pwm_dt_spec clk_out = {0};
#endif

#define NRF5_BOOTLOADER (CONFIG_BOARD_HAS_NRF5_BOOTLOADER && !CONFIG_BOOTLOADER_MCUBOOT)

#if NRF5_BOOTLOADER
static const struct device *gpio_dev = DEVICE_DT_GET(DT_NODELABEL(gpio0));
#endif

void sys_get_bootloader_info(uint8_t info[4])
{
#if ADAFRUIT_FAULT_RECOVERY
	if (bootloader_version != 0 && bootloader_version <= 0xffffffu) {
		info[0] = 0xb1;
		info[1] = bootloader_version >> 16;
		info[2] = bootloader_version >> 8;
		info[3] = bootloader_version;
		return;
	}
#endif
	memset(info, 0, 4);
}

void sys_print_bootloader(void)
{
#if CONFIG_BOOTLOADER_MCUBOOT
	printk("Bootloader: MCUboot\n");
#elif ADAFRUIT_FAULT_RECOVERY
	uint8_t info[4];
	sys_get_bootloader_info(info);
	if (info[0]) {
		printk("Bootloader: UF2 Bootloader %u.%u.%u\n", info[1], info[2], info[3]);
	} else {
		printk("Bootloader: UF2 Bootloader (version unknown)\n");
	}
#elif NRF5_BOOTLOADER
	printk("Bootloader: NRF5 Bootloader\n");
#else
	printk("Bootloader: None\n");
#endif
}

void configure_sense_pins(void)
{
	// Configure dock sense
	bool docked = dock_read();
#if DOCK_EXISTS
	if (docked) {
		nrf_gpio_cfg_input(NRF_DT_GPIOS_TO_PSEL(ZEPHYR_USER_NODE, dock_gpios), NRF_GPIO_PIN_NOPULL); // Still works
		nrf_gpio_cfg_sense_set(NRF_DT_GPIOS_TO_PSEL(ZEPHYR_USER_NODE, dock_gpios), NRF_GPIO_PIN_SENSE_HIGH);
	} else {
		nrf_gpio_cfg_input(NRF_DT_GPIOS_TO_PSEL(ZEPHYR_USER_NODE, dock_gpios), NRF_GPIO_PIN_PULLUP); // Still works
		nrf_gpio_cfg_sense_set(NRF_DT_GPIOS_TO_PSEL(ZEPHYR_USER_NODE, dock_gpios), NRF_GPIO_PIN_SENSE_LOW);
	}
	LOG_INF("Configured dock sense");
#endif
	// Configure chgstat sense
	if (!docked) {
		bool ignore_charge_wake = IGNORE_CHARGE_WAKE_ON_VBUS && vbus_read();
		if (ignore_charge_wake) {
			LOG_INF("Skipped charge wake sense while VBUS is present");
		}
#if CHG_EXISTS
		if (!ignore_charge_wake) {
			nrf_gpio_cfg_input(NRF_DT_GPIOS_TO_PSEL(ZEPHYR_USER_NODE, chg_gpios), NRF_GPIO_PIN_PULLUP);
			nrf_gpio_cfg_sense_set(
				NRF_DT_GPIOS_TO_PSEL(ZEPHYR_USER_NODE, chg_gpios),
				chg_read() ? NRF_GPIO_PIN_SENSE_HIGH : NRF_GPIO_PIN_SENSE_LOW
			);
			LOG_INF("Configured chg sense");
		}
#endif
#if STBY_EXISTS
		if (!ignore_charge_wake) {
			nrf_gpio_cfg_input(NRF_DT_GPIOS_TO_PSEL(ZEPHYR_USER_NODE, stby_gpios), NRF_GPIO_PIN_PULLUP);
			nrf_gpio_cfg_sense_set(
				NRF_DT_GPIOS_TO_PSEL(ZEPHYR_USER_NODE, stby_gpios),
				stby_read() ? NRF_GPIO_PIN_SENSE_HIGH : NRF_GPIO_PIN_SENSE_LOW
			);
			LOG_INF("Configured stby sense");
		}
#endif
	}
#if CHARGER_STAT_EXISTS
	k_mutex_lock(&charger_stat_lock, K_FOREVER);
	/* Sleep preparation owns this pin from now until reset. Later status
	 * callers must not probe away the pull or SENSE selected here. */
	charger_stat_wake_sense = NRF_GPIO_PIN_NOSENSE;
	charger_stat_disable_sense();
	if (!docked && !(IGNORE_CHARGE_WAKE_ON_VBUS && vbus_read())) {
		bool charging = false, charged = false;
		int err = charger_stat_snapshot_locked(&charging, &charged);
		if (!err && charged) {
			err = charger_stat_configure_input(GPIO_PULL_DOWN);
			if (err) {
				/* A failed wake-bias change may have partially applied. */
				int restore_err = charger_stat_configure_input(GPIO_PULL_UP);
				if (restore_err) err = restore_err;
			}
		}
		if (!err) {
			charger_stat_wake_sense = charging ?
				NRF_GPIO_PIN_SENSE_HIGH : NRF_GPIO_PIN_SENSE_LOW;
			nrf_gpio_cfg_sense_set(
				NRF_DT_GPIOS_TO_PSEL(ZEPHYR_USER_NODE, stat_gpios), charger_stat_wake_sense);
			LOG_INF("Configured tri-state STAT wake sense");
		} else {
			LOG_WRN("Tri-state STAT wake sense unavailable: %d", err);
		}
	}
	charger_stat_sense_armed = true;
	k_mutex_unlock(&charger_stat_lock);
#endif
	// Configure sw0 sense
#if BUTTON_EXISTS // Alternate button if available to use as "reset key"
	nrf_gpio_cfg_input(NRF_DT_GPIOS_TO_PSEL(DT_ALIAS(sw0), gpios), NRF_GPIO_PIN_PULLUP);
	nrf_gpio_cfg_sense_set(NRF_DT_GPIOS_TO_PSEL(DT_ALIAS(sw0), gpios), NRF_GPIO_PIN_SENSE_LOW);
	LOG_INF("Configured sw0 sense");
#endif
}

#if DT_NODE_HAS_PROP(ZEPHYR_USER_NODE, external_3v3_en_gpios)
BUILD_ASSERT(DT_GPIO_FLAGS(ZEPHYR_USER_NODE, external_3v3_en_gpios) == GPIO_ACTIVE_HIGH,
	"External 3V3 enable requires active-high polarity without pull/drive flags");
#endif

void sys_enter_poweroff(void)
{
	/* No ISR may rewrite the saved STAT SENSE between re-arming and SYSTEMOFF. */
	(void)irq_lock();
#if CHARGER_STAT_EXISTS
	if (charger_stat_sense_armed) {
		uint32_t pin = NRF_DT_GPIOS_TO_PSEL(ZEPHYR_USER_NODE, stat_gpios);
		nrf_gpio_cfg_sense_set(pin, NRF_GPIO_PIN_NOSENSE);
#if defined(NRF_GPIO_LATCH_PRESENT)
		nrf_gpio_pin_latch_clear(pin);
#endif
		nrf_gpio_cfg_sense_set(pin, charger_stat_wake_sense);
	}
#endif
#if DT_NODE_HAS_PROP(ZEPHYR_USER_NODE, external_3v3_en_gpios)
	/* LED output is already quiesced. Keep the independent WOM sensor rail untouched. */
	const nrf_gpio_pin_pull_t pull = NRF_GPIO_PIN_PULLDOWN;
	nrf_gpio_reconfigure(NRF_DT_GPIOS_TO_PSEL(ZEPHYR_USER_NODE, external_3v3_en_gpios),
		NULL, NULL, &pull, NULL, NULL);
#endif
	sys_poweroff();
}

static bool nvs_init = false;

static inline bool sys_nvs_init(void)
{
	if (nvs_init) {
		return true;
	}
	struct flash_pages_info info;
	fs.flash_device = NVS_PARTITION_DEVICE;
	fs.offset = NVS_PARTITION_OFFSET; // starting at NVS_PARTITION_OFFSET
	if (flash_get_page_info_by_offs(fs.flash_device, fs.offset, &info)) {
		LOG_ERR("Failed to get page info");
		return false;
	}
	fs.sector_size = info.size; // sector_size equal to the pagesize
	fs.sector_count = 6U;       // 6 sectors
	int err = nvs_mount(&fs);
	if (err) {
		LOG_ERR("Failed to mount NVS, error: %d", err);
		return false;
	}
	nvs_init = true;
	return true;
}

#if CONFIG_USE_ACTIVE_TIMEOUT
#define WOM_TIMEOUT_DEFAULT_MS CONFIG_ACTIVE_TIMEOUT_DELAY
#else
#define WOM_TIMEOUT_DEFAULT_MS 0
#endif
static atomic_t wom_timeout_delay_ms = ATOMIC_INIT(WOM_TIMEOUT_DEFAULT_MS);

int64_t wom_timeout_get_delay_ms(void)
{
	return atomic_get(&wom_timeout_delay_ms);
}

uint16_t wom_timeout_get_minutes(void)
{
#if CONFIG_USE_ACTIVE_TIMEOUT && CONFIG_SLEEP_ON_ACTIVE_TIMEOUT && CONFIG_USE_IMU_WAKE_UP
	/* A legacy custom millisecond default need not be representable by the
	 * minute-only protocol. Never round it into a different reported value. */
	int64_t delay = wom_timeout_get_delay_ms();
	if (delay % 60000 != 0 || delay < INT64_C(60000) ||
	    delay > (int64_t)WOM_TIMEOUT_MAX_MINUTES * 60000) {
		return 0;
	}
	return (uint16_t)(delay / 60000);
#else
	return 0;
#endif
}

static void wom_timeout_load(void)
{
	k_mutex_lock(&sys_storage_lock, K_FOREVER);
	uint16_t minutes = 0;
	int err = sys_nvs_init()
		? nvs_read(&fs, WOM_TIMEOUT_MINUTES_ID, &minutes, sizeof(minutes)) : -EIO;
	int32_t delay = WOM_TIMEOUT_DEFAULT_MS;
#if CONFIG_USE_ACTIVE_TIMEOUT && CONFIG_SLEEP_ON_ACTIVE_TIMEOUT && CONFIG_USE_IMU_WAKE_UP
	if (err == (int)sizeof(minutes) && minutes >= WOM_TIMEOUT_MIN_MINUTES &&
	    minutes <= WOM_TIMEOUT_MAX_MINUTES) {
		delay = (int32_t)((int64_t)minutes * 60000);
	}
#else
	ARG_UNUSED(err);
#endif
	atomic_set(&wom_timeout_delay_ms, delay);
	k_mutex_unlock(&sys_storage_lock);
}

int wom_timeout_set_minutes(uint16_t minutes)
{
	if (minutes > WOM_TIMEOUT_MAX_MINUTES) {
		return -EINVAL;
	}
#if CONFIG_USE_ACTIVE_TIMEOUT && CONFIG_SLEEP_ON_ACTIVE_TIMEOUT && CONFIG_USE_IMU_WAKE_UP
	int err = sys_wom_timeout_change_begin();
	if (err) {
		return err;
	}
	k_mutex_lock(&sys_storage_lock, K_FOREVER);
	int32_t delay = minutes ? (int32_t)((int64_t)minutes * 60000) : WOM_TIMEOUT_DEFAULT_MS;
	if (!sys_nvs_init()) {
		err = -EIO;
	} else if (minutes) {
		err = nvs_write(&fs, WOM_TIMEOUT_MINUTES_ID, &minutes, sizeof(minutes));
	} else {
		err = nvs_delete(&fs, WOM_TIMEOUT_MINUTES_ID);
	}
	bool changed = false;
	if (err == 0 || (minutes && err == (int)sizeof(minutes))) {
		changed = atomic_get(&wom_timeout_delay_ms) != delay;
		atomic_set(&wom_timeout_delay_ms, delay);
		err = 0;
	} else if (err > 0) {
		err = -EIO;
	}
	k_mutex_unlock(&sys_storage_lock);
	sys_wom_timeout_change_end(changed);
	return err;
#else
	return -ENOTSUP;
#endif
}

static bool ram_retention_valid = false;

static int sys_retained_init(void)
{
	/* Dedicated atomic runtime state: reload on both cold boot and WOM wake,
	 * independently of retained-layout validation. */
	wom_timeout_load();
#ifdef NRF_RESET
	bool reset_pin_reset = sys_get_reset_reason() & RESET_RESETREAS_RESETPIN_Msk;
#else
	bool reset_pin_reset = sys_get_reset_reason() & POWER_RESETREAS_RESETPIN_Msk;
#endif
	// on most nrf, reset by pin reset will clear retained
	if (!reset_pin_reset) { // if reset reason is not by pin reset, system automatically trusts retained state
		ram_retention_valid = true;
	}
	// All contents of NVS was stored in RAM to not need initializing NVS often
	if (!retained_validate()) // Check ram retention
	{
		LOG_WRN("Invalidated RAM");
		if (!sys_nvs_init()) {
			LOG_ERR("NVS init failed during retained init, cannot restore data from flash");
			// Don't try to read from NVS if it failed to init
			// The data will be zero/uninitialized but we can't recover it
			retained_update();
			return 0;
		}
		// read from nvs to retained
		sys_read(PAIRED_ID, &retained->paired_addr, sizeof(retained->paired_addr));
		sys_read(MAIN_GYRO_BIAS_ID, &retained->gyroBias, sizeof(retained->gyroBias));
		sys_read(MAIN_MAG_BIAS_ID, &retained->magBAinv, sizeof(retained->magBAinv));
		sys_read(MAIN_ACC_6_BIAS_ID, &retained->accBAinv, sizeof(retained->accBAinv));
		sys_read(BATT_STATS_CURVE_ID, &retained->battery_pptt_curve, sizeof(retained->battery_pptt_curve));
		sys_migrate_battery_curve();
		sys_read(MAIN_GYRO_SENS_ID, &retained->gyroSensScale, sizeof(retained->gyroSensScale));
		/* sensor_calibration_read() validates each loaded/retained gain through
		 * the same admission contract as manual and automatic calibration. */
#if CONFIG_SENSOR_USE_TCAL
		sys_read(MAIN_GYRO_TEMP_ID, &retained->gyroTemp, sizeof(retained->gyroTemp));
		sys_read(MAIN_GYRO_TCAL_POINTS_ID, &retained->tempCalPoints, sizeof(retained->tempCalPoints));
		sys_read(MAIN_GYRO_TCAL_STATE_ID, &retained->tempCalState, sizeof(retained->tempCalState));
		/*
		 * TCAL_ENABLED_ID:
		 * - Present: honor stored flag
		 * - ENOENT: default on (apply still ZRO-fallback until enough points)
		 * Blind sys_read would zero → look explicitly disabled.
		 */
		{
			bool tcal_en = true;
			int tcal_en_err = nvs_read(&fs, TCAL_ENABLED_ID, &tcal_en, sizeof(tcal_en));
			if (tcal_en_err >= 0) {
				retained->tcal_enabled = tcal_en;
			} else {
				retained->tcal_enabled = true;
			}
		}
#endif
		sys_read(RF_CHANNEL_ID, &retained->rf_channel, sizeof(retained->rf_channel));
		sys_read(MAG_ENABLED_ID, &retained->mag_enabled, sizeof(retained->mag_enabled));
		sys_read(
			MAG_ONLINE_CALIBRATION_ID,
			&retained->mag_online_calibration_mode,
			sizeof(retained->mag_online_calibration_mode)
		);
#if CONFIG_SENSOR_USE_MAGNETOMETER
		if (retained->mag_online_calibration_mode > MAG_ONLINE_CALIBRATION_DISABLED) {
			retained->mag_online_calibration_mode = MAG_ONLINE_CALIBRATION_DEFAULT;
		}
#endif
		retained_update();
	} else {
		LOG_INF("Validated RAM");
		ram_retention_valid = true;
		// Still need to init NVS for later sys_read/sys_write calls (e.g., battery_tracker)
		sys_nvs_init();
		sys_migrate_battery_curve();
	}
	return 0;
}

/* retained_init (APPLICATION 89) captures the accounting start tick. */
SYS_INIT(sys_retained_init, APPLICATION, 90);

/* Once flash fails, keep this boot's counter in RAM; never reread stale NVS
 * over a newer RAM write. This flag deliberately is not retained. */
static bool reboot_counter_ram_only;

// read from retained
uint8_t reboot_counter_read(void)
{
	k_mutex_lock(&sys_storage_lock, K_FOREVER);
	if (!ram_retention_valid && !reboot_counter_ram_only) {
		uint8_t stored_counter;
		int err = sys_nvs_init()
			? nvs_read(&fs, RBT_CNT_ID, &stored_counter, sizeof(stored_counter)) : -EIO;
		if (err == (int)sizeof(stored_counter)) {
			retained->reboot_counter = stored_counter;
		} else if (err == -ENOENT) {
			retained->reboot_counter = 0;
		} else {
			LOG_ERR("Reboot counter read failed: %d; using RAM", err);
			reboot_counter_ram_only = true;
		}
		retained_update();
	}
	uint8_t reboot_counter = retained->reboot_counter;
	k_mutex_unlock(&sys_storage_lock);
	return reboot_counter;
}

// write to retained
void reboot_counter_write(uint8_t reboot_counter)
{
	k_mutex_lock(&sys_storage_lock, K_FOREVER);
	retained->reboot_counter = reboot_counter;
	if (!ram_retention_valid && !reboot_counter_ram_only) {
		int err = sys_nvs_init()
			? nvs_write(&fs, RBT_CNT_ID, &reboot_counter, sizeof(reboot_counter)) : -EIO;
		/* NVS returns zero for an unchanged value. */
		if (err != 0 && err != (int)sizeof(reboot_counter)) {
			LOG_ERR("Reboot counter write failed: %d; using RAM", err);
			reboot_counter_ram_only = true;
		}
	}
	retained_update();
	k_mutex_unlock(&sys_storage_lock);
}

/* Deferred NVS slots for warm-durable IDs (coalesced until sys_flush_warm). */
#define WARM_DIRTY_MAX 8
struct warm_dirty_slot {
	uint16_t id;
	void *ptr;
	size_t len;
#if CONFIG_SENSOR_USE_TCAL
	uint32_t feedback_identity;
#endif
};
static struct warm_dirty_slot warm_dirty[WARM_DIRTY_MAX];
static uint8_t warm_dirty_count;

static int sys_flush_warm_locked(void);
#if CONFIG_SENSOR_USE_TCAL
static uint32_t warm_tcal_armed;
static unsigned int warm_transaction_depth;
struct warm_tcal_receipt { uint32_t identity; uint8_t written; int result; };
static struct warm_tcal_receipt warm_tcal_receipts[WARM_DIRTY_MAX];
static uint8_t warm_tcal_receipt_count;

static uint8_t warm_tcal_id_mask(uint16_t id)
{
	switch (id) {
	case MAIN_GYRO_TCAL_POINTS_ID: return 1;
	case MAIN_GYRO_TCAL_STATE_ID: return 2;
	case MAIN_GYRO_TEMP_ID: return 4;
	default: return 0;
	}
}

void sys_warm_feedback_arm(uint32_t identity)
{
	/* Called by the owner inside its existing warm transaction. */
	warm_tcal_armed = identity;
}

static void warm_tcal_receipt_locked(const struct warm_dirty_slot *slot, bool written, int result)
{
	if (!slot->feedback_identity) return;
	for (uint8_t i = 0; i < warm_tcal_receipt_count; i++) {
		if (warm_tcal_receipts[i].identity == slot->feedback_identity) {
			if (written) warm_tcal_receipts[i].written |= warm_tcal_id_mask(slot->id);
			if (result) warm_tcal_receipts[i].result = result;
			return;
		}
	}
	if (warm_tcal_receipt_count < WARM_DIRTY_MAX) {
		warm_tcal_receipts[warm_tcal_receipt_count++] = (struct warm_tcal_receipt){
			.identity = slot->feedback_identity,
			.written = written ? warm_tcal_id_mask(slot->id) : 0,
			.result = result,
		};
	}
}

static void warm_tcal_dispatch(void)
{
	/* Take one immutable receipt at a time; callbacks never own storage lock. */
	for (uint8_t i = 0; i < WARM_DIRTY_MAX; i++) {
		k_mutex_lock(&sys_storage_lock, K_FOREVER);
		if (!warm_tcal_receipt_count || warm_transaction_depth) {
			k_mutex_unlock(&sys_storage_lock);
			break;
		}
		struct warm_tcal_receipt receipt = warm_tcal_receipts[--warm_tcal_receipt_count];
		k_mutex_unlock(&sys_storage_lock);
		sensor_tcal_feedback_persisted(receipt.identity, receipt.written, receipt.result);
	}
}
#endif

static void warm_dirty_clear_id_locked(uint16_t id)
{
	for (uint8_t i = 0; i < warm_dirty_count;) {
		if (warm_dirty[i].id != id) {
			i++;
			continue;
		}
#if CONFIG_SENSOR_USE_TCAL
		warm_tcal_receipt_locked(&warm_dirty[i], false, -ECANCELED);
#endif
		warm_dirty_count--;
		/* An eager write must not move points ahead of their legacy invalidation. */
		memmove(&warm_dirty[i], &warm_dirty[i + 1], (warm_dirty_count - i) * sizeof(warm_dirty[0]));
	}
}

static void warm_dirty_mark_locked(uint16_t id, void *ptr, size_t len)
{
	if (!ptr || len == 0) {
		return;
	}
	for (uint8_t i = 0; i < warm_dirty_count; i++) {
		if (warm_dirty[i].id == id) {
#if CONFIG_SENSOR_USE_TCAL
			uint32_t identity = warm_tcal_id_mask(id) ? warm_tcal_armed : 0;
			if (warm_dirty[i].feedback_identity && warm_dirty[i].feedback_identity != identity) {
				warm_tcal_receipt_locked(&warm_dirty[i], false, -ECANCELED);
			}
#endif
			warm_dirty[i].ptr = ptr;
			warm_dirty[i].len = len;
#if CONFIG_SENSOR_USE_TCAL
			warm_dirty[i].feedback_identity = warm_tcal_id_mask(id) ? warm_tcal_armed : 0;
#endif
			return;
		}
	}
	if (warm_dirty_count >= WARM_DIRTY_MAX) {
		LOG_ERR("Warm dirty table full, forcing flush before mark ID %u", id);
		int result = sys_flush_warm_locked();
		(void)result;
		if (warm_dirty_count >= WARM_DIRTY_MAX) {
			LOG_ERR("Warm dirty table still full after flush, dropping ID %u", id);
#if CONFIG_SENSOR_USE_TCAL
			struct warm_dirty_slot dropped = {.id = id, .feedback_identity = warm_tcal_id_mask(id) ? warm_tcal_armed : 0};
			warm_tcal_receipt_locked(&dropped, false, result ? result : -ENOSPC);
#endif
			return;
		}
	}
	warm_dirty[warm_dirty_count++] = (struct warm_dirty_slot){
		.id = id,
		.ptr = ptr,
		.len = len,
#if CONFIG_SENSOR_USE_TCAL
		.feedback_identity = warm_tcal_id_mask(id) ? warm_tcal_armed : 0,
#endif
	};
}

void sys_warm_transaction_begin(void)
{
	k_mutex_lock(&sys_storage_lock, K_FOREVER);
#if CONFIG_SENSOR_USE_TCAL
	warm_transaction_depth++;
#endif
}

bool sys_warm_transaction_try_begin(void)
{
	if (k_mutex_lock(&sys_storage_lock, K_NO_WAIT) != 0) {
		return false;
	}
#if CONFIG_SENSOR_USE_TCAL
	warm_transaction_depth++;
#endif
	return true;
}

void sys_warm_transaction_mark(uint16_t id, void *retained_ptr, size_t len)
{
	warm_dirty_mark_locked(id, retained_ptr, len);
}

#if CONFIG_SENSOR_USE_TCAL
/* Only the nonempty outermost completion pays for the immutable batch.
 * Callbacks can reenter storage after the entire batch is detached. */
static __attribute__((noinline)) void warm_tcal_detach_and_unlock(void)
{
	struct warm_tcal_receipt receipts[WARM_DIRTY_MAX];
	uint8_t count = warm_tcal_receipt_count;
	memcpy(receipts, warm_tcal_receipts, count * sizeof(receipts[0]));
	warm_tcal_receipt_count = 0;
	k_mutex_unlock(&sys_storage_lock);
	while (count) {
		struct warm_tcal_receipt *receipt = &receipts[--count];
		sensor_tcal_feedback_persisted(receipt->identity, receipt->written, receipt->result);
	}
}
#endif

void sys_warm_transaction_end(bool retained_changed)
{
	if (retained_changed) {
		retained_update();
	}
#if CONFIG_SENSOR_USE_TCAL
	if (--warm_transaction_depth == 0) {
		warm_tcal_armed = 0;
		if (warm_tcal_receipt_count) {
			warm_tcal_detach_and_unlock();
			return;
		}
	}
#endif
	k_mutex_unlock(&sys_storage_lock);
}

void sys_write_warm(uint16_t id, void *retained_ptr, const void *data, size_t len)
{
	if (!retained_ptr) {
		LOG_ERR("sys_write_warm: retained_ptr required for ID %u", id);
		return;
	}
	sys_warm_transaction_begin();
	if (data && retained_ptr != data) {
		memcpy(retained_ptr, data, len);
	}
	sys_warm_transaction_mark(id, retained_ptr, len);
	sys_warm_transaction_end(true);
}

static int sys_flush_warm_locked(void)
{
	if (warm_dirty_count == 0) {
		return 0;
	}
	if (!sys_nvs_init()) {
		LOG_ERR("sys_flush_warm: NVS init failed, keeping %u dirty IDs", warm_dirty_count);
#if CONFIG_SENSOR_USE_TCAL
		for (uint8_t i = 0; i < warm_dirty_count; i++) warm_tcal_receipt_locked(&warm_dirty[i], false, -EIO);
#endif
		return -EIO;
	}

	LOG_INF("Flushing %u warm NVS ID(s)", warm_dirty_count);
	for (uint8_t i = 0; i < warm_dirty_count; i++) {
		int err = nvs_write(&fs, warm_dirty[i].id, warm_dirty[i].ptr, warm_dirty[i].len);
		if (err < 0) {
			LOG_ERR("sys_flush_warm: NVS write ID %u failed: %d", warm_dirty[i].id, err);
#if CONFIG_SENSOR_USE_TCAL
			for (uint8_t j = i; j < warm_dirty_count; j++) warm_tcal_receipt_locked(&warm_dirty[j], false, err);
#endif
			/* Keep remaining dirty; drop only successfully written prefix next time. */
			if (i > 0) {
				memmove(&warm_dirty[0], &warm_dirty[i], (warm_dirty_count - i) * sizeof(warm_dirty[0]));
			}
			warm_dirty_count -= i;
			return err;
		}
#if CONFIG_SENSOR_USE_TCAL
		warm_tcal_receipt_locked(&warm_dirty[i], true, 0);
#endif
	}
	warm_dirty_count = 0;
	return 0;
}

int sys_flush_warm(void)
{
	k_mutex_lock(&sys_storage_lock, K_FOREVER);
	int result = sys_flush_warm_locked();
#if CONFIG_SENSOR_USE_TCAL
	bool dispatch = warm_transaction_depth == 0;
#endif
	k_mutex_unlock(&sys_storage_lock);
#if CONFIG_SENSOR_USE_TCAL
	if (dispatch) warm_tcal_dispatch();
#endif
	return result;
}

// write to retained and nvs (cold / eager)
int sys_write(uint16_t id, void *retained_ptr, const void *data, size_t len)
{
	k_mutex_lock(&sys_storage_lock, K_FOREVER);
	if (!sys_nvs_init()) {
		LOG_ERR("sys_write: NVS init failed, cannot write ID %d", id);
		if (retained_ptr) {
			memcpy(retained_ptr, data, len);
			retained_update();
		}
		k_mutex_unlock(&sys_storage_lock);
		return -EIO;
	}
	if (retained_ptr) {
		memcpy(retained_ptr, data, len);
	}
	int err = nvs_write(&fs, id, data, len);
	if (err < 0) {
		LOG_ERR("Failed to write to NVS, error: %d", err);
		/* RAM already updated; seal CRC so soft-reset trusts retained. */
		if (retained_ptr) {
			retained_update();
		}
		k_mutex_unlock(&sys_storage_lock);
		return err;
	}
	/* Eager NVS write supersedes any deferred warm copy of this ID. */
	warm_dirty_clear_id_locked(id);
	if (retained_ptr) {
		retained_update();
	}
	k_mutex_unlock(&sys_storage_lock);
	return 0;
}

void sys_read(uint16_t id, void *data, size_t len)
{
	(void)sys_read_status(id, data, len);
}

int sys_read_status(uint16_t id, void *data, size_t len)
{
	k_mutex_lock(&sys_storage_lock, K_FOREVER);
	memset(data, 0, len);

	if (!sys_nvs_init()) {
		LOG_ERR("sys_read: NVS init failed, cannot read ID %d", id);
		k_mutex_unlock(&sys_storage_lock);
		return -EIO;
	}
	int err = nvs_read(&fs, id, data, len);
	if (err < 0) {
		if (err == -ENOENT) // suppress ENOENT
		{
			LOG_DBG("No entry exists for ID %d, read data set to zero", id);
		} else {
			LOG_ERR("Failed to read from NVS, error: %d", err);
			LOG_WRN("Read data set to zero");
		}
		k_mutex_unlock(&sys_storage_lock);
		return err;
	}
	if ((size_t)err < len) {
		LOG_WRN("Short NVS read for ID %d: got %d bytes, expected %zu", id, err, len);
	}
	k_mutex_unlock(&sys_storage_lock);
	return 0;
}

int sys_clear(void)
{
	sensor_calibration_clear_begin();
	int gate_err = sys_wom_timeout_change_begin();
	if (gate_err) {
		sensor_calibration_clear_end();
		return gate_err;
	}
	sys_battery_full_reset_begin();
	k_mutex_lock(&sys_storage_lock, K_FOREVER);
	int err = sys_nvs_init() ? nvs_clear(&fs) : -EIO;
	if (err < 0) {
		k_mutex_unlock(&sys_storage_lock);
		sys_battery_full_reset_end(false);
		sys_wom_timeout_change_end(false);
		sensor_calibration_clear_end();
		LOG_ERR("NVS reset failed: %d", err);
		led_request_event(LED_OWNER_SYSTEM, led_request_id(), led_event_id(), LED_FAILED);
		return err;
	}
#if CONFIG_SENSOR_USE_MAGNETOMETER
	sensor_calibration_online_mag_cancel_pending();
#endif
#if CONFIG_SENSOR_USE_TCAL
	/* The heated clear barrier already retired its awaited token. Drop only
	 * the cleared epoch's receipts; never let them bind a later calibration. */
	warm_tcal_armed = 0;
	warm_tcal_receipt_count = 0;
#endif
	warm_dirty_count = 0;
#if CONFIG_SENSOR_USE_SENS_CALIBRATION
	sensor_calibration_sensitivity_clear_begin();
#endif
#if CONFIG_SENSOR_USE_TCAL
	sensor_tcal_lock();
#endif
	retained_reset();
#if CONFIG_SENSOR_USE_TCAL
	sensor_tcal_refresh_model();
	sensor_tcal_unlock();
	tcal_accum_request_reset();
#endif
	nvs_init = false;
	atomic_set(&wom_timeout_delay_ms, WOM_TIMEOUT_DEFAULT_MS);

	retained_update();
#if CONFIG_SENSOR_USE_SENS_CALIBRATION
	sensor_calibration_sensitivity_clear_end();
#endif
	k_mutex_unlock(&sys_storage_lock);
	sys_battery_full_reset_end(true);
	sys_wom_timeout_change_end(true);
	sensor_calibration_clear_end();

	LOG_INF("NVS and retained reset");
	led_request_event(LED_OWNER_SYSTEM, led_request_id(), led_event_id(), LED_SUCCESS);
	return 0;
}

void sys_nvs_stats(void)
{
	k_mutex_lock(&sys_storage_lock, K_FOREVER);
	if (!sys_nvs_init()) {
		printk("NVS init failed\n");
		k_mutex_unlock(&sys_storage_lock);
		return;
	}

	printk("Storage partition: %u bytes\n", NVS_PARTITION_SIZE);
	printk("Allocated NVS: %u * %u = %u bytes\n", fs.sector_size, fs.sector_count, fs.sector_size * fs.sector_count);
	printk("NVS free: %d bytes, max item: %d bytes\n", nvs_calc_free_space(&fs), nvs_sector_max_data_size(&fs));
	k_mutex_unlock(&sys_storage_lock);
}

// return 0 if clock applied, -1 if failed (because there is no clk_en or clk_out)
int set_sensor_clock(bool enable, float rate, float *actual_rate)
{
	*actual_rate = 0;
#if CLK_EN_EXISTS
	int ret = gpio_pin_set_dt(&clk_en, enable);
	if (ret) {
		LOG_ERR("CLK_EN GPIO set to %d failed (ret=%d)", enable, ret);
		return ret;
	}
	LOG_INF("CLK_EN GPIO set to %d", enable);
	if (enable) {
		k_msleep(2); // allow external oscillator to stabilize
		*actual_rate = 32768;
	}
	return 0;
#endif
	if (!device_is_ready(clk_out.dev)) {
		if (enable) {
			LOG_WRN("Clock output device not ready");
		}
		return -1;
	}
	int err = enable ? pwm_set_dt(&clk_out, PWM_HZ(rate), PWM_HZ(rate * 2))
	                 : pwm_set_pulse_dt(&clk_out, 0);
	if (err) {
		LOG_ERR("PWM clock output set failed (err=%d)", err);
		return err;
	}
	if (enable) {
		*actual_rate = rate;
	}
	return 0;
}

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
	k_sem_give(&button_wake_sem);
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
		k_sem_give(&button_wake_sem);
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
		k_sem_give(&button_wake_sem);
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
	k_sem_give(&button_wake_sem);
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

#if BUTTON_EXISTS
static int sys_button_reboot(uint32_t generation);
static int sys_button_shutdown(int64_t original_press_time, uint32_t hold_generation);
#endif
#if BUTTON_EXISTS || HEATED_BUTTON_EXISTS
static void button_thread(void)
{
#if BUTTON_EXISTS
	int num_presses = 0;
	int64_t last_press = 0;
	uint32_t group_generation = 0;
#endif

	/* Register button thread with watchdog */
	if (watchdog_register_thread(WDT_CHANNEL_BUTTON, 0) < 0) {
		LOG_ERR("Button watchdog registration failed");
		sys_reboot(SYS_REBOOT_COLD);
		return;
	}

	while (1) {
		int64_t deadline = 0;
		/* Block all button actions during OTA (active or suppressed). */
		bool ota_busy = esb_ota_is_active() || connection_get_ota_suppressed();
#if HEATED_BUTTON_EXISTS
		deadline = heated_button_poll(ota_busy);
#endif
#if BUTTON_EXISTS
		/* Snapshot and consume one completed release atomically. Its physical
		 * duration qualifies a long hold even if release fell between polls. */
		unsigned int input_key = irq_lock();
		int64_t released_duration = last_press_duration;
		int64_t released_started_at = last_press_started_at;
		uint32_t released_generation = last_press_generation;
		if (released_duration > 50) last_press_duration = 0;
		int64_t original_press_time = press_time;
		uint32_t hold_generation = press_generation;
		irq_unlock(input_key);
		bool released_hold = released_duration >= LED_BUTTON_HOLD_MS;
		if (released_duration > 50) {
			if (!get_status(SYS_STATUS_BUTTON_PRESSED)) {
				set_status(SYS_STATUS_BUTTON_PRESSED, true);
			}
			if (released_hold) {
				original_press_time = released_started_at;
				hold_generation = released_generation;
			} else {
				group_generation = released_generation;
				num_presses++;
				LOG_INF("Button pressed %d times", num_presses);
				last_press = k_uptime_get();
			}
		}
		if (hold_generation && !released_hold && k_uptime_get() - original_press_time > 50) {
			/* A previous group's action deadline may expire during this press.
			 * Refresh its sleep veto independently of visual count feedback. */
			if (!get_status(SYS_STATUS_BUTTON_PRESSED)) {
				set_status(SYS_STATUS_BUTTON_PRESSED, true);
			}
		}
		bool qualified_hold = released_hold
			|| (hold_generation && k_uptime_get() - original_press_time >= LED_BUTTON_HOLD_MS && button_read());
		if (qualified_hold) {
			/* The hold owns this gesture. An earlier short release's quiet
			 * deadline must not queue reboot before its qualified shutdown. */
			last_press = 0;
			num_presses = 0;
		}
		if (last_press && k_uptime_get() - last_press > 1000
		    && (num_presses != 1 || !hold_generation)) {
			LOG_INF("Button was pressed %d times", num_presses);
			/* Nonterminal groups retain their exact count train. One click is a
			 * terminal reboot gesture and owns only its manual exit cue. */
			if (num_presses != 1 && !press_generation && !button_read()) {
				enum led_admission feedback = led_button_group(group_generation, (uint32_t)num_presses);
				if (feedback == LED_INVALID) {
					LOG_WRN("Button count feedback exceeds deadline limit: %d", num_presses);
				}
			}
			last_press = 0;
			tracker_event_notice(TRACKER_EVENT_KIND_BUTTON, BUTTON_CLICK_GROUP,
				(uint8_t)(num_presses < 255 ? num_presses : 255));
			tracker_events_notify();
			if (ota_busy) {
				LOG_INF("Button action blocked by OTA");
				led_request_event(LED_OWNER_SYSTEM, led_request_id(), led_event_id(), LED_REJECTED);
			} else if (num_presses == 1) {
				if (test_mode_get()) {
					LOG_INF("Button reboot blocked by test mode");
					led_request_event(LED_OWNER_SYSTEM, led_request_id(), led_event_id(), LED_REJECTED);
				} else {
					sys_button_reboot(group_generation);
				}
			}
#if CONFIG_USER_EXTRA_ACTIONS // TODO: extra actions are default until server can send commands to trackers
			if (!ota_busy) {
				sys_reset_mode(num_presses - 1);
			}
#endif
			num_presses = 0;
		}
		if (qualified_hold)
		{
			if (ota_busy) {
				LOG_INF("Button hold blocked by OTA");
				led_button_hold(hold_generation, false, 0);
				button_press_cancel(original_press_time);
				led_request_event(LED_OWNER_SYSTEM, led_request_id(), led_event_id(), LED_REJECTED);
			} else {
				int err = sys_button_shutdown(original_press_time, hold_generation);
				/* Only this recognized gesture may be consumed. A new ISR input
				 * during the reversible fade remains queued/held after refusal. */
				led_button_hold(hold_generation, false, 0);
				if (err > 0) {
#if CONFIG_USER_EXTRA_ACTIONS
					LOG_INF("Button hold timeout, shutdown canceled");
#else
					esb_user_pair();
#endif
					button_press_cancel(original_press_time);
				} else if (err == 0) { // shutting down or rebooting
					watchdog_pause(WDT_CHANNEL_BUTTON);
					k_thread_abort(button_thread_id);
				} else {
					LOG_WRN("Button shutdown rejected: %d", err);
					button_press_cancel(original_press_time);
				}
			}
		}
		if (!last_press && get_status(SYS_STATUS_BUTTON_PRESSED)) {
			button_status_clear_if_idle();
		}
		input_key = irq_lock();
		int64_t press_deadline = press_generation
			? press_time + (get_status(SYS_STATUS_BUTTON_PRESSED) ? LED_BUTTON_HOLD_MS : 51) : 0;
		irq_unlock(input_key);
		/* A terminal click must not reboot the device during a newer hold. */
		if (last_press && (num_presses != 1 || !press_deadline)
		    && (!deadline || last_press + 1001 < deadline)) {
			deadline = last_press + 1001;
		}
		if (press_deadline && (!deadline || press_deadline < deadline)) {
			deadline = press_deadline;
		}
#endif
		if (deadline) {
			int64_t remaining = deadline - k_uptime_get();
			watchdog_feed(WDT_CHANNEL_BUTTON);
			(void)k_sem_take(&button_wake_sem, K_MSEC(remaining > 0 ? remaining : 20));
		} else {
			/* No gesture is in flight, so the task watchdog need not wake us. */
			watchdog_pause(WDT_CHANNEL_BUTTON);
			(void)k_sem_take(&button_wake_sem, K_FOREVER);
			watchdog_resume(WDT_CHANNEL_BUTTON);
		}
	}
}
#endif

static int sys_gpio_init(void)
{
#if DOCK_EXISTS // configure if exists
	gpio_pin_configure_dt(&dock, GPIO_INPUT);
#endif
#if CHG_EXISTS
	gpio_pin_configure_dt(&chg, GPIO_INPUT);
#endif
#if STBY_EXISTS
	gpio_pin_configure_dt(&stby, GPIO_INPUT);
#endif
#if CHARGER_STAT_EXISTS
	int stat_err = gpio_is_ready_dt(&charger_stat)
		? charger_stat_configure_input(GPIO_PULL_UP)
		: -ENODEV;
	if (stat_err) LOG_ERR("Tri-state STAT input unavailable: %d", stat_err);
#endif
#if CHARGER_FULL_ON_PLUG
	charger_plug_error = gpio_is_ready_dt(&charger_plug)
		? gpio_pin_configure_dt(&charger_plug, GPIO_INPUT) : -ENODEV;
	if (charger_plug_error) {
		LOG_ERR("Charger external-power input unavailable: %d", charger_plug_error);
	}
#endif
#if CLK_EN_EXISTS
	gpio_pin_configure_dt(&clk_en, GPIO_OUTPUT);
#endif
#if DCDC_EN_EXISTS
	gpio_pin_configure_dt(&dcdc_en, GPIO_OUTPUT);
#endif
#if LDO_EN_EXISTS
	gpio_pin_configure_dt(&ldo_en, GPIO_OUTPUT);
#endif
	return 0;
}

SYS_INIT(sys_gpio_init, APPLICATION, CONFIG_APPLICATION_INIT_PRIORITY);

bool dock_read(void)
{
#if DOCK_EXISTS
	return gpio_pin_get_dt(&dock) > 0;
#else
	return false;
#endif
}

bool chg_read(void)
{
#if CHG_EXISTS
	return gpio_pin_get_dt(&chg) > 0;
#else
	return false;
#endif
}

bool stby_read(void)
{
#if STBY_EXISTS
	return gpio_pin_get_dt(&stby) > 0;
#else
	return false;
#endif
}

/* Button-owned reversible budget. No mailbox ownership is reserved here.
 * Losing UI eligibility aborts this delayed action; the final read is not an
 * atomic reservation, and the ordinary mailbox remains the admission owner. */
static int sys_manual_exit_request(bool reboot, uint32_t request, uint32_t hold_generation)
{
	struct led_token exit = {0};
	bool eligible = sys_exit_feedback_allowed(reboot);
	if (eligible && led_output_enabled()) {
		exit = led_begin(LED_OWNER_SYSTEM, request);
		enum led_admission admitted = hold_generation
			? led_button_exit(exit, 1, hold_generation) : led_state(exit, 1, LED_MANUAL_EXIT);
		if (admitted == LED_ADMITTED) {
			int64_t start = k_uptime_get();
			while (k_uptime_get() - start < LED_MANUAL_EXIT_MS) {
				if (!sys_exit_feedback_allowed(reboot)) {
					eligible = false;
					led_state(exit, 2, LED_NONE);
					break;
				}
				k_msleep(20);
			}
		}
	}
	/* Invisible/refused exits still release only the originating feedback. */
	if (hold_generation) led_button_hold(hold_generation, false, 0);
	int err = eligible && sys_exit_feedback_allowed(reboot)
		? (reboot ? sys_request_system_reboot() : sys_request_system_off()) : -EBUSY;
	if (err) {
		if (exit.session) led_result(exit, led_event_id(), LED_FAILED);
		else led_request_event(LED_OWNER_SYSTEM, request, led_event_id(), LED_REJECTED);
	}
	return err;
}

#if BUTTON_EXISTS
static int sys_button_reboot(uint32_t generation)
{
	return sys_manual_exit_request(true, led_request_id(), generation);
}
#endif

static int sys_button_shutdown(int64_t original_press_time, uint32_t hold_generation)
{
	int64_t start_time = k_uptime_get();
	uint32_t request = led_request_id();
	bool feedback_allowed = sys_exit_feedback_allowed(!USER_SHUTDOWN_ENABLED);
	if (!feedback_allowed && hold_generation) led_button_hold(hold_generation, false, 0);
#if USER_SHUTDOWN_ENABLED
	LOG_INF("User shutdown requested");
	reboot_counter_write(0);
#endif
	/* Keep the independent hold prompt while the gesture is reversible.
	 * A fade begins on release, not >1s recognition, so it cannot finish before
	 * the user lets go. The existing four-second hold-cancel deadline remains. */
	while (button_read()) {
#if BUTTON_EXISTS
		unsigned int key = irq_lock();
		bool original_still_pressed = press_generation
			? press_generation == hold_generation && press_time == original_press_time
			: !hold_generation && original_press_time == 0; /* Public boot-held path has no ISR identity. */
		irq_unlock(key);
		if (!original_still_pressed) break;
#endif
		if (k_uptime_get() - start_time > 4000) {
			if (hold_generation) led_button_hold(hold_generation, false, 0);
			led_request_event(LED_OWNER_SYSTEM, request, led_event_id(), LED_CANCELLED);
			return 1;
		}
		if (feedback_allowed && !sys_exit_feedback_allowed(!USER_SHUTDOWN_ENABLED)) {
			feedback_allowed = false;
			if (hold_generation) led_button_hold(hold_generation, false, 0);
		}
		k_msleep(1);
	}
#if BUTTON_EXISTS
	/* Consume the original release before waiting for the fade. Its identity
	 * comparison and clear are one ISR-atomic operation, with no LED calls. */
	button_release_consume(original_press_time);
#else
	(void)original_press_time;
#endif
	return sys_manual_exit_request(!USER_SHUTDOWN_ENABLED, request, hold_generation);
}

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
	return sys_button_shutdown(original_press_time, hold_generation);
}

int sys_command_shutdown_request(uint32_t request, uint32_t accepted_event, uint32_t terminal_event)
{
	LOG_INF("Command shutdown requested");
	reboot_counter_write(0);
	bool reversible = sys_exit_feedback_allowed(false);
	struct led_token exit = {0};
	if (reversible) {
		exit = led_begin(LED_OWNER_SYSTEM, request);
		led_state(exit, 1, LED_EXIT_PENDING);
	}
	k_msleep(1500);
	int err = sys_request_system_off();
	if (err && reversible) {
		led_result(exit, terminal_event, LED_FAILED);
	} else if (!reversible) {
		led_request_event(LED_OWNER_SYSTEM, request, err ? terminal_event : accepted_event,
			err ? LED_REJECTED : LED_ACCEPTED);
	}
	return err;
}

int sys_command_shutdown(void)
{
	uint32_t request = led_request_id();
	uint32_t accepted = led_event_id();
	uint32_t terminal = led_event_id();
	return sys_command_shutdown_request(request, accepted, terminal);
}

int sys_enter_dfu(bool ota)
{
	uint32_t request = led_request_id();
#if DFU_EXISTS
	struct led_token handoff = led_begin(LED_OWNER_SYSTEM, request);
	led_result(handoff, led_event_id(), LED_ACCEPTED);
	led_state(handoff, 1, LED_PROCESSING);
#if defined(CONFIG_BOOTLOADER_MCUBOOT)
	ARG_UNUSED(ota);
	int err = bootmode_set(BOOT_MODE_TYPE_BOOTLOADER);
	if (err) {
		LOG_ERR("Failed to request MCUboot recovery: %d", err);
		led_result(handoff, led_event_id(), LED_FAILED);
		return err;
	}
	LOG_INF("MCUboot serial recovery requested");
#elif ADAFRUIT_BOOTLOADER
	NRF_POWER->GPREGRET = ota ? ADAFRUIT_DFU_MAGIC_OTA_RESET : ADAFRUIT_DFU_MAGIC_UF2_RESET;
	k_msleep(100);
#elif NRF5_BOOTLOADER
	ARG_UNUSED(ota);
	gpio_pin_configure(gpio_dev, 19, GPIO_OUTPUT | GPIO_OUTPUT_INIT_LOW);
	k_msleep(100);
#endif
	int reboot_err = sys_request_system_reboot();
	if (reboot_err) {
		led_result(handoff, led_event_id(), LED_FAILED);
	}
	return reboot_err;
#else
	ARG_UNUSED(ota);
	led_request_event(LED_OWNER_SYSTEM, request, led_event_id(), LED_REJECTED);
	return -ENOTSUP;
#endif
}

void sys_skip_dfu(void)
{
#if ADAFRUIT_BOOTLOADER
	unsigned int key = irq_lock();
	if (NRF_POWER->GPREGRET == 0) {
		NRF_POWER->GPREGRET = ADAFRUIT_DFU_MAGIC_SKIP;
	}
	irq_unlock(key);
#endif
}

#if ADAFRUIT_BOOTLOADER
static void dfu_skip_expire(struct k_timer *timer)
{
	ARG_UNUSED(timer);
	sys_skip_dfu();
}

static K_TIMER_DEFINE(dfu_skip_timer, dfu_skip_expire, NULL);

static int dfu_skip_init(void)
{
	k_timer_start(&dfu_skip_timer, K_MSEC(500), K_NO_WAIT);
	return 0;
}

SYS_INIT(dfu_skip_init, APPLICATION, 99);
#endif

void sys_reset_mode(uint8_t mode)
{
	switch (mode) {
#if CONFIG_USER_EXTRA_ACTIONS
	case 1:
		LOG_INF("IMU calibration requested");
		sensor_request_calibration();
		break;
#endif
	case 2: // Reset mode pairing request
		esb_user_pair();
		break;
#if DFU_EXISTS // Using DFU bootloader
#if !defined(CONFIG_BOARD_STYRIA_MINI_UF2)
	case 3:
	case 4: // Reset mode DFU
#else
	case 5:
	case 6: // Reset mode DFU
#endif
		LOG_INF("DFU requested");
		sys_enter_dfu(false);
		break;
	case 7:
	case 8: // Reset mode DFU OTA
		LOG_INF("DFU OTA requested");
		sys_enter_dfu(true);
#endif
	default:
		break;
	}
}

int sys_charger_snapshot(bool *charging, bool *charged)
{
#if CHARGER_STAT_EXISTS
	k_mutex_lock(&charger_stat_lock, K_FOREVER);
	int err = -EBUSY;
	if (!charger_stat_sense_armed) {
		err = charger_stat_snapshot_locked(charging, charged);
	}
	k_mutex_unlock(&charger_stat_lock);
	return err;
#elif CHG_EXISTS
	if (!gpio_is_ready_dt(&chg)) return -ENODEV;
	int charge_level = gpio_pin_get_dt(&chg);
	if (charge_level < 0) return charge_level;
	int full_level = 0;
#if STBY_EXISTS
	if (!gpio_is_ready_dt(&stby)) return -ENODEV;
	full_level = gpio_pin_get_dt(&stby);
	if (full_level < 0) return full_level;
#elif CHARGER_FULL_ON_PLUG
	if (charger_plug_error) return charger_plug_error;
	if (!gpio_is_ready_dt(&charger_plug)) return -ENODEV;
	full_level = gpio_pin_get_dt(&charger_plug);
	if (full_level < 0) return full_level;
	/* Board-authorized PLUG && !CHG heuristic, not an electrical STBY alias. */
#else
	/* CHG alone proves active charging, not completion. Its inactive level
	 * also covers absent power, charge suspension and unknown/full states. */
	if (charge_level == 0) return -ENOTSUP;
#endif
	*charging = charge_level != 0;
	*charged = full_level != 0 && !*charging;
	return 0;
#else
	ARG_UNUSED(charging);
	ARG_UNUSED(charged);
	return -ENOTSUP;
#endif
}
