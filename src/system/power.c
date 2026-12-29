#include "globals.h"
#include "sensor/sensor.h"
#include "sensor/calibration/calibration.h"
#include "battery.h"
#include "battery_tracker.h"
#include "connection/connection.h"
#include "connection/relay.h"
#include "system.h"
#include "uptime.h"
#include "led.h"
#include "connection/esb.h"
#include "system/esb_ota.h"
#include "watchdog.h"
#include "test_mode.h"

#include <zephyr/drivers/gpio.h>
#include <zephyr/logging/log_ctrl.h>
#include <zephyr/sys/poweroff.h>
#include <zephyr/sys/reboot.h>
#include <hal/nrf_gpio.h>
#include <hal/nrf_power.h>
#include <zephyr/pm/device.h>
#if defined(CONFIG_BOOTLOADER_MCUBOOT)
#include <zephyr/dfu/mcuboot.h>
#endif
#include <zephyr/device.h>
#include <zephyr/sys/util.h>
#include <hal/nrf_spim.h>
#if defined(CONFIG_SOC_NRF52840)
#include <mdk/nrf52_erratas.h>
#endif
#include <hal/nrf_twim.h>
#include <zephyr/drivers/clock_control/nrf_clock_control.h>
#include <stdint.h>
#include <errno.h>

#include "power.h"
#include "power_request.h"
#include "power_battery.h"
#include "clock_control.h"
#include "connection/tracker_events.h"
#if CONFIG_SENSOR_TCAL_HEATED
#include "sensor/calibration/tcal_heated.h"
#include <zephyr/sys/atomic.h>
static atomic_t heater_power_terminal;
#endif


enum sys_regulator {
	SYS_REGULATOR_DCDC,
	SYS_REGULATOR_LDO
};

static bool plugged = false;
static bool power_init = false;
static K_EVENT_DEFINE(power_init_event);

LOG_MODULE_REGISTER(power, LOG_LEVEL_INF);

#include "nrf_gpio_util.h" /* after LOG_MODULE_REGISTER: helpers use LOG_INF */

static bool sys_WOM(bool force, uint32_t generation);
static bool sys_system_off(void);
static bool sys_system_reboot(void);
static bool sys_reboot_prepared(void);
static void sys_power_notice(uint8_t code);

static int sys_power_state_request(enum sys_power_request id);

static struct power_request_mailbox power_requests;
static K_SEM_DEFINE(power_wake_sem, 0, 1);
/* Serializes reversible WOM policy and its event ordering; never held across
 * sleep, sensor shutdown, or radio admission. Mailbox generation protects the
 * power owner's outstanding claim independently of this mutex. */
static K_MUTEX_DEFINE(power_plan_lock);
static bool wom_planned;
static bool wom_force;
static bool wom_normal_timeout;
static bool wom_manual;
static bool wom_announced;
static int64_t wom_deadline;
static int64_t wom_commit_at;
static bool wom_ready_timeout_initialized;
static int64_t wom_ready_timeout;
static int64_t wom_last_eligible;
#define WOM_ELIGIBILITY_LEASE_MS 1000

static void power_thread(void);
K_THREAD_DEFINE(power_thread_id, 1024, power_thread, NULL, NULL, NULL, POWER_THREAD_PRIORITY, 0, 0);

#define ZEPHYR_USER_NODE DT_PATH(zephyr_user)

#if DT_NODE_HAS_PROP(ZEPHYR_USER_NODE, int0_gpios)
#define IMU_INT_EXISTS true
#else
#warning "IMU wake up GPIO does not exist"
#endif
#if DT_NODE_HAS_PROP(ZEPHYR_USER_NODE, dcdc_gpios)
#define DCDC_EN_EXISTS true
static const struct gpio_dt_spec dcdc_en = GPIO_DT_SPEC_GET(ZEPHYR_USER_NODE, dcdc_gpios);
#else
#pragma message "DCDC enable GPIO does not exist"
#endif
#if DT_NODE_HAS_PROP(ZEPHYR_USER_NODE, ldo_gpios)
#define LDO_EN_EXISTS true
static const struct gpio_dt_spec ldo_en = GPIO_DT_SPEC_GET(ZEPHYR_USER_NODE, ldo_gpios);
#else
#pragma message "LDO enable GPIO does not exist"
#endif
#if DT_NODE_HAS_PROP(ZEPHYR_USER_NODE, pwr_gpios)
#define PWR_EXISTS true
static const struct gpio_dt_spec pwr = GPIO_DT_SPEC_GET(ZEPHYR_USER_NODE, pwr_gpios);
#else
#pragma message "Power GPIO does not exist"
#endif
#if DT_NODE_HAS_PROP(ZEPHYR_USER_NODE, vcc_gpios)
#define VCC_EXISTS true
static const struct gpio_dt_spec vcc = GPIO_DT_SPEC_GET(ZEPHYR_USER_NODE, vcc_gpios);
#else
#pragma message "VCC GPIO does not exist"
#endif

#if CONFIG_SENSOR_TCAL_HEATED
#if DT_NODE_HAS_PROP(ZEPHYR_USER_NODE, plug_gpios)
static const struct gpio_dt_spec heater_plug = GPIO_DT_SPEC_GET(ZEPHYR_USER_NODE, plug_gpios);
static atomic_t heater_plug_ready;
#endif
#endif


/* CS/VCC -> Hi-Z (GPIO_DISCONNECTED); pwr enable -> driven inactive. */
static void sys_disconnect_interface_pins(void)
{
#if DT_NODE_HAS_COMPAT(DT_BUS(DT_NODELABEL(imu_spi)), zephyr_spi_bitbang)
	/* Bitbang has no PM suspend hook. Stop driving before cutting sensor power. */
	const struct gpio_dt_spec imu_sck = GPIO_DT_SPEC_GET(DT_BUS(DT_NODELABEL(imu_spi)), clk_gpios);
	const struct gpio_dt_spec imu_mosi = GPIO_DT_SPEC_GET(DT_BUS(DT_NODELABEL(imu_spi)), mosi_gpios);
	const struct gpio_dt_spec imu_miso = GPIO_DT_SPEC_GET(DT_BUS(DT_NODELABEL(imu_spi)), miso_gpios);
	nrf_gpio_configure_dt_log("Disconnected SPI SCK", &imu_sck, GPIO_DISCONNECTED);
	nrf_gpio_configure_dt_log("Disconnected SPI MOSI", &imu_mosi, GPIO_DISCONNECTED);
	nrf_gpio_configure_dt_log("Disconnected SPI MISO", &imu_miso, GPIO_DISCONNECTED);
#endif
#if DT_SPI_DEV_HAS_CS_GPIOS(DT_NODELABEL(imu_spi))
	const struct gpio_dt_spec imu_cs = GPIO_DT_SPEC_GET_BY_IDX(
		DT_BUS(DT_NODELABEL(imu_spi)), cs_gpios, DT_REG_ADDR_RAW(DT_NODELABEL(imu_spi)));
	nrf_gpio_configure_dt_log("Disconnected IMU CS", &imu_cs, GPIO_DISCONNECTED);
#endif
#if DT_SPI_DEV_HAS_CS_GPIOS(DT_NODELABEL(mag_spi))
	const struct gpio_dt_spec mag_cs = GPIO_DT_SPEC_GET_BY_IDX(
		DT_BUS(DT_NODELABEL(mag_spi)), cs_gpios, DT_REG_ADDR_RAW(DT_NODELABEL(mag_spi)));
	nrf_gpio_configure_dt_log("Disconnected Magnetometer CS", &mag_cs, GPIO_DISCONNECTED);
#endif
/*
	TODO: for promicro, leaving ext_vcc on draws ~50uA, disconnect works, pulldown may be more reliable
	what to do about boards that use ext_vcc? it is not expected to leave on during WOM
*/
#if PWR_EXISTS
	nrf_gpio_configure_dt_log("Disabled power GPIO", &pwr, GPIO_OUTPUT_INACTIVE);
#endif
#if VCC_EXISTS
	/* Hi-Z (same as nrf_gpio_cfg_default); not OUTPUT_INACTIVE — see TODO above. */
	nrf_gpio_configure_dt_log("Disconnected VCC GPIO", &vcc, GPIO_DISCONNECTED);
#endif
}

#define IS_TRACKER_SENSOR_NODE(node)                                                                   \
	((DT_NODE_EXISTS(DT_NODELABEL(imu)) && DT_SAME_NODE(node, DT_NODELABEL(imu))) ||                \
	 (DT_NODE_EXISTS(DT_NODELABEL(imu_spi)) && DT_SAME_NODE(node, DT_NODELABEL(imu_spi))) ||        \
	 (DT_NODE_EXISTS(DT_NODELABEL(mag)) && DT_SAME_NODE(node, DT_NODELABEL(mag))) ||                \
	 (DT_NODE_EXISTS(DT_NODELABEL(mag_spi)) && DT_SAME_NODE(node, DT_NODELABEL(mag_spi))))

#define SENSOR_BUS_FOREIGN_CHILD(child) +!IS_TRACKER_SENSOR_NODE(child)

/* Other okay children (flash, PMIC, display, ...) share this bus. */
#define SENSOR_BUS_HAS_FOREIGN_CHILD(bus)                                                              \
	(0 DT_FOREACH_CHILD_STATUS_OKAY(bus, SENSOR_BUS_FOREIGN_CHILD))

static int sys_interface_action(enum pm_device_action action)
{
	/* IMU and magnetometer may share one controller. Operate each bus once,
	 * and leave buses that also serve non-sensor devices powered. */
	static const struct device *const buses[] = {
#if DT_NODE_HAS_STATUS_OKAY(DT_PARENT(DT_NODELABEL(imu_spi)))
#if !SENSOR_BUS_HAS_FOREIGN_CHILD(DT_PARENT(DT_NODELABEL(imu_spi)))
		DEVICE_DT_GET(DT_PARENT(DT_NODELABEL(imu_spi))),
#endif
#endif
#if DT_NODE_HAS_STATUS_OKAY(DT_PARENT(DT_NODELABEL(imu)))
#if !SENSOR_BUS_HAS_FOREIGN_CHILD(DT_PARENT(DT_NODELABEL(imu)))
		DEVICE_DT_GET(DT_PARENT(DT_NODELABEL(imu))),
#endif
#endif
#if DT_NODE_HAS_STATUS_OKAY(DT_PARENT(DT_NODELABEL(mag_spi)))
#if !SENSOR_BUS_HAS_FOREIGN_CHILD(DT_PARENT(DT_NODELABEL(mag_spi)))
		DEVICE_DT_GET(DT_PARENT(DT_NODELABEL(mag_spi))),
#endif
#endif
#if DT_NODE_HAS_STATUS_OKAY(DT_PARENT(DT_NODELABEL(mag)))
#if !SENSOR_BUS_HAS_FOREIGN_CHILD(DT_PARENT(DT_NODELABEL(mag)))
		DEVICE_DT_GET(DT_PARENT(DT_NODELABEL(mag))),
#endif
#endif
		NULL
	};
	int first_err = 0;
	for (size_t i = 0; buses[i] != NULL; i++) {
		bool duplicate = false;
		for (size_t j = 0; j < i; j++) {
			if (buses[j] == buses[i]) {
				duplicate = true;
				break;
			}
		}
		if (duplicate) {
			continue;
		}
		int err = pm_device_action_run(buses[i], action);
		/* Repeated resume/suspend is part of the interface lifecycle. */
		if (err && err != -EALREADY) {
			LOG_ERR("Bus PM action %d failed: %d", action, err);
			if (!first_err) {
				first_err = err;
			}
		}
	}
	return first_err;
}

int sys_interface_suspend(void)
{
	return sys_interface_action(PM_DEVICE_ACTION_SUSPEND);
}

int sys_interface_resume(void)
{
	return sys_interface_action(PM_DEVICE_ACTION_RESUME);
}

void sys_interface_idle(void)
{
#if defined(CONFIG_SOC_NRF52840) && defined(NRF_SPIM3) && \
	DT_NODE_HAS_STATUS_OKAY(DT_NODELABEL(spi3)) && \
	DT_NODE_EXISTS(DT_NODELABEL(imu_spi))
#if DT_SAME_NODE(DT_PARENT(DT_NODELABEL(imu_spi)), DT_NODELABEL(spi3)) && \
	!SENSOR_BUS_HAS_FOREIGN_CHILD(DT_NODELABEL(spi3))
	/* nRF52840 Errata 195: SPIM3 can draw idle current after transfers while
	 * remaining initialized. Power-cycle SPIM3 and immediately restore its
	 * configuration registers while disabled, leaving pins in default state. */
	if (nrf52_errata_195() && NRF_SPIM3->ENABLE == 0U) {
		unsigned int key = irq_lock();
		if (NRF_SPIM3->ENABLE == 0U) {
			uint32_t psel_sck = NRF_SPIM3->PSEL.SCK;
			uint32_t psel_mosi = NRF_SPIM3->PSEL.MOSI;
			uint32_t psel_miso = NRF_SPIM3->PSEL.MISO;
			uint32_t psel_csn = NRF_SPIM3->PSEL.CSN;
			uint32_t psel_dcx = NRF_SPIM3->PSELDCX;
			uint32_t frequency = NRF_SPIM3->FREQUENCY;
			uint32_t config = NRF_SPIM3->CONFIG;
			uint32_t orc = NRF_SPIM3->ORC;
			uint32_t rxdelay = NRF_SPIM3->IFTIMING.RXDELAY;
			uint32_t csndur = NRF_SPIM3->IFTIMING.CSNDUR;
			uint32_t csnpol = NRF_SPIM3->CSNPOL;
			*(volatile uint32_t *)0x4002F004 = 1U;
			__DSB();
			NRF_SPIM3->PSEL.SCK = psel_sck;
			NRF_SPIM3->PSEL.MOSI = psel_mosi;
			NRF_SPIM3->PSEL.MISO = psel_miso;
			NRF_SPIM3->PSEL.CSN = psel_csn;
			NRF_SPIM3->PSELDCX = psel_dcx;
			NRF_SPIM3->FREQUENCY = frequency;
			NRF_SPIM3->CONFIG = config;
			NRF_SPIM3->ORC = orc;
			NRF_SPIM3->IFTIMING.RXDELAY = rxdelay;
			NRF_SPIM3->IFTIMING.CSNDUR = csndur;
			NRF_SPIM3->CSNPOL = csnpol;
		}
		irq_unlock(key);
	}
#endif
#endif
}

// TODO: the gpio sense is weird, maybe the device will turn back on immediately after shutdown or after (attempting to) enter WOM
// TODO: should the tracker start again if docking state changes?
// TODO: keep sending battery state while plugged and docked?
// TODO: on some boards there is actual power path, try to use the LED in this case
// TODO: usually charging, i would flash LED but that will drain the battery while it is charging..
// TODO: should not really shut off while plugged in

static bool configure_system_off(bool allow_imu_failure)
{
#if CONFIG_SENSOR_TCAL_HEATED
	atomic_set(&heater_power_terminal, true);
	int heater_err = sensor_tcal_heated_abort(TCAL_HEATED_STOP_POWER_DOWN);
	if (heater_err) {
		LOG_ERR("Heater shutdown failed: %d (hardware cutoff remains active)", heater_err);
		return false;
	}
#endif
	if (get_status(SYS_STATUS_SENSOR_ERROR))
		LOG_WRN("Entering new power state while sensor error is raised");
	if (get_status(SYS_STATUS_SYSTEM_ERROR))
		LOG_WRN("Entering new power state while system error is raised");
#if CONFIG_SENSOR_USE_MAGNETOMETER
	/* Freeze online-mag commits before the final warm-NVS flush. */
	sensor_calibration_online_mag_prepare_power_down();
#endif
	bool access_quiesced = false;
	int sensor_err = main_imu_suspend();
	if (!sensor_err) {
		sensor_err = sensor_shutdown(&access_quiesced);
	}
	if (sensor_err) {
		if (!allow_imu_failure || !access_quiesced) {
			LOG_ERR("Power transition blocked by sensor shutdown: %d", sensor_err);
			return false;
		}
		/* Only terminal off/reboot, not a transition relying on the IMU. */
		LOG_WRN("Proceeding with terminal power transition despite IMU shutdown failure: %d", sensor_err);
	}
	relay_reset();
	clock_pre_shutdown();
	sensor_calibration_prepare_power_down();
	led_shutdown();
	led_quiesce(); /* Final physical ownership, never an animation wait. */
#if DT_NODE_HAS_PROP(ZEPHYR_USER_NODE, clk_gpios) || DT_NODE_HAS_PROP(DT_NODELABEL(pwmclock), pwms)
	float actual_clock_rate;
	int clock_err = set_sensor_clock(false, 0, &actual_clock_rate);
	if (clock_err && clock_err != -ENOTSUP && clock_err != -ENOENT) {
		LOG_WRN("Failed to disable sensor clock: %d", clock_err);
	}
#endif
	// Configure interrupts
	configure_sense_pins();
	return true;
}

static void set_regulator(enum sys_regulator regulator)
{
#if DCDC_EN_EXISTS
	bool use_dcdc = regulator == SYS_REGULATOR_DCDC;
	if (use_dcdc)
	{
		gpio_pin_set_dt(&dcdc_en, 1);
		LOG_INF("Enabled DCDC");
	}
#endif
#if LDO_EN_EXISTS
	bool use_ldo = regulator == SYS_REGULATOR_LDO;
	gpio_pin_set_dt(&ldo_en, use_ldo);
	LOG_INF("%s", use_ldo ? "Enabled LDO" : "Disabled LDO");
#endif
#if DCDC_EN_EXISTS
	if (!use_dcdc)
	{
		gpio_pin_set_dt(&dcdc_en, 0);
		LOG_INF("Disabled DCDC");
	}
#endif
}

#if DT_HAS_COMPAT_STATUS_OKAY(nordic_nrf_twim)
static void __maybe_unused disconnect_twim_pins(uintptr_t reg)
{
	NRF_TWIM_Type *twim = (NRF_TWIM_Type *)reg;

	nrf_psel_cfg_default("Disconnected I2C SCL", nrf_twim_scl_pin_get(twim));
	nrf_psel_cfg_default("Disconnected I2C SDA", nrf_twim_sda_pin_get(twim));
}
#endif

#if DT_HAS_COMPAT_STATUS_OKAY(nordic_nrf_spim)
static void __maybe_unused disconnect_spim_pins(uintptr_t reg)
{
	NRF_SPIM_Type *spim = (NRF_SPIM_Type *)reg;

	nrf_psel_cfg_default("Disconnected SPI SCK", nrf_spim_sck_pin_get(spim));
	nrf_psel_cfg_default("Disconnected SPI MOSI", nrf_spim_mosi_pin_get(spim));
	nrf_psel_cfg_default("Disconnected SPI MISO", nrf_spim_miso_pin_get(spim));
}
#endif

#define DISCONNECT_NRF_BUS_PINS(bus)                                                                   \
	IF_ENABLED(DT_NODE_HAS_COMPAT(bus, nordic_nrf_twim),                                           \
		   (disconnect_twim_pins(DT_REG_ADDR(bus));))                                          \
	IF_ENABLED(DT_NODE_HAS_COMPAT(bus, nordic_nrf_spim),                                           \
		   (disconnect_spim_pins(DT_REG_ADDR(bus));))

#define DISCONNECT_SENSOR_DEV_BUS(dev_id)                                                              \
	do {                                                                                           \
		if (SENSOR_BUS_HAS_FOREIGN_CHILD(DT_BUS(dev_id)) == 0) {                               \
			DISCONNECT_NRF_BUS_PINS(DT_BUS(dev_id));                                       \
		}                                                                                      \
	} while (0)

static void disconnect_sensor_pins(void)
{
#if CONFIG_DISABLE_SENSOR_GPIOS_ON_SHUTDOWN
	LOG_INF("Disconnecting sensor GPIOs");
#if DT_NODE_EXISTS(DT_NODELABEL(imu)) && DT_NODE_HAS_STATUS_OKAY(DT_BUS(DT_NODELABEL(imu)))
	DISCONNECT_SENSOR_DEV_BUS(DT_NODELABEL(imu));
#endif
#if DT_NODE_EXISTS(DT_NODELABEL(imu_spi)) && DT_NODE_HAS_STATUS_OKAY(DT_BUS(DT_NODELABEL(imu_spi)))
	DISCONNECT_SENSOR_DEV_BUS(DT_NODELABEL(imu_spi));
#endif
#if DT_NODE_EXISTS(DT_NODELABEL(mag)) && DT_NODE_HAS_STATUS_OKAY(DT_BUS(DT_NODELABEL(mag)))
	DISCONNECT_SENSOR_DEV_BUS(DT_NODELABEL(mag));
#endif
#if DT_NODE_EXISTS(DT_NODELABEL(mag_spi)) && DT_NODE_HAS_STATUS_OKAY(DT_BUS(DT_NODELABEL(mag_spi)))
	DISCONNECT_SENSOR_DEV_BUS(DT_NODELABEL(mag_spi));
#endif
	LOG_INF("All sensor GPIO pins disconnected");
#endif
}

#undef IS_TRACKER_SENSOR_NODE
#undef SENSOR_BUS_FOREIGN_CHILD
#undef SENSOR_BUS_HAS_FOREIGN_CHILD
#undef DISCONNECT_NRF_BUS_PINS
#undef DISCONNECT_SENSOR_DEV_BUS

static void wait_for_logging(void)
{
#if CONFIG_LOG_BACKEND_UART
	// only UART backend is disabled usually
	const struct log_backend *uart_backend = log_backend_get_by_name("log_backend_uart");
	if (!uart_backend)
		return;
	bool uart_active = log_backend_is_active(uart_backend);
	if (uart_active)
	{
		LOG_INF("Delayed for UART backend");
		k_msleep(200);
	}
#endif
}

static void sys_cancel_WOM_locked(void)
{
	if (!power_request_cancel_wom(&power_requests)) {
		return;
	}
	if (wom_announced) {
		tracker_event_notice(TRACKER_EVENT_KIND_POWER, POWER_WOM_CANCELLED,
			wom_force ? POWER_WOM_FORCED : POWER_WOM_NORMAL);
		tracker_events_notify();
		LOG_INF("WOM cancelled: force=%d deadline=%lld remaining_lead=%lldms",
			wom_force, wom_deadline, MAX(0, wom_commit_at - k_uptime_get()));
	}
	wom_planned = false;
	wom_announced = false;
	wom_manual = false;
}

void sys_cancel_WOM(void)
{
	k_mutex_lock(&power_plan_lock, K_FOREVER);
	sys_cancel_WOM_locked();
	k_mutex_unlock(&power_plan_lock);
}

void sys_power_policy_lock(void)
{
	k_mutex_lock(&power_plan_lock, K_FOREVER);
}

void sys_power_policy_unlock(void)
{
	k_mutex_unlock(&power_plan_lock);
}

int sys_wom_timeout_change_begin(void)
{
	sys_power_policy_lock();
	k_spinlock_key_t key = k_spin_lock(&power_requests.lock);
	bool busy = power_requests.physical_started ||
		power_requests.ota_reboot != POWER_OTA_REBOOT_NONE ||
		power_requests.request == SYS_POWER_REQ_SYSTEM_OFF ||
		power_requests.request == SYS_POWER_REQ_REBOOT;
	k_spin_unlock(&power_requests.lock, key);
	if (busy) {
		sys_power_policy_unlock();
		return -EBUSY;
	}
	return 0;
}

void sys_wom_timeout_change_end(bool changed)
{
	if (changed && wom_planned && wom_normal_timeout) {
		sys_cancel_WOM_locked();
	}
	sys_power_policy_unlock();
}

bool sys_WOM_manual_pending(void)
{
	k_mutex_lock(&power_plan_lock, K_FOREVER);
	bool pending = wom_planned && wom_manual;
	k_mutex_unlock(&power_plan_lock);
	return pending;
}

static bool sys_wom_vetoed(void)
{
	bool veto = esb_ota_is_active() || connection_get_ota_suppressed() ||
		connection_get_data_collection() || connection_get_data_collection_batch() ||
		test_mode_get() || get_status(SYS_STATUS_CALIBRATION_RUNNING) || main_imu_is_suspended();
#if CONFIG_SENSOR_USE_TCAL
	veto = veto || sensor_tcal_get_auto_calibration();
#endif
#if CONFIG_SENSOR_TCAL_HEATED
	veto = veto || sensor_tcal_heated_busy();
#endif
	return veto;
}

int sys_request_WOM_now(void)
{
#if !CONFIG_USE_IMU_WAKE_UP || !IMU_INT_EXISTS
	return -ENOTSUP;
#else
	k_mutex_lock(&power_plan_lock, K_FOREVER);
	k_spinlock_key_t key = k_spin_lock(&power_requests.lock);
	bool busy = power_requests.physical_started ||
		power_requests.ota_reboot != POWER_OTA_REBOOT_NONE ||
		power_requests.request == SYS_POWER_REQ_SYSTEM_OFF ||
		power_requests.request == SYS_POWER_REQ_REBOOT;
	k_spin_unlock(&power_requests.lock, key);
	if (busy || sys_wom_vetoed()) {
		k_mutex_unlock(&power_plan_lock);
		return -EBUSY;
	}
	if (wom_planned && wom_manual) {
		k_mutex_unlock(&power_plan_lock);
		return 0;
	}
	/* All producer admission and the physical gate hold power_plan_lock:
	 * only after passing admission may we replace an automatic plan. */
	sys_cancel_WOM_locked();
	int err = power_request_submit(&power_requests, SYS_POWER_REQ_WOM_FORCE, &power_wake_sem);
	if (!err) {
		int64_t now = k_uptime_get();
		wom_planned = true;
		wom_manual = true;
		wom_force = true;
		wom_normal_timeout = false;
		wom_deadline = now;
		wom_last_eligible = now;
		wom_commit_at = now + TRACKER_EVENT_WOM_ADVANCE_MS;
		wom_announced = true;
		tracker_event_notice(TRACKER_EVENT_KIND_POWER, POWER_WILL_WOM, POWER_WOM_FORCED);
		tracker_events_notify();
	}
	k_mutex_unlock(&power_plan_lock);
	return err;
#endif
}

static bool sys_wom_ready(bool force, int64_t now)
{
#if CONFIG_DELAY_SLEEP_ON_STATUS
	if (force || (esb_ready() && status_ready())) {
		return true;
	}
	/* One readiness budget per boot, starting only when a blocked attempt is
	 * actually due, not at its early notice threshold. Uptime zero is valid. */
	if (!wom_ready_timeout_initialized) {
		if (now < wom_deadline) {
			return false;
		}
		wom_ready_timeout = now + 30000;
		wom_ready_timeout_initialized = true;
	}
	return now >= wom_ready_timeout;
#else
	return true;
#endif
}

/* Called continuously by the sensor while the original idle policy remains
 * eligible. Readiness delays are unadvertised; every announced plan gets its
 * full lead time, even when rest debounce consumed part of the idle timeout. */
int sys_plan_WOM(bool force, int64_t deadline, bool normal_timeout)
{
#if !IMU_INT_EXISTS
	return -ENOTSUP;
#else
	k_mutex_lock(&power_plan_lock, K_FOREVER);
	if (wom_manual) {
		k_mutex_unlock(&power_plan_lock);
		return -EBUSY;
	}
	int64_t now = k_uptime_get();
	if (wom_planned && (wom_force != force || wom_deadline != deadline ||
			    wom_normal_timeout != normal_timeout ||
			    now - wom_last_eligible >= WOM_ELIGIBILITY_LEASE_MS)) {
		sys_cancel_WOM_locked();
	}
	int err = power_request_submit(&power_requests,
		force ? SYS_POWER_REQ_WOM_FORCE : SYS_POWER_REQ_WOM, &power_wake_sem);
	if (!err) {
		if (!wom_planned) {
			wom_planned = true;
			wom_force = force;
			wom_deadline = deadline;
			wom_normal_timeout = normal_timeout;
		}
		wom_last_eligible = now;
		if (!sys_wom_ready(force, now)) {
			if (wom_announced) {
				sys_cancel_WOM_locked();
			}
		} else if (!wom_announced) {
			wom_commit_at = MAX(deadline, now + TRACKER_EVENT_WOM_ADVANCE_MS);
			wom_announced = true;
			tracker_event_notice(TRACKER_EVENT_KIND_POWER, POWER_WILL_WOM,
				force ? POWER_WOM_FORCED : POWER_WOM_NORMAL);
			tracker_events_notify();
			LOG_INF("WOM announced: force=%d deadline=%lld lead=%lldms",
				force, deadline, wom_commit_at - now);
		}
	}
	k_mutex_unlock(&power_plan_lock);
	return err;
#endif
}

int sys_request_system_off(void)
{
	return sys_power_state_request(SYS_POWER_REQ_SYSTEM_OFF);
}

int sys_request_system_reboot(void)
{
	return sys_power_state_request(SYS_POWER_REQ_REBOOT);
}

int sys_user_reboot(void)
{
	int err = sys_request_system_reboot();
	led_request_event(LED_OWNER_SYSTEM, led_request_id(), led_event_id(),
		err ? LED_REJECTED : LED_ACCEPTED);
	return err;
}

bool sys_exit_feedback_allowed(bool reboot)
{
	/* Read-only eligibility for the existing reversible UI window. This does
	 * not reserve hardware, cancel WOM, or change mailbox admission/timing. */
	if (esb_ota_is_active() || connection_get_ota_suppressed()) return false;
	k_spinlock_key_t key = k_spin_lock(&power_requests.lock);
	enum sys_power_request requested = reboot ? SYS_POWER_REQ_REBOOT : SYS_POWER_REQ_SYSTEM_OFF;
	bool allowed = !power_requests.physical_started && power_requests.ota_reboot == POWER_OTA_REBOOT_NONE
		&& (power_requests.state == POWER_REQUEST_EMPTY || power_requests.request == requested
			|| power_requests.request == SYS_POWER_REQ_WOM || power_requests.request == SYS_POWER_REQ_WOM_FORCE);
	k_spin_unlock(&power_requests.lock, key);
	return allowed;
}

int sys_ota_reboot_reserve(void)
{
	k_mutex_lock(&power_plan_lock, K_FOREVER);
	int err = power_request_ota_reserve(&power_requests);
	if (!err) {
		sys_cancel_WOM_locked();
	}
	k_mutex_unlock(&power_plan_lock);
	return err;
}

void sys_ota_reboot_resolve(bool prepared)
{
	/* BEGIN publishes its session guard under a temporary reservation. Do not
	 * release it between another owner's stale guard read and physical gate. */
	k_mutex_lock(&power_plan_lock, K_FOREVER);
	power_request_ota_resolve(&power_requests, prepared, &power_wake_sem);
	k_mutex_unlock(&power_plan_lock);
}

/* Returns true when the power request is consumed; false to keep it queued. */
static bool sys_WOM(bool force, uint32_t generation)
{
	/* These checks may race with cancellation/rearming. The final generation
	 * gate below, under the policy mutex, must own this exact claim. */
	k_mutex_lock(&power_plan_lock, K_FOREVER);
	bool veto = sys_wom_vetoed();
	if (!power_request_wom_claim_current(&power_requests, generation)) {
		k_mutex_unlock(&power_plan_lock);
		return true;
	}
	int64_t now = k_uptime_get();
	if (veto || !wom_planned ||
	    (!wom_manual && now - wom_last_eligible >= WOM_ELIGIBILITY_LEASE_MS) ||
	    (wom_announced && !sys_wom_ready(force, now))) {
		sys_cancel_WOM_locked();
		k_mutex_unlock(&power_plan_lock);
		return true;
	}
	if (!wom_announced || now < wom_commit_at) {
		k_mutex_unlock(&power_plan_lock);
		return false;
	}
#if IMU_INT_EXISTS
	if (!power_request_start_wom(&power_requests, generation)) {
		k_mutex_unlock(&power_plan_lock);
		return false;
	}
#if CONFIG_SENSOR_TCAL_HEATED
	atomic_set(&heater_power_terminal, true);
#endif
	/* The intent is now irrevocable; suspend hooks must not withdraw it. */
	wom_planned = false;
	wom_announced = false;
	wom_manual = false;
	k_mutex_unlock(&power_plan_lock);
	led_quiesce();
	if (!configure_system_off(false)) {
		tracker_event_notice(TRACKER_EVENT_KIND_POWER, POWER_WOM_CANCELLED,
			force ? POWER_WOM_FORCED : POWER_WOM_NORMAL);
		tracker_events_notify();
		sys_power_notice(POWER_WILL_REBOOT);
#if ADAFRUIT_BOOTLOADER
		sys_skip_dfu();
#endif
		sys_reboot(SYS_REBOOT_COLD);
		return true;
	}
#if WOM_USE_DCDC // In case DCDC is more efficient in the ~10-100uA range
	set_regulator(SYS_REGULATOR_DCDC); // Make sure DCDC is selected
#else
	set_regulator(SYS_REGULATOR_LDO); // Switch to LDO
#endif
	// Set system off
	int pin_config = sensor_setup_WOM(); // enable WOM feature
	if (pin_config < 0) {
		/* Already past configure_system_off; cannot restore cleanly. */
		LOG_ERR("IMU wake up setup failed after shutdown prep, rebooting");
		tracker_event_notice(TRACKER_EVENT_KIND_POWER, POWER_WOM_CANCELLED,
			force ? POWER_WOM_FORCED : POWER_WOM_NORMAL);
		tracker_events_notify();
		sys_power_notice(POWER_WILL_REBOOT);
		return sys_reboot_prepared();
	}
	sys_flush_warm(); /* adaptive cal → NVS before retained-only sleep */
#if CONFIG_SENSOR_USE_MAGNETOMETER
	sensor_calibration_online_mag_retained_save();
#endif
	sensor_record_wom_sleep();
	sensor_retained_write();
	LOG_INF("Configured IMU wake up");
#if CONFIG_SENSOR_FAST_WOM_WAKE && NRF_POWER_HAS_GPREGRET \
	&& (defined(POWER_GPREGRET2_GPREGRET_Msk) || defined(POWER_GPREGRET_MaxCount))
	if (pin_config != 0)
		nrf_power_gpregret_set(NRF_POWER, 1, SENSOR_WOM_FAST_WAKE_GPREGRET);
#endif
	// Configure WOM interrupt
	uint32_t int0_gpios = NRF_DT_GPIOS_TO_PSEL(ZEPHYR_USER_NODE, int0_gpios);
	LOG_INF("Wake up GPIO " NRF_ABS_PIN_LOG_FMT ", config: %u", NRF_ABS_PIN_LOG_ARGS(int0_gpios),
		pin_config);
	nrf_gpio_cfg_input(int0_gpios, (pin_config >> 4) & 0xF);
	nrf_gpio_cfg_sense_set(int0_gpios, pin_config & 0xF);
	LOG_INF("Configured IMU wake up GPIO");
	LOG_INF("Powering off nRF");
	sys_update_battery_tracker(power_battery_current_pptt(), power_battery_device_plugged());
	retained_update();
	wait_for_logging();
#if ADAFRUIT_BOOTLOADER // if using Adafruit bootloader, always skip dfu for next boot
	sys_skip_dfu();
#endif
	sys_enter_poweroff();
	return true;
#else
	sys_cancel_WOM_locked();
	k_mutex_unlock(&power_plan_lock);
	LOG_WRN("IMU wake up GPIO does not exist");
	LOG_WRN("IMU wake up not available");
	return true;
#endif
}

/* Connection remains the only radio producer. This bounded airtime window
 * does not assert queue admission, RF completion, or receiver delivery. */
static void sys_power_notice(uint8_t code)
{
	tracker_event_notice(TRACKER_EVENT_KIND_POWER, code, POWER_REASON_UNKNOWN);
	tracker_events_notify();
	k_msleep(TRACKER_EVENT_POWER_FLUSH_MS);
}

/* Returns true when the request is consumed; false to keep it queued. */
static bool sys_system_off(void)
{
	LOG_INF("System off requested");
	k_mutex_lock(&power_plan_lock, K_FOREVER);
	sys_cancel_WOM_locked();
	/* Block shutdown during OTA (active or suppressed) */
	if (esb_ota_is_active() || connection_get_ota_suppressed()) {
		LOG_INF("System off blocked by OTA");
		k_mutex_unlock(&power_plan_lock);
		return false; /* keep queued until OTA finishes */
	}
	if (!power_request_start_physical(&power_requests, false)) {
		k_mutex_unlock(&power_plan_lock);
		return false;
	}
#if CONFIG_SENSOR_TCAL_HEATED
	atomic_set(&heater_power_terminal, true);
#endif
	k_mutex_unlock(&power_plan_lock);
	led_quiesce();
	sys_power_notice(POWER_WILL_SHUTDOWN);
	if (!configure_system_off(true)) {
		return false;
	}
	sys_flush_warm(); /* persist warm cal before session clear / power loss */
#if CONFIG_SENSOR_USE_MAGNETOMETER
	sensor_calibration_online_mag_cold_start();
#endif
#if CONFIG_SENSOR_USE_TCAL
	// Reset boot calibration state so it will recalibrate on next boot
	sensor_boot_cal_reset();
	sensor_request_fusion_reset(false);
	sensor_retained_write(); /* sensor is suspended: persist pending reset before power-off */
#endif
	set_regulator(SYS_REGULATOR_LDO); // Switch to LDO
	// Set system off
#if IMU_INT_EXISTS
	/* Idle: input buffer off + pulldown (not Hi-Z cfg_default). */
	uint32_t int0_gpios = NRF_DT_GPIOS_TO_PSEL(ZEPHYR_USER_NODE, int0_gpios);
	LOG_INF("Wake up GPIO " NRF_ABS_PIN_LOG_FMT, NRF_ABS_PIN_LOG_ARGS(int0_gpios));
	nrf_gpio_cfg(int0_gpios, NRF_GPIO_PIN_DIR_INPUT, NRF_GPIO_PIN_INPUT_DISCONNECT, NRF_GPIO_PIN_PULLDOWN, NRF_GPIO_PIN_S0S1, NRF_GPIO_PIN_NOSENSE);
	LOG_INF("Configured IMU wake-up GPIO idle (pulldown)");
#endif

	sys_disconnect_interface_pins();
	LOG_INF("Powering off nRF");
#if CONFIG_DISABLE_SENSOR_GPIOS_ON_SHUTDOWN
	disconnect_sensor_pins();
#endif
	sys_update_battery_tracker(power_battery_current_pptt(), power_battery_device_plugged());
	retained_update();
	wait_for_logging();
#if ADAFRUIT_BOOTLOADER // if using Adafruit bootloader, always skip dfu for next boot
	sys_skip_dfu();
#endif
	sys_enter_poweroff();
	return true;
}

static bool sys_system_reboot(void)
{
	LOG_INF("System reboot requested");
	k_mutex_lock(&power_plan_lock, K_FOREVER);
	sys_cancel_WOM_locked();
	if (!power_request_start_physical(&power_requests, true)) {
		k_mutex_unlock(&power_plan_lock);
		return false;
	}
#if CONFIG_SENSOR_TCAL_HEATED
	atomic_set(&heater_power_terminal, true);
#endif
	k_mutex_unlock(&power_plan_lock);
	led_quiesce();
	sys_power_notice(POWER_WILL_REBOOT);
	if (!configure_system_off(true)) {
		return false;
	}
	return sys_reboot_prepared();
}

static bool sys_reboot_prepared(void)
{
	sys_flush_warm(); /* persist warm cal before reboot (covers OTA reboot path) */
#if CONFIG_SENSOR_USE_MAGNETOMETER
	sensor_calibration_online_mag_cold_start();
#endif
#if CONFIG_SENSOR_USE_TCAL
	// Reset boot calibration state so it will recalibrate on next boot
	sensor_boot_cal_reset();
#endif
	sensor_retained_write();
	// Set system reboot
	LOG_INF("Rebooting nRF");
	sys_update_battery_tracker(power_battery_current_pptt(), power_battery_device_plugged());
	retained_update();
	wait_for_logging();
#if ADAFRUIT_BOOTLOADER // if using Adafruit bootloader, always skip dfu for next boot
	sys_skip_dfu();
#endif
	sys_reboot(SYS_REBOOT_COLD);
	return true;
}


static int sys_power_state_request(enum sys_power_request id)
{
	k_mutex_lock(&power_plan_lock, K_FOREVER);
	sys_cancel_WOM_locked();
	int err = power_request_submit(&power_requests, id, &power_wake_sem);
	k_mutex_unlock(&power_plan_lock);
	if (err) {
		LOG_DBG("Power request %d rejected: %d", id, err);
	}
	return err;
}

bool vin_read(void)
{
	if (!__atomic_load_n(&power_init, __ATOMIC_ACQUIRE)) {
		k_event_wait(&power_init_event, 1U, false, K_FOREVER);
	}
	return __atomic_load_n(&plugged, __ATOMIC_ACQUIRE);
}

bool vbus_read(void)
{
#ifdef POWER_USBREGSTATUS_VBUSDETECT_Msk
	return (NRF_POWER->USBREGSTATUS & POWER_USBREGSTATUS_VBUSDETECT_Msk) != 0;
#else
	return vin_read();
#endif
}

#if CONFIG_SENSOR_TCAL_HEATED
bool heater_power_ready(void)
{
	return !atomic_get(&heater_power_terminal);
}

bool heater_external_power_present(void)
{
	bool present = false;
#ifdef POWER_USBREGSTATUS_VBUSDETECT_Msk
	present = (NRF_POWER->USBREGSTATUS & POWER_USBREGSTATUS_VBUSDETECT_Msk) != 0;
#endif
#if DT_NODE_HAS_PROP(ZEPHYR_USER_NODE, plug_gpios)
	/* An uninitialized input or a negative GPIO error is not external power. */
	if (atomic_get(&heater_plug_ready)) {
		present = present || gpio_pin_get_dt(&heater_plug) > 0;
	}
#endif
	return present;
}
#endif
static void power_service_requests(void)
{
	uint32_t generation = 0;
	enum sys_power_request requested = power_request_begin(&power_requests, &generation);
	bool consumed = true;
	switch (requested) {
	case SYS_POWER_REQ_WOM:
		consumed = sys_WOM(false, generation);
		break;
	case SYS_POWER_REQ_WOM_FORCE:
		consumed = sys_WOM(true, generation);
		break;
	case SYS_POWER_REQ_SYSTEM_OFF:
		consumed = sys_system_off();
		break;
	case SYS_POWER_REQ_REBOOT:
		consumed = sys_system_reboot();
		break;
	case SYS_POWER_REQ_NONE:
	default:
		break;
	}
	power_request_finish(&power_requests, requested, generation, consumed);
}

/* Private battery/dock attempts have no mailbox completion token. */
static void sys_battery_dock_system_off(void)
{
	if (!sys_system_off()) {
		power_request_finish_private(&power_requests);
	}
}



/* After 60 seconds of stable operation, confirm the image before clearing the
 * WDT reset counter. Failed confirmation writes are retried on later passes. */
static void power_check_boot_success(int64_t boot_uptime_ms)
{
	static bool boot_success_checked;
#if defined(CONFIG_BOOTLOADER_MCUBOOT) && IS_ENABLED(CONFIG_MCUBOOT_CONFIRM_REQUIRE_LINK)
	static int boot_swap_type = -1;
#endif

	if (boot_success_checked || boot_uptime_ms < 60000) {
		return;
	}

#if defined(CONFIG_BOOTLOADER_MCUBOOT)
	if (!boot_is_img_confirmed()) {
#if IS_ENABLED(CONFIG_MCUBOOT_CONFIRM_REQUIRE_LINK)
		if (boot_swap_type < 0) {
			int type = mcuboot_swap_type();

			/* MCUboot can return a positive internal PANIC (0xff) as well
			 * as a negative error. Cache only documented swap states. */
			switch (type) {
			case BOOT_SWAP_TYPE_NONE:
			case BOOT_SWAP_TYPE_TEST:
			case BOOT_SWAP_TYPE_PERM:
			case BOOT_SWAP_TYPE_REVERT:
				boot_swap_type = type;
				break;
			default:
				break;
			}
		}

		/* REVERT is a trial; an unreadable state may be one. Freshly
		 * programmed images and other known states are not revertible. */
		if (boot_swap_type < 0 || boot_swap_type == BOOT_SWAP_TYPE_REVERT) {
			if (boot_uptime_ms >= CONFIG_MCUBOOT_CONFIRM_LINK_DEADLINE_MS) {
				LOG_ERR("Trial image unconfirmed at deadline; rebooting");
				wait_for_logging();
				sys_reboot(SYS_REBOOT_COLD);
				return;
			}
			struct led_connection_facts link = {0};
			esb_led_connection_facts(&link);
			if (!link.healthy) {
				return;
			}
		}
#endif
		int err = boot_write_img_confirmed();
		if (err) {
			LOG_ERR_RATELIMIT("Failed to confirm MCUboot image: %d", err);
			return;
		}
		LOG_INF("MCUboot test image confirmed");
	}
#endif
	watchdog_mark_boot_success();
	boot_success_checked = true;
}

static uint32_t power_idle_wait_ms(int64_t now_ms, int64_t next_sample_ms, bool plug_debouncing)
{
	int64_t wait_ms = 500;
	if (next_sample_ms - now_ms < wait_ms) {
		wait_ms = next_sample_ms - now_ms;
	}
	if (plug_debouncing && wait_ms > 100) {
		wait_ms = 100;
	}
	k_mutex_lock(&power_plan_lock, K_FOREVER);
	if (wom_planned) {
		int64_t wom_wait = wom_commit_at > now_ms ? wom_commit_at - now_ms : 100;
		if (wom_wait < wait_ms) {
			wait_ms = wom_wait;
		}
		if (wait_ms > 100) {
			wait_ms = 100;
		}
	}
	k_mutex_unlock(&power_plan_lock);
	return wait_ms > 0 ? (uint32_t)wait_ms : 1U;
}

static void power_thread(void)
{
	static bool ota_gpregret_logged = false;
	int battery_mV = 0;
	int16_t battery_pptt = -1;
	int64_t next_battery_sample_ms = 0;
	uint8_t last_battery_inputs = 0;
#if DT_NODE_HAS_STATUS(DT_NODELABEL(pmic_charger), okay)
	bool cached_charging = false;
	bool cached_charged = false;
	bool cached_charger_plugged = false;
	int cached_charger_state_err = 0;
#elif DT_NODE_HAS_PROP(ZEPHYR_USER_NODE, stat_gpios)
	int64_t next_stat_sample_ms = 0;
	bool cached_stat_charging = false;
	bool cached_stat_charged = false;
	int cached_stat_err = -EAGAIN;
#endif
#if CONFIG_SENSOR_TCAL_HEATED
#if DT_NODE_HAS_PROP(ZEPHYR_USER_NODE, plug_gpios)
	int plug_err = gpio_is_ready_dt(&heater_plug)
		? gpio_pin_configure_dt(&heater_plug, GPIO_INPUT) : -ENODEV;
	atomic_set(&heater_plug_ready, plug_err == 0);
	if (plug_err) {
		LOG_ERR("Heater external-power input unavailable: %d", plug_err);
	}
#endif
#endif

	/* Register power thread with watchdog (watchdog is initialized via SYS_INIT) */
	if (watchdog_register_thread(WDT_CHANNEL_POWER, 0) < 0) {
		LOG_ERR("Power watchdog registration failed");
		sys_reboot(SYS_REBOOT_COLD);
		return;
	}

#define UART0_IS_CHOSEN(prop) COND_CODE_1(DT_HAS_CHOSEN(prop), \
	(DT_SAME_NODE(DT_NODELABEL(uart0), DT_CHOSEN(prop))), (0))
#if DT_NODE_HAS_STATUS_OKAY(DT_NODELABEL(uart0)) && \
	!UART0_IS_CHOSEN(zephyr_console) && !UART0_IS_CHOSEN(zephyr_shell_uart)
	pm_device_action_run(DEVICE_DT_GET(DT_NODELABEL(uart0)), PM_DEVICE_ACTION_SUSPEND);
#endif
#undef UART0_IS_CHOSEN

	while (1)
	{
		/* Log OTA RAM engine GPREGRET once, after USB console is ready (~5s) */
		if (!ota_gpregret_logged && system_uptime_since_boot_ms() > 5000) {
			ota_gpregret_logged = true;
			uint8_t gp = watchdog_get_ota_gpregret();
			if (gp == 0xDE) {
				LOG_INF("OTA RAM engine completed (GPREGRET=0x%02X)", gp);
			} else if (gp >= 0xD0 && gp < 0xDE) {
				LOG_WRN("OTA RAM engine GPREGRET=0x%02X (last stage before reset)", gp);
			}
		}

		power_check_boot_success(system_uptime_since_boot_ms());

		power_service_requests();

		bool docked = dock_read();
		bool charging = false, charged = false;
		bool charger_plugged = false;
#ifdef POWER_USBREGSTATUS_VBUSDETECT_Msk
		bool usb_plugged = NRF_POWER->USBREGSTATUS & POWER_USBREGSTATUS_VBUSDETECT_Msk;
#else
		bool usb_plugged = false;
#endif
		int64_t now_ms = k_uptime_get();
		uint8_t battery_inputs = usb_plugged | (docked << 1) | (test_mode_get() << 2);
#if CONFIG_SENSOR_TCAL_HEATED
		bool heater_external = heater_external_power_present();
		battery_inputs |= (heater_external << 3) | (sensor_tcal_heated_busy() << 4);
#endif
#if !DT_NODE_HAS_STATUS(DT_NODELABEL(pmic_charger), okay)
#if DT_NODE_HAS_PROP(ZEPHYR_USER_NODE, stat_gpios)
		bool stat_due = now_ms >= next_stat_sample_ms
			|| next_battery_sample_ms == 0
			|| usb_plugged
			|| cached_stat_charging || cached_stat_charged
			|| cached_stat_err != 0;
		if (stat_due) {
			cached_stat_charging = false;
			cached_stat_charged = false;
			cached_stat_err = sys_charger_snapshot(&cached_stat_charging, &cached_stat_charged);
			next_stat_sample_ms = now_ms + 500;
		}
		int charger_state_err = cached_stat_err;
		charging = cached_stat_charging;
		charged = cached_stat_charged;
#else
		int charger_state_err = sys_charger_snapshot(&charging, &charged);
#endif
		/* A partial GPIO read can still provide presence and ADC edge evidence. */
		bool raw_charging = charger_state_err ? chg_read() : charging;
		bool raw_charged = charger_state_err ? stby_read() : charged;
		charger_plugged = raw_charging || raw_charged;
		bool charger_unknown = charger_state_err != 0 && charger_state_err != -ENOTSUP;
		battery_inputs |= (raw_charging << 5) | (raw_charged << 6) | (charger_unknown << 7);
#endif
		bool fresh_battery_sample = now_ms >= next_battery_sample_ms
			|| battery_inputs != last_battery_inputs;
		if (fresh_battery_sample)
		{
			last_battery_inputs = battery_inputs;
			battery_pptt = read_batt_mV(&battery_mV);
			if (battery_pptt < 0)
				LOG_ERR("Failed to read battery voltage: %d", battery_pptt);
#if DT_NODE_HAS_STATUS(DT_NODELABEL(pmic_charger), okay)
			cached_charger_plugged = false;
			cached_charging = false;
			cached_charged = false;
			cached_charger_state_err = battery_charger_snapshot(
				battery_pptt >= 0, &cached_charger_plugged, &cached_charging, &cached_charged);
#endif
		}
#if DT_NODE_HAS_STATUS(DT_NODELABEL(pmic_charger), okay)
		int charger_state_err = cached_charger_state_err;
		charger_plugged = cached_charger_plugged;
		charging = cached_charging;
		charged = cached_charged;
#endif
		if (charger_state_err) {
			charging = false;
			charged = false;
			if (charger_state_err != -ENOTSUP && charger_state_err != -EAGAIN) {
				LOG_WRN("Failed to read charger state: %d", charger_state_err);
			}
		}
		bool battery_pptt_valid = power_battery_pptt_is_valid(battery_pptt);

		bool abnormal_reading = battery_mV < 100 || battery_mV > 6000;
		bool battery_available = battery_mV > 1500 && !abnormal_reading; // Keep working without the battery connected, otherwise it is obviously too dead to boot system
		// Separate detection of vin
		bool next_plugged = __atomic_load_n(&plugged, __ATOMIC_RELAXED);
		if (!next_plugged && battery_mV > 4300 && !abnormal_reading)
			next_plugged = true;
		else if ((next_plugged && battery_mV <= 4250) || abnormal_reading)
			next_plugged = false;
		__atomic_store_n(&plugged, next_plugged, __ATOMIC_RELEASE);
		bool raw_device_plugged = charging || charged || next_plugged || usb_plugged || charger_plugged;
#if CONFIG_SENSOR_TCAL_HEATED
		raw_device_plugged = raw_device_plugged || heater_external;
#endif
		bool plug_state_debouncing = power_battery_update_plugged_state(raw_device_plugged, now_ms);
		bool plug_signal_settling = power_battery_plug_signal_settling(plug_state_debouncing, now_ms);
		int32_t average_pptt = power_battery_average_pptt();
		bool battery_discharged = !plug_signal_settling && battery_available
			&& (average_pptt >= 0 ? average_pptt : battery_pptt) == 0;

		bool device_plugged = power_battery_device_plugged();
		bool device_charged = device_plugged && charged;

		if (!power_init)
		{
			// log battery state once
			if (battery_available)
				LOG_INF("Battery %u%% (%d mV)", battery_pptt / 100, battery_mV);
			else
				LOG_INF("Battery not available (%d mV)", battery_mV);
			if (abnormal_reading)
			{
				LOG_ERR("Battery voltage reading is abnormal");
				set_status(SYS_STATUS_SYSTEM_ERROR, true);
			}
			set_regulator(SYS_REGULATOR_DCDC); // Switch to DCDC
			__atomic_store_n(&power_init, true, __ATOMIC_RELEASE);
			k_event_post(&power_init_event, 1U);
		}

		if ((battery_discharged && !device_plugged) || docked)
		{
			if (battery_discharged)
			{
				LOG_WRN("Discharged battery");
				sys_update_battery_tracker(0, device_plugged);
			}
			sys_battery_dock_system_off();
		}

		if (fresh_battery_sample) {
			power_battery_feed_and_track(battery_pptt_valid, plug_signal_settling, battery_pptt,
						     battery_available, battery_mV);
			/* PMIC charger status requires a fresh voltage fetch every 500 ms. */
			bool steady = !DT_NODE_HAS_STATUS(DT_NODELABEL(pmic_charger), okay)
				&& !battery_inputs && !device_plugged && !plug_signal_settling
				&& battery_available && battery_pptt_valid && !battery_discharged
				&& power_battery_filter_stable();
			/* Leave headroom below the tracker's 5 s confirmation gap. */
			next_battery_sample_ms = now_ms + (steady ? 4500 : 500);
		}

		power_battery_publish_runtime(battery_available, now_ms);

		int16_t calibrated_battery_pptt = power_battery_calibrated_pptt();
		connection_update_battery(
			battery_available,
			device_plugged,
			device_plugged && charging,
			device_charged,
			calibrated_battery_pptt >= 0 ? (uint32_t)calibrated_battery_pptt : 0,
			battery_mV
		);

		enum led_power_state led_power = LED_POWER_BATTERY;
		if (device_plugged) {
			if (charging) {
				led_power = LED_POWER_CHARGING;
			} else if (device_charged) {
				led_power = LED_POWER_CHARGED;
			} else {
				led_power = LED_POWER_EXTERNAL_UNKNOWN;
			}
		}
		led_power_publish(led_power, power_battery_is_low());

		/* Feed watchdog at end of each loop iteration */
		watchdog_feed(WDT_CHANNEL_POWER);

		int64_t next_poll_ms = next_battery_sample_ms;
#if !DT_NODE_HAS_STATUS(DT_NODELABEL(pmic_charger), okay) && DT_NODE_HAS_PROP(ZEPHYR_USER_NODE, stat_gpios)
		if (next_stat_sample_ms < next_poll_ms)
			next_poll_ms = next_stat_sample_ms;
#endif
		if (k_sem_take(&power_wake_sem,
			K_MSEC(power_idle_wait_ms(k_uptime_get(), next_poll_ms, plug_state_debouncing))) == 0) {
			next_battery_sample_ms = 0;
		}
	}
}
