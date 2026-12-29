#include <math.h>
#include <string.h>

#include <zephyr/logging/log.h>
#include <hal/nrf_gpio.h>

#include "LSM6DSO.h"
#include "lsm6dsx_io.h"
#include "lsm6dsx_select.h"
#include "../interface_internal.h"
#include "sensor/sensor_none.h"

#define PACKET_SIZE 7 // Hardware tag byte followed by six payload bytes.
#define LSM6DSO_FIFO_DIFF_HIGH_MASK 0x03
#define LSM6DSO_FIFO_OVR_LATCHED BIT(3)
#define LSM6DSO_FIFO_FULL BIT(5)
#define LSM6DSO_FIFO_OVR BIT(6)

static uint8_t accel_fs = DSO_FS_XL_16G;
static uint8_t gyro_fs = DSO_FS_G_2000DPS;
static float accel_sensitivity = 16.0f / 32768.0f;
static float gyro_sensitivity = 0.070f;
static uint8_t last_accel_mode = 0xff;
static uint8_t last_gyro_sleep_bits = 0xff;
static uint8_t last_accel_odr = 0xff;
static uint8_t last_gyro_odr = DSO_ODR_OFF;
static uint8_t unknown_tag_count;

static float freq_scale = 1; // ODR is scaled by INTERNAL_FREQ_FINE

#define LSM6DSO_UNKNOWN_TAG_RESYNC_THRESHOLD 4

#define LSM6DSO_SHUB_XLDA_TIMEOUT_MS 80
#define LSM6DSO_SHUB_OP_TIMEOUT_MS 20

LOG_MODULE_REGISTER(LSM6DSO, LOG_LEVEL_INF);

int lsm6dso_init(
	float clock_rate,
	float accel_period_s,
	float gyro_period_s,
	float *accel_actual_period_s,
	float *gyro_actual_period_s
)
{
	ARG_UNUSED(clock_rate);
	// setup interface for SPI
	sensor_interface_spi_configure(SENSOR_INTERFACE_DEV_IMU, MHZ(10), 0);
	int err = ssi_reg_write_byte(
		SENSOR_INTERFACE_DEV_IMU,
		LSM6DSO_CTRL3,
		0x74
	); // freeze register until done reading, increment register address during multi-byte access (BDU, IF_INC), INT
	   // H_LACTIVE active low, PP_OD open-drain
	last_accel_odr = 0xff;
	last_gyro_odr = DSO_ODR_OFF;
	unknown_tag_count = 0;
	uint8_t internal_freq_fine;
	int freq_err = ssi_reg_read_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSO_INTERNAL_FREQ_FINE, &internal_freq_fine);
	if (freq_err) {
		return freq_err;
	}
	freq_scale = 1.0f + 0.0015f * (float)(int8_t)internal_freq_fine;
	err |= lsm6dso_update_odr(accel_period_s, gyro_period_s, accel_actual_period_s, gyro_actual_period_s);
	err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSO_FIFO_CTRL4, 0x06); // enable Continuous mode
	return (err < 0 ? err : 0);
}

void lsm6dso_update_fs(float accel_range, float gyro_range, float *accel_actual_range, float *gyro_actual_range)
{
	accel_fs = lsm6dsx_accel_range(&accel_range);
	gyro_fs = lsm6dsx_gyro_range(&gyro_range);

	accel_sensitivity = accel_range / 32768.0f;
	gyro_sensitivity = 35.0f * gyro_range / 1000000.0f;

	*accel_actual_range = accel_range;
	*gyro_actual_range = gyro_range;
}

int lsm6dso_update_odr(
	float accel_period_s,
	float gyro_period_s,
	float *accel_actual_period_s,
	float *gyro_actual_period_s
)
{
	int requested_odr_hz;
	uint8_t accel_mode;
	uint8_t gyro_mode;
	uint8_t accel_odr_bits;
	uint8_t gyro_odr_bits;
	uint8_t gyro_sleep_bits = DSO_OP_MODE_G_AWAKE;

	// Calculate accel
	if (accel_period_s <= 0 || accel_period_s == INFINITY) // off, standby interpreted as off
	{
		// set High perf mode and off odr on XL
		accel_mode = DSO_OP_MODE_XL_HP;
		accel_odr_bits = DSO_ODR_OFF;
		requested_odr_hz = 0;
	} else {
		// set High perf mode and select odr on XL
		accel_mode = DSO_OP_MODE_XL_HP;
		requested_odr_hz = 1 / accel_period_s;
		requested_odr_hz /= freq_scale; // scale by internal freq adjustment
	}

	if (requested_odr_hz == 0) {
		accel_period_s = 0; // off
		accel_odr_bits = DSO_ODR_OFF;
	} else {
		accel_odr_bits = lsm6dsx_select_odr(&accel_period_s, requested_odr_hz);
	}
	accel_period_s /= freq_scale; // scale by internal freq adjustment

	// Calculate gyro
	if (gyro_period_s <= 0) // off
	{
		gyro_mode = DSO_OP_MODE_G_HP;
		gyro_odr_bits = DSO_ODR_OFF;
		requested_odr_hz = 0;
	} else if (gyro_period_s == INFINITY) // sleep
	{
		gyro_mode = DSO_OP_MODE_G_NP;
		gyro_sleep_bits = DSO_OP_MODE_G_SLEEP;
		// SLEEP_G requires a nonzero gyro ODR.
		gyro_odr_bits = last_gyro_odr == DSO_ODR_OFF ? DSO_ODR_12_5Hz : last_gyro_odr;
		requested_odr_hz = -1;         /* not off: skip ODR_OFF overwrite below */
	} else {
		gyro_mode = DSO_OP_MODE_G_HP;
		gyro_odr_bits = 0; // Initialized before the rate-selection branches below.
		requested_odr_hz = 1 / gyro_period_s;
		requested_odr_hz /= freq_scale; // scale by internal freq adjustment
	}

	if (requested_odr_hz == 0) {
		gyro_period_s = 0; // off
		gyro_odr_bits = DSO_ODR_OFF;
	} else if (requested_odr_hz < 0) {
		gyro_period_s = INFINITY;
	} else {
		gyro_odr_bits = lsm6dsx_select_odr(&gyro_period_s, requested_odr_hz);
		if (gyro_odr_bits == DSO_ODR_6_66kHz) {
			gyro_period_s = 1.0 / 6660;
		}
	}
	gyro_period_s /= freq_scale; // scale by internal freq adjustment

	if (last_accel_mode == accel_mode && last_gyro_sleep_bits == gyro_sleep_bits && last_accel_odr == accel_odr_bits
		&& last_gyro_odr == gyro_odr_bits) {
		*accel_actual_period_s = accel_period_s;
		*gyro_actual_period_s = gyro_period_s;
		return 0; /* already configured — success for err|= callers */
	}

	int err = ssi_reg_write_byte(
		SENSOR_INTERFACE_DEV_IMU,
		LSM6DSO_CTRL1,
		accel_odr_bits | accel_fs
	);                                                                              // set accel ODR and FS
	err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSO_CTRL6, accel_mode); // set accelerator perf mode

	err |= ssi_reg_write_byte(
		SENSOR_INTERFACE_DEV_IMU,
		LSM6DSO_CTRL2,
		gyro_odr_bits | gyro_fs
	);                                                                             // set gyro ODR and mode
	err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSO_CTRL7, gyro_mode); // set gyroscope perf mode
	err |= ssi_reg_write_byte(
		SENSOR_INTERFACE_DEV_IMU,
		LSM6DSO_CTRL4,
		gyro_sleep_bits
	); // set gyroscope awake/sleep mode

	err |= ssi_reg_write_byte(
		SENSOR_INTERFACE_DEV_IMU,
		LSM6DSO_FIFO_CTRL3,
		(accel_odr_bits >> 4) | (gyro_sleep_bits ? 0 : gyro_odr_bits)
	); // set accel and gyro batch rate
	if (err) {
		// A partial write may have changed the hardware since the last successful configuration.
		last_accel_mode = 0xff;
		return err;
	}

	last_accel_mode = accel_mode;
	last_gyro_sleep_bits = gyro_sleep_bits;
	last_accel_odr = accel_odr_bits;
	last_gyro_odr = gyro_odr_bits;
	*accel_actual_period_s = accel_period_s;
	*gyro_actual_period_s = gyro_period_s;

	return 0;
}

uint16_t lsm6dso_fifo_read(uint8_t *data, uint16_t capacity_bytes)
{
	uint16_t total_packets = 0;
	uint16_t packet_count = UINT16_MAX;
	while (packet_count > 0 && capacity_bytes >= PACKET_SIZE) {
		uint8_t raw_count[2];
		int err = ssi_burst_read(SENSOR_INTERFACE_DEV_IMU, LSM6DSO_FIFO_STATUS1, &raw_count[0], 2);
		if (err) {
			return total_packets;
		}
		if (raw_count[1] & (LSM6DSO_FIFO_OVR_LATCHED | LSM6DSO_FIFO_OVR)) {
			sensor_gyro_report_discontinuity();
		}
		if (raw_count[1] & LSM6DSO_FIFO_OVR_LATCHED) {
			LOG_WRN("FIFO overrun latched");
		}
		if (raw_count[1] & LSM6DSO_FIFO_FULL) {
			LOG_WRN("FIFO full");
		}
		if (raw_count[1] & LSM6DSO_FIFO_OVR) {
			LOG_WRN("FIFO overrun");
		}
		packet_count = (uint16_t)((raw_count[1] & LSM6DSO_FIFO_DIFF_HIGH_MASK) << 8 | raw_count[0]);
		if (!packet_count) { // nothing to do
			break;
		}
		uint16_t packet_capacity = capacity_bytes / PACKET_SIZE;
		if (packet_count > packet_capacity) {
			LOG_WRN("FIFO read buffer limit reached, %d packets retained in FIFO", packet_count - packet_capacity);
			packet_count = packet_capacity;
		}
		err = ssi_burst_read_interval(
			SENSOR_INTERFACE_DEV_IMU,
			LSM6DSO_FIFO_DATA_OUT_TAG,
			data,
			packet_count * PACKET_SIZE,
			PACKET_SIZE
		);
		if (err) {
			sensor_gyro_report_discontinuity();
			return total_packets;
		}
		data += packet_count * PACKET_SIZE;
		capacity_bytes -= packet_count * PACKET_SIZE;
		total_packets += packet_count;
	}
	return total_packets;
}

uint8_t lsm6dso_setup_WOM(void)
{
	uint8_t who_am_i;
	if (ssi_reg_read_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSO_WHO_AM_I, &who_am_i)
		|| (who_am_i != 0x6C && who_am_i != 0x6B)
		|| ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSO_CTRL2, DSO_ODR_OFF)) {
		return 0xFF;
	}

	if (who_am_i == 0x6C) {
		// XL_ULP_EN requires both sensors off and XL_HM_MODE clear.
		if (ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSO_CTRL1, DSO_ODR_OFF)
			|| ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSO_CTRL6, 0x00)
			|| ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSO_CTRL5, 0x80)) {
			return 0xFF;
		}
	} else if (ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSO_CTRL6, DSO_OP_MODE_XL_NP)) {
		return 0xFF;
	}

	if (ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSO_CTRL1, DSO_ODR_26Hz | DSO_FS_XL_2G)
		|| ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSO_CTRL8, 0xF4) // HP reference, ODR/800
		|| ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSO_TAP_CFG0, 0x10)
		|| ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSO_WAKE_UP_THS, 0x01) // FS/64 = 31.25 mg
		|| ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSO_CTRL3, 0x30)) { // active low, open-drain
		return 0xFF;
	}

	k_msleep(80); // Two samples at 26 Hz.
	uint8_t wake_src;
	if (ssi_reg_read_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSO_WAKE_UP_SRC, &wake_src)
		|| ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSO_TAP_CFG2, 0x80)
		|| ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSO_MD1_CFG, 0x20)
		|| ssi_reg_read_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSO_WAKE_UP_SRC, &wake_src)) {
		return 0xFF;
	}
	return NRF_GPIO_PIN_PULLUP << 4 | NRF_GPIO_PIN_SENSE_LOW;
}

#if CONFIG_SENSOR_USE_MAGNETOMETER
enum {
	DSO_SHUB_MAX_READ = 7,
	DSO_SHUB_SLAVE0_NACK = 0x08,
};
static int lsm6dso_restore_main(int err, enum ssi_reporting reporting)
{
	int restore_err = ssi_reg_write_byte_io(
		SENSOR_INTERFACE_DEV_IMU, LSM6DSO_FUNC_CFG_ACCESS, 0x00, err ? SSI_UNREPORTED : reporting
	);
	return err ? err : restore_err;
}

static int lsm6dso_stop_master(void)
{
	int err = ssi_reg_write_byte_io(SENSOR_INTERFACE_DEV_IMU, LSM6DSO_MASTER_CONFIG, 0x08, SSI_UNREPORTED);
	k_usleep(350);
	return err;
}

static int lsm6dso_stop_and_restore(int err, bool in_hub)
{
	if (!in_hub) {
		int select_err = ssi_reg_write_byte_io(SENSOR_INTERFACE_DEV_IMU, LSM6DSO_FUNC_CFG_ACCESS, 0x40, SSI_UNREPORTED);
		if (select_err) {
			return lsm6dso_restore_main(err ? err : select_err, SSI_UNREPORTED);
		}
	}
	int stop_err = lsm6dso_stop_master();
	return lsm6dso_restore_main(err ? err : stop_err, SSI_UNREPORTED);
}

static int lsm6dso_wait_status(uint8_t reg, uint8_t mask, int timeout_ms, uint8_t *status)
{
	int64_t timeout = k_uptime_get() + timeout_ms;
	*status = 0;
	while (k_uptime_get() < timeout) {
		int err = ssi_reg_read_byte_io(SENSOR_INTERFACE_DEV_IMU, reg, status, SSI_UNREPORTED);
		if (err) {
			return err;
		}
		if (*status & mask) {
			return 0;
		}
	}
	return -1;
}

int lsm6dso_ext_setup(enum sensor_ext_mode mode)
{
	if (mode != SENSOR_EXT_MODE_OFF && mode != SENSOR_EXT_MODE_I2C_PASSTHROUGH
	    && mode != SENSOR_EXT_MODE_I2CM_PROXY) {
		return -1;
	}

	int err = ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSO_FUNC_CFG_ACCESS, 0x40);
	if (!err) {
		err = ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSO_MASTER_CONFIG,
			mode == SENSOR_EXT_MODE_I2C_PASSTHROUGH ? 0x10 : 0x08);
	}
	err = lsm6dso_restore_main(err, SSI_REPORT);
	if (err) {
		return err;
	}
	if (mode != SENSOR_EXT_MODE_I2CM_PROXY) {
		return 0;
	}

	k_usleep(350);
	// One-shot sensor-hub transactions need an accel data-ready trigger.
	err = ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSO_CTRL1, DSO_ODR_208Hz | DSO_FS_XL_8G);
	if (!err) {
		err = ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSO_CTRL6, DSO_OP_MODE_XL_HP);
	}
	if (err) {
		return err;
	}
	k_msleep(5);
	sensor_interface_ext_configure(&sensor_ext_lsm6dso);
	return 0;
}

static int lsm6dso_start_transaction(uint8_t addr, uint8_t sub, uint8_t length, const uint8_t *data)
{
	int err = ssi_reg_write_byte_io(SENSOR_INTERFACE_DEV_IMU, LSM6DSO_FUNC_CFG_ACCESS, 0x40, SSI_UNREPORTED);
	if (err) {
		return lsm6dso_restore_main(err, SSI_UNREPORTED);
	}
	uint8_t slv0[3] = {(addr << 1) | (data == NULL), sub, length};
	err = ssi_burst_write_io(SENSOR_INTERFACE_DEV_IMU, LSM6DSO_SLV0_ADD, slv0, 3, SSI_UNREPORTED);
	if (!err && data != NULL) {
		err = ssi_reg_write_byte_io(SENSOR_INTERFACE_DEV_IMU, LSM6DSO_DATAWRITE_SLV0, *data, SSI_UNREPORTED);
	}
	if (err) {
		return lsm6dso_restore_main(err, SSI_UNREPORTED);
	}
	err = ssi_reg_write_byte_io(SENSOR_INTERFACE_DEV_IMU, LSM6DSO_MASTER_CONFIG, 0x4C, SSI_UNREPORTED);
	if (err) {
		return lsm6dso_stop_and_restore(err, true);
	}
	err = ssi_reg_write_byte_io(SENSOR_INTERFACE_DEV_IMU, LSM6DSO_FUNC_CFG_ACCESS, 0x00, SSI_UNREPORTED);
	if (err) {
		return lsm6dso_stop_and_restore(err, false);
	}
	uint8_t tmp, status;
	err = ssi_reg_read_byte_io(SENSOR_INTERFACE_DEV_IMU, LSM6DSO_OUTX_H_A, &tmp, SSI_UNREPORTED);
	if (!err) {
		err = lsm6dso_wait_status(LSM6DSO_STATUS_REG, 0x01, LSM6DSO_SHUB_XLDA_TIMEOUT_MS, &status);
	}
	return err ? lsm6dso_stop_and_restore(err, false) : 0;
}

int lsm6dso_ext_write(const uint8_t addr, const uint8_t *buf, uint32_t num_bytes)
{
	if (num_bytes != 2) {
		return -1;
	}
	int err = lsm6dso_start_transaction(addr, buf[0], 0, &buf[1]);
	if (err) {
		return err;
	}
	err = ssi_reg_write_byte_io(SENSOR_INTERFACE_DEV_IMU, LSM6DSO_FUNC_CFG_ACCESS, 0x40, SSI_UNREPORTED);
	if (err) {
		return lsm6dso_stop_and_restore(err, false);
	}
	uint8_t status;
	err = lsm6dso_wait_status(LSM6DSO_STATUS_MASTER, 0x80, LSM6DSO_SHUB_OP_TIMEOUT_MS, &status);
	if (!err && (status & DSO_SHUB_SLAVE0_NACK)) {
		err = -1;
	}
	return lsm6dso_stop_and_restore(err, true);
}

int lsm6dso_ext_write_read(const uint8_t addr, const void *write_buf, size_t num_write, void *read_buf, size_t num_read)
{
	if (num_write != 1 || num_read < 1 || num_read > DSO_SHUB_MAX_READ) {
		return -1;
	}
	uint8_t sub_addr = ((const uint8_t *)write_buf)[0];
	int err = lsm6dso_start_transaction(addr, sub_addr, num_read, NULL);
	if (err) {
		goto fail;
	}
	uint8_t status;
	err = lsm6dso_wait_status(LSM6DSO_STATUS_MASTER_MAINPAGE, 0x01, LSM6DSO_SHUB_OP_TIMEOUT_MS, &status);
	if (err) {
		err = lsm6dso_stop_and_restore(err, false);
		goto fail;
	}
	err = ssi_reg_write_byte_io(SENSOR_INTERFACE_DEV_IMU, LSM6DSO_FUNC_CFG_ACCESS, 0x40, SSI_UNREPORTED);
	if (err) {
		err = lsm6dso_stop_and_restore(err, false);
		goto fail;
	}
	err = ssi_reg_read_byte_io(SENSOR_INTERFACE_DEV_IMU, LSM6DSO_STATUS_MASTER, &status, SSI_UNREPORTED);
	if (!err && (status & DSO_SHUB_SLAVE0_NACK)) {
		err = -1;
	}
	if (err) {
		err = lsm6dso_stop_and_restore(err, true);
		goto fail;
	}
	err = lsm6dso_stop_master();
	if (!err) {
		err = ssi_burst_read_io(SENSOR_INTERFACE_DEV_IMU, LSM6DSO_SENSOR_HUB_1, read_buf, num_read, SSI_UNREPORTED);
	}
	err = lsm6dso_restore_main(err, SSI_UNREPORTED);
	if (!err) {
		return 0;
	}
fail:
	memset(read_buf, 0, num_read);
	return err;
}
#endif

static int lsm6dso_shutdown(void)
{
#if CONFIG_SENSOR_USE_MAGNETOMETER
	lsm6dso_stop_and_restore(0, false);
#endif
	last_accel_odr = 0xff;
	last_gyro_odr = DSO_ODR_OFF;
	last_accel_mode = 0xff;
	last_gyro_sleep_bits = 0xff;
	unknown_tag_count = 0;
	return lsm6dsx_reset();
}

static void lsm6dso_accel_read(float a[3])
{
	lsm6dsx_read_vector(LSM6DSX_OUTX_L_A, accel_sensitivity, false, a);
}

static void lsm6dso_gyro_read(float g[3])
{
	lsm6dsx_read_vector(LSM6DSX_OUTX_L_G, gyro_sensitivity, false, g);
}

static uint8_t lsm6dso_setup_DRDY(uint16_t threshold)
{
	uint8_t gyro_odr = last_gyro_sleep_bits == DSO_OP_MODE_G_AWAKE ? last_gyro_odr : 0;
	return lsm6dsx_setup_drdy(threshold, last_accel_odr, gyro_odr)
		? NRF_GPIO_PIN_PULLUP << 4 | NRF_GPIO_PIN_SENSE_LOW : 0;
}

static int lsm6dso_fifo_process(uint16_t index, uint8_t *data, float a[3], float g[3])
{
	const uint8_t *packet = data + index * PACKET_SIZE;
	int result = lsm6dsx_decode_tagged_fifo(packet, accel_sensitivity, gyro_sensitivity, false, a, g);
	if (result >= 0) {
		unknown_tag_count = 0;
		return result;
	}

	unknown_tag_count++;
	LOG_DBG("Skipping FIFO packet with tag 0x%02X (unknown_count=%u)", packet[0] >> 3, unknown_tag_count);
	if (unknown_tag_count >= LSM6DSO_UNKNOWN_TAG_RESYNC_THRESHOLD) {
		sensor_gyro_report_discontinuity();
		ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSO_FIFO_CTRL4, 0x00);
		k_usleep(350);
		ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSO_FIFO_CTRL4, 0x06);
		k_usleep(350);
		unknown_tag_count = 0;
	}
	return 0;
}

const sensor_imu_t sensor_imu_lsm6dso = {
	*lsm6dso_init,
	*lsm6dso_shutdown,

	*lsm6dso_update_fs,
	*lsm6dso_update_odr,

	*lsm6dso_fifo_read,
	*lsm6dso_fifo_process,
	*lsm6dso_accel_read,
	*lsm6dso_gyro_read,
	*lsm6dsx_temp_read,

	*lsm6dso_setup_DRDY,
	*lsm6dso_setup_WOM,

#if CONFIG_SENSOR_USE_MAGNETOMETER
	.ext_setup = lsm6dso_ext_setup,
#else
	.ext_setup = NULL,
#endif
	.temp_reg_read = true,
};

#if CONFIG_SENSOR_USE_MAGNETOMETER
const sensor_ext_ssi_t sensor_ext_lsm6dso = {
	.ext_write = lsm6dso_ext_write,
	.ext_write_read = lsm6dso_ext_write_read,
	.ext_burst = DSO_SHUB_MAX_READ,
	.ext_set_prefetch = NULL,
};
#endif
