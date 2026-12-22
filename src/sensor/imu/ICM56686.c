#include <errno.h>
#include <math.h>
#include <string.h>

#include <hal/nrf_gpio.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include "ICM56686.h"
#include "icm_hires.h"
#include "sensor/sensor_none.h"

LOG_MODULE_REGISTER(ICM56686, LOG_LEVEL_INF);

/* Keep the reset big-endian FIFO format used by the shared high-resolution decoder. */
enum {
	ACCEL_DATA = 0x00, GYRO_DATA = 0x06, TEMP_DATA = 0x0c,
	PWR_MGMT0 = 0x14, FIFO_COUNT = 0x16, FIFO_DATA = 0x18,
	INT1_CONFIG0 = 0x1a, INT1_CONFIG1 = 0x1b, INT1_CONFIG2 = 0x1c, INT1_STATUS0 = 0x1d,
	ACCEL_CONFIG0 = 0x1f, GYRO_CONFIG0 = 0x20,
	FIFO_CONFIG0 = 0x21, FIFO_CONFIG1 = 0x22, FIFO_CONFIG3 = 0x25, FIFO_CONFIG4 = 0x26,
	TMST_WOM_CONFIG = 0x27, RTC_CONFIG = 0x2a, PAD_OVERRIDE = 0x35,
	WHO_AM_I = 0x72, IREG_ADDR = 0x7c, IREG_DATA = 0x7e, REG_MISC2 = 0x7f,
	SMC_CONTROL_0 = 0xa258, SREG_CTRL = 0xa260, WOM_X_THR = 0xa277,
	GYRO_SRC = 0xa49a, GYRO_LPF = 0xa49e, ACCEL_SRC = 0xa56d, ACCEL_LP_AVG = 0xa56e, ACCEL_LPF = 0xa570,
};

#define IMU SENSOR_INTERFACE_DEV_IMU
#define INT_LOW ((NRF_GPIO_PIN_PULLUP << 4) | NRF_GPIO_PIN_SENSE_LOW)
#define FIFO_DEPTH_MAX 0x0f
#define FIFO_HIRES_AG 0x0e
#define FIFO_STOP_ON_FULL 0x80
#define TIMESTAMP_US 16

static float clock_scale = 1.0f;
static uint8_t last_accel, last_gyro, last_power = 0xff;
static int16_t fifo_temp = INT16_MIN;
static uint16_t last_timestamp, max_gyro_ticks;
static bool timestamp_valid;

static uint16_t be16(const uint8_t *bytes)
{
	return (uint16_t)bytes[0] << 8 | bytes[1];
}

static int write_ireg(uint16_t reg, uint8_t value)
{
	/* Address and DATA in one burst suppress the indirect read prefetch. */
	uint8_t buf[] = {reg >> 8, reg & 0xff, value};
	int err = ssi_burst_write(IMU, IREG_ADDR, buf, sizeof(buf));
	k_busy_wait(4);
	return err;
}

static int update_ireg(uint16_t reg, uint8_t mask, uint8_t value)
{
	uint8_t addr[] = {reg >> 8, reg & 0xff};
	int err = ssi_burst_write(IMU, IREG_ADDR, addr, sizeof(addr));
	if (err) {
		return err;
	}
	k_busy_wait(4);
	uint8_t current;
	err = ssi_reg_read_byte(IMU, IREG_DATA, &current);
	k_busy_wait(4);
	if (err) {
		return err;
	}
	return write_ireg(reg, (current & ~mask) | value);
}

static int icm56_shutdown(void)
{
	last_power = 0xff;
	fifo_temp = INT16_MIN;
	timestamp_valid = false;
	int err = ssi_reg_write_byte(IMU, REG_MISC2, 0x02);
	if (err) {
		return err;
	}
	k_msleep(2);
	uint8_t status;
	err = ssi_reg_read_byte(IMU, INT1_STATUS0, &status);
	if (err) {
		return err;
	}
	return (status & 0x80) ? 0 : -EIO;
}

static void icm56_update_fs(float accel, float gyro, float *actual_accel, float *actual_gyro)
{
	ARG_UNUSED(accel);
	ARG_UNUSED(gyro);
	*actual_accel = 32;
	*actual_gyro = 4000;
}

static uint8_t select_odr(float period, float *actual)
{
	if (period <= 0 || period == INFINITY) {
		*actual = 0;
		return 0;
	}
	/* Low-noise rates halve at each code, from 6400 Hz down to 12.5 Hz. */
	float interval = 1.0f / (6400.0f * clock_scale);
	uint8_t code = 3;
	while (code < 12 && interval * 2 <= period) {
		interval *= 2;
		code++;
	}
	*actual = interval;
	return code;
}

static int icm56_update_odr(float accel, float gyro, float *actual_accel, float *actual_gyro)
{
	uint8_t a = select_odr(accel, actual_accel);
	uint8_t g = select_odr(gyro, actual_gyro);
	uint8_t power = (a ? 0x03 : 0) | (g ? 0x0c : gyro == INFINITY ? 0x04 : 0);
	if (last_power == power && last_accel == a && last_gyro == g) {
		return 0;
	}

	int err = 0;
	if (a) {
		err = ssi_reg_write_byte(IMU, ACCEL_CONFIG0, a);
	}
	if (!err && g) {
		err = ssi_reg_write_byte(IMU, GYRO_CONFIG0, g);
	}
	if (!err && last_power != power) {
		err = ssi_reg_write_byte(IMU, PWR_MGMT0, power);
		k_busy_wait(250);
	}
	timestamp_valid = false;
	if (err) {
		last_power = 0xff;
		return err;
	}
	last_accel = a;
	last_gyro = g;
	last_power = power;
	max_gyro_ticks = (uint16_t)(*actual_gyro * (1500000.0f / TIMESTAMP_US));
	return 0;
}

static int fifo_count(uint16_t *count)
{
	/* The first count can be stale in stop-on-full mode. */
	uint8_t raw[2];
	for (int i = 0; i < 2; i++) {
		int err = ssi_burst_read(IMU, FIFO_COUNT, raw, sizeof(raw));
		if (err) {
			return err;
		}
	}
	*count = be16(raw);
	return 0;
}

static int start_sampling(float clock_hz, float accel, float gyro, float *actual_accel, float *actual_gyro)
{
	/* CLKIN requires the interpolator and prefilter on both paths. */
	static const struct { uint16_t reg; uint8_t mask, value; } fields[] = {
		{SREG_CTRL, 0x0b, 0x0a},    /* Big-endian, 20-bit, invalid markers enabled */
		{SMC_CONTROL_0, 0x03, 0x01}, /* Timestamp, no FSYNC */
		{GYRO_SRC, 0x0c, 0x08}, {ACCEL_SRC, 0x03, 0x02},
		{GYRO_LPF, 0x70, 0x10}, {ACCEL_LPF, 0x17, 0x01}, /* ODR/4 */
	};
	for (size_t i = 0; i < ARRAY_SIZE(fields); i++) {
		int err = update_ireg(fields[i].reg, fields[i].mask, fields[i].value);
		if (err) {
			return err;
		}
	}
	if (clock_hz > 0) {
		int err = ssi_reg_write_byte(IMU, PAD_OVERRIDE, 0x06);
		if (err) {
			return err;
		}
		err = ssi_reg_update_byte(IMU, RTC_CONFIG, 0x20, 0x20);
		if (err) {
			return err;
		}
	}

	/* FIFO format and depth are writable only before the sensors start. */
	static const uint8_t setup[][2] = {
		{INT1_CONFIG2, 0x00}, {TMST_WOM_CONFIG, 0x20}, /* Active low pulse, absolute 16 us timestamps */
		{FIFO_CONFIG0, FIFO_DEPTH_MAX}, {FIFO_CONFIG4, 0x01}, {FIFO_CONFIG3, FIFO_HIRES_AG},
	};
	for (size_t i = 0; i < ARRAY_SIZE(setup); i++) {
		int err = ssi_reg_write_byte(IMU, setup[i][0], setup[i][1]);
		if (err) {
			return err;
		}
	}
	clock_scale = clock_hz > 0 ? clock_hz / 32000.0f : 1.0f;
	last_power = 0xff;
	fifo_temp = INT16_MIN;
	int err = icm56_update_odr(accel, gyro, actual_accel, actual_gyro);
	if (err) {
		return err;
	}
	err = ssi_reg_write_byte(IMU, FIFO_CONFIG0, FIFO_STOP_ON_FULL | FIFO_DEPTH_MAX);
	if (err) {
		return err;
	}
	return ssi_reg_write_byte(IMU, FIFO_CONFIG3, FIFO_HIRES_AG | 0x01);
}

static int icm56_init(float clock_hz, float accel, float gyro, float *actual_accel, float *actual_gyro)
{
	sensor_interface_spi_configure(IMU, MHZ(16), 0);
	uint8_t id;
	int err = ssi_reg_read_byte(IMU, WHO_AM_I, &id);
	if (err) {
		return err;
	}
	if (id != 0x08) {
		return -ENODEV;
	}
	err = start_sampling(clock_hz, accel, gyro, actual_accel, actual_gyro);
	if (err || clock_hz <= 0 || (!*actual_accel && !*actual_gyro)) {
		return err;
	}
	/* Allow startup plus a full sample period before declaring CLKIN absent. */
	float interval = MIN(*actual_accel, *actual_gyro);
	if (!interval) {
		interval = MAX(*actual_accel, *actual_gyro);
	}
	for (int i = 0; i < 2; i++) {
		k_msleep(i == 0 ? 6 : 35 + (int)(interval * 1000));
		uint16_t count;
		err = fifo_count(&count);
		if (err || count) {
			return err ? err : SENSOR_IMU_CLOCK_EXTERNAL;
		}
	}
	LOG_WRN("No FIFO samples with CLKIN, switching to the internal clock");
	err = icm56_shutdown();
	if (err) {
		return err;
	}
	return start_sampling(0, accel, gyro, actual_accel, actual_gyro);
}

static bool hires_header(uint8_t header)
{
	return (header & 0xfc) == 0x78;
}

static uint16_t icm56_fifo_read(uint8_t *data, uint16_t capacity)
{
	fifo_temp = INT16_MIN;
	uint16_t count;
	if (capacity < ICM_HIRES_PACKET_SIZE || fifo_count(&count) || !count) {
		return 0;
	}
	count = MIN(count, capacity / ICM_HIRES_PACKET_SIZE);
	if (ssi_burst_read_interval(IMU, FIFO_DATA, data, count * ICM_HIRES_PACKET_SIZE, ICM_HIRES_PACKET_SIZE)) {
		timestamp_valid = false;
		sensor_gyro_report_discontinuity();
		return 0;
	}
	for (uint16_t i = count; i && fifo_temp == INT16_MIN; i--) {
		const uint8_t *packet = data + (i - 1) * ICM_HIRES_PACKET_SIZE;
		if (hires_header(packet[0])) {
			fifo_temp = (int16_t)be16(packet + 13);
		}
	}
	return count;
}

static int icm56_fifo_process(uint16_t index, uint8_t *data, float a[3], float g[3])
{
	const uint8_t *packet = data + index * ICM_HIRES_PACKET_SIZE;
	if (!hires_header(packet[0])) {
		timestamp_valid = false;
		sensor_gyro_report_discontinuity();
		return 0;
	}
	if (packet[0] & 0x03) {
		timestamp_valid = false;
	}
	int channels = icm_hires_decode(packet, 32.0f / 0x1p31f, 4000.0f / 0x1p31f, a, g);
	if (channels & SENSOR_FIFO_GYRO) {
		uint16_t timestamp = be16(packet + 15);
		if (timestamp_valid && max_gyro_ticks && (uint16_t)(timestamp - last_timestamp) > max_gyro_ticks) {
			sensor_gyro_report_discontinuity();
		}
		last_timestamp = timestamp;
		timestamp_valid = true;
	}
	return channels;
}

static void read_vector(uint8_t reg, float scale, float out[3])
{
	uint8_t raw[6];
	if (ssi_burst_read(IMU, reg, raw, sizeof(raw))) {
		memset(out, 0, 3 * sizeof(*out));
		return;
	}
	for (int i = 0; i < 3; i++) {
		out[i] = (float)(int16_t)be16(raw + 2 * i) * scale;
	}
}

static void icm56_accel_read(float a[3])
{
	read_vector(ACCEL_DATA, 32.0f / 32768.0f, a);
}

static void icm56_gyro_read(float g[3])
{
	read_vector(GYRO_DATA, 4000.0f / 32768.0f, g);
}

static float icm56_temp_read(void)
{
	int16_t temp = fifo_temp;
	if (temp == INT16_MIN) {
		uint8_t raw[2];
		if (ssi_burst_read(IMU, TEMP_DATA, raw, sizeof(raw))) {
			return NAN;
		}
		temp = (int16_t)be16(raw);
	}
	return temp == INT16_MIN ? NAN : 25.0f + (float)temp / 128.0f;
}

static uint8_t icm56_setup_drdy(uint16_t threshold)
{
	/* The high byte latches the watermark regardless of sensor data endianness. */
	uint8_t buf[] = {threshold & 0xff, threshold >> 8};
	if (ssi_burst_write(IMU, FIFO_CONFIG1, buf, sizeof(buf)) || ssi_reg_write_byte(IMU, INT1_CONFIG0, 0x02)) {
		return 0;
	}
	return INT_LOW;
}

static uint8_t icm56_setup_wom(void)
{
	/* sensor_shutdown() reset the chip and powered down CLKIN. Use WUOSC. */
	last_power = 0xff;
	if (ssi_reg_write_byte(IMU, ACCEL_CONFIG0, 0x28) || update_ireg(ACCEL_LP_AVG, 0x0f, 0)) {
		return 0xff;
	}
	for (int i = 0; i < 3; i++) {
		if (write_ireg(WOM_X_THR + i, 7)) { /* 7 × 3.9 mg */
			return 0xff;
		}
	}
	if (ssi_reg_write_byte(IMU, PWR_MGMT0, 0x02)) {
		return 0xff;
	}
	k_msleep(10);
	if (ssi_reg_write_byte(IMU, INT1_CONFIG2, 0x00) || ssi_reg_write_byte(IMU, TMST_WOM_CONFIG, 0x18)
		|| ssi_reg_write_byte(IMU, INT1_CONFIG1, 0x0e)) {
		return 0xff;
	}
	return INT_LOW;
}

const sensor_imu_t sensor_imu_icm56686 = {
	.init = icm56_init,
	.shutdown = icm56_shutdown,
	.update_fs = icm56_update_fs,
	.update_odr = icm56_update_odr,
	.fifo_read = icm56_fifo_read,
	.fifo_process = icm56_fifo_process,
	.accel_read = icm56_accel_read,
	.gyro_read = icm56_gyro_read,
	.temp_read = icm56_temp_read,
	.setup_DRDY = icm56_setup_drdy,
	.setup_WOM = icm56_setup_wom,
	.ext_setup = imu_none_ext_setup,
};
