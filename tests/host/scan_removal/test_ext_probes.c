#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "sensor/interface_internal.h"
#include "sensor/mag/ICT153xx.h"
#include "sensor/scan_ext.h"
#include "sensor/sensors_enum.h"
#include <zephyr/logging/log.h>

#if defined(PROBE_DSO)
#include "sensor/imu/LSM6DSO.h"
#define main existing_driver_tests_main
#include "../sensor_drivers/test_lsm6dso.c"
#undef main
static unsigned probe_gyro_losses;
void sensor_gyro_report_discontinuity(void) { probe_gyro_losses++; }
#elif defined(PROBE_DSV)
#define main existing_driver_tests_main
#include "../sensor_drivers/test_lsm6dsv.c"
#undef main
#else
#include "sensor/imu/ICM45686.h"

/* Adapt the ICM model's register handlers without replacing production SSI. */
#define ssi_burst_read model_ssi_burst_read
#define ssi_burst_write model_ssi_burst_write
#define ssi_reg_read_byte model_ssi_reg_read_byte
#define ssi_reg_write_byte model_ssi_reg_write_byte
#define ssi_reg_update_byte model_ssi_reg_update_byte
#define ssi_burst_read_interval model_ssi_burst_read_interval
#define ssi_burst_read_io model_ssi_burst_read_io
#define ssi_burst_write_io model_ssi_burst_write_io
#define ssi_reg_read_byte_io model_ssi_reg_read_byte_io
#define ssi_reg_write_byte_io model_ssi_reg_write_byte_io
#define sensor_interface_spi_configure model_sensor_interface_spi_configure
#define sensor_interface_ext_configure model_sensor_interface_ext_configure
#define sensor_interface_ext_get model_sensor_interface_ext_get
#define main existing_driver_tests_main
#include "../sensor_drivers/test_icm45686.c"
#undef main
#undef sensor_interface_ext_get
#undef sensor_interface_ext_configure
#undef sensor_interface_spi_configure
#undef ssi_reg_write_byte_io
#undef ssi_reg_read_byte_io
#undef ssi_burst_write_io
#undef ssi_burst_read_io
#undef ssi_burst_read_interval
#undef ssi_reg_update_byte
#undef ssi_reg_write_byte
#undef ssi_reg_read_byte
#undef ssi_burst_write
#undef ssi_burst_read
#endif

#if !defined(PROBE_DSO)
static struct spi_dt_spec imu_spi;

int spi_transceive_dt(const struct spi_dt_spec *spec, const struct spi_buf_set *tx,
	const struct spi_buf_set *rx)
{
	assert(spec == &imu_spi && tx && tx->count && tx->buffers[0].len);
	const uint8_t *first = tx->buffers[0].buf;
	uint8_t reg = first[0];
	if (rx) {
		uint8_t *out;
		size_t len;
		assert(tx->count == 1 && (reg & 0x80));
		if (rx->count == 1) {
			assert(tx->buffers[0].len == rx->buffers[0].len && rx->buffers[0].len >= 2);
			out = (uint8_t *)rx->buffers[0].buf + 1;
			len = rx->buffers[0].len - 1;
		} else {
			assert(tx->buffers[0].len == 1 && rx->count == 2 && rx->buffers[0].len == 1);
			out = rx->buffers[1].buf;
			len = rx->buffers[1].len;
		}
		reg &= 0x7f;
#if defined(PROBE_DSV)
		return model_read_registers(reg, out, len);
#else
		return len == 1 ? model_ssi_reg_read_byte(SENSOR_INTERFACE_DEV_IMU, reg, out)
			: model_ssi_burst_read(SENSOR_INTERFACE_DEV_IMU, reg, out, len);
#endif
	}
	assert(!(reg & 0x80));
	const uint8_t *data;
	size_t len;
	if (tx->count == 1) {
		assert(tx->buffers[0].len >= 2);
		data = first + 1;
		len = tx->buffers[0].len - 1;
	} else {
		assert(tx->count == 2 && tx->buffers[0].len == 1);
		data = tx->buffers[1].buf;
		len = tx->buffers[1].len;
	}
#if defined(PROBE_DSV)
	return model_write_registers(reg, data, len);
#else
	return len == 1 ? model_ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, reg, data[0])
		: model_ssi_burst_write(SENSOR_INTERFACE_DEV_IMU, reg, data, len);
#endif
}
#endif

#if defined(PROBE_ICM)
int i2c_write_dt(const struct i2c_dt_spec *spec, const uint8_t *buf, size_t len)
{
	(void)spec; (void)buf; (void)len;
	assert(false);
	return -ENOTSUP;
}
int i2c_read_dt(const struct i2c_dt_spec *spec, uint8_t *buf, size_t len)
{
	(void)spec; (void)buf; (void)len;
	assert(false);
	return -ENOTSUP;
}
int i2c_write_read_dt(const struct i2c_dt_spec *spec, const void *wr, size_t nw,
	void *rd, size_t nr)
{
	(void)spec; (void)wr; (void)nw; (void)rd; (void)nr;
	assert(false);
	return -ENOTSUP;
}
int i2c_burst_write_dt(const struct i2c_dt_spec *spec, uint8_t reg,
	const uint8_t *buf, size_t len)
{
	(void)spec; (void)reg; (void)buf; (void)len;
	assert(false);
	return -ENOTSUP;
}
#endif

static const struct device spi_controller = {.name = "spi-test"};

struct probe_call {
	uint8_t addr, reg;
	int result;
};
static struct probe_call calls[8];
static unsigned call_count;
static const sensor_ext_ssi_t *real_ext;
static unsigned nack_probe_call;
static uint8_t nack_probe_reg;
static uint8_t fail_probe_reg;
static unsigned fail_bus_probe_call;
static bool unstable_second_identity;

static void set_nack(void);
static void clear_nack(void);
static void inject_nested_failure(void);

static int trace_read(uint8_t addr, const void *write_buf, size_t num_write,
	void *read_buf, size_t num_read)
{
	assert(call_count < sizeof(calls) / sizeof(calls[0]));
	assert(num_write == 1 && num_read == 1);
	struct probe_call *call = &calls[call_count++];
	call->addr = addr;
	call->reg = *(const uint8_t *)write_buf;
	if (fail_probe_reg && call->reg == fail_probe_reg) {
		call->result = -EIO;
		return -EIO;
	}
	if (call_count == fail_bus_probe_call)
		inject_nested_failure();
	if (unstable_second_identity && call_count == 2)
		hw.external[call->reg] ^= 1;
	bool nack = call_count == nack_probe_call || (nack_probe_reg && call->reg == nack_probe_reg);
	if (nack)
		set_nack();
	call->result = real_ext->ext_write_read(addr, write_buf, num_write, read_buf, num_read);
	if (nack)
		clear_nack();
	return call->result;
}

static void prepare(void)
{
#if defined(PROBE_DSO)
	assert(reset_model());
	imu_spi.bus = &spi_controller;
	imu_spi.config.slave = 3;
	probe_gyro_losses = 0;
#else
	memset(&hw, 0, sizeof(hw));
	memset(&imu_spi, 0, sizeof(imu_spi));
	imu_spi.bus = &spi_controller;
	imu_spi.config.slave = 3;
	sensor_interface_register_sensor_imu_spi(&imu_spi);
#if defined(PROBE_DSV)
	hw.latency = 100;
	hw.registers[LSM6DSV_WHO_AM_I] = 0x70;
	assert(lsm_ext_setup(SENSOR_EXT_MODE_I2CM_PROXY) == 0);
#else
	hw.external_address = ICT153XX_I2C_ADDR;
	hw.now = 100000;
	hw.latency = 1;
	hw.duration = 80;
	hw.host[0x72] = 0xe9;
	hw.host[0x20] = 0x20;
	hw.fifo_capacity = ARRAY_SIZE(hw.fifo);
	assert(icm45_ext_setup(SENSOR_EXT_MODE_I2CM_PROXY) == 0);
#endif
#endif
	assert(sensor_interface_register_sensor_mag_ext(ICT153XX_I2C_ADDR, 1, 1) == 0);
	real_ext = sensor_interface_ext_get();
	assert(real_ext && real_ext->ext_write_read);
	hw.external[ICT153XX_MANU_ID] = ICT153XX_MANU_ID_VALUE;
	hw.external[ICT153XX_CHIP_ID] = ICT153XX_CHIP_ID_VALUE;
	host_log_reset();
	call_count = 0;
	nack_probe_call = 0;
	nack_probe_reg = 0;
	fail_probe_reg = 0;
	fail_bus_probe_call = 0;
	unstable_second_identity = false;
}

static int scan(uint8_t target_addr, uint8_t reg, uint8_t expected, int identity,
	uint16_t *addr, uint8_t *selected_reg)
{
	const uint8_t addresses[] = {1, target_addr};
#if defined(PROBE_ICM)
	/* Select the modeled peripheral independently of the driver's programmed address. */
	hw.external_address = addresses[1];
#endif
	const uint8_t registers[] = {1, reg};
	const uint8_t identities[] = {1, expected};
	const int result_ids[] = {identity};
	sensor_ext_ssi_t traced = *real_ext;
	traced.ext_write_read = trace_read;
	*addr = 0;
	*selected_reg = 0xff;
	return sensor_scan_ext(&traced, addr, selected_reg, 1, addresses, registers,
		identities, result_ids);
}

static void inject_nested_failure(void)
{
#if defined(PROBE_DSO)
	hw.fail_call = hw.bus_calls + 1;
#elif defined(PROBE_DSV)
	hw.fail_transaction = hw.transactions + 1;
#else
	fail_on(WRITE, TOP(ICM45686_DEV_PROFILE_0), 0, false);
#endif
}

static unsigned starts(void)
{
#if defined(PROBE_ICM)
	return hw.go_count;
#else
	return hw.starts;
#endif
}

static void expect_quiescent(void)
{
#if defined(PROBE_DSO)
	assert(!hw.master && !hw.bank && !hw.settling);
	assert(hw.cleanup_errors == 0 && hw.protocol_errors == 0 && hw.unexpected_i2c == 0);
	assert(probe_gyro_losses == 0);
#elif defined(PROBE_DSV)
	assert(!hw.master && !hw.bank);
#else
	assert(!hw.busy);
#endif
}

static void set_nack(void)
{
#if defined(PROBE_DSO)
	hw.nack_start = hw.starts + 1;
#elif defined(PROBE_DSV)
	hw.error = NACK;
#else
	hw.nack = 1;
#endif
}

static void clear_nack(void)
{
#if defined(PROBE_DSO)
	hw.nack_start = 0;
#elif defined(PROBE_DSV)
	hw.error = 0;
#else
	hw.nack = 0;
#endif
}

static int nack_error(void)
{
#if defined(PROBE_DSO)
	return -1;
#elif defined(PROBE_DSV)
	return -EIO;
#else
	return -ENXIO;
#endif
}

static int nested_error(void)
{
#if defined(PROBE_DSV)
	return -ENXIO;
#else
	return -EIO;
#endif
}

static int timeout_error(void)
{
#if defined(PROBE_DSO)
	return -1;
#else
	return -ETIMEDOUT;
#endif
}

static void expect_one_runtime_error(int err)
{
	assert(host_log_matches_error("reg_read", "dev=MAG", "bus=EXT",
		"controller=spi-test", 0x1e, 0, err));
}

static void test_absent_and_nested_scan(void)
{
	uint16_t addr;
	uint8_t reg;
	prepare();
	set_nack();
	assert(scan(0x1e, 0x03, 0x42, MAG_LIS3MDL, &addr, &reg) == -1);
	assert(addr == 0xff && reg == 0xff && call_count == 1 && starts() == 1);
	assert(calls[0].addr == 0x1e && calls[0].reg == 0x03 && calls[0].result == nack_error());
	assert(host_log_error_count() == 0);
	expect_quiescent();

	prepare();
	inject_nested_failure();
	assert(scan(0x1e, 0x03, 0x42, MAG_LIS3MDL, &addr, &reg) == -1);
	assert(addr == 0xff && reg == 0xff && call_count == 1 && starts() == 0);
	assert(calls[0].result == nested_error() && host_log_error_count() == 0);
	expect_quiescent();
}

static void test_ict_probe_retry(void)
{
	uint16_t addr;
	uint8_t reg;
	prepare();
	assert(scan(ICT153XX_I2C_ADDR, ICT153XX_MANU_ID, ICT153XX_MANU_ID_VALUE,
		MAG_ICT153XX, &addr, &reg) == MAG_ICT153XX);
	assert(addr == 0x1e && reg == 0x00 && call_count == 3 && starts() == 3);
	assert(calls[0].reg == 0x00 && calls[1].reg == 0x01 && calls[2].reg == 0x00);
	assert(calls[0].result == 0 && calls[1].result == 0 && calls[2].result == 0);
	assert(host_log_error_count() == 0);
	expect_quiescent();

	prepare();
	nack_probe_call = 1;
	assert(scan(ICT153XX_I2C_ADDR, ICT153XX_MANU_ID, ICT153XX_MANU_ID_VALUE,
		MAG_ICT153XX, &addr, &reg) == MAG_ICT153XX);
	assert(addr == 0x1e && reg == 0x00 && call_count == 4 && starts() == 4);
	assert(calls[0].reg == 0x00 && calls[0].result == nack_error());
	assert(calls[1].reg == 0x00 && calls[1].result == 0);
	assert(calls[2].reg == 0x01 && calls[2].result == 0);
	assert(calls[3].reg == 0x00 && calls[3].result == 0);
	assert(host_log_error_count() == 0);
	expect_quiescent();
}

static void test_runtime_failures(void)
{
	uint8_t id;
	prepare();
	inject_nested_failure();
	id = 0xa5;
	assert(ssi_reg_read_byte(SENSOR_INTERFACE_DEV_MAG, 0, &id) == nested_error());
	assert(starts() == 0);
	expect_one_runtime_error(nested_error());
	expect_quiescent();
	assert(ssi_reg_read_byte(SENSOR_INTERFACE_DEV_MAG, 0, &id) == 0 && id == 0xe7);
	assert(starts() == 1 && host_log_error_count() == 1);
	expect_quiescent();

	prepare();
	set_nack();
	id = 0xa5;
	assert(ssi_reg_read_byte(SENSOR_INTERFACE_DEV_MAG, 0, &id) == nack_error());
	assert(starts() == 1);
	expect_one_runtime_error(nack_error());
	expect_quiescent();
	clear_nack();
	assert(ssi_reg_read_byte(SENSOR_INTERFACE_DEV_MAG, 0, &id) == 0 && id == 0xe7);
	assert(starts() == 2 && host_log_error_count() == 1);
	expect_quiescent();

	prepare();
#if defined(PROBE_ICM)
	hw.stuck = true;
#else
	hw.stalled = true;
#endif
	id = 0xa5;
	assert(ssi_reg_read_byte(SENSOR_INTERFACE_DEV_MAG, 0, &id) == timeout_error());
	assert(starts() == 1);
	expect_one_runtime_error(timeout_error());
#if defined(PROBE_ICM)
	assert(hw.busy);
	hw.stuck = false;
	advance(hw.duration);
#else
	expect_quiescent();
	hw.stalled = false;
#endif
	assert(ssi_reg_read_byte(SENSOR_INTERFACE_DEV_MAG, 0, &id) == 0 && id == 0xe7);
	assert(starts() == 2 && host_log_error_count() == 1);
	expect_quiescent();
}

static void expect_qmc_identity_pair(uint8_t target_addr, unsigned bus_starts, int verify_result)
{
	assert(call_count == 2 && starts() == bus_starts);
	assert(calls[0].addr == target_addr && calls[0].reg == 0 && calls[0].result == 0);
	assert(calls[1].addr == target_addr && calls[1].reg == 0 && calls[1].result == verify_result);
	assert(host_log_error_count() == 0);
	expect_quiescent();
}

static void test_ext_pruned_row(void)
{
	const uint8_t addresses[] = {1, 0x0c};
	const uint8_t registers[] = {2, 0x01, 0x00};
	const uint8_t identities[] = {0, 1, 0x90};
	const int result_ids[] = {MAG_QMC6309};
	uint16_t addr = 0x0c;
	uint8_t reg = 0x01;
	prepare();
#if defined(PROBE_ICM)
	hw.external_address = addr;
#endif
	hw.external[0] = 0x90;
	nack_probe_reg = 0x01;
	sensor_ext_ssi_t traced = *real_ext;
	traced.ext_write_read = trace_read;
	assert(sensor_scan_ext(&traced, &addr, &reg, 1, addresses, registers,
		identities, result_ids) == MAG_QMC6309);
	assert(addr == 0x0c && reg == 0);
	expect_qmc_identity_pair(0x0c, 2, 0);
}

static void test_qmc_identity_only(uint8_t target_addr, uint8_t id, int identity)
{
	uint16_t addr;
	uint8_t reg;
	const uint8_t x_low[] = {id, 0x00, 0xff, 0x37};
	for (unsigned i = 0; i < ARRAY_SIZE(x_low); i++) {
		prepare();
		hw.external[0] = id;
		hw.external[1] = x_low[i];
		hw.external[9] = 0xff;
		assert(scan(target_addr, 0, id, identity, &addr, &reg) == identity);
		assert(addr == target_addr && reg == 0);
		expect_qmc_identity_pair(target_addr, 2, 0);
	}

	prepare();
	hw.external[0] = id;
	nack_probe_call = 2;
	assert(scan(target_addr, 0, id, identity, &addr, &reg) == -1);
	assert(addr == 0xff && reg == 0xff);
	expect_qmc_identity_pair(target_addr, 2, nack_error());

	prepare();
	hw.external[0] = id;
	fail_bus_probe_call = 2;
	assert(scan(target_addr, 0, id, identity, &addr, &reg) == -1);
	assert(addr == 0xff && reg == 0xff);
	expect_qmc_identity_pair(target_addr, 1, nested_error());

	prepare();
	hw.external[0] = id;
	unstable_second_identity = true;
	assert(scan(target_addr, 0, id, identity, &addr, &reg) == -1);
	assert(addr == 0xff && reg == 0xff);
	expect_qmc_identity_pair(target_addr, 2, 0);
}

#if defined(PROBE_DSV)
static void test_ssi_group_and_dummy_boundaries(void)
{
	static const uint8_t lengths[] = {8, 9, 12};
	for (unsigned n = 0; n < ARRAY_SIZE(lengths); n++) {
		prepare();
		assert(sensor_interface_ext_set_prefetch(false) == 0);
		for (unsigned i = 0; i < 18; i++)
			hw.external[0x30 + i] = 0x70 + i;
		hw.slot_reads = 0;
		unsigned before = starts();
		uint8_t out[18] = {0};
		assert(ssi_burst_read(SENSOR_INTERFACE_DEV_MAG, 0x30, out, lengths[n]) == 0);
		assert(memcmp(out, hw.external + 0x30, lengths[n]) == 0);
		assert(starts() == before + 1 && hw.slot_reads == 2);
		assert(hw.slot_sub[0] == 0x30 && hw.slot_sub[1] == 0x37);
		assert(hw.slot_len[0] == 7 && hw.slot_len[1] == lengths[n] - 7);
	}
	prepare();
	assert(sensor_interface_ext_set_prefetch(false) == 0);
	hw.dummy_prefix = true;
	for (unsigned i = 0; i < 13; i++)
		hw.external[0x30 + i] = 0x40 + i;
	uint8_t out[13] = {0};
	assert(ssi_burst_read_dummy(SENSOR_INTERFACE_DEV_MAG, 0x30, 2, out, sizeof(out)) == 0);
	assert(memcmp(out, hw.external + 0x30, sizeof(out)) == 0);
	assert(host_log_error_count() == 0);
}
#endif

#if defined(PROBE_ICM)
static void test_icm_frame_fallback(void)
{
	prepare();
	assert(real_ext->ext_read_frame);
	hw.external_dummy_prefix = 2;
	for (unsigned i = 0; i < 16; i++)
		hw.external[0x40 + i] = 0x10 + i;
	uint8_t out[16];
	memset(out, 0xa5, sizeof(out));
	/* In scan mode, a full 15-byte transaction remains synchronous. */
	assert(ssi_burst_read_frame(SENSOR_INTERFACE_DEV_MAG, 0x40, 2, 2, out, 13) == 0);
	expect_sample(out, 0x10, 13);
	assert(out[13] == 0xa5 && hw.go_count == 1 && host_log_error_count() == 0);
	expect_quiescent();

	prepare();
	hw.external_dummy_prefix = 1;
	for (unsigned i = 0; i < 16; i++)
		hw.external[0x40 + i] = 0x30 + i;
	memset(out, 0xa5, sizeof(out));
	/* 16 data bytes plus the dummy cannot fit. The real SSI consumer falls
	 * back to two reads at whole-word boundaries, each with its own dummy. */
	assert(ssi_burst_read_frame(SENSOR_INTERFACE_DEV_MAG, 0x40, 1, 2, out, sizeof(out)) == 0);
	expect_sample(out, 0x30, sizeof(out));
	assert(hw.go_count == 2 && host_log_error_count() == 0);
	expect_quiescent();

	prepare();
	initialize(); /* Runtime mode permits periodic read-ahead. */
	set_sample(0x20);
	assert(ssi_burst_read_frame(SENSOR_INTERFACE_DEV_MAG, 0x08, 0, 1, out, 3) == -EAGAIN);
	assert(host_log_error_count() == 0);
	advance(hw.duration);
	assert(ssi_burst_read_frame(SENSOR_INTERFACE_DEV_MAG, 0x08, 0, 1, out, 3) == 0);
	expect_sample(out, 0x20, 3);
	for (unsigned i = 0; i < sizeof(out); i++)
		hw.external[0x40 + i] = 0x70 + i;
	/* An oversized runtime frame falls back synchronously without losing the
	 * periodic profile that was already active on entry. */
	assert(ssi_burst_read_frame(SENSOR_INTERFACE_DEV_MAG, 0x40, 0, 2, out, sizeof(out)) == 0);
	expect_sample(out, 0x70, sizeof(out));
	set_sample(0x60);
	advance(hw.duration);
	set_sample(0x80);
	assert(ssi_burst_read_frame(SENSOR_INTERFACE_DEV_MAG, 0x08, 0, 1, out, 3) == 0);
	expect_sample(out, 0x60, 3);
	assert(host_log_error_count() == 0);

	prepare();
	hw.external_dummy_prefix = 1;
	for (unsigned i = 0; i < 16; i++)
		hw.external[0x40 + i] = 0x50 + i;
	memset(out, 0xa5, sizeof(out));
	/* The second GO can reach silicon even when its host transfer fails. No
	 * segment may be retried and the unread part of the destination is intact. */
	fail_on(WRITE, TOP(ICM45686_I2CM_CONTROL), 1, true);
	assert(ssi_burst_read_frame(SENSOR_INTERFACE_DEV_MAG, 0x40, 1, 2, out, sizeof(out)) == -EIO);
	expect_failure_stopped();
	expect_sample(out, 0x50, 14);
	assert(out[14] == 0xa5 && out[15] == 0xa5);
	advance(hw.duration);
	assert(hw.go_count == 2 && host_log_error_count() == 1);
	expect_quiescent();

	prepare();
	memset(out, 0xa5, sizeof(out));
	hw.nack = 1;
	/* Errors other than -E2BIG propagate, rather than triggering fallback. */
	assert(ssi_burst_read_frame(SENSOR_INTERFACE_DEV_MAG, 0x40, 0, 2, out, 4) == -ENXIO);
	assert(hw.go_count == 1 && host_log_error_count() == 1);
	for (unsigned i = 0; i < 4; i++)
		assert(out[i] == 0xa5);
	expect_quiescent();

	prepare();
	memset(out, 0xa5, sizeof(out));
	/* The fallback must report an impossible whole-word shape without GO. */
	assert(ssi_burst_read_frame(SENSOR_INTERFACE_DEV_MAG, 0x40, 14, 2, out, 1) == -1);
	assert(out[0] == 0xa5 && hw.go_count == 0 && host_log_error_count() == 1);
	expect_quiescent();
}
#endif

static void test_qmc5883l_ff_identity(void)
{
	uint16_t addr;
	uint8_t reg;
	static const uint8_t controls[] = {0, 0x1d, 0xc1};
	for (unsigned i = 0; i < ARRAY_SIZE(controls); i++) {
		prepare();
		hw.external[0x0d] = 0xff;
		hw.external[9] = controls[i];
		assert(scan(0x0d, 0x0d, 0xff, MAG_QMC5883L, &addr, &reg) == MAG_QMC5883L);
		assert(call_count == 3 && calls[1].reg == 9);
	}
	prepare();
	memset(hw.external, 0xff, sizeof(hw.external));
	assert(scan(0x0d, 0x0d, 0xff, MAG_QMC5883L, &addr, &reg) == -1);
	prepare();
	hw.external[0x0d] = 0xff;
	fail_probe_reg = 9;
	assert(scan(0x0d, 0x0d, 0xff, MAG_QMC5883L, &addr, &reg) == -1);
	prepare();
	hw.external[0x0d] = 0xff;
	assert(scan(0x0d, 0x0d, 0xff, MAG_LIS3MDL, &addr, &reg) == -1);
	assert(call_count == 1 && host_log_error_count() == 0);
}

int main(void)
{
	test_qmc5883l_ff_identity();
	test_ext_pruned_row();
	test_qmc_identity_only(0x2c, 0x80, MAG_QMC5883P);
	test_qmc_identity_only(0x0c, 0x90, MAG_QMC6309);
	test_qmc_identity_only(0x7c, 0x90, MAG_QMC6309);
#if defined(PROBE_DSV)
	test_ssi_group_and_dummy_boundaries();
#endif
#if defined(PROBE_ICM)
	test_icm_frame_fallback();
#endif
	test_absent_and_nested_scan();
	test_ict_probe_retry();
	test_runtime_failures();
	puts("external scanner and SSI hub diagnostics passed");
	return 0;
}
