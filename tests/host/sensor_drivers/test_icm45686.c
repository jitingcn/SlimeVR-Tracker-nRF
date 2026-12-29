#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "sensor/imu/ICM45686.h"

/* DS-000577 host/IREG model. The complete production driver is linked, not
 * extracted or reimplemented. AUX completion captures the external registers;
 * STATUS.DONE and EXT_DEV_STATUS are read-clear, RD_DATA is cleared by GO.
 * An opt-in MMC5603-like peripheral also clears its measurement-ready bit when
 * magnetic data is read. A synthetic per-transaction dummy prefix exercises SSI
 * framing. FIFO uses a deliberately small capacity, not a physical depth/timing
 * model. DS-000577 section 17.28 models stop-on-full as rejecting writes while
 * full; reads release space. AN-000364 v1.5 section 2.16 models streaming
 * read-empty corruption. This is host-model coverage, not hardware proof of
 * recovery, electrical behavior or actual sensor conversion accuracy. */
#define TOP(reg) ((uint16_t)(0xa200u | (reg)))
#define MMC_XOUT 0x00
#define MMC_STATUS 0x18
#define MMC_CONTROL_0 0x1b
#define MMC_MEAS_M_DONE 0x40
#define MMC_TAKE_MEAS_M 0x01
enum bus_kind { ADDRESS, READ, WRITE };
struct bus_record {
	enum bus_kind kind;
	uint16_t address;
	uint64_t at;
	int result;
};
static struct {
	uint8_t host[256], ireg[65536], external[256];
	uint8_t external_address; /* Address of the modeled external peripheral. */
	uint8_t external_dummy_prefix;
	bool external_read_clear_done;
	uint8_t fifo[8][20];
	unsigned fifo_count, fifo_capacity, fifo_reads, fifo_events, count_reads;
	unsigned fifo_time_us, fifo_period_us;
	unsigned gyro_discontinuities;
	unsigned usleep_calls;
	bool fifo_corrupt, stale_count;
	uint16_t pointer;
	uint64_t now, last_ireg_end, complete_at, go_at;
	uint32_t latency, duration;
	bool accessed_ireg, busy, stuck, omit_done;
	uint8_t terminal_error, nack, pending_command, pending_sub;
	unsigned go_count, writes, data_reads, nack_reads, done_reads, status_reads;
	struct bus_record records[32768];
	unsigned record_count, failure_index;
	struct {
		bool armed, apply_write;
		enum bus_kind kind;
		uint16_t address;
		unsigned skip;
	} fault;
	const sensor_ext_ssi_t *ext;
} hw;
static uint64_t minimum_ireg_gap = UINT64_MAX;

static void settle(void)
{
	if (!hw.busy || hw.stuck || hw.now < hw.complete_at)
		return;
	hw.busy = false;
	hw.ireg[TOP(ICM45686_I2CM_STATUS)] = hw.terminal_error |
		(hw.omit_done ? 0 : ICM45686_BIT_I2CM_STATUS_DONE);
	hw.ireg[TOP(ICM45686_I2CM_EXT_DEV_STATUS)] = hw.nack;
	if (!hw.nack && !hw.terminal_error) {
		unsigned len = hw.pending_command & 0x0f;
		if ((hw.pending_command & 0x30) == ICM45686_I2CM_CMD_RW_READ_REG) {
			bool read_magnetic_data = false;
			for (unsigned i = 0; i < len; i++) {
				uint8_t value;
				if (i < hw.external_dummy_prefix) {
					value = 0xdd; /* A dummy is generated on every physical read. */
				} else {
					uint8_t reg = (uint8_t)(hw.pending_sub + i - hw.external_dummy_prefix);
					value = hw.external[reg];
					read_magnetic_data |= reg < MMC_XOUT + 9;
				}
				hw.ireg[TOP(ICM45686_I2CM_RD_DATA_0) + i] = value;
			}
			if (hw.external_read_clear_done && read_magnetic_data)
				hw.external[MMC_STATUS] &= ~MMC_MEAS_M_DONE;
		} else {
			/* Count commands, not final register value: replaying a SINGLE
			 * trigger or FIFO pop cannot be made safe by writing the same byte. */
			hw.writes++;
			uint8_t sub = hw.ireg[TOP(ICM45686_I2CM_WR_DATA_0)];
			for (unsigned i = 1; i < len; i++)
				hw.external[(uint8_t)(sub + i - 1)] =
					hw.ireg[TOP(ICM45686_I2CM_WR_DATA_0) + i];
		}
	}
}

static void advance(uint64_t us)
{
	hw.now += us;
	settle();
}

int64_t host_k_uptime_get(void) { return hw.now / 1000; }
void host_k_busy_wait(uint32_t us) { advance(us); }
void host_k_msleep(int32_t ms) { assert(ms >= 0); advance((uint64_t)ms * 1000); }
void host_k_usleep(int32_t us) { assert(us >= 0); hw.usleep_calls++; advance(us); }
void sensor_gyro_report_discontinuity(void) { hw.gyro_discontinuities++; }

static int transaction(enum bus_kind kind, uint16_t address, bool ireg)
{
	assert(hw.record_count < ARRAY_SIZE(hw.records));
	if (ireg) {
		assert(!hw.accessed_ireg || hw.now - hw.last_ireg_end >= 4);
		if (hw.accessed_ireg && hw.now - hw.last_ireg_end < minimum_ireg_gap)
			minimum_ireg_gap = hw.now - hw.last_ireg_end;
		hw.accessed_ireg = true;
	}
	struct bus_record *record = &hw.records[hw.record_count++];
	*record = (struct bus_record){.kind = kind, .address = address, .at = hw.now};
	advance(hw.latency);
	if (ireg)
		hw.last_ireg_end = hw.now;
	if (hw.fault.armed && hw.fault.kind == kind && hw.fault.address == address) {
		if (hw.fault.skip) {
			hw.fault.skip--;
		} else {
			hw.fault.armed = false;
			hw.failure_index = hw.record_count;
			record->result = -EIO;
			return -EIO;
		}
	}
	return 0;
}

static void write_ireg(uint16_t address, uint8_t value)
{
	hw.ireg[address] = value;
	if (address != TOP(ICM45686_I2CM_CONTROL) || !(value & ICM45686_I2CM_CONTROL_GO))
		return;
	assert(!hw.busy); /* Reprogramming/GO while an old transaction runs is unsafe. */
	assert(hw.ireg[TOP(ICM45686_DEV_PROFILE_1)] == hw.external_address);
	hw.go_count++;
	hw.go_at = hw.now;
	hw.busy = true;
	hw.complete_at = hw.now + hw.duration;
	hw.pending_command = hw.ireg[TOP(ICM45686_I2CM_COMMAND_0)];
	hw.pending_sub = hw.ireg[TOP(ICM45686_DEV_PROFILE_0)];
	hw.ireg[TOP(ICM45686_I2CM_STATUS)] = ICM45686_BIT_I2CM_STATUS_BUSY;
	hw.ireg[TOP(ICM45686_I2CM_EXT_DEV_STATUS)] = 0x0f;
	memset(hw.ireg + TOP(ICM45686_I2CM_RD_DATA_0), 0, 21);
	settle();
}

int ssi_burst_write(enum sensor_interface_dev dev, uint8_t reg, const uint8_t *buf, uint32_t len)
{
	assert(dev == SENSOR_INTERFACE_DEV_IMU);
	if (reg == ICM45686_IREG_ADDR_15_8) {
		/* Only the address and first data byte fit in this host burst.
		 * More bytes hit host 0x7f/0x80, not auto-incremented IREG_DATA. */
		assert(len == 2 || len == 3);
		uint16_t address = (uint16_t)buf[0] << 8 | buf[1];
		int err = transaction(len == 2 ? ADDRESS : WRITE, address, true);
		if (!err || (hw.failure_index == hw.record_count && hw.fault.apply_write)) {
			hw.pointer = address;
			if (len == 3)
				write_ireg(hw.pointer++, buf[2]);
		}
		return err;
	}
	assert(reg != ICM45686_IREG_DATA && (unsigned)reg + len <= 256);
	int err = transaction(WRITE, reg, false);
	if (!err) {
		memcpy(hw.host + reg, buf, len);
		if (reg == ICM45686_FIFO_CONFIG0 && (buf[0] & 0xc0) == 0) {
			hw.fifo_count = 0;
			hw.fifo_corrupt = false;
		}
		if (reg == ICM45686_REG_MISC2 && len == 1 && (buf[0] & 0x02)) {
			/* Global reset aborts a stuck AUX operation; it is not another GO. */
			hw.busy = false;
			memset(hw.ireg, 0, sizeof(hw.ireg));
			memset(hw.host, 0, sizeof(hw.host));
			hw.host[0x72] = 0xe9;
			hw.pointer = 0;
			hw.host[0x20] = 0x20; /* FIFO_CONFIG2 reset: equality comparator. */
			hw.fifo_count = 0;
			hw.fifo_corrupt = false;
		}
	}
	return err;
}

int ssi_reg_write_byte(enum sensor_interface_dev dev, uint8_t reg, uint8_t value)
{
	assert(dev == SENSOR_INTERFACE_DEV_IMU);
	if (reg == ICM45686_IREG_DATA) {
		int err = transaction(WRITE, hw.pointer, true);
		if (!err)
			write_ireg(hw.pointer++, value);
		return err;
	}
	return ssi_burst_write(dev, reg, &value, 1);
}

int ssi_reg_read_byte(enum sensor_interface_dev dev, uint8_t reg, uint8_t *out)
{
	assert(dev == SENSOR_INTERFACE_DEV_IMU);
	bool ireg = reg == ICM45686_IREG_DATA;
	uint16_t address = ireg ? hw.pointer : reg;
	int err = transaction(READ, address, ireg);
	if (err) {
		/* Failed transfers may leave plausible garbage. Consumers must use
		 * the return value, not a fabricated DONE/no-NACK status byte. */
		*out = address == TOP(ICM45686_I2CM_STATUS) ? 0x02 : 0;
		return err;
	}
	*out = ireg ? hw.ireg[address] : hw.host[address];
	if (ireg) {
		hw.pointer++;
		if (address == TOP(ICM45686_I2CM_STATUS)) {
			hw.status_reads++;
			if (*out & ICM45686_BIT_I2CM_STATUS_DONE)
				hw.done_reads++;
			hw.ireg[address] &= ~ICM45686_BIT_I2CM_STATUS_DONE;
		} else if (address == TOP(ICM45686_I2CM_EXT_DEV_STATUS)) {
			hw.nack_reads++;
			hw.ireg[address] = 0;
		} else if (address >= TOP(ICM45686_I2CM_RD_DATA_0) &&
			address < TOP(ICM45686_I2CM_RD_DATA_0) + 21) {
			hw.data_reads++;
		}
	}
	return 0;
}

int ssi_burst_read(enum sensor_interface_dev dev, uint8_t reg, uint8_t *buf, uint32_t len)
{
	assert(dev == SENSOR_INTERFACE_DEV_IMU && reg != ICM45686_IREG_DATA);
	int err = transaction(READ, reg, false);
	if (err) {
		return err;
	}
	if (reg == ICM45686_FIFO_COUNT_0) {
		assert(len == 2);
		unsigned count = hw.fifo_count;
		if (hw.stale_count && hw.count_reads == 0) {
			count++;
		}
		hw.count_reads++;
		buf[0] = count >> 8;
		buf[1] = count;
		return 0;
	}
	if (reg == ICM45686_FIFO_DATA) {
		assert(len > 0 && len % 20 == 0 && len / 20 <= hw.fifo_count);
		hw.fifo_reads++;
		memcpy(buf, hw.fifo, len);
		hw.fifo_count -= len / 20;
		memmove(hw.fifo, (uint8_t *)hw.fifo + len, hw.fifo_count * 20);
		/* AN-000364 section 2.16: after a streaming empty event the next
		 * frame may be corrupt, even with an accepted header. */
		if (hw.fifo_count == 0 && (hw.host[ICM45686_FIFO_CONFIG0] & 0xc0) == 0x40) {
			hw.fifo_corrupt = true;
		}
		return 0;
	}
	assert((unsigned)reg + len <= 256);
	memcpy(buf, hw.host + reg, len);
	return err;
}

int ssi_reg_update_byte(enum sensor_interface_dev dev, uint8_t reg, uint8_t mask, uint8_t value)
{
	uint8_t old;
	int err = ssi_reg_read_byte(dev, reg, &old);
	return err ? err : ssi_reg_write_byte(dev, reg, (old & ~mask) | (value & mask));
}

int ssi_burst_read_interval(enum sensor_interface_dev dev, uint8_t reg, uint8_t *buf,
	uint32_t len, uint32_t interval)
{
	assert(interval == 20);
	return ssi_burst_read(dev, reg, buf, len);
}

int sensor_interface_spi_configure(enum sensor_interface_dev dev, uint32_t frequency, uint32_t dummy_reads)
{
	(void)frequency;
	(void)dummy_reads;
	assert(dev == SENSOR_INTERFACE_DEV_IMU);
	return 0;
}
void sensor_interface_ext_configure(const sensor_ext_ssi_t *ext) { hw.ext = ext; }

static void initialize(void)
{
	float accel, gyro;
	assert(icm45_init(0, 0.005f, 0.005f, &accel, &gyro) == 0);
}

static void reset_model(bool prefetch)
{
	memset(&hw, 0, sizeof(hw));
	hw.external_address = 0x1e;
	hw.now = 100000;
	hw.latency = 1;
	hw.duration = 80;
	hw.host[0x72] = 0xe9;
	hw.host[0x20] = 0x20; /* FIFO_CONFIG2 reset: equality comparator. */
	hw.fifo_capacity = ARRAY_SIZE(hw.fifo);
	hw.fifo_period_us = 5000;
	assert(icm45_ext_setup(SENSOR_EXT_MODE_I2CM_PROXY) == 0);
	assert(hw.ext);
	assert(hw.ext->ext_set_prefetch(prefetch) == 0);
	initialize();
	/* Observe acquisition only after actual production init selected the mode. */
	hw.fifo_reads = 0;
	hw.fifo_events = 0;
	hw.count_reads = 0;
}

static int read_sample(uint8_t sub, uint8_t *out, size_t len)
{
	assert(hw.ext->ext_read_frame && len <= UINT8_MAX);
	/* Advance the modeled peripheral, not the production callback, between
	 * retries. Direct calls below separately assert the nonblocking contract. */
	for (unsigned attempts = 0; attempts < 1024; attempts++) {
		int err = hw.ext->ext_read_frame(hw.external_address, sub, 0, 1, out, (uint8_t)len);
		if (err != -EAGAIN)
			return err;
		advance(hw.duration);
	}
	assert(false); /* A frame must either complete or time out. */
	return -ETIMEDOUT;
}

static int read_register(uint8_t sub, uint8_t *out, size_t len)
{
	return hw.ext->ext_write_read(hw.external_address, &sub, 1, out, len);
}

static void set_sample(uint8_t value)
{
	for (unsigned i = 0; i < 15; i++)
		hw.external[0x08 + i] = value + i;
}

static void expect_sample(const uint8_t *out, uint8_t value, size_t len)
{
	for (size_t i = 0; i < len; i++)
		assert(out[i] == (uint8_t)(value + i));
}

static void fail_on(enum bus_kind kind, uint16_t address, unsigned skip, bool apply_write)
{
	hw.fault.armed = true;
	hw.fault.kind = kind;
	hw.fault.address = address;
	hw.fault.skip = skip;
	hw.fault.apply_write = apply_write;
	hw.failure_index = 0;
}

static void expect_failure_stopped(void)
{
	assert(!hw.fault.armed && hw.failure_index);
	assert(hw.record_count == hw.failure_index);
	assert(hw.records[hw.failure_index - 1].result == -EIO);
}

static void test_prefetch_snapshot(void)
{
	reset_model(true);
	uint8_t out[15];
	set_sample(0x20);
	assert(read_sample(0x08, out, sizeof(out)) == 0);
	expect_sample(out, 0x20, sizeof(out));
	assert(hw.go_count == 2);
	set_sample(0x40);
	advance(hw.duration);
	set_sample(0x60);
	unsigned go = hw.go_count, done = hw.done_reads;
	assert(read_sample(0x08, out, sizeof(out)) == 0);
	expect_sample(out, 0x40, sizeof(out));
	assert(hw.go_count == go + 1 && hw.done_reads == done + 1);
	advance(hw.duration);
	set_sample(0x80);
	assert(read_sample(0x08, out, sizeof(out)) == 0);
	expect_sample(out, 0x60, sizeof(out));
	assert(hw.go_count == go + 2);
	printf("prefetch: repeated_reads=2 additional_GO=%u\n",
		hw.go_count - go);
}

/* This witness is also runnable alone against the frozen pre-change driver.
 * The old driver has no periodic callback, so its former generic-read path is
 * used solely to establish the same pending XYZ profile in that comparison. */
static void test_mmc_read_clear_after_command(void)
{
	reset_model(true);
	hw.external_read_clear_done = true;
	uint8_t out[9];
	for (unsigned i = 0; i < sizeof(out); i++)
		hw.external[MMC_XOUT + i] = 0x20 + i;
	int err = hw.ext->ext_read_frame ? read_sample(MMC_XOUT, out, sizeof(out))
		: read_register(MMC_XOUT, out, sizeof(out));
	assert(err == 0);
	expect_sample(out, 0x20, sizeof(out));

	const uint8_t command[] = {MMC_CONTROL_0, MMC_TAKE_MEAS_M};
	assert(hw.ext->ext_write(hw.external_address, command, sizeof(command)) == 0);
	assert(hw.writes == 1);

	/* A conversion completes while the owner is preempted after the command.
	 * Any speculative XYZ read in this interval clears the real ready bit. */
	for (unsigned i = 0; i < sizeof(out); i++)
		hw.external[MMC_XOUT + i] = 0x50 + i;
	hw.external[MMC_STATUS] |= MMC_MEAS_M_DONE;
	advance(hw.duration);
	uint8_t status = 0;
	assert(read_register(MMC_STATUS, &status, 1) == 0);
	assert((status & MMC_MEAS_M_DONE) != 0);
	assert(!hw.busy);
	assert(read_register(MMC_STATUS, &status, 1) == 0);
	assert((status & MMC_MEAS_M_DONE) != 0 && !hw.busy);

	/* Polls are fresh, not snapshots left behind by an incidental status read. */
	hw.external[MMC_STATUS] &= ~MMC_MEAS_M_DONE;
	advance(hw.duration);
	assert(read_register(MMC_STATUS, &status, 1) == 0);
	assert((status & MMC_MEAS_M_DONE) == 0 && !hw.busy);
	hw.external[MMC_STATUS] |= MMC_MEAS_M_DONE;
	assert(read_register(MMC_STATUS, &status, 1) == 0);
	assert((status & MMC_MEAS_M_DONE) != 0 && !hw.busy);

	/* This peripheral, not the host, acknowledges DONE on a magnetic read. */
	assert(read_register(MMC_XOUT, out, sizeof(out)) == 0);
	expect_sample(out, 0x50, sizeof(out));
	assert(read_register(MMC_STATUS, &status, 1) == 0);
	assert((status & MMC_MEAS_M_DONE) == 0 && !hw.busy);
	assert(hw.writes == 1);

	/* A new explicit frame request, not the command or polling, rearms it. */
	assert(read_sample(MMC_XOUT, out, sizeof(out)) == 0);
	for (unsigned i = 0; i < sizeof(out); i++)
		hw.external[MMC_XOUT + i] = 0x70 + i;
	advance(hw.duration);
	for (unsigned i = 0; i < sizeof(out); i++)
		hw.external[MMC_XOUT + i] = 0x90 + i;
	assert(read_sample(MMC_XOUT, out, sizeof(out)) == 0);
	expect_sample(out, 0x70, sizeof(out));
}

static void test_incidental_read_restores_active_periodic(void)
{
	reset_model(true);
	uint8_t out[3], status;
	set_sample(0x20);
	assert(read_sample(0x08, out, sizeof(out)) == 0);
	set_sample(0x40);
	hw.external[0x30] = 0x35;
	assert(read_register(0x30, &status, 1) == 0 && status == 0x35);

	/* The restored XYZ request owns a historical snapshot, not the later data. */
	set_sample(0x60);
	advance(hw.duration);
	set_sample(0x80);
	assert(read_sample(0x08, out, sizeof(out)) == 0);
	expect_sample(out, 0x60, sizeof(out));

	/* Even a generic read matching XYZ is synchronous and must be fresh. */
	set_sample(0x90);
	advance(hw.duration);
	set_sample(0xb0);
	assert(read_register(0x08, out, sizeof(out)) == 0);
	expect_sample(out, 0xb0, sizeof(out));
	set_sample(0xc0);
	advance(hw.duration);
	set_sample(0xd0);
	assert(read_sample(0x08, out, sizeof(out)) == 0);
	expect_sample(out, 0xc0, sizeof(out));
}

static void test_command_failure_leaves_periodic_dormant(void)
{
	reset_model(true);
	uint8_t out[3];
	set_sample(0x20);
	assert(read_sample(0x08, out, sizeof(out)) == 0);
	const uint8_t command[] = {MMC_CONTROL_0, MMC_TAKE_MEAS_M};
	/* The failed host transfer may nevertheless have issued the command. */
	fail_on(WRITE, TOP(ICM45686_I2CM_CONTROL), 0, true);
	assert(hw.ext->ext_write(hw.external_address, command, sizeof(command)) == -EIO);
	expect_failure_stopped();
	advance(hw.duration);
	assert(hw.writes == 1);
	hw.external[MMC_STATUS] = 0x31;
	assert(read_register(MMC_STATUS, out, 1) == 0 && out[0] == 0x31 && !hw.busy);
	hw.external[MMC_STATUS] = 0x72;
	advance(hw.duration);
	assert(read_register(MMC_STATUS, out, 1) == 0 && out[0] == 0x72 && !hw.busy);
	assert(hw.writes == 1);
	set_sample(0x50);
	assert(read_sample(0x08, out, sizeof(out)) == 0);
	expect_sample(out, 0x50, sizeof(out));
}

static void test_failed_incidental_read_does_not_restore(void)
{
	reset_model(true);
	hw.external_read_clear_done = true;
	uint8_t out[9], status = 0xa5;
	assert(read_sample(MMC_XOUT, out, sizeof(out)) == 0);
	/* The status GO may have reached hardware despite the transport error. */
	fail_on(WRITE, TOP(ICM45686_I2CM_CONTROL), 0, true);
	assert(read_register(MMC_STATUS, &status, 1) == -EIO);
	expect_failure_stopped();
	assert(status == 0xa5);
	advance(hw.duration);
	hw.external[MMC_STATUS] = MMC_MEAS_M_DONE;
	advance(hw.duration);
	assert(read_register(MMC_STATUS, &status, 1) == 0);
	assert((status & MMC_MEAS_M_DONE) != 0 && !hw.busy);
}

static void test_frame_boundaries(void)
{
	reset_model(false);
	assert(hw.ext->ext_read_frame);
	hw.external_dummy_prefix = 2;
	for (unsigned i = 0; i < 16; i++)
		hw.external[0x40 + i] = 0x30 + i;
	uint8_t out[16];
	memset(out, 0xa5, sizeof(out));
	unsigned go = hw.go_count;
	/* Two dummy bytes plus 13 data bytes fill the physical 15-byte limit.
	 * A partial final word is legal; only chunk boundaries must be aligned. */
	assert(hw.ext->ext_read_frame(hw.external_address, 0x40, 2, 2, out, 13) == 0);
	expect_sample(out, 0x30, 13);
	assert(out[13] == 0xa5 && hw.go_count == go + 1 && !hw.busy);

	memset(out, 0xa5, sizeof(out));
	go = hw.go_count;
	assert(hw.ext->ext_read_frame(hw.external_address, 0x40, 2, 2, out, 14) == -E2BIG);
	assert(hw.ext->ext_read_frame(hw.external_address, 0x40, 14, 2, out, 1) == -E2BIG);
	assert(hw.ext->ext_read_frame(hw.external_address, 0x40, 0, 0, out, 1) == -EINVAL);
	assert(hw.ext->ext_read_frame(hw.external_address, 0x40, 0, 1, out, 0) == -EINVAL);
	assert(hw.ext->ext_read_frame(hw.external_address, 0x40, 0, 1, NULL, 1) == -EINVAL);
	for (unsigned i = 0; i < sizeof(out); i++)
		assert(out[i] == 0xa5);
	assert(hw.go_count == go && !hw.busy);

	/* Rejected shapes cannot disturb an already-owned periodic snapshot. */
	reset_model(true);
	set_sample(0x20);
	assert(read_sample(0x08, out, 3) == 0);
	set_sample(0x40);
	advance(hw.duration);
	set_sample(0x60);
	go = hw.go_count;
	assert(hw.ext->ext_read_frame(hw.external_address, 0x40, 2, 2, out, 14) == -E2BIG);
	assert(hw.go_count == go);
	assert(read_sample(0x08, out, 3) == 0);
	expect_sample(out, 0x40, 3);
}

static void test_disabled_prefetch_lifecycle(void)
{
	reset_model(false);
	uint8_t out[8];
	set_sample(0x31);
	assert(read_sample(0x08, out, sizeof(out)) == 0);
	expect_sample(out, 0x31, sizeof(out));
	assert(hw.go_count == 1 && !hw.busy);
	advance(4000);
	set_sample(0x51);
	initialize(); /* IMU init must not override an ICT-style read-clear policy. */
	assert(read_sample(0x08, out, sizeof(out)) == 0);
	expect_sample(out, 0x51, sizeof(out));
	assert(hw.go_count == 2 && !hw.busy);
	uint8_t command[] = {0x04, 0x02};
	assert(hw.ext->ext_write(0x1e, command, sizeof(command)) == 0);
	assert(hw.go_count == 3 && hw.writes == 1 && !hw.busy);
	assert(icm45_shutdown() == 0);
	initialize();
	set_sample(0x71);
	assert(read_sample(0x08, out, sizeof(out)) == 0);
	expect_sample(out, 0x71, sizeof(out));
	assert(hw.go_count == 4 && !hw.busy);
}

static void test_prefetch_policy_toggle(void)
{
	reset_model(true);
	uint8_t out[3];
	set_sample(0x20);
	assert(read_sample(0x08, out, sizeof(out)) == 0);
	assert(hw.ext->ext_set_prefetch(false) == 0);
	set_sample(0x40);
	assert(read_sample(0x08, out, sizeof(out)) == 0);
	expect_sample(out, 0x40, sizeof(out));
	assert(!hw.busy);
	assert(hw.ext->ext_set_prefetch(true) == 0);
	set_sample(0x60);
	assert(read_register(0x08, out, sizeof(out)) == 0);
	expect_sample(out, 0x60, sizeof(out));
	assert(!hw.busy);
	assert(read_sample(0x08, out, sizeof(out)) == 0);
	set_sample(0x80);
	advance(hw.duration);
	set_sample(0xa0);
	assert(read_sample(0x08, out, sizeof(out)) == 0);
	expect_sample(out, 0x80, sizeof(out));
}

static void test_error_completions(void)
{
	const uint8_t errors[] = {0x04, 0x08, 0x10, 0x20};
	for (unsigned i = 0; i < ARRAY_SIZE(errors); i++) {
		for (unsigned prefetched = 0; prefetched < 2; prefetched++) {
			reset_model(prefetched);
			uint8_t out[2] = {0xa5, 0x5a};
			if (prefetched) {
				assert(read_sample(0x08, out, sizeof(out)) == 0);
				out[0] = 0xa5;
				out[1] = 0x5a;
			}
			hw.terminal_error = errors[i];
			unsigned go = hw.go_count, data = hw.data_reads;
			assert(read_sample(0x08, out, sizeof(out)) < 0);
			assert(hw.go_count == go + !prefetched);
			assert(hw.data_reads == data && out[0] == 0xa5 && out[1] == 0x5a);
			hw.terminal_error = 0;
			set_sample(0x60);
			go = hw.go_count;
			assert(read_sample(0x08, out, sizeof(out)) == 0);
			expect_sample(out, 0x60, sizeof(out));
			assert(hw.go_count == go + 1 + prefetched);
		}
		reset_model(false);
		hw.terminal_error = errors[i];
		uint8_t command[] = {0x04, 0x02};
		assert(hw.ext->ext_write(0x1e, command, sizeof(command)) < 0);
		assert(hw.go_count == 1); /* Never implicitly replay a write. */
	}
	for (unsigned missing_done = 0; missing_done < 2; missing_done++) {
		for (unsigned prefetched = 0; prefetched < 2; prefetched++) {
			reset_model(prefetched);
			uint8_t out;
			if (prefetched)
				assert(read_sample(0x08, &out, 1) == 0);
			hw.omit_done = missing_done;
			hw.nack = !missing_done;
			out = 0xa5;
			unsigned go = hw.go_count, data = hw.data_reads;
			assert(read_sample(0x08, &out, 1) < 0);
			/* Merged EXT_DEV_STATUS+RD_DATA burst reads RD_DATA_0 on NACK but
			 * discards it without touching caller's buffer. */
			assert(out == 0xa5 && hw.data_reads == data + (hw.nack ? 1U : 0U));
			assert(hw.go_count == go + !prefetched);
			hw.omit_done = false;
			hw.nack = 0;
			set_sample(0x63);
			go = hw.go_count;
			assert(read_sample(0x08, &out, 1) == 0);
			assert(out == 0x63 && hw.go_count == go + 1 + prefetched);
		}
	}
}

static void test_transfer_faults(void)
{
	const struct { enum bus_kind kind; uint16_t address; } faults[] = {
		{WRITE, TOP(ICM45686_DEV_PROFILE_0)},
		{WRITE, TOP(ICM45686_DEV_PROFILE_1)},
		{WRITE, TOP(ICM45686_I2CM_COMMAND_0)},
		{WRITE, TOP(ICM45686_I2CM_CONTROL)},
		{ADDRESS, TOP(ICM45686_I2CM_STATUS)},
		{READ, TOP(ICM45686_I2CM_STATUS)},
		{ADDRESS, TOP(ICM45686_I2CM_EXT_DEV_STATUS)},
		{READ, TOP(ICM45686_I2CM_EXT_DEV_STATUS)},
		{READ, TOP(ICM45686_I2CM_RD_DATA_0)},
		{READ, TOP(ICM45686_I2CM_RD_DATA_0) + 1},
	};
	for (unsigned i = 0; i < ARRAY_SIZE(faults); i++) {
		reset_model(true);
		uint8_t out[3];
		set_sample(0x20);
		assert(read_sample(0x08, out, sizeof(out)) == 0);
		advance(hw.duration);
		unsigned go = hw.go_count;
		fail_on(faults[i].kind, faults[i].address, 0, false);
		/* Change shape so a pending cached command must be discarded before
		 * every profile/command/data stage can be faulted. */
		assert(read_sample(0x08, out, 2) == -EIO);
		expect_failure_stopped();
		if (i < 6)
			assert(hw.go_count == go);
		else
			assert(hw.go_count == go + 1);
		advance(hw.duration);
		set_sample(0x70);
		go = hw.go_count;
		assert(read_sample(0x08, out, sizeof(out)) == 0);
		expect_sample(out, 0x70, sizeof(out));
		assert(hw.go_count == go + 2);
	}
	/* Matching cached reads have no setup phase: errors must invalidate that
	 * path too, including a successor GO that may already have reached silicon. */
	for (unsigned i = 3; i < ARRAY_SIZE(faults); i++) {
		reset_model(true);
		uint8_t out[3];
		set_sample(0x20);
		assert(read_sample(0x08, out, sizeof(out)) == 0);
		advance(hw.duration);
		fail_on(faults[i].kind, faults[i].address, 0, i == 3);
		assert(read_sample(0x08, out, sizeof(out)) == -EIO);
		expect_failure_stopped();
		advance(hw.duration);
		set_sample(0x70);
		unsigned go = hw.go_count;
		assert(read_sample(0x08, out, sizeof(out)) == 0);
		expect_sample(out, 0x70, sizeof(out));
		assert(hw.go_count == go + 2);
	}
}

static void test_write_faults(void)
{
	const struct { enum bus_kind kind; uint16_t address; unsigned skip; } faults[] = {
		{WRITE, TOP(ICM45686_DEV_PROFILE_0), 0},
		{WRITE, TOP(ICM45686_DEV_PROFILE_1), 0},
		{WRITE, TOP(ICM45686_I2CM_WR_DATA_0), 0},
		{WRITE, TOP(ICM45686_I2CM_WR_DATA_0) + 1, 0},
		{WRITE, TOP(ICM45686_I2CM_COMMAND_0), 0},
		{WRITE, TOP(ICM45686_I2CM_CONTROL), 0},
		{ADDRESS, TOP(ICM45686_I2CM_STATUS), 1},
		{READ, TOP(ICM45686_I2CM_STATUS), 1},
		{ADDRESS, TOP(ICM45686_I2CM_EXT_DEV_STATUS), 0},
		{READ, TOP(ICM45686_I2CM_EXT_DEV_STATUS), 0},
	};
	for (unsigned i = 0; i < ARRAY_SIZE(faults); i++) {
		reset_model(false);
		uint8_t command[] = {0x04, 0x02, 0x55};
		fail_on(faults[i].kind, faults[i].address, faults[i].skip, i == 5);
		assert(hw.ext->ext_write(0x1e, command, sizeof(command)) == -EIO);
		expect_failure_stopped();
		assert(hw.go_count == (i >= 5));
		advance(hw.duration);
		assert(hw.writes == (i >= 5));
		uint8_t out;
		assert(read_register(0x04, &out, 1) == 0);
		assert(out == (i >= 5 ? 0x02 : 0));
		assert(hw.writes == (i >= 5));
	}
}

static void test_setup_failures(void)
{
	const struct { enum bus_kind kind; uint16_t address; } faults[] = {
		{READ, ICM45686_PWR_MGMT0},
		{WRITE, ICM45686_PWR_MGMT0},
		{WRITE, 0xa03c},
		{WRITE, ICM45686_IOC_PAD_SCENARIO_AUX_OVRD},
		{READ, ICM45686_REG_MISC1},
		{WRITE, ICM45686_REG_MISC1},
	};
	for (unsigned i = 0; i < ARRAY_SIZE(faults); i++) {
		reset_model(true);
		uint8_t out;
		set_sample(0x20);
		assert(read_sample(0x08, &out, 1) == 0);
		advance(hw.duration);
		hw.host[ICM45686_PWR_MGMT0] = 0;
		fail_on(faults[i].kind, faults[i].address, 0, false);
		unsigned go = hw.go_count;
		assert(icm45_ext_setup(SENSOR_EXT_MODE_I2CM_PROXY) == -EIO);
		expect_failure_stopped();
		assert(hw.go_count == go);
		set_sample(0x60);
		assert(read_sample(0x08, &out, 1) == 0);
		assert(out == 0x60 && hw.go_count == go + 2);
	}
}

static void test_elapsed_deadline(void)
{
	const unsigned latencies[] = {1, 700};
	for (unsigned i = 0; i < ARRAY_SIZE(latencies); i++) {
		reset_model(false);
		hw.latency = latencies[i];
		hw.stuck = true;
		uint8_t out = 0xa5;
		unsigned first = hw.record_count;
		assert(read_sample(0x08, &out, 1) == -ETIMEDOUT);
		assert(out == 0xa5 && hw.go_count == 1 && hw.data_reads == 0);
		uint64_t poll_start = 0;
		unsigned polls = 0;
		for (unsigned j = first; j < hw.record_count; j++) {
			const struct bus_record *r = &hw.records[j];
			if (r->kind == ADDRESS && r->address == TOP(ICM45686_I2CM_STATUS) && r->at >= hw.go_at) {
				if (!poll_start)
					poll_start = r->at;
				polls++;
			}
		}
		assert(poll_start);
		assert(poll_start <= hw.go_at + 8); /* No nominal AUX pre-delay. */
		/* BUSY polls yield between reads instead of spinning on the bus. */
		assert(polls <= 10000 / (50 + 2 * hw.latency) + 4);
		/* Millisecond uptime may round the start down by 999us. A physical
		 * STATUS read is two host transfers with two mandatory 4us gaps. */
		uint64_t elapsed = hw.now - poll_start;
		assert(elapsed >= 9000);
		assert(elapsed <= 10000 + 2 * hw.latency + 8);
		printf("timeout: host_transfer_us=%u elapsed_poll_us=%llu bound_us=%u\n",
			hw.latency, (unsigned long long)elapsed, 10000 + 2 * hw.latency + 8);
		hw.stuck = false;
		advance(hw.duration);
		set_sample(0x60);
		assert(read_sample(0x08, &out, 1) == 0);
		assert(out == 0x60 && hw.go_count == 2);
	}
	/* Slow but legitimate AUX completion must use actual BUSY, not a nominal
	 * pre-delay or a poll-count budget. */
	reset_model(false);
	hw.duration = 8500;
	set_sample(0x39);
	uint8_t out;
	assert(read_sample(0x08, &out, 1) == 0);
	assert(out == 0x39 && hw.go_count == 1);
}

static void test_shutdown_recovers_failed_drain(void)
{
	for (unsigned status_read_error = 0; status_read_error < 2; status_read_error++) {
		reset_model(true);
		uint8_t out;
		set_sample(0x20);
		assert(read_sample(0x08, &out, 1) == 0);
		hw.stuck = true; /* The successor GO is still outstanding. */
		if (status_read_error)
			fail_on(READ, TOP(ICM45686_I2CM_STATUS), 0, false);
		uint64_t start = hw.now;
		assert(sensor_imu_icm45686.shutdown() == 0);
		const struct bus_record *reset = &hw.records[hw.record_count - 1];
		assert(reset->kind == WRITE && reset->address == ICM45686_REG_MISC2 && !reset->result);
		/* The deadline is observed on a BUSY poll, after a possible final yield. */
		assert(reset->at - start <= 10000 + 50 + 2 * hw.latency + 8);
		assert(hw.now - reset->at == hw.latency + 2000);
		assert(!hw.busy); /* Failed drain must not prevent global reset recovery. */
		hw.stuck = false;
		initialize();
		set_sample(0x70);
		assert(read_sample(0x08, &out, 1) == 0);
		assert(out == 0x70);
	}
}

static void test_shutdown_reports_reset_write_failure(void)
{
	for (unsigned stuck = 0; stuck < 2; stuck++) {
		reset_model(true);
		if (stuck) {
			uint8_t out;
			assert(read_sample(0x08, &out, 1) == 0);
			hw.stuck = true;
		}
		unsigned go_count = hw.go_count;
		fail_on(WRITE, ICM45686_REG_MISC2, 0, false);
		assert(sensor_imu_icm45686.shutdown() == -EIO);
		assert(hw.failure_index == hw.record_count && !hw.fault.armed);
		const struct bus_record *reset = &hw.records[hw.record_count - 1];
		assert(reset->kind == WRITE && reset->address == ICM45686_REG_MISC2);
		assert(hw.now - reset->at == hw.latency + 2000);
		assert(hw.go_count == go_count && hw.busy == (stuck != 0));
	}
}

static void test_wom_wake(bool fast_wake)
{
	reset_model(false);
	hw.ireg[0xa581] = 0xff;
	assert(icm45_setup_WOM() != 0xff);
	assert(hw.host[ICM45686_FIFO_CONFIG0] == 0 && hw.host[ICM45686_FIFO_CONFIG3] == 0);
	assert(hw.host[ICM45686_INT1_CONFIG0] == 0 && hw.host[ICM45686_INT1_CONFIG1] == 0x0e);
	assert(hw.host[ICM45686_ACCEL_CONFIG0] == 0x2b && hw.host[ICM45686_PWR_MGMT0] == 0x02);
	assert(hw.ireg[0xa581] == 0);
	assert(hw.host[ICM45686_TMST_WOM_CONFIG] == 0x14);
	const struct bus_record *config = &hw.records[hw.record_count - 3];
	assert(config[0].kind == WRITE && config[0].address == ICM45686_TMST_WOM_CONFIG);
	assert(config[1].kind == READ && config[1].address == ICM45686_INT1_STATUS0);
	assert(config[1].at == config[0].at + hw.latency + 100000);
	assert(config[2].kind == WRITE && config[2].address == ICM45686_INT1_CONFIG1);
	assert(hw.ireg[TOP(ICM45686_ACCEL_WOM_X_THR)] == 7);
	assert(hw.ireg[TOP(ICM45686_ACCEL_WOM_Y_THR)] == 7);
	assert(hw.ireg[TOP(ICM45686_ACCEL_WOM_Z_THR)] == 7);
	if (!fast_wake)
		assert(icm45_shutdown() == 0);
	initialize();
	assert(hw.host[ICM45686_TMST_WOM_CONFIG] == 0x20);
	assert(hw.host[ICM45686_INT1_CONFIG1] == 0);
	assert(hw.host[ICM45686_ACCEL_CONFIG0] == 0x08 && hw.host[ICM45686_GYRO_CONFIG0] == 0x08);
	assert(hw.host[ICM45686_PWR_MGMT0] == 0x0f);
	assert(hw.host[ICM45686_FIFO_CONFIG0] == 0x87 && hw.host[ICM45686_FIFO_CONFIG3] == 0x0f);
	set_sample(0x45);
	uint8_t out;
	assert(read_sample(0x08, &out, 1) == 0);
	assert(out == 0x45 && hw.go_count == 1 && !hw.busy);
}

static void test_wom_status_failure(void)
{
	reset_model(false);
	hw.host[ICM45686_INT1_CONFIG1] = 0x0e;
	fail_on(READ, ICM45686_INT1_STATUS0, 0, false);
	assert(icm45_setup_WOM() == 0xff);
	expect_failure_stopped();
	assert(hw.host[ICM45686_INT1_CONFIG1] == 0);
}

static void put_be16(uint8_t *out, int16_t value)
{
	out[0] = (uint16_t)value >> 8;
	out[1] = (uint16_t)value;
}

static void test_icm45686_direct_units(void)
{
	reset_model(false);
	const int16_t counts[][3] = {{32767, -32768, -1}, {1024, -1024, 0}, {8192, -8192, 1}};
	for (unsigned n = 0; n < ARRAY_SIZE(counts); n++) {
		uint8_t packet[20] = {0x78};
		for (unsigned axis = 0; axis < 3; axis++) {
			put_be16(packet + 1 + 2 * axis, counts[n][axis]);
			put_be16(packet + 7 + 2 * axis, counts[n][axis]);
		}
		memcpy(hw.host + ICM45686_ACCEL_DATA_X1_UI, packet + 1, 6);
		memcpy(hw.host + ICM45686_GYRO_DATA_X1_UI, packet + 7, 6);
		float direct_a[3], direct_g[3], fifo_a[3], fifo_g[3];
		icm45_accel_read(direct_a);
		icm45_gyro_read(direct_g);
		assert(icm45_fifo_process(0, packet, fifo_a, fifo_g) == (SENSOR_FIFO_ACCEL | SENSOR_FIFO_GYRO));
		for (unsigned axis = 0; axis < 3; axis++) {
			assert(direct_a[axis] == counts[n][axis] / 1024.0f);
			assert(direct_g[axis] == counts[n][axis] * (125.0f / 1024.0f));
			assert(direct_a[axis] == fifo_a[axis]);
			assert(direct_g[axis] == fifo_g[axis]);
		}
	}
}

static void append_frame(unsigned id)
{
	/* Decode the actual init writes, never seed a desired mode in the fixture.
	 * This model only produces the configured 20-byte accel+gyro hires format. */
	unsigned mode = (hw.host[ICM45686_FIFO_CONFIG0] >> 6) & 3;
	if ((mode != 1 && mode != 2) || (hw.host[ICM45686_FIFO_CONFIG3] & 0x3f) != 0x0f) {
		return;
	}
	/* ODR events advance absolute time even when there is no FIFO space. */
	hw.fifo_time_us += hw.fifo_period_us;
	assert(hw.fifo_capacity > 0 && hw.fifo_capacity <= ARRAY_SIZE(hw.fifo));
	if (hw.fifo_count == hw.fifo_capacity) {
		if (mode == 2) {
			return; /* Stop-on-full preserves queued frames, drops this new one. */
		}
		hw.fifo_count--;
		memmove(hw.fifo, hw.fifo + 1, hw.fifo_count * 20);
	}
	assert(id < 32); /* Keep the encoded acceleration within signed 16-bit range. */
	uint8_t *frame = hw.fifo[hw.fifo_count++];
	memset(frame, 0, 20);
	frame[0] = 0x78;
	put_be16(frame + 1, hw.fifo_corrupt ? 0 : id * 1024);
	put_be16(frame + 13, id * 128);
	if ((hw.host[0x22] & 2) && (hw.ireg[TOP(0x58)] & 1)) {
		assert((hw.host[0x23] & 0x40) == 0);
		unsigned tick_us = hw.host[0x23] & 0x20 ? 16 : 1;
		put_be16(frame + 15, (uint16_t)(hw.fifo_time_us / tick_us));
	}
	/* DS-000577 section 17.31: reset comparator is equality; bit3
	 * selects >=, not >. Model write-triggered interrupts, not register echoes. */
	unsigned threshold = hw.host[ICM45686_FIFO_CONFIG1_0] | (unsigned)hw.host[ICM45686_FIFO_CONFIG1_0 + 1] << 8;
	bool reached = hw.host[0x20] & 8 ? hw.fifo_count >= threshold : hw.fifo_count == threshold;
	if (threshold && reached && (hw.host[ICM45686_INT1_CONFIG0] & 2)) {
		hw.fifo_events++;
	}
}

static void expect_frame_channels(uint8_t *data, unsigned index, unsigned id, int expected_channels)
{
	float a[3], g[3];
	assert(icm45_fifo_process(index, data, a, g) == expected_channels);
	assert(a[0] == (float)id);
	assert(a[1] == 0 && a[2] == 0);
	assert(g[0] == 0 && g[1] == 0 && g[2] == 0);
}

static void expect_frame(uint8_t *data, unsigned index, unsigned id)
{
	expect_frame_channels(data, index, id, SENSOR_FIFO_ACCEL | SENSOR_FIFO_GYRO);
}

static void test_periodic_pending_does_not_block_fifo(void)
{
	reset_model(true);
	hw.duration = 5000;
	set_sample(0x20);
	uint8_t out[3] = {0xa5, 0xa5, 0xa5};
	unsigned sleeps = hw.usleep_calls, go = hw.go_count;
	uint64_t started = hw.now;
	assert(hw.ext->ext_read_frame(hw.external_address, 0x08, 0, 1, out, sizeof(out)) == -EAGAIN);
	assert(hw.busy && hw.go_count == go + 1 && hw.usleep_calls == sleeps);
	assert(hw.now - started < hw.duration);
	for (unsigned id = 1; id <= 3; id++) {
		uint64_t before = hw.now;
		unsigned snapshots = hw.status_reads;
		assert(hw.ext->ext_read_frame(hw.external_address, 0x08, 0, 1, out, sizeof(out)) == -EAGAIN);
		assert(hw.status_reads == snapshots + 1); /* One read-clear STATUS snapshot. */
		assert(hw.usleep_calls == sleeps && hw.now - before < hw.duration);
		assert(out[0] == 0xa5 && out[1] == 0xa5 && out[2] == 0xa5);
		assert(hw.go_count == go + 1 && hw.busy);
		/* A slow external transaction must not stop 20-byte inertial FIFO work. */
		uint8_t fifo[20];
		append_frame(id);
		assert(icm45_fifo_read(fifo, sizeof(fifo)) == 1);
		expect_frame(fifo, 0, id);
		advance(1000);
	}
	set_sample(0x40);
	advance(hw.duration);
	set_sample(0x60);
	assert(hw.ext->ext_read_frame(hw.external_address, 0x08, 0, 1, out, sizeof(out)) == 0);
	expect_sample(out, 0x40, sizeof(out));
	assert(hw.go_count == go + 2 && hw.usleep_calls == sleeps);
}

static void test_periodic_deadline_and_terminal_precedence(void)
{
	reset_model(true);
	hw.duration = 5000;
	hw.stuck = true;
	uint8_t out = 0xa5;
	unsigned sleeps = hw.usleep_calls, go = hw.go_count;
	assert(hw.ext->ext_read_frame(hw.external_address, 0x08, 0, 1, &out, 1) == -EAGAIN);
	advance(8000);
	assert(hw.ext->ext_read_frame(hw.external_address, 0x08, 0, 1, &out, 1) == -EAGAIN);
	advance(3000);
	assert(hw.ext->ext_read_frame(hw.external_address, 0x08, 0, 1, &out, 1) == -ETIMEDOUT);
	assert(out == 0xa5 && hw.busy && hw.go_count == go + 1 && hw.usleep_calls == sleeps);
	/* A timed-out but possibly still running GO must be drained, not reused. */
	hw.stuck = false;
	advance(hw.duration);
	set_sample(0x70);
	assert(read_sample(0x08, &out, 1) == 0 && out == 0x70);
	assert(hw.go_count == go + 3);

	/* BUSY observed before the deadline is not enough: a slow STATUS
	 * transfer can cross the deadline before the result reaches the caller. */
	reset_model(true);
	hw.duration = 5000;
	hw.stuck = true;
	out = 0xa5;
	sleeps = hw.usleep_calls;
	assert(hw.ext->ext_read_frame(hw.external_address, 0x08, 0, 1, &out, 1) == -EAGAIN);
	hw.latency = 700;
	advance(9000);
	assert(hw.ext->ext_read_frame(hw.external_address, 0x08, 0, 1, &out, 1) == -ETIMEDOUT);
	assert(out == 0xa5 && hw.usleep_calls == sleeps);
	hw.stuck = false;
	advance(hw.duration);

	/* A terminal status takes precedence over elapsed time: a late NACK is
	 * reported as NACK, and a late successful snapshot is still consumable. */
	reset_model(true);
	hw.duration = 11000;
	hw.nack = 1;
	out = 0xa5;
	assert(hw.ext->ext_read_frame(hw.external_address, 0x08, 0, 1, &out, 1) == -EAGAIN);
	advance(hw.duration);
	assert(hw.ext->ext_read_frame(hw.external_address, 0x08, 0, 1, &out, 1) == -ENXIO);
	assert(out == 0xa5);

	reset_model(true);
	hw.duration = 11000;
	set_sample(0x31);
	assert(hw.ext->ext_read_frame(hw.external_address, 0x08, 0, 1, &out, 1) == -EAGAIN);
	advance(hw.duration);
	set_sample(0x51);
	assert(hw.ext->ext_read_frame(hw.external_address, 0x08, 0, 1, &out, 1) == 0);
	assert(out == 0x31);

	/* Failed STATUS transport takes precedence and invalidates ownership. */
	reset_model(true);
	hw.duration = 5000;
	out = 0xa5;
	assert(hw.ext->ext_read_frame(hw.external_address, 0x08, 0, 1, &out, 1) == -EAGAIN);
	fail_on(READ, TOP(ICM45686_I2CM_STATUS), 0, false);
	assert(hw.ext->ext_read_frame(hw.external_address, 0x08, 0, 1, &out, 1) == -EIO);
	expect_failure_stopped();
	assert(out == 0xa5);
	advance(hw.duration);
	set_sample(0x75);
	assert(read_sample(0x08, &out, 1) == 0 && out == 0x75);
}

static void test_icm45686_fifo_lone_frame(void)
{
	reset_model(false);
	uint8_t data[20];
	assert(icm45_fifo_read(data, sizeof(data)) == 0);
	assert(hw.fifo_reads == 0);
	append_frame(1);
	assert(icm45_fifo_read(data, sizeof(data)) == 1);
	expect_frame(data, 0, 1);
	assert(hw.fifo_count == 0);
	assert(icm45_temp_read() == 26.0f);
	/* Empty-to-new-frame must not corrupt the next conversion or retain it. */
	append_frame(2);
	assert(icm45_fifo_read(data, sizeof(data)) == 1);
	expect_frame(data, 0, 2);
	assert(hw.fifo_count == 0);
	assert(icm45_temp_read() == 27.0f);
}

static void test_icm45686_fifo_bounded_reads(void)
{
	reset_model(false);
	uint8_t data[61];
	memset(data, 0xa5, sizeof(data));
	for (unsigned id = 1; id <= 4; id++) {
		append_frame(id);
	}
	hw.stale_count = true; /* First count is 5; second is the actual 4. */
	assert(icm45_fifo_read(data, 59) == 2);
	expect_frame(data, 0, 1);
	expect_frame(data, 1, 2);
	for (unsigned i = 40; i < sizeof(data); i++) {
		assert(data[i] == 0xa5);
	}
	assert(hw.fifo_count == 2);
	assert(icm45_fifo_read(data, 0) == 0);
	assert(icm45_fifo_read(data, 19) == 0);
	assert(hw.fifo_reads == 1 && hw.fifo_count == 2);
	/* The complete remainder fits; no frame may be held back. */
	assert(icm45_fifo_read(data, sizeof(data)) == 2);
	expect_frame(data, 0, 3);
	expect_frame(data, 1, 4);
	assert(hw.fifo_count == 0);

	append_frame(5);
	hw.count_reads = 0; /* A stale first count must not cause a FIFO over-read. */
	assert(icm45_fifo_read(data, sizeof(data)) == 1);
	expect_frame(data, 0, 5);
	assert(hw.fifo_count == 0);
	assert(icm45_fifo_read(data, sizeof(data)) == 0);
	assert(hw.fifo_reads == 3);
	assert(hw.gyro_discontinuities == 0);
}

static void test_icm45686_fifo_full_progress(void)
{
	reset_model(false);
	hw.fifo_capacity = 4; /* Exercise full with representable sample IDs. */
	hw.fifo_time_us = 1040000; /* The 16-bit, 16 µs counter wraps between frames 1 and 2. */
	icm45_setup_DRDY(2);
	uint8_t data[80];
	for (unsigned id = 1; id <= 5; id++) {
		append_frame(id);
	}
	assert(hw.fifo_count == 4 && hw.fifo_events == 1);
	/* Full must retain the oldest frame, not overwrite it with frame 5. */
	assert(icm45_fifo_read(data, 20) == 1);
	expect_frame(data, 0, 1);
	assert(hw.gyro_discontinuities == 0);
	assert(hw.fifo_count == 3);
	append_frame(6); /* The partial read released one slot. */
	append_frame(7); /* Full again: this new frame must be dropped. */
	assert(hw.fifo_count == 4 && hw.fifo_events == 1);
	assert(icm45_fifo_read(data, sizeof(data)) == 4);
	assert(hw.gyro_discontinuities == 0);
	expect_frame(data, 0, 2);
	expect_frame(data, 1, 3);
	expect_frame(data, 2, 4);
	assert(hw.gyro_discontinuities == 0);
	expect_frame(data, 3, 6);
	assert(hw.gyro_discontinuities == 1);
	assert(hw.fifo_count == 0);
	/* Equality has no fresh edge while above the threshold. After draining
	 * below it, another complete batch must create an event and readable data. */
	append_frame(8);
	assert(hw.fifo_events == 1);
	append_frame(9);
	assert(hw.fifo_events == 2);
	assert(icm45_fifo_read(data, sizeof(data)) == 2);
	assert(hw.gyro_discontinuities == 1);
	expect_frame(data, 0, 8);
	assert(hw.gyro_discontinuities == 2);
	expect_frame(data, 1, 9);
	assert(hw.gyro_discontinuities == 2);
	assert(hw.fifo_count == 0);

	/* Full is not loss if the next conversion arrives after a read. */
	for (unsigned id = 10; id <= 13; id++) {
		append_frame(id);
	}
	assert(hw.fifo_count == 4);
	assert(icm45_fifo_read(data, 20) == 1);
	expect_frame(data, 0, 10);
	append_frame(14);
	assert(icm45_fifo_read(data, sizeof(data)) == 4);
	for (unsigned i = 0; i < 4; i++) {
		expect_frame(data, i, 11 + i);
	}
	assert(hw.gyro_discontinuities == 2);
}

static void test_icm45686_fifo_multirate_gap(void)
{
	reset_model(false);
	hw.fifo_period_us = 2500;
	float accel, gyro;
	assert(icm45_update_odr(0.0025f, 0.005f, &accel, &gyro) == 0);
	assert(accel == 0.0025f && gyro == 0.005f);
	hw.fifo_capacity = 4;
	for (unsigned id = 1; id <= 4; id++) {
		append_frame(id);
		if (id % 2 == 0) {
			for (unsigned axis = 0; axis < 3; axis++) {
				put_be16(hw.fifo[id - 1] + 7 + 2 * axis, INT16_MIN);
			}
		}
	}
	append_frame(5); /* This gyro conversion is dropped. */
	uint8_t data[80];
	assert(icm45_fifo_read(data, sizeof(data)) == 4);
	for (unsigned i = 0; i < 4; i++) {
		expect_frame_channels(data, i, i + 1,
			((i + 1) % 2 == 0) ? SENSOR_FIFO_ACCEL : (SENSOR_FIFO_ACCEL | SENSOR_FIFO_GYRO));
		assert(hw.gyro_discontinuities == 0);
	}
	append_frame(6);
	for (unsigned axis = 0; axis < 3; axis++) {
		put_be16(hw.fifo[0] + 7 + 2 * axis, INT16_MIN);
	}
	append_frame(7);
	assert(icm45_fifo_read(data, sizeof(data)) == 2);
	expect_frame_channels(data, 0, 6, SENSOR_FIFO_ACCEL);
	assert(hw.gyro_discontinuities == 0);
	expect_frame(data, 1, 7);
	assert(hw.gyro_discontinuities == 1);
}

static void test_icm45686_fifo_failures(void)
{
	/* A cached FIFO temperature must never survive an empty or failed
	 * acquisition. The direct temperature register now describes 35 C. */
	for (unsigned failure = 0; failure < 4; failure++) {
		reset_model(false);
		uint8_t data[40];
		append_frame(1);
		assert(icm45_fifo_read(data, sizeof(data)) == 1);
		expect_frame(data, 0, 1);
		assert(icm45_temp_read() == 26.0f);
		put_be16(hw.host + ICM45686_TEMP_DATA1_UI, 1280);
		if (failure < 3) {
			if (failure == 2) {
				hw.fifo_time_us += 10000; /* Do not double-report after a destructive read failure. */
			}
			append_frame(3);
			fail_on(READ, failure < 2 ? ICM45686_FIFO_COUNT_0 : ICM45686_FIFO_DATA, failure == 1 ? 1 : 0, false);
		}
		assert(icm45_fifo_read(data, sizeof(data)) == 0);
		assert(hw.gyro_discontinuities == (failure == 2 ? 1U : 0U));
		assert(icm45_temp_read() == 35.0f);
		assert(hw.fifo_count == (failure < 3 ? 1 : 0));
		if (failure < 3) {
			assert(!hw.fault.armed);
			assert(icm45_fifo_read(data, sizeof(data)) == 1);
			expect_frame(data, 0, 3);
			assert(hw.gyro_discontinuities == (failure == 2 ? 1U : 0U));
		}
	}
}

static void test_icm45686_watermark_progress(void)
{
	const uint8_t regs[] = {ICM45686_FIFO_CONFIG1_0, ICM45686_INT1_CONFIG0};
	for (size_t i = 0; i < ARRAY_SIZE(regs); i++) {
		reset_model(false);
		fail_on(WRITE, regs[i], 0, false);
		assert(icm45_setup_DRDY(2) == 0);
		expect_failure_stopped();
	}
	for (unsigned batch = 1; batch <= 2; batch++) {
		reset_model(false);
		assert(icm45_setup_DRDY(batch) != 0);
		uint8_t data[40];
		unsigned next_id = 1;
		for (unsigned cycle = 0; cycle < 3; cycle++) {
			for (unsigned n = 0; n < batch; n++) {
				append_frame(next_id++);
				assert(hw.fifo_events == cycle + (n + 1 == batch));
			}
			assert(hw.fifo_events == cycle + 1);
			assert(icm45_fifo_read(data, sizeof(data)) == batch);
			for (unsigned n = 0; n < batch; n++) {
				expect_frame(data, n, 1 + cycle * batch + n);
			}
			assert(hw.fifo_count == 0);
		}
	}
	reset_model(false);
	assert(icm45_setup_DRDY(0) != 0);
	append_frame(1);
	append_frame(2);
	assert(hw.fifo_events == 0);
}

static void test_icm45686_temperature_sentinel(void)
{
	reset_model(false);
	uint8_t data[60];
	put_be16(hw.host + ICM45686_TEMP_DATA1_UI, 1280);
	append_frame(1);
	put_be16(hw.fifo[0] + 13, INT16_MIN);
	assert(icm45_fifo_read(data, sizeof(data)) == 1);
	assert(icm45_temp_read() == 35.0f);
	append_frame(1);
	append_frame(2);
	append_frame(3);
	put_be16(hw.fifo[0] + 13, INT16_MIN);
	assert(icm45_fifo_read(data, sizeof(data)) == 3);
	assert(icm45_temp_read() == 27.5f);
}

static void test_icm45686_header_flags(void)
{
	for (unsigned header = 0; header < 256; header++) {
		reset_model(false);
		append_frame(2);
		hw.fifo[0][0] = header;
		put_be16(hw.host + ICM45686_TEMP_DATA1_UI, 1280);
		uint8_t data[20];
		assert(icm45_fifo_read(data, sizeof(data)) == 1);
		assert(hw.gyro_discontinuities == 0);
		float a[3] = {77, 77, 77}, g[3] = {88, 88, 88};
		if (header >= 0x78 && header <= 0x7b) {
			assert(icm45_fifo_process(0, data, a, g) == (SENSOR_FIFO_ACCEL | SENSOR_FIFO_GYRO));
			assert(a[0] == 2 && g[0] == 0);
			assert(icm45_temp_read() == 27);
			assert(hw.gyro_discontinuities == 0);
		} else {
			assert(icm45_fifo_process(0, data, a, g) == 0);
			assert(a[0] == 77 && g[0] == 88);
			assert(icm45_temp_read() == 35);
			assert(hw.gyro_discontinuities == 1);
		}
	}
}

static void test_icm45686_hires_vectors(void)
{
	uint8_t packet[40] = {0};
	uint8_t *p = packet + 20;
	p[0] = 0x7b;
	put_be16(p + 1, -1);
	put_be16(p + 7, -1);
	p[17] = 0xff;
	float a[3], g[3];
	assert(icm45_fifo_process(1, packet, a, g) == (SENSOR_FIFO_ACCEL | SENSOR_FIFO_GYRO));
	assert(a[0] == -1.0f / 16384 && g[0] == -125.0f / 16384);
	for (unsigned axis = 0; axis < 3; axis++)
		put_be16(p + 7 + axis * 2, INT16_MIN);
	assert(icm45_fifo_process(1, packet, a, g) == SENSOR_FIFO_ACCEL);
	assert(a[0] == -1.0f / 16384 && g[0] == 0 && g[1] == 0 && g[2] == 0);
	for (unsigned axis = 0; axis < 3; axis++)
		put_be16(p + 1 + axis * 2, INT16_MIN);
	a[0] = 77; g[0] = 88;
	assert(icm45_fifo_process(1, packet, a, g) == 0);
	assert(a[0] == 77 && g[0] == 88);
}

int main(int argc, char **argv)
{
	if (argc == 2 && strcmp(argv[1], "--read-clear-witness") == 0) {
		test_mmc_read_clear_after_command();
		puts("MMC read-clear ownership witness passed");
		return 0;
	}
	test_icm45686_direct_units();
	test_icm45686_fifo_lone_frame();
	test_icm45686_fifo_bounded_reads();
	test_icm45686_fifo_full_progress();
	test_icm45686_fifo_multirate_gap();
	test_icm45686_fifo_failures();
	test_icm45686_watermark_progress();
	test_icm45686_temperature_sentinel();
	test_icm45686_header_flags();
	test_icm45686_hires_vectors();
	test_periodic_pending_does_not_block_fifo();
	test_periodic_deadline_and_terminal_precedence();
	test_prefetch_snapshot();
	test_mmc_read_clear_after_command();
	test_incidental_read_restores_active_periodic();
	test_command_failure_leaves_periodic_dormant();
	test_failed_incidental_read_does_not_restore();
	test_frame_boundaries();
	test_disabled_prefetch_lifecycle();
	test_prefetch_policy_toggle();
	test_error_completions();
	test_transfer_faults();
	test_write_faults();
	test_setup_failures();
	test_elapsed_deadline();
	test_shutdown_recovers_failed_drain();
	test_shutdown_reports_reset_write_failure();
	test_wom_wake(false);
	test_wom_wake(true);
	test_wom_status_failure();
	printf("IREG: minimum_inter_access_gap_us=%llu\n", (unsigned long long)minimum_ireg_gap);
	puts("ICM45686 actual-driver register regressions passed");
	return 0;
}
