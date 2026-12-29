#include <errno.h>
#include <math.h>
#include <string.h>

#include <zephyr/logging/log.h>
#include <hal/nrf_gpio.h>

#include "LSM6DSV_internal.h"
#include "lsm6dsx_io.h"
#include "sensor/sensor_none.h"

#define PACKET_SIZE LSM6DSV_PACKET_SIZE
LOG_MODULE_REGISTER(LSM6DSV, LOG_LEVEL_INF);

static float accel_sensitivity = 16.0f / 32768.0f;
static float gyro_sensitivity = 0.070f;

static uint8_t accel_fs = FS_XL_16G;
static uint8_t gyro_fs = FS_G_2000DPS;

static const float odr_rates[]
	= {7680.0f, 3840.0f, 1920.0f, 960.0f, 480.0f, 240.0f, 120.0f, 60.0f, 30.0f, 15.0f, 7.5f};
static const uint8_t odr_values[]
	= {ODR_7_68kHz,
	   ODR_3_84kHz,
	   ODR_1_92kHz,
	   ODR_960Hz,
	   ODR_480Hz,
	   ODR_240Hz,
	   ODR_120Hz,
	   ODR_60Hz,
	   ODR_30Hz,
	   ODR_15Hz,
	   ODR_7_5Hz};

// Store chip type: 0x70 for LSM6DSV, 0x71 for LSM6DSV16B/ISM330BX
static uint8_t chip_who_am_i = 0x70;

static uint8_t last_accel_mode = 0xff;
static uint8_t last_gyro_mode = 0xff;
static uint8_t last_accel_odr = 0xff;
static uint8_t last_gyro_odr = 0xff;

static float freq_scale = 1; // ODR is scaled by INTERNAL_FREQ_FINE

#define LSM6DSV_FIFO_MODE_BYPASS 0x00
#define LSM6DSV_FIFO_MODE_CONTINUOUS 0x06
#define LSM6DSV_UNKNOWN_TAG_RESYNC_THRESHOLD 4

static uint8_t lsm_unknown_tag_count = 0;

int lsm_fifo_resync(const char *reason)
{
	LOG_WRN("Resyncing FIFO: %s", reason);
#if CONFIG_SENSOR_USE_MAGNETOMETER
	lsm_ext_invalidate_fifo();
#endif
	/* BYPASS discards an unknown number of queued gyro intervals. Report the
	 * break even if recovery I/O fails; no later vector can fill this gap. */
	sensor_gyro_report_discontinuity();
	int err = ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_FIFO_CTRL4, LSM6DSV_FIFO_MODE_BYPASS);
	// Preserve both settling delays; their required margin has not been verified.
	k_usleep(350);
	err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_FIFO_CTRL4, LSM6DSV_FIFO_MODE_CONTINUOUS);
	k_usleep(350);
#if CONFIG_SENSOR_USE_MAGNETOMETER
	if (err && lsm_ext_is_continuous_active()) {
		/* A failed flush cannot establish a clean FIFO boundary. */
		lsm_ext_stop_continuous(SSI_UNREPORTED);
	}
#endif
	lsm_unknown_tag_count = 0;
	return err;
}

int lsm_init(
	float clock_rate,
	float accel_period_s,
	float gyro_period_s,
	float *accel_actual_period_s,
	float *gyro_actual_period_s
)
{
	(void)clock_rate; // This device uses its internal clock.
	// setup interface for SPI
	LOG_INF("Initializing LSM6DSV...");
	sensor_interface_spi_configure(SENSOR_INTERFACE_DEV_IMU, MHZ(10), 0);

	int err = 0;
#if CONFIG_SENSOR_USE_MAGNETOMETER
	err = lsm_ext_reset_stream(SSI_REPORT);
	if (err) {
		return err;
	}
	lsm_ext_set_scanning_mode(false); // Keep the magnetometer's prefetch policy across IMU init.
#endif

	// Read WHO_AM_I to verify communication
	uint8_t who_am_i = 0;
	err |= ssi_reg_read_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_WHO_AM_I, &who_am_i);
	LOG_INF("WHO_AM_I = 0x%02X (expected 0x70/0x71)", who_am_i);
	if (who_am_i != 0x70 && who_am_i != 0x71) // 0x70 for LSM6DSV, 0x71 for LSM6DSV16B/ISM330BX
	{
		if (!err) {
			LOG_ERR("Invalid WHO_AM_I value");
		}
		return -1;
	}

	// Store chip type for data order handling
	chip_who_am_i = who_am_i;

	// Leave WOM without a soft reset. Clear wake routing and FIFO state, then
	// start accel/gyro at the target ODR while the remaining configuration runs.
	err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_INT1_CTRL, 0x00);
	err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_MD1_CFG, 0x00);
	err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_FUNCTIONS_ENABLE, 0x00);
	err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_TAP_CFG0, 0x00); // Fast wake retains SLOPE_FDS.
	err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_FIFO_CTRL3, 0x00);
	err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_FIFO_CTRL4, LSM6DSV_FIFO_MODE_BYPASS);

	// Re-enable SHUB_PU_EN if sensor hub (ext interface) was configured during scan.
	uint8_t if_cfg = 0x18; // INT H_LACTIVE active low, PP_OD open-drain
#if CONFIG_SENSOR_USE_MAGNETOMETER
	if (sensor_interface_ext_get() != NULL) {
		if_cfg |= 0x40; // SHUB_PU_EN: enable internal pull-up for auxiliary I2C
	}
#endif
	err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_IF_CFG, if_cfg);

	uint8_t internal_freq_raw = 0;
	err |= ssi_reg_read_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_INTERNAL_FREQ_FINE, &internal_freq_raw); // affects ODR
	int8_t internal_freq_fine = (int8_t)internal_freq_raw;
	freq_scale = 1.0f + 0.0013f * (float)internal_freq_fine;
	LOG_INF("INTERNAL_FREQ_FINE = %d, freq_scale = %.6f", internal_freq_fine, (double)freq_scale);

	last_accel_mode = 0xff;
	last_gyro_mode = 0xff;
	last_accel_odr = 0xff;
	last_gyro_odr = 0xff;
	err |= lsm_update_odr(accel_period_s, gyro_period_s, accel_actual_period_s, gyro_actual_period_s);

	// Gyro full scale and LPF1: encoding 010 is ST's GY_LIGHT filter selection.
	uint8_t ctrl6_val = (0x02 << 4) | gyro_fs; // LPF1_G_BW=010, gyro FS
	err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_CTRL6, ctrl6_val);

	// Enable gyro digital LPF1 in CTRL7
	// LPF1_G_EN (bit 0): 1 = enable gyro LPF1 filter
	err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_CTRL7, 0x01);

	// Accel full scale and LPF2: encoding 000 is ST's XL_ULTRA_LIGHT selection.
	uint8_t ctrl8_val = (0x00 << 5) | accel_fs;
	err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_CTRL8, ctrl8_val);

	// Enable accel LPF2 (low-pass mode) in CTRL9
	// LPF2_XL_EN (bit 3): 1 = enable second-stage LPF2
	// HP_SLOPE_XL_EN (bit 4): 0 = low-pass filter path selected
	err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_CTRL9, 0x08); // LPF2_XL_EN=1

	// Read back to verify FS + LPF configuration
	uint8_t ctrl6_readback = 0, ctrl7_readback = 0, ctrl8_readback = 0, ctrl9_readback = 0;
	err |= ssi_reg_read_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_CTRL6, &ctrl6_readback);
	err |= ssi_reg_read_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_CTRL7, &ctrl7_readback);
	err |= ssi_reg_read_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_CTRL8, &ctrl8_readback);
	err |= ssi_reg_read_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_CTRL9, &ctrl9_readback);
	LOG_INF(
		"CTRL6 write=0x%02X rb=0x%02X, CTRL7 write=0x01 rb=0x%02X, CTRL8 write=0x%02X rb=0x%02X, CTRL9 write=0x08 "
		"rb=0x%02X",
		ctrl6_val,
		ctrl6_readback,
		ctrl7_readback,
		ctrl8_val,
		ctrl8_readback,
		ctrl9_readback
	);

	// Enable FIFO in continuous mode
	err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_FIFO_CTRL4, LSM6DSV_FIFO_MODE_CONTINUOUS);
	lsm_unknown_tag_count = 0;

	// Read back to verify FIFO mode
	uint8_t fifo_ctrl4_readback = 0;
	err |= ssi_reg_read_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_FIFO_CTRL4, &fifo_ctrl4_readback);
	LOG_INF("FIFO_CTRL4 write=0x%02X readback=0x%02X", LSM6DSV_FIFO_MODE_CONTINUOUS, fifo_ctrl4_readback);

	if (!err) {
		LOG_INF("LSM6DSV initialization complete");
	}
	return (err < 0 ? err : 0);
}

int lsm_shutdown(void)
{
#if CONFIG_SENSOR_USE_MAGNETOMETER
	lsm_ext_reset_stream(SSI_REPORT);
#endif
	lsm_unknown_tag_count = 0;
	last_accel_odr = 0xff; // reset last odr
	last_gyro_odr = 0xff;  // reset last odr
	return lsm6dsx_reset();
}

void lsm_update_fs(float accel_range, float gyro_range, float *accel_actual_range, float *gyro_actual_range)
{
	if (accel_range > 8) {
		accel_fs = FS_XL_16G;
		accel_range = 16;
	} else if (accel_range > 4) {
		accel_fs = FS_XL_8G;
		accel_range = 8;
	} else if (accel_range > 2) {
		accel_fs = FS_XL_4G;
		accel_range = 4;
	} else {
		accel_fs = FS_XL_2G;
		accel_range = 2;
	}

	if (gyro_range > 2000) {
		gyro_fs = FS_G_4000DPS;
		gyro_range = 4000;
	} else if (gyro_range > 1000) {
		gyro_fs = FS_G_2000DPS;
		gyro_range = 2000;
	} else if (gyro_range > 500) {
		gyro_fs = FS_G_1000DPS;
		gyro_range = 1000;
	} else if (gyro_range > 250) {
		gyro_fs = FS_G_500DPS;
		gyro_range = 500;
	} else if (gyro_range > 125) {
		gyro_fs = FS_G_250DPS;
		gyro_range = 250;
	} else {
		gyro_fs = FS_G_125DPS;
		gyro_range = 125;
	}

	accel_sensitivity = accel_range / 32768.0f;
	gyro_sensitivity = 35.0f * gyro_range / 1000000.0f;

	*accel_actual_range = accel_range;
	*gyro_actual_range = gyro_range;
}

int lsm_update_odr(float accel_period_s, float gyro_period_s, float *accel_actual_period_s, float *gyro_actual_period_s)
{
	int requested_odr_hz;
	uint8_t accel_mode;
	uint8_t gyro_mode;
	uint8_t accel_odr_bits = ODR_OFF;
	uint8_t gyro_odr_bits = ODR_OFF;

	// Calculate accel
	// Note: freq_scale adjusts the actual output rate (e.g., 960Hz * 0.96 = ~923Hz)
	// but does NOT affect ODR register selection - we select based on nominal rate
	if (accel_period_s <= 0 || accel_period_s == INFINITY) // off, standby interpreted as off
	{
		accel_mode = OP_MODE_XL_HP;
		accel_period_s = 0;
	} else {
		accel_mode = OP_MODE_XL_HP;
		requested_odr_hz = 1 / accel_period_s;
		for (size_t i = 0; i < ARRAY_SIZE(odr_rates); i++) {
			if (i + 1 < ARRAY_SIZE(odr_rates) && requested_odr_hz <= odr_rates[i + 1]) {
				continue;
			}
			accel_odr_bits = odr_values[i];
			accel_period_s = 1.0f / odr_rates[i];
			break;
		}
	}
	accel_period_s /= freq_scale; // scale by internal freq adjustment

	// Calculate gyro
	// Note: freq_scale adjusts the actual output rate but does NOT affect ODR register selection
	if (gyro_period_s <= 0) // power-down
	{
		gyro_mode = OP_MODE_G_HP;
		gyro_period_s = 0;
	} else if (gyro_period_s == INFINITY) // sleep
	{
		gyro_mode = OP_MODE_G_SLEEP;
		// ODR_G = 0 powers down the gyro even if OP_MODE_G selects sleep.
		gyro_odr_bits = last_gyro_odr >= ODR_7_5Hz && last_gyro_odr <= ODR_7_68kHz ? last_gyro_odr : ODR_7_5Hz;
		gyro_period_s = 0;
	} else {
		gyro_mode = OP_MODE_G_HP;
		requested_odr_hz = 1 / gyro_period_s;
		for (size_t i = 0; i < ARRAY_SIZE(odr_rates); i++) {
			if (i + 1 < ARRAY_SIZE(odr_rates) && requested_odr_hz <= odr_rates[i + 1]) {
				continue;
			}
			gyro_odr_bits = odr_values[i];
			gyro_period_s = 1.0f / odr_rates[i];
			break;
		}
	}
	gyro_period_s /= freq_scale; // scale by internal freq adjustment

	if (last_accel_mode == accel_mode && last_gyro_mode == gyro_mode && last_accel_odr == accel_odr_bits
		&& last_gyro_odr == gyro_odr_bits) {
		*accel_actual_period_s = accel_period_s;
		*gyro_actual_period_s = gyro_period_s;
		return 0; /* already configured — success for err|= callers */
	}

	uint8_t ctrl1_config = accel_mode << 4 | accel_odr_bits;
	uint8_t ctrl2_config = gyro_mode << 4 | gyro_odr_bits;
	uint8_t fifo_ctrl3_config = accel_odr_bits | (gyro_mode == OP_MODE_G_SLEEP ? 0 : gyro_odr_bits << 4);

	LOG_INF(
		"CTRL1 write=0x%02X (OP_MODE_XL=%d, ODR_XL=%d), CTRL2 write=0x%02X (OP_MODE_G=%d, ODR_G=%d)",
		ctrl1_config,
		accel_mode,
		accel_odr_bits,
		ctrl2_config,
		gyro_mode,
		gyro_odr_bits
	);

	int err = ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_CTRL1, ctrl1_config); // set accel ODR and mode
	err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_CTRL2, ctrl2_config);    // set gyro ODR and mode
	err |= ssi_reg_write_byte(
		SENSOR_INTERFACE_DEV_IMU,
		LSM6DSV_FIFO_CTRL3,
		fifo_ctrl3_config
	); // set accel and gyro batch rate

	// Read back to verify
	uint8_t ctrl1_readback = 0, ctrl2_readback = 0, fifo_ctrl3_readback = 0;
	err |= ssi_reg_read_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_CTRL1, &ctrl1_readback);
	err |= ssi_reg_read_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_CTRL2, &ctrl2_readback);
	err |= ssi_reg_read_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_FIFO_CTRL3, &fifo_ctrl3_readback);
	LOG_INF(
		"CTRL1 readback=0x%02X, CTRL2 readback=0x%02X, FIFO_CTRL3 readback=0x%02X",
		ctrl1_readback,
		ctrl2_readback,
		fifo_ctrl3_readback
	);

	if (err) {
		return err;
	}

	last_accel_mode = accel_mode;
	last_gyro_mode = gyro_mode;
	last_accel_odr = accel_odr_bits;
	last_gyro_odr = gyro_odr_bits;
	*accel_actual_period_s = accel_period_s;
	*gyro_actual_period_s = gyro_period_s;

	return 0;
}

uint16_t lsm_fifo_read(uint8_t *data, uint16_t capacity_bytes)
{
	int err = 0;

	// DIFF_FIFO counts tagged packets (one tag byte plus six payload bytes).
	uint8_t raw_status[2];
	err = ssi_burst_read(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_FIFO_STATUS1, raw_status, 2);
	if (err) {
		lsm_fifo_resync("FIFO status read failed");
		return 0;
	}

	// DIFF_FIFO[8:0]: bit 0 of STATUS2 and all eight bits of STATUS1.
	uint16_t packet_count = (uint16_t)((raw_status[1] & LSM6DSV_FIFO_DIFF_8) << 8 | raw_status[0]);

	// Check for FIFO overflow (latched status, cleared on read)
	if (raw_status[1] & LSM6DSV_FIFO_OVR_LATCHED) {
		LOG_WRN("FIFO overflow detected - data may be lost");
		lsm_fifo_resync("overflow detected");
		return 0;
	}
	// Early return if FIFO is empty
	if (packet_count == 0) {
		return 0;
	}


	// Limit read to available buffer space; drain what fits instead of
	// resyncing and dropping the whole batch (a corrupted DIFF_FIFO or a
	// long preemption would otherwise cost 2x350us of resync sleeps).
	uint16_t raw_packet_count = packet_count;
	uint16_t packet_capacity = capacity_bytes / PACKET_SIZE;
	if (packet_count > packet_capacity) {
		LOG_WRN("FIFO read buffer limit reached, %u packets deferred", packet_count - packet_capacity);
		packet_count = packet_capacity;
	}
	if (packet_count == 0) {
		return 0;
	}

	// Read the bounded packet batch through the configured SSI transport.
	uint16_t bytes_to_read = packet_count * PACKET_SIZE;
	err = ssi_burst_read_interval(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_FIFO_DATA_OUT_TAG, data, bytes_to_read, PACKET_SIZE);
	if (err) {
		lsm_fifo_resync("FIFO data read failed");
		return 0;
	}

	/* STATUS2 is read-clear. Always check post-drain overrun while sensor-hub
	 * continuous FIFO records are stitched across slots, or when the FIFO was
	 * near full/deferred; otherwise the latched flag catches late overruns on
	 * the next frame's pre-read status check. */
	bool check_post_status = raw_packet_count >= 256 || raw_packet_count > packet_capacity;
#if CONFIG_SENSOR_USE_MAGNETOMETER
	check_post_status |= lsm_ext_is_continuous_active();
#endif
	if (check_post_status) {
		err = ssi_burst_read(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_FIFO_STATUS1, raw_status, 2);
		if (err || (raw_status[1] & LSM6DSV_FIFO_OVR_LATCHED)) {
			lsm_fifo_resync(err ? "FIFO post-read status failed" : "FIFO overflow during read");
			return 0;
		}
	}
	/* The sensor loop treats a nonempty batch with no inertial packets as a
	 * parse failure. Consume hub records here without returning them, while
	 * retaining all ordinary packets in their original order. */
	uint16_t kept = 0;
	for (uint16_t i = 0; i < packet_count; i++) {
		uint8_t *packet = data + i * PACKET_SIZE;
#if CONFIG_SENSOR_USE_MAGNETOMETER
		/* Fence counts physical pops, including hub records we strip below. */
		lsm_ext_fifo_packet(packet);
#endif
		uint8_t tag = packet[0] >> 3;
		if ((tag >= LSM6DSV_TAG_SENSORHUB_SLAVE0 && tag <= LSM6DSV_TAG_SENSORHUB_SLAVE3)
			|| tag == LSM6DSV_TAG_SENSORHUB_NACK) {
			continue;
		}
		if (kept != i) {
			memcpy(data + kept * PACKET_SIZE, packet, PACKET_SIZE);
		}
		kept++;
	}
	return kept;
}

int lsm_fifo_process(uint16_t index, uint8_t *data, float a[3], float g[3])
{
	const uint8_t *packet = data + index * PACKET_SIZE;
	// The 0x71 parts put accel samples in Z, Y, X order.
	int result = lsm6dsx_decode_tagged_fifo(packet, accel_sensitivity, gyro_sensitivity, chip_who_am_i == 0x71, a, g);
	if (result >= 0) {
		lsm_unknown_tag_count = 0;
		return result;
	}

	lsm_unknown_tag_count++;
	LOG_DBG("Skipping FIFO packet with tag 0x%02X (unknown_count=%u)", packet[0] >> 3, lsm_unknown_tag_count);
	if (lsm_unknown_tag_count >= LSM6DSV_UNKNOWN_TAG_RESYNC_THRESHOLD) {
		lsm_fifo_resync("consecutive unknown FIFO tags");
	}
	return 0;
}

void lsm_accel_read(float a[3])
{
	lsm6dsx_read_vector(LSM6DSV_OUTX_L_A, accel_sensitivity, chip_who_am_i == 0x71, a);
}

void lsm_gyro_read(float g[3])
{
	lsm6dsx_read_vector(LSM6DSV_OUTX_L_G, gyro_sensitivity, false, g);
}

float lsm_temp_read(void)
{
	return lsm6dsx_temp_read();
}

uint8_t lsm_setup_DRDY(uint16_t threshold)
{
	uint8_t gyro_odr = last_gyro_mode == OP_MODE_G_HP ? last_gyro_odr : 0;
	return lsm6dsx_setup_drdy(threshold, last_accel_odr, gyro_odr)
		? NRF_GPIO_PIN_PULLUP << 4 | NRF_GPIO_PIN_SENSE_LOW : 0;
}

static int lsm_clear_wom_sources(void)
{
	uint8_t source;
	int err = ssi_reg_read_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_WAKE_UP_SRC, &source);
	err |= ssi_reg_read_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_ALL_INT_SRC, &source);
	return err;
}

uint8_t lsm_setup_WOM(void)
{
	// Enter a clean WOM state explicitly. This path is exercised right before system-off,
	// and if FIFO / BDR / sensor-hub state is left running, wake-up can boot into a state
	// where FIFO no longer starts producing packets reliably.
	int err = 0;
#if CONFIG_SENSOR_USE_MAGNETOMETER
	err = lsm_ext_reset_stream(SSI_REPORT);
	if (err) {
		return 0xFF;
	}
#endif
	lsm_unknown_tag_count = 0;
	last_accel_mode = 0xff;
	last_gyro_mode = 0xff;
	last_accel_odr = 0xff;
	last_gyro_odr = 0xff;

	err = ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_INT1_CTRL, 0x00); // disable FIFO/BDR interrupt routing
	err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_MD1_CFG, 0x00);  // clear previous wake routing first
	err |= ssi_reg_write_byte(
		SENSOR_INTERFACE_DEV_IMU,
		LSM6DSV_FUNCTIONS_ENABLE,
		0x00
	);                                                                             // clear embedded interrupt enables
	err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_FIFO_CTRL3, 0x00); // stop FIFO batching for accel/gyro
	err |= ssi_reg_write_byte(
		SENSOR_INTERFACE_DEV_IMU,
		LSM6DSV_FIFO_CTRL4,
		LSM6DSV_FIFO_MODE_BYPASS
	); // flush FIFO / disable streaming
	err |= ssi_reg_write_byte(
		SENSOR_INTERFACE_DEV_IMU,
		LSM6DSV_CTRL2,
		OP_MODE_G_HP << 4 | ODR_OFF
	); // gyro fully off in WOM
	err |= ssi_reg_write_byte(
		SENSOR_INTERFACE_DEV_IMU,
		LSM6DSV_CTRL8,
		0xE0 | FS_XL_8G
	); // set accel FS, set HP_LPF2_XL_BW to lowest bandwidth, enable HP_REF_MODE (set HP_LPF2_XL_BW)
	err |= ssi_reg_write_byte(
		SENSOR_INTERFACE_DEV_IMU,
		LSM6DSV_CTRL1,
		OP_MODE_XL_LP1 << 4 | ODR_30Hz
	); // set accel low power mode 1, set accel ODR (enable accel)
	err |= ssi_reg_write_byte(
		SENSOR_INTERFACE_DEV_IMU,
		LSM6DSV_CTRL9,
		0x50
	); // enable HP_REF_MODE (set HP_REF_MODE_XL and HP_SLOPE_XL_EN)
	err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_TAP_CFG0, 0x10); // set SLOPE_FDS
	err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_WAKE_UP_THS, 0x04);
	err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_IF_CFG, 0x18); // Active-low, open-drain
	if (err) {
		return 0xFF;
	}

	k_msleep(100); // Three samples at 30 Hz before routing wake-up to INT1.
	if (lsm_clear_wom_sources()
		|| ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_FUNCTIONS_ENABLE, 0x80)
		|| ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_MD1_CFG, 0x20)) {
		return 0xFF;
	}
	k_msleep(40);
	if (lsm_clear_wom_sources()) {
		return 0xFF;
	}
	return NRF_GPIO_PIN_PULLUP << 4 | NRF_GPIO_PIN_SENSE_LOW; // active low
}

const sensor_imu_t sensor_imu_lsm6dsv = {
	lsm_init,
	lsm_shutdown,

	lsm_update_fs,
	lsm_update_odr,

	lsm_fifo_read,
	lsm_fifo_process,
	lsm_accel_read,
	lsm_gyro_read,
	lsm_temp_read,

	lsm_setup_DRDY,
	lsm_setup_WOM,

#if CONFIG_SENSOR_USE_MAGNETOMETER
	.ext_setup = lsm_ext_setup,
#else
	.ext_setup = NULL,
#endif
	.temp_reg_read = true,
};
