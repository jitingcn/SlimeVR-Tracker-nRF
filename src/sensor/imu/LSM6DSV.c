#include <errno.h>
#include <math.h>
#include <string.h>

#include <zephyr/logging/log.h>
#include <hal/nrf_gpio.h>

#include "LSM6DSV.h"
#include "../interface_internal.h"
#include "sensor/sensor_none.h"

#define PACKET_SIZE 7 // Hardware tag byte followed by six payload bytes.
LOG_MODULE_REGISTER(LSM6DSV, LOG_LEVEL_DBG);

// Shared with the existing LSM6DSM/DSO data path; these globals are not chip-private.
float accel_sensitivity = 16.0f / 32768.0f; // Default 16G (FS = ±16 g: 0.488 mg/LSB)
float gyro_sensitivity = 0.070f;            // Default 2000dps (FS = ±2000 dps: 70 mdps/LSB)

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

// Shared configuration cache used by the existing LSM6DSM/DSO implementation.
uint8_t last_accel_mode = 0xff;
uint8_t last_gyro_mode = 0xff;
uint8_t last_accel_odr = 0xff;
uint8_t last_gyro_odr = 0xff;

static float freq_scale = 1; // ODR is scaled by INTERNAL_FREQ_FINE

#define LSM6DSV_FIFO_MODE_BYPASS 0x00
#define LSM6DSV_FIFO_MODE_CONTINUOUS 0x06
#define LSM6DSV_UNKNOWN_TAG_RESYNC_THRESHOLD 4

static uint8_t lsm_unknown_tag_count = 0;

#if CONFIG_SENSOR_USE_MAGNETOMETER
static bool ext_continuous_active = false;
static void lsm_ext_invalidate_fifo(void);
static int lsm_ext_stop_continuous(enum ssi_reporting reporting);
#endif

static int lsm_fifo_resync(const char *reason)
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
	if (err && ext_continuous_active) {
		/* A failed flush cannot establish a clean FIFO boundary. */
		lsm_ext_stop_continuous(SSI_UNREPORTED);
	}
#endif
	lsm_unknown_tag_count = 0;
	return err;
}

#if CONFIG_SENSOR_USE_MAGNETOMETER
struct lsm_ext_read {
	uint8_t addr;
	uint8_t sub;
	uint8_t dummy;
	uint8_t word;
	uint8_t len; // register-data bytes, excluding dummy prefixes
};

struct lsm_ext_layout {
	uint8_t slots;
	uint8_t dummy;
	uint8_t data[LSM6DSV_SHUB_SLOTS];
	uint8_t total; // SENSOR_HUB_x bytes, including every dummy prefix
};

/* One configured stream owns the hardware master. A ready frame and an
 * in-progress group are separate so a new SLV0 cannot overwrite an unread
 * complete frame. All bytes include the per-slot dummy prefixes. */
static struct lsm_ext_read ext_cont;
static struct lsm_ext_layout ext_cont_layout;
static uint8_t ext_partial[LSM6DSV_SHUB_OUTPUT_BYTES];
static uint8_t ext_ready[LSM6DSV_SHUB_OUTPUT_BYTES];
static uint8_t ext_partial_next;
static uint8_t ext_partial_bytes;
static bool ext_partial_bad;
static bool ext_ready_valid;
static uint16_t ext_fifo_fence;
// The magnetometer frame stays configured across incidental reads.
static bool ext_frame_valid = false;
static struct lsm_ext_read ext_frame;
static bool ext_prefetch_enabled = true;
static uint8_t ext_active_nack_mask = LSM6DSV_SLAVE0_NACK;
// Slots of a master that may still be running; unknown after boot.
static uint8_t ext_running_slots = LSM6DSV_SHUB_SLOTS;

static void lsm_ext_invalidate_fifo(void)
{
	ext_partial_next = 0;
	ext_partial_bytes = 0;
	ext_partial_bad = false;
	ext_ready_valid = false;
	ext_fifo_fence = 0;
}

static void lsm_ext_fifo_packet(const uint8_t packet[PACKET_SIZE])
{
	if (ext_fifo_fence) {
		/* Count every physical pop, not just sensor-hub packets. */
		ext_fifo_fence--;
		return;
	}
	if (!ext_continuous_active) {
		return;
	}

	uint8_t tag = packet[0] >> 3;
	bool nack = tag == LSM6DSV_TAG_SENSORHUB_NACK;
	uint8_t slot;
	if (nack) {
		slot = packet[1] & 0x03;
	} else if (tag >= LSM6DSV_TAG_SENSORHUB_SLAVE0 && tag <= LSM6DSV_TAG_SENSORHUB_SLAVE3) {
		slot = tag - LSM6DSV_TAG_SENSORHUB_SLAVE0;
	} else {
		switch (tag) {
		case LSM6DSV_TAG_FIFO_EMPTY:
		case LSM6DSV_TAG_GYRO_NC:
		case LSM6DSV_TAG_ACCEL_NC:
		case LSM6DSV_TAG_TEMP:
		case LSM6DSV_TAG_TIMESTAMP:
		case LSM6DSV_TAG_CFG_CHANGE:
			break;
		default:
			/* An unsupported record can indicate a damaged group. */
			lsm_ext_invalidate_fifo();
			break;
		}
		return;
	}

	if (slot == 0) {
		if (ext_partial_next) {
			ext_ready_valid = false;
		}
		/* SLV0 begins a new group, even after an incomplete prior group. */
		ext_partial_next = 0;
		ext_partial_bytes = 0;
		ext_partial_bad = false;
	}
	if (slot >= ext_cont_layout.slots || slot != ext_partial_next) {
		lsm_ext_invalidate_fifo();
		return;
	}

	uint8_t bytes = ext_cont_layout.dummy + ext_cont_layout.data[slot];
	if (nack) {
		ext_partial_bad = true;
	} else {
		memcpy(ext_partial + ext_partial_bytes, packet + 1, bytes);
	}
	ext_partial_bytes += bytes;
	if (++ext_partial_next == ext_cont_layout.slots) {
		if (!ext_partial_bad) {
			memcpy(ext_ready, ext_partial, ext_cont_layout.total);
			ext_ready_valid = true;
		}
		ext_partial_next = 0;
		ext_partial_bytes = 0;
		ext_partial_bad = false;
	}
}

// Scanning mode: when true, synchronous reads never start continuous mode.
// Set during ext_setup() for device scanning, cleared by lsm_init() for normal operation.
static bool ext_scanning_mode = true;

// The hub triggers from accel/gyro data-ready, so this also bounds a stopped trigger.
#define LSM6DSV_SHUB_TIMEOUT_MS 100
#define LSM6DSV_SHUB_POLL_US 250
#endif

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

	// sensor_init() already issued shutdown/reset before calling init.
	// Continue from the post-reset state and rebuild runtime configuration below.
	int err = 0;
#if CONFIG_SENSOR_USE_MAGNETOMETER
	ext_frame_valid = false;
	err = lsm_ext_stop_continuous(SSI_REPORT);
	if (err) {
		return err;
	}
	ext_scanning_mode = false; // Keep the magnetometer's prefetch policy across IMU init.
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
	ext_frame_valid = false;
	lsm_ext_stop_continuous(SSI_REPORT);
#endif
	lsm_unknown_tag_count = 0;
	last_accel_odr = 0xff; // reset last odr
	last_gyro_odr = 0xff;  // reset last odr
	// A failed stop may have left the sensor-hub page selected. Reset recovery
	// must still be attempted, but CTRL3 is safe only after a checked page select.
	int reset_err = ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_FUNC_CFG_ACCESS, 0x00);
	if (!reset_err) {
		reset_err = ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_CTRL3, 0x01); // SW_RESET
	}
	k_msleep(2); // Wait for reset to complete before the next init path continues
	return reset_err;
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
	if (gyro_period_s <= 0) // off
	{
		gyro_mode = OP_MODE_G_HP;
		gyro_period_s = 0;
	} else if (gyro_period_s == INFINITY) // sleep
	{
		gyro_mode = OP_MODE_G_SLEEP;
		gyro_odr_bits = last_gyro_odr; // using last ODR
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
	err = ssi_burst_read(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_FIFO_DATA_OUT_TAG, data, bytes_to_read);
	if (err) {
		lsm_fifo_resync("FIFO data read failed");
		return 0;
	}

	/* STATUS2 is read-clear. A full FIFO may overrun during the burst, so
	 * neither the raw batch nor any hub frame is valid until this check. */
	err = ssi_burst_read(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_FIFO_STATUS1, raw_status, 2);
	if (err || (raw_status[1] & LSM6DSV_FIFO_OVR_LATCHED)) {
		lsm_fifo_resync(err ? "FIFO post-read status failed" : "FIFO overflow during read");
		return 0;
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

static void lsm_decode_accel(const uint8_t raw[6], uint8_t who_am_i, float sensitivity, float a[3])
{
	// ST's LSM6DSV16B register decoder maps 0x28..0x2D as Z, Y, X.
	// Preserve the same 0x71 mapping for FIFO payloads.
	if (who_am_i == 0x71) {
		a[2] = (int16_t)((((uint16_t)raw[1]) << 8) | raw[0]);
		a[1] = (int16_t)((((uint16_t)raw[3]) << 8) | raw[2]);
		a[0] = (int16_t)((((uint16_t)raw[5]) << 8) | raw[4]);
	} else {
		for (int axis = 0; axis < 3; axis++) {
			a[axis] = (int16_t)((((uint16_t)raw[1 + (axis * 2)]) << 8) | raw[axis * 2]);
		}
	}
	for (int axis = 0; axis < 3; axis++) {
		a[axis] *= sensitivity;
	}
}

static void lsm_decode_gyro(const uint8_t raw[6], float sensitivity, float g[3])
{
	for (int axis = 0; axis < 3; axis++) {
		g[axis] = (int16_t)((((uint16_t)raw[1 + (axis * 2)]) << 8) | raw[axis * 2]);
		g[axis] *= sensitivity;
	}
}

int lsm_fifo_process(uint16_t index, uint8_t *data, float a[3], float g[3])
{
	const uint16_t packet_offset = index * PACKET_SIZE;
	const uint8_t *packet = &data[packet_offset];
	uint8_t tag = packet[0] >> 3; // TAG_SENSOR[4:0]; payload is three little-endian words.

	switch (tag) {
	case LSM6DSV_TAG_ACCEL_NC:
		lsm_unknown_tag_count = 0;
		lsm_decode_accel(&packet[1], chip_who_am_i, accel_sensitivity, a);
		return 0;

	case LSM6DSV_TAG_GYRO_NC:
		lsm_unknown_tag_count = 0;
		lsm_decode_gyro(&packet[1], gyro_sensitivity, g);
		return 0;

	case LSM6DSV_TAG_FIFO_EMPTY:
		// FIFO empty marker - skip silently
		lsm_unknown_tag_count = 0;
		return 1;

	case LSM6DSV_TAG_TEMP:
	case LSM6DSV_TAG_TIMESTAMP:
	case LSM6DSV_TAG_CFG_CHANGE:
	case LSM6DSV_TAG_SENSORHUB_SLAVE0:
	case LSM6DSV_TAG_SENSORHUB_SLAVE1:
	case LSM6DSV_TAG_SENSORHUB_SLAVE2:
	case LSM6DSV_TAG_SENSORHUB_SLAVE3:
	case LSM6DSV_TAG_SENSORHUB_NACK:
		// Known non-sensor data tags - skip
		lsm_unknown_tag_count = 0;
		return 1;

	default:
		// Unknown or unsupported tag (compressed data, SFLP, etc.)
		lsm_unknown_tag_count++;
		LOG_DBG("Skipping FIFO packet with tag 0x%02X (unknown_count=%u)", tag, lsm_unknown_tag_count);
		if (lsm_unknown_tag_count >= LSM6DSV_UNKNOWN_TAG_RESYNC_THRESHOLD) {
			lsm_fifo_resync("consecutive unknown FIFO tags");
		}
		return 1;
	}
}

void lsm_accel_read(float a[3])
{
	uint8_t raw_accel[6];
	int err = ssi_burst_read(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_OUTX_L_A, &raw_accel[0], 6);
	if (err) {
		memset(a, 0, 3 * sizeof(*a));
		return;
	}

	lsm_decode_accel(raw_accel, chip_who_am_i, accel_sensitivity, a);
}

void lsm_gyro_read(float g[3])
{
	uint8_t raw_gyro[6];
	int err = ssi_burst_read(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_OUTX_L_G, &raw_gyro[0], 6);
	if (err) {
		memset(g, 0, 3 * sizeof(*g));
		return;
	}
	lsm_decode_gyro(raw_gyro, gyro_sensitivity, g);
}

float lsm_temp_read(void)
{
	uint8_t raw_temp[2];
	int err = ssi_burst_read(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_OUT_TEMP_L, &raw_temp[0], 2);
	if (err) {
		return NAN;
	}
	// TSen Temperature sensitivity 256 LSB/°C
	// The output of the temperature sensor is 0 LSB (typ.) at 25°C
	float temp = (int16_t)((((uint16_t)raw_temp[1]) << 8) | raw_temp[0]);
	temp /= 256;
	temp += 25;
	return temp;
}

uint8_t lsm_setup_DRDY(uint16_t threshold)
{
	// Both drivers use HP mode for a running gyro.
	uint8_t gyro_odr = last_gyro_mode == OP_MODE_G_HP ? last_gyro_odr : 0;
	if (!last_accel_odr && !gyro_odr) {
		ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_INT1_CTRL, 0);
		return 0;
	}

	uint8_t buf[2];
	// Use the shared 10-bit threshold; DSO also supports an 11th bit.
	buf[0] = ((threshold >> 8) & 0x03) | (gyro_odr > last_accel_odr ? 0x20 : 0);
	buf[1] = threshold & 0xFF;
	ssi_burst_write(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_COUNTER_BDR_REG1, buf, 2);
	ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_INT1_CTRL, 0x40); // COUNTER_BDR interrupt
	return NRF_GPIO_PIN_PULLUP << 4 | NRF_GPIO_PIN_SENSE_LOW; // active low
}

uint8_t lsm_setup_WOM(void)
{

	// Enter a clean WOM state explicitly. This path is exercised right before system-off,
	// and if FIFO / BDR / sensor-hub state is left running, wake-up can boot into a state
	// where FIFO no longer starts producing packets reliably.
	int err = 0;
#if CONFIG_SENSOR_USE_MAGNETOMETER
	ext_frame_valid = false;
	err = lsm_ext_stop_continuous(SSI_REPORT);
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
		OP_MODE_XL_LP1 << 4 | ODR_240Hz
	); // set accel low power mode 1, set accel ODR (enable accel)
	err |= ssi_reg_write_byte(
		SENSOR_INTERFACE_DEV_IMU,
		LSM6DSV_CTRL9,
		0x50
	); // enable HP_REF_MODE (set HP_REF_MODE_XL and HP_SLOPE_XL_EN)
	err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_TAP_CFG0, 0x10); // set SLOPE_FDS
	err |= ssi_reg_write_byte(
		SENSOR_INTERFACE_DEV_IMU,
		LSM6DSV_WAKE_UP_THS,
		0x04
	);            // set threshold, 4 * 7.8125 mg is ~31.25 mg
	k_msleep(11); // need to wait for accel to settle

	err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_FUNCTIONS_ENABLE, 0x80); // enable interrupts
	err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_MD1_CFG, 0x20);          // route wake-up to INT1
	err |= ssi_reg_write_byte(
		SENSOR_INTERFACE_DEV_IMU,
		LSM6DSV_IF_CFG,
		0x18
	); // INT H_LACTIVE active low, PP_OD open-drain
	if (err) {
		return 0xFF;
	}
	return NRF_GPIO_PIN_PULLUP << 4 | NRF_GPIO_PIN_SENSE_LOW; // active low
}

#if CONFIG_SENSOR_USE_MAGNETOMETER
int lsm_ext_setup(enum sensor_ext_mode mode)
{
	if (mode != SENSOR_EXT_MODE_OFF && mode != SENSOR_EXT_MODE_I2C_PASSTHROUGH && mode != SENSOR_EXT_MODE_I2CM_PROXY) {
		return -EINVAL;
	}
	ext_frame_valid = false;
	int err = lsm_ext_stop_continuous(SSI_REPORT);
	if (err) {
		return err;
	}
	if (mode == SENSOR_EXT_MODE_OFF || mode == SENSOR_EXT_MODE_I2C_PASSTHROUGH) {
		err = ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_FUNC_CFG_ACCESS, LSM6DSV_SHUB_REG_ACCESS);
		if (!err) {
			err = ssi_reg_write_byte(
				SENSOR_INTERFACE_DEV_IMU,
				LSM6DSV_MASTER_CONFIG,
				mode == SENSOR_EXT_MODE_I2C_PASSTHROUGH ? 0x10 : 0x00
			);
		}
		int restore_err = ssi_reg_write_byte_io(
			SENSOR_INTERFACE_DEV_IMU, LSM6DSV_FUNC_CFG_ACCESS, 0x00, err ? SSI_UNREPORTED : SSI_REPORT
		);
		if (!err) {
			err = restore_err;
		}
		if (err) {
			lsm_ext_stop_continuous(SSI_UNREPORTED);
		}
		return err;
	}

	// Synchronous sensor-hub transactions need an accel data-ready trigger.
	err = ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_CTRL1, (OP_MODE_XL_HP << 4) | ODR_480Hz);
	if (err) {
		return err;
	}
	k_msleep(5);
	err = ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_IF_CFG, 0x58);
	if (err) {
		return err;
	}

	ext_prefetch_enabled = true;
	ext_scanning_mode = true;
	sensor_interface_ext_configure(&sensor_ext_lsm6dsv);
	return 0;
}

/**
 * Let an epoch already in flight finish after MASTER_ON is cleared: about
 * 250 us per 7-byte slot at 400 kHz, plus the single-slot margin.
 */
static void lsm_ext_settle(bool stopped)
{
	if (ext_running_slots) {
		k_usleep(100 + 250 * ext_running_slots);
	}
	if (stopped) {
		ext_running_slots = 0;
	}
}

/** Quiesce the hub, including a transaction left running by a failed transfer. */
static int lsm_ext_stop_continuous(enum ssi_reporting reporting)
{
	// Invalidate before any fallible I/O: the physical master may stop even if
	// restoring the main page fails, or its state may be unknown after an error.
	ext_continuous_active = false;
	lsm_ext_invalidate_fifo();
	int err = ssi_reg_write_byte_io(
		SENSOR_INTERFACE_DEV_IMU, LSM6DSV_FUNC_CFG_ACCESS, LSM6DSV_SHUB_REG_ACCESS, reporting
	);
	if (!err) {
		err = ssi_reg_write_byte_io(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_MASTER_CONFIG, 0x00, reporting);
	}
	int restore_err = ssi_reg_write_byte_io(
		SENSOR_INTERFACE_DEV_IMU, LSM6DSV_FUNC_CFG_ACCESS, 0x00, err ? SSI_UNREPORTED : reporting
	);
	lsm_ext_settle(!err);
	if (err || restore_err) {
		return err ? err : restore_err;
	}
	return 0;
}

static int lsm_ext_set_prefetch(bool enabled)
{
	ext_frame_valid = false;
	int err = lsm_ext_stop_continuous(SSI_UNREPORTED);
	if (!err) {
		ext_prefetch_enabled = enabled;
	}
	return err;
}

/** Error cleanup never replays an external transaction. */
static int lsm_ext_fail(int err)
{
	int stop_err = lsm_ext_stop_continuous(SSI_UNREPORTED);
	return err ? err : stop_err;
}

/** Poll completion against a deadline that includes hub setup. */
static int lsm_ext_wait(uint8_t reg, uint8_t mask, uint8_t *status, int64_t deadline)
{
	while (true) {
		if (k_uptime_get() >= deadline) {
			return -ETIMEDOUT;
		}
		int err = ssi_reg_read_byte_io(SENSOR_INTERFACE_DEV_IMU, reg, status, SSI_UNREPORTED);
		if (err) {
			return err;
		}
		if (*status & ext_active_nack_mask) {
			return -EIO;
		}
		/* A terminal snapshot remains authoritative even if the bus call
		 * returned after the deadline; never report a completed write as timed out. */
		if (*status & mask) {
			return 0;
		}
		if (k_uptime_get() >= deadline) {
			return -ETIMEDOUT;
		}
		k_usleep(LSM6DSV_SHUB_POLL_US);
	}
}

/** Split a read into slots of whole words, each repeating the dummy prefix. */
static int lsm_ext_layout(const struct lsm_ext_read *read, struct lsm_ext_layout *layout, bool fifo)
{
	if (read->addr > 0x7f || read->len == 0 || read->word == 0 || read->dummy >= LSM6DSV_SHUB_SLOT_BYTES) {
		return -EINVAL;
	}
	uint8_t slot_bytes = fifo ? LSM6DSV_SHUB_FIFO_SLOT_BYTES : LSM6DSV_SHUB_SLOT_BYTES;
	if (read->dummy >= slot_bytes) {
		return -E2BIG;
	}
	uint8_t per_slot = (slot_bytes - read->dummy) / read->word * read->word;
	if (per_slot == 0) {
		return -E2BIG;
	}
	layout->slots = 0;
	layout->dummy = read->dummy;
	layout->total = 0;
	for (unsigned offset = 0; offset < read->len;) {
		if (layout->slots == LSM6DSV_SHUB_SLOTS) {
			return -E2BIG;
		}
		unsigned data = read->len - offset;
		if (data > per_slot) {
			data = per_slot;
		}
		layout->data[layout->slots++] = data;
		layout->total += read->dummy + data;
		offset += data;
	}
	return layout->total > LSM6DSV_SHUB_OUTPUT_BYTES ? -E2BIG : 0;
}

static void lsm_ext_extract(const struct lsm_ext_layout *layout, const uint8_t *staged, uint8_t *buf)
{
	for (unsigned slot = 0, pos = 0, offset = 0; slot < layout->slots; slot++) {
		memcpy(buf + offset, staged + pos + layout->dummy, layout->data[slot]);
		pos += layout->dummy + layout->data[slot];
		offset += layout->data[slot];
	}
}

static bool lsm_ext_same_read(const struct lsm_ext_read *a, const struct lsm_ext_read *b)
{
	return a->addr == b->addr && a->sub == b->sub && a->dummy == b->dummy && a->word == b->word
		&& a->len == b->len;
}

/**
 * Start a new acquisition epoch, leaving the sensor-hub page selected.
 * The master must already be stopped/settled and the hub page selected.
 * Clear the old read-clear ENDOP after settling, then reset master registers
 * and verify that the completion and error baseline is clean before arming.
 */
static int lsm_ext_arm_quiesced(
	uint8_t addr, uint8_t sub_addr, const struct lsm_ext_layout *layout, const uint8_t *write_data, bool fifo
)
{
	uint8_t slots = write_data ? 1 : layout->slots;
	ext_active_nack_mask = ((1u << slots) - 1) << 3;
	uint8_t status = 0;
	int err = ssi_reg_read_byte_io(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_STATUS_MASTER, &status, SSI_UNREPORTED);
	if (!err) {
		err = ssi_reg_write_byte_io(
			SENSOR_INTERFACE_DEV_IMU, LSM6DSV_MASTER_CONFIG, LSM6DSV_RST_MASTER_REGS, SSI_UNREPORTED
		);
	}
	if (!err) {
		err = ssi_reg_write_byte_io(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_MASTER_CONFIG, 0x00, SSI_UNREPORTED);
	}
	if (!err) {
		err = ssi_reg_read_byte_io(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_STATUS_MASTER, &status, SSI_UNREPORTED);
	}
	if (!err && (status & (LSM6DSV_SENS_HUB_ENDOP | LSM6DSV_WR_ONCE_DONE | ext_active_nack_mask))) {
		err = -EIO;
	}
	for (uint8_t slot = 0, offset = 0; !err && slot < slots; slot++) {
		uint8_t data = write_data ? 0 : layout->data[slot];
		uint8_t numop = write_data ? 0 : layout->dummy + data;
		uint8_t config = slot == 0 ? LSM6DSV_SHUB_ODR_240HZ : (slot == 1 ? LSM6DSV_SLV1_CONFIG_FIXED : 0);
		if (fifo) {
			config |= LSM6DSV_SHUB_BATCH_EXT_SENS;
		}
		uint8_t slave[3] = {(addr << 1) | (write_data ? 0 : 1), sub_addr + offset, config | numop};
		err = ssi_burst_write_io(
			SENSOR_INTERFACE_DEV_IMU, LSM6DSV_SLV0_ADD + 3 * slot, slave, sizeof(slave), SSI_UNREPORTED
		);
		offset += data;
	}
	if (!err && write_data) {
		err = ssi_reg_write_byte_io(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_DATAWRITE_SLV0, *write_data, SSI_UNREPORTED);
	}
	if (!err) {
		ext_running_slots = slots; // A failed enable may still have reached the device.
		err = ssi_reg_write_byte_io(
			SENSOR_INTERFACE_DEV_IMU,
			LSM6DSV_MASTER_CONFIG,
			LSM6DSV_MASTER_ON | LSM6DSV_WRITE_ONCE | (slots - 1),
			SSI_UNREPORTED
		);
	}
	return err ? lsm_ext_fail(err) : 0;
}

static int lsm_ext_begin(
	uint8_t addr, uint8_t sub_addr, const struct lsm_ext_layout *layout, const uint8_t *write_data
)
{
	int err = lsm_ext_stop_continuous(SSI_UNREPORTED);
	if (err) {
		return err;
	}
	err = ssi_reg_write_byte_io(
		SENSOR_INTERFACE_DEV_IMU, LSM6DSV_FUNC_CFG_ACCESS, LSM6DSV_SHUB_REG_ACCESS, SSI_UNREPORTED
	);
	return err ? lsm_ext_fail(err) : lsm_ext_arm_quiesced(addr, sub_addr, layout, write_data, false);
}

/** Start batching a frame after fencing all records from the old master. */
static int lsm_ext_start_continuous(const struct lsm_ext_read *read)
{
	struct lsm_ext_layout layout;
	int err = ext_prefetch_enabled ? lsm_ext_layout(read, &layout, true) : -EINVAL;
	if (err) {
		return err;
	}
	err = lsm_ext_stop_continuous(SSI_UNREPORTED);
	if (err) {
		return lsm_ext_fail(err);
	}

	/* The old master is stopped and settled. Inertial records may still be
	 * arriving, but no old external records can be appended after this count. */
	uint8_t status[2];
	err = ssi_burst_read_io(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_FIFO_STATUS1, status, 2, SSI_UNREPORTED);
	if (err || (status[1] & LSM6DSV_FIFO_OVR_LATCHED)) {
		lsm_fifo_resync(err ? "FIFO fence status failed" : "FIFO overflow before hub start");
		return lsm_ext_fail(err ? err : -EOVERFLOW);
	}
	uint16_t fence = (uint16_t)((status[1] & LSM6DSV_FIFO_DIFF_8) << 8 | status[0]);
	err = ssi_reg_write_byte_io(
		SENSOR_INTERFACE_DEV_IMU, LSM6DSV_FUNC_CFG_ACCESS, LSM6DSV_SHUB_REG_ACCESS, SSI_UNREPORTED
	);
	if (err) {
		return lsm_ext_fail(err);
	}
	err = lsm_ext_arm_quiesced(read->addr, read->sub, &layout, NULL, true);
	if (err) {
		return err;
	}
	err = ssi_reg_write_byte_io(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_FUNC_CFG_ACCESS, 0x00, SSI_UNREPORTED);
	if (err) {
		return lsm_ext_fail(err);
	}
	ext_cont = *read;
	ext_cont_layout = layout;
	ext_fifo_fence = fence;
	ext_continuous_active = true;
	return 0;
}

int lsm_ext_write(const uint8_t addr, const uint8_t *buf, uint32_t num_bytes)
{
	if (!buf || addr > 0x7f || num_bytes != 2) {
		return -EINVAL;
	}
	int64_t deadline = k_uptime_get() + LSM6DSV_SHUB_TIMEOUT_MS;
	int err = lsm_ext_begin(addr, buf[0], NULL, &buf[1]);
	if (err) {
		return err;
	}
	uint8_t status;
	err = lsm_ext_wait(LSM6DSV_STATUS_MASTER, LSM6DSV_WR_ONCE_DONE, &status, deadline);
	// Keep the terminal DONE+NACK snapshot; never replay an ambiguous write.
	if (err) {
		return lsm_ext_fail(err);
	}
	err = lsm_ext_stop_continuous(SSI_UNREPORTED);
	if (err) {
		return lsm_ext_fail(err);
	}
	/* A command can start a destructive or single-shot operation. Leave the
	 * hub stopped until the caller explicitly asks for another frame. */
	return 0;
}

/** Run a checked one-epoch read for scanning and incidental operations. */
static int lsm_ext_read(const struct lsm_ext_read *read, uint8_t *buf)
{
	struct lsm_ext_layout layout;
	int err = lsm_ext_layout(read, &layout, false);
	if (err) {
		return err;
	}
	/* Restore only a stream this incidental read actually interrupted. A
	 * descriptor left dormant by a command must wait for the next frame read. */
	bool restore_stream = ext_continuous_active && ext_frame_valid && ext_prefetch_enabled && !ext_scanning_mode;
	int64_t deadline = k_uptime_get() + LSM6DSV_SHUB_TIMEOUT_MS;
	uint8_t status = 0;
	err = lsm_ext_begin(read->addr, read->sub, &layout, NULL);
	if (!err) {
		err = lsm_ext_wait(LSM6DSV_STATUS_MASTER, LSM6DSV_SENS_HUB_ENDOP, &status, deadline);
	}
	if (err) {
		return lsm_ext_fail(err);
	}

	// Freeze the output before copying it. WRITE_ONCE limits writes only:
	// under preemption the periodic hub may perform multiple physical reads
	// before this disable, even with prefetch disabled (e.g. ICT single mode).
	err = ssi_reg_write_byte_io(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_MASTER_CONFIG, 0x00, SSI_UNREPORTED);
	if (err) {
		return lsm_ext_fail(err);
	}
	lsm_ext_settle(true);
	// A later operation could have failed between completion and stopping.
	// Check its error without requiring DONE again: the captured completion
	// above remains authoritative even if reading STATUS clears it.
	uint8_t stopped_status;
	err = ssi_reg_read_byte_io(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_STATUS_MASTER, &stopped_status, SSI_UNREPORTED);
	if (!err && ((status | stopped_status) & ext_active_nack_mask)) {
		err = -EIO;
	}
	uint8_t staged[LSM6DSV_SHUB_OUTPUT_BYTES];
	if (!err) {
		err = ssi_burst_read_io(
			SENSOR_INTERFACE_DEV_IMU, LSM6DSV_SENSOR_HUB_1, staged, layout.total, SSI_UNREPORTED
		);
	}
	if (err) {
		return lsm_ext_fail(err);
	}

	err = ssi_reg_write_byte_io(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_FUNC_CFG_ACCESS, 0x00, SSI_UNREPORTED);
	if (err) {
		return lsm_ext_fail(err);
	}
	if (restore_stream) {
		err = lsm_ext_start_continuous(&ext_frame);
	}
	if (!err) {
		lsm_ext_extract(&layout, staged, buf);
	}
	return err;
}

int lsm_ext_write_read(const uint8_t addr, const void *write_buf, size_t num_write, void *read_buf, size_t num_read)
{
	if (!write_buf || !read_buf || addr > 0x7f || num_write != 1 || num_read < 1
		|| num_read > LSM6DSV_SHUB_OUTPUT_BYTES) {
		return -EINVAL;
	}
	struct lsm_ext_read read = {addr, ((const uint8_t *)write_buf)[0], 0, 1, num_read};
	return lsm_ext_read(&read, read_buf);
}

static bool lsm_ext_frame_ready(void)
{
	return ext_prefetch_enabled && !ext_scanning_mode && ext_frame_valid &&
		ext_continuous_active && ext_ready_valid;
}

static int lsm_ext_read_frame(
	const uint8_t addr, uint8_t reg, uint8_t dummy_bytes, uint8_t word_bytes, uint8_t *buf, uint8_t num_bytes
)
{
	if (!buf) {
		return -EINVAL;
	}
	struct lsm_ext_read read = {addr, reg, dummy_bytes, word_bytes, num_bytes};
	if (ext_scanning_mode || !ext_prefetch_enabled) {
		return lsm_ext_read(&read, buf);
	}
	if (!ext_frame_valid || !ext_continuous_active || !lsm_ext_same_read(&read, &ext_cont)) {
		struct lsm_ext_layout layout;
		int err = lsm_ext_layout(&read, &layout, true);
		if (err) {
			return err;
		}
		ext_frame = read;
		ext_frame_valid = true;
		err = lsm_ext_start_continuous(&ext_frame);
		return err ? err : -EAGAIN;
	}
	if (!ext_ready_valid) {
		return -EAGAIN;
	}
	lsm_ext_extract(&ext_cont_layout, ext_ready, buf);
	ext_ready_valid = false;
	return 0;
}
#endif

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
};

#if CONFIG_SENSOR_USE_MAGNETOMETER
const sensor_ext_ssi_t sensor_ext_lsm6dsv = {
	.ext_write = lsm_ext_write,
	.ext_write_read = lsm_ext_write_read,
	.ext_burst = LSM6DSV_SHUB_OUTPUT_BYTES,
	.ext_single_burst = LSM6DSV_SHUB_SLOT_BYTES,
	.ext_set_prefetch = lsm_ext_set_prefetch,
	.ext_read_frame = lsm_ext_read_frame,
	.ext_free_running = true,
	.ext_frame_ready = lsm_ext_frame_ready,
};
#endif
