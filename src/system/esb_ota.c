/*
	SlimeVR Code is placed under the MIT license
	Copyright (c) 2025 SlimeVR Contributors

	Permission is hereby granted, free of charge, to any person obtaining a copy
	of this software and associated documentation files (the "Software"), to deal
	in the Software without restriction, including without limitation the rights
	to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
	copies of the Software, and to permit persons to whom the Software is
	furnished to do so, subject to the following conditions:

	The above copyright notice and this permission notice shall be included in
	all copies or substantial portions of the Software.

	THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
	IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
	FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
	AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
	LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
	OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
	THE SOFTWARE.
*/
/*
 * ESB OTA Firmware Update – Tracker Side
 *
 * Receives firmware data over ESB, writes to internal flash, validates,
 * and activates it through the configured boot path. MCUboot dual-slot
 * builds stage into slot1; MCUboot single-slot and legacy builds update the
 * application region in place.
 *
 * Flash layout (nRF52840 with Adafruit bootloader):
 *   0x00000 - 0x00FFF  MBR (4 KB)
 *   0x01000 - 0xEDFFF  Application (zephyr,code-partition)
 *   0xEE000 - 0xF3FFF  App Data / NVS
 *   0xF4000 - 0xFFFFF  Bootloader + Settings
 *
 * The new firmware overwrites the application region starting at
 * the code partition offset. This is a single-bank in-place update – power loss
 * during flash write will brick the device (recoverable via UF2 bootloader).
 *
 * Transport architecture:
 *   The tracker is ESB PTX (transmitter), the receiver is PRX (receiver).
 *   The receiver can only send data to the tracker via ACK payloads.
 *   During OTA mode, the tracker sends frequent OTA_STATUS poll packets
 *   and the receiver responds with OTA_DATA in the ACK payload (up to 48 bytes).
 *   This is the same mechanism used for PING/PONG, just at higher frequency.
 */

#include "ota_bootloader.h"
#include "esb_ota_internal.h"
#include "esb_ota_flash.h"
#include "globals.h"
#include "build_defines.h"
#include "connection/esb.h"
#include "connection/tdma.h"
#include "connection/connection.h"
#include "connection/relay.h"
#include "system/power.h"
#include "system/system.h"
#include "system/watchdog.h"
#include "system/led.h"
#include "sensor/sensor.h"

#include <zephyr/kernel.h>
#include <zephyr/irq.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/crc.h>
#include <zephyr/logging/log.h>
#include <hal/nrf_radio.h>
#include <stddef.h>
#include <string.h>



LOG_MODULE_REGISTER(esb_ota, LOG_LEVEL_INF);

/* ── Board target string (set at compile time) ───────────────────── */

#ifndef CONFIG_BOARD_TARGET
/* Zephyr sets CONFIG_BOARD_TARGET as "board/soc/variant" */
#define BOARD_TARGET_STRING CONFIG_BOARD
#else
#define BOARD_TARGET_STRING CONFIG_BOARD_TARGET
#endif

/* ── OTA State ───────────────────────────────────────────────────── */

enum ota_state {
	OTA_STATE_IDLE,
	OTA_STATE_ERASING,
	OTA_STATE_READY,
	OTA_STATE_RECEIVING,
	OTA_STATE_VERIFYING,
	OTA_STATE_ACTIVATING,
	OTA_STATE_COMPLETE,
	OTA_STATE_ERROR,
};

struct ota_context {
	int64_t  last_data_time;        /* Timestamp of last received data */
	int64_t  last_status_time;      /* Timestamp of last status report */
	uint32_t image_size;
	uint32_t image_crc32;
	uint32_t bytes_written;
	uint32_t last_page_erased;      /* Last flash page address that was erased */
	uint32_t page_buf_flash_addr;   /* Flash address this buffer maps to (staging area) */

	/* Staging area: OTA data is first written to a staging area in upper flash,
	 * then copied to the final location with interrupts disabled + reset. */
	uint32_t staging_base;          /* Start of staging area in flash */
	uint32_t target_flash_base;     /* Destination base address for the new firmware */
	uint16_t next_expected_seq;
	uint16_t page_buf_offset;       /* Current position in page_buf */
	enum ota_state state;
	/* Hardware ownership is independent of the last wire status. */
	bool session_started;
	bool data_crc32_active;         /* Receiver confirmed CRC32 DATA; reject legacy 0x20 */
	uint8_t chunk_size;             /* Fixed non-final DATA chunk size once observed */
	uint8_t  error_code;
	bool is_bootloader;             /* Bootloader update via staging + MBR COPY_BL */
};

static struct ota_context ota;
/* Terminal handoff survives clearing the session on abort. Publish before any
 * IDLE/ERROR/COMPLETE transition so another thread cannot admit a new BEGIN. */
static atomic_t ota_reboot_pending;
/* Remote-command thread only requests cancellation; connection owns mutation. */
static atomic_t ota_abort_requested;
static struct led_token ota_feedback;
static uint32_t ota_feedback_revision;
static bool ota_feedback_terminal;
static enum led_semantic ota_feedback_state;

#if !CONFIG_CONNECTION_RAW_COLLECTION
union raw_ota_scratch raw_ota_scratch;
uint8_t raw_ota_scratch_owner;
#endif

/* ── Forward declarations ────────────────────────────────────────── */
static void ota_send_status(void);
static int ota_send_fw_info(void);
static bool fw_info_pending;
static int64_t fw_info_retry_time;
static void ota_abort_reserved(void);
#if OTA_USES_STAGING
static struct esb_ota_page_buf ota_page_buf_view(void);
#endif

#if OTA_USE_RAM_ENGINE
static void ota_launch_ram_engine(void);
#endif

/* ── Public API ──────────────────────────────────────────────────── */

bool esb_ota_is_active(void)
{
	/* Cancellation publishes the reboot lock before clearing the session. */
	return ota.session_started || atomic_get(&ota_reboot_pending);
}

static uint8_t esb_ota_get_status(void)
{
	switch (ota.state) {
	case OTA_STATE_IDLE:      return OTA_STATUS_IDLE;
	case OTA_STATE_ERASING:   return OTA_STATUS_READY; /* Still show ready during erase */
	case OTA_STATE_READY:     return OTA_STATUS_READY;
	case OTA_STATE_RECEIVING: return OTA_STATUS_RECEIVING;
	case OTA_STATE_VERIFYING: return ota.error_code ? ota.error_code : OTA_STATUS_RECEIVING;
	case OTA_STATE_ACTIVATING: return OTA_STATUS_ACTIVATING;
	case OTA_STATE_COMPLETE:  return OTA_STATUS_COMPLETE;
	case OTA_STATE_ERROR:     return ota.error_code;
	default:                  return OTA_STATUS_ERROR;
	}
}

void esb_ota_handle_query_info(void)
{
	LOG_INF("OTA: Firmware info requested");
	fw_info_pending = true;
	fw_info_retry_time = 0;
}

static int ota_begin_impl(const uint8_t *data, size_t len, uint32_t request)
{
	if (len < OTA_BEGIN_PACKET_SIZE) {
		LOG_ERR("OTA BEGIN: packet too short (%zu)", len);
		return -EINVAL;
	}

	/* A failed admitted session still owns suspended sensors/partial flash. */
	if (esb_ota_is_active()) {
		LOG_WRN("OTA BEGIN: session already active (state=%d), ignoring", ota.state);
		ota_send_status();
		return -EALREADY;
	}

	/* nRF5 OpenDFU bootloader sets ACL write-protection on the app region,
	 * preventing in-place flash copy.  Reject OTA early. */
#if CONFIG_BOARD_HAS_NRF5_BOOTLOADER && !CONFIG_BUILD_OUTPUT_UF2 && !CONFIG_BOOTLOADER_MCUBOOT
	LOG_ERR("OTA: blocked — nRF5 OpenDFU bootloader ACL write-protects "
		"app region. Use DFU/SWD to update this device.");
	ota.state = OTA_STATE_ERROR;
	ota.error_code = OTA_STATUS_ERROR;
	ota_send_status();
	return -ENOTSUP;
#endif

#if !OTA_SUPPORTED
	LOG_ERR("OTA: not supported on this SoC");
	ota.state = OTA_STATE_ERROR;
	ota.error_code = OTA_STATUS_ERROR;
	ota_send_status();
	return -ENOTSUP;
#endif

	/* Validate CRC-8 */
	uint8_t pkt_crc = data[63];
	uint8_t calc_crc = crc8_ccitt(0, data, 63);
	if (pkt_crc != calc_crc) {
		LOG_ERR("OTA BEGIN: CRC mismatch (got 0x%02X, expected 0x%02X)", pkt_crc, calc_crc);
		return -EINVAL;
	}

	/* Parse parameters */
	uint32_t image_size = sys_get_le32(&data[2]);
	uint32_t image_crc32 = sys_get_le32(&data[6]);
	uint16_t total_packets = sys_get_be16(&data[10]);
	uint8_t protocol_ver = data[12];
	char board_target[OTA_BOARD_TARGET_MAX];
	memcpy(board_target, &data[13], OTA_BOARD_TARGET_MAX - 1);
	board_target[OTA_BOARD_TARGET_MAX - 1] = '\0';
	uint32_t flash_base = (uint32_t)sys_get_be16(&data[61]) << 12; /* Page-aligned */

	LOG_INF("OTA BEGIN: size=%u, crc32=0x%08X, packets=%u, proto=%u, board=%s, base=0x%X",
		image_size, image_crc32, total_packets, protocol_ver, board_target, flash_base);

	/* Validate protocol version */
	if (protocol_ver != OTA_PROTOCOL_VERSION) {
		LOG_ERR("OTA BEGIN: unsupported protocol version %u", protocol_ver);
		ota.state = OTA_STATE_ERROR;
		ota.error_code = OTA_STATUS_ERROR;
		ota_send_status();
		return -ENOTSUP;
	}

	/* Validate board target */
	const char *my_board = BOARD_TARGET_STRING;
	if (strncmp(board_target, my_board, OTA_BOARD_TARGET_MAX) != 0) {
		LOG_ERR("OTA BEGIN: board mismatch (got '%s', expected '%s')", board_target, my_board);
		ota.state = OTA_STATE_ERROR;
		ota.error_code = OTA_STATUS_BOARD_MISMATCH;
		ota_send_status();
		return -EINVAL;
	}

	bool is_bootloader = ota_bl_is_bootloader_request(flash_base);
	bool use_ram_engine = OTA_USE_RAM_ENGINE && !is_bootloader;
	(void)use_ram_engine;
	uint32_t staging_base = 0;
	uint32_t target_base = 0;

	if (is_bootloader) {
		extern char __rom_region_start[], _flash_used[];
		uint32_t running_base = (uintptr_t)__rom_region_start;
		uint32_t running_end = (uintptr_t)__rom_region_start + (uintptr_t)_flash_used;
		uint8_t bl_err = OTA_STATUS_ERROR;
		int bl_ret = ota_bl_begin_preflight(image_size, running_base, running_end,
						    OTA_FLASH_END, &staging_base, &bl_err);
		if (bl_ret) {
			ota.state = OTA_STATE_ERROR;
			ota.error_code = bl_err;
			ota_send_status();
			return bl_ret;
		}
		target_base = flash_base;
	} else {
#if !OTA_USE_MCUBOOT
		target_base = flash_base != 0 ? flash_base : OTA_FLASH_BASE;

		uint32_t max_image_size = target_base >= 0x1000 && target_base < OTA_FLASH_END ?
			OTA_FLASH_END - target_base : 0;
		if (image_size == 0 || image_size > max_image_size) {
			LOG_ERR("OTA BEGIN: invalid image size %u (target 0x%X, max %u)", image_size, target_base, max_image_size);
			ota.state = OTA_STATE_ERROR;
			ota.error_code = OTA_STATUS_SIZE_ERROR;
			ota_send_status();
			return -EINVAL;
		}
#else
		uint32_t mcuboot_staging_base = 0;
		uint32_t mcuboot_capacity = 0;
		int region_err = esb_ota_flash_mcuboot_region(&mcuboot_staging_base,
							      &mcuboot_capacity);
		if (region_err || image_size == 0 || image_size > mcuboot_capacity) {
			LOG_ERR("OTA BEGIN: invalid MCUboot image size %u (capacity %u, err %d)",
				image_size, mcuboot_capacity, region_err);
			ota.state = OTA_STATE_ERROR;
			ota.error_code = OTA_STATUS_SIZE_ERROR;
			ota_send_status();
			return region_err ? region_err : -EINVAL;
		}
		staging_base = mcuboot_staging_base;
#endif

		/* Validate flash base address (if provided, 0 = don't check).
		 * Allow lower or equal base (e.g., SoftDevice -> no-SoftDevice transition).
		 * Block higher base: target firmware expects SoftDevice that isn't present. */
#if defined(CONFIG_BOOTLOADER_MCUBOOT)
		if (flash_base != 0) {
			LOG_ERR("OTA BEGIN: MCUboot update image must use flash base 0");
			ota.state = OTA_STATE_ERROR;
			ota.error_code = OTA_STATUS_SIZE_ERROR;
			ota_send_status();
			return -EINVAL;
		}
#else
		if (flash_base != 0 && flash_base > OTA_FLASH_BASE) {
			LOG_ERR("OTA BEGIN: flash base 0x%X > running base 0x%X — "
				"target firmware requires SoftDevice not present",
				flash_base, OTA_FLASH_BASE);
			ota.state = OTA_STATE_ERROR;
			ota.error_code = OTA_STATUS_SIZE_ERROR;
			ota_send_status();
			return -EINVAL;
		}
#endif
	}

	/* Validate flash device */
	if (!esb_ota_flash_ready()) {
		LOG_ERR("OTA BEGIN: flash device not ready");
		ota.state = OTA_STATE_ERROR;
		ota.error_code = OTA_STATUS_FLASH_ERROR;
		ota_send_status();
		return -EIO;
	}

	if (!is_bootloader) {
#if !OTA_USE_RAM_ENGINE && !OTA_USE_MCUBOOT
		/* Validate staging before taking hardware ownership or stopping sensors. */
		staging_base = (OTA_FLASH_END - image_size) & ~(OTA_FLASH_PAGE_SIZE - 1);
		extern char __rom_region_start[], _flash_used[];
		uint32_t running_end = ((uintptr_t)__rom_region_start + (uintptr_t)_flash_used +
					OTA_FLASH_PAGE_SIZE - 1u) & ~(OTA_FLASH_PAGE_SIZE - 1u);
		if (staging_base < running_end) {
			LOG_ERR("OTA BEGIN: staging 0x%05X overlaps running firmware (ends 0x%05X, new size %u)",
				staging_base, running_end, image_size);
			ota.state = OTA_STATE_ERROR;
			ota.error_code = OTA_STATUS_SIZE_ERROR;
			ota_send_status();
			return -ENOMEM;
		}
#endif
#if !OTA_USE_MCUBOOT
		uint32_t aligned_size = (image_size + OTA_FLASH_PAGE_SIZE - 1u) &
					~(OTA_FLASH_PAGE_SIZE - 1u);
		if (ota_bl_acl_blocks_app_ota(target_base, aligned_size,
					      use_ram_engine ? 0u : staging_base)) {
			ota.state = OTA_STATE_ERROR;
			ota.error_code = OTA_STATUS_FLASH_ERROR;
			ota_send_status();
			return -EACCES;
		}
#endif
	}

	/* Reversibly reserve the power owner for admission. A committed physical
	 * shutdown wins; otherwise publish ownership before releasing the reserve. */
	int admission_err = sys_ota_reboot_reserve();
	if (admission_err) {
		return admission_err;
	}
#if OTA_USE_RAM_ENGINE
	if (use_ram_engine) {
		/* Do not advertise an in-place writer until it can take the radio. */
		int radio_err = esb_raw_rx_quiesce();
		if (radio_err) {
			ota.state = OTA_STATE_ERROR;
			ota.error_code = OTA_STATUS_ERROR;
			sys_ota_reboot_resolve(false);
			ota_send_status();
			return radio_err;
		}
	}
#endif

	/* Initialize OTA state */
	memset(&ota, 0, sizeof(ota));
	ota.session_started = true;
	ota.is_bootloader = is_bootloader;
	ota.state = OTA_STATE_ERASING;
	ota.last_data_time = k_uptime_get();
	ota.image_size = image_size;
	ota.image_crc32 = image_crc32;
	ota.target_flash_base = is_bootloader ? target_base :
		(OTA_USE_MCUBOOT ? 0 : target_base);
#if CONFIG_CONNECTION_RAW_COLLECTION
	connection_stop_raw_collection();
#endif
	{
		unsigned int scratch_key = irq_lock();
		raw_ota_scratch_owner = RAW_OTA_SCRATCH_OTA;
#if defined(CONFIG_CONNECTION_RELAY)
		relay_release_scratch_locked();
#endif
		irq_unlock(scratch_key);
	}
	/* No reboot is prepared here. The session flag now excludes ordinary OFF,
	 * and resolve serializes release against the power owner's physical gate. */
	sys_ota_reboot_resolve(false);
	ota_feedback = led_begin(LED_OWNER_RADIO, request);
	ota_feedback_revision = 1;
	ota_feedback_terminal = false;
	ota_feedback_state = LED_OTA_ACTIVE;
	led_result(ota_feedback, led_event_id(), LED_ACCEPTED);
	led_state(ota_feedback, ota_feedback_revision, LED_OTA_ACTIVE);
	led_operation_publish(LED_OWNER_RADIO, true, false);

	if (!is_bootloader && !OTA_USE_MCUBOOT && ota.target_flash_base != OTA_FLASH_BASE) {
		LOG_WRN("OTA: Cross-base update: running at 0x%X, target at 0x%X",
			OTA_FLASH_BASE, ota.target_flash_base);
	}

	/* Suspend sensor thread and hardware to free CPU, SPI/I2C bus,
	 * and GPIO interrupts during OTA. OTA always ends with reboot. */
	LOG_WRN("OTA: Suspending sensor subsystem for OTA update");
	int sensor_err = main_imu_suspend();
	if (!sensor_err) {
		sensor_err = sensor_shutdown(NULL);
	}
	if (sensor_err) {
#if OTA_USE_RAM_ENGINE
		if (use_ram_engine) {
			esb_raw_rx_resume();
		}
#endif
		LOG_ERR("OTA BEGIN: sensor shutdown failed: %d", sensor_err);
		ota.state = OTA_STATE_ERROR;
		ota.error_code = OTA_STATUS_ERROR;
		ota_send_status();
		return sensor_err;
	}
#if OTA_USE_RAM_ENGINE
	if (use_ram_engine) {
		/*
		 * RAM engine mode: no staging area needed.
		 * The RAM engine will receive data directly via bare-metal ESB
		 * and write to the target flash address in-place.
		 */
		ota.staging_base = 0; /* Not used in RAM engine mode */
		ota.state = OTA_STATE_RECEIVING;
		ota.last_data_time = k_uptime_get();

		LOG_WRN("OTA: Using RAM engine for in-place update (%u bytes)", image_size);
		ota_send_status();

		/* Brief delay for status to be transmitted */
		k_msleep(100);

		/* Prepare bootloader settings before entering RAM engine */
		/* Note: CRC16 will be computed by the RAM engine after writing all data,
		 * so we can't prepare settings here. The RAM engine handles it. */

		/* Launch RAM engine; returns only if cancellation wins the handoff. */
		ota_launch_ram_engine();

		/* Cancellation has already scheduled the reserved recovery reboot. */
		return 0;
	}
#endif /* OTA_USE_RAM_ENGINE */

#if !OTA_USES_STAGING
	LOG_ERR("OTA BEGIN: staging OTA not supported on this build");
	ota.state = OTA_STATE_ERROR;
	ota.error_code = OTA_STATUS_ERROR;
	ota_send_status();
	return -ENOTSUP;
#else
	if (is_bootloader) {
		ota.staging_base = staging_base;
		ota.page_buf_flash_addr = ota.staging_base;
		LOG_INF("OTA BL: Staging area at 0x%05X (image %u bytes)", ota.staging_base, image_size);
	} else {
#if OTA_USE_MCUBOOT
		ota.staging_base = staging_base;
		ota.page_buf_flash_addr = ota.staging_base;

		int erase_err = esb_ota_flash_prepare_mcuboot_slot();
		if (erase_err) {
			LOG_ERR("OTA BEGIN: failed to prepare MCUboot secondary slot (err %d)", erase_err);
			ota.state = OTA_STATE_ERROR;
			ota.error_code = OTA_STATUS_FLASH_ERROR;
			ota_send_status();
			return erase_err;
		}

		LOG_INF("OTA: MCUboot secondary slot image at 0x%05X", ota.staging_base);
#else
		ota.staging_base = staging_base;
		ota.page_buf_flash_addr = ota.staging_base;

		LOG_INF("OTA: Staging area at 0x%05X (image %u bytes)", ota.staging_base, image_size);
#endif
	}

	/* VTOR relocation not needed: data goes to staging area, not running firmware */

	/* Erase first page — deferred to first DATA packet to keep BEGIN fast.
	 * The erase-ahead logic in handle_data already handles page erasing. */
	ota.state = OTA_STATE_READY;
	ota.last_data_time = k_uptime_get();

	LOG_INF("OTA: Ready to receive %u bytes (%u packets)", image_size, total_packets);
	ota_send_status();
	return 0;
#endif /* OTA_USES_STAGING */
}

int esb_ota_handle_begin(const uint8_t *data, size_t len)
{
	uint32_t request = led_request_id();
	int err = ota_begin_impl(data, len, request);
	if (err && ota_feedback.request_id != request) {
		led_request_event(LED_OWNER_RADIO, request, led_event_id(), LED_REJECTED);
	}
	return err;
}

int esb_ota_handle_data(const uint8_t *data, size_t len)
{
#if !OTA_USES_STAGING
	(void)data;
	(void)len;
	return -ENOTSUP;
#else
	if (ota.state != OTA_STATE_READY && ota.state != OTA_STATE_RECEIVING) {
		LOG_WRN("OTA DATA: not in receiving state (state=%d)", ota.state);
		return -EINVAL;
	}

	if (len < OTA_DATA_HEADER_SIZE + 1) {
		LOG_ERR("OTA DATA: packet too short (%zu)", len);
		return -EINVAL;
	}

	bool has_crc32 = data[0] == ESB_OTA_DATA_CRC32_TYPE;
	if (!has_crc32 && data[0] != ESB_OTA_DATA_TYPE) {
		LOG_WRN("OTA DATA: unexpected packet type 0x%02X", data[0]);
		return -EINVAL;
	}
	if (!has_crc32 && ota.data_crc32_active) {
		LOG_WRN("OTA DATA: rejecting unverified legacy packet during CRC32 session");
		return -EBADMSG;
	}
	if (data[1] != connection_get_id()) {
		LOG_WRN("OTA DATA: tracker ID mismatch (got %u, expected %u)",
			data[1], connection_get_id());
		return -EINVAL;
	}

	size_t payload_len;
	if (has_crc32) {
		if (len < OTA_DATA_HEADER_SIZE + 1 + OTA_DATA_CRC32_SIZE) {
			LOG_ERR("OTA DATA: CRC32 packet too short (%zu)", len);
			return -EINVAL;
		}
		size_t data_end = len - OTA_DATA_CRC32_SIZE;
		uint32_t expected_crc = sys_get_le32(&data[data_end]);
		uint32_t calc_crc = crc32_ieee(&data[2], data_end - 2);
		if (calc_crc != expected_crc) {
			LOG_WRN("OTA DATA: CRC32 mismatch (seq=%u, got 0x%08X, calc 0x%08X)",
				sys_get_be16(&data[2]), expected_crc, calc_crc);
			return -EBADMSG;
		}
		payload_len = data_end - OTA_DATA_HEADER_SIZE;
	} else {
		payload_len = len - OTA_DATA_HEADER_SIZE;
	}
	if (payload_len > OTA_DATA_MAX_PAYLOAD) {
		LOG_WRN("OTA DATA: payload too large (%zu)", payload_len);
		return -EINVAL;
	}

	uint16_t seq = sys_get_be16(&data[2]);
	const uint8_t *payload = &data[OTA_DATA_HEADER_SIZE];

	/* Check sequence number (wraparound-safe using signed diff) */
	if (seq != ota.next_expected_seq) {
		int16_t diff = (int16_t)(seq - ota.next_expected_seq);
		if (diff < 0) {
			/* Duplicate packet, ignore */
			LOG_DBG("OTA DATA: duplicate seq %u (expected %u)", seq, ota.next_expected_seq);
			return 0;
		}
		/* Gap detected */
		LOG_DBG("OTA DATA: seq gap (got %u, expected %u)", seq, ota.next_expected_seq);
		ota_send_status(); /* Tell receiver what we need */
		return -EAGAIN;
	}

	/* Ensure non-final chunks stay consistent and never write past image size. */
	uint32_t remaining = ota.image_size - ota.bytes_written;
	if (remaining > payload_len) {
		if (ota.bytes_written == 0) {
			if (payload_len < 44) {
				LOG_WRN("OTA DATA: short initial chunk (%zu)", payload_len);
				return -EINVAL;
			}
			ota.chunk_size = (uint8_t)payload_len;
		} else if (payload_len != ota.chunk_size) {
			LOG_WRN("OTA DATA: unexpected chunk len %zu (expected %u, seq=%u)",
				payload_len, ota.chunk_size, seq);
			return -EINVAL;
		}
	} else {
		payload_len = remaining;
	}

	if (ota.bytes_written == 0 && payload_len >= sizeof(uint32_t)) {
		bool mcuboot_image = sys_get_le32(payload) == OTA_MCUBOOT_IMAGE_MAGIC;
	#if defined(CONFIG_BOOTLOADER_MCUBOOT)
		if (!mcuboot_image) {
			LOG_ERR("OTA DATA: MCUboot update image header is missing");
			ota.state = OTA_STATE_ERROR;
			ota.error_code = OTA_STATUS_VERIFY_FAIL;
			ota_send_status();
			return -EINVAL;
		}
#else
		if (mcuboot_image) {
			LOG_ERR("OTA DATA: MCUboot image is incompatible with this bootloader");
			ota.state = OTA_STATE_ERROR;
			ota.error_code = OTA_STATUS_VERIFY_FAIL;
			ota_send_status();
			return -EINVAL;
		}
#endif
	}

	if (has_crc32) {
		ota.data_crc32_active = true;
	}
	ota.state = OTA_STATE_RECEIVING;
	ota.last_data_time = k_uptime_get();

	/* Append data to page buffer */
	size_t copied = 0;
	while (copied < payload_len) {
		size_t space = OTA_FLASH_PAGE_SIZE - ota.page_buf_offset;
		size_t chunk = payload_len - copied;
		if (chunk > space) {
			chunk = space;
		}

		memcpy(&raw_ota_scratch.page[ota.page_buf_offset], &payload[copied], chunk);
		ota.page_buf_offset += chunk;
		copied += chunk;

			/* Page buffer full → write to flash */
			if (ota.page_buf_offset >= OTA_FLASH_PAGE_SIZE) {
				LOG_DBG("OTA: flushing to 0x%05X (seq=%u)", ota.page_buf_flash_addr, seq);
				struct esb_ota_page_buf pb = ota_page_buf_view();
				int err = esb_ota_flash_flush_page_buf(&pb);
				if (err) {
					ota.state = OTA_STATE_ERROR;
					ota.error_code = OTA_STATUS_FLASH_ERROR;
					ota_send_status();
					return err;
				}
			}
		}

		ota.bytes_written += payload_len;
		ota.next_expected_seq = seq + 1;

		/* Check if all data received */
		if (ota.bytes_written >= ota.image_size) {
			/* Flush any remaining data in page buffer */
			if (ota.page_buf_offset > 0) {
				struct esb_ota_page_buf pb = ota_page_buf_view();
				int err = esb_ota_flash_flush_page_buf(&pb);
				if (err) {
					ota.state = OTA_STATE_ERROR;
					ota.error_code = OTA_STATUS_FLASH_ERROR;
					ota_send_status();
					return err;
				}
			}
		LOG_INF("OTA: All data received (%u bytes, %u packets)",
			ota.bytes_written, ota.next_expected_seq);
	}

	/* Periodic status report */
	if (k_uptime_get() - ota.last_status_time >= OTA_STATUS_INTERVAL_MS) {
		ota_send_status();
	}

	return 0;
#endif
}

int esb_ota_handle_verify(void)
{
#if !OTA_USES_STAGING
	return -ENOTSUP;
#else
	/* VERIFY is meaningful only for a live, non-empty session. Never let
	 * the zeroed idle state look like a verified zero-byte image. Repeated
	 * VERIFY remains supported. */
	bool valid_session
		= ota.state == OTA_STATE_READY || ota.state == OTA_STATE_RECEIVING || ota.state == OTA_STATE_VERIFYING;
	if (!valid_session || ota.image_size == 0 || ota.bytes_written != ota.image_size) {
		if (ota.state != OTA_STATE_IDLE && ota.state != OTA_STATE_ERROR) {
			ota.error_code = OTA_STATUS_VERIFY_FAIL;
		}
		LOG_ERR(
			"OTA VERIFY: incomplete or invalid session (state=%d, %u/%u bytes)",
			ota.state,
			ota.bytes_written,
			ota.image_size
		);
		ota_send_status();
		led_request_event(LED_OWNER_RADIO, led_request_id(), led_event_id(), LED_REJECTED);
		return -EINVAL;
	}
	/* A valid session may be re-verified after a prior success. Clear the
	 * old marker before CRC work so a failed retry can never activate. */
	ota.error_code = 0;
	ota.state = OTA_STATE_VERIFYING;
	ota_send_status();

	uint32_t calc_crc;
	int err = esb_ota_flash_compute_crc32(ota.staging_base, ota.image_size,
					    raw_ota_scratch.page, &calc_crc);
	if (err) {
		ota.state = OTA_STATE_ERROR;
		ota.error_code = OTA_STATUS_FLASH_ERROR;
		ota_send_status();
		return err;
	}
	if (calc_crc != ota.image_crc32) {
		LOG_ERR("OTA VERIFY: CRC32 mismatch (calculated 0x%08X, expected 0x%08X)",
			calc_crc, ota.image_crc32);
		ota.state = OTA_STATE_ERROR;
		ota.error_code = OTA_STATUS_VERIFY_FAIL;
		ota_send_status();
		return -EINVAL;
	}

	if (ota.is_bootloader) {
		uint8_t bl_err = OTA_STATUS_VERIFY_FAIL;
		int bl_ret = ota_bl_verify_staged(ota.staging_base, ota.image_size,
						  BOARD_TARGET_STRING, &bl_err);
		if (bl_ret) {
			LOG_ERR("OTA BL VERIFY: staged bootloader rejected (err %d, status 0x%02X)",
				bl_ret, bl_err);
			ota.state = OTA_STATE_ERROR;
			ota.error_code = bl_err;
			ota_send_status();
			return bl_ret;
		}
	}

	LOG_INF("OTA: CRC32 verified OK (0x%08X)", calc_crc);
	ota.error_code = OTA_STATUS_VERIFY_OK;
	ota.last_data_time = k_uptime_get(); /* Reset timeout — waiting for ACTIVATE */
	k_msleep(100);
	ota_send_status();
	k_msleep(100);
	return 0;
#endif
}

#if OTA_USES_STAGING
static int ota_activate_impl(bool *admitted)
{
	*admitted = false;
	k_msleep(100);
	if (atomic_get(&ota_reboot_pending) ||
	    ota.state != OTA_STATE_VERIFYING || ota.error_code != OTA_STATUS_VERIFY_OK) {
		LOG_ERR("OTA ACTIVATE: firmware not verified");
		return -EINVAL;
	}
	/* Reserve before bootloader writes: a physically committed shutdown must
	 * win, but a deferred OFF must not strand a successfully prepared image. */
	int err = sys_ota_reboot_reserve();
	if (err) {
		return err;
	}
	*admitted = true;
	LOG_WRN("OTA: Activating new firmware...");
	ota.state = OTA_STATE_ACTIVATING;
	ota_send_status();

	k_msleep(50);

	uint8_t activate_err_code = OTA_STATUS_FLASH_ERROR;

	if (ota.is_bootloader) {
		if (!atomic_get(&ota_abort_requested) &&
		    !ota_bl_activate_preflight(ota.staging_base, &activate_err_code)) {
			err = -EAGAIN;
		}
	} else {
#if !OTA_USE_MCUBOOT
		/* This only computes the settings in RAM. Cancellation can still win. */
		if (!atomic_get(&ota_abort_requested)) {
			err = esb_ota_flash_prepare_bootloader_settings(ota.staging_base,
									ota.image_size,
									raw_ota_scratch.page);
			k_msleep(50);
		}
#endif
	}

	/* Commit before writing the MCUboot trailer or reporting a legacy copy
	 * as complete. The abort producer uses the same IRQ lock. */
	unsigned int key = irq_lock();
	bool cancelled = atomic_cas(&ota_abort_requested, 1, 0);
	if (!cancelled && !err) {
		atomic_set(&ota_reboot_pending, 1);
	}
	irq_unlock(key);
	if (cancelled) {
		ota_abort_reserved();
		return -ECANCELED;
	}

	if (!ota.is_bootloader) {
#if OTA_USE_MCUBOOT
		err = esb_ota_flash_request_mcuboot_upgrade();
		k_msleep(50);
#endif
	}

	if (err) {
		LOG_ERR("OTA ACTIVATE: failed to prepare activation (err %d)", err);
		ota.state = OTA_STATE_ERROR;
		ota.error_code = activate_err_code;
		atomic_set(&ota_reboot_pending, 0);
		sys_ota_reboot_resolve(false);
		ota_send_status();
		return err;
	}

	LOG_WRN("OTA: Activation complete, rebooting in 500ms...");
	ota.state = OTA_STATE_COMPLETE;
	ota_send_status();

	/* Brief delay to allow final status to be transmitted */
	k_msleep(500);

	LOG_INF("OTA: About to activate staged image");
	if (ota.is_bootloader) {
		LOG_INF("OTA BL: staging=0x%05X size=%u — invoking MBR COPY_BL",
			ota.staging_base, ota.image_size);
		k_msleep(200);

		led_quiesce();
		led_shutdown();
		ota_bl_activate_and_reset(ota.staging_base);
		sys_ota_reboot_resolve(true);
		return 0;
	}
#if !OTA_USE_MCUBOOT
	LOG_INF("OTA: staging=0x%05X final=0x%05X size=%u",
		ota.staging_base, ota.target_flash_base, ota.image_size);
	k_msleep(200);

	/* Copy from staging to final location (with IRQs disabled) and reset */
	led_quiesce();
	led_shutdown();
	esb_ota_flash_copy_and_reset(ota.staging_base, ota.target_flash_base, ota.image_size);

	/* If first page wasn't deferred, reboot via the reserved power owner. */
#endif
	sys_ota_reboot_resolve(true);
	return 0;
}
#endif /* OTA_USES_STAGING */

int esb_ota_handle_activate(void)
{
#if !OTA_USES_STAGING
	return -ENOTSUP;
#else
	bool admitted;
	int err = ota_activate_impl(&admitted);
	if (err && !admitted) {
		led_request_event(LED_OWNER_RADIO, led_request_id(), led_event_id(), LED_REJECTED);
	}
	return err;
#endif
}

void esb_ota_request_abort(void)
{
	/* Never carry an idle/rejected request into a later accepted session. */
	unsigned int key = irq_lock();
	if (ota.session_started && !atomic_get(&ota_reboot_pending)) {
		atomic_set(&ota_abort_requested, 1);
	}
	irq_unlock(key);
}

static void ota_abort_reserved(void)
{
	LOG_WRN("OTA: Aborted (was in state %d, %u/%u bytes written)",
		ota.state, ota.bytes_written, ota.image_size);

	atomic_set(&ota_reboot_pending, 1);
	memset(&ota, 0, sizeof(ota));
	if (!ota_feedback_terminal && ota_feedback.session) {
		led_result(ota_feedback, led_event_id(), LED_CANCELLED);
		ota_feedback_terminal = true;
	}
	/* Preserve the wire-level IDLE status without admitting sleep or a new
	 * session before the reserved recovery reboot has actually executed. */
	ota_send_status();

	LOG_WRN("OTA: Rebooting after cancellation");
	k_msleep(200);

	/* Staging and pre-RAM-engine aborts never modify the running application. */
	sys_ota_reboot_resolve(true);
}

static void ota_abort(void)
{
	if (atomic_get(&ota_reboot_pending) || !ota.session_started) {
		return;
	}

	if (sys_ota_reboot_reserve()) {
		led_request_event(LED_OWNER_RADIO, led_request_id(), led_event_id(), LED_REJECTED);
		return; /* Physical shutdown already owns the hardware. */
	}
	ota_abort_reserved();
}

static void ota_service_fw_info(void)
{
	/* The receiver stages profile 0 for QUERY_INFO. Its reliable
	 * reply cannot fit a private direct slot, including the final slot. */
	int64_t now = k_uptime_get();
	if (fw_info_pending && !tdma_profile_get() && now >= fw_info_retry_time) {
		int err = ota_send_fw_info();
		fw_info_pending = err != 0;
		fw_info_retry_time = now + 100;
		if (err) LOG_WRN("OTA: Firmware info deferred: %d", err);
	}
}

void esb_ota_service(void)
{
	ota_service_fw_info();
	if (atomic_cas(&ota_abort_requested, 1, 0)) {
		ota_abort();
		return;
	}
	if (atomic_get(&ota_reboot_pending) || !ota.session_started) {
		return;
	}

	bool failed = ota.state == OTA_STATE_ERROR;
	if (!failed && (k_uptime_get() - ota.last_data_time) <= OTA_TIMEOUT_MS) {
		return;
	}
	if (sys_ota_reboot_reserve()) {
		return; /* Never interrupt physically committed shutdown. */
	}
	atomic_set(&ota_reboot_pending, 1);
	if (failed) {
		LOG_ERR("OTA: Recovering failed session (error 0x%02X)", ota.error_code);
	} else {
		LOG_ERR("OTA: Timed out after %d ms with no data", OTA_TIMEOUT_MS);
		ota.state = OTA_STATE_ERROR;
		ota.error_code = OTA_STATUS_TIMEOUT;
	}
	ota_send_status();

	k_msleep(200);
	/* Staging and pre-RAM-engine errors never modify the running application. */
	sys_ota_reboot_resolve(true);
}

void esb_ota_periodic_status(void)
{
	if (!esb_ota_is_active()) {
		return;
	}

	/*
	 * Send an OTA_STATUS packet every call (~120 Hz from connection thread).
	 * Each TX triggers an ACK from the receiver which carries OTA data.
	 * This is the primary mechanism for pulling firmware data.
	 *
	 * The status packet always contains the current state and
	 * next_expected_seq so the receiver knows what to send next.
	 * The PC-side sees forwarded status at whatever rate the receiver relays.
	 */
	ota_send_status();
}

/* ── ESB Packet Handlers (connection owner drains esb.c RX queue) ─── */

void esb_ota_process_rx_packet(const uint8_t *data, size_t len)
{
	/* A queued packet must not overtake cancellation accepted by the remote
	 * command thread while an earlier packet handler was still running. */
	if (atomic_get(&ota_abort_requested)) {
		esb_ota_service();
	}
	if (atomic_get(&ota_reboot_pending)) {
		return;
	}
	if (len < 2) {
		return;
	}

	uint8_t type = data[0];
	switch (type) {
	case ESB_OTA_BEGIN_TYPE:
		esb_ota_handle_begin(data, len);
		break;
#if OTA_USES_STAGING
	case ESB_OTA_DATA_TYPE:
	case ESB_OTA_DATA_CRC32_TYPE:
		esb_ota_handle_data(data, len);
		break;
	case ESB_OTA_VERIFY_TYPE:
		esb_ota_handle_verify();
		break;
	case ESB_OTA_ACTIVATE_TYPE:
		esb_ota_handle_activate();
		break;
#endif
	default:
		LOG_WRN("OTA: Unknown packet type 0x%02X", type);
		break;
	}
}

/* Process truth includes recovery reboot locks after wire IDLE/error. Results
 * describe this update attempt, never claim a new image has booted. */
static void ota_update_led(void)
{
	bool pending = atomic_get(&ota_reboot_pending) != 0;
	bool active = pending || (ota.session_started && ota.state != OTA_STATE_ERROR);
	led_operation_publish(LED_OWNER_RADIO, esb_ota_is_active(), false);
	if (ota.session_started && ota.state == OTA_STATE_ERROR && ota_feedback.session && !ota_feedback_terminal) {
		led_result(ota_feedback, led_event_id(), LED_FAILED);
		ota_feedback_terminal = true;
	}
	enum led_semantic state = active ? LED_OTA_ACTIVE : LED_NONE;
	if (ota_feedback.session && state != ota_feedback_state) {
		ota_feedback_state = state;
		led_state(ota_feedback, ++ota_feedback_revision, state);
	}
}

static void ota_send_status(void)
{
	uint8_t pkt[OTA_STATUS_PACKET_SIZE];

	ota_update_led();

	pkt[0] = ESB_OTA_STATUS_TYPE;
	pkt[1] = connection_get_id();
	pkt[2] = esb_ota_get_status();
	sys_put_be16(ota.next_expected_seq, &pkt[3]);
	sys_put_le32(ota.bytes_written, &pkt[5]);
	pkt[9] = OTA_STATUS_CAP_DATA_CRC32;
	pkt[10] = 0;
	pkt[11] = 0;
	pkt[12] = crc8_ccitt(0, pkt, 12);

	esb_write(pkt, false, OTA_STATUS_PACKET_SIZE);
	ota.last_status_time = k_uptime_get();
}

static int ota_send_fw_info(void)
{
	uint8_t pkt[OTA_FW_INFO_UF2_PACKET_SIZE];
	memset(pkt, 0, sizeof(pkt));

	pkt[0] = ESB_OTA_FW_INFO_TYPE;
	pkt[1] = connection_get_id();
	pkt[2] = FW_VERSION_MAJOR;
	pkt[3] = FW_VERSION_MINOR;
	pkt[4] = FW_VERSION_PATCH;

	/* Build datetime packed (32-bit, BE):
	 *   bits 31-25: year-2020, bits 24-21: month, bits 20-16: day,
	 *   bits 15-11: hour, bits 10-5: minute, bits 4-0: second/2 */
	uint32_t build_dt = ((uint32_t)(BUILD_YEAR - 2020) & 0x7F) << 25 |
			    ((uint32_t)BUILD_MONTH & 0x0F) << 21 |
			    ((uint32_t)BUILD_DAY & 0x1F) << 16 |
			    ((uint32_t)BUILD_HOUR & 0x1F) << 11 |
			    ((uint32_t)BUILD_MIN & 0x3F) << 5 |
			    ((uint32_t)(BUILD_SEC / 2) & 0x1F);
	sys_put_be32(build_dt, &pkt[5]);

	/* Firmware size from linker symbol */
	extern char _flash_used[];
	sys_put_le32((uint32_t)_flash_used, &pkt[9]);

	/* Bootloader type */
#if defined(CONFIG_BOOTLOADER_MCUBOOT)
	pkt[13] = OTA_BOOTLOADER_MCUBOOT;
#elif CONFIG_BUILD_OUTPUT_UF2
	pkt[13] = OTA_BOOTLOADER_ADAFRUIT_UF2;
#elif CONFIG_BOARD_HAS_NRF5_BOOTLOADER
	pkt[13] = OTA_BOOTLOADER_NRF5_OPENDFU;
#else
	pkt[13] = OTA_BOOTLOADER_NONE;
#endif

	pkt[14] = OTA_PROTOCOL_VERSION;

	/* Board target string */
	memcpy(&pkt[15], BOARD_TARGET_STRING,
	       MIN(sizeof(BOARD_TARGET_STRING) - 1, OTA_BOARD_TARGET_MAX - 1));

	sys_put_be16((uint16_t)((IS_ENABLED(CONFIG_BOOTLOADER_MCUBOOT) ? 0 :
		OTA_FLASH_BASE) >> 12), &pkt[63]);

	pkt[65] = crc8_ccitt(0, pkt, 65);

	sys_get_bootloader_info(&pkt[67]);
	return esb_write(pkt, false, pkt[67] ? sizeof(pkt) : OTA_FW_INFO_PACKET_SIZE);
}


#if OTA_USES_STAGING
static struct esb_ota_page_buf ota_page_buf_view(void)
{
	return (struct esb_ota_page_buf){
		.buf = raw_ota_scratch.page,
		.offset = &ota.page_buf_offset,
		.flash_addr = &ota.page_buf_flash_addr,
		.last_erased = &ota.last_page_erased,
		.staging_base = ota.staging_base,
		.image_size = ota.image_size,
		.pre_erased = OTA_USE_MCUBOOT,
	};
}
#endif
#if OTA_USE_RAM_ENGINE
static void ota_launch_ram_engine(void)
{
#if CONFIG_ESB_OTA_FORCE_RAM_ENGINE
	LOG_WRN("OTA TEST: Launching forced nRF52840 native RAM engine (in-place)");
#else
	LOG_WRN("OTA: Launching RAM engine for in-place update");
#endif
	LOG_WRN("OTA: target=0x%05X size=%u crc32=0x%08X",
		ota.target_flash_base, ota.image_size, ota.image_crc32);
	k_msleep(200); /* Flush logs */

	/* Capture RADIO configuration before stopping ESB. */
	static struct ota_ram_engine_params params;
	params.radio_frequency   = NRF_RADIO->FREQUENCY;
	params.radio_mode        = NRF_RADIO->MODE;
	params.radio_pcnf0       = NRF_RADIO->PCNF0;
	params.radio_pcnf1       = NRF_RADIO->PCNF1;
	params.radio_crccnf      = NRF_RADIO->CRCCNF;
	params.radio_crcpoly     = NRF_RADIO->CRCPOLY;
	params.radio_crcinit     = NRF_RADIO->CRCINIT;

	params.radio_base0       = NRF_RADIO->BASE0;
	params.radio_base1       = NRF_RADIO->BASE1;
	params.radio_prefix0     = NRF_RADIO->PREFIX0;
	params.radio_prefix1     = NRF_RADIO->PREFIX1;
	params.radio_txaddress   = NRF_RADIO->TXADDRESS;
	params.radio_rxaddresses = NRF_RADIO->RXADDRESSES;
	params.radio_txpower     = NRF_RADIO->TXPOWER;

	LOG_DBG("OTA: RADIO capture: FREQ=%u MODE=%u PCNF0=0x%08X PCNF1=0x%08X",
		params.radio_frequency, params.radio_mode, params.radio_pcnf0, params.radio_pcnf1);
	LOG_DBG("OTA: RADIO capture: CRC_CNF=%u BASE0=0x%08X PREFIX0=0x%08X TXADDR=%u RXADDR=0x%02X",
		params.radio_crccnf, params.radio_base0, params.radio_prefix0,
		params.radio_txaddress, params.radio_rxaddresses);

	/* OTA state. */
	params.image_size        = ota.image_size;
	params.image_crc32       = ota.image_crc32;
	params.required_image_magic = IS_ENABLED(CONFIG_BOOTLOADER_MCUBOOT) ?
		OTA_MCUBOOT_IMAGE_MAGIC : 0;
	params.flash_target      = ota.target_flash_base;
	params.flash_limit = OTA_FLASH_END;
	params.page_size         = OTA_FLASH_PAGE_SIZE;
	params.next_expected_seq = 0;
	params.bytes_received    = 0;
	params.tracker_id        = connection_get_id();

	/* Bootloader settings: CRC16 is computed by the RAM engine after writing. */
	params.settings_addr = BOOTLOADER_SETTINGS_ADDR;

	params.page_buf = raw_ota_scratch.page;

	/* Stop ESB driver. */
	LOG_WRN("OTA: Stopping ESB driver");
	/* BEGIN already excluded raw RX; the engine keeps ownership through reset. */
	esb_disable();
	k_msleep(50);

	/* The native __ramfunc section is copied to executable SRAM during Zephyr
	 * early boot; do not duplicate it into a guessed-size local buffer. */
	k_msleep(200);

	/* Jump to the linked RAM engine with IRQs disabled. */
	led_quiesce();
	led_shutdown();
	unsigned int key = irq_lock();
	/* Close the last cancellation window before handing control permanently
	 * to bare metal. All sleeping teardown above remains outside this lock. */
	if (atomic_get(&ota_abort_requested)) {
		irq_unlock(key);
		esb_ota_service();
		return;
	}

	/* Disable MPU (SRAM is XN by default with Zephyr's MPU config). */
	MPU->CTRL = 0;
	__DSB();
	__ISB();

	ota_ram_engine(&params);
}
#endif /* OTA_USE_RAM_ENGINE */
