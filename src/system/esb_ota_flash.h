/*
	SlimeVR Code is placed under the MIT license
	Copyright (c) 2025 SlimeVR Contributors
*/
#ifndef SLIMENRF_ESB_OTA_FLASH_H
#define SLIMENRF_ESB_OTA_FLASH_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define OTA_FLASH_PAGE_SIZE 4096

#if CONFIG_CONNECTION_RAW_COLLECTION
#define RAW_RING_SIZE 128
#define RAW_PACKET_SIZE 52
#endif

#if defined(CONFIG_CONNECTION_RELAY)
#include "connection/relay_protocol.h"

struct relay_record {
	uint8_t data[RELAY_RECORD_MAX_LEN];
	uint16_t capture_frame;
	uint8_t length;
	uint8_t rssi;
};

_Static_assert(sizeof(struct relay_record) == 64, "relay_record must stay 64 bytes");
#endif

enum raw_ota_scratch_owner {
	RAW_OTA_SCRATCH_NONE = 0,
	RAW_OTA_SCRATCH_RELAY,
	RAW_OTA_SCRATCH_RAW,
	RAW_OTA_SCRATCH_OTA,
};

/* Exclusive shared scratch owned by one subsystem at a time under irq_lock:
 * - RAW collection: raw_ring[128][52] (6656 B)
 * - Relay helper cache: relay_records[80] (5120 B)
 * - OTA page buffer: page[4096] (4096 B) */
union raw_ota_scratch {
#if CONFIG_CONNECTION_RAW_COLLECTION
	uint8_t raw_ring[RAW_RING_SIZE][RAW_PACKET_SIZE];
#endif
#if defined(CONFIG_CONNECTION_RELAY)
	struct relay_record relay_records[RELAY_MAX_TRACKERS * RELAY_CACHE_MAX_FRAMES];
#endif
	_Alignas(4) uint8_t page[OTA_FLASH_PAGE_SIZE];
};

extern union raw_ota_scratch raw_ota_scratch;
extern uint8_t raw_ota_scratch_owner;

struct esb_ota_page_buf {
	uint8_t *buf;
	uint16_t *offset;
	uint32_t *flash_addr;
	uint32_t *last_erased;
	uint32_t staging_base;
	uint32_t image_size;
	bool pre_erased;
};

bool esb_ota_flash_ready(void);

int esb_ota_flash_erase_page(uint32_t addr);
int esb_ota_flash_write_page(uint32_t addr, const uint8_t *data, size_t len);
int esb_ota_flash_flush_page_buf(struct esb_ota_page_buf *pb);

/* Return the flash read status; publish the CRC only after all reads succeed.
 * scratch must hold OTA_FLASH_PAGE_SIZE bytes. All uint32_t CRC values are valid. */
int esb_ota_flash_compute_crc32(uint32_t addr, uint32_t size, uint8_t *scratch,
			      uint32_t *result);
int esb_ota_flash_compute_crc16_nordic(uint32_t addr, uint32_t size, uint8_t *scratch,
				     uint16_t *result);

int esb_ota_flash_prepare_bootloader_settings(uint32_t staging_base, uint32_t image_size,
					      uint8_t *scratch);
int esb_ota_flash_mcuboot_region(uint32_t *addr, uint32_t *capacity);
int esb_ota_flash_prepare_mcuboot_slot(void);
int esb_ota_flash_request_mcuboot_upgrade(void);
void esb_ota_flash_copy_and_reset(uint32_t staging_base, uint32_t target_base,
				  uint32_t image_size);

#endif /* SLIMENRF_ESB_OTA_FLASH_H */
