/*
	SlimeVR Code is placed under the MIT license
	Copyright (c) 2025 SlimeVR Contributors
*/
#ifndef SLIMENRF_OTA_FLASH_COPY_H
#define SLIMENRF_OTA_FLASH_COPY_H

#include <stdint.h>

struct flash_copy_params {
	uint32_t src_addr;      /* Staging area start (flash offset) */
	uint32_t dst_addr;      /* Final location start (flash offset) */
	uint32_t size;          /* Image size in bytes */
	uint32_t page_size;     /* Flash page size (4096) */
	uint32_t settings_addr; /* Bootloader settings page address (0 to skip) */
	uint32_t settings_data[8]; /* Bootloader settings (32 bytes max) */
	uint32_t settings_words;   /* Number of 32-bit words to write */
};

_Noreturn void ota_flash_copy_from_ram(const struct flash_copy_params *p);

#endif
