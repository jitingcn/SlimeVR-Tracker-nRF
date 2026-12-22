/*
	SlimeVR Code is placed under the MIT license
	Copyright (c) 2026 SlimeVR Contributors
*/
#ifndef SLIMENRF_OTA_BOOTLOADER_H
#define SLIMENRF_OTA_BOOTLOADER_H

#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifndef OTA_BL_HOST_TEST
#include "globals.h"
#endif

#if defined(OTA_BL_HOST_TEST)
#define OTA_BL_SUPPORTED 1
#elif defined(ADAFRUIT_BOOTLOADER) && ADAFRUIT_BOOTLOADER && \
	(defined(CONFIG_SOC_NRF52840) || defined(CONFIG_SOC_NRF52833))
#define OTA_BL_SUPPORTED 1
#else
#define OTA_BL_SUPPORTED 0
#endif

#define OTA_BL_IMAGE_MAX_SIZE   0x0000A000u /* 40 KiB: 38 KiB code + 2 KiB CF2 config */
#define OTA_BL_CONFIG_OFFSET    0x00009800u /* Offset of BOOTLOADER_CONFIG from BL start */
#define OTA_BL_CONFIG_SIZE      0x00000800u /* 2 KiB CF2 config region */
#define OTA_BL_PAGE_SIZE        0x00001000u
#define OTA_BL_MBR_SIZE         0x00001000u

#define OTA_BL_CF2_MAGIC0       0x1E9E10F1u
#define OTA_BL_CF2_MAGIC1       0x20227A79u
#define OTA_BL_CF2_KEY_FLASH    204u
#define OTA_BL_CF2_KEY_RAM      205u
#define OTA_BL_CF2_KEY_BOARD_ID 208u
#define OTA_BL_CF2_KEY_FAMILY   209u

#define OTA_BL_SD_MAGIC_NUMBER  0x51B1E5DBu
#define OTA_BL_BOARD_ID_MAX     64u

#if defined(CONFIG_SOC_NRF52840)
#define OTA_BL_REGION_START     0x000F4000u
#define OTA_BL_CONFIG_ADDR      0x000FD800u
#define OTA_BL_MBR_PARAMS_ADDR  0x000FE000u
#define OTA_BL_SETTINGS_ADDR    0x000FF000u
#define OTA_BL_FLASH_BYTES      0x00100000u
#define OTA_BL_RAM_START        0x20008000u
#define OTA_BL_RAM_BYTES        0x00040000u
#define OTA_BL_RAM_END          0x20040000u
#define OTA_BL_UF2_FAMILY       0xADA52840u
#elif defined(CONFIG_SOC_NRF52833)
#define OTA_BL_REGION_START     0x00074000u
#define OTA_BL_CONFIG_ADDR      0x0007D800u
#define OTA_BL_MBR_PARAMS_ADDR  0x0007E000u
#define OTA_BL_SETTINGS_ADDR    0x0007F000u
#define OTA_BL_FLASH_BYTES      0x00080000u
#define OTA_BL_RAM_START        0x20008000u
#define OTA_BL_RAM_BYTES        0x00020000u
#define OTA_BL_RAM_END          0x20020000u
#define OTA_BL_UF2_FAMILY       0x621E937Au
#else
#define OTA_BL_REGION_START     0u
#define OTA_BL_CONFIG_ADDR      0u
#define OTA_BL_MBR_PARAMS_ADDR  0u
#define OTA_BL_SETTINGS_ADDR    0u
#define OTA_BL_FLASH_BYTES      0u
#define OTA_BL_RAM_START        0u
#define OTA_BL_RAM_BYTES        0u
#define OTA_BL_RAM_END          0u
#define OTA_BL_UF2_FAMILY       0u
#endif

struct ota_bl_acl_region {
	uint32_t addr;
	uint32_t size;
	uint32_t perm;
};

struct ota_bl_cf2_info {
	uint32_t flash_bytes;
	uint32_t ram_bytes;
	uint32_t board_id;
	uint32_t uf2_family;
};

struct ota_bl_settings_view {
	uint16_t bank_0;
	uint16_t bank_0_crc;
	uint16_t bank_1;
	uint32_t bank_0_size;
};

/* Pure host-testable validation helpers */
bool ota_bl_acl_range_protected_raw(const struct ota_bl_acl_region *regions, size_t count,
				    uint32_t start, uint32_t size, uint32_t perm_mask);

int ota_bl_check_mbr_and_uicr(uint32_t mbr_reset_vec, uint32_t mbr_svc_vec,
			      uint32_t mbr_bl_word, uint32_t mbr_param_word,
			      uint32_t uicr_bl_word, uint32_t uicr_param_word,
			      uint32_t expected_bl_start, uint32_t expected_mbr_params);

uint16_t ota_bl_crc16_nordic_mem(const uint8_t *data, uint32_t len);

int ota_bl_check_existing_app_mem(uint32_t sd_magic_word, uint32_t sd_size_word,
				  uint32_t running_base, uint32_t staging_base,
				  uint32_t ram_end,
				  const struct ota_bl_settings_view *settings,
				  const uint8_t *app_image, uint32_t app_image_len);

int ota_bl_parse_cf2(const uint8_t *bl_img, uint32_t image_size, struct ota_bl_cf2_info *out);

int ota_bl_extract_board_id(const uint8_t *code_region, size_t len, char *out, size_t out_cap);

bool ota_bl_board_id_allowed(const char *cur_id, const char *new_id, const char *board_target);

int ota_bl_validate_staged_mem(const uint8_t *staged_40k, uint32_t image_size,
			       const uint8_t *current_40k, const char *board_target,
			       uint32_t bl_start, uint32_t bl_config_addr,
			       uint32_t flash_bytes, uint32_t ram_start,
			       uint32_t ram_bytes, uint32_t ram_end,
			       uint32_t uf2_family, uint8_t *ota_error_out);

#if OTA_BL_SUPPORTED
/* Runtime entry points used by esb_ota.c */
bool ota_bl_is_bootloader_request(uint32_t flash_base);

bool ota_bl_acl_blocks_app_ota(uint32_t target_base, uint32_t aligned_size,
			       uint32_t staging_base);

int ota_bl_begin_preflight(uint32_t image_size, uint32_t running_base, uint32_t running_end,
			   uint32_t ota_flash_end, uint32_t *staging_base_out,
			   uint8_t *ota_error_out);

int ota_bl_verify_staged(uint32_t staging_base, uint32_t image_size, const char *board_target,
			 uint8_t *ota_error_out);

bool ota_bl_activate_preflight(uint32_t staging_base, uint8_t *ota_error_out);

void ota_bl_activate_and_reset(uint32_t staging_base);
#else
static inline bool ota_bl_is_bootloader_request(uint32_t flash_base)
{
	(void)flash_base;
	return false;
}

static inline bool ota_bl_acl_blocks_app_ota(uint32_t target_base, uint32_t aligned_size,
					     uint32_t staging_base)
{
	(void)target_base;
	(void)aligned_size;
	(void)staging_base;
	return false;
}

static inline int ota_bl_begin_preflight(uint32_t image_size, uint32_t running_base,
					 uint32_t running_end, uint32_t ota_flash_end,
					 uint32_t *staging_base_out, uint8_t *ota_error_out)
{
	(void)image_size;
	(void)running_base;
	(void)running_end;
	(void)ota_flash_end;
	(void)staging_base_out;
	if (ota_error_out != NULL) {
		*ota_error_out = 0x13u; /* OTA_STATUS_SIZE_ERROR */
	}
	return -ENOTSUP;
}

static inline int ota_bl_verify_staged(uint32_t staging_base, uint32_t image_size,
				       const char *board_target, uint8_t *ota_error_out)
{
	(void)staging_base;
	(void)image_size;
	(void)board_target;
	if (ota_error_out != NULL) {
		*ota_error_out = 0x10u; /* OTA_STATUS_ERROR */
	}
	return -ENOTSUP;
}

static inline bool ota_bl_activate_preflight(uint32_t staging_base, uint8_t *ota_error_out)
{
	(void)staging_base;
	if (ota_error_out != NULL) {
		*ota_error_out = 0x10u; /* OTA_STATUS_ERROR */
	}
	return false;
}

static inline void ota_bl_activate_and_reset(uint32_t staging_base)
{
	(void)staging_base;
}
#endif

#endif /* SLIMENRF_OTA_BOOTLOADER_H */
