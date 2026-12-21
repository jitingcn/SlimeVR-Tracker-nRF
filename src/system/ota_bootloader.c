/*
	SlimeVR Code is placed under the MIT license
	Copyright (c) 2026 SlimeVR Contributors
*/
/*
 * Bootloader OTA validation and Nordic MBR SD_MBR_COMMAND_COPY_BL handoff.
 *
 * Active on Adafruit UF2 nRF52840 tracker targets (and host unit tests);
 * nRF52833 trackers lack the 40 KiB staging margin and compile this unit empty.
 */

#include "ota_bootloader.h"

#if OTA_BL_SUPPORTED

#include <errno.h>
#include <string.h>

#ifdef OTA_BL_HOST_TEST
#define OTA_STATUS_VERIFY_FAIL    0x04
#define OTA_STATUS_ERROR          0x10
#define OTA_STATUS_BOARD_MISMATCH 0x11
#define OTA_STATUS_FLASH_ERROR    0x12
#define OTA_STATUS_SIZE_ERROR     0x13
#define BANK_VALID_APP            0x01
#define BANK_VALID_SD             0xA5
#define BANK_VALID_BOOT           0xAA
#else
#include "esb_ota.h"
#include "connection/esb.h"
#include "power_battery.h"
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>
#include <zephyr/toolchain.h>
#include <cmsis_core.h>
#include <hal/nrf_acl.h>
#include <hal/nrf_power.h>
#include <hal/nrf_uicr.h>
#include <hal/nrf_wdt.h>

LOG_MODULE_REGISTER(ota_bootloader, LOG_LEVEL_INF);
#endif

static uint16_t read_le16(const uint8_t *p)
{
	return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static uint32_t read_le32(const uint8_t *p)
{
	return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) |
	       ((uint32_t)p[3] << 24);
}

bool ota_bl_acl_range_protected_raw(const struct ota_bl_acl_region *regions, size_t count,
				    uint32_t start, uint32_t size, uint32_t perm_mask)
{
	if (size == 0u || perm_mask == 0u) {
		return false;
	}

	uint32_t end = start + size;
	if (end < start) {
		end = UINT32_MAX;
	}

	for (size_t i = 0; i < count; i++) {
		uint32_t r_start = regions[i].addr;
		uint32_t r_size = regions[i].size;
		uint32_t r_perm = regions[i].perm;

		if (r_size == 0u || (r_perm & perm_mask) == 0u) {
			continue;
		}
		uint32_t r_end = r_start + r_size;
		if (r_end < r_start) {
			r_end = UINT32_MAX;
		}
		if (start < r_end && r_start < end) {
			return true;
		}
	}

	return false;
}

static bool valid_mbr_thumb_vector(uint32_t vec)
{
	if ((vec & 1u) == 0u) {
		return false;
	}
	uint32_t pc = vec & ~1u;
	return pc >= 0x40u && pc < OTA_BL_MBR_SIZE;
}

int ota_bl_check_mbr_and_uicr(uint32_t mbr_reset_vec, uint32_t mbr_svc_vec,
			      uint32_t mbr_bl_word, uint32_t mbr_param_word,
			      uint32_t uicr_bl_word, uint32_t uicr_param_word,
			      uint32_t expected_bl_start, uint32_t expected_mbr_params)
{
	if (expected_bl_start == 0u || expected_mbr_params == 0u) {
		return -ENOTSUP;
	}
	if (!valid_mbr_thumb_vector(mbr_reset_vec) || !valid_mbr_thumb_vector(mbr_svc_vec)) {
		return -EINVAL;
	}

	uint32_t effective_bl = (mbr_bl_word != 0xFFFFFFFFu) ? mbr_bl_word : uicr_bl_word;
	uint32_t effective_param = (mbr_param_word != 0xFFFFFFFFu) ? mbr_param_word : uicr_param_word;

	if (effective_bl != expected_bl_start || effective_param != expected_mbr_params) {
		return -EINVAL;
	}
	return 0;
}

uint16_t ota_bl_crc16_nordic_mem(const uint8_t *data, uint32_t len)
{
	uint16_t crc = 0xFFFFu;

	for (uint32_t i = 0; i < len; i++) {
		crc = (uint16_t)((uint8_t)(crc >> 8) | (crc << 8));
		crc ^= data[i];
		crc ^= (uint8_t)(crc & 0xFFu) >> 4;
		crc ^= (uint16_t)((crc << 8) << 4);
		crc ^= (uint16_t)(((crc & 0xFFu) << 4) << 1);
	}
	return crc;
}

int ota_bl_check_existing_app_mem(uint32_t sd_magic_word, uint32_t sd_size_word,
				  uint32_t running_base, uint32_t staging_base,
				  uint32_t ram_end,
				  const struct ota_bl_settings_view *settings,
				  const uint8_t *app_image, uint32_t app_image_len)
{
	if (settings == NULL || app_image == NULL || staging_base <= OTA_BL_MBR_SIZE) {
		return -EINVAL;
	}

	uint32_t expected_app_base = OTA_BL_MBR_SIZE;
	if (sd_magic_word == OTA_BL_SD_MAGIC_NUMBER) {
		if (sd_size_word < OTA_BL_MBR_SIZE || sd_size_word >= staging_base ||
		    (sd_size_word & (OTA_BL_PAGE_SIZE - 1u)) != 0u) {
			return -EINVAL;
		}
		expected_app_base = sd_size_word;
	}

	if (expected_app_base != running_base || running_base >= staging_base) {
		return -EINVAL;
	}

	/* Refuse if SoftDevice or Bootloader DFU swap is still pending in settings. */
	if (settings->bank_0 == BANK_VALID_SD || settings->bank_1 == BANK_VALID_BOOT) {
		return -EBUSY;
	}

	uint32_t max_app_span = staging_base - expected_app_base;
	if (app_image_len < 8u) {
		return -EINVAL;
	}

	uint32_t sp = read_le32(app_image);
	uint32_t reset = read_le32(app_image + 4u);
	bool vector_valid = !(sp == 0xFFFFFFFFu && reset == 0xFFFFFFFFu) &&
			    sp >= 0x20000000u && sp <= ram_end && (sp & 3u) == 0u &&
			    (reset & 1u) != 0u &&
			    reset >= expected_app_base && reset < staging_base;

	if (settings->bank_0 == BANK_VALID_APP) {
		if (settings->bank_0_crc != 0u) {
			if (settings->bank_0_size < 8u ||
			    settings->bank_0_size > max_app_span ||
			    settings->bank_0_size > app_image_len) {
				return -EINVAL;
			}
			uint16_t calc_crc = ota_bl_crc16_nordic_mem(app_image, settings->bank_0_size);
			return calc_crc == settings->bank_0_crc ? 0 : -EINVAL;
		}
		return vector_valid ? 0 : -EINVAL;
	}

	if (settings->bank_0 == 0xFFFFu) {
		return vector_valid ? 0 : -EINVAL;
	}

	return -EINVAL;
}

int ota_bl_parse_cf2(const uint8_t *bl_img, uint32_t image_size, struct ota_bl_cf2_info *out)
{
	if (bl_img == NULL || out == NULL) {
		return -EINVAL;
	}
	if (image_size < OTA_BL_CONFIG_OFFSET + 16u || image_size > OTA_BL_IMAGE_MAX_SIZE) {
		return -EINVAL;
	}

	const uint8_t *cfg = bl_img + OTA_BL_CONFIG_OFFSET;
	uint32_t magic0 = read_le32(cfg);
	uint32_t magic1 = read_le32(cfg + 4u);
	uint32_t used = read_le32(cfg + 8u);
	uint32_t total = read_le32(cfg + 12u);

	if (magic0 != OTA_BL_CF2_MAGIC0 || magic1 != OTA_BL_CF2_MAGIC1) {
		return -EINVAL;
	}
	uint32_t max_entries = (OTA_BL_CONFIG_SIZE - 16u) / 8u;
	if (used == 0u || used > total || total > max_entries) {
		return -EINVAL;
	}
	if (OTA_BL_CONFIG_OFFSET + 16u + used * 8u > image_size) {
		return -EINVAL;
	}

	struct ota_bl_cf2_info info = {0};
	uint8_t seen = 0u;

	for (uint32_t i = 0; i < used; i++) {
		const uint8_t *entry = cfg + 16u + i * 8u;
		uint32_t key = read_le32(entry);
		uint32_t val = read_le32(entry + 4u);
		uint8_t bit = 0u;

		switch (key) {
		case OTA_BL_CF2_KEY_FLASH:
			bit = 0x01u;
			info.flash_bytes = val;
			break;
		case OTA_BL_CF2_KEY_RAM:
			bit = 0x02u;
			info.ram_bytes = val;
			break;
		case OTA_BL_CF2_KEY_BOARD_ID:
			bit = 0x04u;
			info.board_id = val;
			break;
		case OTA_BL_CF2_KEY_FAMILY:
			bit = 0x08u;
			info.uf2_family = val;
			break;
		default:
			continue;
		}
		if ((seen & bit) != 0u) {
			return -EINVAL;
		}
		seen |= bit;
	}

	if (seen != 0x0Fu || info.board_id == 0u || info.board_id == 0xFFFFFFFFu) {
		return -EINVAL;
	}

	*out = info;
	return 0;
}

int ota_bl_extract_board_id(const uint8_t *code_region, size_t len, char *out, size_t out_cap)
{
	static const char prefix[] = "Board-ID: ";
	const size_t prefix_len = sizeof(prefix) - 1u;

	if (code_region == NULL || out == NULL || out_cap < 2u || len < prefix_len + 3u) {
		return -EINVAL;
	}

	size_t found = 0u;
	size_t found_len = 0u;

	for (size_t i = 0; i + prefix_len < len; i++) {
		if (memcmp(code_region + i, prefix, prefix_len) != 0) {
			continue;
		}
		size_t start = i + prefix_len;
		size_t j = start;
		while (j < len && code_region[j] != '\r' && code_region[j] != '\n') {
			uint8_t ch = code_region[j];
			if (ch < 0x21u || ch > 0x7Eu) {
				return -EINVAL;
			}
			j++;
		}
		if (j + 1u >= len || code_region[j] != '\r' || code_region[j + 1u] != '\n') {
			return -EINVAL;
		}
		size_t id_len = j - start;
		if (id_len == 0u || id_len >= out_cap) {
			return -EINVAL;
		}
		if (found == 0u) {
			memcpy(out, code_region + start, id_len);
			out[id_len] = '\0';
			found_len = id_len;
		} else if (id_len != found_len || memcmp(out, code_region + start, id_len) != 0) {
			return -EINVAL;
		}
		found++;
		i = j + 1u;
	}

	return found == 1u ? 0 : -ENOENT;
}

bool ota_bl_board_id_allowed(const char *cur_id, const char *new_id, const char *board_target)
{
	if (cur_id == NULL || new_id == NULL || cur_id[0] == '\0' || new_id[0] == '\0') {
		return false;
	}
	if (strcmp(cur_id, new_id) == 0) {
		return true;
	}
	/* Approved unidirectional migration on ProMicro hardware:
	 * stock nice!nano bootloader -> SlimeNRF ProMicro bootloader. */
	if (board_target != NULL && strncmp(board_target, "promicro_uf2/", 13) == 0 &&
	    strcmp(cur_id, "nRF52840-nicenano") == 0 &&
	    strcmp(new_id, "nRF52840-SlimeNRFTracker-ProMicro") == 0) {
		return true;
	}
	return false;
}

int ota_bl_validate_staged_mem(const uint8_t *staged_40k, uint32_t image_size,
			       const uint8_t *current_40k, const char *board_target,
			       uint32_t bl_start, uint32_t bl_config_addr,
			       uint32_t flash_bytes, uint32_t ram_start,
			       uint32_t ram_bytes, uint32_t ram_end,
			       uint32_t uf2_family, uint8_t *ota_error_out)
{
	if (staged_40k == NULL || current_40k == NULL ||
	    image_size < OTA_BL_CONFIG_OFFSET + 16u || image_size > OTA_BL_IMAGE_MAX_SIZE ||
	    bl_config_addr != bl_start + OTA_BL_CONFIG_OFFSET) {
		if (ota_error_out != NULL) {
			*ota_error_out = OTA_STATUS_VERIFY_FAIL;
		}
		return -EINVAL;
	}

	/* MBR COPY_BL copies the full 40 KiB block; require erased tail bytes. */
	for (uint32_t i = image_size; i < OTA_BL_IMAGE_MAX_SIZE; i++) {
		if (staged_40k[i] != 0xFFu) {
			if (ota_error_out != NULL) {
				*ota_error_out = OTA_STATUS_VERIFY_FAIL;
			}
			return -EINVAL;
		}
	}

	/* Vector table sanity: initial MSP and Thumb Reset_Handler. */
	uint32_t msp = read_le32(staged_40k);
	uint32_t reset = read_le32(staged_40k + 4u);
	if (msp <= ram_start || msp > ram_end || (msp & 3u) != 0u || (reset & 1u) == 0u) {
		if (ota_error_out != NULL) {
			*ota_error_out = OTA_STATUS_VERIFY_FAIL;
		}
		return -EINVAL;
	}
	uint32_t reset_pc = reset & ~1u;
	if (reset_pc < bl_start + 8u || reset_pc > bl_config_addr - 4u) {
		if (ota_error_out != NULL) {
			*ota_error_out = OTA_STATUS_VERIFY_FAIL;
		}
		return -EINVAL;
	}
	uint32_t reset_off = reset_pc - bl_start;
	if (reset_off > image_size - 4u ||
	    read_le16(staged_40k + reset_off) == 0xFFFFu ||
	    read_le32(staged_40k + reset_off) == 0xFFFFFFFFu) {
		if (ota_error_out != NULL) {
			*ota_error_out = OTA_STATUS_VERIFY_FAIL;
		}
		return -EINVAL;
	}

	/* CF2 layout and board-ID check. */
	struct ota_bl_cf2_info new_cf2;
	struct ota_bl_cf2_info cur_cf2;
	if (ota_bl_parse_cf2(staged_40k, image_size, &new_cf2) != 0 ||
	    ota_bl_parse_cf2(current_40k, OTA_BL_IMAGE_MAX_SIZE, &cur_cf2) != 0) {
		if (ota_error_out != NULL) {
			*ota_error_out = OTA_STATUS_VERIFY_FAIL;
		}
		return -EINVAL;
	}
	if (new_cf2.flash_bytes != flash_bytes || new_cf2.ram_bytes != ram_bytes ||
	    new_cf2.uf2_family != uf2_family) {
		if (ota_error_out != NULL) {
			*ota_error_out = OTA_STATUS_BOARD_MISMATCH;
		}
		return -EINVAL;
	}
	if (new_cf2.board_id != cur_cf2.board_id) {
		if (ota_error_out != NULL) {
			*ota_error_out = OTA_STATUS_BOARD_MISMATCH;
		}
		return -EINVAL;
	}

	/* Unambiguous Board-ID string check to prevent cross-board flashing
	 * across boards that share a USB VID/PID in CF2 key 208. */
	char cur_board_id[OTA_BL_BOARD_ID_MAX];
	char new_board_id[OTA_BL_BOARD_ID_MAX];
	if (ota_bl_extract_board_id(current_40k, OTA_BL_CONFIG_OFFSET, cur_board_id,
				    sizeof(cur_board_id)) != 0 ||
	    ota_bl_extract_board_id(staged_40k, OTA_BL_CONFIG_OFFSET, new_board_id,
				    sizeof(new_board_id)) != 0) {
		if (ota_error_out != NULL) {
			*ota_error_out = OTA_STATUS_BOARD_MISMATCH;
		}
		return -EINVAL;
	}
	if (!ota_bl_board_id_allowed(cur_board_id, new_board_id, board_target)) {
		if (ota_error_out != NULL) {
			*ota_error_out = OTA_STATUS_BOARD_MISMATCH;
		}
		return -EINVAL;
	}

	return 0;
}

#ifndef OTA_BL_HOST_TEST

bool ota_bl_is_bootloader_request(uint32_t flash_base)
{
	return flash_base == OTA_BL_REGION_START;
}

static bool acl_blocks_range(uint32_t start, uint32_t size, uint32_t perm_mask)
{
	struct ota_bl_acl_region regions[ARRAY_SIZE(NRF_ACL->ACL)];

	for (size_t i = 0; i < ARRAY_SIZE(NRF_ACL->ACL); i++) {
		regions[i].addr = NRF_ACL->ACL[i].ADDR;
		regions[i].size = NRF_ACL->ACL[i].SIZE;
		regions[i].perm = NRF_ACL->ACL[i].PERM;
	}
	return ota_bl_acl_range_protected_raw(regions, ARRAY_SIZE(regions), start, size,
					      perm_mask);
}

static bool acl_blocks_bl_ota(uint32_t staging_base)
{
	const uint32_t rw = ACL_ACL_PERM_READ_Msk | ACL_ACL_PERM_WRITE_Msk;

	if (acl_blocks_range(0u, OTA_BL_MBR_SIZE, ACL_ACL_PERM_READ_Msk)) {
		LOG_ERR("OTA BL: ACL blocks MBR read");
		return true;
	}
	if (acl_blocks_range(staging_base, OTA_BL_IMAGE_MAX_SIZE, rw)) {
		LOG_ERR("OTA BL: ACL blocks staging 0x%05X", staging_base);
		return true;
	}
	if (acl_blocks_range(OTA_BL_REGION_START, OTA_BL_SETTINGS_ADDR - OTA_BL_REGION_START, rw)) {
		LOG_ERR("OTA BL: ACL blocks bootloader/MBR params (update bootloader via USB first)");
		return true;
	}
	if (acl_blocks_range(OTA_BL_SETTINGS_ADDR, OTA_BL_PAGE_SIZE, ACL_ACL_PERM_READ_Msk)) {
		LOG_ERR("OTA BL: ACL blocks bootloader settings read");
		return true;
	}
	return false;
}

bool ota_bl_acl_blocks_app_ota(uint32_t target_base, uint32_t aligned_size,
			       uint32_t staging_base)
{
	const uint32_t rw = ACL_ACL_PERM_READ_Msk | ACL_ACL_PERM_WRITE_Msk;

	if (acl_blocks_range(target_base, aligned_size, rw)) {
		LOG_ERR("OTA: ACL blocks target 0x%05X", target_base);
		return true;
	}
	if (staging_base != 0u && acl_blocks_range(staging_base, aligned_size, rw)) {
		LOG_ERR("OTA: ACL blocks staging 0x%05X", staging_base);
		return true;
	}
	if (acl_blocks_range(OTA_BL_SETTINGS_ADDR, OTA_BL_PAGE_SIZE, rw)) {
		LOG_ERR("OTA: ACL blocks bootloader settings at 0x%05X", OTA_BL_SETTINGS_ADDR);
		return true;
	}
	return false;
}

#define OTA_BL_MIN_BATTERY_PPTT 3000 /* 30.00% */

static bool ota_bl_battery_sufficient(void)
{
	if (power_battery_device_plugged()) {
		return true;
	}
	if (power_battery_is_low()) {
		return false;
	}
	int16_t pptt = power_battery_current_pptt();
	if (power_battery_pptt_is_valid(pptt) && pptt < OTA_BL_MIN_BATTERY_PPTT) {
		return false;
	}
	return true;
}

int ota_bl_begin_preflight(uint32_t image_size, uint32_t running_base, uint32_t running_end,
			   uint32_t ota_flash_end, uint32_t *staging_base_out,
			   uint8_t *ota_error_out)
{
	if (image_size < OTA_BL_CONFIG_OFFSET + 16u || image_size > OTA_BL_IMAGE_MAX_SIZE) {
		LOG_ERR("OTA BL: invalid image size %u", image_size);
		*ota_error_out = OTA_STATUS_SIZE_ERROR;
		return -EINVAL;
	}

	if (ota_flash_end <= OTA_BL_IMAGE_MAX_SIZE + OTA_BL_MBR_SIZE) {
		*ota_error_out = OTA_STATUS_SIZE_ERROR;
		return -ENOMEM;
	}

	uint32_t staging_base = (ota_flash_end - OTA_BL_IMAGE_MAX_SIZE) & ~(OTA_BL_PAGE_SIZE - 1u);
	uint32_t running_end_aligned = ROUND_UP(running_end, OTA_BL_PAGE_SIZE);
	if (staging_base < running_end_aligned) {
		LOG_ERR("OTA BL: insufficient free flash for 40 KiB staging (staging 0x%05X < app end 0x%05X)",
			staging_base, running_end_aligned);
		*ota_error_out = OTA_STATUS_SIZE_ERROR;
		return -ENOMEM;
	}

	/* Check ACL before any dereference of MBR, bootloader, or settings flash. */
	if (acl_blocks_bl_ota(staging_base)) {
		*ota_error_out = OTA_STATUS_FLASH_ERROR;
		return -EACCES;
	}

	const volatile uint32_t *mbr_vec = (const volatile uint32_t *)0x00000000u;
	uint32_t mbr_bl = *(const volatile uint32_t *)0x00000FF8u;
	uint32_t mbr_param = *(const volatile uint32_t *)0x00000FFCu;
	uint32_t uicr_bl = NRF_UICR->NRFFW[0];
	uint32_t uicr_param = NRF_UICR->NRFFW[1];

	if (ota_bl_check_mbr_and_uicr(mbr_vec[1], mbr_vec[11], mbr_bl, mbr_param, uicr_bl,
				      uicr_param, OTA_BL_REGION_START,
				      OTA_BL_MBR_PARAMS_ADDR) != 0) {
		LOG_ERR("OTA BL: MBR/UICR mismatch (mbr=0x%08X/0x%08X uicr=0x%08X/0x%08X)",
			mbr_bl, mbr_param, uicr_bl, uicr_param);
		*ota_error_out = OTA_STATUS_FLASH_ERROR;
		return -ENOTSUP;
	}

	/* Verify the running application remains bootable after bootloader update. */
	if (acl_blocks_range(0x00003000u, 16u, ACL_ACL_PERM_READ_Msk) ||
	    acl_blocks_range(running_base, staging_base - running_base, ACL_ACL_PERM_READ_Msk)) {
		LOG_ERR("OTA BL: ACL blocks application verification read");
		*ota_error_out = OTA_STATUS_FLASH_ERROR;
		return -EACCES;
	}

	uint32_t sd_magic = *(const volatile uint32_t *)0x00003004u;
	uint32_t sd_size = *(const volatile uint32_t *)0x00003008u;
	const struct bootloader_settings *bl_settings =
		(const struct bootloader_settings *)OTA_BL_SETTINGS_ADDR;
	struct ota_bl_settings_view view = {
		.bank_0 = bl_settings->bank_0,
		.bank_0_crc = bl_settings->bank_0_crc,
		.bank_1 = bl_settings->bank_1,
		.bank_0_size = bl_settings->bank_0_size,
	};

	if (ota_bl_check_existing_app_mem(sd_magic, sd_size, running_base, staging_base,
					  OTA_BL_RAM_END, &view,
					  (const uint8_t *)running_base,
					  staging_base - running_base) != 0) {
		LOG_ERR("OTA BL: existing application/settings state is unsafe for bootloader update");
		*ota_error_out = OTA_STATUS_FLASH_ERROR;
		return -EINVAL;
	}

	if (!ota_bl_battery_sufficient()) {
		LOG_ERR("OTA BL: battery too low for bootloader update (require >= 30%% or USB power)");
		*ota_error_out = OTA_STATUS_ERROR;
		return -EAGAIN;
	}

	*staging_base_out = staging_base;
	return 0;
}

int ota_bl_verify_staged(uint32_t staging_base, uint32_t image_size, const char *board_target,
			 uint8_t *ota_error_out)
{
	if (acl_blocks_bl_ota(staging_base)) {
		*ota_error_out = OTA_STATUS_FLASH_ERROR;
		return -EACCES;
	}

	return ota_bl_validate_staged_mem((const uint8_t *)staging_base, image_size,
					  (const uint8_t *)OTA_BL_REGION_START, board_target,
					  OTA_BL_REGION_START, OTA_BL_CONFIG_ADDR,
					  OTA_BL_FLASH_BYTES, OTA_BL_RAM_START,
					  OTA_BL_RAM_BYTES, OTA_BL_RAM_END,
					  OTA_BL_UF2_FAMILY, ota_error_out);
}

bool ota_bl_activate_preflight(uint32_t staging_base, uint8_t *ota_error_out)
{
	if (acl_blocks_bl_ota(staging_base)) {
		*ota_error_out = OTA_STATUS_FLASH_ERROR;
		return false;
	}
	if (!ota_bl_battery_sufficient()) {
		LOG_ERR("OTA BL: battery dropped below threshold before activation");
		*ota_error_out = OTA_STATUS_ERROR;
		return false;
	}
	/* Pre-reset MBR COPY_BL erases/writes 1 page (MBR_PARAMS_PAGE, ~90 ms)
	 * then issues SYSRESETREQ which resets WDT. Require >= 1 s WDT margin. */
	if ((NRF_WDT->RUNSTATUS & WDT_RUNSTATUS_RUNSTATUS_Msk) != 0u && NRF_WDT->CRV < 32768u) {
		LOG_ERR("OTA BL: WDT timeout too short (%u ticks) for MBR COPY_BL", NRF_WDT->CRV);
		*ota_error_out = OTA_STATUS_ERROR;
		return false;
	}
	return true;
}

struct mbr_copy_bl_cmd {
	uint32_t command; /* 0 = SD_MBR_COMMAND_COPY_BL */
	uint32_t bl_src;
	uint32_t bl_len; /* Length in 32-bit words */
	uint32_t reserved;
};

static struct mbr_copy_bl_cmd mbr_cmd_buf __aligned(4);

static __ramfunc FUNC_NORETURN void ota_bl_mbr_trampoline(struct mbr_copy_bl_cmd *cmd)
{
	/* Disable SysTick and all external NVIC interrupts. */
	SysTick->CTRL = 0u;
	NVIC->ICER[0] = 0xFFFFFFFFu;
	NVIC->ICPR[0] = 0xFFFFFFFFu;
#if defined(__NRF_NVIC_ISER_COUNT) && __NRF_NVIC_ISER_COUNT == 2
	NVIC->ICER[1] = 0xFFFFFFFFu;
	NVIC->ICPR[1] = 0xFFFFFFFFu;
#else
	NVIC->ICER[1] = 0xFFFFFFFFu;
	NVIC->ICPR[1] = 0xFFFFFFFFu;
#endif
	SCB->ICSR = SCB_ICSR_PENDSTCLR_Msk | SCB_ICSR_PENDSVCLR_Msk;

	/* Ensure SVCall has highest configurable priority (0). */
	NVIC_SetPriority(SVCall_IRQn, 0u);

	/* Feed all enabled WDT reload channels before the 1-page MBR param write. */
	if ((NRF_WDT->RUNSTATUS & WDT_RUNSTATUS_RUNSTATUS_Msk) != 0u) {
		uint32_t rren = NRF_WDT->RREN;
		for (uint32_t i = 0; i < 8u; i++) {
			if ((rren & (1u << i)) != 0u) {
				NRF_WDT->RR[i] = WDT_RR_RR_Reload;
			}
		}
	}

	/* Clear stale DFU/recovery markers so the new bootloader boots the app. */
	NRF_POWER->GPREGRET = 0u;

	/* Refuse SVC handoff if unexpectedly invoked from handler mode (IPSR != 0). */
	if (__get_IPSR() != 0u) {
		SCB->AIRCR = (0x5FAu << SCB_AIRCR_VECTKEY_Pos) | SCB_AIRCR_SYSRESETREQ_Msk;
		__DSB();
		for (;;) {
		}
	}

	/* Atomic MSP switch, VTOR=0, unmask for SVC #0x18, and fallback reset
	 * without touching any C stack locals after switching MSP. */
	__asm volatile(
		"cpsid i\n"
		"movs  r3, #0\n"
		"msr   control, r3\n"
		"isb\n"
		"msr   msp, %[stack]\n"
		"str   r3, [%[vtor]]\n"
		"dsb\n"
		"isb\n"
		"msr   basepri, r3\n"
		"msr   faultmask, r3\n"
		"cpsie i\n"
		"isb\n"
		"mov   r0, %[cmd]\n"
		"svc   #0x18\n"
		"cpsid i\n"
		"str   %[rst_val], [%[aircr]]\n"
		"dsb\n"
		"1: b 1b\n"
		:
		: [stack] "r"(OTA_BL_RAM_END - 64u),
		  [vtor] "r"((uint32_t)&SCB->VTOR),
		  [cmd] "r"((uint32_t)cmd),
		  [aircr] "r"((uint32_t)&SCB->AIRCR),
		  [rst_val] "r"((0x5FAu << SCB_AIRCR_VECTKEY_Pos) | SCB_AIRCR_SYSRESETREQ_Msk)
		: "r0", "r1", "r2", "r3", "memory");
	__builtin_unreachable();
}

void ota_bl_activate_and_reset(uint32_t staging_base)
{
	/* Skip flash erase/copy if the staged bootloader already matches flash. */
	if (memcmp((const void *)staging_base, (const void *)OTA_BL_REGION_START,
		   OTA_BL_IMAGE_MAX_SIZE) == 0) {
		LOG_INF("OTA BL: staged bootloader matches installed bootloader, rebooting");
		__disable_irq();
		NRF_POWER->GPREGRET = 0u;
		SCB->AIRCR = (0x5FAu << SCB_AIRCR_VECTKEY_Pos) | SCB_AIRCR_SYSRESETREQ_Msk;
		__DSB();
		for (;;) {
		}
	}

	mbr_cmd_buf.command = 0u; /* SD_MBR_COMMAND_COPY_BL */
	mbr_cmd_buf.bl_src = staging_base;
	mbr_cmd_buf.bl_len = OTA_BL_IMAGE_MAX_SIZE / sizeof(uint32_t);
	mbr_cmd_buf.reserved = 0u;

	esb_disable();
	__disable_irq();

	/* Disable MPU before entering __ramfunc (SRAM is XN under Zephyr MPU). */
	MPU->CTRL = 0u;
	__DSB();
	__ISB();

	ota_bl_mbr_trampoline(&mbr_cmd_buf);
}

#endif /* !OTA_BL_HOST_TEST */

#else /* !OTA_BL_SUPPORTED */

typedef int ota_bl_empty_unit_t;

#endif /* OTA_BL_SUPPORTED */
