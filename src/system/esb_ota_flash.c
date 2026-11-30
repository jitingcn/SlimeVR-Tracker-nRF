/*
	SlimeVR Code is placed under the MIT license
	Copyright (c) 2025 SlimeVR Contributors
*/
/*
 * ESB OTA flash storage helpers: page erase/write, staging flush, CRC over
 * flash, Adafruit bootloader settings prep, and RAM-resident staging→app copy.
 */

#include "esb_ota_flash.h"
#include "esb_ota.h"

#include <zephyr/kernel.h>
#include <zephyr/drivers/flash.h>
#include <zephyr/sys/crc.h>
#include <zephyr/logging/log.h>
#if defined(CONFIG_BOOTLOADER_MCUBOOT) && DT_NODE_EXISTS(DT_NODELABEL(slot1_partition))
#include <zephyr/dfu/mcuboot.h>
#include <zephyr/storage/flash_map.h>
#define OTA_MCUBOOT_HAS_SECONDARY 1
#else
#define OTA_MCUBOOT_HAS_SECONDARY 0
#endif
#if defined(CONFIG_SOC_NRF52840)
#include "ota_flash_copy.h"
#include <cmsis_core.h>
#endif
#include <string.h>
#include <errno.h>

LOG_MODULE_REGISTER(esb_ota_flash, LOG_LEVEL_INF);

#if CONFIG_SOC_NRF52840
#define BOOTLOADER_SETTINGS_ADDR BOOTLOADER_SETTINGS_ADDR_52840
#elif CONFIG_SOC_NRF52833
#define BOOTLOADER_SETTINGS_ADDR BOOTLOADER_SETTINGS_ADDR_52833
#else
#define BOOTLOADER_SETTINGS_ADDR 0
#endif

static const struct device *flash_dev = DEVICE_DT_GET(DT_CHOSEN(zephyr_flash_controller));

#if BOOTLOADER_SETTINGS_ADDR != 0
/* Prepared bootloader settings (computed in thread context, written by RAM copier) */
static struct bootloader_settings prepared_bl_settings;
static bool bl_settings_prepared;
#endif

bool esb_ota_flash_ready(void)
{
	return device_is_ready(flash_dev);
}

int esb_ota_flash_erase_page(uint32_t addr)
{
	LOG_DBG("OTA: Erasing flash page at 0x%05X", addr);
	int err = flash_flatten(flash_dev, addr, OTA_FLASH_PAGE_SIZE);
	if (err) {
		LOG_ERR("OTA: Flash erase failed at 0x%05X (err %d)", addr, err);
	}
	return err;
}

static int esb_ota_flash_verify_page(uint32_t addr, const uint8_t *data, size_t len)
{
	uint8_t verify_buf[64];
	size_t offset = 0;

	while (offset < len) {
		size_t chunk = MIN(len - offset, sizeof(verify_buf));
		int err = flash_read(flash_dev, addr + offset, verify_buf, chunk);
		if (err) {
			return err;
		}
		if (memcmp(verify_buf, data + offset, chunk) != 0) {
			return -EIO;
		}
		offset += chunk;
	}

	return 0;
}

int esb_ota_flash_write_page(uint32_t addr, const uint8_t *data, size_t len)
{
	LOG_DBG("OTA: Writing %zu bytes to flash at 0x%05X", len, addr);
	int err = flash_write(flash_dev, addr, data, len);
	if (!err) {
		err = esb_ota_flash_verify_page(addr, data, len);
	}
	if (err && (addr & (OTA_FLASH_PAGE_SIZE - 1)) == 0 && len <= OTA_FLASH_PAGE_SIZE) {
		LOG_WRN("OTA: Flash write/verify failed at 0x%05X (err %d), retrying page", addr, err);
		err = esb_ota_flash_erase_page(addr);
		if (!err) {
			err = flash_write(flash_dev, addr, data, len);
		}
		if (!err) {
			err = esb_ota_flash_verify_page(addr, data, len);
		}
	}
	if (err) {
		LOG_ERR("OTA: Flash write failed at 0x%05X (err %d)", addr, err);
	}
	return err;
}

int esb_ota_flash_flush_page_buf(struct esb_ota_page_buf *pb)
{
	if (*pb->offset == 0) {
		return 0;
	}

	uint32_t flash_addr = *pb->flash_addr;

	size_t write_len = *pb->offset;
	size_t write_align = flash_get_write_block_size(flash_dev);
	if (write_align == 0 || write_align > OTA_FLASH_PAGE_SIZE) {
		return -EINVAL;
	}
	if (write_len % write_align) {
		while (write_len % write_align) {
			pb->buf[write_len++] = 0xFF;
		}
	}

	LOG_DBG("OTA: Flush page 0x%05X (%zu bytes)", flash_addr, write_len);

	/* Erase and write to staging area */
	if (!pb->pre_erased && flash_addr > *pb->last_erased) {
		int err = esb_ota_flash_erase_page(flash_addr);
		if (err) {
			return err;
		}
		*pb->last_erased = flash_addr;
	}
	int err = esb_ota_flash_write_page(flash_addr, pb->buf, write_len);
	if (err) {
		return err;
	}

	/* Advance to next page — current page write already committed. */
	*pb->flash_addr += OTA_FLASH_PAGE_SIZE;
	*pb->offset = 0;

	/* Pre-erase next page (best-effort). Next flush retries via last_erased. */
	uint32_t next_page = *pb->flash_addr;
	if (!pb->pre_erased && next_page < pb->staging_base + pb->image_size) {
		err = esb_ota_flash_erase_page(next_page);
		if (err) {
			LOG_WRN("OTA: next-page pre-erase failed at 0x%05X (err %d)", next_page, err);
		} else {
			*pb->last_erased = next_page;
		}
	}

	return 0;
}

int esb_ota_flash_mcuboot_region(uint32_t *addr, uint32_t *capacity)
{
#if OTA_MCUBOOT_HAS_SECONDARY
	if (!boot_is_img_confirmed()) {
		return -EBUSY;
	}

	const uint8_t area_id = PARTITION_ID(slot1_partition);
	const struct flash_area *area;
	int err = flash_area_open(area_id, &area);
	if (err) {
		return err;
	}

	size_t image_offset = boot_get_image_start_offset(area_id);
	ssize_t trailer_offset = boot_get_area_trailer_status_offset(area_id);
	if (trailer_offset < 0 || area->fa_size <= image_offset ||
	    (size_t)trailer_offset <= image_offset) {
		flash_area_close(area);
		return -ENOMEM;
	}

	*addr = area->fa_off + image_offset;
	*capacity = (uint32_t)trailer_offset - image_offset;
	flash_area_close(area);
	return 0;
#else
	ARG_UNUSED(addr);
	ARG_UNUSED(capacity);
	return -ENOTSUP;
#endif
}

int esb_ota_flash_prepare_mcuboot_slot(void)
{
#if OTA_MCUBOOT_HAS_SECONDARY
	const struct flash_area *area;
	int err = flash_area_open(PARTITION_ID(slot1_partition), &area);
	if (err) {
		return err;
	}

	err = flash_area_flatten(area, 0, area->fa_size);
	flash_area_close(area);
	return err;
#else
	return -ENOTSUP;
#endif
}

int esb_ota_flash_request_mcuboot_upgrade(void)
{
#if OTA_MCUBOOT_HAS_SECONDARY
	return boot_request_upgrade(BOOT_UPGRADE_TEST);
#else
	return -ENOTSUP;
#endif
}

void esb_ota_flash_copy_and_reset(uint32_t staging_base, uint32_t target_base,
				  uint32_t image_size)
{
#if defined(CONFIG_SOC_NRF52840)
	LOG_WRN("OTA: Copying %u bytes from staging 0x%05X to final 0x%05X — IRQs off, then reset",
		image_size, staging_base, target_base);
	k_msleep(500); /* Flush logs */

	/* Prepare params */
	static struct flash_copy_params params;
	params.src_addr = staging_base;
	params.dst_addr = target_base;
	params.size = image_size;
	params.page_size = OTA_FLASH_PAGE_SIZE;

	/* Include bootloader settings if prepared */
	if (bl_settings_prepared) {
		params.settings_addr = BOOTLOADER_SETTINGS_ADDR;
		BUILD_ASSERT(sizeof(prepared_bl_settings) <= sizeof(params.settings_data),
			"bootloader_settings too large for flash_copy_params");
		memcpy(params.settings_data, &prepared_bl_settings,
		       sizeof(prepared_bl_settings));
		params.settings_words = sizeof(prepared_bl_settings) / 4;
	} else {
		params.settings_addr = 0; /* Skip */
		params.settings_words = 0;
	}

	__disable_irq();

	/* Disable MPU so we can execute code from RAM (SRAM is XN by default with Zephyr's MPU config) */
	MPU->CTRL = 0;
	__DSB();
	__ISB();

	ota_flash_copy_from_ram(&params);
#else
	ARG_UNUSED(staging_base);
	ARG_UNUSED(target_base);
	ARG_UNUSED(image_size);
	LOG_ERR("OTA: in-place flash copy is not supported on this SoC");
#endif
}

int esb_ota_flash_compute_crc32(uint32_t addr, uint32_t size, uint8_t *scratch,
			      uint32_t *result)
{
	uint32_t crc = 0;
	uint32_t remaining = size;
	uint32_t offset = addr;

	while (remaining > 0) {
		size_t chunk = MIN(remaining, OTA_FLASH_PAGE_SIZE);
		int err = flash_read(flash_dev, offset, scratch, chunk);
		if (err) {
			LOG_ERR("OTA: Flash read failed at 0x%05X (err %d)", offset, err);
			return err;
		}
		crc = crc32_ieee_update(crc, scratch, chunk);
		offset += chunk;
		remaining -= chunk;
	}

	*result = crc;
	return 0;
}

/**
 * Compute the Nordic SDK CRC-16 used by the Adafruit bootloader
 * for application validation (bank_0_crc field).
 */
int esb_ota_flash_compute_crc16_nordic(uint32_t addr, uint32_t size, uint8_t *scratch,
				     uint16_t *result)
{
	uint16_t crc = 0xFFFF;
	uint32_t remaining = size;
	uint32_t offset = addr;

	while (remaining > 0) {
		size_t chunk = MIN(remaining, OTA_FLASH_PAGE_SIZE);
		int err = flash_read(flash_dev, offset, scratch, chunk);
		if (err) {
			LOG_ERR("OTA: Flash read failed at 0x%05X (err %d)", offset, err);
			return err;
		}

		for (size_t i = 0; i < chunk; i++) {
			crc = (uint8_t)(crc >> 8) | (crc << 8);
			crc ^= scratch[i];
			crc ^= (uint8_t)(crc & 0xFF) >> 4;
			crc ^= (crc << 8) << 4;
			crc ^= ((crc & 0xFF) << 4) << 1;
		}

		offset += chunk;
		remaining -= chunk;
	}

	*result = crc;
	return 0;
}

int esb_ota_flash_prepare_bootloader_settings(uint32_t staging_base, uint32_t image_size,
					      uint8_t *scratch)
{
#if BOOTLOADER_SETTINGS_ADDR == 0
	LOG_ERR("OTA: Bootloader settings address not defined for this SoC");
	return -ENOTSUP;
#else
	struct bootloader_settings settings = {
		.bank_0 = BANK_VALID_APP,
		.bank_0_crc = 0,
		.bank_1 = BANK_INVALID_APP,
		.padding = 0,
		.bank_0_size = image_size,
		.sd_image_size = 0,
		.bl_image_size = 0,
		.app_image_size = 0,
		.sd_image_start = 0,
	};

	uint16_t crc;
	int err = esb_ota_flash_compute_crc16_nordic(staging_base, image_size, scratch, &crc);
	if (err) {
		LOG_ERR("OTA: CRC-16 read failed, refusing activate");
		bl_settings_prepared = false;
		return err;
	}
	settings.bank_0_crc = crc;
	if (settings.bank_0_crc == 0) {
		/* Legitimate zero is rare; still refuse skip-check activate. */
		LOG_ERR("OTA: CRC-16 is 0; refusing activate (bootloader would skip check)");
		bl_settings_prepared = false;
		return -EINVAL;
	}
	LOG_INF("OTA: Bootloader CRC-16 = 0x%04X", settings.bank_0_crc);

	prepared_bl_settings = settings;
	bl_settings_prepared = true;

	LOG_INF("OTA: Bootloader settings prepared (will be written by RAM copier)");
	return 0;
#endif
}
