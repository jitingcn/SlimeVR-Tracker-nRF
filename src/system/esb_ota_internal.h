#ifndef SLIMENRF_ESB_OTA_INTERNAL_H
#define SLIMENRF_ESB_OTA_INTERNAL_H

#include "esb_ota.h"
#include <zephyr/storage/flash_map.h>
#include <zephyr/toolchain.h>

/* ── Flash configuration ─────────────────────────────────────────── */

/* MCUboot update BINs include the image header and therefore start at slot0.
 * Legacy raw images start after the MBR. */
#if defined(CONFIG_BOOTLOADER_MCUBOOT)
#define OTA_FLASH_BASE      PARTITION_OFFSET(slot0_partition)
#else
#define OTA_APP_PARTITION   DT_CHOSEN(zephyr_code_partition)
#define OTA_FLASH_BASE      MAX(PARTITION_NODE_OFFSET(OTA_APP_PARTITION), 0x1000)
#define OTA_APP_END         (PARTITION_NODE_OFFSET(OTA_APP_PARTITION) + \
			     PARTITION_NODE_SIZE(OTA_APP_PARTITION))
#endif

/* Dual-slot MCUboot takes priority over the SoC-specific flash layout. */
#if defined(CONFIG_BOOTLOADER_MCUBOOT) && DT_NODE_EXISTS(DT_NODELABEL(slot1_partition))
#define OTA_FLASH_END        0
#define OTA_USE_RAM_ENGINE   0
#define OTA_USE_MCUBOOT      1
#define BOOTLOADER_SETTINGS_ADDR 0
#define OTA_SUPPORTED        1
#elif defined(CONFIG_BOOTLOADER_MCUBOOT)
#if CONFIG_SOC_NRF52833
#define OTA_FLASH_END        PARTITION_OFFSET(storage_partition)
#define OTA_USE_RAM_ENGINE   1
#define OTA_SUPPORTED        1
#else
#define OTA_FLASH_END        0
#define OTA_USE_RAM_ENGINE   0
#define OTA_SUPPORTED        0
#endif
#define OTA_USE_MCUBOOT      0
#define BOOTLOADER_SETTINGS_ADDR 0
#elif CONFIG_SOC_NRF52840
#define OTA_FLASH_END        MIN(OTA_APP_END, 0xEE000)
#define OTA_USE_RAM_ENGINE   IS_ENABLED(CONFIG_ESB_OTA_FORCE_RAM_ENGINE)
#define OTA_USE_MCUBOOT      0
#define BOOTLOADER_SETTINGS_ADDR BOOTLOADER_SETTINGS_ADDR_52840
#define OTA_SUPPORTED        1
#elif CONFIG_SOC_NRF52833
#if DT_NODE_EXISTS(DT_NODELABEL(storage_partition))
#define OTA_FLASH_END MIN(OTA_APP_END, PARTITION_OFFSET(storage_partition))
#else
#error "nRF52833 OTA requires a storage_partition DT app boundary"
#endif
#define OTA_USE_RAM_ENGINE   1
#define OTA_USE_MCUBOOT      0
#define BOOTLOADER_SETTINGS_ADDR BOOTLOADER_SETTINGS_ADDR_52833
#define OTA_SUPPORTED        1
#else
#define OTA_FLASH_END        MIN(OTA_APP_END, OTA_FLASH_BASE + 256 * 1024)
#define OTA_USE_RAM_ENGINE   0
#define OTA_USE_MCUBOOT      0
#define BOOTLOADER_SETTINGS_ADDR 0
#define OTA_SUPPORTED        0
#endif

#ifndef OTA_USES_STAGING
#if defined(OTA_BL_SUPPORTED)
#define OTA_USES_STAGING (OTA_SUPPORTED && (!OTA_USE_RAM_ENGINE || OTA_BL_SUPPORTED))
#else
#define OTA_USES_STAGING 1
#endif
#endif

#if OTA_USE_RAM_ENGINE
struct ota_ram_engine_params {
	/* ESB radio configuration (captured from RADIO registers before entry).
	 * Fields match NRF_RADIO offsets 0x508..0x53C so the RAM engine can load
	 * them in a single loop. */
	union {
		struct {
			uint32_t radio_frequency;   /* 0x508 */
			uint32_t radio_txpower;     /* 0x50C */
			uint32_t radio_mode;        /* 0x510 */
			uint32_t radio_pcnf0;       /* 0x514 */
			uint32_t radio_pcnf1;       /* 0x518 */
			uint32_t radio_base0;       /* 0x51C */
			uint32_t radio_base1;       /* 0x520 */
			uint32_t radio_prefix0;     /* 0x524 */
			uint32_t radio_prefix1;     /* 0x528 */
			uint32_t radio_txaddress;   /* 0x52C */
			uint32_t radio_rxaddresses; /* 0x530 */
			uint32_t radio_crccnf;      /* 0x534 */
			uint32_t radio_crcpoly;     /* 0x538 */
			uint32_t radio_crcinit;     /* 0x53C */
		};
		uint32_t radio_regs[14];
	};

	uint32_t image_size;
	uint32_t image_crc32;
	uint32_t required_image_magic;
	uint32_t flash_target;
	uint32_t flash_limit;        /* Exclusive app/NVS boundary; 0 disables check */
	uint32_t page_size;
	uint16_t next_expected_seq;
	uint32_t bytes_received;
	uint8_t tracker_id;
	uint32_t settings_addr;      /* Bootloader settings page address (0 = skip) */
	uint8_t *page_buf;           /* 4 KiB in RAM, aligned to 4 bytes */
};

__ramfunc void ota_ram_engine(const struct ota_ram_engine_params *params);
#endif

#endif
