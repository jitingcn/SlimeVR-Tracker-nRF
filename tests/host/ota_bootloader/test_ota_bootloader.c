#include <assert.h>
#include <errno.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "ota_bootloader.h"

#define OTA_STATUS_VERIFY_FAIL    0x04
#define OTA_STATUS_BOARD_MISMATCH 0x11
#define BANK_VALID_APP            0x01
#define BANK_VALID_SD             0xA5
#define BANK_VALID_BOOT           0xAA
#define ACL_WRITE                 (1u << 1)
#define ACL_READ                  (1u << 2)

static void put_le32(uint8_t *p, uint32_t v)
{
	p[0] = (uint8_t)(v & 0xFFu);
	p[1] = (uint8_t)((v >> 8) & 0xFFu);
	p[2] = (uint8_t)((v >> 16) & 0xFFu);
	p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

static uint32_t build_bl_image(uint8_t buf[OTA_BL_IMAGE_MAX_SIZE], uint32_t bl_start,
			       uint32_t flash_bytes, uint32_t ram_bytes, uint32_t uf2_family,
			       uint32_t cf2_board_id, const char *board_id_str)
{
	memset(buf, 0xFF, OTA_BL_IMAGE_MAX_SIZE);

	/* Vector table */
	put_le32(buf + 0x00, 0x20000000u + ram_bytes);
	put_le32(buf + 0x04, (bl_start + 0x100u) | 1u);
	/* Non-erased instruction at Reset_Handler */
	put_le32(buf + 0x100, 0x4770BF00u);

	/* Embed INFO_UF2.TXT snippet */
	if (board_id_str != NULL) {
		char line[128];
		int n = snprintf(line, sizeof(line),
				 "UF2 Bootloader 0.11.3-slimenrf\r\nBoard-ID: %s\r\nDate: Dec 21 2026\r\n",
				 board_id_str);
		assert(n > 0 && (size_t)n < 0x1000u);
		memcpy(buf + 0x1000, line, (size_t)n);
	}

	/* CF2 config at +0x9800 (5 entries => 16 + 40 = 56 = 0x38 bytes) */
	uint8_t *cfg = buf + OTA_BL_CONFIG_OFFSET;
	put_le32(cfg + 0, OTA_BL_CF2_MAGIC0);
	put_le32(cfg + 4, OTA_BL_CF2_MAGIC1);
	put_le32(cfg + 8, 5u);
	put_le32(cfg + 12, 100u);
	put_le32(cfg + 16, OTA_BL_CF2_KEY_FLASH);
	put_le32(cfg + 20, flash_bytes);
	put_le32(cfg + 24, OTA_BL_CF2_KEY_RAM);
	put_le32(cfg + 28, ram_bytes);
	put_le32(cfg + 32, OTA_BL_CF2_KEY_BOARD_ID);
	put_le32(cfg + 36, cf2_board_id);
	put_le32(cfg + 40, OTA_BL_CF2_KEY_FAMILY);
	put_le32(cfg + 44, uf2_family);
	put_le32(cfg + 48, 210u);
	put_le32(cfg + 52, 0x20u);

	return OTA_BL_CONFIG_OFFSET + 56u;
}

static void test_acl(void)
{
	struct ota_bl_acl_region regions[2] = {
		{.addr = 0x000F4000u, .size = 0x0000C000u, .perm = ACL_WRITE},
		{.addr = 0x00000000u, .size = 0x00001000u, .perm = ACL_READ},
	};
	assert(ota_bl_acl_range_protected_raw(regions, 2, 0x000FE000u, 0x1000u, ACL_WRITE));
	assert(!ota_bl_acl_range_protected_raw(regions, 2, 0x000FE000u, 0x1000u, ACL_READ));
	assert(ota_bl_acl_range_protected_raw(regions, 2, 0x000FE000u, 0x1000u, ACL_READ | ACL_WRITE));
	assert(ota_bl_acl_range_protected_raw(regions, 2, 0x00000000u, 0x1000u, ACL_READ));
	assert(!ota_bl_acl_range_protected_raw(regions, 2, 0x000E4000u, 0xA000u, ACL_READ | ACL_WRITE));
	/* nRF52833 ACL ranges (bootloader 0x74000..0x80000, staging 0x64000..0x6E000) */
	struct ota_bl_acl_region regions_833[1] = {
		{.addr = 0x00074000u, .size = 0x0000C000u, .perm = ACL_WRITE},
	};
	assert(ota_bl_acl_range_protected_raw(regions_833, 1, 0x0007E000u, 0x1000u, ACL_WRITE));
	assert(!ota_bl_acl_range_protected_raw(regions_833, 1, 0x00064000u, 0xA000u, ACL_READ | ACL_WRITE));
}

static void test_mbr_uicr(void)
{
	/* UICR fallback when MBR 0xFF8/0xFFC are 0xFFFFFFFF */
	assert(ota_bl_check_mbr_and_uicr(0x0A81u, 0x0AA5u, 0xFFFFFFFFu, 0xFFFFFFFFu,
					 0x000F4000u, 0x000FE000u, 0x000F4000u, 0x000FE000u) == 0);
	/* MBR flash words override UICR */
	assert(ota_bl_check_mbr_and_uicr(0x0A81u, 0x0AA5u, 0x000F4000u, 0x000FE000u,
					 0x00074000u, 0x0007E000u, 0x000F4000u, 0x000FE000u) == 0);
	/* Mismatched MBR flash overrides matching UICR -> must reject */
	assert(ota_bl_check_mbr_and_uicr(0x0A81u, 0x0AA5u, 0x000E0000u, 0x000FE000u,
					 0x000F4000u, 0x000FE000u, 0x000F4000u, 0x000FE000u) != 0);
	/* Bad SVCall vector (not Thumb or outside MBR) */
	assert(ota_bl_check_mbr_and_uicr(0x0A81u, 0x0AA4u, 0xFFFFFFFFu, 0xFFFFFFFFu,
					 0x000F4000u, 0x000FE000u, 0x000F4000u, 0x000FE000u) != 0);
	assert(ota_bl_check_mbr_and_uicr(0x0A81u, 0x00001001u, 0xFFFFFFFFu, 0xFFFFFFFFu,
					 0x000F4000u, 0x000FE000u, 0x000F4000u, 0x000FE000u) != 0);
	assert(ota_bl_check_mbr_and_uicr(0x00000011u, 0x0AA5u, 0xFFFFFFFFu, 0xFFFFFFFFu,
					 0x000F4000u, 0x000FE000u, 0x000F4000u, 0x000FE000u) != 0);
	/* nRF52833 MBR/UICR bootloader and parameter page addresses */
	assert(ota_bl_check_mbr_and_uicr(0x0A81u, 0x0AA5u, 0xFFFFFFFFu, 0xFFFFFFFFu,
					 0x00074000u, 0x0007E000u, 0x00074000u, 0x0007E000u) == 0);
	assert(ota_bl_check_mbr_and_uicr(0x0A81u, 0x0AA5u, 0x000F4000u, 0x000FE000u,
					 0x00074000u, 0x0007E000u, 0x00074000u, 0x0007E000u) != 0);
}

static void test_existing_app(void)
{
	uint8_t app[256];
	memset(app, 0x5A, sizeof(app));
	put_le32(app + 0, 0x20040000u);
	put_le32(app + 4, 0x00001201u);

	uint16_t crc = ota_bl_crc16_nordic_mem(app, sizeof(app));
	struct ota_bl_settings_view s = {
		.bank_0 = BANK_VALID_APP,
		.bank_0_crc = crc,
		.bank_1 = 0x00FFu,
		.bank_0_size = sizeof(app),
	};
	assert(ota_bl_check_existing_app_mem(0xFFFFFFFFu, 0xFFFFFFFFu, 0x00001000u, 0x000E4000u,
					     0x20040000u, &s, app, sizeof(app)) == 0);

	/* Bad CRC16 rejected */
	s.bank_0_crc ^= 1u;
	assert(ota_bl_check_existing_app_mem(0xFFFFFFFFu, 0xFFFFFFFFu, 0x00001000u, 0x000E4000u,
					     0x20040000u, &s, app, sizeof(app)) != 0);
	s.bank_0_crc = crc;

	/* Pending SD/BL DFU rejected */
	s.bank_1 = BANK_VALID_BOOT;
	assert(ota_bl_check_existing_app_mem(0xFFFFFFFFu, 0xFFFFFFFFu, 0x00001000u, 0x000E4000u,
					     0x20040000u, &s, app, sizeof(app)) == -EBUSY);
	s.bank_1 = 0x00FFu;
	s.bank_0 = BANK_VALID_SD;
	assert(ota_bl_check_existing_app_mem(0xFFFFFFFFu, 0xFFFFFFFFu, 0x00001000u, 0x000E4000u,
					     0x20040000u, &s, app, sizeof(app)) == -EBUSY);

	/* SoftDevice present: running_base must match sd_size_word */
	s.bank_0 = BANK_VALID_APP;
	put_le32(app + 4, 0x00026201u);
	s.bank_0_crc = ota_bl_crc16_nordic_mem(app, sizeof(app));
	assert(ota_bl_check_existing_app_mem(OTA_BL_SD_MAGIC_NUMBER, 0x00026000u, 0x00026000u,
					     0x000E4000u, 0x20040000u, &s, app, sizeof(app)) == 0);
	assert(ota_bl_check_existing_app_mem(OTA_BL_SD_MAGIC_NUMBER, 0x00026000u, 0x00001000u,
					     0x000E4000u, 0x20040000u, &s, app, sizeof(app)) != 0);

	/* Erased settings fallback requires valid vector table */
	s.bank_0 = 0xFFFFu;
	s.bank_0_crc = 0xFFFFu;
	assert(ota_bl_check_existing_app_mem(OTA_BL_SD_MAGIC_NUMBER, 0x00026000u, 0x00026000u,
					     0x000E4000u, 0x20040000u, &s, app, sizeof(app)) == 0);
	put_le32(app + 0, 0xFFFFFFFFu);
	put_le32(app + 4, 0xFFFFFFFFu);
	assert(ota_bl_check_existing_app_mem(OTA_BL_SD_MAGIC_NUMBER, 0x00026000u, 0x00026000u,
					     0x000E4000u, 0x20040000u, &s, app, sizeof(app)) != 0);

	/* nRF52833 layout: running_base=0x1000, staging_base=0x64000, ram_end=0x20020000 */
	put_le32(app + 0, 0x20020000u);
	put_le32(app + 4, 0x00001201u);
	s.bank_0 = BANK_VALID_APP;
	s.bank_0_size = sizeof(app);
	s.bank_0_crc = ota_bl_crc16_nordic_mem(app, sizeof(app));
	assert(ota_bl_check_existing_app_mem(0xFFFFFFFFu, 0xFFFFFFFFu, 0x00001000u, 0x00064000u,
					     0x20020000u, &s, app, sizeof(app)) == 0);
	/* App exceeding staging boundary (e.g. insufficient free flash) rejected */
	s.bank_0_size = 0x00064000u;
	assert(ota_bl_check_existing_app_mem(0xFFFFFFFFu, 0xFFFFFFFFu, 0x00001000u, 0x00064000u,
					     0x20020000u, &s, app, sizeof(app)) != 0);
	/* SP above 128 KiB SRAM rejected with erased settings */
	put_le32(app + 0, 0x20040000u);
	s.bank_0 = 0xFFFFu;
	s.bank_0_crc = 0xFFFFu;
	assert(ota_bl_check_existing_app_mem(0xFFFFFFFFu, 0xFFFFFFFFu, 0x00001000u, 0x00064000u,
					     0x20020000u, &s, app, sizeof(app)) != 0);
}

static void test_staged_validation(void)
{
	uint8_t cur[OTA_BL_IMAGE_MAX_SIZE];
	uint8_t staged[OTA_BL_IMAGE_MAX_SIZE];
	uint8_t err = 0;

	uint32_t sz = build_bl_image(cur, 0x000F4000u, 0x100000u, 0x40000u, 0xADA52840u,
				     0x12097693u, "slimevr-styria-mini");
	build_bl_image(staged, 0x000F4000u, 0x100000u, 0x40000u, 0xADA52840u,
		       0x12097693u, "slimevr-styria-mini");

	/* Happy path (minimal valid CF2 span 0x9838 and full 0xA000) */
	assert(ota_bl_validate_staged_mem(staged, sz, cur, "styria_mini_uf2/nrf52840/spi",
					  0x000F4000u, 0x000FD800u, 0x100000u, 0x20008000u,
					  0x40000u, 0x20040000u, 0xADA52840u, &err) == 0);
	assert(ota_bl_validate_staged_mem(staged, OTA_BL_IMAGE_MAX_SIZE, cur,
					  "styria_mini_uf2/nrf52840/spi", 0x000F4000u, 0x000FD800u,
					  0x100000u, 0x20008000u, 0x40000u, 0x20040000u,
					  0xADA52840u, &err) == 0);

	/* Truncated CF2 (0x9820 < 0x9838) rejected */
	assert(ota_bl_validate_staged_mem(staged, OTA_BL_CONFIG_OFFSET + 0x20u, cur,
					  "styria_mini_uf2/nrf52840/spi", 0x000F4000u, 0x000FD800u,
					  0x100000u, 0x20008000u, 0x40000u, 0x20040000u,
					  0xADA52840u, &err) != 0);
	assert(err == OTA_STATUS_VERIFY_FAIL);

	/* Non-0xFF byte in tail [image_size, 0xA000) rejected */
	staged[sz] = 0x00;
	assert(ota_bl_validate_staged_mem(staged, sz, cur, "styria_mini_uf2/nrf52840/spi",
					  0x000F4000u, 0x000FD800u, 0x100000u, 0x20008000u,
					  0x40000u, 0x20040000u, 0xADA52840u, &err) != 0);
	assert(err == OTA_STATUS_VERIFY_FAIL);
	staged[sz] = 0xFF;

	/* Shared VID/PID (0x1209:0x7693) different Board-ID rejected */
	build_bl_image(staged, 0x000F4000u, 0x100000u, 0x40000u, 0xADA52840u,
		       0x12097693u, "FoxDongleNEO-v1");
	assert(ota_bl_validate_staged_mem(staged, sz, cur, "styria_mini_uf2/nrf52840/spi",
					  0x000F4000u, 0x000FD800u, 0x100000u, 0x20008000u,
					  0x40000u, 0x20040000u, 0xADA52840u, &err) != 0);
	assert(err == OTA_STATUS_BOARD_MISMATCH);

	/* Missing Board-ID in current bootloader rejected */
	build_bl_image(cur, 0x000F4000u, 0x100000u, 0x40000u, 0xADA52840u, 0x12097693u, NULL);
	build_bl_image(staged, 0x000F4000u, 0x100000u, 0x40000u, 0xADA52840u,
		       0x12097693u, "slimevr-styria-mini");
	assert(ota_bl_validate_staged_mem(staged, sz, cur, "styria_mini_uf2/nrf52840/spi",
					  0x000F4000u, 0x000FD800u, 0x100000u, 0x20008000u,
					  0x40000u, 0x20040000u, 0xADA52840u, &err) != 0);
	assert(err == OTA_STATUS_BOARD_MISMATCH);

	/* ProMicro unidirectional allowlist: nice_nano -> slimenrf_promicro */
	build_bl_image(cur, 0x000F4000u, 0x100000u, 0x40000u, 0xADA52840u,
		       0x239A00B3u, "nRF52840-nicenano");
	build_bl_image(staged, 0x000F4000u, 0x100000u, 0x40000u, 0xADA52840u,
		       0x239A00B3u, "nRF52840-SlimeNRFTracker-ProMicro");
	assert(ota_bl_validate_staged_mem(staged, sz, cur, "promicro_uf2/nrf52840/spi",
					  0x000F4000u, 0x000FD800u, 0x100000u, 0x20008000u,
					  0x40000u, 0x20040000u, 0xADA52840u, &err) == 0);
	/* Reverse direction rejected */
	assert(ota_bl_validate_staged_mem(cur, sz, staged, "promicro_uf2/nrf52840/spi",
					  0x000F4000u, 0x000FD800u, 0x100000u, 0x20008000u,
					  0x40000u, 0x20040000u, 0xADA52840u, &err) != 0);
	assert(err == OTA_STATUS_BOARD_MISMATCH);
	/* Non-ProMicro target rejected */
	assert(ota_bl_validate_staged_mem(staged, sz, cur, "styria_mini_uf2/nrf52840/spi",
					  0x000F4000u, 0x000FD800u, 0x100000u, 0x20008000u,
					  0x40000u, 0x20040000u, 0xADA52840u, &err) != 0);
	assert(err == OTA_STATUS_BOARD_MISMATCH);

	/* Erased Reset_Handler instruction rejected */
	build_bl_image(cur, 0x000F4000u, 0x100000u, 0x40000u, 0xADA52840u,
		       0x12097693u, "slimevr-styria-mini");
	build_bl_image(staged, 0x000F4000u, 0x100000u, 0x40000u, 0xADA52840u,
		       0x12097693u, "slimevr-styria-mini");
	put_le32(staged + 0x100, 0xFFFFFFFFu);
	assert(ota_bl_validate_staged_mem(staged, sz, cur, "styria_mini_uf2/nrf52840/spi",
					  0x000F4000u, 0x000FD800u, 0x100000u, 0x20008000u,
					  0x40000u, 0x20040000u, 0xADA52840u, &err) != 0);
	assert(err == OTA_STATUS_VERIFY_FAIL);

	/* Duplicate CF2 key rejected */
	build_bl_image(staged, 0x000F4000u, 0x100000u, 0x40000u, 0xADA52840u,
		       0x12097693u, "slimevr-styria-mini");
	put_le32(staged + OTA_BL_CONFIG_OFFSET + 48, OTA_BL_CF2_KEY_BOARD_ID);
	assert(ota_bl_validate_staged_mem(staged, sz, cur, "styria_mini_uf2/nrf52840/spi",
					  0x000F4000u, 0x000FD800u, 0x100000u, 0x20008000u,
					  0x40000u, 0x20040000u, 0xADA52840u, &err) != 0);
	assert(err == OTA_STATUS_VERIFY_FAIL);

	/* MSP == RAM_START rejected */
	build_bl_image(staged, 0x000F4000u, 0x100000u, 0x40000u, 0xADA52840u,
		       0x12097693u, "slimevr-styria-mini");
	put_le32(staged + 0, 0x20008000u);
	assert(ota_bl_validate_staged_mem(staged, sz, cur, "styria_mini_uf2/nrf52840/spi",
					  0x000F4000u, 0x000FD800u, 0x100000u, 0x20008000u,
					  0x40000u, 0x20040000u, 0xADA52840u, &err) != 0);
	assert(err == OTA_STATUS_VERIFY_FAIL);

	/* Reset_Handler pointing to MSP vector rejected */
	build_bl_image(staged, 0x000F4000u, 0x100000u, 0x40000u, 0xADA52840u,
		       0x12097693u, "slimevr-styria-mini");
	put_le32(staged + 4, 0x000F4001u);
	assert(ota_bl_validate_staged_mem(staged, sz, cur, "styria_mini_uf2/nrf52840/spi",
					  0x000F4000u, 0x000FD800u, 0x100000u, 0x20008000u,
					  0x40000u, 0x20040000u, 0xADA52840u, &err) != 0);
	assert(err == OTA_STATUS_VERIFY_FAIL);

	/* Erased Reset_Handler vector (0xFFFFFFFF) rejected without overflow */
	build_bl_image(staged, 0x000F4000u, 0x100000u, 0x40000u, 0xADA52840u,
		       0x12097693u, "slimevr-styria-mini");
	put_le32(staged + 4, 0xFFFFFFFFu);
	assert(ota_bl_validate_staged_mem(staged, sz, cur, "styria_mini_uf2/nrf52840/spi",
					  0x000F4000u, 0x000FD800u, 0x100000u, 0x20008000u,
					  0x40000u, 0x20040000u, 0xADA52840u, &err) != 0);
	assert(err == OTA_STATUS_VERIFY_FAIL);

	/* Erased first Thumb halfword (0xBF00FFFF) at Reset_Handler rejected */
	build_bl_image(staged, 0x000F4000u, 0x100000u, 0x40000u, 0xADA52840u,
		       0x12097693u, "slimevr-styria-mini");
	put_le32(staged + 0x100, 0xBF00FFFFu);
	assert(ota_bl_validate_staged_mem(staged, sz, cur, "styria_mini_uf2/nrf52840/spi",
					  0x000F4000u, 0x000FD800u, 0x100000u, 0x20008000u,
					  0x40000u, 0x20040000u, 0xADA52840u, &err) != 0);
	assert(err == OTA_STATUS_VERIFY_FAIL);

	/* Erased CF2 board ID (0xFFFFFFFF) rejected */
	build_bl_image(staged, 0x000F4000u, 0x100000u, 0x40000u, 0xADA52840u,
		       0xFFFFFFFFu, "slimevr-styria-mini");
	assert(ota_bl_validate_staged_mem(staged, sz, cur, "styria_mini_uf2/nrf52840/spi",
					  0x000F4000u, 0x000FD800u, 0x100000u, 0x20008000u,
					  0x40000u, 0x20040000u, 0xADA52840u, &err) != 0);
	assert(err == OTA_STATUS_VERIFY_FAIL);

	/* nRF52833 layout: 512 KiB flash, 128 KiB RAM, BL at 0x74000, family 0x621E937A */
	uint32_t sz833 = build_bl_image(cur, 0x00074000u, 0x80000u, 0x20000u, 0x621E937Au,
					0x12097693u, "Kawazu");
	build_bl_image(staged, 0x00074000u, 0x80000u, 0x20000u, 0x621E937Au,
		       0x12097693u, "Kawazu");
	assert(ota_bl_validate_staged_mem(staged, sz833, cur, "kawazu_uf2/nrf52833",
					  0x00074000u, 0x0007D800u, 0x80000u, 0x20008000u,
					  0x20000u, 0x20020000u, 0x621E937Au, &err) == 0);
	/* Cross-SoC nRF52840 bootloader image rejected on nRF52833 */
	build_bl_image(staged, 0x00074000u, 0x100000u, 0x40000u, 0xADA52840u,
		       0x12097693u, "Kawazu");
	put_le32(staged + 0, 0x20020000u);
	assert(ota_bl_validate_staged_mem(staged, sz833, cur, "kawazu_uf2/nrf52833",
					  0x00074000u, 0x0007D800u, 0x80000u, 0x20008000u,
					  0x20000u, 0x20020000u, 0x621E937Au, &err) != 0);
	assert(err == OTA_STATUS_BOARD_MISMATCH);
}

int main(void)
{
	test_acl();
	test_mbr_uicr();
	test_existing_app();
	test_staged_validation();
	puts("ota_bootloader host tests passed");
	return 0;
}
