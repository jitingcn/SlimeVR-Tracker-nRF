/* Production flash CRC32, VERIFY, status and ACTIVATE bodies are extracted.
 * Only flash I/O, clock, transport and activation hardware leaves are modeled.
 * This covers staging OTA (MCUboot dual-slot and legacy nRF52840), not the
 * separate RAM engine, MCUboot image validation, or legacy CRC16 policy. */
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "system/esb_ota_flash.h"
#include "vectors.h"
#include "../led_feedback_stub.h"

#define LOG_INF(...) ((void)0)
#define LOG_DBG(...) ((void)0)
#define LOG_ERR(...) ((void)0)
#define LOG_WRN(...) ((void)0)
#define __aligned(n) __attribute__((aligned(n)))
#define MIN(a, b) ((a) < (b) ? (a) : (b))
typedef int atomic_t;
#define atomic_get(value) (*(value))
#define atomic_set(value, next) (*(value) = (next))
static inline bool atomic_cas(atomic_t *value, int expected, int desired)
{ if (*value != expected) return false; *value = desired; return true; }
static inline unsigned int irq_lock(void) { return 0; }
static inline void irq_unlock(unsigned int key) { (void)key; }

static uint8_t flash_image[OTA_FLASH_PAGE_SIZE + 4];
union raw_ota_scratch raw_ota_scratch;
static const uint32_t flash_base = 0x10000;
static const void *flash_dev = flash_image;
static unsigned reads, fail_read, reserve_calls, preparations, copies, reboots;
static unsigned erases, writes, corrupt_write;
static int read_error;
static int64_t now_ms;
static uint8_t reported_status;
static uint8_t esb_ota_get_status(void);
static int64_t k_uptime_get(void) { return now_ms; }
static void k_msleep(int ms) { now_ms += ms; }
static void ota_update_led(void);
static void ota_send_status(void) { reported_status = esb_ota_get_status(); ota_update_led(); }

static int flash_read(const void *dev, uint32_t address, void *buffer, size_t size)
{
	assert(dev == flash_dev);
	assert(address >= flash_base);
	assert(address - flash_base <= sizeof(flash_image));
	assert(size <= sizeof(flash_image) - (address - flash_base));
	reads++;
	if (reads == fail_read) {
		return read_error;
	}
	memcpy(buffer, flash_image + address - flash_base, size);
	return 0;
}

static int flash_flatten(const void *dev, uint32_t address, size_t size)
{
	assert(dev == flash_dev);
	assert(address >= flash_base && address - flash_base + size <= sizeof(flash_image));
	erases++;
	memset(flash_image + address - flash_base, 0xFF, size);
	return 0;
}

static int flash_write(const void *dev, uint32_t address, const void *buffer, size_t size)
{
	assert(dev == flash_dev);
	assert(address >= flash_base && address - flash_base + size <= sizeof(flash_image));
	writes++;
	memcpy(flash_image + address - flash_base, buffer, size);
	if (corrupt_write && (corrupt_write == writes || corrupt_write == UINT32_MAX)) {
		flash_image[address - flash_base + size - 1] ^= 0x80;
	}
	return 0;
}

/* IEEE CRC32 reference primitive, not a scripted return value. zlib-generated
 * long-vector and fixed standard vectors independently check this leaf. */
static uint32_t crc32_ieee_update(uint32_t crc, const uint8_t *data, size_t size)
{
	crc = ~crc;
	for (size_t i = 0; i < size; i++) {
		crc ^= data[i];
		for (int bit = 0; bit < 8; bit++) {
			crc = (crc >> 1) ^ ((crc & 1) ? UINT32_C(0xEDB88320) : 0);
		}
	}
	return ~crc;
}

static int sys_ota_reboot_reserve(void) { reserve_calls++; return 0; }
static void sys_ota_reboot_resolve(bool commit) { if (commit) { reboots++; } }
#if OTA_USE_MCUBOOT
int esb_ota_flash_request_mcuboot_upgrade(void) { preparations++; return 0; }
#else
int esb_ota_flash_prepare_bootloader_settings(uint32_t base, uint32_t size, uint8_t *scratch)
{
	(void)base; (void)size; (void)scratch;
	preparations++;
	return 0;
}
void esb_ota_flash_copy_and_reset(uint32_t base, uint32_t target, uint32_t size)
{
	(void)base; (void)target; (void)size;
	copies++;
}
#endif

#define BOARD_TARGET_STRING "host-tracker"
#if __has_include("system/ota_bootloader.h")
#include "system/ota_bootloader.h"
#endif
#include "production.inc"

static void fixture(uint32_t size, uint32_t expected)
{
	memset(&ota, 0, sizeof(ota));
	memset(flash_image, 0xFF, sizeof(flash_image));
	ota_reboot_pending = 0;
	ota_abort_requested = 0;
	ota.state = OTA_STATE_RECEIVING;
	ota.session_started = true;
	ota.image_size = ota.bytes_written = size;
	ota.image_crc32 = expected;
	ota.staging_base = flash_base;
	reads = fail_read = reserve_calls = preparations = copies = reboots = 0;
	read_error = -EIO;
	now_ms = 0;
	reported_status = OTA_STATUS_IDLE;
	memset(led_test_events, 0, sizeof(led_test_events));
	led_test_quiesced = false;
	ota_feedback = led_begin(LED_OWNER_RADIO, led_request_id());
	ota_feedback_revision = 0;
	ota_feedback_terminal = false;
	ota_feedback_state = LED_NONE;
	ota_update_led();
}

static void valid_full_range_crc(void)
{
	fixture(4, UINT32_MAX); /* CRC32 of FF FF FF FF is legitimately FFFFFFFF. */
	assert(esb_ota_handle_verify() == 0);
	assert(reported_status == OTA_STATUS_VERIFY_OK);
	assert(led_test_events[LED_SUCCESS] == 0);
	assert(esb_ota_handle_activate() == 0);
	assert(reported_status == OTA_STATUS_COMPLETE);
	assert(led_test_events[LED_SUCCESS] == 0);
	assert(reboots == 1);
	assert(copies == !OTA_USE_MCUBOOT);
}

static void flash_error_blocks_activation(bool after_success, unsigned failing_chunk, int error)
{
	fixture(after_success ? 4 : sizeof(flash_image), UINT32_MAX);
	if (after_success) {
		assert(esb_ota_handle_verify() == 0);
		assert(reported_status == OTA_STATUS_VERIFY_OK);
	}
	reads = 0;
	fail_read = failing_chunk;
	read_error = error;
	assert(esb_ota_handle_verify() == error);
	assert(reported_status == OTA_STATUS_FLASH_ERROR);
	assert(reads == failing_chunk);
	assert(led_test_events[LED_FAILED] == 1);
	/* Even a transient read error cannot authorize ACTIVATE after I/O recovers. */
	fail_read = 0;
	assert(esb_ota_handle_activate() == -EINVAL);
	assert(reserve_calls == 0 && preparations == 0 && copies == 0 && reboots == 0);
	assert(led_test_events[LED_REJECTED] == 1 && led_test_events[LED_SUCCESS] == 0);
}

static void mismatch_blocks_activation(void)
{
	fixture(4, 0);
	assert(esb_ota_handle_verify() == -EINVAL);
	assert(reported_status == OTA_STATUS_VERIFY_FAIL);
	assert(esb_ota_handle_activate() == -EINVAL);
	assert(reserve_calls == 0 && preparations == 0 && reboots == 0);
}

static void flash_helper_contract(void)
{
	fixture(sizeof(flash_image), LONG_IMAGE_CRC);
	uint32_t crc = 0;
	uint8_t scratch[OTA_FLASH_PAGE_SIZE];
#if OTA_LEGACY_CRC32
	crc = esb_ota_flash_compute_crc32(flash_base, sizeof(flash_image), scratch);
#else
	assert(esb_ota_flash_compute_crc32(flash_base, sizeof(flash_image), scratch, &crc) == 0);
#endif
	assert(crc == LONG_IMAGE_CRC);
#if !OTA_LEGACY_CRC32
	reads = 0;
	fail_read = 2;
	read_error = -ETIMEDOUT;
	crc = UINT32_C(0x12345678);
	assert(esb_ota_flash_compute_crc32(flash_base, sizeof(flash_image), scratch, &crc) == -ETIMEDOUT);
	assert(crc == UINT32_C(0x12345678)); /* No partial CRC is published. */
#endif
}

static void write_verify_and_retry(void)
{
	uint8_t page[OTA_FLASH_PAGE_SIZE];
	for (size_t i = 0; i < sizeof(page); i++) {
		page[i] = (uint8_t)(i * 13 + 7);
	}

	/* Transient write corruption triggers 1 erase+rewrite retry and succeeds. */
	fixture(OTA_FLASH_PAGE_SIZE, 0);
	erases = writes = 0;
	corrupt_write = 1;
	assert(esb_ota_flash_write_page(flash_base, page, sizeof(page)) == 0);
	assert(writes == 2 && erases == 1);
	assert(memcmp(flash_image, page, sizeof(page)) == 0);

	/* Persistent write corruption fails after 1 retry. */
	fixture(OTA_FLASH_PAGE_SIZE, 0);
	erases = writes = 0;
	corrupt_write = UINT32_MAX;
	assert(esb_ota_flash_write_page(flash_base, page, sizeof(page)) == -EIO);
	assert(writes == 2 && erases == 1);
	corrupt_write = 0;
}

int main(void)
{
	assert(crc32_ieee_update(0, (const uint8_t *)"123456789", 9) == UINT32_C(0xCBF43926));
	valid_full_range_crc();
	flash_helper_contract();
	write_verify_and_retry();
	flash_error_blocks_activation(false, 1, -EIO);
	flash_error_blocks_activation(false, 2, -ETIMEDOUT);
	flash_error_blocks_activation(true, 1, -EIO);
	mismatch_blocks_activation();
	printf("PASS OTA CRC32 full range, read failures and activation gate (MCUboot=%d)\n", OTA_USE_MCUBOOT);
	return 0;
}
