/*
 * OTA RAM Engine — Bare-Metal ESB PTX + Flash Writer
 *
 * A RAM-resident engine performing:
 *   1. ESB PTX polling (send STATUS, receive DATA via ACK payload)
 *   2. Direct NVMC flash erase/write to target address
 *   3. CRC32 verification of written data
 *   4. System reset
 *
 * This enables in-place OTA updates on devices with limited flash
 * (e.g. nRF52833 with 512KB) where dual-bank staging is not possible.
 *
 * All reachable code and literal pools must remain in RAM. Register access
 * is done directly through hardware register pointers.
 *
 */

#include "esb_ota_internal.h"

#if OTA_USE_RAM_ENGINE
#include "globals.h"

static __ramfunc __attribute__((noinline))
bool ota_ram_wait(volatile uint32_t *event, uint32_t timeout_us)
{
	volatile uint32_t *cycles = (volatile uint32_t *)0xE0001004;
	volatile uint32_t *wdt_rr0 = (volatile uint32_t *)0x40010600;
	uint32_t wait_start = *cycles;
	uint32_t limit = timeout_us * 64u;

	while (event == NULL || !*event) {
		*wdt_rr0 = 0x6E524635u;
		if ((uint32_t)(*cycles - wait_start) >= limit) {
			return false;
		}
	}
	return true;
}

static inline __attribute__((always_inline))
uint32_t ota_ram_read_le32(const uint8_t *b)
{
	return (uint32_t)b[0] | ((uint32_t)b[1] << 8) |
		((uint32_t)b[2] << 16) | ((uint32_t)b[3] << 24);
}

static __ramfunc __attribute__((noinline))
void ota_ram_fill_ff(uint8_t *buf)
{
	volatile uint32_t *words = (volatile uint32_t *)buf;

	for (uint32_t i = 0; i < 1024u; i++) {
		words[i] = 0xFFFFFFFFu;
	}
}

static __ramfunc __attribute__((noinline))
bool ota_ram_words_equal(const volatile uint32_t *a, const uint32_t *b, uint32_t count)
{
	for (uint32_t w = 0; w < count; w++) {
		if (a[w] != b[w]) {
			return false;
		}
	}
	return true;
}

static __ramfunc __attribute__((noinline))
bool ota_ram_nvmc_erase(uint32_t addr)
{
	volatile uint32_t *nvmc = (volatile uint32_t *)0x4001E000;

	nvmc[0x504 / 4] = 2u;
	__asm volatile("dsb" ::: "memory");
	nvmc[0x508 / 4] = addr;
	bool ok = ota_ram_wait(&nvmc[0x400 / 4], 500000u);
	nvmc[0x504 / 4] = 0u;
	__asm volatile("dsb" ::: "memory");
	return ok;
}

static __ramfunc __attribute__((noinline))
bool ota_ram_nvmc_write(volatile uint32_t *dst, const uint32_t *src, uint32_t count)
{
	volatile uint32_t *nvmc = (volatile uint32_t *)0x4001E000;
	bool ok = true;

	nvmc[0x504 / 4] = 1u;
	__asm volatile("dsb" ::: "memory");
	for (uint32_t w = 0u; w < count; w++) {
		dst[w] = src[w];
		if (!ota_ram_wait(&nvmc[0x400 / 4], 1000u)) {
			ok = false;
			break;
		}
	}
	nvmc[0x504 / 4] = 0u;
	__asm volatile("dsb" ::: "memory");
	return ok;
}

static __ramfunc __attribute__((noinline))
uint8_t ota_ram_crc8(const uint8_t *bytes, uint32_t len, uint8_t initial)
{
	uint8_t crc = initial;

	for (uint32_t i = 0; i < len; i++) {
		crc ^= bytes[i];
		for (uint32_t b = 0; b < 8; b++) {
			crc = crc & 0x80 ? (crc << 1) ^ 0x07 : crc << 1;
		}
	}
	return crc;
}

static __ramfunc __attribute__((noinline))
uint32_t ota_ram_crc32(const volatile uint8_t *bytes, uint32_t len)
{
	volatile uint32_t *wdt_rr0 = (volatile uint32_t *)0x40010600;
	uint32_t crc = 0xFFFFFFFFu;

	for (uint32_t i = 0; i < len; i++) {
		if ((i & 4095u) == 0) {
			*wdt_rr0 = 0x6E524635u;
		}
		crc ^= bytes[i];
		for (uint32_t b = 0; b < 8; b++) {
			crc = crc & 1u ? (crc >> 1) ^ 0xEDB88320u : crc >> 1;
		}
	}
	return crc ^ 0xFFFFFFFFu;
}

static __ramfunc __attribute__((noinline))
bool ota_ram_radio_disable(volatile uint32_t *radio)
{
	if (radio[0x550 / 4] != 0) {
		radio[0x200 / 4] = 0;
		radio[0x110 / 4] = 0;
		radio[0x010 / 4] = 1;
		return ota_ram_wait(&radio[0x110 / 4], 10000u);
	}
	return true;
}

/*
 * ota_ram_engine() — The main RAM-resident OTA engine
 *
 * MUST be linked into .ramfunc and initialized in RAM by startup.
 * All reachable code and literal pools MUST reside in RAM.
 *
 * Packet formats:
 *   TX (STATUS): [0x21][id][status][seq_hi][seq_lo][bytes_LE32][0][0][0][crc8]  (13 bytes)
 *   RX (DATA):   [0x20][id][seq_hi][seq_lo][up to 60 bytes payload]              (up to 64 bytes)
 *
 * ESB DPL packet buffer layout (for RADIO DMA):
 *   Byte 0: [length:6/8][rfu]  — LENGTH field (6 bits if max<=32, else 8 bits)
 *   Byte 1: [noack:1][pid:2][rfu:5]  — S1 field
 *   Byte 2..N: payload data
 */
/* Keep reachable instructions and literal pools in RAM. Interrupts
 * are disabled on entry; nRF52833/840 run this Cortex-M4 at a fixed 64 MHz.
 * The wire format remains protocol v1, including legacy 44-byte DATA payloads. */
__ramfunc
void ota_ram_engine(const struct ota_ram_engine_params *p)
{
	volatile uint32_t *radio = (volatile uint32_t *)0x40001000;
	volatile uint32_t *clock = (volatile uint32_t *)0x40000000;
	volatile uint32_t *wdt_rr0 = (volatile uint32_t *)0x40010600;
	volatile uint32_t *gpregret = (volatile uint32_t *)0x4000051C;
	volatile uint32_t *aircr = (volatile uint32_t *)0xE000ED0C;
	volatile uint32_t *demcr = (volatile uint32_t *)0xE000EDFC;
	volatile uint32_t *dwt_ctrl = (volatile uint32_t *)0xE0001000;
	volatile uint32_t *cycles = (volatile uint32_t *)0xE0001004;

#define RAM_REG(base, offset) ((base)[(offset) / 4])
#define RAM_FEED() (*wdt_rr0 = 0x6E524635u)
#define RAM_DSB() __asm volatile("dsb" ::: "memory")
#define RAM_WAIT(event, microseconds) do { \
	if (!ota_ram_wait(&(event), (microseconds))) \
		goto recover; \
} while (0)

	/* CYCCNT needs no TIMER/PPI resource. Unsigned elapsed comparisons cover
	 * wraparound; the longest deadline, 30 s, is below its 67 s wrap period. */
	*demcr |= 1u << 24;
	*dwt_ctrl |= 1u;
	*cycles = 0;
	RAM_DSB();

	if (p == NULL || p->image_size == 0 || p->page_size != 4096 ||
	    p->page_buf == NULL || ((uintptr_t)p->page_buf & 3u) != 0 ||
	    p->flash_target < 0x1000 || (p->flash_target & 4095u) != 0 ||
	    (p->flash_limit != 0 &&
	     ((p->flash_limit & 4095u) != 0 || p->flash_target >= p->flash_limit ||
	      p->image_size > p->flash_limit - p->flash_target))) {
		goto recover;
	}

	uint8_t *page_buf = p->page_buf;
	uint32_t bytes_received = p->bytes_received;
	uint16_t next_seq = p->next_expected_seq;
	uint32_t page_offset = bytes_received & 4095u;
	uint32_t page_addr = (p->flash_target + bytes_received) & ~4095u;
	uint8_t tx_buf[64] __attribute__((aligned(4)));
	uint8_t rx_buf[72] __attribute__((aligned(4)));
	uint8_t pid = 0;
	uint8_t status = OTA_STATUS_RECEIVING;
	uint8_t terminal_rounds = 0;
	uint32_t image_crc = 0;
	bool data_crc32_active = false;
	uint8_t chunk_size = 0;

	ota_ram_fill_ff(page_buf);

	RAM_REG(clock, 0x100) = 0;
	RAM_REG(clock, 0x000) = 1;
	RAM_WAIT(RAM_REG(clock, 0x100), 1000000u);
	if (!ota_ram_radio_disable(radio)) {
		goto recover;
	}
	RAM_REG(radio, 0x110) = 0;

#define OTA_CHECK_RADIO_REG(idx, field) \
	BUILD_ASSERT(offsetof(struct ota_ram_engine_params, field) == \
		     offsetof(struct ota_ram_engine_params, radio_regs[idx]), \
		     #field " must match radio_regs[" #idx "]")
	OTA_CHECK_RADIO_REG(0, radio_frequency);    /* 0x508 */
	OTA_CHECK_RADIO_REG(1, radio_txpower);      /* 0x50C */
	OTA_CHECK_RADIO_REG(2, radio_mode);         /* 0x510 */
	OTA_CHECK_RADIO_REG(3, radio_pcnf0);        /* 0x514 */
	OTA_CHECK_RADIO_REG(4, radio_pcnf1);        /* 0x518 */
	OTA_CHECK_RADIO_REG(5, radio_base0);        /* 0x51C */
	OTA_CHECK_RADIO_REG(6, radio_base1);        /* 0x520 */
	OTA_CHECK_RADIO_REG(7, radio_prefix0);      /* 0x524 */
	OTA_CHECK_RADIO_REG(8, radio_prefix1);      /* 0x528 */
	OTA_CHECK_RADIO_REG(9, radio_txaddress);    /* 0x52C */
	OTA_CHECK_RADIO_REG(10, radio_rxaddresses); /* 0x530 */
	OTA_CHECK_RADIO_REG(11, radio_crccnf);      /* 0x534 */
	OTA_CHECK_RADIO_REG(12, radio_crcpoly);     /* 0x538 */
	OTA_CHECK_RADIO_REG(13, radio_crcinit);     /* 0x53C */
#undef OTA_CHECK_RADIO_REG
	for (uint32_t i = 0u; i < 14u; i++) {
		RAM_REG(radio, 0x508u + i * 4u) = p->radio_regs[i];
	}
	RAM_REG(radio, 0x650) = 1; /* Fast ramp-up, matching the existing engine. */

	uint32_t last_progress = *cycles;
	uint32_t activate_start = 0;
	*gpregret = 0xD0;

	for (;;) {
		RAM_FEED();
		if ((status == OTA_STATUS_RECEIVING &&
		     (uint32_t)(*cycles - last_progress) >= 10u * 64000000u) ||
		    (status == OTA_STATUS_VERIFY_OK &&
		     (uint32_t)(*cycles - activate_start) >= 30u * 64000000u)) {
			goto cancel;
		}

		/* One STATUS encoder and radio transaction serve every phase. */
		tx_buf[0] = OTA_STATUS_PACKET_SIZE;
		tx_buf[1] = (pid << 1) | 1u; /* S1 bit 0 requests an ACK. */
		uint8_t *out = &tx_buf[2];
		out[0] = ESB_OTA_STATUS_TYPE;
		out[1] = p->tracker_id;
		out[2] = status;
		out[3] = next_seq >> 8;
		out[4] = next_seq;
		bool fail = status == OTA_STATUS_VERIFY_FAIL;
		uint32_t reported = fail ? image_crc : bytes_received;
		uint32_t extra = fail ? p->image_crc32 : OTA_STATUS_CAP_DATA_CRC32;
		out[5] = reported;
		out[6] = reported >> 8;
		out[7] = reported >> 16;
		out[8] = reported >> 24;
		out[9] = extra;
		out[10] = extra >> 8;
		out[11] = extra >> 16;
		out[12] = ota_ram_crc8(out, 12, 0);

		RAM_REG(radio, 0x100) = 0;
		RAM_REG(radio, 0x10C) = 0;
		RAM_REG(radio, 0x110) = 0;
		RAM_REG(radio, 0x130) = 0;
		RAM_REG(radio, 0x134) = 0;
		RAM_REG(radio, 0x504) = (uint32_t)tx_buf;
		/* READY_START | END_DISABLE | DISABLED_RXEN. */
		RAM_REG(radio, 0x200) = (1u << 0) | (1u << 1) | (1u << 3);
		RAM_REG(radio, 0x000) = 1;
		RAM_WAIT(RAM_REG(radio, 0x110), 10000u);
		RAM_REG(radio, 0x110) = 0;
		RAM_REG(radio, 0x504) = (uint32_t)rx_buf;
		RAM_REG(radio, 0x200) = (1u << 0) | (1u << 1);
		RAM_REG(radio, 0x130) = 0;
		RAM_REG(radio, 0x134) = 0;

		bool got_packet = ota_ram_wait(&RAM_REG(radio, 0x110), 500u);
		if (!got_packet) {
			RAM_REG(radio, 0x010) = 1;
			RAM_WAIT(RAM_REG(radio, 0x110), 10000u);
		}
		RAM_REG(radio, 0x110) = 0;
		__asm volatile("" ::: "memory"); /* Reload EasyDMA writes. */
		uint8_t rx_len = rx_buf[0];
		bool valid_ack = got_packet && RAM_REG(radio, 0x130) &&
			rx_len <= OTA_DATA_HEADER_SIZE + OTA_DATA_MAX_PAYLOAD + OTA_DATA_CRC32_SIZE &&
			((rx_buf[1] >> 1) & 3u) == pid;
		pid = (pid + 1u) & 3u;

		/* Existing PONG cancellation works without a new packet type/version.
		 * Once ACTIVATE is accepted, commit is no longer cancellable. */
		if (valid_ack && (status == OTA_STATUS_RECEIVING || status == OTA_STATUS_VERIFY_OK) &&
		    rx_len == ESB_PONG_LEN && rx_buf[2] == ESB_PONG_TYPE &&
		    rx_buf[3] == p->tracker_id && rx_buf[9] == ESB_PONG_FLAG_OTA_ABORT) {
			if (ota_ram_crc8(&rx_buf[2], 12, 0x07) == rx_buf[14]) {
				goto cancel;
			}
		}

		if (status == OTA_STATUS_RECEIVING) {
			if (!valid_ack || rx_len < 5 || rx_buf[3] != p->tracker_id) {
				continue;
			}
			bool has_crc32 = rx_buf[2] == ESB_OTA_DATA_CRC32_TYPE;
			if ((!has_crc32 && (rx_buf[2] != ESB_OTA_DATA_TYPE || data_crc32_active)) ||
			    (((uint16_t)rx_buf[4] << 8) | rx_buf[5]) != next_seq) {
				continue;
			}
			uint32_t data_len;
			if (has_crc32) {
				if (rx_len < 5 + OTA_DATA_CRC32_SIZE) {
					continue;
				}
				uint32_t data_end = rx_len - OTA_DATA_CRC32_SIZE;
				uint32_t expected_crc = ota_ram_read_le32(&rx_buf[2 + data_end]);
				if (ota_ram_crc32(&rx_buf[4], data_end - 2u) != expected_crc) {
					continue;
				}
				data_len = data_end - 4u;
			} else {
				data_len = rx_len - 4u;
			}
			if (data_len == 0 || data_len > OTA_DATA_MAX_PAYLOAD) {
				continue;
			}
			uint32_t remaining = p->image_size - bytes_received;
			if (remaining > data_len) {
				if (bytes_received == 0) {
					if (data_len < 44u) {
						continue;
					}
					chunk_size = (uint8_t)data_len;
				} else if (data_len != chunk_size) {
					continue;
				}
			} else {
				data_len = remaining;
			}
			if (has_crc32) {
				data_crc32_active = true;
			}
			if (bytes_received == 0) {
				if (data_len < 4) {
					goto recover;
				}
				uint32_t magic = ota_ram_read_le32(&rx_buf[6]);
				if ((p->required_image_magic != 0 && magic != p->required_image_magic) ||
				    (p->required_image_magic == 0 && magic == OTA_MCUBOOT_IMAGE_MAGIC)) {
					goto recover;
				}
			}
			for (uint32_t i = 0; i < data_len; i++) {
				page_buf[page_offset++] = rx_buf[6 + i];
				if (page_offset != 4096 && bytes_received + i + 1 != p->image_size) {
					continue;
				}
				volatile uint32_t *dst = (volatile uint32_t *)page_addr;
				const uint32_t *src = (const uint32_t *)page_buf;
				uint32_t words = (page_offset + 3u) / 4u;
				if (!ota_ram_words_equal(dst, src, 1024u)) {
					bool verified = false;
					for (uint32_t attempt = 0; attempt < 2 && !verified; attempt++) {
						RAM_FEED();
						if (!ota_ram_nvmc_erase(page_addr) ||
						    !ota_ram_nvmc_write(dst, src, words)) {
							goto recover;
						}
						verified = ota_ram_words_equal(dst, src, words);
					}
					if (!verified) {
						goto recover;
					}
				}
				page_addr += 4096;
				page_offset = 0;
				ota_ram_fill_ff(page_buf);
			}
			bytes_received += data_len;
			next_seq++;
			last_progress = *cycles;
			if (bytes_received != p->image_size) {
				continue;
			}

			*gpregret = 0xD1;
			image_crc = ota_ram_crc32((const volatile uint8_t *)p->flash_target, p->image_size);
			terminal_rounds = 0;
			if (image_crc != p->image_crc32) {
				status = OTA_STATUS_VERIFY_FAIL;
			} else {
				status = OTA_STATUS_VERIFY_OK;
				activate_start = *cycles;
				*gpregret = 0xD2;
			}
			continue;
		}

		if (status == OTA_STATUS_VERIFY_OK) {
			if (valid_ack && rx_len >= 2 && rx_buf[2] == ESB_OTA_ACTIVATE_TYPE &&
			    rx_buf[3] == p->tracker_id) {
				status = OTA_STATUS_ACTIVATING;
				terminal_rounds = 0;
				*gpregret = 0xD3;
			}
			continue;
		}

		terminal_rounds++;
		if (status == OTA_STATUS_VERIFY_FAIL && terminal_rounds >= 50) {
			goto recover;
		}
		if (status == OTA_STATUS_ACTIVATING && terminal_rounds >= 3) {
			*gpregret = 0xD4;
			if (p->settings_addr != 0) {
				uint16_t crc = 0xFFFF;
				const volatile uint8_t *flash = (const volatile uint8_t *)p->flash_target;
				for (uint32_t i = 0; i < p->image_size; i++) {
					if ((i & 4095u) == 0) {
						RAM_FEED();
					}
					crc = (uint8_t)(crc >> 8) | (crc << 8);
					crc ^= flash[i];
					crc ^= (uint8_t)(crc & 0xFF) >> 4;
					crc ^= (crc << 8) << 4;
					crc ^= ((crc & 0xFF) << 4) << 1;
				}
				uint32_t settings_buf[7];
				settings_buf[0] = ((uint32_t)crc << 16) | BANK_VALID_APP;
				settings_buf[1] = BANK_INVALID_APP;
				settings_buf[2] = p->image_size;
				for (uint32_t w = 3u; w < 7u; w++) {
					settings_buf[w] = 0u;
				}
				*gpregret = 0xD5;
				if (!ota_ram_nvmc_erase(p->settings_addr)) {
					goto recover;
				}
				*gpregret = 0xD6;
				volatile uint32_t *settings = (volatile uint32_t *)p->settings_addr;
				/* Commit word 0 (bank_0 validity + CRC) last, after all metadata words. */
				if (!ota_ram_nvmc_write(settings + 1u, settings_buf + 1u, 6u) ||
				    !ota_ram_nvmc_write(settings, settings_buf, 1u) ||
				    !ota_ram_words_equal(settings, settings_buf, 7u)) {
					goto recover;
				}
				*gpregret = 0xD7;
			}
			status = OTA_STATUS_COMPLETE;
			terminal_rounds = 0;
			*gpregret = 0xD8;
			continue;
		}
		if (status == OTA_STATUS_COMPLETE && terminal_rounds >= 5) {
			*gpregret = 0xDE;
			if (!ota_ram_radio_disable(radio)) {
				goto recover;
			}
			goto reset;
		}
		/* Space terminal repeats without compiler/ACK-length-dependent delays. */
		(void)ota_ram_wait(NULL, 5000u);
	}

cancel:
	/* A BEGIN without DATA hasn't touched the application or its settings. */
	if (!bytes_received) {
		*gpregret = p->settings_addr ? ADAFRUIT_DFU_MAGIC_SKIP : 0;
		goto reset;
	}
recover:
	*gpregret = 0x57; /* Existing Adafruit UF2 recovery request. */
reset:
	*aircr = (0x5FAu << 16) | (1u << 2);
	RAM_DSB();
	for (;;) {
	}

#undef RAM_WAIT
#undef RAM_DSB
#undef RAM_FEED
#undef RAM_REG
}
#endif /* OTA_USE_RAM_ENGINE */
